// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdzero/hdzero_rx.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/stage_prof.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::hdzero {

namespace {

constexpr double kTau = 2 * math::kPi;
constexpr int kBack = 6;           // the transform begins this many samples before the end of the prefix
constexpr int kMiddle = 14;        // the middle of the delays that the channel interpolation expects, counted from the start of the transform
constexpr int kReach = 22;         // and how far they go to both sides
constexpr int kTaps = 12;
constexpr int kSpan = 16;          // whole carriers searched to both sides
constexpr int kBoot = 4;           // symbols that complete the comb
constexpr int kGiveUp = 2600;      // lost symbols in a row until the search starts again
constexpr size_t kChunk = 2048;
constexpr double kBandRate[2] = {kWideRate, kNarrowRate}, kBandWidth[2] = {kOccupiedWide, kOccupiedNarrow};
// The resampler's length: 16 taps for the wide band from a rate close to it, else 24 (the narrow band loses at the threshold with 16, so does the
// wide one from 40 Msps), the full length where a neighbour fits in. half() is in input samples.
int lobes(int band, double in) {
    const double down = std::min(1.0, kBandRate[band] / in);
    if (!band && in > 45e6) return 16;   // room for a second pilot 37 MHz away: a short filter lets that one in when it is stronger
    return (int)((band || down < 0.8 ? 12 : 8) * down);
}
int half(int band, double in) { return (int)std::ceil(lobes(band, in) / std::min(1.0, kBandRate[band] / in)); }

// four floats at once, each lane on its own as a plain loop over them would have it
typedef float V4 __attribute__((vector_size(16)));
inline V4 load4(const float* p) { V4 v; std::memcpy(&v, p, sizeof v); return v; }
inline void store4(float* p, V4 v) { std::memcpy(p, &v, sizeof v); }
inline float sum4(V4 v) { return v[0] + v[1] + v[2] + v[3]; }

// (re, im)[i] = (re, im)[i] e^{j (phase + i step)}; the table of 64 turns is built by doubling, so there are few calls of sin and cos
struct Turns {
    float r[64], i[64];
    double cr, ci, br, bi;   // the turn of the block, and from block to block
    Turns(double phase, double step) {
        r[0] = 1; i[0] = 0;
        for (int m = 1; m < 64; m *= 2) {
            const float c = (float)std::cos(step * m), s = (float)std::sin(step * m);
            for (int k = 0; k < m; k++) { r[m + k] = r[k] * c - i[k] * s; i[m + k] = r[k] * s + i[k] * c; }
        }
        cr = std::cos(phase); ci = std::sin(phase); br = std::cos(64 * step); bi = std::sin(64 * step);
    }
    void next() { const double t = cr * br - ci * bi; ci = cr * bi + ci * br; cr = t; }
};
void turnSplit(float* __restrict re, float* __restrict im, int n, double phase, double step) {
    Turns t(phase, step);
    for (int b = 0; b < n; b += 64, t.next()) {
        const float c = (float)t.cr, s = (float)t.ci;
        const int m = std::min(64, n - b);
        float* __restrict a = re + b;
        float* __restrict d = im + b;
        for (int k = 0; k < m; k++) {
            const float wr = t.r[k] * c - t.i[k] * s, wi = t.r[k] * s + t.i[k] * c, x = a[k], y = d[k];
            a[k] = x * wr - y * wi;
            d[k] = x * wi + y * wr;
        }
    }
}
// Samples to a spectrum: taken apart, with I and Q exchanged if asked, turned, transformed
void spectrum(const cf32* x, bool swap, double phase, double step, float* re, float* im) {
    const float* v = reinterpret_cast<const float*>(x);
    float* __restrict a = swap ? im : re;
    float* __restrict b = swap ? re : im;
    for (int i = 0; i < kFft; i++) { a[i] = v[2 * i]; b[i] = v[2 * i + 1]; }
    turnSplit(re, im, kFft, phase, step);
    fftSplit(re, im, 10, false);
}

struct Tables {
    std::vector<int> comb;                       // c of the scattered pilots of all four phases, rising
    int first[kCarriers];                        // the comb pilots from which a carrier is interpolated
    float weight[kCarriers][kTaps];
    float sync[kCarriers], fill[kCarriers], always[kCarriers];   // patterns, 0 on carriers that are not cells in every phase
    int segment[9];                              // 8 stretches of carriers
};
const Tables& tables() {
    static const Tables t = [] {
        Tables q;
        const Plan& p = plan();
        for (int c = 0; c < kCarriers; c += 8) if (c != kEdge - 4) q.comb.push_back(c);
        // least squares for a channel with its energy spread evenly over the expected delays and a little noise
        const auto r = [](int d) { const double x = math::kPi * d * 2 * kReach / kFft; return d ? std::sin(x) / x : 1.0; };
        for (int c = 0; c < kCarriers; c++) {
            const int nearest = (int)(std::lower_bound(q.comb.begin(), q.comb.end(), c) - q.comb.begin());
            const int f = std::clamp(nearest - kTaps / 2, 0, (int)q.comb.size() - kTaps);
            double a[kTaps][kTaps + 1];
            for (int i = 0; i < kTaps; i++) {
                for (int j = 0; j < kTaps; j++) a[i][j] = r(q.comb[(size_t)(f + i)] - q.comb[(size_t)(f + j)]) + (i == j ? 0.002 : 0);
                a[i][kTaps] = r(q.comb[(size_t)(f + i)] - c);
            }
            for (int i = 0; i < kTaps; i++)   // positive definite: no pivoting needed
                for (int j = 0; j < kTaps; j++) if (j != i) {
                    const double m = a[j][i] / a[i][i];
                    for (int k = i; k <= kTaps; k++) a[j][k] -= m * a[i][k];
                }
            q.first[c] = f;
            for (int i = 0; i < kTaps; i++) q.weight[c][i] = (float)(a[i][kTaps] / a[i][i]);
        }
        std::memset(q.sync, 0, sizeof q.sync); std::memset(q.fill, 0, sizeof q.fill); std::memset(q.always, 0, sizeof q.always);
        for (int c : p.always) { q.sync[c] = p.sync[c]; q.fill[c] = p.fill[c]; q.always[c] = 1; }
        for (int s = 0; s <= 8; s++) q.segment[s] = s == 8 ? kCarriers : 112 * s;
        return q;
    }();
    return t;
}

} // namespace

Receiver::Receiver(double rateHz) : rate_(rateHz) {
    for (int b = 0; b < 2; b++) {
        // a hair off, so that equal rates go through the filter too and the step can follow the clock
        look_[b].configure(rate_, kBandRate[b] * (1 + 1e-9), lobes(b, rate_));
    }
    reset();
}

void Receiver::reset() {
    t_ = {};
    hold_.clear(); skip_ = 0; fails_ = wideSeen_ = 0;
    want_ = (size_t)(rate_ * 26 * kSymbol / kNarrowRate) + 64;
    tracking_ = false;
    statusFormat_ = -1;
    number_ = 0;
    lose();
}

// Back to the search
void Receiver::lose() {
    tracking_ = false;
    hold_.clear();
    fails_ = 0;
    open_ = false; sync_ = -1; rows_.clear(); rowCells_.clear(); rowRel_.clear(); lostAbs_.clear(); gapAt_ = -1;
    t_.state = Telemetry::State::Searching;
}

bool Receiver::visible(int band) const { return rate_ >= 1.04 * kBandWidth[band]; }

void Receiver::push(const cf32* x, size_t n) {
    while (n) {
        if (tracking_) { const size_t m = std::min(n, kChunk); track(x, m); x += m; n -= m; continue; }
        if (skip_) { const size_t m = std::min(n, skip_); skip_ -= m; x += m; n -= m; continue; }
        const size_t m = std::min(n, want_ - hold_.size());
        hold_.insert(hold_.end(), x, x + m);
        x += m; n -= m;
        if (hold_.size() == want_) search();
    }
}

// ---- search ----

// Correlates samples 1024 apart, folded over the symbol. A steady carrier gives the same at every place, which is taken off. Returns the share of
// the power that repeats, with the place of the prefix and the fraction of a carrier by which the signal is off.
float Receiver::prefix(const cf32* x, size_t n, size_t& at, double& frac) {
    if (n < (size_t)(kFft + kSymbol)) return 0;
    const int count = (int)((n - kFft) / kSymbol);
    pr_.assign(kSymbol + kGuard, 0.f); pi_.assign(kSymbol + kGuard, 0.f);
    double energy = 0;
    for (int s = 0; s < count; s++) {
        const float* a = reinterpret_cast<const float*>(x + s * kSymbol);
        const float* b = a + 2 * kFft;
        float* __restrict r = pr_.data();
        float* __restrict q = pi_.data();
        float e[4] = {};
        for (int i = 0; i < kSymbol; i++) {
            r[i] += a[2 * i] * b[2 * i] + a[2 * i + 1] * b[2 * i + 1];
            q[i] += a[2 * i] * b[2 * i + 1] - a[2 * i + 1] * b[2 * i];
        }
        for (int i = 0; i < 2 * kSymbol; i += 4) for (int j = 0; j < 4; j++) e[j] += a[i + j] * a[i + j];
        energy += e[0] + e[1] + e[2] + e[3];
    }
    energy /= kSymbol;   // of one place, all symbols
    const auto median = [&](const std::vector<float>& v) {
        med_.assign(v.begin(), v.begin() + kSymbol);
        std::nth_element(med_.begin(), med_.begin() + kSymbol / 2, med_.end());
        return med_[kSymbol / 2];
    };
    const float mr = median(pr_), mi = median(pi_);
    for (int i = 0; i < kGuard; i++) { pr_[(size_t)(kSymbol + i)] = pr_[(size_t)i]; pi_[(size_t)(kSymbol + i)] = pi_[(size_t)i]; }
    double sr = 0, si = 0, best = -1, br = 0, bi = 0;
    for (int i = 0; i < kSymbol + kGuard; i++) {
        sr += pr_[(size_t)i] - mr; si += pi_[(size_t)i] - mi;
        if (i >= kGuard) { sr -= pr_[(size_t)(i - kGuard)] - mr; si -= pi_[(size_t)(i - kGuard)] - mi; }
        if (i < kGuard - 1) continue;
        const double p = sr * sr + si * si;
        if (p > best) { best = p; br = sr; bi = si; at = (size_t)(i - kGuard + 1); }
    }
    at %= kSymbol;
    frac = std::atan2(bi, br) / kTau;
    const double rest = energy - std::hypot(mr, mi);
    return energy > 0 && rest > 1e-3 * energy ? (float)(std::sqrt(best) / (kGuard * rest)) : 0.f;
}

// The whole number of carriers, the pilot phase and the I/Q sense, from products of pilots 32 carriers apart, whose signs are known
bool Receiver::pilots(const cf32* x, size_t n, int band, Found& f) {
    double frac = 0;
    f.prefix = prefix(x, n, f.at, frac);
    if (f.prefix < 0.2f) return false;
    const Plan& p = plan();
    const int edge = std::min(kEdge, (int)(0.47 * rate_ / kBandRate[band] * kFft));   // carriers beyond the radio's rate are not there
    constexpr int kHyp = 2 * kSpan + 1;
    static thread_local float sr[2][kHyp][4], si[2][kHyp][4], se[2][kHyp][4];
    std::memset(sr, 0, sizeof sr); std::memset(si, 0, sizeof si); std::memset(se, 0, sizeof se);
    float pr[kFft], pi[kFft], e[kFft];
    int used = 0;
    for (size_t s = 0; s < 16; s++, used++) {
        const size_t from = f.at + s * kSymbol + kGuard - kBack;
        if (from + kFft > n) break;
        spectrum(x + from, false, 0, -kTau * frac / kFft, re_, im_);
        for (int b = 0; b < kFft; b++) {
            const int d = (b + 32) & (kFft - 1);
            pr[b] = re_[d] * re_[b] + im_[d] * im_[b];
            pi[b] = im_[d] * re_[b] - re_[d] * im_[b];
            e[b] = 0.5f * (re_[b] * re_[b] + im_[b] * im_[b] + re_[d] * re_[d] + im_[d] * im_[d]);
        }
        for (int ph = 0; ph < 4; ph++)
            for (int k = -444 + 8 * ph; k + 32 <= edge; k += 32) {   // k mod 32 = 4 + 8 ph
                if (k < -edge || k == -4 || k == -36) continue;
                const float sign = p.pilotSign[k + kEdge] * p.pilotSign[k + kEdge + 32];
                const int first = (int)((ph + s) & 3);   // the phase of the first symbol for which this one has ph
                for (int m = 0; m < kHyp; m++) {
                    const int b = (k + m - kSpan) & (kFft - 1), w = (-(k + m - kSpan) - 32) & (kFft - 1);
                    sr[0][m][first] += sign * pr[b]; si[0][m][first] += sign * pi[b]; se[0][m][first] += e[b];
                    sr[1][m][first] += sign * pr[w]; si[1][m][first] += sign * pi[w]; se[1][m][first] += e[w];
                }
            }
    }
    float best = 0;
    for (int w = 0; w < 2; w++) for (int m = 0; m < kHyp; m++) for (int ph = 0; ph < 4; ph++) {
        const float v = std::hypot(sr[w][m][ph], si[w][m][ph]) / (se[w][m][ph] + 1e-30f);
        if (v > best) { best = v; f.phase = ph; f.swap = w; f.carriers = m - kSpan + (w ? -frac : frac); }
    }
    return used >= 8 && best > 0.3f;
}

void Receiver::search() {
    DECT2_STAGE("hdzero.search");
    // the stronger prefix goes first; the other band is only tried if that one has no pilots
    Found f[2];
    bool ok[2] = {};
    for (int b = 0; b < 2; b++) {
        ExactResampler& r = look_[b];
        nat_.clear();
        if (r.passthrough()) continue;   // the ratio could not be done
        r.reset();
        r.process(hold_.data(), hold_.size(), nat_);
        ok[b] = pilots(nat_.data(), nat_.size(), b, f[b]);
    }
    const int b = ok[1] && (!ok[0] || f[1].prefix > f[0].prefix) ? 1 : 0;
    if (ok[b] && visible(b)) { start(b, f[b]); return; }
    if (ok[b]) { wideSeen_ = 8; t_.narrow = b == 1; t_.swapped = f[b].swap; t_.offsetHz = (f[b].swap ? -1 : 1) * f[b].carriers * kBandRate[b] / kFft; }
    else if (wideSeen_) wideSeen_--;
    t_.state = wideSeen_ ? Telemetry::State::TooWide : Telemetry::State::Searching;
    hold_.clear();
    if (++fails_ >= 8) skip_ = 3 * want_;   // nothing there: look less often
}

void Receiver::start(int band, const Found& f) {
    band_ = band;
    rs_ = look_[band];
    rs_.reset();
    step0_ = rs_.step();
    halfIn_ = half(band, rate_);
    nat_.clear(); natBase_ = 0; damage_.clear();
    pos_ = (int64_t)f.at;
    abs_ = (4 - f.phase) & 3;
    ppm_ = tau_ = tauSum_ = phase_ = 0; tauN_ = 0;
    turn_ = kTau * f.carriers / kFft;
    boot_ = lostRun_ = badRun_ = sinceMeasure_ = 0;
    measured_ = clockGap_ = false;
    power_ = err_ = 0;
    std::memset(seen_, 0, sizeof seen_);
    viterbi_.reset(); deframer_.reset(); soft_.clear();
    open_ = startLost_ = pendingLost_ = false; sync_ = -1; lastSync_ = abs_; fillRun_ = 0; gapAt_ = -1;
    rows_.clear(); rowCells_.clear(); rowRel_.clear(); lostAbs_.clear();
    t_.narrow = band == 1; t_.swapped = f.swap; t_.mode = ModeId::Unknown;
    wideSeen_ = 0;
    tracking_ = true;
    std::vector<cf32> again;
    again.swap(hold_);
    for (size_t i = 0; i < again.size() && tracking_; i += kChunk) track(&again[i], std::min(kChunk, again.size() - i));
}

// ---- tracking ----

void Receiver::track(const cf32* x, size_t n) {
    feed(x, n);
    symbols();
}

void Receiver::feed(const cf32* x, size_t n) {
    DECT2_STAGE("hdzero.resample");
    const double perIn = 1 / rs_.step(), first = (double)(natBase_ + (int64_t)nat_.size()) + halfIn_ * perIn;
    // lost samples come as zeros: a stretch of 32 or more is marked
    for (size_t i = 0; i + 16 < n; i += 16) {
        if (x[i] != cf32(0, 0) || x[i + 16] != cf32(0, 0)) continue;
        size_t a = i, b = i + 16;
        while (a > 0 && x[a - 1] == cf32(0, 0)) a--;
        while (b < n && x[b] == cf32(0, 0)) b++;
        const int64_t from = (int64_t)(first + (double)a * perIn) - 20, to = (int64_t)(first + (double)b * perIn) + 20;
        if (!damage_.empty() && from <= damage_.back().second + 32) damage_.back().second = std::max(damage_.back().second, to);
        else damage_.push_back({from, to});
        i = b & ~(size_t)15;
    }
    rs_.process(x, n, nat_);
}

void Receiver::symbols() {
    for (;;) {
        const int64_t have = natBase_ + (int64_t)nat_.size();
        if (badRun_ >= 4 && lostRun_ >= 4) {   // samples are there but the pilots do not fit: the timing jumped
            if (have < pos_ + 14 * kSymbol) break;
            if (!retime()) {
                for (int i = 0; i < 8; i++) { link(false); frame(Kind::Lost); abs_++; }
                pos_ += 8 * kSymbol; lostRun_ += 8; t_.lostSymbols += 8;
            }
        }
        if (have < pos_ + kSymbol + 8) break;
        const Kind k = symbol();
        t_.symbols++;
        if (k == Kind::Lost) { lostRun_++; t_.lostSymbols++; } else lostRun_ = 0;
        frame(k);
        abs_++;
        pos_ += kSymbol;
        if (lostRun_ > 100) t_.state = Telemetry::State::Searching;
        if (lostRun_ > kGiveUp || (!lostRun_ && abs_ - lastSync_ > 2600)) { lose(); return; }
    }
    const int64_t drop = std::min(pos_ - natBase_, (int64_t)nat_.size());
    if (drop > 16 * kSymbol) { nat_.erase(nat_.begin(), nat_.begin() + (ptrdiff_t)drop); natBase_ += drop; }
    while (!damage_.empty() && damage_.front().second < pos_ - kSymbol) damage_.erase(damage_.begin());
}

bool Receiver::retime() {
    DECT2_STAGE("hdzero.search");
    Found f;
    if (!pilots(&nat_[(size_t)(pos_ - natBase_)], 14 * kSymbol, band_, f) || f.prefix < 0.35f || f.swap != t_.swapped) return false;
    const int on = f.at > kSymbol / 2 ? 1 : 0, was = (int)(-(abs_ + on)) & 3;
    const int missing = (was - f.phase) & 3;   // the pilot phase counts down
    for (int i = 0; i < on + missing; i++) { link(false); frame(Kind::Lost); abs_++; }
    if (gapAt_ < 0) gapAt_ = abs_; else open_ = false;   // two gaps of unknown length in one frame: its places are lost
    pos_ += (int64_t)f.at;
    turn_ = kTau * f.carriers / kFft;
    phase_ = tau_ = tauSum_ = 0; tauN_ = 0;
    boot_ = badRun_ = 0;
    std::memset(seen_, 0, sizeof seen_);
    return true;
}

// Phase, delay and level of this symbol against the channel, from its pilots
Receiver::Fit Receiver::fit(const float* hr, const float* hi, const uint8_t* known) {
    const Plan& p = plan();
    const auto& list = p.pilots[(-abs_) & 3];
    float zr[64], zi[64], k[64], w[64];
    int n = 0;
    double hh = 0, yy = 0;
    for (int c : list) {
        if (known && !known[c]) continue;
        const float s = p.pilotSign[c];
        zr[n] = s * (yr_[c] * hr[c] + yi_[c] * hi[c]);
        zi[n] = s * (yi_[c] * hr[c] - yr_[c] * hi[c]);
        w[n] = hr[c] * hr[c] + hi[c] * hi[c];
        hh += w[n]; yy += yr_[c] * yr_[c] + yi_[c] * yi_[c];
        k[n++] = (float)(c - kEdge);
    }
    Fit best;
    if (n < 8 || hh <= 0 || yy <= 0) return best;
    const auto line = [&](double slope) {   // a straight line of phase over the carriers, near the given slope
        double turn = 0, sr = 0, si = 0;
        for (int round = 0; round < 3; round++) {
            sr = si = 0;
            double a = 0, b = 0, d = 0, u = 0, v = 0;
            for (int i = 0; i < n; i++) {
                const double t = turn + slope * k[i], c = std::cos(t), s = std::sin(t), r = zr[i] * c + zi[i] * s, q = zi[i] * c - zr[i] * s;
                sr += r; si += q;
                a += w[i]; b += w[i] * k[i]; d += w[i] * k[i] * k[i]; u += q; v += q * k[i];
            }
            if (round == 0) { turn = std::atan2(si, sr); continue; }
            if (round == 2) break;
            const double det = a * d - b * b;
            if (det > 0) { turn += (u * d - v * b) / det; slope += (v * a - u * b) / det; }
        }
        Fit f;
        f.turn = turn; f.delay = -slope * kFft / kTau;
        f.match = sr > 0 ? (float)(sr * sr / (hh * yy)) : 0.f;
        f.gain = (float)(sr / hh / kPilotLevel);
        return f;
    };
    best = line(0);
    if (best.match < 0.8f) {   // perhaps a jump of a few samples: the slope from neighbours 32 carriers apart
        double r = 0, q = 0;
        for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++) if (std::fabs(k[i] - k[j]) == 32) {   // the list falls
            r += zr[i] * zr[j] + zi[i] * zi[j];
            q += zi[i] * zr[j] - zr[i] * zi[j];
        }
        const Fit g = line(std::atan2(q, r) / 32);
        if (g.match > best.match) best = g;
    }
    return best;
}

void Receiver::interpolate() {
    const Tables& t = tables();
    float a[128], b[128];
    const int n = (int)t.comb.size();
    for (int i = 0; i < n; i++) { a[i] = pilR_[t.comb[(size_t)i]]; b[i] = pilI_[t.comb[(size_t)i]]; }
    for (int c = 0; c < kCarriers; c++) {
        const float* w = t.weight[c];
        const float* x = a + t.first[c];
        const float* y = b + t.first[c];
        V4 r{}, q{};
        for (int i = 0; i < kTaps; i += 4) { const V4 wi = load4(w + i); r += wi * load4(x + i); q += wi * load4(y + i); }
        hr_[c] = sum4(r);
        hi_[c] = sum4(q);
    }
    float sum = 0;
    for (int c = 0; c < kCarriers; c++) sum += iw_[c] = hr_[c] * hr_[c] + hi_[c] * hi_[c];
    h2_ = sum / kCarriers + 1e-30f;
    const float least = 1e-4f * sum / kCarriers + 1e-30f;
    for (int c = 0; c < kCarriers; c++) iw_[c] = 1 / std::max(iw_[c], least);
}

Receiver::Kind Receiver::symbol() {
    const Plan& p = plan();
    const Tables& t = tables();
    const int ph = (int)((-abs_) & 3);
    const int64_t from = pos_ + kGuard - kBack;
    bool hit = false;
    for (const auto& d : damage_) hit |= d.first < from + kFft && d.second > from;
    {
        DECT2_STAGE("hdzero.transform");
        spectrum(&nat_[(size_t)(from - natBase_)], t_.swapped, -phase_, -turn_, re_, im_);
        std::memcpy(yr_, re_ + kFft - kEdge, kEdge * sizeof(float)); std::memcpy(yr_ + kEdge, re_, (kEdge + 1) * sizeof(float));
        std::memcpy(yi_, im_ + kFft - kEdge, kEdge * sizeof(float)); std::memcpy(yi_ + kEdge, im_, (kEdge + 1) * sizeof(float));
        const double slope = kTau * (kMiddle + tau_) / kFft;
        turnSplit(yr_, yi_, kCarriers, -slope * kEdge, slope);
    }
    phase_ = std::fmod(phase_ + turn_ * kSymbol, kTau);
    float pw[4] = {};
    for (int c = 0; c + 4 <= kCarriers; c += 4) for (int j = 0; j < 4; j++) pw[j] += yr_[c + j] * yr_[c + j] + yi_[c + j] * yi_[c + j];
    const float power = pw[0] + pw[1] + pw[2] + pw[3];
    if (hit || power < 1e-3f * power_ || !(power > 0)) { clockGap_ = true; link(false); return Kind::Lost; }

    DECT2_STAGE("hdzero.track");
    if (boot_ == 0) {
        for (int c : p.pilots[ph]) { pilR_[c] = yr_[c] * p.pilotSign[c] / kPilotLevel; pilI_[c] = yi_[c] * p.pilotSign[c] / kPilotLevel; seen_[c] = 1; }
        boot_ = 1; power_ = power; err_ = 0.05f; clockGap_ = true;
        link(false);
        return Kind::Lost;
    }
    const Fit f = boot_ < kBoot ? fit(pilR_, pilI_, seen_) : fit(hr_, hi_, nullptr);
    const float bad = 1 - f.match;
    if (bad > 0.5f || (boot_ >= kBoot && bad > 0.1f + 4 * err_)) {
        clockGap_ = true;
        badRun_++;
        if (boot_ < kBoot) { boot_ = 0; std::memset(seen_, 0, sizeof seen_); }
        link(false);
        return Kind::Lost;
    }
    badRun_ = 0;
    noise_ = std::max({bad, err_, 1e-5f});
    err_ += 0.05f * (bad - err_);
    power_ += 0.1f * (power - power_);
    turnSplit(yr_, yi_, kCarriers, -f.turn + f.delay * kTau / kFft * -kEdge, f.delay * kTau / kFft);
    phase_ += f.turn;
    if (!clockGap_) turn_ += 0.1 * f.turn / kSymbol;   // not from the first symbol after a gap
    clockGap_ = false;
    tau_ += f.delay;
    tauSum_ += tau_;
    if (++tauN_ == 8) {   // the resampler follows the transmitter's clock
        const double d = tauSum_ / 8;
        tauSum_ = 0; tauN_ = 0;
        ppm_ = std::clamp(ppm_ - 4.7e-7 * d, -200e-6, 200e-6);
        rs_.setStep(step0_ / (1 + std::clamp(ppm_ - 1.5e-5 * d, -250e-6, 250e-6)));
        t_.clockPpm = ppm_ * 1e6;
        t_.offsetHz = (t_.swapped ? -1 : 1) * turn_ / kTau * kBandRate[band_];
    }
    if (std::fabs(tau_) > 2.5) { const int m = (int)std::lround(tau_); pos_ += m; tau_ -= m; phase_ += turn_ * m; }

    Kind kind = Kind::Lost;
    if (boot_ >= kBoot) {
        const float g = 1 / std::max(f.gain, 1e-3f);
        float explainedS = 0, explainedF = 0, hh = 0, yy = 0;
        for (int s = 0; s < 8; s++) {
            V4 sr{}, si{}, fr{}, fi{}, wh{}, wy{};
            const int a = t.segment[s], b = t.segment[s + 1];
            int c = a;
            for (; c + 4 <= b; c += 4) {
                const V4 ar = load4(yr_ + c), ai = load4(yi_ + c), br = load4(hr_ + c), bi = load4(hi_ + c);
                const V4 zr = ar * br + ai * bi, zi = ai * br - ar * bi, iw = load4(iw_ + c), always = load4(t.always + c);
                store4(xr_ + c, zr * iw * g); store4(xi_ + c, zi * iw * g);
                const V4 sy = load4(t.sync + c), fl = load4(t.fill + c);
                sr += zr * sy; si += zi * sy; fr += zr * fl; fi += zi * fl;
                wh += always * (br * br + bi * bi); wy += always * (ar * ar + ai * ai);
            }
            for (; c < b; c++) {
                const float zr = yr_[c] * hr_[c] + yi_[c] * hi_[c], zi = yi_[c] * hr_[c] - yr_[c] * hi_[c];
                xr_[c] = zr * iw_[c] * g; xi_[c] = zi * iw_[c] * g;
                sr[0] += zr * t.sync[c]; si[0] += zi * t.sync[c]; fr[0] += zr * t.fill[c]; fi[0] += zi * t.fill[c];
                wh[0] += t.always[c] * (hr_[c] * hr_[c] + hi_[c] * hi_[c]); wy[0] += t.always[c] * (yr_[c] * yr_[c] + yi_[c] * yi_[c]);
            }
            explainedS += std::hypot(sum4(sr), sum4(si)); explainedF += std::hypot(sum4(fr), sum4(fi));
            hh += sum4(wh); yy += sum4(wy);
        }
        explainedS *= explainedS / (hh * yy); explainedF *= explainedF / (hh * yy);
        kind = std::max(explainedS, explainedF) < 0.06f ? Kind::Picture : explainedS > explainedF ? Kind::Sync : Kind::Fill;
    }
    for (int c : p.pilots[ph]) {
        const float s = p.pilotSign[c] / kPilotLevel, a = seen_[c] ? 0.3f : 1.f;
        pilR_[c] = seen_[c] ? pilR_[c] + a * (yr_[c] * s - pilR_[c]) : yr_[c] * s;
        pilI_[c] = seen_[c] ? pilI_[c] + a * (yi_[c] * s - pilI_[c]) : yi_[c] * s;
        seen_[c] = 1;
    }
    if (boot_ < kBoot) { if (++boot_ == kBoot) interpolate(); }
    else if (ph == 0) interpolate();
    if (kind == Kind::Picture && (!measured_ || ++sinceMeasure_ >= 8)) measure(ph);
    link(kind != Kind::Lost);
    return kind;
}

// Which levels the cells have, and how well they fit
void Receiver::measure(int phase) {
    static const float in[2] = {1 / std::sqrt(5.f), 1 / std::sqrt(10.f)}, out[2] = {2 / std::sqrt(5.f), 3 / std::sqrt(10.f)};
    const auto& list = plan().cells[phase];
    float e[2] = {};
    t_.constellation.resize(512);
    for (size_t i = 0; i < 512; i++) {
        const int c = list[i * 823 / 512];
        t_.constellation[i] = cf32(xr_[c], xi_[c]);
        for (const float v : {std::fabs(xr_[c]), std::fabs(xi_[c])})
            for (int h = 0; h < 2; h++) { const float d = v > 0.5f * (in[h] + out[h]) ? v - out[h] : v - in[h]; e[h] += d * d; }
    }
    const float a = measured_ ? 0.1f : 1.f;
    e2_ += a * (e[0] / 512 - e2_); e3_ += a * (e[1] / 512 - e3_);
    if (!measured_) t_.levelRatio = e2_ <= e3_ ? 2 : 3;
    else if (std::min(e2_, e3_) < 0.9f * std::max(e2_, e3_)) t_.levelRatio = e2_ < e3_ ? 2 : 3;
    t_.merDb = -10 * std::log10((t_.levelRatio == 2 ? e2_ : e3_) + 1e-9f);
    measured_ = true; sinceMeasure_ = 0;
}

void Receiver::link(bool good) {
    for (int k : kLinkCarriers)
        for (const float v : {xr_[k + kEdge], xi_[k + kEdge]}) soft_.push_back(good ? (int8_t)std::clamp(v * 19.8f, -31.f, 31.f) : (int8_t)0);
    if (soft_.size() < 6 * 64) return;
    DECT2_STAGE("hdzero.link");
    words_.clear(); bits_.clear(); packets_.clear();
    viterbi_.push(soft_.data(), soft_.size() / 2, words_);
    soft_.clear();
    for (uint64_t w : words_) for (int b = 63; b >= 0; b--) bits_.push_back((uint8_t)(w >> b & 1));
    deframer_.push(bits_.data(), bits_.size(), packets_);
    t_.badPackets = deframer_.badPackets();
    for (const Packet& p : packets_) {
        Status s;
        TextRow r;
        if (parseStatus(p, s)) { statusFormat_ = s.format; if (onStatus) onStatus(s); }
        else if (parseTextRow(p, r) && onText) onText(r);
    }
}

// ---- frames ----

void Receiver::openFrame(int64_t sync) {
    open_ = true; startLost_ = pendingLost_ = false;
    sync_ = sync; lastSync_ = abs_;
    rows_.clear(); rowCells_.clear(); rowRel_.clear(); lostAbs_.clear();
    gapAt_ = -1;
    number_++;
}

void Receiver::frame(Kind k) {
    DECT2_STAGE("hdzero.cells");
    switch (k) {
    case Kind::Sync:
        closeFrame(true);
        openFrame(abs_);
        t_.state = Telemetry::State::Locked;
        fillRun_ = 0;
        break;
    case Kind::Fill:
        // a long run of fill without its sync symbol: that one was lost
        if (++fillRun_ == 8 && abs_ - lastSync_ > 200) { closeFrame(false); openFrame(-1); }
        if (fillRun_ >= 2) pendingLost_ = false;
        break;
    case Kind::Picture: {
        fillRun_ = 0;
        if (!open_) break;
        if (rows_.empty() && pendingLost_) startLost_ = true;
        if (startLost_ || rows_.size() > 1000) break;
        const int ph = (int)((-abs_) & 3);
        const Plan& p = plan();
        const float mid = t_.levelRatio == 2 ? 1.5f / std::sqrt(5.f) : 2 / std::sqrt(10.f);
        uint8_t q[kCarriers + 7];
        for (int c = 0; c < kCarriers; c++)
            q[c] = (uint8_t)((xr_[c] > 0) | (xi_[c] > 0) << 1 | (std::fabs(xr_[c]) > mid) << 2 | (std::fabs(xi_[c]) > mid) << 3);
        // each carrier's SNR: pilots are 16/9 of the cell power. log2 from the float's own bits is within 0.3 dB
        uint8_t w[kCarriers];
        const float share = 9 / (16 * noise_ * h2_);
        for (int c = 0; c < kCarriers; c++) {
            const float v = (hr_[c] * hr_[c] + hi_[c] * hi_[c]) * share + 1e-20f;
            int32_t bits;
            std::memcpy(&bits, &v, 4);
            w[c] = (uint8_t)std::clamp(30.103f * ((float)bits * 0x1p-23f - 126.94f) - 24, 32.f, 255.f);   // never below 32: a received cell is not a lost one
        }
        const size_t at = rowCells_.size();
        rowCells_.resize(at + kMaxCells);
        uint8_t* o = &rowCells_[at];
        const auto& list = p.cells[ph];
        for (size_t n = 0; n < list.size(); n++) o[n] = q[list[n]] ^ p.scramble[n];
        rowRel_.resize(at + kMaxCells);
        for (size_t n = 0; n < list.size(); n++) rowRel_[at + n] = w[list[n]];
        rows_.push_back({abs_, ph});
        break;
    }
    case Kind::Lost:
        fillRun_ = 0;
        if (!open_) break;
        if (rows_.empty()) pendingLost_ = true;
        else lostAbs_.push_back(abs_);
        break;
    }
}

// By the status packet where the frame agrees with it, else by the length of the frame, the number of picture symbols and where they begin
const Mode* Receiver::identify(int64_t period, int64_t start, int rows) const {
    const Mode* said = statusFormat_ >= 0 ? modeOfStatus((uint8_t)statusFormat_) : nullptr;
    const Mode* now = modeOf(t_.mode);
    const Mode* best = nullptr;
    double least = 1e9;
    for (const Mode& m : kModes) {
        if (m.narrow != (band_ == 1)) continue;
        if (period != m.frameSymbols && period != m.frameSymbols + 1) continue;
        if (said == &m) return said;
        const double d = std::abs(rows - (int)std::ceil(m.cells() / 823.25)) + (start >= 0 && m.id != ModeId::P960x60 ? 0.2 * (double)std::abs(start - m.pictureStart) : 0) + (now == &m ? 0 : 1);
        if (d < least) { least = d; best = &m; }
    }
    return best;
}

void Receiver::closeFrame(bool bySync) {
    if (!open_ || startLost_ || rows_.empty()) { open_ = false; return; }
    open_ = false;
    int64_t period = bySync && sync_ >= 0 ? abs_ - sync_ : -1;
    const Mode* m = modeOf(t_.mode);
    if (gapAt_ >= 0) {   // the pilots gave the length of the gap modulo 4, the known length of the frame gives the rest
        int64_t add = -1;
        if (m && period > 0) for (int64_t a = 0; period + a <= m->frameSymbols + 1; a += 4) if (period + a >= m->frameSymbols) add = a;
        if (add < 0) {   // no telling: only what came before the gap has a place
            while (!rows_.empty() && rows_.back().abs >= gapAt_) rows_.pop_back();
            if (rows_.empty()) return;
            period = -1;
        } else {
            for (Row& r : rows_) if (r.abs >= gapAt_) r.abs += add;
            for (int64_t& l : lostAbs_) if (l >= gapAt_) l += add;
            for (int64_t a = gapAt_; a < gapAt_ + add; a++) lostAbs_.push_back(a);
            std::sort(lostAbs_.begin(), lostAbs_.end());
            period += add;
        }
    }
    if (period > 0 && (lostAbs_.empty() || !m))
        if (const Mode* n = identify(period, rows_.front().abs - sync_, (int)rows_.size())) m = n;
    if (!m || m->narrow != (band_ == 1)) return;
    t_.mode = m->id;

    const int total = m->cells(), unit = m->cellsPerUnit, cut = m->id == ModeId::P540x60 ? total - 15 * unit : total;
    // the picture takes this many symbols (540p60 sometimes less)
    const auto cellsOf = [](int64_t abs) { return ((-abs) & 3) == 3 ? 824 : 823; };
    int need = 0;
    for (int got = 0; got < total; need++) got += cellsOf(rows_.front().abs + need);
    int needCut = 0;
    for (int got = 0; got < cut; needCut++) got += cellsOf(rows_.front().abs + needCut);
    const int64_t firstLost = lostAbs_.empty() ? INT64_MAX : lostAbs_.front(), lastRow = rows_.back().abs;
    int inner = 0;
    for (int64_t l : lostAbs_) inner += l < lastRow;
    const bool tailLost = !lostAbs_.empty() && lostAbs_.back() > lastRow;
    const int count = (int)rows_.size() + inner;
    // symbols after a gap have a certain place only if all lost ones carried picture: then the number of symbols is exactly right
    const bool certain = inner == 0 || (bySync && !tailLost && count == need && (need == needCut || count != needCut));

    picture_.assign((size_t)total, 0);
    rel_.assign((size_t)total, 0);   // stays 0 where nothing is put
    Picture p;
    p.mode = m; p.number = number_;
    int64_t at = 0;
    size_t l = 0;
    int filled = 0;
    for (size_t i = 0; i < rows_.size(); i++) {
        if (!certain && rows_[i].abs > firstLost) break;
        const int64_t from = at;
        for (; l < lostAbs_.size() && lostAbs_[l] < rows_[i].abs; l++) at += cellsOf(lostAbs_[l]);
        if (at > from && from < total) p.lost.push_back({(int)from, (int)std::min<int64_t>(at, total)});
        const int n = rows_[i].phase == 3 ? 824 : 823;
        if (at < total) std::memcpy(&picture_[(size_t)at], &rowCells_[i * kMaxCells], (size_t)std::min<int64_t>(n, total - at));
        if (at < total) std::memcpy(&rel_[(size_t)at], &rowRel_[i * kMaxCells], (size_t)std::min<int64_t>(n, total - at));
        at += n;
        filled = (int)std::min<int64_t>(at, total);
    }
    p.sent = filled < total && filled >= cut && lostAbs_.empty() ? cut : total;   // 540p60: the end of the last row was not sent
    if (filled < p.sent) p.lost.push_back({filled, p.sent});
    else if (p.sent < total) { std::fill(picture_.begin() + p.sent, picture_.end(), (uint8_t)0); std::fill(rel_.begin() + p.sent, rel_.end(), (uint8_t)0); }
    p.valid = p.sent;
    for (const auto& s : p.lost) p.valid -= s.second - s.first;
    const int rows = (int)rows_.size();
    p.whole = p.lost.empty() && lostAbs_.empty() && period > 0 && (rows == need || (need != needCut && rows >= needCut && rows <= need));
    p.cells = picture_.data();
    p.reliability = rel_.data();
    t_.pictures++;
    if (p.whole) t_.wholePictures++;
    if (onPicture) onPicture(p);
}

} // namespace dect2::hdzero
