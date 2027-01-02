// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See wbhf_eq.h. Lags: tap m of the channel is the delay m / 2 - early_ symbols.
#include "dect2/wbhf/wbhf_eq.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

namespace dect2::wbhf {
namespace {

using cd = std::complex<double>;
typedef float V4f __attribute__((vector_size(16)));
typedef int32_t V4i __attribute__((vector_size(16)));
inline V4f get(const float* p) { V4f v; std::memcpy(&v, p, 16); return v; }
inline void put(float* p, V4f v) { std::memcpy(p, &v, 16); }
inline V4f all(float x) { return V4f{x, x, x, x}; }

// sum of conj(a) b
inline void dotConj(const float* ar, const float* ai, const float* br, const float* bi, int n, float& re, float& im) {
    V4f r = {}, i = {};
    int k = 0;
    for (; k + 4 <= n; k += 4) {
        const V4f xr = get(ar + k), xi = get(ai + k), yr = get(br + k), yi = get(bi + k);
        r += xr * yr + xi * yi;
        i += xr * yi - xi * yr;
    }
    re = r[0] + r[1] + r[2] + r[3]; im = i[0] + i[1] + i[2] + i[3];
    for (; k < n; k++) { re += ar[k] * br[k] + ai[k] * bi[k]; im += ar[k] * bi[k] - ai[k] * br[k]; }
}

// v -= four columns times one factor each
inline void take4(float* vr, float* vi, const float* const* lr, const float* const* li, const float* fr, const float* fi, int n) {
    for (int k = 0; k < n; k += 4) {
        V4f a = get(vr + k), b = get(vi + k);
        for (int c = 0; c < 4; c++) {
            const V4f x = get(lr[c] + k), y = get(li[c] + k), r = all(fr[c]), i = all(fi[c]);
            a = a - x * r + y * i;
            b = b - x * i - y * r;
        }
        put(vr + k, a); put(vi + k, b);
    }
}

// e^x for -80 <= x <= 0, to about 1e-3
inline V4f expNeg(V4f x) {
    const V4f t = x * all(1.44269504f) + all(127.f);
    const V4i n = __builtin_convertvector(t, V4i);
    const V4f f = t - __builtin_convertvector(n, V4f);
    const V4f m = all(1.f) + f * (all(0.6951786f) + f * (all(0.2276f) + f * all(0.0772214f)));
    const V4i bits = n << 23;
    V4f p; std::memcpy(&p, &bits, 16);
    return p * m;
}

constexpr double kSpread[] = {0.05, 0.15, 0.35, 0.7, 1.2, 2, 3.5, 6};   // Hz, two standard deviations of the Doppler spectrum

double alike(double spread, double seconds) { const double a = math::kPi * spread / 2 * seconds; return std::exp(-2 * a * a); }

}   // namespace

// ---- TapTrack ----
namespace eq {

void TapTrack::configure(int taps, int window, double dt) {
    taps_ = taps; cap_ = std::clamp(window, 2, kMax); dt_ = dt;
    stride_ = (taps + 7) & ~3;
    h_.assign((size_t)(2 * stride_ * cap_), 0.f);
    prof_.assign((size_t)taps, 0.f);
    cls_.assign((size_t)taps, -1);
    inv_.assign((size_t)(kRates * kClasses * kMax * kMax), 0.0);
    have_.assign((size_t)(kRates * kClasses), 0);
    reset();
}

void TapTrack::reset() {
    n_ = head_ = 0; noise_ = signal_ = seen_ = 0; rate_ = 2; lo_ = hi_ = 0;
    std::fill(prof_.begin(), prof_.end(), 0.f);
    std::fill(std::begin(cost_), std::end(cost_), 0.0);
}

float* TapTrack::push() {
    if (n_ == cap_) head_ = (head_ + 1) % cap_; else n_++;
    return row(n_ - 1);
}

double TapTrack::fadingHz() const { return kSpread[rate_]; }

void TapTrack::learn() {
    const float *re = row(n_ - 1), *im = re + stride_;
    seen_ += 1;
    const float a = (float)std::max(1 / seen_, dt_ / 2);   // 2 s
    for (int m = 0; m < taps_; m++) prof_[(size_t)m] += a * (re[m] * re[m] + im[m] * im[m] - prof_[(size_t)m]);
}

void TapTrack::moveTaps(int by) {
    std::vector<float> p(prof_.size(), 0.f);
    for (int m = 0; m < taps_; m++) if (m + by >= 0 && m + by < taps_) p[(size_t)m] = prof_[(size_t)(m + by)];
    prof_ = p;
}

// the inverse of (correlation in time + noise / signal)
const double* TapTrack::inverse(int rate, int cls) {
    if (inverseFor_ != n_) { inverseFor_ = n_; std::fill(have_.begin(), have_.end(), (uint8_t)0); }
    double* a = &inv_[(size_t)((rate * kClasses + cls) * kMax * kMax)];
    if (uint8_t& have = have_[(size_t)(rate * kClasses + cls)]; !have) {
        have = 1;
        const double load = std::pow(10, -0.3 * (cls - 3));
        for (int i = 0; i < n_; i++) for (int j = 0; j < n_; j++) a[i * n_ + j] = alike(kSpread[rate], (i - j) * dt_) + (i == j ? load : 0);
        for (int p = 0; p < n_; p++) {   // Gauss-Jordan in place; positive definite, no pivots needed
            const double d = 1 / a[p * n_ + p];
            a[p * n_ + p] = 1;
            for (int j = 0; j < n_; j++) a[p * n_ + j] *= d;
            for (int i = 0; i < n_; i++) if (i != p) {
                const double f = a[i * n_ + p];
                a[i * n_ + p] = 0;
                for (int j = 0; j < n_; j++) a[i * n_ + j] -= f * a[p * n_ + j];
            }
        }
    }
    return a;
}

void TapTrack::fit(bool first) {
    const double span = std::min(seen_, 4 / dt_), need = 4 * noise_ / std::sqrt(std::max(span, 1.0));
    lo_ = taps_; hi_ = -1; signal_ = centroid_ = 0;
    for (int m = 0; m < taps_; m++) {
        const double l = prof_[(size_t)std::max(m - 1, 0)], r = prof_[(size_t)std::min(m + 1, taps_ - 1)], own = prof_[(size_t)m] - noise_;
        const double near = (l + r + prof_[(size_t)m]) / 3 - noise_;
        if (near <= need && own <= need) { cls_[(size_t)m] = -1; continue; }
        const double s = std::max(own, 0.1 * near);
        cls_[(size_t)m] = (int8_t)std::clamp((int)std::lround(10 * std::log10(s / std::max(noise_, 1e-30)) / 3) + 3, 0, kClasses - 1);
        lo_ = std::min(lo_, m); hi_ = m; signal_ += std::max(own, 0.0); centroid_ += std::max(own, 0.0) * m;
    }
    if (hi_ < 0) {   // nothing stands out: the strongest tap
        const int m = (int)(std::max_element(prof_.begin(), prof_.end()) - prof_.begin());
        lo_ = hi_ = m; cls_[(size_t)m] = 0; signal_ = 1e-3 * prof_[(size_t)m]; centroid_ = signal_ * m;
    }
    centroid_ = signal_ > 0 ? centroid_ / signal_ : (lo_ + hi_) / 2.0;
    if (n_ < 3) return;

    for (double& c : cost_) c *= first ? 0 : 0.85;
    double rss[kRates] = {}, dof[kRates] = {}, quiet = 0, quietDof = 0;
    for (int m = 0; m < taps_; m++) {
        double yr[kMax], yi[kMax];
        for (int i = 0; i < n_; i++) { const float* p = row(i) + m; yr[i] = p[0]; yi[i] = p[stride_]; }
        if (cls_[(size_t)m] < 0) { for (int i = 0; i < n_; i++) quiet += yr[i] * yr[i] + yi[i] * yi[i]; quietDof += n_; continue; }
        const double load = std::pow(10, -0.3 * (cls_[(size_t)m] - 3));
        for (int c = 0; c < kRates; c++) {
            const double* a = inverse(c, cls_[(size_t)m]);
            for (int i = 0; i < n_; i++) {
                double r = 0, q = 0;
                for (int j = 0; j < n_; j++) { r += a[i * n_ + j] * yr[j]; q += a[i * n_ + j] * yi[j]; }
                const double d = a[i * n_ + i], e = r * r + q * q;
                cost_[c] += e / (d * d);          // the estimate against what the others say about it
                rss[c] += e * load * load; dof[c] += load * d;
            }
        }
    }
    rate_ = (int)(std::min_element(std::begin(cost_), std::end(cost_)) - std::begin(cost_));
    const double now = (rss[rate_] + quiet) / std::max(dof[rate_] + quietDof, 1e-9);
    noise_ = first ? now : noise_ + std::min(1.0, 3 * dt_) * (now - noise_);
}

double TapTrack::channel(double t, float* re, float* im) {
    double w[kClasses][kMax], left[kClasses], at[kMax], sum = 0;
    bool have[kClasses] = {};
    for (int i = 0; i < n_; i++) at[i] = alike(kSpread[rate_], (t - i) * dt_);
    std::fill(re, re + taps_, 0.f); std::fill(im, im + taps_, 0.f);
    for (int m = lo_; m <= hi_; m++) {
        const int c = cls_[(size_t)m];
        if (c < 0) continue;
        if (!have[c]) {
            have[c] = true; left[c] = 1;
            const double* a = inverse(rate_, c);
            for (int i = 0; i < n_; i++) {
                w[c][i] = 0;
                for (int j = 0; j < n_; j++) w[c][i] += a[i * n_ + j] * at[j];
                left[c] -= w[c][i] * at[i];
            }
        }
        double r = 0, q = 0;
        for (int i = 0; i < n_; i++) { const float* p = row(i) + m; r += w[c][i] * p[0]; q += w[c][i] * p[stride_]; }
        re[m] = (float)r; im[m] = (float)q;
        sum += std::max(left[c], 0.0) * noise_ * std::pow(10, 0.3 * (c - 3));
    }
    return sum;
}

void Carrier::turn(const cf32* x, size_t n, double sampleRate, float* re, float* im) {
    for (size_t i = 0; i < n; i += 64) {
        const size_t m = std::min<size_t>(64, n - i);
        const double w = -2 * math::kPi * (hz + rate * (double)m / 2 / sampleRate) / sampleRate;
        const cf32 step((float)std::cos(w), (float)std::sin(w));
        cf32 r((float)std::cos(phase), (float)std::sin(phase));
        for (size_t k = 0; k < m; k++) {
            const cf32 v = x[i + k];
            re[i + k] = v.real() * r.real() - v.imag() * r.imag();
            im[i + k] = v.real() * r.imag() + v.imag() * r.real();
            r = cf32(r.real() * step.real() - r.imag() * step.imag(), r.real() * step.imag() + r.imag() * step.real());
        }
        phase = std::remainder(phase + w * (double)m, 2 * math::kPi);
        hz += rate * (double)m / sampleRate;
    }
}

}   // namespace eq

// ---- Equalizer ----
bool Equalizer::configure(const Mode& m, const TableOptions& o) {
    BlockCodec c;
    if (m.wid == 0 || !c.configure(m)) return false;
    mode_ = m;
    u_ = c.waveformRow().u; k_ = c.waveformRow().k;
    rate_ = c.bandwidthRow().symbolRate;
    frameSec_ = (u_ + k_) / rate_;
    const Probe& p = *probe(k_);
    base_ = p.base;
    window_ = std::min(k_ - base_ + 1, base_);

    // The sequence whose cyclic correlation with the base is one at delay 0 and nothing elsewhere: the base itself but for 13 and 19 symbols.
    const auto b = probeBase(base_, o);
    std::vector<cd> key((size_t)base_), turn((size_t)base_);
    for (int i = 0; i < base_; i++) turn[(size_t)i] = std::polar(1.0, 2 * math::kPi * i / base_);
    for (int f = 0; f < base_; f++) {
        cd s = 0;
        for (int i = 0; i < base_; i++) s += cd(b[(size_t)i]) * std::conj(turn[(size_t)(f * i % base_)]);
        const cd q = s / std::max(std::norm(s), 1e-3);
        for (int i = 0; i < base_; i++) key[(size_t)i] += q * turn[(size_t)(f * i % base_)];
    }
    double e = 0;
    for (const cd& q : key) e += std::norm(q / (double)base_);
    sampleNoise_ = 1 / e;
    for (int mk = 0; mk < 2; mk++) {
        key_[mk].resize((size_t)(2 * k_)); known_[mk].resize((size_t)(2 * k_));
        const auto s = miniProbe(k_, mk == 1, o);
        for (int i = 0; i < k_; i++) {
            const cd q = key[(size_t)((i + (mk ? p.shift : 0)) % base_)] / (double)base_;
            key_[mk][(size_t)i] = (float)q.real(); key_[mk][(size_t)(k_ + i)] = (float)q.imag();
            known_[mk][(size_t)i] = s[(size_t)i].real(); known_[mk][(size_t)(k_ + i)] = s[(size_t)i].imag();
        }
    }
    keep_ = std::clamp(2 * (int)std::lround(0.36 / frameSec_), 6, 12);
    taps_.configure(2 * window_, keep_, frameSec_);
    re_.assign((size_t)(2 * (k_ + (keep_ - 1) * (u_ + k_)) + 8), 0.f); im_ = re_;
    marked_.assign((size_t)keep_, 0);

    const size_t knots = (size_t)kMaxKnots + 1, taps = (size_t)taps_.stride();
    hr_.assign(knots * taps, 0.f); hi_ = hr_;
    colStride_ = (window_ + 12) & ~3;
    gr_.assign(knots * (size_t)colStride_, 0.f); gi_ = gr_;
    nu_.assign(knots, 0.f);
    lr_.assign((size_t)u_ * (size_t)colStride_, 0.f); li_ = lr_;
    d_.assign((size_t)u_, 0.f);
    zr_.assign((size_t)(u_ + colStride_), 0.f); zi_ = mr_ = mi_ = mv_ = zr_;
    eq_.assign((size_t)u_, cf32()); var_.assign((size_t)u_, 0.f); found_ = var_;

    ptr_.clear(); pti_.clear(); turn_.clear();
    const Mod mod = c.waveformRow().mod;
    const auto points = constellation(mod);
    const auto psk = constellation(Mod::Psk8);
    const int bits = bitsPerSymbol(mod);
    const bool isPsk = mod <= Mod::Psk8;
    for (int v = 0; v < 1 << bits; v++) {
        const cf32 q = isPsk ? psk[(size_t)(v * (8 >> bits))] : points[(size_t)v] * unitPowerScale(mod);
        ptr_.push_back(q.real()); pti_.push_back(q.imag());
    }
    while (ptr_.size() & 3) { ptr_.push_back(1e3f); pti_.push_back(1e3f); }
    DataScrambler s;
    for (int i = 0; i < u_; i++) turn_.push_back(isPsk ? psk[(size_t)s.next(3)] : cf32(1, 0));
    reset();
    return true;
}

void Equalizer::reset() {
    probes_ = out_ = 0; index_ = 0; begun_ = finished_ = false;
    early_ = window_ / 2; level_ = 0; trust_ = 1;
    taps_.reset(); nco_ = {}; track_ = {};
}

int Equalizer::delayFrames() const { return keep_ / 2 - 1; }

void Equalizer::append(const cf32* y, int symbols, bool marked) {
    const int f = 2 * (u_ + k_);
    if (probes_ == keep_) {
        const size_t left = (size_t)(2 * k_ + (keep_ - 2) * f);
        std::memmove(re_.data(), re_.data() + f, left * sizeof(float));
        std::memmove(im_.data(), im_.data() + f, left * sizeof(float));
        std::copy(marked_.begin() + 1, marked_.end(), marked_.begin());
        probes_--; out_--;
    }
    const size_t at = probes_ ? (size_t)(2 * k_ + (probes_ - 1) * f) : 0;
    nco_.turn(y, (size_t)(2 * symbols), 2 * rate_, &re_[at], &im_[at]);
    marked_[(size_t)probes_++] = marked;
}

void Equalizer::start(const cf32* probe, bool marked) { reset(); append(probe, k_, marked); }

void Equalizer::push(const cf32* frame, bool marked) {
    if (!probes_ || finished_) return;
    append(frame, u_ + k_, marked);
    if (!begun_) { if (probes_ == keep_) begin(); return; }
    taps_.push();
    estimate(probes_ - 1);
    follow();
    taps_.learn();
    taps_.fit(false);
    const double off = (taps_.first() + taps_.last()) / 4.0 - window_ / 2.0;   // keep the paths in the middle of the window
    const int by = off > 1 ? 1 : off < -1 ? -1 : 0;
    if (by && early_ - by >= 0 && early_ - by < window_) {
        early_ -= by;
        taps_.moveTaps(2 * by);
        for (int i = 0; i < probes_; i++) estimate(i);
        taps_.fit(false);
    }
}

void Equalizer::finish() {
    if (probes_ > 1 && !begun_) begin();
    finished_ = true;
}

// Probe i against the known symbols, over the one stretch of `base_` symbols that no data reach from either side.
void Equalizer::estimate(int i) {
    const float* q = key_[marked_[(size_t)i]].data();
    float *hr = taps_.row(i), *hi = hr + taps_.stride(), yr[2][300], yi[2][300];
    const size_t at = (size_t)(2 * (i * (u_ + k_) + window_ - 1 - early_));
    for (int t = 0; t < base_; t++) for (int e = 0; e < 2; e++) { yr[e][t] = re_[at + (size_t)(2 * t + e)]; yi[e][t] = im_[at + (size_t)(2 * t + e)]; }
    for (int j = 0; j < window_; j++) for (int e = 0; e < 2; e++) {
        const int s = window_ - 1 - j;
        dotConj(q + s, q + k_ + s, yr[e], yi[e], base_, hr[2 * j + e], hi[2 * j + e]);
    }
}

// What changed between the last two probes: carrier and delay.
void Equalizer::follow() {
    const int n = taps_.count(), s = taps_.stride();
    const float *a = taps_.row(n - 2), *b = taps_.row(n - 1);
    cd turn = 0, slope = 0;
    double steep = 0, power = 0;
    for (int m = taps_.first(); m <= taps_.last(); m++) {
        const cd x(a[m], a[s + m]), y(b[m], b[s + m]);
        turn += std::conj(x) * y; power += std::norm(y);
        if (m == 0 || m == 2 * window_ - 1) continue;
        const cd d(a[m + 1] - a[m - 1], a[s + m + 1] - a[s + m - 1]);
        slope += std::conj(d) * y; steep += std::norm(d);
    }
    level_ += std::min(1.0, frameSec_) * (power - level_);
    const double weight = std::min(1.0, std::abs(turn) / std::max(level_, 1e-30)), w = 1.5 * frameSec_;
    const double hz = std::arg(turn) / (2 * math::kPi * frameSec_) * weight;
    nco_.hz += 2 * w * hz;
    nco_.rate += w * w * hz / frameSec_;
    const double late = std::abs(turn) > 0 && steep > 0 ? -std::real(slope * std::conj(turn) / std::abs(turn)) / steep / 1.3 * weight : 0;   // 1.3: the difference over a symbol against the slope
    track_.timing += late;
    track_.advance += std::min(0.3, frameSec_) * late;
    track_.frequency = nco_.hz; track_.drift = nco_.rate;
}

// Turns everything kept by hz at the time of the middle of probe 0 and rate from there on.
void Equalizer::turnAll(double hz, double rate, double at) {
    const size_t n = (size_t)(2 * (k_ + (probes_ - 1) * (u_ + k_)));
    std::vector<cf32> x(n);
    for (size_t i = 0; i < n; i++) x[i] = cf32(re_[i], im_[i]);
    eq::Carrier c;
    c.hz = hz - rate * at; c.rate = rate;
    c.turn(x.data(), n, 2 * rate_, re_.data(), im_.data());
    nco_.hz += c.hz; nco_.rate += rate;
    nco_.phase = std::remainder(nco_.phase + c.phase, 2 * math::kPi);
    for (int i = 0; i < probes_; i++) estimate(i);
}

// The first probes together: where the paths are, carrier, noise.
void Equalizer::begin() {
    begun_ = true;
    while (taps_.count() < probes_) taps_.push();
    // the profile over one period of the probe, and the window around its paths
    std::vector<double> ring((size_t)base_, 0.0);
    const int from = (k_ - base_) / 2;
    for (int i = 0; i < probes_; i++) {
        const float* q = key_[marked_[(size_t)i]].data();
        for (int c = 0; c < base_; c++) for (int e = 0; e < 2; e++) {
            cd s = 0;
            for (int t = from; t < from + base_; t++) {
                const size_t y = (size_t)(2 * (i * (u_ + k_) + t) + e), k = (size_t)((t - c + base_) % base_);
                s += std::conj(cd(q[k], q[(size_t)k_ + k])) * cd(re_[y], im_[y]);
            }
            ring[(size_t)c] += std::norm(s);
        }
    }
    // The paths lie on a ring as long as the probe's period. Every wide gap on it may be the place where the channel ends and begins again.
    const double top = *std::max_element(ring.begin(), ring.end()), low = *std::min_element(ring.begin(), ring.end()), busy = std::max(2 * low, 0.05 * top);
    std::vector<int> windows;
    int widest = 0, widestAt = 0;
    for (int c = 0; c < base_; c++) {
        if (ring[(size_t)c] <= busy) continue;
        int gap = 1;
        while (gap < base_ && ring[(size_t)((c + gap) % base_)] <= busy) gap++;
        const double middle = std::remainder(c + (base_ + gap) / 2.0 + 0.25, base_);   // lag c stands for c and c + 1/2
        const int early = std::clamp((int)std::lround(window_ / 2.0 - 0.25 - middle), 0, window_ - 1);
        if (gap > widest) { widest = gap; widestAt = early; }
        if (gap <= base_ / 6 || gap < 3) continue;
        windows.push_back(early);
        if (base_ < 20) for (int e : {early - 1, early + 1}) if (e >= 0 && e < window_) windows.push_back(e);   // so short that every symbol counts
    }
    if (windows.empty()) windows.push_back(widestAt);
    early_ = widestAt;

    for (int i = 0; i < probes_; i++) estimate(i);
    const int s = taps_.stride(), taps = 2 * window_;
    std::vector<double> phi;
    for (int i = 1; i < probes_; i++) {
        const float *a = taps_.row(i - 1), *b = taps_.row(i);
        cd c = 0;
        for (int m = 0; m < taps; m++) c += std::conj(cd(a[m], a[s + m])) * cd(b[m], b[s + m]);
        const double p = std::arg(c), last = phi.empty() ? 0 : phi.back();
        phi.push_back(last + std::remainder(p - last, 2 * math::kPi));
    }
    const double n = (double)phi.size(), mid = (n - 1) / 2;
    double mean = 0, rise = 0, span = 0, flat = 0, bent = 0;
    for (double p : phi) mean += p / n;
    for (size_t i = 0; i < phi.size(); i++) { rise += ((double)i - mid) * (phi[i] - mean); span += ((double)i - mid) * ((double)i - mid); }
    if (span > 0) rise /= span;
    for (size_t i = 0; i < phi.size(); i++) { const double e = phi[i] - mean; flat += e * e; bent += std::pow(e - rise * ((double)i - mid), 2); }
    if (n < 5 || bent > 0.3 * flat) rise = 0;   // only a clear drift
    const double cycles = 1 / (2 * math::kPi * frameSec_);
    turnAll(mean * cycles, rise * cycles / frameSec_, (k_ / 2.0 + n / 2 * (u_ + k_)) / rate_);

    // Which gap it is shows in the data, and so does a whole turn more or less between two probes, which looks the same at the probes.
    const bool turns = std::fabs(mean) > 0.4 * math::kPi;
    const double other = (mean > 0 ? -1 : 1) / frameSec_;
    if (windows.size() > 1 || turns) {
        double best = 1e300;
        int early = early_;
        bool turned = false;
        for (int t = 0; t <= (turns ? 1 : 0); t++) {
            if (t) turnAll(other, 0, 0);
            for (int e : windows) if (const double r = settle(e); r < best) { best = r; early = e; turned = t; }
        }
        if (turns && !turned) turnAll(-other, 0, 0);
        early_ = early;
    }
    settle(early_);
    level_ = taps_.signal();
    track_.frequency = nco_.hz; track_.drift = nco_.rate;
}

// Everything that follows from the place of the window, from the probes kept; returns how badly the first data frames fit.
double Equalizer::settle(int early) {
    const int s = taps_.stride(), taps = 2 * window_, n = probes_;
    early_ = early;
    taps_.reset();
    for (int i = 0; i < n; i++) { taps_.push(); estimate(i); taps_.learn(); }
    double diff = 0;
    for (int i = 1; i < n; i++) for (int m = 0; m < 2 * s; m++) { const double d = taps_.row(i)[m] - taps_.row(i - 1)[m]; diff += d * d; }
    taps_.setNoise(std::max(diff / (2 * taps * (n - 1)), 1e-12));
    for (int i = 0; i < 4; i++) taps_.fit(true);
    double sum = 0;
    for (int a = 0; a < std::min(n - 1, 3); a++) { const double r = equalise(a); sum += r * fit_; }
    return sum;
}

bool Equalizer::next(Frame& f) {
    if (!begun_ || out_ > probes_ - 2 || (!finished_ && out_ > keep_ / 2 - 1)) return false;
    double ratio = equalise(out_), power = 0;
    for (const cf32& y : eq_) power += std::norm(y) / u_;
    // Dense constellations have a point near everything; that the frame is not the expected signal shows in its mean power.
    const double off = std::fabs(power - 1 - fit_) - 4 * (1 + fit_) / std::sqrt((double)u_);
    ratio = std::max(ratio, off / std::max(fit_, 1e-12));
    const int piece = std::clamp(u_ / 16, 16, 128);
    pieceNoise_.clear();
    for (int i = 0; i < u_; i += piece) {
        const int n = std::min(piece, u_ - i);
        double want = 0, got = 0;
        for (int k = i; k < i + n; k++) { want += var_[(size_t)k]; got += found_[(size_t)k]; }
        const double r = (got + 32 * ratio * want / n) / (want + 32 * want / n);   // the piece's own ratio leans on the one of the frame
        pieceNoise_.push_back((float)(want / n * std::max(r, 0.7)));
    }
    trust_ += 0.2 * (std::clamp(ratio, 0.8, 3.0) - trust_);
    const double noise = taps_.noise() * sampleNoise_;   // of a sample, which is also N0 / Es of a symbol
    track_.snrDb = 10 * std::log10(std::max(taps_.signal() / 1.825, 1e-12) / std::max(noise, 1e-12) * 0.8);
    track_.fadingHz = taps_.fadingHz();
    f = {index_++, eq_, pieceNoise_, piece, (float)ratio};
    out_++;
    return true;
}

// Mean and variance of symbol k given y and its noise; returns the expected distance to the symbol sent.
float Equalizer::decide(int k, float yr, float yi, float noise) {
    const cf32 t = turn_[(size_t)k];
    const V4f r = all(yr * t.real() + yi * t.imag()), i = all(yi * t.real() - yr * t.imag());
    const size_t n = ptr_.size();
    V4f d[64], low = all(1e30f);
    for (size_t p = 0; p < n; p += 4) {
        const V4f a = r - get(&ptr_[p]), b = i - get(&pti_[p]);
        d[p / 4] = a * a + b * b;
        low = d[p / 4] < low ? d[p / 4] : low;
    }
    const float least = std::min(std::min(low[0], low[1]), std::min(low[2], low[3])), g = -1 / std::max(noise, 1e-7f);
    V4f sum = {}, sr = {}, si = {}, sd = {}, sp = {};
    for (size_t p = 0; p < n; p += 4) {
        V4f x = (d[p / 4] - all(least)) * all(g);
        x = x < all(-80.f) ? all(-80.f) : x;
        const V4f w = expNeg(x), a = get(&ptr_[p]), b = get(&pti_[p]);
        sum += w; sr += w * a; si += w * b; sd += w * d[p / 4]; sp += w * (a * a + b * b);
    }
    const auto add = [](V4f v) { return v[0] + v[1] + v[2] + v[3]; };
    const float q = 1 / add(sum), mr = add(sr) * q, mi = add(si) * q;
    mr_[(size_t)k] = mr * t.real() - mi * t.imag();
    mi_[(size_t)k] = mr * t.imag() + mi * t.real();
    mv_[(size_t)k] = std::max(0.f, add(sp) * q - mr * mr - mi * mi);
    return add(sd) * q;
}

// Data frame `a` of those kept. z = H^H y; (H^H H + 2 noise) = L D L^H; forwards with L, then backwards with the decisions in place of the
// estimates. 2: the matched filter's noise fills half of the band of two samples a symbol, where it is twice as dense.
// Returns noise found / noise expected.
double Equalizer::equalise(int a) {
    const int taps = taps_.stride(), lo = taps_.first(), width = taps_.last() - lo + 1, band = std::min((width - 1) / 2, window_ - 1);
    const int knots = std::clamp((int)std::ceil(u_ / rate_ / 0.012), 1, kMaxKnots);
    const double perKnot = (double)u_ / knots, sample = taps_.noise() * sampleNoise_;
    for (int q = 0; q <= knots; q++) {
        float *hr = &hr_[(size_t)(q * taps)], *hi = &hi_[(size_t)(q * taps)], *gr = &gr_[(size_t)(q * colStride_)], *gi = &gi_[(size_t)(q * colStride_)];
        const double middle = window_ - 1 - early_ + (base_ - 1) / 2.0;   // of the stretch the probe is measured on
        const double err = taps_.channel(a + (q * perKnot + k_ + taps_.centroid() / 2 - early_ - middle) / (u_ + k_), hr, hi);
        nu_[(size_t)q] = (float)std::max(2 * (sample + err / 2), 2e-6 * taps_.signal());
        for (int d = 0; d <= band; d++) dotConj(hr + lo, hi + lo, hr + lo + 2 * d, hi + lo + 2 * d, width - 2 * d, gr[d], gi[d]);
    }
    const auto knotAt = [&](double pos, double& w) { const int q = std::clamp((int)(pos / perKnot), 0, knots - 1); w = pos / perKnot - q; return q; };

    // matched to the channel, the known symbols on both sides taken away
    const float *before = known_[marked_[(size_t)a]].data(), *after = known_[marked_[(size_t)a + 1]].data();
    const size_t base = (size_t)(2 * (k_ + a * (u_ + k_) - early_) + lo);
    for (int k = 0; k < u_; k++) {
        double w;
        const int q = knotAt(k, w);
        float r0, i0, r1, i1;
        const float *yr = &re_[base + (size_t)(2 * k)], *yi = &im_[base + (size_t)(2 * k)];
        dotConj(&hr_[(size_t)(q * taps + lo)], &hi_[(size_t)(q * taps + lo)], yr, yi, width, r0, i0);
        dotConj(&hr_[(size_t)((q + 1) * taps + lo)], &hi_[(size_t)((q + 1) * taps + lo)], yr, yi, width, r1, i1);
        cf32 z(r0 + (float)w * (r1 - r0), i0 + (float)w * (i1 - i0));
        const auto corr = [&](int d, double pos) {
            double v;
            const int p = knotAt(pos, v);
            const size_t g = (size_t)(p * colStride_ + d), h = g + (size_t)colStride_;
            return cf32(gr_[g] + (float)v * (gr_[h] - gr_[g]), gi_[g] + (float)v * (gi_[h] - gi_[g]));
        };
        for (int d = k + 1; d <= band; d++) { const size_t s = (size_t)(k_ + k - d); z -= corr(d, k - d / 2.0) * cf32(before[s], before[(size_t)k_ + s]); }
        for (int d = u_ - k; d <= band; d++) { const size_t s = (size_t)(k + d - u_); z -= std::conj(corr(d, k + d / 2.0)) * cf32(after[s], after[(size_t)k_ + s]); }
        zr_[(size_t)k] = z.real(); zi_[(size_t)k] = z.imag();
    }

    for (int c = 0; c < u_; c++) {
        float *vr = &lr_[(size_t)c * (size_t)colStride_], *vi = &li_[(size_t)c * (size_t)colStride_];
        double w;
        const int q = knotAt(c, w), n = std::min(band, u_ - 1 - c) + 1;
        const float *g0 = &gr_[(size_t)(q * colStride_)], *g1 = g0 + colStride_, *f0 = &gi_[(size_t)(q * colStride_)], *f1 = f0 + colStride_;
        const float w0 = (float)w, dw = (float)(0.5 / perKnot);   // the middle between the two symbols
        for (int d = 0; d < n; d++) { const float x = w0 + dw * (float)d; vr[d] = g0[d] + x * (g1[d] - g0[d]); vi[d] = f0[d] + x * (f1[d] - f0[d]); }
        std::fill(vr + n, vr + colStride_, 0.f); std::fill(vi + n, vi + colStride_, 0.f);
        const float load = nu_[(size_t)q] + w0 * (nu_[(size_t)q + 1] - nu_[(size_t)q]);
        vr[0] += load; vi[0] = 0;
        for (int p = std::max(0, c - band); p < c; p += 4) {
            const float *lr[4], *li[4];
            float fr[4], fi[4];
            for (int j = 0; j < 4; j++) {
                const int col = std::min(p + j, c - 1), o = c - col;
                lr[j] = &lr_[(size_t)col * (size_t)colStride_ + (size_t)o]; li[j] = &li_[(size_t)col * (size_t)colStride_ + (size_t)o];
                const float g = p + j < c ? d_[(size_t)col] : 0;
                fr[j] = lr[j][0] * g; fi[j] = -li[j][0] * g;
            }
            take4(vr, vi, lr, li, fr, fi, std::min(p + 3, c - 1) + band - c + 1);
        }
        const float d = std::max(vr[0], 0.5f * load), g = 1 / d;
        std::fill(vr + n, vr + colStride_, 0.f); std::fill(vi + n, vi + colStride_, 0.f);
        d_[(size_t)c] = d;
        vr[0] = 1; vi[0] = 0;
        for (int i = 1; i < n; i++) { vr[i] *= g; vi[i] *= g; }
        const float x = zr_[(size_t)c], y = zi_[(size_t)c];
        for (int i = 1; i < n; i++) { zr_[(size_t)(c + i)] -= vr[i] * x - vi[i] * y; zi_[(size_t)(c + i)] -= vr[i] * y + vi[i] * x; }
        var_[(size_t)c] = load * g;
    }

    std::fill(mr_.begin() + u_, mr_.end(), 0.f); std::fill(mi_.begin() + u_, mi_.end(), 0.f); std::fill(mv_.begin() + u_, mv_.end(), 0.f);
    double want = 0, got = 0;
    for (int k = u_ - 1; k >= 0; k--) {
        const float *vr = &lr_[(size_t)k * (size_t)colStride_], *vi = &li_[(size_t)k * (size_t)colStride_];
        float r, i;
        dotConj(vr + 1, vi + 1, &mr_[(size_t)k + 1], &mi_[(size_t)k + 1], band, r, i);
        V4f open = {};
        for (int d = 0; d < band; d += 4) { const V4f x = get(vr + 1 + d), y = get(vi + 1 + d); open += (x * x + y * y) * get(&mv_[(size_t)(k + 1 + d)]); }
        const float e = var_[(size_t)k], b = 1 / std::max(1 - e, 0.05f), g = 1 / d_[(size_t)k];   // 1 - e: an MMSE estimate is too small by that
        const float yr = (zr_[(size_t)k] * g - r) * b, yi = (zi_[(size_t)k] * g - i) * b;
        const float noise = e * b + (open[0] + open[1] + open[2] + open[3]) * b * b;
        eq_[(size_t)k] = cf32(yr, yi);
        var_[(size_t)k] = noise;
        const float dist = decide(k, yr, yi, noise * (float)trust_);
        want += noise; got += dist;
        found_[(size_t)k] = dist;
    }
    fit_ = want / u_;
    return got / std::max(want, 1e-12);
}

}   // namespace dect2::wbhf
