// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// See wbhf_walsh.h. Every quarter of a group (13.3 ms, one preamble symbol) has its own channel.
#include "dect2/wbhf/wbhf_walsh.h"
#include "dect2/common/mathconst.h"
#include "dect2/wbhf/wbhf_gen.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

namespace dect2::wbhf {
namespace {

using cd = std::complex<double>;
typedef float V4f __attribute__((vector_size(16)));
inline V4f get(const float* p) { V4f v; std::memcpy(&v, p, 16); return v; }

constexpr double kGroup = 4 / 75.0;     // seconds
constexpr double kPulse = 1.825;        // energy of the raised cosine at two samples a chip
constexpr float kSure = 12;             // log likelihood ratio that settles where a block ends

// sum of conj(a) b; n is a multiple of 4
inline void dotConj(const float* ar, const float* ai, const float* br, const float* bi, int n, float& re, float& im) {
    V4f r = {}, i = {};
    for (int k = 0; k < n; k += 4) {
        const V4f xr = get(ar + k), xi = get(ai + k), yr = get(br + k), yi = get(bi + k);
        r += xr * yr + xi * yi;
        i += xr * yi - xi * yr;
    }
    re = r[0] + r[1] + r[2] + r[3]; im = i[0] + i[1] + i[2] + i[3];
}

// z += conj(h) y, or z -= h y
inline void addConj(float* __restrict zr, float* __restrict zi, const float* yr, const float* yi, float hr, float hi, int n) {
    for (int k = 0; k < n; k++) { zr[k] += hr * yr[k] + hi * yi[k]; zi[k] += hr * yi[k] - hi * yr[k]; }
}
inline void take(float* __restrict zr, float* __restrict zi, const float* yr, const float* yi, float hr, float hi, int n) {
    for (int k = 0; k < n; k++) { zr[k] -= hr * yr[k] - hi * yi[k]; zi[k] -= hr * yi[k] + hi * yr[k]; }
}

}   // namespace

bool WalshReceiver::configure(const Mode& m) {
    if (m.wid != 0 || !codec_.configure(m)) return false;
    mode_ = m;
    rate_ = codec_.bandwidthRow().symbolRate;
    n_ = 4 * (int)std::lround(rate_ / 75);
    chips_ = codec_.unitSymbols(); bits_ = codec_.unitBits(); perGroup_ = n_ / chips_;
    for (int l = 0; l < 4; l++) { const auto* il = interleaver(m.kHz, 0, (Intl)l); unitsOf_[l] = il ? il->bits / bits_ : 0; }
    window_ = (int)std::ceil(0.005 * rate_) + 6;   // the pulse takes 3 chips on each side
    taps_.configure(2 * window_, kRows, kGroup);

    const auto psk = constellation(Mod::Psk8);
    for (auto& s : scr_) s.clear();
    for (uint8_t s : wid0Scrambling()) { scr_[0].push_back(psk[s].real()); scr_[1].push_back(psk[s].imag()); }
    walsh_.clear();
    for (bool alternate : {false, true}) for (int v = 0; v < 1 << bits_; v++) for (uint8_t c : walshSymbol(bits_, v, alternate)) walsh_.push_back(c ? -1.f : 1.f);

    const size_t all = (size_t)(kSlots * n_);
    for (int e = 0; e < 2; e++) { yr_[e].assign(all, 0.f); yi_[e].assign(all, 0.f); }
    sr_.assign(all, 0.f); si_ = sr_;
    hr_.assign((size_t)taps_.stride(), 0.f); hi_ = hr_;
    rr_.assign((size_t)(2 * n_), 0.f); ri_ = rr_;
    zr_.assign((size_t)(2 * n_), 0.f); zi_ = zr_;
    chip_.assign((size_t)n_, cf32());
    first_.assign((size_t)(2 * (kData + 1) * n_), cf32());
    reset();
    return true;
}

void WalshReceiver::reset() {
    started_ = begun_ = finished_ = sure_ = false;
    filled_ = kData; done_ = out_ = kData; unit_ = 0; seen_ = 0;
    at_ = {}; at_.len = mode_.len;
    early_ = window_ / 2;
    level_ = seenNoise_ = rakeNoise_ = 0; presence_ = 3;
    taps_.reset(); nco_ = {}; track_ = {};
}

// Turns the samples and sorts them into the buffer from chip `at` on.
void WalshReceiver::store(const cf32* x, int chips, int at) {
    float re[256], im[256];
    for (int i = 0; i < chips; i += 128) {
        const int m = std::min(128, chips - i);
        nco_.turn(x + 2 * i, (size_t)(2 * m), 2 * rate_, re, im);
        for (int e = 0; e < 2; e++) {
            float *r = &yr_[e][(size_t)(at + i)], *q = &yi_[e][(size_t)(at + i)];
            for (int k = 0; k < m; k++) { r[k] = re[2 * k + e]; q[k] = im[2 * k + e]; }
        }
    }
}

void WalshReceiver::start(const cf32* preamble, bool shortFixed) {
    reset();
    const int have = startChips(shortFixed), at = kData * n_ - have;
    pre_ = shortFixed ? 2 : 4;
    std::fill(first_.begin(), first_.end(), cf32());
    std::copy(preamble, preamble + 2 * have, first_.begin() + 2 * at);
    for (int e = 0; e < 2; e++) { std::fill(yr_[e].begin(), yr_[e].end(), 0.f); std::fill(yi_[e].begin(), yi_[e].end(), 0.f); }
    std::fill(sr_.begin(), sr_.end(), 0.f); std::fill(si_.begin(), si_.end(), 0.f);
    GenConfig g;
    g.mode = mode_; g.superFrames = 1; g.shortFixed = shortFixed;
    std::vector<uint8_t> s;
    wbhf::preamble(g, s);
    const auto psk = constellation(Mod::Psk8);
    for (size_t i = 0; i < s.size(); i++) { sr_[(size_t)at + i] = psk[s[i]].real(); si_[(size_t)at + i] = psk[s[i]].imag(); }
    started_ = true;
}

void WalshReceiver::append(const cf32* group) {
    if (filled_ == kSlots) {
        const size_t left = (size_t)((kSlots - 1) * n_);
        const auto shift = [&](std::vector<float>& v) { std::memmove(v.data(), v.data() + n_, left * sizeof(float)); };
        for (int e = 0; e < 2; e++) { shift(yr_[e]); shift(yi_[e]); }
        shift(sr_); shift(si_);
        std::copy(info_ + 1, info_ + kSlots, info_);
        filled_--; done_--; out_--;
        if (out_ < 1) { out_ = 1; unit_ = 0; }   // nobody called next()
    }
    const size_t at = (size_t)(filled_ * n_);
    std::fill_n(&sr_[at], n_, 0.f); std::fill_n(&si_[at], n_, 0.f);
    store(group, n_, (int)at);
    filled_++;
}

void WalshReceiver::push(const cf32* group) {
    if (!started_ || finished_) return;
    if (!begun_) {
        std::copy(group, group + 2 * n_, first_.begin() + 2 * kData * n_);
        begin();
        return;
    }
    append(group);
    process(done_++);
}

void WalshReceiver::finish() {
    if (begun_ && !finished_) {
        const std::vector<cf32> none((size_t)(2 * n_));
        append(none.data());
        process(done_++);
    }
    finished_ = true;
}

// The preamble: where the paths are, carrier, noise.
void WalshReceiver::begin() {
    begun_ = true;
    const int from = kData - pre_, reach = (int)std::ceil(0.005 * rate_) + 3, lags = 2 * (2 * reach + 1);
    store(first_.data(), (kData + 1) * n_, 0);
    std::vector<float> re((size_t)(pre_ * lags)), im = re;
    std::vector<double> power((size_t)lags, 0.0);
    for (int i = 0; i < pre_; i++) for (int l = 0; l < lags; l++) {
        const size_t c = (size_t)((from + i) * n_), y = c + (size_t)(l >> 1) - (size_t)reach, o = (size_t)(i * lags + l);
        dotConj(&sr_[c], &si_[c], &yr_[l & 1][y], &yi_[l & 1][y], n_, re[o], im[o]);
        power[(size_t)l] += std::norm(cd(re[o], im[o]));
    }
    // carrier from the strong lags
    const double top = *std::max_element(power.begin(), power.end());
    cd turn = 0;
    for (int l = 0; l < lags; l++) if (power[(size_t)l] > 0.25 * top)
        for (int i = 1; i < pre_; i++) { const size_t o = (size_t)(i * lags + l), p = o - (size_t)lags; turn += std::conj(cd(re[p], im[p])) * cd(re[o], im[o]); }
    nco_ = {};
    nco_.hz = std::arg(turn) / (2 * math::kPi * kGroup);
    store(first_.data(), (kData + 1) * n_, 0);
    filled_ = kData + 1;

    // the window that holds the most, more so when it is in its middle
    std::vector<double> sorted = power;
    std::nth_element(sorted.begin(), sorted.begin() + lags / 2, sorted.end());
    const double floor = 2 * sorted[(size_t)(lags / 2)];
    double best = -1;
    for (int first = -window_ / 2; first <= 2 * reach - window_ / 2; first++) {   // in chips from -reach
        double sum = 0;
        for (int m = 0; m < 2 * window_; m++) {
            const int l = 2 * first + m;
            const double x = (m - window_ + 0.5) / window_;
            if (l >= 0 && l < lags) sum += std::max(power[(size_t)l] - floor, 0.0) * (1 - 0.5 * x * x);
        }
        if (sum > best) { best = sum; early_ = reach - first; }
    }

    double mean = 0;
    for (int e = 0; e < 2; e++) for (int k = from * n_; k < kData * n_; k++) mean += yr_[e][(size_t)k] * yr_[e][(size_t)k] + yi_[e][(size_t)k] * yi_[e][(size_t)k];
    mean /= 2.0 * pre_ * n_;
    for (bool again : {false, true}) {   // the second time without what the paths do to each other
        if (again) {
            std::vector<float> rows((size_t)(pre_ * 2 * taps_.stride()));
            for (int i = 0; i < pre_; i++) { taps_.channel(i, hr_.data(), hi_.data()); estimate(from + i, &rows[(size_t)(i * 2 * taps_.stride())], true); }
            taps_.reset();
            for (int i = 0; i < pre_; i++) { std::copy_n(&rows[(size_t)(i * 2 * taps_.stride())], 2 * taps_.stride(), taps_.push()); taps_.learn(); }
        } else for (int i = 0; i < pre_; i++) { estimate(from + i, taps_.push(), false); taps_.learn(); }
        taps_.setNoise(std::max(mean / n_, 1e-30));
        for (int k = 0; k < 3; k++) taps_.fit(true);
    }
    level_ = taps_.signal();
    seenNoise_ = std::max(mean - level_ / 2, 0.02 * mean);
    track_.frequency = nco_.hz;
    track_.snrDb = 10 * std::log10(std::max(level_ / kPulse / std::max(seenNoise_, 1e-30), 1e-12) * 0.8);
}

// The channel over the group in `slot` from the chips known there. subtract: hr_, hi_ is a first guess, only its error is measured.
void WalshReceiver::estimate(int slot, float* row, bool subtract) {
    const int c0 = slot * n_, len = n_ + window_;
    float* im = row + taps_.stride();
    for (int e = 0; e < 2; e++) {
        const size_t y = (size_t)(c0 - early_);
        std::copy_n(&yr_[e][y], len, rr_.data()); std::copy_n(&yi_[e][y], len, ri_.data());
        if (subtract) for (int j = 0; j < window_; j++) {
            const float a = hr_[(size_t)(2 * j + e)], b = hi_[(size_t)(2 * j + e)];
            if (a != 0 || b != 0) take(rr_.data(), ri_.data(), &sr_[(size_t)(c0 - j)], &si_[(size_t)(c0 - j)], a, b, len);
        }
        for (int j = 0; j < window_; j++) {
            float a, b;
            dotConj(&sr_[(size_t)c0], &si_[(size_t)c0], &rr_[(size_t)j], &ri_[(size_t)j], n_, a, b);
            const size_t m = (size_t)(2 * j + e);
            row[m] = a / (float)n_ + (subtract ? hr_[m] : 0.f); im[m] = b / (float)n_ + (subtract ? hi_[m] : 0.f);
        }
        if (subtract && slot >= kData - pre_ && e == 0) {   // what is left is noise, but for the end, where the next chips are not known yet
            double p = 0;
            for (int k = 0; k < n_ - window_; k++) p += rr_[(size_t)k] * rr_[(size_t)k] + ri_[(size_t)k] * ri_[(size_t)k];
            p /= n_ - window_;
            seenNoise_ += (seenNoise_ > 0 ? 0.1 : 1.0) * (p - seenNoise_);
        }
    }
}

// The paths of the group in `slot` combined into chip_; t: its middle on the time axis of taps_.
void WalshReceiver::rake(int slot, double t) {
    const int q = n_ / 4;
    double extra = 0, sum = 0;
    for (int p = 0; p < 4; p++) {
        taps_.channel(t + (p - 1.5) / 4, hr_.data(), hi_.data());
        std::fill_n(zr_.data(), q, 0.f); std::fill_n(zi_.data(), q, 0.f);
        double a = 0, e = 0;
        for (int m = taps_.first(); m <= taps_.last(); m++) {
            const float hr = hr_[(size_t)m], hi = hi_[(size_t)m];
            if (hr == 0 && hi == 0) continue;
            const size_t y = (size_t)(slot * n_ + p * q + (m >> 1) - early_);
            addConj(zr_.data(), zi_.data(), &yr_[m & 1][y], &yi_[m & 1][y], hr, hi, q);
            a += hr * hr + hi * hi;
        }
        a = std::max(a, 1e-30);
        const float g = (float)(1 / a);
        cf32* c = &chip_[(size_t)(p * q)];
        for (int k = 0; k < q; k++) { c[k] = cf32(zr_[(size_t)k] * g, zi_[(size_t)k] * g); e += std::norm(c[k]); }
        amp_[p] = (float)a; power_[p] = (float)(e / q);
        extra += (e / q - 1) * a * a; sum += a;
    }
    // the noise of a combined chip grows with the sum of the squares of the taps, its signal with the square of that
    const double now = std::max(extra / sum, 0.05 * sum / 4);
    rakeNoise_ = rakeNoise_ > 0 ? rakeNoise_ + 0.15 * (now - rakeNoise_) : now;
    for (int p = 0; p < 4; p++) noise_[p] = (float)std::max((now + rakeNoise_) / 2 / amp_[p], 0.05);
}

void WalshReceiver::demap(const Group& g, int unit, bool alternate, float* soft, float& best) const {
    best = codec_.demapWalsh(&chip_[(size_t)(unit * chips_)], g.first + unit, alternate, noise_[4 * unit / perGroup_], soft);
}

// One more data group: decide with the channel as foreseen, then measure it on the decided chips.
void WalshReceiver::process(int slot) {
    Group g = at_;
    const int ahead = taps_.count();
    rake(slot, ahead);

    // Blocks are whole groups. Until one block end has shown clearly, the ends of the other interleaver lengths are looked at as well.
    const int next = g.first + perGroup_, u = perGroup_ - 1;
    g.end = next == unitsOf(g.len);
    if (!sure_) for (int l = 1; l < 4; l++) if (next == unitsOf((Intl)l)) {
        float s[4], plain, other;
        demap(g, u, false, s, plain); demap(g, u, true, s, other);
        const float end = 2 * (other - plain) / noise_[3];
        if (end > kSure) { g.len = (Intl)l; g.end = true; sure_ = true; }
        else if (end < -kSure && g.end && l < 3) { g.len = (Intl)(l + 1); g.end = false; }
    }
    info_[slot] = g;

    double stands = 0;
    for (int i = 0; i < perGroup_; i++) {
        const bool alternate = g.end && i == u;
        float s[4], best, weak = 1e9f;
        demap(g, i, alternate, s, best);
        int v = 0;
        for (int b = 0; b < bits_; b++) { v = v << 1 | (s[b] > 0); weak = std::min(weak, std::fabs(s[b])); }
        stands += std::min(best / std::sqrt(chips_ * power_[4 * i / perGroup_] / 2), 5.f);
        const float trust = std::tanh(weak / 2), *w = &walsh_[(size_t)(((alternate ? 1 << bits_ : 0) + v) * chips_)];
        const size_t from = (size_t)((g.first + i) * chips_) % scr_[0].size(), to = (size_t)(slot * n_ + i * chips_);
        const float *a = &scr_[0][from], *b = &scr_[1][from];
        for (int k = 0; k < chips_; k++) { sr_[to + (size_t)k] = trust * w[k] * a[k]; si_[to + (size_t)k] = trust * w[k] * b[k]; }
    }
    presence_ += kGroup / 0.6 * (stands / perGroup_ - (bits_ == 2 ? 1.03 : 1.77) - presence_);   // the mean of the largest of 4 or 16 normal values
    seen_++;

    taps_.channel(ahead, hr_.data(), hi_.data());
    estimate(slot, taps_.push(), true);
    follow();
    taps_.learn();
    taps_.fit(false);
    centre();
    track_.snrDb = 10 * std::log10(std::max(taps_.signal() / kPulse / std::max(seenNoise_, 1e-30), 1e-12) * 0.8);
    track_.fadingHz = taps_.fadingHz();

    at_ = g;
    at_.end = false; at_.first = g.end ? 0 : next; at_.block += g.end;
}

// What changed between the last two estimates, over the taps in use (hr_, hi_): carrier and delay.
void WalshReceiver::follow() {
    const int n = taps_.count(), s = taps_.stride();
    const float *a = taps_.row(n - 2), *b = taps_.row(n - 1);
    cd turn = 0, slope = 0;
    double steep = 0, power = 0;
    for (int m = taps_.first(); m <= taps_.last(); m++) {
        if (hr_[(size_t)m] == 0 && hi_[(size_t)m] == 0) continue;
        const cd x(a[m], a[s + m]), y(b[m], b[s + m]);
        turn += std::conj(x) * y; power += std::norm(y);
        if (m == 0 || m == 2 * window_ - 1) continue;
        const cd d(a[m + 1] - a[m - 1], a[s + m + 1] - a[s + m - 1]);
        slope += std::conj(d) * y; steep += std::norm(d);
    }
    level_ += kGroup * (power - level_);
    const double size = std::abs(turn), weight = std::min(1.0, size / std::max(level_, 1e-30)), w = 2.5 * kGroup;
    const double hz = std::arg(turn) / (2 * math::kPi * kGroup) * weight;
    nco_.hz += 2 * w * hz;
    nco_.rate += w * w * hz / kGroup;
    const double late = size > 0 && steep > 0 ? -std::real(slope * std::conj(turn) / size) / steep / 1.3 * weight : 0;   // 1.3: see wbhf_eq.cpp
    track_.timing += late;
    track_.advance += 0.1 * late;
    track_.frequency = nco_.hz; track_.drift = nco_.rate;
}

// Keeps the paths in the middle of the window.
void WalshReceiver::centre() {
    const double off = (taps_.first() + taps_.last()) / 4.0 - window_ / 2.0;
    const int by = off > 1.5 ? 1 : off < -1.5 ? -1 : 0, taps = 2 * window_;
    if (!by || early_ - by > n_ / 2 || early_ - by < window_ - n_ / 2) return;
    early_ -= by;
    taps_.moveTaps(2 * by);
    for (int i = 0; i < taps_.count(); i++) for (float* p : {taps_.row(i), taps_.row(i) + taps_.stride()}) {
        if (by > 0) { std::memmove(p, p + 2, (size_t)(taps - 2) * sizeof(float)); p[taps - 2] = p[taps - 1] = 0; }
        else { std::memmove(p + 2, p, (size_t)(taps - 2) * sizeof(float)); p[0] = p[1] = 0; }
    }
    taps_.fit(false);
}

bool WalshReceiver::next(Unit& u) {
    if (out_ >= done_ || (!finished_ && out_ >= done_ - kDelay)) return false;
    const Group& g = info_[out_];
    if (unit_ == 0) rake(out_, taps_.count() - (done_ - out_));
    const bool last = g.end && unit_ == perGroup_ - 1;
    float s[4], plain, other;
    demap(g, unit_, !last, s, last ? plain : other);
    demap(g, unit_, last, soft_, last ? other : plain);
    const float noise = noise_[4 * unit_ / perGroup_];
    u = {g.block, g.first + unit_, last, g.len, noise, 2 * (other - plain) / noise, {soft_, (size_t)bits_}, {&chip_[(size_t)(unit_ * chips_)], (size_t)chips_}};
    if (++unit_ == perGroup_) { unit_ = 0; out_++; }
    return true;
}

}   // namespace dect2::wbhf
