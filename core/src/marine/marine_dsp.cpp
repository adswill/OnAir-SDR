// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/marine/marine_dsp.h"
#include "dect2/dsp/simd.h"
#include "dect2/common/window.h"
#include "dect2/dsp/fftutil.h"
#if defined(__x86_64__) || defined(_M_X64)
#include <xmmintrin.h>
#endif
#include <algorithm>
#include <cmath>
#include "dect2/common/mathconst.h"

namespace dect2 {
namespace marine {

namespace {
using dect2::math::kPi;

double kaiser(double t, double halfLen, double beta) {
    const double r = t / halfLen;
    if (std::fabs(r) >= 1.0) return 0.0;
    return window::besselI0(beta * std::sqrt(1.0 - r * r), 40, 1e-12) / window::besselI0(beta, 40, 1e-12);
}
double sinc(double x) { return std::fabs(x) < 1e-9 ? 1.0 : std::sin(kPi * x) / (kPi * x); }

// symmetric low-pass, cut-off fc (cycles per sample), odd length
std::vector<float> lowpass(int n, double fc, double beta) {
    std::vector<float> h((size_t)n);
    const int m = n / 2;
    double sum = 0;
    for (int i = 0; i < n; i++) { const double t = i - m; h[(size_t)i] = (float)(2 * fc * sinc(2 * fc * t) * kaiser(t, m + 1, beta)); sum += h[(size_t)i]; }
    for (auto& v : h) v = (float)(v / sum);
    return h;
}
} // namespace

// ---------------------------------------------------------------------------------------------------------------------------------
Front::Front() { reset(); }

void Front::configure(double inputRate) {
    fs_ = inputRate;
    dec_ = std::max(1, (int)std::floor(fs_ / 96000.0));
    r1_ = fs_ / dec_;
    step_ = r1_ / kBaseRate;
    cicScale_ = 1.0 / (std::pow((double)dec_, 4.0) * 1048576.0);
    // Input limit of the fixed-point CIC: the largest value whose filter output still fits in int64 (gain dec^4, 2^20 per unit, half the
    // range kept free). It was 8, which clipped float recordings with a larger scale and wide captures whose noise alone is several units
    // (the noise of a 2 MHz capture is 26 times the power in the 300 Hz NAVTEX channel): about 3 dB of NAVTEX sensitivity was lost there.
    clip_ = (float)std::min(4096.0, 4.0e18 / (std::pow((double)dec_, 4.0) * 1048576.0));
    const double fc = 9000.0 / r1_;
    table_.assign((size_t)(kPhases + 1) * kTaps, 0.f);
    for (int ph = 0; ph <= kPhases; ph++) {
        const double frac = (double)ph / kPhases;
        double sum = 0;
        float* h = &table_[(size_t)ph * kTaps];
        for (int k = 0; k < kTaps; k++) {
            const double t = (k - (kTaps / 2 - 1)) - frac;
            const double v = 2 * fc * sinc(2 * fc * t) * kaiser(t, kTaps / 2, 8.0);
            h[k] = (float)v; sum += v;
        }
        for (int k = 0; k < kTaps; k++) h[k] = (float)(h[k] / sum);
    }
    setOffsetHz(off_);
    reset();
}

void Front::setOffsetHz(double hz) {
    off_ = hz;
    if (fs_ <= 0) return;
    const double w = -2.0 * kPi * hz / fs_;
    if (w == phaseStep_ && !turn_.empty()) return;
    phaseStep_ = w;
    turn_.resize(kMix);
    for (int i = 0; i < kMix; i++) turn_[(size_t)i] = cf32((float)std::cos(w * i), (float)std::sin(w * i));
}

void Front::reset() {
    phase_ = 0;
    for (auto& a : integ_) for (auto& v : a) v = 0;
    for (auto& a : comb_) for (auto& v : a) v = 0;
    cnt_ = 0;
    buf_.assign(kTaps, cf32(0, 0));
    pos_ = kTaps;
}

// llrintf() as one instruction: MinGW calls a function that goes through the x87 unit, and with six bands at 10 Msps that alone was more than a core
// (run 53053516846: 178 products a sample on Windows, 23 on Linux). Not lrintf(): long is 32 bits on Windows
static inline int64_t nearest(float v) {
#if defined(__x86_64__) || defined(_M_X64)
    return (int64_t)_mm_cvtss_si64(_mm_set_ss(v));
#else
    return (int64_t)std::llrintf(v);
#endif
}

// one run of samples turned, scaled to the CIC's fixed point and limited: no sample waits for the one before
DECT2_SIMD_BODY void mixRunBody(const float* x, const float* t, float rr, float ri, float scale, float lim, int n, float* z) {
    for (int i = 0; i < n; i++) {
        const float a = x[2 * i] * scale, b = x[2 * i + 1] * scale, c = t[2 * i], d = t[2 * i + 1];
        const float u = a * c - b * d, v = a * d + b * c;
        z[2 * i] = std::max(-lim, std::min(lim, u * rr - v * ri));
        z[2 * i + 1] = std::max(-lim, std::min(lim, u * ri + v * rr));
    }
}
DECT2_AVX2_DISPATCH(inline void, mixRun, (const float* x, const float* t, float rr, float ri, float scale, float lim, int n, float* z), (x, t, rr, ri, scale, lim, n, z))

void Front::process(const cf32* x, size_t n, std::vector<cf32>& out) {
    if (fs_ <= 0 || table_.empty()) return;
    const float SC = 1048576.f;
    float z[2 * kMix];
    uint64_t r0 = integ_[0][0], r1 = integ_[0][1], r2 = integ_[0][2], r3 = integ_[0][3];
    uint64_t i0 = integ_[1][0], i1 = integ_[1][1], i2 = integ_[1][2], i3 = integ_[1][3];
    while (n > 0) {
        const int m = (int)std::min<size_t>(n, kMix);
        mixRun(reinterpret_cast<const float*>(x), reinterpret_cast<const float*>(turn_.data()), (float)std::cos(phase_), (float)std::sin(phase_), SC, clip_ * SC, m, z);
        phase_ = std::remainder(phase_ + phaseStep_ * m, 2 * kPi);
        for (int i = 0; i < m;) {
            const int to = std::min(m, i + dec_ - cnt_);
            cnt_ += to - i;
            for (; i < to; i++) {
                r0 += (uint64_t)nearest(z[2 * i]); r1 += r0; r2 += r1; r3 += r2;
                i0 += (uint64_t)nearest(z[2 * i + 1]); i1 += i0; i2 += i1; i3 += i2;
            }
            if (cnt_ < dec_) break;
            cnt_ = 0;
            float v[2];
            for (int ch = 0; ch < 2; ch++) {
                uint64_t y = ch ? i3 : r3;
                for (int s = 0; s < 4; s++) { const uint64_t t = y - comb_[ch][s]; comb_[ch][s] = y; y = t; }
                v[ch] = (float)((double)(int64_t)y * cicScale_);
            }
            buf_.push_back(cf32(v[0], v[1]));
        }
        x += m; n -= (size_t)m;
    }
    integ_[0][0] = r0; integ_[0][1] = r1; integ_[0][2] = r2; integ_[0][3] = r3;
    integ_[1][0] = i0; integ_[1][1] = i1; integ_[1][2] = i2; integ_[1][3] = i3;
    resample(out);
}

// a filter between two phases of the table over n complex samples (n a multiple of 8)
DECT2_SIMD_BODY void firAtBody(const float* h0, const float* h1, float a, const float* x, int n, float* y) {
    Vec8f s0{}, s1{};
    for (int k = 0; k < n; k += 8) {
        Vec8f p, q, u, v;
        DECT2_VEC_LOAD(p, h0 + k); DECT2_VEC_LOAD(q, h1 + k); DECT2_VEC_LOAD(u, x + 2 * k); DECT2_VEC_LOAD(v, x + 2 * k + 8);
        const Vec8f h = p + (q - p) * a;
        s0 += __builtin_shufflevector(h, h, 0, 0, 1, 1, 2, 2, 3, 3) * u;
        s1 += __builtin_shufflevector(h, h, 4, 4, 5, 5, 6, 6, 7, 7) * v;
    }
    s0 += s1;
    y[0] = s0[0] + s0[2] + s0[4] + s0[6]; y[1] = s0[1] + s0[3] + s0[5] + s0[7];
}
DECT2_AVX2_DISPATCH(inline void, firAt, (const float* h0, const float* h1, float a, const float* x, int n, float* y), (h0, h1, a, x, n, y))

void Front::resample(std::vector<cf32>& out) {
    const size_t half = kTaps / 2;
    while ((size_t)pos_ + half + 1 < buf_.size()) {
        const size_t i0 = (size_t)pos_;
        const double frac = pos_ - (double)i0;
        const double ph = frac * kPhases;
        const int p0 = (int)ph;
        const float a = (float)(ph - p0);
        const float* h0 = &table_[(size_t)p0 * kTaps];
        const float* h1 = h0 + kTaps;
        const cf32* b = &buf_[i0 - (half - 1)];
        float y[2];
        firAt(h0, h1, a, reinterpret_cast<const float*>(b), kTaps, y);
        out.push_back(cf32(y[0], y[1]));
        pos_ += step_;
    }
    const size_t keep = (size_t)pos_ - (half - 1);
    if (keep > 0 && keep < buf_.size()) { buf_.erase(buf_.begin(), buf_.begin() + (long)keep); pos_ -= (double)keep; }
}

// ---------------------------------------------------------------------------------------------------------------------------------
ToneSlicer::ToneSlicer(double fs, double f1, double f2, int sps)
    : fs_(fs), sps_(sps), w1_(2 * kPi * f1 / fs), w2_(2 * kPi * f2 / fs), r1_((size_t)sps), r2_((size_t)sps), avg_((size_t)sps, 0.f) { period_ = sps; }

void ToneSlicer::reset() {
    ph1_ = ph2_ = 0;
    for (auto& v : r1_) v = cf32(0, 0);
    for (auto& v : r2_) v = cf32(0, 0);
    s1_ = s2_ = cf32(0, 0); idx_ = 0; n_ = 0; lastEmit_ = 0;
    for (auto& v : avg_) v = 0;
    cntSym_ = 0; period_ = sps_; emits_ = 0; rate_ = 0; rateN_ = 0; rateEmits_ = 0;
}

bool ToneSlicer::push(cf32 x, float& soft) {
    const cf32 m1((float)std::cos(ph1_), (float)-std::sin(ph1_)), m2((float)std::cos(ph2_), (float)-std::sin(ph2_));
    ph1_ += w1_; ph2_ += w2_;
    if (ph1_ > kPi) ph1_ -= 2 * kPi; else if (ph1_ < -kPi) ph1_ += 2 * kPi;
    if (ph2_ > kPi) ph2_ -= 2 * kPi; else if (ph2_ < -kPi) ph2_ += 2 * kPi;
    const cf32 p1 = x * m1, p2 = x * m2;
    s1_ += p1 - r1_[(size_t)idx_]; s2_ += p2 - r2_[(size_t)idx_];
    r1_[(size_t)idx_] = p1; r2_[(size_t)idx_] = p2;
    if (++idx_ >= sps_) idx_ = 0;
    n_++;
    if ((n_ & 4095) == 0) {                      // exact sums again: the running sum drifts slowly
        s1_ = s2_ = cf32(0, 0);
        for (int i = 0; i < sps_; i++) { s1_ += r1_[(size_t)i]; s2_ += r2_[(size_t)i]; }
    }
    e1_ = std::norm(s1_); e2_ = std::norm(s2_);
    const float d = (e1_ - e2_) / (e1_ + e2_ + 1e-20f);
    const int q = (int)(n_ % (uint64_t)sps_);
    avg_[(size_t)q] += 0.01f * (std::fabs(d) - avg_[(size_t)q]) * (float)1.0;
    // The symbol clock is a counter: a decision every `period_` samples. The period is sps, plus or minus one sample towards the phase where the
    // averaged |d| peaks (only when that peak is clear), so a wrong estimate can neither double nor drop a symbol.
    rateN_++;
    if (rateN_ >= (uint64_t)(10.0 * fs_)) { rate_ = (double)rateEmits_ / ((double)rateN_ / fs_); rateN_ = 0; rateEmits_ = 0; }
    if (++cntSym_ >= period_) {
        cntSym_ = 0;
        float bv = -1; int bi = 0;
        for (int i = 0; i < sps_; i++) {
            const float v = avg_[(size_t)((i + sps_ - 1) % sps_)] + 2 * avg_[(size_t)i] + avg_[(size_t)((i + 1) % sps_)];
            if (v > bv) { bv = v; bi = i; }
        }
        period_ = sps_;
        if (bv > 4 * 0.55f) {
            int diff = bi - q;
            if (diff > sps_ / 2) diff -= sps_; else if (diff < -sps_ / 2) diff += sps_;
            period_ = sps_ + (diff > 0 ? 1 : diff < 0 ? -1 : 0);
        }
        soft = d;
        emits_++; rateEmits_++;
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------------------------------------------------------------
namespace { constexpr int kFskTaps = 257; constexpr int kFskDec = 10; }

FskSlicer::FskSlicer() : slicer_(kBaseRate / kFskDec, 85.0, -85.0, 24) {
    taps_ = lowpass(kFskTaps, 260.0 / kBaseRate, 6.0);
    ring_.assign(kFskTaps, cf32(0, 0));
}

void FskSlicer::reset() {
    centre_ = centreTarget_ = 0; phase_ = 0; pos_ = 0; phaseDec_ = 0;
    for (auto& v : ring_) v = cf32(0, 0);
    slicer_.reset();
}

bool FskSlicer::step(cf32 x, cf32& y) {
    centre_ += 0.0005 * (centreTarget_ - centre_);
    phase_ -= 2 * kPi * centre_ / kBaseRate;
    if (phase_ < -kPi) phase_ += 2 * kPi;
    ring_[(size_t)pos_] = x * cf32((float)std::cos(phase_), (float)std::sin(phase_));
    if (++pos_ >= kFskTaps) pos_ = 0;
    if (++phaseDec_ < kFskDec) return false;
    phaseDec_ = 0;
    float ar = 0, ai = 0;
    int idx = pos_;                           // oldest sample
    for (int k = 0; k < kFskTaps; k++) {
        const cf32 v = ring_[(size_t)idx];
        ar += taps_[(size_t)k] * v.real(); ai += taps_[(size_t)k] * v.imag();
        if (++idx >= kFskTaps) idx = 0;
    }
    y = cf32(ar, ai);
    return true;
}

// ---------------------------------------------------------------------------------------------------------------------------------
VhfSlicer::VhfSlicer() : slicer_(kBaseRate, 1300.0, 2100.0, 20) {}

void VhfSlicer::reset() { prev_ = cf32(0, 0); lp1_ = lp2_ = 0; for (auto& a : zi_) a[0] = a[1] = 0; for (auto& a : zq_) a[0] = a[1] = 0; afcHz_ = afcPh_ = afcMean_ = 0; slicer_.reset(); }

float VhfSlicer::disc(cf32 x) {
    if (narrow_) {
        // 2 pole Butterworth low-pass at 4.5 kHz for a 24 kHz stream (bilinear transform), direct form II transposed, two sections
        static const float b0 = 0.186694f, b1 = 0.373389f, b2 = 0.186694f, a1 = -0.462938f, a2 = 0.209715f;
        afcPh_ += 2 * kPi * afcHz_ / kBaseRate;
        if (afcPh_ > kPi) afcPh_ -= 2 * kPi; else if (afcPh_ < -kPi) afcPh_ += 2 * kPi;
        x *= cf32((float)std::cos(afcPh_), (float)-std::sin(afcPh_));
        float xr = x.real(), xi = x.imag();
        for (int k = 0; k < 2; k++) {
            const float yr = b0 * xr + zi_[k][0]; zi_[k][0] = b1 * xr - a1 * yr + zi_[k][1]; zi_[k][1] = b2 * xr - a2 * yr; xr = yr;
            const float yi = b0 * xi + zq_[k][0]; zq_[k][0] = b1 * xi - a1 * yi + zq_[k][1]; zq_[k][1] = b2 * xi - a2 * yi; xi = yi;
        }
        x = cf32(xr, xi);
    }
    const cf32 d = x * std::conj(prev_);
    prev_ = x;
    const float hz = std::atan2(d.imag(), d.real()) * (float)(kBaseRate / (2 * kPi));
    if (narrow_) {
        // the mean of the discriminator is the carrier error (mark and space are equally often on the air): 50 ms average, followed by a slow integrator
        afcMean_ += (hz - afcMean_) * (1.0 / 1200.0);
        afcHz_ = std::max(-4000.0, std::min(4000.0, afcHz_ + afcMean_ * (1.0 / 12000.0)));
    }
    lp1_ += 0.5f * (hz - lp1_);
    lp2_ += 0.5f * (lp1_ - lp2_);
    return lp2_ * 0.0003f;                    // about +-1 for a deviation of +-3 kHz
}

// ---------------------------------------------------------------------------------------------------------------------------------
Spectrum::Spectrum() : avg_(kN, 0.f), buf_(kN), win_(kN), tmp_(kN) {
    fft_ = new Fft(kN);
    for (int i = 0; i < kN; i++) { win_[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / kN)); win2_ += (double)win_[(size_t)i] * win_[(size_t)i]; }
}
Spectrum::~Spectrum() { delete static_cast<Fft*>(fft_); }

void Spectrum::reset() {
    for (auto& v : avg_) v = 0;
    fill_ = 0; frames_ = 0; primed_ = false;
}

bool Spectrum::push(const cf32* x, size_t n) {
    bool got = false;
    const double w2 = win2_;
    for (size_t i = 0; i < n; i++) {
        buf_[(size_t)fill_++] = x[i];
        if (fill_ == kN) {
            std::vector<cf32>& t = tmp_;
            for (int k = 0; k < kN; k++) t[(size_t)k] = buf_[(size_t)k] * win_[(size_t)k];
            static_cast<Fft*>(fft_)->forward(t.data());
            const float alpha = primed_ ? 0.25f : 1.f;
            for (int k = 0; k < kN; k++) avg_[(size_t)k] += alpha * ((float)(std::norm(t[(size_t)k]) / w2) - avg_[(size_t)k]);
            primed_ = true; frames_++;
            for (int k = 0; k < kN / 2; k++) buf_[(size_t)k] = buf_[(size_t)(k + kN / 2)];
            fill_ = kN / 2;
            got = true;
        }
    }
    return got;
}

double Spectrum::noisePerBin() const {
    // median over -3 .. +3 kHz (the wanted signal is narrow)
    const int span = (int)(3000.0 / binHz());
    std::vector<float> v;
    v.reserve((size_t)(2 * span + 1));
    for (int k = -span; k <= span; k++) v.push_back(avg_[(size_t)((k + kN) % kN)]);
    std::nth_element(v.begin(), v.begin() + (long)v.size() / 2, v.end());
    return (double)v[v.size() / 2] * 1.05 + 1e-30;
}

Spectrum::Fsk Spectrum::findFsk(double shiftHz, double searchHz) const {
    Fsk r;
    if (!primed_) return r;
    const double bw = binHz();
    const int h = (int)std::lround(shiftHz / 2 / bw), box = 17;
    const int sb = (int)(searchHz / bw);
    // prefix sums over -3 .. +3 kHz
    const int lim = (int)(3500.0 / bw);
    std::vector<double> pre((size_t)(2 * lim + 2), 0.0);
    for (int k = -lim; k <= lim; k++) pre[(size_t)(k + lim + 1)] = pre[(size_t)(k + lim)] + avg_[(size_t)((k + kN) % kN)];
    auto S = [&](int x) { return pre[(size_t)(x + box + lim + 1)] - pre[(size_t)(x - box + lim)]; };
    double best = -1; int bc = 0;
    for (int c = -sb; c <= sb; c++) {
        const double m = S(c - h) + S(c + h);
        if (m > best) { best = m; bc = c; }
    }
    const double n0 = noisePerBin();
    const double perBin = best / (2.0 * (2 * box + 1));
    r.levelDb = 10.0 * std::log10(perBin / n0 + 1e-12);
    r.centreHz = bc * bw;
    // signal power: bins from the low box to the high box
    double sum = 0;
    for (int k = bc - h - box; k <= bc + h + box; k++) sum += std::max(0.0, (double)avg_[(size_t)((k % kN + kN) % kN)] - n0);
    const double psig = sum / kN, pn3k = n0 * 3000.0 / kBaseRate;
    r.snrDb = 10.0 * std::log10(std::max(1e-9, psig / pn3k));
    r.found = r.levelDb > 5.0;
    // measured tone places: the largest bin within +-40 Hz of each expected place (smoothed over 5 bins)
    auto peak = [&](int centreBin) {
        double bv = -1; int bi = centreBin;
        const int w = (int)(40.0 / bw);
        for (int k = centreBin - w; k <= centreBin + w; k++) {
            double v = 0; for (int j = -2; j <= 2; j++) v += avg_[(size_t)(((k + j) % kN + kN) % kN)];
            if (v > bv) { bv = v; bi = k; }
        }
        return bi * bw;
    };
    r.highHz = peak(bc + h);
    r.lowHz = peak(bc - h);
    return r;
}

void Spectrum::audioDb(std::vector<float>& out, double loHz, double hiHz, int bins) const {
    out.assign((size_t)bins, -120.f);
    const double bw = binHz(), step = (hiHz - loHz) / bins;
    for (int i = 0; i < bins; i++) {
        const int a = (int)std::floor((loHz + i * step) / bw), b = std::max(a, (int)std::floor((loHz + (i + 1) * step) / bw) - 1);
        float m = 0;
        for (int k = a; k <= b; k++) m = std::max(m, avg_[(size_t)(((k % kN) + kN) % kN)]);
        out[(size_t)i] = 10.f * std::log10(m + 1e-12f);
    }
}

// ---------------------------------------------------------------------------------------------------------------------------------
namespace { constexpr int kFaxTaps = 301; }

FaxAudio::FaxAudio() : fft_(kSpecN) {
    const auto lp = lowpass(kFaxTaps, 1950.0 / kBaseRate, 6.0);
    taps_.resize(kFaxTaps);
    const double w0 = 2 * kPi * 2000.0 / kBaseRate;     // band 50 .. 3950 Hz: the 300 Hz start tone and the 450 Hz stop tone must pass
    for (int i = 0; i < kFaxTaps; i++) {
        const double t = i - kFaxTaps / 2;
        // the ring is read oldest first, which reverses the filter in time: the modulation is conjugated to keep the band at +2000 Hz
        taps_[(size_t)i] = cf32((float)(lp[(size_t)i] * std::cos(w0 * t)), (float)(-lp[(size_t)i] * std::sin(w0 * t)));
    }
    ring_.assign(kFaxTaps, cf32(0, 0));
    sbuf_.assign((size_t)kSpecN, cf32(0, 0));
    pavg_.assign((size_t)kSpecN, 0.f);
    hann_.resize((size_t)kSpecN);
    for (int i = 0; i < kSpecN; i++) hann_[(size_t)i] = static_cast<float>(0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / kSpecN));
}

void FaxAudio::reset() {
    for (auto& v : ring_) v = cf32(0, 0);
    pos_ = 0; phase_ = 0; env_ = 0;
    sfill_ = agree_ = evals_ = 0;
    std::fill(pavg_.begin(), pavg_.end(), 0.f);
    cand_ = shift_ = mixPh_ = 0;
    hold_ = false;
}

void FaxAudio::specPush(cf32 v) {
    sbuf_[(size_t)sfill_++] = v;
    if (sfill_ < kSpecN) return;
    std::vector<cf32> t((size_t)kSpecN);
    for (int i = 0; i < kSpecN; i++) t[(size_t)i] = sbuf_[(size_t)i] * hann_[(size_t)i];
    fft_.forward(t.data());
    for (int i = 0; i < kSpecN; i++) {
        const int j = (i + kSpecN / 2) % kSpecN;                  // j: frequency order, bin kSpecN/2 is 0 Hz
        pavg_[(size_t)j] += 0.1f * (std::norm(t[(size_t)i]) - pavg_[(size_t)j]);
    }
    std::copy(sbuf_.begin() + kSpecN / 2, sbuf_.end(), sbuf_.begin());   // 50 % overlap
    sfill_ = kSpecN / 2;
    specEval();
}

// Where is the fax signal in the channel? The FM carrier is the middle of a black line and a white line 800 Hz apart. Both are present
// in a picture and in the phasing (white with a short black pulse); a lone tone (start 300 Hz, stop 450 Hz, a steady carrier) has no
// partner and says nothing about the centre. Of all pairs of spectral peaks 800 Hz apart the one whose weaker peak is strongest is taken.
// Only the tops count: the lines of the 300 Hz start tone are 900 Hz apart, and their inner skirts would pass for a pair.
void FaxAudio::specEval() {
    const double df = kBaseRate / kSpecN;
    const int c0 = kSpecN / 2, half = static_cast<int>(9000.0 / df);
    const int lo = c0 - half, hi = c0 + half;                      // inclusive range of bins searched
    if (++evals_ < 8) return;                                      // let the average settle
    std::vector<float> tmp(pavg_.begin() + lo, pavg_.begin() + hi + 1);
    std::nth_element(tmp.begin(), tmp.begin() + static_cast<std::ptrdiff_t>(tmp.size() / 2), tmp.end());
    const double floorP = 1.44 * static_cast<double>(tmp[tmp.size() / 2]);
    if (!(floorP > 0)) return;
    const int sep = static_cast<int>(std::lround(800.0 / df)), tol = static_cast<int>(std::lround(60.0 / df));
    std::vector<double> sm((size_t)kSpecN, 0.0);                   // power of 5 bins around each bin
    for (int k = lo + 2; k <= hi - 2; k++) {
        double v = 0;
        for (int j = -2; j <= 2; j++) v += pavg_[(size_t)(k + j)];
        sm[(size_t)k] = v;
    }
    double strongest = 0;
    for (int k = lo + 2; k <= hi - 2; k++) strongest = std::max(strongest, sm[(size_t)k]);
    const auto top = [&](int k) {                                  // no larger value within 5 bins (a line gives a flat top of 3 bins)
        for (int j = std::max(lo + 2, k - 5); j <= std::min(hi - 2, k + 5); j++) if (sm[(size_t)j] > 1.001 * sm[(size_t)k]) return false;
        return true;
    };
    double best = 0;
    int bl = 0, bh = 0;
    for (int k = lo + 2; k + sep - tol <= hi - 2; k++) {
        const double pl = sm[(size_t)k];
        if (pl <= best || !top(k)) continue;
        double ph = 0; int ih = 0;
        for (int j = k + sep - tol; j <= k + sep + tol && j <= hi - 2; j++) if (sm[(size_t)j] > ph) { ph = sm[(size_t)j]; ih = j; }
        const double m = std::min(pl, ph);
        if (m > best && top(ih)) { best = m; bl = k; bh = ih; }
    }
    if (best < 5.0 * 12.0 * floorP || best < 0.005 * strongest) return;                        // no black and white pair (noise only, or a lone tone)
    // the low peak: the strongest bin around the chosen one, so that the plateau of equal values does not bias the middle
    int il = bl;
    for (int j = bl - 3; j <= bl + 3; j++) if (sm[(size_t)j] > sm[(size_t)il]) il = j;
    const double centre = (0.5 * (il + bh) - c0) * df;             // Hz from the dial
    const double want = centre - 1900.0;                           // shift that brings the centre to 1900 Hz (0 when tuned)
    if (hold_) return;                                             // receiving: the levels the decoder uses are fixed; the content of the picture biases the estimate
    const double target = std::fabs(want) > 150.0 ? want : 0.0;
    if (std::fabs(target - shift_) < 25.0) { agree_ = 0; return; }
    if (std::fabs(target - cand_) < 40.0) agree_++; else { cand_ = target; agree_ = 1; }
    if (agree_ >= 8) { shift_ = cand_; agree_ = 0; }
}

void FaxAudio::process(const cf32* x, size_t n, std::vector<float>& out) {
    for (size_t i = 0; i < n; i++) {
        specPush(x[i]);
        cf32 xi = x[i];
        if (shift_ != 0.0) {
            mixPh_ -= 2 * kPi * shift_ / kBaseRate;
            if (mixPh_ > kPi) mixPh_ -= 2 * kPi; else if (mixPh_ < -kPi) mixPh_ += 2 * kPi;
            xi *= cf32(static_cast<float>(std::cos(mixPh_)), static_cast<float>(std::sin(mixPh_)));
        }
        ring_[(size_t)pos_] = xi;
        if (++pos_ >= kFaxTaps) pos_ = 0;
        if (++phase_ < 2) continue;
        phase_ = 0;
        float ar = 0, ai = 0;
        int idx = pos_;
        for (int k = 0; k < kFaxTaps; k++) {
            const cf32 v = ring_[(size_t)idx], t = taps_[(size_t)k];
            ar += t.real() * v.real() - t.imag() * v.imag();
            ai += t.real() * v.imag() + t.imag() * v.real();
            if (++idx >= kFaxTaps) idx = 0;
        }
        const float mag = std::sqrt(ar * ar + ai * ai);
        env_ += (mag > env_ ? 0.01f : 0.00005f) * (mag - env_);       // fast attack, slow release
        const float g = 0.5f / (env_ + 1e-9f);
        out.push_back(ar * g);
    }
}

} // namespace marine
} // namespace dect2
