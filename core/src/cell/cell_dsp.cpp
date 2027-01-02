// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Cell towers: resampler, mixer and spectrum (cell_dsp.h).
#include "dect2/cell/cell_dsp.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>

namespace dect2::cell {

Resampler::Resampler(double cutoff, int halfLen) : fc_(std::max(0.005, std::min(0.5, cutoff))) {
    H_ = halfLen > 0 ? halfLen : std::max(8, (int)std::ceil(4.0 / fc_));   // about 8 zero crossings of the sinc each side
    const int n = 2 * H_ * kOver + 1;
    tab_.resize((size_t)n + 1);
    for (int i = 0; i <= n; i++) {
        const double t = (double)(i - H_ * kOver) / kOver;
        const double a = 2 * fc_ * t;
        const double s = std::fabs(a) < 1e-9 ? 1.0 : std::sin(M_PI * a) / (M_PI * a);
        const double u = t / H_;
        const double w = std::fabs(u) >= 1 ? 0.0 : 0.42 + 0.5 * std::cos(M_PI * u) + 0.08 * std::cos(2 * M_PI * u);   // Blackman
        tab_[(size_t)i] = (float)(2 * fc_ * s * w);
    }
    const int taps = 2 * H_;
    bank_.assign((size_t)(kOver + 1) * (size_t)(2 * taps), 0.f);
    for (int q = 0; q <= kOver; q++)
        for (int j = 0; j < taps; j++) {
            float* b = &bank_[((size_t)q * (size_t)taps + (size_t)j) * 2];
            b[0] = b[1] = tab_[(size_t)((taps - 1 - j) * kOver + q)];
        }
}

namespace {
// Two neighbouring rows of the bank against the same samples, blended by f. Every tap is there twice, for the real and the imaginary part; n values.
DECT2_SIMD_BODY void rowsBody(const float* x, const float* b0, const float* b1, int n, float f, float* out) {
    Vec8f a{}, b{}, c{}, d{}, v, w, t;
    int j = 0;
    for (; j + 16 <= n; j += 16) {
        DECT2_VEC_LOAD(v, x + j); DECT2_VEC_LOAD(w, x + j + 8);
        DECT2_VEC_LOAD(t, b0 + j); a += t * v; DECT2_VEC_LOAD(t, b0 + j + 8); c += t * w;
        DECT2_VEC_LOAD(t, b1 + j); b += t * v; DECT2_VEC_LOAD(t, b1 + j + 8); d += t * w;
    }
    a += c; b += d;
    a += (b - a) * f;
    float s[8];
    DECT2_VEC_STORE(s, a);
    float re = s[0] + s[2] + s[4] + s[6], im = s[1] + s[3] + s[5] + s[7];
    for (; j < n; j += 2) { const float h = b0[j] + f * (b1[j] - b0[j]); re += h * x[j]; im += h * x[j + 1]; }
    out[0] = re; out[1] = im;
}
DECT2_AVX2_DISPATCH(void, rows, (const float* x, const float* b0, const float* b1, int n, float f, float* out), (x, b0, b1, n, f, out))
} // namespace

void Resampler::run(const cf32* x, size_t n, double start, double step, cf32* out, size_t nOut) const {
    const float* tb = tab_.data();
    const int taps = 2 * H_;
    for (size_t o = 0; o < nOut; o++) {
        const double tau = start + (double)o * step;
        const long c = (long)std::floor(tau);
        const double fr = tau - (double)c;
        long i0 = c - H_ + 1, i1 = c + H_;
        float re = 0, im = 0;
        if (i1 < 0 || i0 >= (long)n) { out[o] = 0; continue; }
        if (i0 >= 0 && i1 < (long)n) {   // all taps inside: two contiguous rows of the bank (the fraction is the same for every tap), blended
            const double qf = fr * kOver;
            int q = (int)qf;
            if (q >= kOver) q = kOver - 1;
            const float f = (float)(qf - q);
            const float* b0 = &bank_[(size_t)q * (size_t)(2 * taps)];
            rows(reinterpret_cast<const float*>(x + i0), b0, b0 + 2 * taps, 2 * taps, f, reinterpret_cast<float*>(out + o));
            continue;
        }
        i0 = std::max(i0, 0L); i1 = std::min(i1, (long)n - 1);
        // tap for input i: h(tau - i) = tab[(tau - i + H) * kOver]
        double pos = (tau - (double)i0 + H_) * kOver;
        for (long i = i0; i <= i1; i++, pos -= kOver) {
            const int p = (int)pos;
            if (p < 0 || p >= (int)tab_.size() - 1) continue;
            const float f = (float)(pos - p);
            const float h = tb[p] + f * (tb[p + 1] - tb[p]);
            re += h * x[i].real(); im += h * x[i].imag();
        }
        (void)fr;
        out[o] = cf32(re, im);
    }
}

double mixDown(cf32* x, size_t n, double hz, double rate, double phase0) {
    const double w = -2 * M_PI * hz / rate;
    double ph = phase0;
    // the turns of one block of 1024 samples once, then every block by them from a fresh start: rounding never builds up, and the loop over the
    // samples runs several at a time
    constexpr size_t kBlk = 1024;
    float tc[kBlk], ts[kBlk];
    {
        const std::complex<double> st(std::cos(w), std::sin(w));
        std::complex<double> o(1, 0);
        for (size_t k = 0; k < std::min(kBlk, n); k++) { tc[k] = (float)o.real(); ts[k] = (float)o.imag(); o *= st; }
    }
    for (size_t i = 0; i < n; i += kBlk) {
        const size_t m = std::min(kBlk, n - i);
        const float c0 = (float)std::cos(ph), s0 = (float)std::sin(ph);
        float* p = reinterpret_cast<float*>(x + i);
        for (size_t k = 0; k < m; k++) {
            const float c = c0 * tc[k] - s0 * ts[k], s = c0 * ts[k] + s0 * tc[k], re = p[2 * k], im = p[2 * k + 1];
            p[2 * k] = re * c - im * s; p[2 * k + 1] = re * s + im * c;
        }
        ph = std::fmod(ph + w * (double)m, 2 * M_PI);
    }
    return ph;
}

std::vector<cf32> resampleBlock(const cf32* x, size_t n, double fsIn, double fsOut, double shiftHz, double bwHz, double start, size_t nOut, double clockScale) {
    const double step = fsIn / fsOut * clockScale;
    // only the part of the input that is needed is mixed
    const long a = std::max(0L, (long)std::floor(start) - 200), b = std::min((long)n, (long)std::ceil(start + step * (double)nOut) + 200);
    std::vector<cf32> m;
    if (b > a) m.assign(x + a, x + b);
    if (shiftHz != 0 && !m.empty()) mixDown(m.data(), m.size(), shiftHz, fsIn, -2 * M_PI * shiftHz / fsIn * (double)a);
    const Resampler rs(std::min(0.5, 0.5 * bwHz / fsIn), 0);
    std::vector<cf32> out(nOut);
    if (!m.empty()) rs.run(m.data(), m.size(), start - (double)a, step, out.data(), nOut);
    return out;
}

std::vector<float> welch(const cf32* x, size_t n, int nfft, int maxAvg) {
    std::vector<float> p((size_t)nfft, 0.f), w((size_t)nfft);
    for (int i = 0; i < nfft; i++) w[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * M_PI * i / nfft));
    Fft f(nfft);
    std::vector<cf32> b((size_t)nfft);
    const size_t segs = n / (size_t)nfft;
    if (segs == 0) return p;
    const size_t stride = std::max<size_t>(1, segs / (size_t)maxAvg);
    int cnt = 0;
    for (size_t s = 0; s < segs; s += stride) {
        for (int i = 0; i < nfft; i++) b[(size_t)i] = x[s * (size_t)nfft + (size_t)i] * w[(size_t)i];
        f.forward(b.data());
        for (int i = 0; i < nfft; i++) p[(size_t)((i + nfft / 2) % nfft)] += std::norm(b[(size_t)i]);
        cnt++;
    }
    for (auto& v : p) v /= (float)std::max(1, cnt) * (float)nfft;
    return p;
}

int pow2At(int n) { int p = 1; while (p < n) p <<= 1; return p; }

} // namespace dect2::cell
