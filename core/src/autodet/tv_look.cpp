// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/autodet/tv_look.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>
#include <complex>

namespace dect2 {
namespace autodet {

namespace {
struct Hyp { int std; bool sure; double lag, window, period, chan; int k; };   // seconds

std::vector<Hyp> hypotheses(LookMode m, const std::vector<double>& widths) {
    std::vector<Hyp> v;
    if (m == LookMode::Dvb) {
        for (double ch : widths) {
            const double T = ch < 2 ? 71.0 / 131e6 : 7 / (8e6 * ch);
            for (int k : {1, 2, 4, 8, 16, 32})
                for (double g : {1 / 4., 19 / 128., 1 / 8., 19 / 256., 1 / 16., 1 / 32., 1 / 128.}) {
                    const bool onlyT2 = k == 1 || k >= 16 || ch < 2;   // the guard may be read wrong, so it only decides which one goes first
                    const bool t2Guard = g == 19 / 128. || g == 19 / 256. || g == 1 / 128.;
                    const double L = 1024 * k * T;
                    v.push_back({onlyT2 || t2Guard ? TvDvbt2 : TvDvbt, onlyT2, L, L * g, L * (1 + g), ch, k});
                }
        }
    } else if (m == LookMode::Isdbt) {
        for (double ch : widths) for (int k : {2, 4, 8}) for (double g : {1 / 4., 1 / 8., 1 / 16., 1 / 32.}) {
            const double L = 126e-6 * k * 6 / ch;
            v.push_back({TvIsdbt, true, L, L * g, L * (1 + g), ch, k});
        }
    } else if (m == LookMode::Atsc3) {
        const double fs = 6.912e6;
        for (int k : {8, 16, 32}) for (int g : {192, 384, 512, 768, 1024, 1536, 2048, 2432, 3072, 3648, 4096, 4864})
            if (g < k * 512) v.push_back({TvAtsc3, true, 1024 * k / fs, g / fs, (1024 * k + g) / fs, 6, k});
    } else if (m == LookMode::Dtmb) {
        for (double ch : widths) {
            const double rs = 7.56e6 * ch / 8;
            v.push_back({TvDtmb, true, 255 / rs, 165 / rs, 4200 / rs, ch, 0});
            v.push_back({TvDtmb, true, 511 / rs, 434 / rs, 4725 / rs, ch, 0});
            v.push_back({TvDtmb, true, 4375 / rs, 595 / rs, 4375 / rs, ch, 0});   // PN595 is the same in every frame
        }
    } else v.push_back({TvUnknown, true, 2048 / 2.048e6, 504 / 2.048e6, 2552 / 2.048e6, 1.536, 2});
    return v;
}

// The mean (a DC line repeats at every lag) and everything outside of the channel out, with 60 kHz edges
std::vector<cf32> channelOnly(const cf32* x, size_t n, double rate, double cutMhz) {
    size_t N = 1;
    while (N < n) N *= 2;
    std::vector<cf32> a(x, x + n);
    std::complex<double> mean(0, 0);
    for (const cf32& v : a) mean += std::complex<double>(v);
    mean /= (double)n;
    for (cf32& v : a) v -= cf32(mean);
    const double half = cutMhz * 5e5, edge = 60e3;
    if (half + edge < rate / 2) {
        a.resize(N);
        Fft f((int)N);
        f.forward(a.data());
        for (size_t b = 0; b < N; b++) {
            const double fr = std::fabs((b < N / 2 ? (double)b : (double)b - (double)N) * rate / (double)N);
            if (fr >= half + edge) a[b] = cf32(0, 0);
            else if (fr > half) a[b] *= 0.5f + 0.5f * (float)std::cos(M_PI * (fr - half) / edge);
        }
        f.inverse(a.data());
        a.resize(n);
    }
    return a;
}
} // namespace

TvLook lookTv(const cf32* iq, size_t n, double rate, LookMode mode, double cutMhz, const std::vector<double>& widths) {
    TvLook best;
    if (n < 4096 || rate <= 0) return best;
    const std::vector<cf32> x = channelOnly(iq, n, rate, cutMhz);
    double p = 0;
    for (const cf32& v : x) p += std::norm(v);
    p /= (double)n;
    if (!(p > 0)) return best;
    double colour = 1;   // band-limited noise is not white: the products of neighbouring samples are not independent
    const size_t m = std::min<size_t>(n - 64, 60000);
    for (size_t l = 1; l <= 24; l++) {
        double re = 0, im = 0;
        for (size_t i = 0; i < m; i++) { const cf32 a = x[i], b = x[i + l]; re += a.real() * b.real() + a.imag() * b.imag(); im += a.imag() * b.real() - a.real() * b.imag(); }
        colour += 2 * (re * re + im * im) / ((double)m * (double)m * p * p);
    }
    // the running sum of x[n] x*[n+L], for one lag at a time: 16 bytes a sample, and a 32K symbol has nine lags to try
    std::vector<std::complex<double>> cs;
    const std::vector<Hyp> hyps = hypotheses(mode, widths);
    for (size_t g0 = 0, g1 = 0; g0 < hyps.size(); g0 = g1) {
        const double lag = hyps[g0].lag;
        while (g1 < hyps.size() && hyps[g1].lag == lag) g1++;   // the guard intervals of one symbol length share the sums
        const int slack = (int)std::ceil(lag * rate * 1e-4 - 0.3);
        for (int d = -slack; d <= slack; d++) {
          cs.clear();
          for (size_t hi = g0; hi < g1; hi++) {
            const Hyp& h = hyps[hi];
            const size_t L = (size_t)(std::llround(h.lag * rate) + d), W = (size_t)std::max(1LL, std::llround(h.window * rate) - 1);
            const double P = h.period * rate * (double)L / (h.lag * rate);
            if ((double)L + P > (double)n) continue;
            const size_t M = n - L;
            if (cs.empty()) {
                cs.resize(M + 1);
                double re = 0, im = 0;
                for (size_t i = 0; i < M; i++) {
                    const float a = x[i].real(), b = x[i].imag(), c = x[i + L].real(), e = x[i + L].imag();
                    re += a * c + b * e; im += b * c - a * e;
                    cs[i + 1] = {re, im};
                }
            }
            const std::complex<double> mean = cs[M] / (double)M;
            const double step = (double)std::max<size_t>(1, W / 16);
            for (double o = 0; o < P; o += step) {
                std::complex<double> s(0, 0);
                double cnt = 0;
                for (double q = o; q < (double)M; q += P) { const size_t a = (size_t)q, b = std::min(M, a + W); s += cs[b] - cs[a]; cnt += (double)(b - a); }
                if (cnt < (double)W) continue;
                const double z = std::abs(s - mean * cnt) / std::sqrt(cnt * colour) / p;
                if (z > best.z) { best.z = z; best.std = h.std; best.sure = h.sure; best.chanMhz = h.chan; best.fftK = h.k; }
            }
          }
        }
    }
    if (!best.named()) { best.std = TvUnknown; best.sure = false; }
    return best;
}

} // namespace autodet
} // namespace dect2
