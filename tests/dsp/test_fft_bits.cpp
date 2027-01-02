// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The faster portable kernels give the same bits as the plain loops they replaced (docs/PERFORMANCE-CORE.md):
//  - fftSplit (portable radix-2: the bit reversal as a tiled gather with the first stage, NEON passes of three stages, the first of them with the bit reversal on 64-bit ARM) against the old
//    loop, copied here verbatim, for every size 2 .. 2^20, forward and inverse. With AVX2 and NEON the butterflies' rounding is written out
//    in the kernel, so there the loop has it written out too, and the error against a double precision transform must not exceed the old loop's;
//    the same bits again for repeated calls, for arrays at odd addresses, and from two threads that start with no tables built;
//  - RationalResampler (NEON: interleaved samples, outputs in order) against the split path's arithmetic (the portable desamp's
//    8 partial sums), for several ratios and random block sizes.
// Built with the portable kernels (DECT2_PORTABLE) from the sources themselves, so it checks what Windows and Linux run on any machine.
#include "dect2/dsp/cic3.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/resampler.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/tap_line.h"
#include "../../core/src/dsp/decim_fir.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <thread>
#include <utility>
#include <vector>

using namespace dect2;

namespace {

// the old portable FFT (dsp_compat.cpp before 0.3.0), unchanged, compiled the way it was (an AVX2 + FMA copy on x86, picked at run time)
DECT2_SIMD_BODY void refForwardBody(float* __restrict re, float* __restrict im, int log2n) {
    const int n = 1 << log2n;
    static std::vector<uint32_t> revs[24];   // the tables are kept (as the old code did), for the timing below
    static std::vector<float> wrs[24], wis[24];
    std::vector<uint32_t>& rev = revs[log2n];
    std::vector<float>&wrv = wrs[log2n], &wiv = wis[log2n];
    if (rev.empty()) {
        rev.resize((size_t)n); wrv.resize((size_t)n); wiv.resize((size_t)n);
        for (int i = 0; i < n; i++) {
            uint32_t r = 0;
            for (int b = 0; b < log2n; b++) if (i & (1 << b)) r |= 1u << (log2n - 1 - b);
            rev[i] = r;
        }
        for (int h = 1; h < n; h <<= 1)
            for (int k = 0; k < h; k++) {
                const double a = -M_PI * k / h;
                wrv[h - 1 + k] = (float)std::cos(a);
                wiv[h - 1 + k] = (float)std::sin(a);
            }
    }
    for (int i = 0; i < n; i++) {
        const uint32_t j = rev[i];
        if (j > (uint32_t)i) { std::swap(re[i], re[j]); std::swap(im[i], im[j]); }
    }
    for (int i = 0; i < n; i += 2) {
        const float ar = re[i], ai = im[i], br = re[i + 1], bi = im[i + 1];
        re[i] = ar + br; im[i] = ai + bi; re[i + 1] = ar - br; im[i + 1] = ai - bi;
    }
    for (int h = 2; h < n; h <<= 1) {
        const float* __restrict wr = &wrv[h - 1];
        const float* __restrict wi = &wiv[h - 1];
        for (int i = 0; i < n; i += 2 * h) {
            float* __restrict ar = re + i;
            float* __restrict ai = im + i;
            float* __restrict br = re + i + h;
            float* __restrict bi = im + i + h;
            for (int j = 0; j < h; j++) {
                const float tr = wr[j] * br[j] - wi[j] * bi[j];
                const float ti = wr[j] * bi[j] + wi[j] * br[j];
                br[j] = ar[j] - tr; bi[j] = ai[j] - ti;
                ar[j] += tr; ai[j] += ti;
            }
        }
    }
}

DECT2_AVX2_DISPATCH(void, refForward, (float* __restrict re, float* __restrict im, int log2n), (re, im, log2n))

// The same loop with exact control of the rounding (F float: the first product of each sum fused, the second rounded, as the AVX2 kernel), or in double
template <class F> void explicitForward(std::vector<F>& re, std::vector<F>& im, int log2n) {
    const size_t n = (size_t)1 << log2n;
    for (size_t i = 0; i < n; i++) {
        size_t r = 0;
        for (int b = 0; b < log2n; b++) if (i >> b & 1) r |= (size_t)1 << (log2n - 1 - b);
        if (r > i) { std::swap(re[i], re[r]); std::swap(im[i], im[r]); }
    }
    for (size_t h = 1; h < n; h <<= 1) {
        std::vector<F> wr(h), wi(h);
        for (size_t k = 0; k < h; k++) { const double a = -M_PI * (double)k / (double)h; wr[k] = (F)std::cos(a); wi[k] = (F)std::sin(a); }
        for (size_t i = 0; i < n; i += 2 * h) for (size_t j = 0; j < h; j++) {
            F &ar = re[i + j], &ai = im[i + j], &br = re[i + j + h], &bi = im[i + j + h];
            if (h == 1) { const F tr = br, ti = bi; br = ar - tr; bi = ai - ti; ar += tr; ai += ti; continue; }
            const volatile F p = wi[j] * bi, q = wi[j] * br;   // volatile: not fused
            const F tr = std::fma(wr[j], br, -p), ti = std::fma(wr[j], bi, q);
            br = ar - tr; bi = ai - ti;
            ar += tr; ai += ti;
        }
    }
}
// true where the kernel fuses explicitly (NEON, AVX2); elsewhere it is the plain loop
bool writtenOut() {
#if defined(__ARM_NEON) && defined(__GNUC__) && !defined(DECT2_NO_SIMD)
    return true;
#elif defined(DECT2_X86_DISPATCH)
    return cpuHasAvx2();
#else
    return false;
#endif
}
double rmsError(const std::vector<float>& a, const std::vector<float>& b, const std::vector<double>& x, const std::vector<double>& y) {
    double e = 0, p = 0;
    for (size_t i = 0; i < a.size(); i++) { e += (a[i] - x[i]) * (a[i] - x[i]) + (b[i] - y[i]) * (b[i] - y[i]); p += x[i] * x[i] + y[i] * y[i]; }
    return std::sqrt(e / p);
}

// every size and direction in this thread, with im right behind re at an address that is not a multiple of 16 bytes; twice over the same input
void allSizes(const std::vector<float>& in, std::vector<std::vector<float>>& out, bool& repeats) {
    for (int lg = 1; lg <= 20; lg++) for (int inv = 0; inv < 2; inv++) {
        const size_t n = (size_t)1 << lg;
        std::vector<float> a(2 * n + 1), b;
        for (int k = 0; k < 2; k++) {
            std::copy(in.begin(), in.begin() + (std::ptrdiff_t)(2 * n), a.begin() + 1);
            fftSplit(a.data() + 1, a.data() + 1 + n, lg, inv != 0);
            if (!k) b = a;
        }
        if (std::memcmp(a.data() + 1, b.data() + 1, 2 * n * sizeof(float)) != 0) repeats = false;
        out.push_back(std::move(a));
    }
}

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) { std::printf("FAIL: %s\n", what); failures++; }
}

} // namespace

int main() {
    std::mt19937 rng(11);
    std::normal_distribution<float> nd(0.f, 1.f);
    {   // first of all, while no table exists: two threads build and use them together
        std::vector<float> in((size_t)2 << 20);
        for (auto& v : in) v = nd(rng);
        std::vector<std::vector<float>> out[2];
        bool repeats[2] = {true, true};
        std::thread other([&] { allSizes(in, out[1], repeats[1]); });
        allSizes(in, out[0], repeats[0]);
        other.join();
        check(repeats[0] && repeats[1], "repeated calls give the same bits");
        bool same = true, plain = true;
        for (int lg = 1; lg <= 20; lg++) for (int inv = 0; inv < 2; inv++) {
            const size_t n = (size_t)1 << lg, k = (size_t)(2 * (lg - 1) + inv);
            const float *p = out[0][k].data() + 1, *q = out[1][k].data() + 1;
            if (std::memcmp(p, q, 2 * n * sizeof(float)) != 0) same = false;
            std::vector<float> a(in.begin(), in.begin() + (std::ptrdiff_t)n), b(in.begin() + (std::ptrdiff_t)n, in.begin() + (std::ptrdiff_t)(2 * n));
            fftSplit(a.data(), b.data(), lg, inv != 0);
            if (std::memcmp(p, a.data(), n * sizeof(float)) != 0 || std::memcmp(p + n, b.data(), n * sizeof(float)) != 0) plain = false;
        }
        check(same, "two threads get the same bits");
        check(plain, "the place of the arrays in memory does not change the bits");
    }
    for (int lg = 1; lg <= 20; lg++) {
        const int n = 1 << lg;
        std::vector<float> re(n), im(n);
        for (int i = 0; i < n; i++) { re[i] = nd(rng); im[i] = nd(rng); }
        for (int inv = 0; inv < 2; inv++) {
            std::vector<float> a = re, b = im, c = re, d = im;
            fftSplit(a.data(), b.data(), lg, inv != 0);
            if (inv) refForward(d.data(), c.data(), lg); else refForward(c.data(), d.data(), lg);
            char what[64];
            std::snprintf(what, sizeof what, "fft 2^%d %s", lg, inv ? "inverse" : "forward");
            if (writtenOut()) {
                std::vector<double> x(re.begin(), re.end()), y(im.begin(), im.end());
                if (inv) explicitForward(y, x, lg); else explicitForward(x, y, lg);
                const double now = rmsError(a, b, x, y), before = rmsError(c, d, x, y);
                if (!inv) std::printf("%s: error %.3g, the old loop %.3g\n", what, now, before);
                check(now <= 1.05 * before + 2e-8, "the error is not larger than the old loop's");
                c = re; d = im;
                if (inv) explicitForward(d, c, lg); else explicitForward(c, d, lg);
            }
            check(std::memcmp(a.data(), c.data(), sizeof(float) * n) == 0 && std::memcmp(b.data(), d.data(), sizeof(float) * n) == 0, what);
        }
        // how long one takes
        {
            std::vector<float> a = re, b = im;
            const int reps = std::max(1, (1 << 22) / n);
            double best[2] = {1e9, 1e9};
            for (int k = 0; k < 3; k++) for (int old = 0; old < 2; old++) {
                const auto t0 = std::chrono::steady_clock::now();
                for (int q = 0; q < reps; q++) { a = re; b = im; if (old) refForward(a.data(), b.data(), lg); else fftSplit(a.data(), b.data(), lg, false); }
                best[old] = std::min(best[old], std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / reps);
            }
            if (lg >= 8) std::printf("fft 2^%d: %.1f us, the old loop %.1f us\n", lg, best[0], best[1]);
        }
    }

    // resampler: the default path (interleaved where NEON runs) against the split path (deinterleave, desamp per phase), random block sizes
    struct Case { double in, out, occ; };
    for (const Case& cs : {Case{10e6, 64e6 / 7, 0}, Case{10e6, 64e6 / 7, 6817 * (64e6 / 7) / 8192.0}, Case{2.4e6, 48e3, 12500},
                           Case{2.5e6, 2.048e6, 0}, Case{8e6, 6e6, 0}}) {
        std::vector<cf32> in(400000);
        for (auto& v : in) v = cf32(nd(rng), nd(rng));
        RationalResampler a; a.allowFastX86(false); a.configure(cs.in, cs.out, nullptr, cs.occ);   // (the AVX2 path rounds in another order: below)
        std::vector<cf32> outA;
        for (size_t i = 0; i < in.size();) {
            const size_t m = std::min<size_t>(in.size() - i, 1 + rng() % 30000);
            a.process(in.data() + i, m, outA);
            i += m;
        }
        RationalResampler b; b.configure(cs.in, cs.out, nullptr, cs.occ); b.allowInterleaved(false);
        std::vector<cf32> outB;
        for (size_t i = 0; i < in.size();) {
            const size_t m = std::min<size_t>(in.size() - i, 1 + rng() % 20000);
            b.process(in.data() + i, m, outB);
            i += m;
        }
        const size_t nn = std::min(outA.size(), outB.size());
        char what[96];
        std::snprintf(what, sizeof what, "resampler %.4g -> %.4g: interleaved and split paths give the same bits", cs.in, cs.out);
        check(nn > 1000 && std::memcmp(outA.data(), outB.data(), nn * sizeof(cf32)) == 0, what);
        // as the receivers use it: with AVX2 the sums are in another order. The same bits however the input is cut, and the split path's values
        std::vector<cf32> outC[2];
        for (int k = 0; k < 2; k++) {
            RationalResampler c; c.configure(cs.in, cs.out, nullptr, cs.occ);
            for (size_t i = 0; i < in.size();) {
                const size_t m = std::min<size_t>(in.size() - i, k ? 1 + rng() % 3000 : in.size());
                c.process(in.data() + i, m, outC[k]);
                i += m;
            }
        }
        const size_t nc = std::min({outC[0].size(), outC[1].size(), outB.size()});
        std::snprintf(what, sizeof what, "resampler %.4g -> %.4g: the same bits for any block size", cs.in, cs.out);
        check(nc > 1000 && std::memcmp(outC[0].data(), outC[1].data(), nc * sizeof(cf32)) == 0, what);
        double d = 0, pw = 0;
        for (size_t i = 0; i < nc; i++) { d += std::norm(outC[0][i] - outB[i]); pw += std::norm(outB[i]); }
        std::snprintf(what, sizeof what, "resampler %.4g -> %.4g: within -120 dB of the split path", cs.in, cs.out);
        check(d <= 1e-12 * pw, what);
    }
    // the filter memory: the sum with the taps, the oldest value first, as a ring read with a remainder a tap gives it
    for (size_t n : {1, 7, 8, 31, 36, 129}) {
        char what[64];
        dsp::TapLine line; dsp::TapLineC linec;
        line.assign(n); linec.assign(n);
        std::vector<float> taps(n), ring(n, 0.f);
        for (float& v : taps) v = (float)((double)rng() / 4294967296.0 - 0.5);
        double worst = 0;
        bool oldest = true;
        for (size_t i = 0; i < 3 * n + 5; i++) {
            const float v = (float)((double)rng() / 4294967296.0 - 0.5);
            ring[i % n] = v;
            line.push(v); linec.push({v, -2 * v});
            double want = 0;
            for (size_t k = 0; k < n; k++) want += (double)taps[k] * ring[(i + 1 + k) % n];
            const auto c = linec.sum(taps.data());
            worst = std::max({worst, std::fabs(line.sum(taps.data()) - want), std::fabs(c.real() - want), std::fabs(c.imag() + 2 * want)});
            oldest &= line.data()[0] == ring[(i + 1) % n] && line.data()[n - 1] == v;
        }
        std::snprintf(what, sizeof what, "filter memory of %zu values", n);
        check(worst < 1e-5 && oldest, what);
    }
    // the decimating filter with a cascade's taps against the cascade itself, in one piece and cut at random
    for (int D : {1, 2, 20, 41}) {
        char what[64];
        std::vector<cf32> x(6000), whole, cut;
        for (cf32& v : x) v = {(float)((double)rng() / 4294967296.0 - 0.5), (float)((double)rng() / 4294967296.0 - 0.5)};
        dsp::DecimFir a, b;
        a.configure(dsp::cicTaps(3, D), D); b.configure(dsp::cicTaps(3, D), D);
        whole = a.process(x.data(), x.size());
        for (size_t i = 0, k; i < x.size(); i += k) {
            k = std::min<size_t>(1 + rng() % 90, x.size() - i);
            const auto& o = b.process(&x[i], k);
            cut.insert(cut.end(), o.begin(), o.end());
        }
        Cic3 cic;
        double worst = 0;
        size_t n = 0;
        for (size_t i = 0; i < x.size(); i++) {
            cic.integrate(x[i]);
            if ((i + 1) % (size_t)D) continue;
            const std::complex<double> want = cic.comb() / ((double)D * D * D);
            if (n < whole.size()) worst = std::max(worst, std::abs(std::complex<double>(whole[n]) - want));
            n++;
        }
        bool same = whole.size() == n && cut.size() == n;
        for (size_t i = 0; same && i < n; i++) same = std::abs(whole[i] - cut[i]) < 1e-6f;
        std::snprintf(what, sizeof what, "decimating filter, 3 stages by %d", D);
        check(same && worst < 3e-6, what);
    }
    // one bad or wild value does not touch the others
    {
        std::vector<cf32> x(1500, cf32(0.5f, -0.25f)), y(1500);
        x[3] = cf32(NAN, 1); x[700] = cf32(1, INFINITY); x[1200] = cf32(1e30f, -3);
        const double p = dsp::cleanPower(x.data(), x.size(), y.data(), 16.f);
        check(y[3] == cf32(0, 0) && y[700] == cf32(0, 0) && y[1200] == cf32(16, -3) && y[4] == x[4] && std::fabs(p - (1497 * 0.3125 + 265)) < 1e-3, "bad values silenced");
    }
    if (failures) return 1;
    std::printf("fft and resampler kernels: same bits as the plain loops\n");
    return 0;
}
