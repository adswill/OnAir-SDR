// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// VDL Mode 2 receiver, the sample-rate part: see vdl2_dsp.h.
#include "vdl2_dsp.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace vdl2dsp {

using math::kPi;

// The kernels are written for a vector type V: eight floats in the AVX2 copy, four elsewhere. GCC takes an eight-float vector through memory on a
// processor whose registers hold four, which made these loops three times slower there. U is the same type in memory, at any address.
struct Four {
    typedef float V __attribute__((vector_size(16)));
    typedef float U __attribute__((vector_size(16), aligned(4), may_alias));
};
struct Eight {
    typedef float V __attribute__((vector_size(32)));
    typedef float U __attribute__((vector_size(32), aligned(4), may_alias));
};
#define VDL2_LOAD(p) (*(const typename K::U*)(p))
#define VDL2_STORE(p, v) (*(typename K::U*)(p) = (v))
#if defined(DECT2_X86_DISPATCH)
#define VDL2_DISPATCH(ret, name, params, args) \
    DECT2_AVX2_TARGET static ret name##Avx2 params { return name##Body<Eight> args; } \
    ret name params { if (cpuHasAvx2()) return name##Avx2 args; return name##Body<Four> args; }
#else
#define VDL2_DISPATCH(ret, name, params, args) \
    ret name params { return name##Body<Four> args; }
#endif

// ---------------------------------------------------------------- mixer

template <class K> DECT2_SIMD_BODY void mixTabBody(const float* xr, const float* xi, const float* tr, const float* ti, float cr, float ci, float* yr, float* yi, int n) {
    using V = typename K::V;
    constexpr int W = sizeof(V) / sizeof(float);
    int i = 0;
    for (; i + W <= n; i += W) {
        const V a = VDL2_LOAD(xr + i), b = VDL2_LOAD(xi + i), c = VDL2_LOAD(tr + i), d = VDL2_LOAD(ti + i);
        const V wr = c * cr - d * ci, wi = c * ci + d * cr;
        VDL2_STORE(yr + i, a * wr - b * wi); VDL2_STORE(yi + i, a * wi + b * wr);
    }
    for (; i < n; i++) {
        const float wr = tr[i] * cr - ti[i] * ci, wi = tr[i] * ci + ti[i] * cr;
        const float a = xr[i], b = xi[i];
        yr[i] = a * wr - b * wi; yi[i] = a * wi + b * wr;
    }
}
VDL2_DISPATCH(void, mixTab, (const float* xr, const float* xi, const float* tr, const float* ti, float cr, float ci, float* yr, float* yi, int n), (xr, xi, tr, ti, cr, ci, yr, yi, n))

void Mixer::setStep(double w) {
    rot_ *= std::complex<double>(tr_[pos_], ti_[pos_]);
    rot_ /= std::abs(rot_);
    pos_ = 0;
    for (int i = 0; i < kTab; i++) { tr_[i] = (float)std::cos(w * i); ti_[i] = (float)std::sin(w * i); }
    block_ = std::polar(1.0, w * kTab);
}

void Mixer::run(const float* xr, const float* xi, float* yr, float* yi, size_t n) {
    while (n > 0) {
        const int m = (int)std::min<size_t>(n, (size_t)(kTab - pos_));
        mixTab(xr, xi, tr_ + pos_, ti_ + pos_, (float)rot_.real(), (float)rot_.imag(), yr, yi, m);
        xr += m; xi += m; yr += m; yi += m; n -= (size_t)m;
        if ((pos_ += m) == kTab) {
            pos_ = 0;
            const double a = rot_.real(), b = rot_.imag(), c = block_.real(), d = block_.imag();
            const double r = a * c - b * d, i = a * d + b * c, g = 1.5 - 0.5 * (r * r + i * i);   // one step towards length 1
            rot_ = {r * g, i * g};
        }
    }
}

// ---------------------------------------------------------------- FIR

template <class K> DECT2_SIMD_BODY void fir2Body(const float* ar, const float* ai, int decim, const float* h, int taps, float* outR, float* outI, size_t n) {
    using V = typename K::V;
    constexpr int W = sizeof(V) / sizeof(float);
    for (size_t i = 0; i < n; i++) {
        const float* x = ar + i * (size_t)decim;
        const float* y = ai + i * (size_t)decim;
        V r0 = {}, r1 = {}, r2 = {}, r3 = {}, i0 = {}, i1 = {}, i2 = {}, i3 = {};
        int k = 0;
        for (; k + 4 * W <= taps; k += 4 * W) {
            const V c0 = VDL2_LOAD(h + k), c1 = VDL2_LOAD(h + k + W), c2 = VDL2_LOAD(h + k + 2 * W), c3 = VDL2_LOAD(h + k + 3 * W);
            r0 += c0 * VDL2_LOAD(x + k); r1 += c1 * VDL2_LOAD(x + k + W); r2 += c2 * VDL2_LOAD(x + k + 2 * W); r3 += c3 * VDL2_LOAD(x + k + 3 * W);
            i0 += c0 * VDL2_LOAD(y + k); i1 += c1 * VDL2_LOAD(y + k + W); i2 += c2 * VDL2_LOAD(y + k + 2 * W); i3 += c3 * VDL2_LOAD(y + k + 3 * W);
        }
        for (; k + W <= taps; k += W) { const V c = VDL2_LOAD(h + k); r0 += c * VDL2_LOAD(x + k); i0 += c * VDL2_LOAD(y + k); }
        r0 = (r0 + r1) + (r2 + r3); i0 = (i0 + i1) + (i2 + i3);
        float a[W], b[W], sr = 0, si = 0;
        VDL2_STORE(a, r0); VDL2_STORE(b, i0);
        for (int l = 0; l < W; l++) { sr += a[l]; si += b[l]; }
        for (; k < taps; k++) { sr += h[k] * x[k]; si += h[k] * y[k]; }
        outR[i] = sr; outI[i] = si;
    }
}
VDL2_DISPATCH(void, fir2, (const float* ar, const float* ai, int decim, const float* h, int taps, float* outR, float* outI, size_t n), (ar, ai, decim, h, taps, outR, outI, n))

void Decimator::configure(std::vector<float> taps, int decim) {
    h_ = std::move(taps); decim_ = decim;
    hist_ = h_.size() - 1; skip_ = 0;
    re_.assign(hist_, 0.f); im_.assign(hist_, 0.f);
}

size_t Decimator::run(size_t n, std::vector<float>& outR, std::vector<float>& outI) {
    const size_t cnt = n > skip_ ? (n - skip_ - 1) / (size_t)decim_ + 1 : 0;
    outR.resize(cnt); outI.resize(cnt);
    if (cnt) fir2(re_.data() + skip_, im_.data() + skip_, decim_, h_.data(), (int)h_.size(), outR.data(), outI.data(), cnt);
    skip_ = skip_ + cnt * (size_t)decim_ - n;
    std::memmove(re_.data(), re_.data() + n, hist_ * sizeof(float));
    std::memmove(im_.data(), im_.data() + n, hist_ * sizeof(float));
    return cnt;
}

// ---------------------------------------------------------------- burst search

template <class K> DECT2_SIMD_BODY uint32_t searchMask32Body(const float* xr, const float* xi, const SearchPlan& p, float floor3, float thr) {
    // the sums below carry 16 to 60 rounded terms (errors of about 1e-5 of the energy at most); the bounds give way by 1e-3
    const float e0 = floor3 * kTrainSyms * (1 - 1e-3f), part = 4 * 0.3f / kTrainSyms * (1 - 1e-3f);
    const float m0 = thr * (kTrainSyms - 1) / kTrainSyms * (1 - 1e-3f);
    uint32_t out = 0;
    using V = typename K::V;
    constexpr int W = sizeof(V) / sizeof(float);
    for (int b = 0; b < 32; b += W) {
        V g[4] = {};                                     // the energy of each quarter of the sequence
        for (int q = 0; q < kTrainSyms; q++) { const V r = VDL2_LOAD(xr + b + p.off[q]), i = VDL2_LOAD(xi + b + p.off[q]); g[q >> 2] += r * r + i * i; }
        const V head = g[0], tail = g[3], e = (g[0] + g[1]) + (g[2] + g[3]);
        float ev[W], hv[W], tv[W], gv[W];
        VDL2_STORE(ev, e); VDL2_STORE(hv, head); VDL2_STORE(tv, tail);
        uint32_t m = 0;
        for (int l = 0; l < W; l++) m |= (uint32_t)((ev[l] > e0) & (hv[l] > part * ev[l]) & (tv[l] > part * ev[l])) << l;
        if (!m) continue;
        V dr = {}, di = {}, pr = VDL2_LOAD(xr + b + p.off[0]), pi = VDL2_LOAD(xi + b + p.off[0]);
        for (int q = 1; q < kTrainSyms; q++) {
            const V r = VDL2_LOAD(xr + b + p.off[q]), i = VDL2_LOAD(xi + b + p.off[q]);
            const V a = r * pr + i * pi, c = i * pr - r * pi;
            dr += a * p.cr[q - 1] - c * p.ci[q - 1];
            di += a * p.ci[q - 1] + c * p.cr[q - 1];
            pr = r; pi = i;
        }
        dr /= e; di /= e;                                // against the energy, so that very weak or strong samples stay in the range of a float
        VDL2_STORE(gv, dr * dr + di * di);
        for (int l = 0; l < W; l++) if (gv[l] < m0 * m0 && ev[l] > 1e-30f && ev[l] < 1e30f) m &= ~(1u << l);
        out |= m << b;
    }
    return out;
}
VDL2_DISPATCH(uint32_t, searchMask32, (const float* xr, const float* xi, const SearchPlan& p, float floor3, float thr), (xr, xi, p, floor3, thr))

// ---------------------------------------------------------------- filters and the split of the decimation

std::vector<float> lowpass(int n, double cutoff) {
    if (!(n & 1)) n++;
    std::vector<float> h((size_t)n);
    double sum = 0;
    const int m = n / 2;
    for (int i = 0; i < n; i++) {
        const double k = i - m;
        const double s = k == 0 ? 2 * cutoff : std::sin(2 * kPi * cutoff * k) / (kPi * k);
        const double w = 0.42 - 0.5 * std::cos(2 * kPi * i / (n - 1)) + 0.08 * std::cos(4 * kPi * i / (n - 1));
        h[(size_t)i] = (float)(s * w);
        sum += s * w;
    }
    for (auto& v : h) v = (float)(v / sum);
    return h;
}

static int channelTapCount(double fsIn, double fsOut) { return (int)std::ceil(6.6 * fsIn / std::max(10e3, fsOut - 16.6e3 - 22e3)); }
std::vector<float> channelTaps(double fsIn, double fsOut) {
    if (fsIn < fsOut * 1.5) return {1.f};
    const double stop = fsOut - 16.6e3, pass = 22e3;
    return lowpass(channelTapCount(fsIn, fsOut), (pass + stop) * 0.5 / fsIn * 0.8);
}
std::vector<float> groupTaps(double rate, int D, double halfHz, int taps) { return lowpass(taps, 0.5 * (halfHz + (rate / D - halfHz)) / rate); }

FrontPlan planFront(const std::vector<double>& off, double rate, int M) {
    FrontPlan best;
    const double fs1 = rate / M;
    const int N = (int)off.size();
    for (int D = 1; D <= M; D++) {
        if (M % D) continue;
        FrontPlan p;
        p.D = D;
        const double fd = rate / D;
        // costs in multiply-adds per second: a mixed sample counts as 24, a filter tap as 2
        p.cost = N * (24 * fd + (D == M ? 0 : 2.0 * channelTapCount(fd, fs1) * fs1));
        if (D == 1) p.groups.push_back({0, 0, N, 0});
        else for (int a = 0; a < N;) {
            // as many neighbours as leave the filter a fifth of the rate for its slope
            int b = a + 1;
            const auto slope = [&](int e) { return fd - (off[(size_t)e - 1] - off[(size_t)a]) - 2 * kChanHalfHz; };
            while (b < N && slope(b + 1) >= 0.2 * fd) b++;
            if (slope(b) < 0.2 * fd) { p.cost = 1e300; break; }
            const int taps = (int)std::ceil(5.5 * rate / slope(b)) | 1;
            p.groups.push_back({0.5 * (off[(size_t)a] + off[(size_t)b - 1]), a, b - a, taps});
            p.cost += 24 * rate + 2.0 * taps * fd;
            a = b;
        }
        if (best.groups.empty() || p.cost < best.cost) best = std::move(p);
    }
    return best;
}

} // namespace vdl2dsp
} // namespace dect2
