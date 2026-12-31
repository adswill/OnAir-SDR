// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sample-rate loops of the ISM sensors and Sigfox receivers: see ism_dsp.h.
#include "ism_dsp.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace ismdsp {

namespace {
// The kernels are written for a vector type: eight floats in the AVX2 copy, four elsewhere (GCC takes an eight-float vector through memory
// on a processor whose registers hold four). U is the same type in memory, at any address.
struct Four {
    typedef float V __attribute__((vector_size(16)));
    typedef float U __attribute__((vector_size(16), aligned(4), may_alias));
};
struct Eight {
    typedef float V __attribute__((vector_size(32)));
    typedef float U __attribute__((vector_size(32), aligned(4), may_alias));
};
#define ISM_LOAD(p) (*(const typename K::U*)(p))
#if defined(DECT2_X86_DISPATCH)
#define ISM_DISPATCH(ret, name, params, args) \
    DECT2_AVX2_TARGET static ret name##Avx2 params { return name##Body<Eight> args; } \
    static ret name params { if (cpuHasAvx2()) return name##Avx2 args; return name##Body<Four> args; }
#else
#define ISM_DISPATCH(ret, name, params, args) \
    static ret name params { return name##Body<Four> args; }
#endif

// the sum of x[i] * (hr[i] + j hi[i]) over n floats (n / 2 samples)
template <class K> DECT2_SIMD_BODY void dotBody(const float* x, const float* hr, const float* hi, size_t n, float* out) {
    using V = typename K::V;
    constexpr size_t W = sizeof(V) / sizeof(float);
    V a0 = {}, a1 = {}, b0 = {}, b1 = {};
    size_t i = 0;
    for (; i + 2 * W <= n; i += 2 * W) {
        const V u = ISM_LOAD(x + i), v = ISM_LOAD(x + i + W);
        a0 += u * ISM_LOAD(hr + i); b0 += u * ISM_LOAD(hi + i);
        a1 += v * ISM_LOAD(hr + i + W); b1 += v * ISM_LOAD(hi + i + W);
    }
    for (; i + W <= n; i += W) { const V u = ISM_LOAD(x + i); a0 += u * ISM_LOAD(hr + i); b0 += u * ISM_LOAD(hi + i); }
    a0 += a1; b0 += b1;
    float re = 0, im = 0;
    for (size_t l = 0; l < W; l += 2) { re += a0[l] - b0[l + 1]; im += a0[l + 1] + b0[l]; }
    for (; i < n; i += 2) { re += x[i] * hr[i] - x[i + 1] * hi[i]; im += x[i + 1] * hr[i] + x[i] * hi[i]; }
    out[0] = re; out[1] = im;
}

template <class K> DECT2_SIMD_BODY void firBody(const float* x, size_t hop, const float* hr, const float* hi, size_t n, float* y, size_t m) {
    for (size_t k = 0; k < m; k++) dotBody<K>(x + k * hop, hr, hi, n, y + 2 * k);
}
ISM_DISPATCH(void, fir, (const float* x, size_t hop, const float* hr, const float* hi, size_t n, float* y, size_t m), (x, hop, hr, hi, n, y, m))

template <class K> DECT2_SIMD_BODY void blocksBody(const float* x, const size_t* at, const float* hr, const float* hi, float* b, size_t m) {
    for (size_t k = 0; k < m; k++) dotBody<K>(x + 2 * at[k], hr, hi, 2 * (at[k + 1] - at[k]), b + 2 * k);
}
ISM_DISPATCH(void, blocks, (const float* x, const size_t* at, const float* hr, const float* hi, float* b, size_t m), (x, at, hr, hi, b, m))

template <class K> DECT2_SIMD_BODY float powerBody(const float* x, size_t n) {
    using V = typename K::V;
    constexpr size_t W = sizeof(V) / sizeof(float);
    V a = {}, b = {};
    size_t i = 0;
    for (; i + 2 * W <= n; i += 2 * W) { const V u = ISM_LOAD(x + i), v = ISM_LOAD(x + i + W); a += u * u; b += v * v; }
    a += b;
    float s = 0;
    for (size_t l = 0; l < W; l++) s += a[l];
    for (; i < n; i++) s += x[i] * x[i];
    return s;
}
ISM_DISPATCH(float, power, (const float* x, size_t n), (x, n))
} // namespace

double cleanCopy(const cf32* x, cf32* out, size_t n) {
    double tot = 0;
    for (size_t i = 0; i < n;) {
        const size_t m = std::min<size_t>(1024, n - i);
        const float p = power(reinterpret_cast<const float*>(x + i), 2 * m);
        if (std::isfinite(p)) { std::memcpy(static_cast<void*>(out + i), x + i, m * sizeof(cf32)); tot += p; }
        else
            for (size_t k = i; k < i + m; k++) {
                const bool ok = std::isfinite(x[k].real()) && std::isfinite(x[k].imag());
                out[k] = ok ? x[k] : cf32(0, 0);
                tot += std::norm(out[k]);
            }
        i += m;
    }
    return tot;
}

void ToneTaps::set(const float* taps, size_t n, double w) {
    re.resize(2 * n); im.resize(2 * n);
    for (size_t i = 0; i < n; i++) {
        const double h = taps ? (double)taps[i] : 1.0, a = w * (double)i;
        re[2 * i] = re[2 * i + 1] = (float)(h * std::cos(a));
        im[2 * i] = im[2 * i + 1] = (float)(h * std::sin(a));
    }
}

void blockSums(const cf32* x, const size_t* at, const ToneTaps& t, cf32* b, size_t n) {
    blocks(reinterpret_cast<const float*>(x), at, t.re.data(), t.im.data(), reinterpret_cast<float*>(b), n);
}

void ToneFir::configure(const std::vector<float>& taps, double w, size_t dec) {
    t_.set(taps.data(), taps.size(), w);
    dec_ = dec;
    ph_ = {1, 0};
    step_ = std::polar(1.0, w * (double)dec);
}

void ToneFir::run(const cf32* x, cf32* y, size_t n) {
    fir(reinterpret_cast<const float*>(x), 2 * dec_, t_.re.data(), t_.im.data(), t_.re.size(), reinterpret_cast<float*>(y), n);
    for (size_t k = 0; k < n; k++) {
        y[k] *= cf32((float)ph_.real(), (float)ph_.imag());
        ph_ *= step_;
        if ((k & 1023) == 1023) ph_ /= std::abs(ph_);
    }
    ph_ /= std::abs(ph_);
}

} // namespace ismdsp
} // namespace dect2
