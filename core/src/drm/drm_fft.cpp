// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Mixed radix decimation in time FFT (radix 4, 2, 3, 5 and a general odd radix for the rest).
#include "dect2/drm/drm_fft.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 { namespace drm {

DrmFft::DrmFft(int n) : n_(n < 1 ? 1 : n) {
    int rest = n_;
    // radix 4 first (fewer passes), then 2, 3, 5, and any other prime
    for (int p : {4, 2, 3, 5}) while (rest % p == 0) { rest /= p; factors_.push_back(p); factors_.push_back(0); }
    for (int p = 7; rest > 1; p += 2) while (rest % p == 0) { rest /= p; factors_.push_back(p); factors_.push_back(0); }
    int m = n_;
    for (size_t i = 0; i < factors_.size(); i += 2) { m /= factors_[i]; factors_[i + 1] = m; }
    tw_.resize((size_t)n_);
    for (int i = 0; i < n_; i++) {
        const double a = -2.0 * M_PI * (double)i / (double)n_;
        tw_[(size_t)i] = cf32((float)std::cos(a), (float)std::sin(a));
    }
    int maxp = 2;
    for (size_t i = 0; i < factors_.size(); i += 2) maxp = std::max(maxp, factors_[i]);
    scratch_.resize((size_t)maxp);
    tmp_.resize((size_t)n_);
}

void DrmFft::run(cf32* x, bool inv) const {
    if (n_ == 1) return;
    std::memcpy(tmp_.data(), x, sizeof(cf32) * (size_t)n_);
    work(x, tmp_.data(), 1, factors_.data(), inv);
}

namespace {
inline cf32 mul(cf32 a, cf32 b) { return {a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()}; }   // no test for NaN

// The butterflies of one pass. Every twiddle index is below the length (u < m, and m p fstride is the length), so nothing is taken modulo it.
template <bool inv> void butterflies(cf32* out, int p, int m, size_t fstride, const cf32* table, cf32* s) {
    auto tw = [table](size_t i) { const cf32 t = table[i]; return inv ? std::conj(t) : t; };
    if (p == 2) {
        for (int u = 0; u < m; u++) {
            const cf32 t = mul(out[u + m], tw((size_t)u * fstride));
            out[u + m] = out[u] - t;
            out[u] += t;
        }
    } else if (p == 4) {
        cf32 *o1 = out + m, *o2 = o1 + m, *o3 = o2 + m;
        for (int u = 0; u < m; u++) {
            const size_t k = (size_t)u * fstride;
            const cf32 a0 = out[u], a1 = mul(o1[u], tw(k)), a2 = mul(o2[u], tw(2 * k)), a3 = mul(o3[u], tw(3 * k));
            const cf32 s02 = a0 + a2, d02 = a0 - a2, s13 = a1 + a3, d13 = a1 - a3;
            // multiplication by -j (forward) or +j (inverse)
            const cf32 jd = inv ? cf32(-d13.imag(), d13.real()) : cf32(d13.imag(), -d13.real());
            out[u] = s02 + s13;
            o1[u] = d02 + jd;
            o2[u] = s02 - s13;
            o3[u] = d02 - jd;
        }
    } else {
        const size_t step = (size_t)m * fstride;   // the length / p
        for (int u = 0; u < m; u++) {
            for (int q = 0; q < p; q++) s[q] = mul(out[u + q * m], tw((size_t)u * (size_t)q * fstride));
            for (int k = 0; k < p; k++) {
                cf32 acc = s[0];
                for (int q = 1, r = k; q < p; q++) { acc += mul(s[q], tw(step * (size_t)r)); r += k; if (r >= p) r -= p; }
                out[u + k * m] = acc;
            }
        }
    }
}
}

void DrmFft::work(cf32* out, const cf32* in, size_t fstride, const int* factors, bool inv) const {
    const int p = factors[0], m = factors[1];
    cf32* const end = out + (size_t)p * (size_t)m;
    if (m == 1) {
        for (cf32* o = out; o != end; ++o, in += fstride) *o = *in;
    } else {
        for (cf32* o = out; o != end; o += m, in += fstride) work(o, in, fstride * (size_t)p, factors + 2, inv);
    }
    if (inv) butterflies<true>(out, p, m, fstride, tw_.data(), scratch_.data());
    else butterflies<false>(out, p, m, fstride, tw_.data(), scratch_.data());
}

}} // namespace dect2::drm
