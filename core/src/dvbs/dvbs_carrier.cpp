// QPSK carrier recovery, see dvbs_carrier.h.
#include "dvbs_carrier.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include "dect2/common/mathconst.h"
#if defined(DECT2_X86_DISPATCH) && defined(__SSE2__) && !defined(DECT2_NO_SIMD)
#include <immintrin.h>
#define DVBS_PLL_AVX2 1
#endif

namespace dect2 {
namespace dvbs {

namespace {
using dect2::math::kPi;
}

QpskEstimate qpskEstimate(const cf32* z, size_t n) {
    QpskEstimate e;
    int lg = 0;
    while ((size_t)(2 << lg) <= n && lg < 14) lg++;
    if (lg < 9) return e;
    const int N = 1 << lg;
    std::vector<float> re(N), im(N);
    for (int i = 0; i < N; i++) {
        // the fourth power of the symbol with its amplitude limited: a tone at four times the carrier offset
        const float a = std::abs(z[i]);
        cf32 u = a > 1e-9f ? z[i] / a : cf32(1, 0);
        const cf32 u2 = u * u;
        const cf32 u4 = u2 * u2;
        re[i] = u4.real(); im[i] = u4.imag();
    }
    fftSplit(re.data(), im.data(), lg, false);
    std::vector<float> mag(N);
    double sum = 0;
    for (int i = 0; i < N; i++) { mag[i] = std::sqrt(re[i] * re[i] + im[i] * im[i]); sum += (double)mag[i] * mag[i]; }
    int kp = 0;
    for (int i = 1; i < N; i++) if (mag[i] > mag[kp]) kp = i;
    const double mean = (sum - (double)mag[kp] * mag[kp]) / (N - 1);
    e.ratio = (double)mag[kp] * mag[kp] / std::max(1e-30, mean);
    // parabolic interpolation of the line position
    const float a = mag[(kp + N - 1) % N], b = mag[kp], c = mag[(kp + 1) % N];
    const double den = (double)a - 2.0 * b + c;
    const double d = den != 0 ? 0.5 * ((double)a - c) / den : 0.0;
    double f4 = ((double)kp + d) / N;
    if (f4 > 0.5) f4 -= 1.0;
    e.freq = f4 / 4.0;
    // phase of the tone at the first symbol: the DFT value at the peak bin carries the phase of the tone plus the offset of the line from the bin centre
    const double argX = std::atan2((double)im[kp], (double)re[kp]);
    const double phi4 = argX - kPi * d * (N - 1.0) / N - kPi;      // the fourth power of a QPSK point is -1
    e.phase = std::fmod(phi4 / 4.0, kPi / 2);
    e.ok = e.ratio > 25.0;
    return e;
}

void QpskPll::setBandwidth(double bnT, double zeta) {
    const double kd = 1.4;
    const double th = bnT / (zeta + 1.0 / (4.0 * zeta));
    const double d = 1.0 + 2.0 * zeta * th + th * th;
    kp_ = 4.0 * zeta * th / d / kd;
    ki_ = 4.0 * th * th / d / kd;
}

void QpskPll::start(double freq, double phase, double bnT, double zeta) {
    theta_ = phase;
    omega_ = 2 * kPi * freq;
    setBandwidth(bnT, zeta);
    lock_ = 0; sigma2_ = 0.1f; amp_ = dect2::math::k1OverSqrt2f;
    m2_ = 1; m4_ = 1; c4re_ = 0; count_ = 0;
}

namespace {
bool gReferenceMath = false;
// sine and cosine of x in [-pi, pi] to about 1e-8 (Taylor series on [-pi/2, pi/2]), tanh from a bit-built exponential: the detector needs no more
__attribute__((always_inline)) inline void fastSinCos(float x, float& s, float& c) {
    const float kPiF = 3.14159265358979f, kHalf = 1.57079632679490f;
    const bool hi = x > kHalf, lo = x < -kHalf;
    const float sg = (hi || lo) ? -1.f : 1.f;
    x = hi ? kPiF - x : (lo ? -kPiF - x : x);
    const float x2 = x * x;
    s = x * (1.f + x2 * (-1.6666667e-1f + x2 * (8.3333333e-3f + x2 * (-1.9841270e-4f + x2 * (2.7557319e-6f + x2 * -2.5052108e-8f)))));
    c = sg * (1.f + x2 * (-0.5f + x2 * (4.1666668e-2f + x2 * (-1.3888889e-3f + x2 * (2.4801587e-5f + x2 * -2.7557319e-7f)))));
}
inline float fastTanh(float x) {
    const float a = std::min(std::fabs(x), 9.f);
    float y = -2.88539008f * a;                         // -2 a log2(e)
    const float fl = std::floor(y);
    const float f = y - fl;                             // 2^f on [0, 1)
    const float p = 1.f + f * (0.69314718f + f * (0.24022651f + f * (0.05550411f + f * (0.00961813f + f * (0.00133336f + f * (0.00015404f + f * (0.0000152527f + f * 0.00000132f)))))));
    int32_t bits; memcpy(&bits, &p, 4);
    bits += (int32_t)fl << 23;
    float t; memcpy(&t, &bits, 4);                      // exp(-2a)
    const float r = (1.f - t) / (1.f + t);
    return x < 0 ? -r : r;
}
}
void qpskPllReferenceMath(bool on) { gReferenceMath = on; }
static bool gRefPath = false;
void dvbsReferencePath(bool on) { gRefPath = on; gReferenceMath = on; }
bool dvbsReferencePath() { return gRefPath; }

// Eight symbols at a time: the phase of each from the block's start phase and the frequency, the detector for all eight in vector code, and one
// update of the loop per block from the summed error. The loop bandwidth is a few hundredths of the symbol rate, so a delay of eight symbols in
// the update changes nothing a receiver could see, and the per symbol chain of sine, tanh and update (about 50 ns) is gone.
namespace {
constexpr int kPllB = 8;
inline float wrapPi(float a) { return a - 6.28318530718f * std::floor(a * 0.15915494309f + 0.5f); }
inline float fastTanhV(float x) {
    const float a = std::min(std::fabs(x), 9.f);
    const float y = -2.88539008f * a;
    const float fl = std::floor(y);
    const float f = y - fl;
    const float p = 1.f + f * (0.69314718f + f * (0.24022651f + f * (0.05550411f + f * (0.00961813f + f * (0.00133336f + f * (0.00015404f + f * (0.0000152527f + f * 0.00000132f)))))));
    const int32_t e = ((int32_t)fl + 127) << 23;
    float ex; memcpy(&ex, &e, 4);
    const float t = p * ex;
    const float r = (1.f - t) / (1.f + t);
    return x < 0 ? -r : r;
}

#if defined(DVBS_PLL_AVX2)
DECT2_AVX2_TARGET DECT2_SIMD_BODY __m256 fastTanhAvx2(__m256 x) {
    const __m256 signMask = _mm256_set1_ps(-0.0f);
    const __m256 absMask = _mm256_andnot_ps(signMask, x);
    const __m256 a = _mm256_min_ps(absMask, _mm256_set1_ps(9.f));
    const __m256 y = _mm256_mul_ps(_mm256_set1_ps(-2.88539008f), a);
    const __m256 fl = _mm256_floor_ps(y);
    const __m256 f = _mm256_sub_ps(y, fl);
    __m256 p = _mm256_set1_ps(0.00000132f);
    p = _mm256_fmadd_ps(p, f, _mm256_set1_ps(0.0000152527f));
    p = _mm256_fmadd_ps(p, f, _mm256_set1_ps(0.00015404f));
    p = _mm256_fmadd_ps(p, f, _mm256_set1_ps(0.00133336f));
    p = _mm256_fmadd_ps(p, f, _mm256_set1_ps(0.00961813f));
    p = _mm256_fmadd_ps(p, f, _mm256_set1_ps(0.05550411f));
    p = _mm256_fmadd_ps(p, f, _mm256_set1_ps(0.24022651f));
    p = _mm256_fmadd_ps(p, f, _mm256_set1_ps(0.69314718f));
    p = _mm256_fmadd_ps(p, f, _mm256_set1_ps(1.f));
    const __m256i ei = _mm256_slli_epi32(_mm256_add_epi32(_mm256_cvttps_epi32(fl), _mm256_set1_epi32(127)), 23);
    const __m256 t = _mm256_mul_ps(p, _mm256_castsi256_ps(ei));
    const __m256 one = _mm256_set1_ps(1.f);
    const __m256 r = _mm256_div_ps(_mm256_sub_ps(one, t), _mm256_add_ps(one, t));
    return _mm256_xor_ps(r, _mm256_and_ps(x, signMask));
}

DECT2_AVX2_TARGET DECT2_SIMD_BODY void fastSinCosAvx2(__m256 a, __m256& s, __m256& c) {
    // wrapPi
    const __m256 kTwoPi = _mm256_set1_ps(6.28318530718f);
    const __m256 kInvTwoPi = _mm256_set1_ps(0.15915494309f);
    const __m256 kHalf = _mm256_set1_ps(0.5f);
    __m256 x = _mm256_fnmadd_ps(kTwoPi, _mm256_floor_ps(_mm256_fmadd_ps(a, kInvTwoPi, kHalf)), a);
    // fold [-pi, pi] -> [-pi/2, pi/2]
    const __m256 kPiF = _mm256_set1_ps(3.14159265358979f);
    const __m256 kHalfPi = _mm256_set1_ps(1.57079632679490f);
    const __m256 hi = _mm256_cmp_ps(x, kHalfPi, _CMP_GT_OQ);
    const __m256 lo = _mm256_cmp_ps(x, _mm256_set1_ps(-1.57079632679490f), _CMP_LT_OQ);
    const __m256 flip = _mm256_or_ps(hi, lo);
    const __m256 sg = _mm256_blendv_ps(_mm256_set1_ps(1.f), _mm256_set1_ps(-1.f), flip);
    x = _mm256_blendv_ps(x, _mm256_sub_ps(_mm256_set1_ps(-3.14159265358979f), x), lo);
    x = _mm256_blendv_ps(x, _mm256_sub_ps(kPiF, x), hi);
    const __m256 x2 = _mm256_mul_ps(x, x);
    __m256 ps = _mm256_set1_ps(-2.5052108e-8f);
    ps = _mm256_fmadd_ps(ps, x2, _mm256_set1_ps(2.7557319e-6f));
    ps = _mm256_fmadd_ps(ps, x2, _mm256_set1_ps(-1.9841270e-4f));
    ps = _mm256_fmadd_ps(ps, x2, _mm256_set1_ps(8.3333333e-3f));
    ps = _mm256_fmadd_ps(ps, x2, _mm256_set1_ps(-1.6666667e-1f));
    s = _mm256_mul_ps(x, _mm256_fmadd_ps(ps, x2, _mm256_set1_ps(1.f)));
    __m256 pc = _mm256_set1_ps(-2.7557319e-7f);
    pc = _mm256_fmadd_ps(pc, x2, _mm256_set1_ps(2.4801587e-5f));
    pc = _mm256_fmadd_ps(pc, x2, _mm256_set1_ps(-1.3888889e-3f));
    pc = _mm256_fmadd_ps(pc, x2, _mm256_set1_ps(4.1666668e-2f));
    pc = _mm256_fmadd_ps(pc, x2, _mm256_set1_ps(-0.5f));
    c = _mm256_mul_ps(sg, _mm256_fmadd_ps(pc, x2, _mm256_set1_ps(1.f)));
}

DECT2_AVX2_TARGET DECT2_SIMD_BODY void sum4Avx2(__m256 s0, __m256 s1, __m256 s2, __m256 s3, float out[4]) {
    const __m128 a = _mm_add_ps(_mm256_castps256_ps128(s0), _mm256_extractf128_ps(s0, 1));
    const __m128 b = _mm_add_ps(_mm256_castps256_ps128(s1), _mm256_extractf128_ps(s1, 1));
    const __m128 c = _mm_add_ps(_mm256_castps256_ps128(s2), _mm256_extractf128_ps(s2, 1));
    const __m128 d = _mm_add_ps(_mm256_castps256_ps128(s3), _mm256_extractf128_ps(s3, 1));
    const __m128 t0 = _mm_unpacklo_ps(a, b), t1 = _mm_unpackhi_ps(a, b);
    const __m128 t2 = _mm_unpacklo_ps(c, d), t3 = _mm_unpackhi_ps(c, d);
    const __m128 p0 = _mm_add_ps(t0, t1), p1 = _mm_add_ps(t2, t3);
    _mm_storeu_ps(out, _mm_add_ps(_mm_movelh_ps(p0, p1), _mm_movehl_ps(p1, p0)));
}
#endif
}

#if defined(DVBS_PLL_AVX2)
DECT2_AVX2_TARGET void QpskPll::processAvx2(const cf32* z, size_t n, cf32* out) {
    double m2 = 0, m4 = 0, c4 = 0;
    float gain = amp_ / std::max(sigma2_, 1e-3f);
    const float* zf = reinterpret_cast<const float*>(z);
    float* of = reinterpret_cast<float*>(out);
    const __m256 kIdx = _mm256_setr_ps(0.f, 1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 7.f);
    size_t i = 0;
    for (; i + kPllB <= n; i += kPllB) {
        const __m256 a = _mm256_loadu_ps(zf + 2 * i);
        const __m256 b = _mm256_loadu_ps(zf + 2 * i + 8);
        const __m256 lo = _mm256_permute2f128_ps(a, b, 0x20);
        const __m256 hi = _mm256_permute2f128_ps(a, b, 0x31);
        const __m256 cr = _mm256_shuffle_ps(lo, hi, 0x88);
        const __m256 ci = _mm256_shuffle_ps(lo, hi, 0xdd);
        const __m256 ang = _mm256_fmadd_ps(kIdx, _mm256_set1_ps((float)omega_), _mm256_set1_ps((float)theta_));
        __m256 sn, cs;
        fastSinCosAvx2(ang, sn, cs);
        const __m256 r = _mm256_fmadd_ps(cr, cs, _mm256_mul_ps(ci, sn));
        const __m256 q = _mm256_fmsub_ps(ci, cs, _mm256_mul_ps(cr, sn));
        // interleave (r, q) back to complex float output
        const __m256 u0 = _mm256_unpacklo_ps(r, q);
        const __m256 u1 = _mm256_unpackhi_ps(r, q);
        _mm256_storeu_ps(of + 2 * i, _mm256_permute2f128_ps(u0, u1, 0x20));
        _mm256_storeu_ps(of + 2 * i + 8, _mm256_permute2f128_ps(u0, u1, 0x31));
        const __m256 vg = _mm256_set1_ps(gain);
        const __m256 ti = fastTanhAvx2(_mm256_mul_ps(vg, r));
        const __m256 tq = fastTanhAvx2(_mm256_mul_ps(vg, q));
        const __m256 er = _mm256_fmsub_ps(ti, q, _mm256_mul_ps(tq, r));
        const __m256 r2 = _mm256_mul_ps(r, r), q2 = _mm256_mul_ps(q, q);
        const __m256 pw = _mm256_add_ps(r2, q2);
        const __m256 a2 = _mm256_sub_ps(r2, q2);
        const __m256 b2 = _mm256_mul_ps(_mm256_add_ps(r, r), q);
        const __m256 c4v = _mm256_fmsub_ps(a2, a2, _mm256_mul_ps(b2, b2));
        float sums[4];
        sum4Avx2(er, pw, _mm256_mul_ps(pw, pw), c4v, sums);
        m2 += sums[1]; m4 += sums[2]; c4 += sums[3];
        theta_ += (double)kPllB * omega_ + kp_ * sums[0];
        omega_ += ki_ * sums[0];
        if (theta_ > kPi) theta_ -= 2 * kPi; else if (theta_ < -kPi) theta_ += 2 * kPi;
        const size_t c0 = count_;
        count_ += kPllB;
        if ((count_ >> 8) != (c0 >> 8)) {
            const double M2 = m2_, M4 = m4_;
            const double S = std::sqrt(std::max(0.0, 2 * M2 * M2 - M4)), N = std::max(1e-4, M2 - S);
            sigma2_ = (float)std::min(2.0, N / 2.0);
            amp_ = (float)std::sqrt(S / 2.0);
            gain = amp_ / std::max(sigma2_, 1e-3f);
            snrDb_ = (float)(10 * std::log10(std::max(1e-6, S / N)));
        }
    }
    if (i < n) {
        const int m = (int)(n - i);
        const float th0 = (float)theta_, om = (float)omega_;
        float E = 0.f, sp = 0.f, sp2 = 0.f, sc = 0.f;
        for (int k = 0; k < m; k++) {
            const float cr = zf[2 * (i + k)], ci = zf[2 * (i + k) + 1];
            float cs, sn;
            fastSinCos(wrapPi(th0 + (float)k * om), sn, cs);
            const float r = cr * cs + ci * sn, q = ci * cs - cr * sn;
            of[2 * (i + k)] = r; of[2 * (i + k) + 1] = q;
            const float ti = fastTanhV(gain * r), tq = fastTanhV(gain * q);
            E += ti * q - tq * r;
            const float pp = r * r + q * q;
            sp += pp; sp2 += pp * pp;
            const float a2 = r * r - q * q, b2 = 2.f * r * q;
            sc += a2 * a2 - b2 * b2;
        }
        m2 += sp; m4 += sp2; c4 += sc;
        theta_ += (double)m * omega_ + kp_ * E;
        omega_ += ki_ * E;
        if (theta_ > kPi) theta_ -= 2 * kPi; else if (theta_ < -kPi) theta_ += 2 * kPi;
        const size_t c0 = count_;
        count_ += (size_t)m;
        if ((count_ >> 8) != (c0 >> 8)) {
            const double M2 = m2_, M4 = m4_;
            const double S = std::sqrt(std::max(0.0, 2 * M2 * M2 - M4)), N = std::max(1e-4, M2 - S);
            sigma2_ = (float)std::min(2.0, N / 2.0);
            amp_ = (float)std::sqrt(S / 2.0);
            gain = amp_ / std::max(sigma2_, 1e-3f);
            snrDb_ = (float)(10 * std::log10(std::max(1e-6, S / N)));
        }
    }
    if (n) {
        const double w = std::min(1.0, (double)n / 2048.0);
        m2_ += w * (m2 / n - m2_); m4_ += w * (m4 / n - m4_);
        const double pw = std::max(1e-9, m4 / n);
        c4re_ += w * (-(c4 / n) / pw - c4re_);
        lock_ = (float)std::max(0.0, std::min(1.0, c4re_ * (1.0 + 0.0)));
    }
}
#endif

void QpskPll::process(const cf32* z, size_t n, cf32* out) {
    if (gReferenceMath) { processReference(z, n, out); return; }
#if defined(DVBS_PLL_AVX2)
    if (cpuHasAvx2()) { processAvx2(z, n, out); return; }
#endif
    double m2 = 0, m4 = 0, c4 = 0;
    float gain = amp_ / std::max(sigma2_, 1e-3f);
    const float* zf = reinterpret_cast<const float*>(z);
    float* of = reinterpret_cast<float*>(out);
    for (size_t i = 0; i < n; i += kPllB) {
        const int m = (int)std::min<size_t>(kPllB, n - i);
        const float th0 = (float)theta_, om = (float)omega_;
        float yr[kPllB], yi[kPllB], er[kPllB], pw[kPllB], c4v[kPllB];
        float xr[kPllB] = {}, xi[kPllB] = {};
        for (int k = 0; k < m; k++) { xr[k] = zf[2 * (i + k)]; xi[k] = zf[2 * (i + k) + 1]; }
#pragma clang loop vectorize(enable)
        for (int k = 0; k < kPllB; k++) {
            const float cr = xr[k], ci = xi[k];
            float cs, sn;
            fastSinCos(wrapPi(th0 + (float)k * om), sn, cs);
            const float r = cr * cs + ci * sn, q = ci * cs - cr * sn;
            yr[k] = r; yi[k] = q;
            const float ti = fastTanhV(gain * r), tq = fastTanhV(gain * q);
            er[k] = (k < m ? 1.f : 0.f) * (ti * q - tq * r);
            const float pp = r * r + q * q;
            pw[k] = k < m ? pp : 0.f;
            const float a2 = r * r - q * q, b2 = 2.f * r * q;
            c4v[k] = k < m ? a2 * a2 - b2 * b2 : 0.f;
        }
        float E = 0.f, sp = 0.f, sp2 = 0.f, sc = 0.f;
        for (int k = 0; k < kPllB; k++) { E += er[k]; sp += pw[k]; sp2 += pw[k] * pw[k]; sc += c4v[k]; }
        for (int k = 0; k < m; k++) { of[2 * (i + k)] = yr[k]; of[2 * (i + k) + 1] = yi[k]; }
        m2 += sp; m4 += sp2; c4 += sc;
        theta_ += (double)m * omega_ + kp_ * E;
        omega_ += ki_ * E;
        if (theta_ > kPi) theta_ -= 2 * kPi; else if (theta_ < -kPi) theta_ += 2 * kPi;
        const size_t c0 = count_;
        count_ += (size_t)m;
        if ((count_ >> 8) != (c0 >> 8)) {
            const double M2 = m2_, M4 = m4_;
            const double S = std::sqrt(std::max(0.0, 2 * M2 * M2 - M4)), N = std::max(1e-4, M2 - S);
            sigma2_ = (float)std::min(2.0, N / 2.0);
            amp_ = (float)std::sqrt(S / 2.0);
            gain = amp_ / std::max(sigma2_, 1e-3f);
            snrDb_ = (float)(10 * std::log10(std::max(1e-6, S / N)));
        }
    }
    if (n) {
        const double w = std::min(1.0, (double)n / 2048.0);
        m2_ += w * (m2 / n - m2_); m4_ += w * (m4 / n - m4_);
        const double pw = std::max(1e-9, m4 / n);
        c4re_ += w * (-(c4 / n) / pw - c4re_);
        lock_ = (float)std::max(0.0, std::min(1.0, c4re_ * (1.0 + 0.0)));
    }
}

void QpskPll::processReference(const cf32* z, size_t n, cf32* out) {
    const bool ref = true;
    double m2 = 0, m4 = 0, c4 = 0;
    // the detector is the maximum likelihood one for QPSK: the hard decisions are replaced by tanh of the soft ones, with the noise from the
    // moment estimate. At high signal to noise ratio this is the usual Costas detector.
    float gain = amp_ / std::max(sigma2_, 1e-3f);
    for (size_t i = 0; i < n; i++) {
        float cs, sn;
        if (ref) { cs = (float)std::cos(theta_); sn = (float)std::sin(theta_); } else fastSinCos((float)theta_, sn, cs);
        const cf32 y(z[i].real() * cs + z[i].imag() * sn, z[i].imag() * cs - z[i].real() * sn);    // z * e^{-j theta}
        out[i] = y;
        const float ti = ref ? std::tanh(gain * y.real()) : fastTanh(gain * y.real()), tq = ref ? std::tanh(gain * y.imag()) : fastTanh(gain * y.imag());
        const float e = ti * y.imag() - tq * y.real();           // Im(y * conj(soft decision)) up to the constant factor A
        theta_ += omega_ + kp_ * e;
        omega_ += ki_ * e;
        if (theta_ > kPi) theta_ -= 2 * kPi; else if (theta_ < -kPi) theta_ += 2 * kPi;
        const double p = (double)y.real() * y.real() + (double)y.imag() * y.imag();
        m2 += p; m4 += p * p;
        const double a2 = (double)y.real() * y.real() - (double)y.imag() * y.imag();
        const double b2 = 2.0 * y.real() * y.imag();
        c4 += a2 * a2 - b2 * b2;                                   // Re(y^4)
        if ((++count_ & 255) == 0) {
            // noise per real dimension from the amplitude moments (constant modulus signal): S = sqrt(2 M2^2 - M4), N = M2 - S
            const double M2 = m2_, M4 = m4_;
            const double S = std::sqrt(std::max(0.0, 2 * M2 * M2 - M4)), N = std::max(1e-4, M2 - S);
            sigma2_ = (float)std::min(2.0, N / 2.0);
            amp_ = (float)std::sqrt(S / 2.0);
            gain = amp_ / std::max(sigma2_, 1e-3f);
            snrDb_ = (float)(10 * std::log10(std::max(1e-6, S / N)));
        }
    }
    if (n) {
        const double w = std::min(1.0, (double)n / 2048.0);
        m2_ += w * (m2 / n - m2_); m4_ += w * (m4 / n - m4_);
        const double pw = std::max(1e-9, m4 / n);
        c4re_ += w * (-(c4 / n) / pw - c4re_);
        lock_ = (float)std::max(0.0, std::min(1.0, c4re_ * (1.0 + 0.0)));
    }
}

} // namespace dvbs
} // namespace dect2
