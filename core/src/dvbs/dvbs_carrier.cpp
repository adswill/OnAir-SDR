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
    if (lg < 9) return e;                               // under 512 symbols the line does not stand out of the spectrum
    const int N = 1 << lg;
    // the fourth power of the symbol with its amplitude limited: a tone at four times the carrier offset
    std::vector<float> re(N), im(N);
    for (int i = 0; i < N; i++) {
        const float a = math::mag(z[i]);
        const cf32 unit = a > 1e-9f ? z[i] / a : cf32(1, 0);
        const cf32 square = unit * unit;
        const cf32 fourth = square * square;
        re[i] = fourth.real();
        im[i] = fourth.imag();
    }
    fftSplit(re.data(), im.data(), lg, false);
    std::vector<float> mag(N);
    double sum = 0;
    int peak = 0;
    for (int i = 0; i < N; i++) {
        mag[i] = std::sqrt(re[i] * re[i] + im[i] * im[i]);
        sum += (double)mag[i] * mag[i];
        if (mag[i] > mag[peak]) peak = i;
    }
    const double mean = (sum - (double)mag[peak] * mag[peak]) / (N - 1);
    e.ratio = (double)mag[peak] * mag[peak] / std::max(1e-30, mean);
    // parabolic interpolation of the line position
    const float left = mag[(peak + N - 1) % N];
    const float centre = mag[peak];
    const float right = mag[(peak + 1) % N];
    const double curve = (double)left - 2.0 * centre + right;
    const double d = curve != 0 ? 0.5 * ((double)left - right) / curve : 0.0;
    double f4 = ((double)peak + d) / N;
    if (f4 > 0.5) f4 -= 1.0;
    e.freq = f4 / 4.0;
    // phase of the tone at the first symbol: the DFT value at the peak bin carries the phase of the tone plus the offset of the line from the bin centre
    const double argX = std::atan2((double)im[peak], (double)re[peak]);
    const double phi4 = argX - kPi * d * (N - 1.0) / N - kPi;      // the fourth power of a QPSK point is -1
    e.phase = std::fmod(phi4 / 4.0, kPi / 2);
    e.ok = e.ratio > 25.0;                              // 14 dB over the mean: noise alone has its highest bin near ln(16384) = 9.7 times the mean
    return e;
}

void QpskPll::setBandwidth(double bnT, double zeta) {
    const double kd = 1.4;                              // slope of the detector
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

static bool gReferencePath = false;
void dvbsReferencePath(bool on) { gReferencePath = on; }
bool dvbsReferencePath() { return gReferencePath; }

// The fast loop takes eight symbols at a time: the phase of each from the block's start phase and the frequency, the detector for all eight in
// vector code, and one update of the loop per block from the summed error. The loop bandwidth is a few hundredths of the symbol rate, so a delay
// of eight symbols in the update changes nothing a receiver could see, and the per symbol chain of sine, tanh and update (about 50 ns) is gone.
//
// The helpers are always inlined: inside processAvx2 their multiply-adds are then fused as the vector code around them does it.
#define DVBS_INLINE static inline __attribute__((always_inline))

namespace {
constexpr int kPllBlock = 8;

struct BlockSums {
    float error = 0.f;          // of the phase detector
    float power = 0.f;          // |y|^2
    float power2 = 0.f;         // |y|^4
    float fourth = 0.f;         // Re(y^4)
};
}

DVBS_INLINE float wrapPi(float a) { return a - 6.28318530718f * std::floor(a * 0.15915494309f + 0.5f); }

// sine and cosine of x in [-pi, pi] to about 1e-8 (Taylor series on [-pi/2, pi/2]): the detector needs no more
DVBS_INLINE void fastSinCos(float x, float& s, float& c) {
    const float kPiF = 3.14159265358979f;
    const float kHalfPi = 1.57079632679490f;
    const bool hi = x > kHalfPi;
    const bool lo = x < -kHalfPi;
    const float cosSign = (hi || lo) ? -1.f : 1.f;
    x = hi ? kPiF - x : (lo ? -kPiF - x : x);
    const float x2 = x * x;
    s = x * (1.f + x2 * (-1.6666667e-1f + x2 * (8.3333333e-3f + x2 * (-1.9841270e-4f + x2 * (2.7557319e-6f + x2 * -2.5052108e-8f)))));
    c = cosSign * (1.f + x2 * (-0.5f + x2 * (4.1666668e-2f + x2 * (-1.3888889e-3f + x2 * (2.4801587e-5f + x2 * -2.7557319e-7f)))));
}

// tanh(x) = (1 - t) / (1 + t) with t = exp(-2|x|) = 2^y; the whole part of y goes into the exponent bits, the fraction through a polynomial
DVBS_INLINE float fastTanh(float x) {
    const float a = std::min(std::fabs(x), 9.f);        // tanh(9) is 1 in single precision
    const float y = -2.88539008f * a;                   // -2 a log2(e)
    const float whole = std::floor(y);
    const float f = y - whole;
    const float p = 1.f + f * (0.69314718f + f * (0.24022651f + f * (0.05550411f + f * (0.00961813f + f * (0.00133336f + f * (0.00015404f + f * (0.0000152527f + f * 0.00000132f)))))));
    const int32_t bits = ((int32_t)whole + 127) << 23;
    float scale;
    memcpy(&scale, &bits, 4);
    const float t = p * scale;
    const float r = (1.f - t) / (1.f + t);
    return x < 0 ? -r : r;
}

// Turns m <= 8 symbols (re, im pairs) back by phase, phase + omega, ... and sums what the loop needs. All eight lanes always run, with the
// missing symbols masked out, so that the compiler can vectorise the loop.
DVBS_INLINE BlockSums detectBlock(const float* in, float* out, int m, float phase, float omega, float gain) {
    float xr[kPllBlock] = {}, xi[kPllBlock] = {};
    for (int k = 0; k < m; k++) {
        xr[k] = in[2 * k];
        xi[k] = in[2 * k + 1];
    }
    float yr[kPllBlock], yi[kPllBlock], error[kPllBlock], power[kPllBlock], fourth[kPllBlock];
#pragma clang loop vectorize(enable)
    for (int k = 0; k < kPllBlock; k++) {
        float cs, sn;
        fastSinCos(wrapPi(phase + (float)k * omega), sn, cs);
        const float r = xr[k] * cs + xi[k] * sn;
        const float q = xi[k] * cs - xr[k] * sn;
        yr[k] = r;
        yi[k] = q;
        const float softR = fastTanh(gain * r);
        const float softQ = fastTanh(gain * q);
        error[k] = (k < m ? 1.f : 0.f) * (softR * q - softQ * r);
        const float pw = r * r + q * q;
        power[k] = k < m ? pw : 0.f;
        const float re2 = r * r - q * q;
        const float im2 = 2.f * r * q;
        fourth[k] = k < m ? re2 * re2 - im2 * im2 : 0.f;
    }
    BlockSums s;
    for (int k = 0; k < kPllBlock; k++) {
        s.error += error[k];
        s.power += power[k];
        s.power2 += power[k] * power[k];
        s.fourth += fourth[k];
    }
    for (int k = 0; k < m; k++) {
        out[2 * k] = yr[k];
        out[2 * k + 1] = yi[k];
    }
    return s;
}

// A / sigma^2, the factor inside the tanh of the detector
DVBS_INLINE float detectorGain(float amp, float sigma2) { return amp / std::max(sigma2, 1e-3f); }

DVBS_INLINE void wrapPhase(double& theta) {
    if (theta > kPi) theta -= 2 * kPi;
    else if (theta < -kPi) theta += 2 * kPi;
}

// The levels for the detector from the amplitude moments of a constant modulus signal in noise: S = sqrt(2 M2^2 - M4), N = M2 - S
__attribute__((always_inline)) inline void QpskPll::updateLevels() {
    const double signal = std::sqrt(std::max(0.0, 2 * m2_ * m2_ - m4_));
    const double noise = std::max(1e-4, m2_ - signal);
    sigma2_ = (float)std::min(2.0, noise / 2.0);        // per real dimension
    amp_ = (float)std::sqrt(signal / 2.0);
    snrDb_ = (float)(10 * std::log10(std::max(1e-6, signal / noise)));
}

// One step of the loop for m symbols; true when the levels were worked out again, which happens every 256 symbols
__attribute__((always_inline)) inline bool QpskPll::advance(float error, int m) {
    theta_ += (double)m * omega_ + kp_ * error;
    omega_ += ki_ * error;
    wrapPhase(theta_);
    const size_t before = count_;
    count_ += (size_t)m;
    if ((count_ >> 8) == (before >> 8)) return false;
    updateLevels();
    return true;
}

// Smooths the moments over about 2048 symbols; m2, m4 and c4 are the sums of |y|^2, |y|^4 and Re(y^4) over the n symbols of this call
__attribute__((always_inline)) inline void QpskPll::updateMoments(double m2, double m4, double c4, size_t n) {
    if (!n) return;
    const double w = std::min(1.0, (double)n / 2048.0);
    m2_ += w * (m2 / n - m2_);
    m4_ += w * (m4 / n - m4_);
    const double pw = std::max(1e-9, m4 / n);
    c4re_ += w * (-(c4 / n) / pw - c4re_);              // y^4 is -1 on a locked QPSK point, and averages to 0 when the phase wanders
    lock_ = (float)std::max(0.0, std::min(1.0, c4re_ * (1.0 + 0.0)));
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

// out[k] is the sum of the eight lanes of sk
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

// detectBlock for eight symbols
DECT2_AVX2_TARGET DECT2_SIMD_BODY BlockSums detectBlockAvx2(const float* in, float* out, float phase, float omega, float gain) {
    // (re, im) pairs into one vector of each
    const __m256 a = _mm256_loadu_ps(in);
    const __m256 b = _mm256_loadu_ps(in + 8);
    const __m256 lo = _mm256_permute2f128_ps(a, b, 0x20);
    const __m256 hi = _mm256_permute2f128_ps(a, b, 0x31);
    const __m256 xr = _mm256_shuffle_ps(lo, hi, 0x88);
    const __m256 xi = _mm256_shuffle_ps(lo, hi, 0xdd);
    // turn back by the phase of each symbol
    const __m256 index = _mm256_setr_ps(0.f, 1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 7.f);
    const __m256 angle = _mm256_fmadd_ps(index, _mm256_set1_ps(omega), _mm256_set1_ps(phase));
    __m256 sn, cs;
    fastSinCosAvx2(angle, sn, cs);
    const __m256 r = _mm256_fmadd_ps(xr, cs, _mm256_mul_ps(xi, sn));
    const __m256 q = _mm256_fmsub_ps(xi, cs, _mm256_mul_ps(xr, sn));
    const __m256 pairsLo = _mm256_unpacklo_ps(r, q);
    const __m256 pairsHi = _mm256_unpackhi_ps(r, q);
    _mm256_storeu_ps(out, _mm256_permute2f128_ps(pairsLo, pairsHi, 0x20));
    _mm256_storeu_ps(out + 8, _mm256_permute2f128_ps(pairsLo, pairsHi, 0x31));
    // the detector and the moments
    const __m256 vGain = _mm256_set1_ps(gain);
    const __m256 softR = fastTanhAvx2(_mm256_mul_ps(vGain, r));
    const __m256 softQ = fastTanhAvx2(_mm256_mul_ps(vGain, q));
    const __m256 error = _mm256_fmsub_ps(softR, q, _mm256_mul_ps(softQ, r));
    const __m256 rr = _mm256_mul_ps(r, r);
    const __m256 qq = _mm256_mul_ps(q, q);
    const __m256 power = _mm256_add_ps(rr, qq);
    const __m256 re2 = _mm256_sub_ps(rr, qq);
    const __m256 im2 = _mm256_mul_ps(_mm256_add_ps(r, r), q);
    const __m256 fourth = _mm256_fmsub_ps(re2, re2, _mm256_mul_ps(im2, im2));
    float sums[4];
    sum4Avx2(error, power, _mm256_mul_ps(power, power), fourth, sums);
    return {sums[0], sums[1], sums[2], sums[3]};
}

DECT2_AVX2_TARGET void QpskPll::processAvx2(const cf32* z, size_t n, cf32* out) {
    const float* in = reinterpret_cast<const float*>(z);
    float* o = reinterpret_cast<float*>(out);
    double m2 = 0, m4 = 0, c4 = 0;
    float gain = detectorGain(amp_, sigma2_);
    for (size_t i = 0; i < n; i += kPllBlock) {
        const int m = (int)std::min<size_t>(kPllBlock, n - i);
        const BlockSums s = m == kPllBlock ? detectBlockAvx2(in + 2 * i, o + 2 * i, (float)theta_, (float)omega_, gain)
                                           : detectBlock(in + 2 * i, o + 2 * i, m, (float)theta_, (float)omega_, gain);
        m2 += s.power;
        m4 += s.power2;
        c4 += s.fourth;
        if (advance(s.error, m)) gain = detectorGain(amp_, sigma2_);
    }
    updateMoments(m2, m4, c4, n);
}
#endif

void QpskPll::process(const cf32* z, size_t n, cf32* out) {
    if (gReferencePath) {
        processReference(z, n, out);
        return;
    }
#if defined(DVBS_PLL_AVX2)
    if (cpuHasAvx2()) {
        processAvx2(z, n, out);
        return;
    }
#endif
    const float* in = reinterpret_cast<const float*>(z);
    float* o = reinterpret_cast<float*>(out);
    double m2 = 0, m4 = 0, c4 = 0;
    float gain = detectorGain(amp_, sigma2_);
    for (size_t i = 0; i < n; i += kPllBlock) {
        const int m = (int)std::min<size_t>(kPllBlock, n - i);
        const BlockSums s = detectBlock(in + 2 * i, o + 2 * i, m, (float)theta_, (float)omega_, gain);
        m2 += s.power;
        m4 += s.power2;
        c4 += s.fourth;
        if (advance(s.error, m)) gain = detectorGain(amp_, sigma2_);
    }
    updateMoments(m2, m4, c4, n);
}

// The detector is the maximum likelihood one for QPSK: the hard decisions are replaced by tanh of the soft ones, with the noise from the
// moment estimate. At high signal to noise ratio this is the usual Costas detector.
void QpskPll::processReference(const cf32* z, size_t n, cf32* out) {
    double m2 = 0, m4 = 0, c4 = 0;
    float gain = detectorGain(amp_, sigma2_);
    for (size_t i = 0; i < n; i++) {
        const float cs = (float)std::cos(theta_);
        const float sn = (float)std::sin(theta_);
        const cf32 y(z[i].real() * cs + z[i].imag() * sn, z[i].imag() * cs - z[i].real() * sn);    // z * e^{-j theta}
        out[i] = y;
        const float softR = std::tanh(gain * y.real());
        const float softQ = std::tanh(gain * y.imag());
        const float error = softR * y.imag() - softQ * y.real();           // Im(y * conj(soft decision)) up to the constant factor A
        theta_ += omega_ + kp_ * error;
        omega_ += ki_ * error;
        wrapPhase(theta_);
        const double power = (double)y.real() * y.real() + (double)y.imag() * y.imag();
        m2 += power;
        m4 += power * power;
        const double re2 = (double)y.real() * y.real() - (double)y.imag() * y.imag();
        const double im2 = 2.0 * y.real() * y.imag();
        c4 += re2 * re2 - im2 * im2;                                   // Re(y^4)
        if ((++count_ & 255) == 0) {
            updateLevels();
            gain = detectorGain(amp_, sigma2_);
        }
    }
    updateMoments(m2, m4, c4, n);
}

} // namespace dvbs
} // namespace dect2
