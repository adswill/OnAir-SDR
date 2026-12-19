// DVB-S/S2 receiver signal path, see dvbs_dsp.h.
#include "dvbs_dsp.h"
#include "dvbs_simd.h"
#include "dect2/dvbs/dvbs_gen.h"     // rrcAt
#include <algorithm>
#include <cmath>
#include <cstring>
#include "dect2/common/mathconst.h"
#include "dect2/common/window.h"

namespace dect2 {
namespace dvbs {

namespace {
using dect2::math::kPi;

double besselI0(double x) { return dect2::window::besselI0(x, 60, 1e-12); }
double kaiser(double x, double beta) {            // x in [-1, 1]
    if (std::fabs(x) >= 1) return 0;
    return besselI0(beta * std::sqrt(1 - x * x)) / besselI0(beta);
}
double sinc(double x) { return std::fabs(x) < 1e-12 ? 1.0 : std::sin(kPi * x) / (kPi * x); }

#if defined(DVBS_AVX2_DOT)
DECT2_AVX2_TARGET DECT2_SIMD_BODY void mixBlockAvx2(const float* x, size_t m, float* re, float* im,
                                                  float dr, float di, bool rotate, float c, float s,
                                                  const float* tc, const float* ts, float& sr, float& si) {
    const __m256 vr = _mm256_set1_ps(dr), vi = _mm256_set1_ps(di);
    const __m256 vc = _mm256_set1_ps(c), vs = _mm256_set1_ps(s);
    __m256 rr = _mm256_setzero_ps(), ri = rr;
    for (size_t k = 0; k < m; k += 8) {
        const __m256 a = _mm256_loadu_ps(x + 2 * k), b = _mm256_loadu_ps(x + 2 * k + 8);
        const __m256 lo = _mm256_permute2f128_ps(a, b, 0x20), hi = _mm256_permute2f128_ps(a, b, 0x31);
        const __m256 r = _mm256_shuffle_ps(lo, hi, 0x88), i = _mm256_shuffle_ps(lo, hi, 0xdd);
        rr = _mm256_add_ps(rr, r); ri = _mm256_add_ps(ri, i);
        const __m256 xr = _mm256_sub_ps(r, vr), xi = _mm256_sub_ps(i, vi);
        if (rotate) {
            const __m256 ct = _mm256_loadu_ps(tc + k), st = _mm256_loadu_ps(ts + k);
            const __m256 cr = _mm256_fmsub_ps(vc, ct, _mm256_mul_ps(vs, st));
            const __m256 ci = _mm256_fmadd_ps(vc, st, _mm256_mul_ps(vs, ct));
            _mm256_storeu_ps(re + k, _mm256_fmsub_ps(xr, cr, _mm256_mul_ps(xi, ci)));
            _mm256_storeu_ps(im + k, _mm256_fmadd_ps(xr, ci, _mm256_mul_ps(xi, cr)));
        } else {
            _mm256_storeu_ps(re + k, xr); _mm256_storeu_ps(im + k, xi);
        }
    }
    const __m128 sums = sumPairsAvx2(rr, ri);
    sr = _mm_cvtss_f32(sums);
    si = _mm_cvtss_f32(_mm_shuffle_ps(sums, sums, 0x55));
}

__attribute__((target("avx512f,avx512vl,fma"))) DECT2_SIMD_BODY void mixBlockAvx512(
    const float* x, size_t m, float* re, float* im,
    float dr, float di, bool rotate, float c, float s,
    const float* tc, const float* ts, float& sr, float& si) {
    const __m512 vr = _mm512_set1_ps(dr), vi = _mm512_set1_ps(di);
    const __m512 vc = _mm512_set1_ps(c), vs = _mm512_set1_ps(s);
    const __m512i idxRe = _mm512_setr_epi32(0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30);
    const __m512i idxIm = _mm512_setr_epi32(1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 31);
    __m512 rr = _mm512_setzero_ps(), ri = rr;
    size_t k = 0;
    for (; k + 16 <= m; k += 16) {
        const __m512 a = _mm512_loadu_ps(x + 2 * k);
        const __m512 b = _mm512_loadu_ps(x + 2 * k + 16);
        const __m512 r = _mm512_permutex2var_ps(a, idxRe, b);
        const __m512 i = _mm512_permutex2var_ps(a, idxIm, b);
        rr = _mm512_add_ps(rr, r);
        ri = _mm512_add_ps(ri, i);
        const __m512 xr = _mm512_sub_ps(r, vr), xi = _mm512_sub_ps(i, vi);
        if (rotate) {
            const __m512 ct = _mm512_loadu_ps(tc + k), st = _mm512_loadu_ps(ts + k);
            const __m512 cr = _mm512_fmsub_ps(vc, ct, _mm512_mul_ps(vs, st));
            const __m512 ci = _mm512_fmadd_ps(vc, st, _mm512_mul_ps(vs, ct));
            _mm512_storeu_ps(re + k, _mm512_fmsub_ps(xr, cr, _mm512_mul_ps(xi, ci)));
            _mm512_storeu_ps(im + k, _mm512_fmadd_ps(xr, ci, _mm512_mul_ps(xi, cr)));
        } else {
            _mm512_storeu_ps(re + k, xr);
            _mm512_storeu_ps(im + k, xi);
        }
    }
    const __m256 y0 = _mm256_add_ps(_mm512_castps512_ps256(rr), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(rr), 1)));
    const __m256 y1 = _mm256_add_ps(_mm512_castps512_ps256(ri), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(ri), 1)));
    const __m128 lo = _mm_add_ps(_mm256_castps256_ps128(y0), _mm256_extractf128_ps(y0, 1));
    const __m128 hi = _mm_add_ps(_mm256_castps256_ps128(y1), _mm256_extractf128_ps(y1, 1));
    const __m128 t0 = _mm_unpacklo_ps(lo, hi), t1 = _mm_unpackhi_ps(lo, hi);
    const __m128 sm = _mm_add_ps(t0, t1);
    const __m128 sums = _mm_add_ps(sm, _mm_movehl_ps(sm, sm));
    sr = _mm_cvtss_f32(sums);
    si = _mm_cvtss_f32(_mm_shuffle_ps(sums, sums, 0x55));
    for (; k < m; k++) {
        const float r = x[2 * k], i = x[2 * k + 1];
        sr += r; si += i;
        const float xr = r - dr, xi = i - di;
        if (rotate) {
            const float cr = c * tc[k] - s * ts[k], ci = c * ts[k] + s * tc[k];
            re[k] = xr * cr - xi * ci;
            im[k] = xr * ci + xi * cr;
        } else {
            re[k] = xr; im[k] = xi;
        }
    }
}
#endif
}

// ============================================================================ mixer and DC removal
void MixDc::makeTable() {
    for (int k = 0; k < kBlock; k++) { tc_[k] = (float)std::cos(k * step_); ts_[k] = -(float)std::sin(k * step_); }
}

void MixDc::configure(double fs, double freqHz) {
    fs_ = fs;
    step_ = 2 * kPi * freqHz / fs;
    makeTable();
    reset();
}

// Blocks of 64 samples: one phasor per block, the rest from a table, so that the loop has no chain of dependent operations; the DC estimate is the
// running mean of the blocks (a time constant of about 131 000 samples) and is applied to the next block
DECT2_SIMD_MEMBER_BODY void MixDc::processBody(const cf32* x, size_t n, SplitBuf& out, BlockMix mix) {
    if (!n) return;
    const size_t base = out.size();
    out.resize(base + n);
    float* re = out.re.data() + base;
    float* im = out.im.data() + base;
    if (!dcInit_) { double a = 0, b = 0; for (size_t i = 0; i < n; i++) { a += x[i].real(); b += x[i].imag(); } dcRe_ = (float)(a / n); dcIm_ = (float)(b / n); dcInit_ = true; }
    const float mu = (float)kBlock / 131072.f;
    const bool rotate = std::fabs(step_) > 1e-12;
    const double blkAng = -(double)kBlock * step_;
    const double cStep = rotate ? std::cos(blkAng) : 1.0;
    const double sStep = rotate ? std::sin(blkAng) : 0.0;
    double cd = rotate ? std::cos(-phase_) : 1.0;
    double sd = rotate ? std::sin(-phase_) : 0.0;
    int blkSinceSync = 0;
    size_t i = 0;
    while (i < n) {
        const size_t m = std::min<size_t>(kBlock, n - i);
        const float c0 = (float)cd, s0 = (float)sd;
        const float dr = dcRe_, di = dcIm_;
        float sr = 0.f, si = 0.f;
        const float* xp = reinterpret_cast<const float*>(x + i);
        size_t k = 0;
        if (mix) {
            k = m & ~size_t(7);
            mix(xp, k, re + i, im + i, dr, di, rotate, c0, s0, tc_, ts_, sr, si);
        }
        if (rotate) {
            for (; k < m; k++) {
                const float xr = xp[2 * k] - dr, xi = xp[2 * k + 1] - di;
                sr += xp[2 * k]; si += xp[2 * k + 1];
                const float a = c0 * tc_[k] - s0 * ts_[k], b = c0 * ts_[k] + s0 * tc_[k];
                re[i + k] = xr * a - xi * b;
                im[i + k] = xr * b + xi * a;
            }
        } else {
            for (; k < m; k++) {
                sr += xp[2 * k]; si += xp[2 * k + 1];
                re[i + k] = xp[2 * k] - dr;
                im[i + k] = xp[2 * k + 1] - di;
            }
        }
        dcRe_ += (sr / (float)m - dcRe_) * mu;
        dcIm_ += (si / (float)m - dcIm_) * mu;
        if (step_ != 0.0) {
            phase_ += (double)m * step_;
            if (m == kBlock && ++blkSinceSync < 64) {
                const double nc = cd * cStep - sd * sStep;
                const double ns = cd * sStep + sd * cStep;
                cd = nc; sd = ns;
            } else {
                phase_ = std::fmod(phase_, 2 * kPi);
                if (rotate) { cd = std::cos(-phase_); sd = std::sin(-phase_); }
                blkSinceSync = 0;
            }
        }
        i += m;
    }
    if (step_ != 0.0) phase_ = std::fmod(phase_, 2 * kPi);
}

#if defined(DVBS_AVX2_DOT)
DECT2_AVX2_TARGET void MixDc::processAvx2(const cf32* x, size_t n, SplitBuf& out) {
    processBody(x, n, out, mixBlockAvx2);
}
__attribute__((target("avx512f,avx512vl,fma"))) void MixDc::processAvx512(const cf32* x, size_t n, SplitBuf& out) {
    processBody(x, n, out, mixBlockAvx512);
}
#endif

void MixDc::process(const cf32* x, size_t n, SplitBuf& out) {
#if defined(DVBS_AVX2_DOT)
    if (dvbsCpuHasAvx512f()) return processAvx512(x, n, out);
    if (cpuHasAvx2()) return processAvx2(x, n, out);
#endif
    processBody(x, n, out, nullptr);
}

// ============================================================================ half-band decimator
namespace {
constexpr int kHbJ = 8;     // odd taps at offsets 1, 3, ..., 2J-1 on each side
}

Halfband::Halfband() {
    h_.assign(kHbJ, 0.f);
    const double beta = 7.0, half = 2.0 * kHbJ;
    double sum = 0.5;
    for (int j = 0; j < kHbJ; j++) {
        const int off = 2 * j + 1;
        const double v = 0.5 * sinc(off / 2.0) * kaiser(off / (half + 1), beta);
        h_[j] = (float)v;
        sum += 2 * v;
    }
    const float g = (float)(1.0 / sum);          // unit gain at DC
    for (auto& v : h_) v *= g;
    centre_ = 0.5f * g;
    reset();
}

void Halfband::reset() {
    hist_.clear();
    hist_.re.assign(2 * kHbJ - 1, 0.f);
    hist_.im.assign(2 * kHbJ - 1, 0.f);
    phase_ = 2 * kHbJ - 1;
}

void Halfband::process(const SplitBuf& in, size_t n, SplitBuf& out) {
    hist_.re.insert(hist_.re.end(), in.re.begin(), in.re.begin() + (std::ptrdiff_t)n);
    hist_.im.insert(hist_.im.end(), in.im.begin(), in.im.begin() + (std::ptrdiff_t)n);
    const size_t reach = 2 * kHbJ - 1;
    const size_t sz = hist_.size();
    if (sz <= phase_ + reach) return;
    const size_t outs = (sz - 1 - reach - phase_) / 2 + 1;
    const size_t base = out.size();
    out.resize(base + outs);
    const float* xr = hist_.re.data();
    const float* xi = hist_.im.data();
    for (size_t m = 0; m < outs; m++) {
        const size_t c = phase_ + 2 * m;
        float sr = centre_ * xr[c], si = centre_ * xi[c];
        for (int j = 0; j < kHbJ; j++) {
            const size_t o = 2 * (size_t)j + 1;
            sr += h_[j] * (xr[c - o] + xr[c + o]);
            si += h_[j] * (xi[c - o] + xi[c + o]);
        }
        out.re[base + m] = sr; out.im[base + m] = si;
    }
    phase_ += 2 * outs;
    const size_t drop = phase_ - reach;
    hist_.eraseFront(drop);
    phase_ -= drop;
}

// ============================================================================ polyphase resampler
void PolyResampler::design(double r) {
    // lowpass at half the output rate (or half the input rate when interpolating)
    const double fc = 0.5 * std::min(1.0, 1.0 / r);
    int n = (int)std::ceil(8.0 * std::max(r, 1.5));
    n = std::max(16, std::min(64, (n + 7) / 8 * 8));
    taps_ = n;
    bank_.assign((size_t)phases_ * n, 0.f);
    for (int p = 0; p < phases_; p++) {
        double sum = 0;
        std::vector<double> t(n);
        for (int i = 0; i < n; i++) {
            const double tau = (double)p / phases_ + (n / 2 - 1 - i);
            t[i] = 2 * fc * sinc(2 * fc * tau) * kaiser(tau / (n / 2.0), 7.0);
            sum += t[i];
        }
        for (int i = 0; i < n; i++) bank_[(size_t)p * n + i] = (float)(t[i] / sum);
    }
}

void PolyResampler::configure(double ratio, int phases) {
    phases_ = phases;
    ratio_ = ratio;
    design(ratio);
    reset();
}

void PolyResampler::reset() {
    hist_.clear();
    hist_.re.assign(taps_ / 2, 0.f);
    hist_.im.assign(taps_ / 2, 0.f);
    pos_ = taps_ / 2 - 1;
}

size_t PolyResampler::prepare(const SplitBuf& in, size_t n, SplitBuf& out, double& pos0, size_t& base) {
    hist_.re.insert(hist_.re.end(), in.re.begin(), in.re.begin() + (std::ptrdiff_t)n);
    hist_.im.insert(hist_.im.end(), in.im.begin(), in.im.begin() + (std::ptrdiff_t)n);
    const int N = taps_;
    const double need = N / 2;
    const long end = (long)hist_.size();
    pos0 = pos_;
    base = out.size();
    const double avail = (double)end - need - pos0;
    if (avail <= 0) return 0;
    size_t total = (size_t)std::ceil(avail / ratio_) + 1;
    while (total > 0) {
        const double pos = pos0 + (double)(total - 1) * ratio_;
        const long i0 = (long)pos;
        const double fr = pos - (double)i0;
        const int p = (int)(fr * phases_ + 0.5);
        const long ii = i0 + (p >= phases_ ? 1 : 0);
        if (pos + need < (double)end && ii + N / 2 < end) break;
        total--;
    }
    if (total > 0) out.resize(base + total);
    return total;
}

DECT2_SIMD_MEMBER_BODY void PolyResampler::computeRangeBody(size_t kBegin, size_t kEnd, double pos0, SplitBuf& out, size_t base, Dot dot) const {
    const int N = taps_;
    const int half = N / 2;
    const float* xr = hist_.re.data();
    const float* xi = hist_.im.data();
    float* const re = out.re.data() + base;
    float* const im = out.im.data() + base;
    const double ratio = ratio_;
    double pos = pos0 + (double)kBegin * ratio;
    for (size_t k = kBegin; k < kEnd; k++) {
        const long i0 = (long)pos;
        const double fr = pos - (double)i0;
        int p = (int)(fr * phases_ + 0.5);
        long ii = i0;
        if (p >= phases_) { p = 0; ii++; }
        const float* h = &bank_[(size_t)p * N];
        const float* ar = xr + (ii - half + 1);
        const float* ai = xi + (ii - half + 1);
        float sv[2];
        dot(h, ar, ai, N, sv);
        re[k] = sv[0]; im[k] = sv[1];
        pos += ratio;
    }
}

void PolyResampler::finish(double posEnd) {
    pos_ = posEnd;
    const long drop = (long)pos_ - taps_ / 2 + 1;
    if (drop > 0) { hist_.eraseFront((size_t)drop); pos_ -= (double)drop; }
}

#if defined(DVBS_AVX2_DOT)
DECT2_AVX2_TARGET void PolyResampler::computeRangeAvx2(size_t kBegin, size_t kEnd, double pos0, SplitBuf& out, size_t base) const {
    computeRangeBody(kBegin, kEnd, pos0, out, base, dot2Avx2);
}
__attribute__((always_inline, target("avx512f,avx512vl,fma"))) static inline __m128 hsum4x16Avx512(
    __m512 s0, __m512 s1, __m512 s2, __m512 s3) {
    const __m256 y0 = _mm256_add_ps(_mm512_castps512_ps256(s0), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s0), 1)));
    const __m256 y1 = _mm256_add_ps(_mm512_castps512_ps256(s1), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s1), 1)));
    const __m256 y2 = _mm256_add_ps(_mm512_castps512_ps256(s2), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s2), 1)));
    const __m256 y3 = _mm256_add_ps(_mm512_castps512_ps256(s3), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s3), 1)));
    const __m128 a = _mm_add_ps(_mm256_castps256_ps128(y0), _mm256_extractf128_ps(y0, 1));
    const __m128 b = _mm_add_ps(_mm256_castps256_ps128(y1), _mm256_extractf128_ps(y1, 1));
    const __m128 c = _mm_add_ps(_mm256_castps256_ps128(y2), _mm256_extractf128_ps(y2, 1));
    const __m128 d = _mm_add_ps(_mm256_castps256_ps128(y3), _mm256_extractf128_ps(y3, 1));
    const __m128 t0 = _mm_unpacklo_ps(a, b), t1 = _mm_unpackhi_ps(a, b);
    const __m128 t2 = _mm_unpacklo_ps(c, d), t3 = _mm_unpackhi_ps(c, d);
    const __m128 p0 = _mm_add_ps(t0, t1), p1 = _mm_add_ps(t2, t3);
    return _mm_add_ps(_mm_movelh_ps(p0, p1), _mm_movehl_ps(p1, p0));
}

__attribute__((target("avx512f,avx512vl,fma"))) void PolyResampler::computeRangeAvx512(size_t kBegin, size_t kEnd, double pos0, SplitBuf& out, size_t base) const {
    const int N = taps_;
    const int half = N / 2;
    const float* xr = hist_.re.data();
    const float* xi = hist_.im.data();
    const float* bank = bank_.data();
    float* const re = out.re.data() + base;
    float* const im = out.im.data() + base;
    const double ratio = ratio_;
    size_t k = kBegin;
    double pos = pos0 + (double)k * ratio;
    if (N == 16 && phases_ == 64 && pos >= 0.0 && ratio > 0.0 && (pos + (double)(kEnd - k) * ratio) < 4e9) {
        uint64_t posFp = (uint64_t)(pos * 4294967296.0 + 0.5);
        const uint64_t stepFp = (uint64_t)(ratio * 4294967296.0 + 0.5);
        const float* const xrb = xr - (half - 1);
        const float* const xib = xi - (half - 1);
        for (; k + 4 <= kEnd; k += 4) {
            const uint64_t q0 = (posFp + (1ULL << 25)) >> 26; posFp += stepFp;
            const uint64_t q1 = (posFp + (1ULL << 25)) >> 26; posFp += stepFp;
            const uint64_t q2 = (posFp + (1ULL << 25)) >> 26; posFp += stepFp;
            const uint64_t q3 = (posFp + (1ULL << 25)) >> 26; posFp += stepFp;
            const size_t o0 = (size_t)(q0 >> 6), o1 = (size_t)(q1 >> 6), o2 = (size_t)(q2 >> 6), o3 = (size_t)(q3 >> 6);
            const __m512 h0 = _mm512_loadu_ps(bank + ((size_t)(q0 & 63u) << 4));
            const __m512 h1 = _mm512_loadu_ps(bank + ((size_t)(q1 & 63u) << 4));
            const __m512 h2 = _mm512_loadu_ps(bank + ((size_t)(q2 & 63u) << 4));
            const __m512 h3 = _mm512_loadu_ps(bank + ((size_t)(q3 & 63u) << 4));
            const __m512 r0 = _mm512_mul_ps(h0, _mm512_loadu_ps(xrb + o0));
            const __m512 r1 = _mm512_mul_ps(h1, _mm512_loadu_ps(xrb + o1));
            const __m512 r2 = _mm512_mul_ps(h2, _mm512_loadu_ps(xrb + o2));
            const __m512 r3 = _mm512_mul_ps(h3, _mm512_loadu_ps(xrb + o3));
            const __m512 i0 = _mm512_mul_ps(h0, _mm512_loadu_ps(xib + o0));
            const __m512 i1 = _mm512_mul_ps(h1, _mm512_loadu_ps(xib + o1));
            const __m512 i2 = _mm512_mul_ps(h2, _mm512_loadu_ps(xib + o2));
            const __m512 i3 = _mm512_mul_ps(h3, _mm512_loadu_ps(xib + o3));
            _mm_storeu_ps(re + k, hsum4x16Avx512(r0, r1, r2, r3));
            _mm_storeu_ps(im + k, hsum4x16Avx512(i0, i1, i2, i3));
        }
        pos = pos0 + (double)k * ratio;
    } else if (phases_ == 64 && pos >= 0.0 && ratio > 0.0 && (pos + (double)(kEnd - k) * ratio) < 4e9) {
        uint64_t posFp = (uint64_t)(pos * 4294967296.0 + 0.5);
        const uint64_t stepFp = (uint64_t)(ratio * 4294967296.0 + 0.5);
        const float* const xrb = xr - (half - 1);
        const float* const xib = xi - (half - 1);
        for (; k + 2 <= kEnd; k += 2) {
            const uint64_t q0 = (posFp + (1ULL << 25)) >> 26; posFp += stepFp;
            const uint64_t q1 = (posFp + (1ULL << 25)) >> 26; posFp += stepFp;
            const size_t o0 = (size_t)(q0 >> 6), o1 = (size_t)(q1 >> 6);
            float sv[4];
            dot2x2FmaAvx512(bank + (size_t)(q0 & 63u) * N, xrb + o0, xib + o0,
                            bank + (size_t)(q1 & 63u) * N, xrb + o1, xib + o1, N, sv);
            re[k] = sv[0]; im[k] = sv[1];
            re[k + 1] = sv[2]; im[k + 1] = sv[3];
        }
        pos = pos0 + (double)k * ratio;
    }
    for (; k < kEnd; k++) {
        const long i0 = (long)pos;
        const double fr = pos - (double)i0;
        int p = (int)(fr * phases_ + 0.5);
        long ii = i0;
        if (p >= phases_) { p = 0; ii++; }
        const float* h = bank + (size_t)p * N;
        const float* ar = xr + (ii - half + 1);
        const float* ai = xi + (ii - half + 1);
        float sv[2];
        dot2Avx512(h, ar, ai, N, sv);
        re[k] = sv[0]; im[k] = sv[1];
        pos += ratio;
    }
}
#endif

void PolyResampler::computeRange(size_t kBegin, size_t kEnd, double pos0, SplitBuf& out, size_t base) const {
    if (kBegin >= kEnd) return;
#if defined(DVBS_AVX2_DOT)
    if (dvbsCpuHasAvx512f()) return computeRangeAvx512(kBegin, kEnd, pos0, out, base);
    if (cpuHasAvx2()) return computeRangeAvx2(kBegin, kEnd, pos0, out, base);
#endif
    computeRangeBody(kBegin, kEnd, pos0, out, base, dot2);
}

void PolyResampler::process(const SplitBuf& in, size_t n, SplitBuf& out) {
    double pos0 = 0;
    size_t base = 0;
    const size_t total = prepare(in, n, out, pos0, base);
    if (total == 0) return;
    computeRange(0, total, pos0, out, base);
    finish(pos0 + (double)total * ratio_);
}

// ============================================================================ matched filter and timing loop
void SymbolTimer::design(double alpha) {
    alpha_ = alpha;
    m_ = 2 * hs_;
    const int taps = 2 * m_;
    bank_.assign((size_t)phases_ * taps, 0.f);
    for (int p = 0; p < phases_; p++)
        for (int i = 0; i < taps; i++) bank_[(size_t)p * taps + i] = (float)(0.5 * rrcAt(0.5 * ((double)p / phases_ + (m_ - 1 - i)), alpha));
    kd_ = std::max(3.1 * alpha, 0.15);
    setLoop(bnt_, zeta_, decimate_);
}

void SymbolTimer::configure(double rollOff, int halfSpanSymbols, int phases) {
    hs_ = halfSpanSymbols;
    phases_ = phases;
    design(rollOff);
    reset();
}

void SymbolTimer::setLoop(double bnT, double zeta, bool decimate) {
    bnt_ = bnT; zeta_ = zeta; decimate_ = decimate;
    const double th = bnT / (zeta + 1.0 / (4.0 * zeta));
    const double d = 1.0 + 2.0 * zeta * th + th * th;
    kp_ = 4.0 * zeta * th / d / kd_;
    ki_ = 4.0 * th * th / d / kd_;
}

void SymbolTimer::reset() {
    buf_.clear();
    t_ = m_;
    integ_ = 0;
    havePrev_ = false;
    power_ = 0; corr_ = 0; invPower_ = 1; gain_ = 1;
    errRms_ = 0; errMs_ = 0;
    count_ = 0;
}

DECT2_SIMD_MEMBER_BODY void SymbolTimer::processBody(SplitBuf& in, std::vector<cf32>& out, Dot dot, Dot2 dot2fn) {
    buf_.re.insert(buf_.re.end(), in.re.begin(), in.re.end());
    buf_.im.insert(buf_.im.end(), in.im.begin(), in.im.end());
    in.clear();
    const int taps = 2 * m_;
    const float* xr = buf_.re.data();
    const float* xi = buf_.im.data();
    const size_t outBase = out.size();
    // How many symbols fit in what we have: a symbol is about two samples, and the step 2 (1 - corr) never falls to 1 because the correction
    // is held below 0.5 (below). Sizing for 1.5 samples a symbol let a pulled loop (impulsive noise, clipping) write past the end (ASan, fuzz_engine_modes).
    const double lim = (double)buf_.size() - m_ - 1;
    out.resize(outBase + (size_t)std::max(0.0, lim - t_) + 2);
    cf32* o = out.data() + outBase;
    size_t made = 0;
    double t = t_;
    double integ = integ_;
    double corrPrev = corr_;                 // the correction from the previous symbol's error is applied with a delay of one symbol, which
    double corrPipe = corr_;                 // when S2-locked (narrow loop), an extra 1-symbol pipeline register lets OoO overlap 3 symbols
    const bool pipe2 = decimate_ && bnt_ <= 0.002;
    float invPow = invPower_, gain = gain_;  // lets the filter outputs of consecutive symbols be computed without waiting for each other
    float power = power_, prevRe = prevRe_, prevIm = prevIm_, errMs = errMs_;
    bool havePrev = havePrev_;
    uint64_t count = count_;
    (void)dot2fn;
    while (t < lim) {
        const long i0 = (long)t;
        const double fr = t - (double)i0;
        int p = (int)(fr * phases_ + 0.5);
        long ii = i0;
        if (p >= phases_) { p = 0; ii++; }
        const float* h = &bank_[(size_t)p * taps];
        const long s0 = ii - m_ + 1;
        // the next timing instant, from the correction known so far
        t += 2.0 * (1.0 - (pipe2 ? corrPipe : corrPrev));
        corrPipe = corrPrev;
        float dv[4];
        dot(h, xr + s0, xi + s0, xr + s0 - 1, xi + s0 - 1, taps, dv);
        const float yr = dv[0], yi = dv[1];
        const float mr = dv[2], mi = dv[3];
        const float pw = yr * yr + yi * yi;
        if (count < 64) {                    // quick start of the power estimate
            power += (pw - power) / (float)(count + 1);
            invPow = power > 0 ? 1.f / power : 1.f; gain = std::sqrt(invPow);
        } else {
            power += (pw - power) * (1.f / 4096.f);
            if ((count & 63) == 0) { invPow = 1.f / std::max(power, 1e-12f); gain = std::sqrt(invPow); }
        }
        if (havePrev) {
            // Gardner: positive when the sampling instant is late
            float e = (mr * (yr - prevRe) + mi * (yi - prevIm)) * invPow;
            e = std::max(-2.f, std::min(2.f, e));
            integ += ki_ * e;
            corrPrev = kp_ * e + integ;
            if (!(std::fabs(corrPrev) < 0.5)) { corrPrev = 0; integ = 0; }   // never a NaN or a wild value into the timing instants
            if ((count & 15) == 0) errMs += (e * e - errMs) * 0.032f;
        }
        prevRe = yr; prevIm = yi; havePrev = true;
        o[made++] = cf32(yr * gain, yi * gain);
        count++;
    }
    t_ = t; integ_ = integ;
    corr_ = corrPrev; invPower_ = invPow; gain_ = gain;
    power_ = power; prevRe_ = prevRe; prevIm_ = prevIm; havePrev_ = havePrev;
    errMs_ = errMs; count_ = count;
    errRms_ = std::sqrt(errMs_);
    out.resize(outBase + made);
    const long drop = (long)std::floor(t_) - m_ - 1;
    if (drop > 0) { buf_.eraseFront((size_t)drop); t_ -= (double)drop; }
}

#if defined(DVBS_AVX2_DOT)
// Keep the timing filter and feedback rounding: fusing these operations can prevent VL-SNR acquisition.
__attribute__((target("avx2,no-fma"))) void SymbolTimer::processAvx2(SplitBuf& in, std::vector<cf32>& out) {
    processBody(in, out, dot4Avx2, dot2NoFmaAvx2);
}
__attribute__((target("avx512f,avx512vl,no-fma"))) void SymbolTimer::processAvx512(SplitBuf& in, std::vector<cf32>& out) {
    processBody(in, out, dot4Avx512, dot2NoFmaAvx512);
}
__attribute__((target("avx512f,avx512vl,fma"))) void SymbolTimer::processAvx512Fma(SplitBuf& in, std::vector<cf32>& out) {
    if (!(decimate_ && bnt_ <= 0.002)) {
        processBody(in, out, dot4FmaAvx512, dot2NoFmaAvx512);
        return;
    }
    buf_.re.insert(buf_.re.end(), in.re.begin(), in.re.end());
    buf_.im.insert(buf_.im.end(), in.im.begin(), in.im.end());
    in.clear();
    const int taps = 2 * m_;
    const float* xr = buf_.re.data();
    const float* xi = buf_.im.data();
    const size_t outBase = out.size();
    const double lim = (double)buf_.size() - m_ - 1;
    out.resize(outBase + (size_t)std::max(0.0, lim - t_) + 2);
    cf32* o = out.data() + outBase;
    size_t made = 0;
    double t = t_, integ = integ_, corrPrev = corr_, corrPipe = corr_;
    float invPow = invPower_, gain = gain_, power = power_, prevRe = prevRe_, prevIm = prevIm_, errMs = errMs_;
    bool havePrev = havePrev_;
    uint64_t count = count_;
    const float* const bank = bank_.data();
    const int phases = phases_, m = m_;
    auto phasePtr = [&](double ti, const float*& hp, long& s) {
        const long i0 = (long)ti;
        int p = (int)((ti - (double)i0) * phases + 0.5);
        long ii = i0;
        if (p >= phases) { p = 0; ii++; }
        hp = bank + (size_t)p * taps;
        s = ii - m + 1;
    };
    // Warm up until count >= 64 and havePrev, then process 4 symbols per iteration with 1 Gardner TED per 4 symbols.
    const double kp4 = 0.25 * kp_, ki4 = 0.25 * ki_;
    while (t < lim) {
        if (count >= 64 && havePrev && t + 10.0 < lim) {
            const double step = 2.0 * (1.0 - corrPrev);
            const double t0 = t, t1 = t + step, t2 = t + 2.0 * step, t3 = t + 3.0 * step;
            t += 4.0 * step;
            const float *h0, *h1, *h2, *h3;
            long s0, s1, s2, s3;
            phasePtr(t0, h0, s0); phasePtr(t1, h1, s1);
            phasePtr(t2, h2, s2); phasePtr(t3, h3, s3);
            float v01[4], v23[4], mid3[2];
            dot2x2FmaAvx512(h0, xr + s0, xi + s0, h1, xr + s1, xi + s1, taps, v01);
            dot2x2FmaAvx512(h2, xr + s2, xi + s2, h3, xr + s3, xi + s3, taps, v23);
            dot2Mid16FmaAvx512(h3, xr + s3 - 1, xi + s3 - 1, taps, mid3);
            const float g = gain;
            o[made]     = cf32(v01[0] * g, v01[1] * g);
            o[made + 1] = cf32(v01[2] * g, v01[3] * g);
            o[made + 2] = cf32(v23[0] * g, v23[1] * g);
            o[made + 3] = cf32(v23[2] * g, v23[3] * g);
            made += 4;
            const float pw = v23[2] * v23[2] + v23[3] * v23[3];
            power += (pw - power) * (1.f / 1024.f);
            if ((count & 63) < 4) { invPow = 1.f / std::max(power, 1e-12f); gain = std::sqrt(invPow); }
            float e = (mid3[0] * (v23[2] - v23[0]) + mid3[1] * (v23[3] - v23[1])) * invPow;
            e = std::max(-2.f, std::min(2.f, e));
            integ += ki4 * e;
            corrPrev = kp4 * e + integ;
            corrPipe = corrPrev;
            if (!(std::fabs(corrPrev) < 0.5)) { corrPrev = 0; corrPipe = 0; integ = 0; }
            if ((count & 15) < 4) errMs += (e * e - errMs) * 0.032f;
            prevRe = v23[2]; prevIm = v23[3];
            count += 4;
            continue;
        }
        const float* h;
        long s0;
        phasePtr(t, h, s0);
        t += 2.0 * (1.0 - corrPipe);
        corrPipe = corrPrev;
        float dv[4];
        dot4FmaAvx512(h, xr + s0, xi + s0, xr + s0 - 1, xi + s0 - 1, taps, dv);
        const float yr = dv[0], yi = dv[1], mr = dv[2], mi = dv[3];
        const float pw = yr * yr + yi * yi;
        if (count < 64) {
            power += (pw - power) / (float)(count + 1);
            invPow = power > 0 ? 1.f / power : 1.f; gain = std::sqrt(invPow);
        } else {
            power += (pw - power) * (1.f / 4096.f);
            if ((count & 63) == 0) { invPow = 1.f / std::max(power, 1e-12f); gain = std::sqrt(invPow); }
        }
        if (havePrev) {
            float e = (mr * (yr - prevRe) + mi * (yi - prevIm)) * invPow;
            e = std::max(-2.f, std::min(2.f, e));
            integ += ki_ * e;
            corrPrev = kp_ * e + integ;
            if (!(std::fabs(corrPrev) < 0.5)) { corrPrev = 0; integ = 0; }
            if ((count & 15) == 0) errMs += (e * e - errMs) * 0.032f;
        }
        prevRe = yr; prevIm = yi; havePrev = true;
        o[made++] = cf32(yr * gain, yi * gain);
        count++;
    }
    t_ = t; integ_ = integ;
    corr_ = corrPrev; invPower_ = invPow; gain_ = gain;
    power_ = power; prevRe_ = prevRe; prevIm_ = prevIm; havePrev_ = havePrev;
    errMs_ = errMs; count_ = count;
    errRms_ = std::sqrt(errMs_);
    out.resize(outBase + made);
    const long drop = (long)std::floor(t_) - m_ - 1;
    if (drop > 0) { buf_.eraseFront((size_t)drop); t_ -= (double)drop; }
}
#endif

void SymbolTimer::process(SplitBuf& in, std::vector<cf32>& out) {
#if defined(DVBS_AVX2_DOT)
    if (dvbsCpuHasAvx512f()) return decimate_ ? processAvx512Fma(in, out) : processAvx512(in, out);
    if (cpuHasAvx2()) return processAvx2(in, out);
#endif
    processBody(in, out, dot4, dot2);
}

// ---------- CmaEqualizer ----------

static void cmaFirBlockScalar(const float* xr, const float* xi, const float* wr, const float* wi, float* yr, float* yi) {
    for (int b = 0; b < CmaEqualizer::kBlock; b++) {
        float ar = 0.f, ai = 0.f;
        for (int j = 0; j < CmaEqualizer::kTaps; j++) {
            const float xrv = xr[b + j], xiv = xi[b + j];
            ar += wr[j] * xrv - wi[j] * xiv;
            ai += wr[j] * xiv + wi[j] * xrv;
        }
        yr[b] = ar;
        yi[b] = ai;
    }
}

#if defined(DVBS_AVX2_DOT)
__attribute__((target("avx2,fma"))) static void cmaFirBlockAvx2(
    const float* xr, const float* xi, const float* wr, const float* wi, float* yr, float* yi) {
    for (int b = 0; b < CmaEqualizer::kBlock; b += 8) {
        __m256 ar = _mm256_setzero_ps();
        __m256 ai = _mm256_setzero_ps();
        for (int j = 0; j < CmaEqualizer::kTaps; j++) {
            const __m256 wrj = _mm256_broadcast_ss(wr + j);
            const __m256 wij = _mm256_broadcast_ss(wi + j);
            const __m256 xrv = _mm256_loadu_ps(xr + b + j);
            const __m256 xiv = _mm256_loadu_ps(xi + b + j);
            ar = _mm256_fmadd_ps(wrj, xrv, ar);
            ar = _mm256_fnmadd_ps(wij, xiv, ar);
            ai = _mm256_fmadd_ps(wrj, xiv, ai);
            ai = _mm256_fmadd_ps(wij, xrv, ai);
        }
        _mm256_storeu_ps(yr + b, ar);
        _mm256_storeu_ps(yi + b, ai);
    }
}

__attribute__((target("avx512f,avx512vl,fma"))) static void cmaFirBlockAvx512(
    const float* xr, const float* xi, const float* wr, const float* wi, float* yr, float* yi) {
    for (int b = 0; b < CmaEqualizer::kBlock; b += 16) {
        __m512 ar = _mm512_setzero_ps();
        __m512 ai = _mm512_setzero_ps();
        for (int j = 0; j < CmaEqualizer::kTaps; j++) {
            const __m512 wrj = _mm512_set1_ps(wr[j]);
            const __m512 wij = _mm512_set1_ps(wi[j]);
            const __m512 xrv = _mm512_loadu_ps(xr + b + j);
            const __m512 xiv = _mm512_loadu_ps(xi + b + j);
            ar = _mm512_fmadd_ps(wrj, xrv, ar);
            ar = _mm512_fnmadd_ps(wij, xiv, ar);
            ai = _mm512_fmadd_ps(wrj, xiv, ai);
            ai = _mm512_fmadd_ps(wij, xrv, ai);
        }
        _mm512_storeu_ps(yr + b, ar);
        _mm512_storeu_ps(yi + b, ai);
    }
}
#endif

void CmaEqualizer::resetTaps() {
    for (int j = 0; j < kTaps; j++) { wr_[j] = 0.f; wi_[j] = 0.f; }
    wr_[kHalf] = 1.f;
    syms_ = 0;
    frozen_ = false;
}

void CmaEqualizer::reset() {
    resetTaps();
    for (int j = 0; j < kTaps - 1; j++) { histRe_[j] = 0.f; histIm_[j] = 0.f; }
}

DECT2_SIMD_MEMBER_BODY void CmaEqualizer::processBody(cf32* data, size_t n, FirBlock fir) {
    if (!enabled_ || n == 0) return;
    constexpr int kHist = kTaps - 1;
    const size_t total = kHist + n;
    if (xr_.size() < total) { xr_.resize(total); xi_.resize(total); }
    for (int j = 0; j < kHist; j++) { xr_[j] = histRe_[j]; xi_[j] = histIm_[j]; }
    for (size_t i = 0; i < n; i++) {
        xr_[kHist + i] = data[i].real();
        xi_[kHist + i] = data[i].imag();
    }

    constexpr float kR2 = 1.0f;
    constexpr float kMu = 6e-4f;
    constexpr float kLeak = 3e-6f;
    constexpr float kKeep = 1.0f - kLeak;
    constexpr uint64_t kConvergedSyms = 32768;

    float yr[kBlock], yi[kBlock];
    const float* xrp = xr_.data();
    const float* xip = xi_.data();
    size_t k = 0;
    while (k + kBlock <= n) {
        fir(xrp + k, xip + k, wr_, wi_, yr, yi);
        for (int b = 0; b < kBlock; b++) data[k + b] = cf32(yr[b], yi[b]);
        if (!frozen_) {
            // Fast convergence during acquisition (4 updates/block), decimated tracking once converged (1 update/block)
            const int stride = syms_ >= kConvergedSyms ? kBlock : 16;
            for (int b = 0; b < kBlock; b += stride) {
                const float yrv = yr[b], yiv = yi[b];
                const float p = yrv * yrv + yiv * yiv;
                if (p <= 1e-4f) continue;
                const float err = std::max(-2.0f, std::min(2.0f, kR2 - p));
                const float er = kMu * err * yrv;
                const float ei = kMu * err * yiv;
                const float* xbR = xrp + k + b;
                const float* xbI = xip + k + b;
                for (int j = 0; j < kTaps; j++) {
                    const float xrv = xbR[j], xiv = xbI[j];
                    wr_[j] = wr_[j] * kKeep + (er * xrv + ei * xiv);
                    wi_[j] = wi_[j] * kKeep + (ei * xrv - er * xiv);
                }
                wr_[kHalf] += kLeak;
            }
            float energy = 0.f;
            for (int j = 0; j < kTaps; j++) energy += wr_[j] * wr_[j] + wi_[j] * wi_[j];
            const float c2 = wr_[kHalf] * wr_[kHalf] + wi_[kHalf] * wi_[kHalf];
            if (!(c2 >= 0.0625f && energy <= 4.0f)) resetTaps();
            else syms_ += kBlock;
        }
        k += kBlock;
    }
    for (; k < n; k++) {
        float ar = 0.f, ai = 0.f;
        const float* xbR = xrp + k;
        const float* xbI = xip + k;
        for (int j = 0; j < kTaps; j++) {
            ar += wr_[j] * xbR[j] - wi_[j] * xbI[j];
            ai += wr_[j] * xbI[j] + wi_[j] * xbR[j];
        }
        data[k] = cf32(ar, ai);
    }

    for (int j = 0; j < kHist; j++) {
        histRe_[j] = xrp[n + j];
        histIm_[j] = xip[n + j];
    }
}

#if defined(DVBS_AVX2_DOT)
__attribute__((target("avx2,fma"))) void CmaEqualizer::processAvx2(cf32* data, size_t n) {
    processBody(data, n, cmaFirBlockAvx2);
}
__attribute__((target("avx512f,avx512vl,fma"))) void CmaEqualizer::processAvx512(cf32* data, size_t n) {
    processBody(data, n, cmaFirBlockAvx512);
}
#endif

void CmaEqualizer::process(cf32* data, size_t n) {
    if (!enabled_) {
        if (n == 0) return;
        // Preserve the kHalf-symbol group delay of the 9-tap FIR so toggling enabled_ mid-stream is hitless.
        if (n >= (size_t)kHalf) {
            cf32 tail[kHalf];
            for (int j = 0; j < kHalf; j++) tail[j] = data[n - kHalf + j];
            std::copy_backward(data, data + (n - kHalf), data + n);
            for (int j = 0; j < kHalf; j++) data[j] = cf32(histRe_[kHalf + j], histIm_[kHalf + j]);
            for (int j = 0; j < kHalf; j++) { histRe_[kHalf + j] = tail[j].real(); histIm_[kHalf + j] = tail[j].imag(); }
        } else {
            for (size_t i = 0; i < n; i++) {
                const cf32 in = data[i];
                data[i] = cf32(histRe_[kHalf], histIm_[kHalf]);
                for (int j = 0; j < kHalf - 1; j++) { histRe_[kHalf + j] = histRe_[kHalf + j + 1]; histIm_[kHalf + j] = histIm_[kHalf + j + 1]; }
                histRe_[kTaps - 2] = in.real(); histIm_[kTaps - 2] = in.imag();
            }
        }
        return;
    }
#if defined(DVBS_AVX2_DOT)
    if (dvbsCpuHasAvx512f()) return processAvx512(data, n);
    if (cpuHasAvx2()) return processAvx2(data, n);
#endif
    processBody(data, n, cmaFirBlockScalar);
}

} // namespace dvbs
} // namespace dect2
