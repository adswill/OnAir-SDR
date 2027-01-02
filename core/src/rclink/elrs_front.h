// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ExpressLRS on every hop channel at once. One Fourier transform of the capture serves all channels (overlap-save, as lora::FdChannelizer), eight
// channels at a time from there on, at one sample per chip. Each spreading factor is looked for in both polarities in windows of two symbols, so far
// apart that every preamble holds at least one of them whole: the de-chirped window of a preamble is one line. A line that goes on in the windows beside
// it starts the full demodulator (lora::Demod), from before the preamble: the transforms are kept, and only then the channel is made of them at the
// demodulator's rate. Every decision is made at fixed sample numbers: the size of the blocks fed does not matter.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/simd.h"
#include "dect2/mesh/mesh_lora.h"
#include "rc_elrs_fsk.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <memory>
#include <vector>
#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace dect2::rclink {

// The vectors of the loops over eight signals: twice four floats on ARM (eight at once would not fit in its registers), eight elsewhere
#if defined(__ARM_NEON)
typedef float ElrsVec __attribute__((vector_size(16)));
DECT2_SIMD_BODY void elrsMax(ElrsVec& a, const ElrsVec& b) { a = (ElrsVec)vmaxq_f32((float32x4_t)a, (float32x4_t)b); }
#else
typedef Vec8f ElrsVec;
DECT2_SIMD_BODY void elrsMax(ElrsVec& a, const ElrsVec& b) { a = a > b ? a : b; }
#endif
constexpr int kElrsVec = (int)(sizeof(ElrsVec) / sizeof(float));
DECT2_SIMD_BODY void elrsLoad(ElrsVec& v, const float* p) { std::memcpy(&v, p, sizeof(v)); }
DECT2_SIMD_BODY void elrsStore(float* p, const ElrsVec& v) { std::memcpy(p, &v, sizeof(v)); }

// Fourier transform (Stockham, radix 4) of eight signals at once: n vectors in re, im; the result is in re, im or, when true is returned, in tr, ti.
// tw: for every pass and p the factors w, w^2, w^3 (re, im). With c (n / 2 long, used twice; d with the sign sg) the signals are first multiplied by c + jd,
// read from ir, ii.
DECT2_SIMD_BODY bool fft8Body(const float* ir, const float* ii, const float* c, const float* d, float sg, float* re, float* im, float* tr, float* ti, const float* tw, int n) {
    bool other = false;
    int s = 1;
    for (; n >= 4; n /= 4, s *= 4) {
        const int m = n / 4;
        for (int p = 0; p < m; p++, tw += 6) {
            const float w0 = tw[0], w1 = tw[1], w2 = tw[2], w3 = tw[3], w4 = tw[4], w5 = tw[5];
            for (int q = 0; q < s; q++)
                for (int l = 0; l < 8; l += kElrsVec) {
                    const int o = (q + s * p) * 8 + l, k = s * m * 8, t = (q + 4 * s * p) * 8 + l, j = s * 8;
                    ElrsVec ar, ai, br, bi, cr, ci, dr, di;
                    elrsLoad(ar, ir + o); elrsLoad(br, ir + o + k); elrsLoad(cr, ir + o + 2 * k); elrsLoad(dr, ir + o + 3 * k);
                    elrsLoad(ai, ii + o); elrsLoad(bi, ii + o + k); elrsLoad(ci, ii + o + 2 * k); elrsLoad(di, ii + o + 3 * k);
                    ElrsVec sr, si, er, ei, ur, ui, vr, vi;
                    if (c && s == 1) {               // the first and third, second and fourth quarter have the same factor
                        const float x0 = c[p], y0 = sg * d[p], x1 = c[p + m], y1 = sg * d[p + m];
                        const ElrsVec gr = ar + cr, gi = ai + ci, hr = ar - cr, hi = ai - ci, kr = br + dr, ki = bi + di, lr = br - dr, li = bi - di;
                        sr = gr * x0 - gi * y0; si = gr * y0 + gi * x0; er = hr * x0 - hi * y0; ei = hr * y0 + hi * x0;
                        ur = kr * x1 - ki * y1; ui = kr * y1 + ki * x1; vr = lr * x1 - li * y1; vi = lr * y1 + li * x1;
                    } else { sr = ar + cr; si = ai + ci; er = ar - cr; ei = ai - ci; ur = br + dr; ui = bi + di; vr = br - dr; vi = bi - di; }
                    elrsStore(tr + t, sr + ur); elrsStore(ti + t, si + ui);
                    const ElrsVec xr = er + vi, xi = ei - vr, zr = sr - ur, zi = si - ui, wr = er - vi, wi = ei + vr;
                    if (p == 0) {
                        elrsStore(tr + t + j, xr); elrsStore(tr + t + 2 * j, zr); elrsStore(tr + t + 3 * j, wr);
                        elrsStore(ti + t + j, xi); elrsStore(ti + t + 2 * j, zi); elrsStore(ti + t + 3 * j, wi);
                    } else {
                        elrsStore(tr + t + j, xr * w0 - xi * w1); elrsStore(tr + t + 2 * j, zr * w2 - zi * w3); elrsStore(tr + t + 3 * j, wr * w4 - wi * w5);
                        elrsStore(ti + t + j, xr * w1 + xi * w0); elrsStore(ti + t + 2 * j, zr * w3 + zi * w2); elrsStore(ti + t + 3 * j, wr * w5 + wi * w4);
                    }
                }
        }
        std::swap(re, tr); std::swap(im, ti); other = !other;
        ir = re; ii = im;
    }
    if (n == 2) {
        for (int q = 0; q < s; q++)
            for (int l = 0; l < 8; l += kElrsVec) {
                const int o = q * 8 + l, k = s * 8;
                ElrsVec ar, ai, br, bi;
                elrsLoad(ar, ir + o); elrsLoad(ai, ii + o); elrsLoad(br, ir + o + k); elrsLoad(bi, ii + o + k);
                elrsStore(tr + o, ar + br); elrsStore(ti + o, ai + bi); elrsStore(tr + o + k, ar - br); elrsStore(ti + o + k, ai - bi);
            }
        other = !other;
    }
    return other;
}
DECT2_AVX2_DISPATCH(inline bool, fft8, (const float* ir, const float* ii, const float* c, const float* d, float sg, float* re, float* im, float* tr, float* ti, const float* tw, int n), (ir, ii, c, d, sg, re, im, tr, ti, tw, n))

// The strongest line of eight spectra over their mean, also half way between two bins (there the two bins have opposite signs), in q[0..7]; in q[8..15]
// the strongest pair of lines two bins apart: a preamble whose chips fall between the samples turns by up to half a turn where its chirp wraps, and
// with the wrap in the middle of the symbol its line falls apart into those two. m: per bin the stronger of the line there and half a bin before.
DECT2_SIMD_BODY void peak8Body(const float* re, const float* im, int n, float* m, float* q) {
    for (int l = 0; l < 8; l += kElrsVec) {
        ElrsVec sum = {}, top = {}, two = {}, m1 = {}, m2 = {}, pr, pi;
        elrsLoad(pr, re + (n - 1) * 8 + l); elrsLoad(pi, im + (n - 1) * 8 + l);
        for (int k = 0; k < n; k++) {
            ElrsVec r, i;
            elrsLoad(r, re + k * 8 + l); elrsLoad(i, im + k * 8 + l);
            ElrsVec a = r * r + i * i;
            const ElrsVec dr = r - pr, di = i - pi, b = (dr * dr + di * di) * 0.5f;
            sum += a;
            elrsMax(a, b); elrsStore(m + k * 8 + l, a); elrsMax(top, a); elrsMax(two, a + m2);
            m2 = m1; m1 = a; pr = r; pi = i;
        }
        const ElrsVec g = (float)n / (sum + 1e-20f);
        elrsStore(q + l, top * g); elrsStore(q + 8 + l, two * g);
    }
}
DECT2_AVX2_DISPATCH(inline void, peak8, (const float* re, const float* im, int n, float* m, float* q), (re, im, n, m, q))

// n rows of eight: value k of signal l, x[l][k] times h[k][l], is added to what is there
DECT2_SIMD_BODY void gather8Body(const float* const* x, const float* h, int n, float* y) {
    int k = 0;
#if defined(__ARM_NEON)
    for (; k + 4 <= n; k += 4)
        for (int l = 0; l < 8; l += 4) {
            const float32x4x2_t a = vzipq_f32(vld1q_f32(x[l] + k), vld1q_f32(x[l + 2] + k)), b = vzipq_f32(vld1q_f32(x[l + 1] + k), vld1q_f32(x[l + 3] + k));
            const float32x4x2_t c = vzipq_f32(a.val[0], b.val[0]), d = vzipq_f32(a.val[1], b.val[1]);
            const float32x4_t v[4] = {c.val[0], c.val[1], d.val[0], d.val[1]};
            for (int i = 0; i < 4; i++) { const int o = (k + i) * 8 + l; vst1q_f32(y + o, vmlaq_f32(vld1q_f32(y + o), v[i], vld1q_f32(h + o))); }
        }
#endif
    for (; k < n; k++) {
        Vec8f v = {x[0][k], x[1][k], x[2][k], x[3][k], x[4][k], x[5][k], x[6][k], x[7][k]}, w, u;
        DECT2_VEC_LOAD(w, h + k * 8); DECT2_VEC_LOAD(u, y + k * 8);
        u += v * w;
        DECT2_VEC_STORE(y + k * 8, u);
    }
}
DECT2_AVX2_DISPATCH(inline void, gather8, (const float* const* x, const float* h, int n, float* y), (x, h, n, y))

// |sum of (a + jb) (c + jd)|^2 over n (a multiple of 8); or the sum of a c + b d
DECT2_SIMD_BODY float lineAtBody(const float* a, const float* b, const float* c, const float* d, int n, bool energy) {
    Vec8f r = {}, i = {};
    for (int k = 0; k < n; k += 8) {
        Vec8f x, y, u, v;
        DECT2_VEC_LOAD(x, a + k); DECT2_VEC_LOAD(y, b + k); DECT2_VEC_LOAD(u, c + k); DECT2_VEC_LOAD(v, d + k);
        if (energy) r += x * u + y * v;
        else { r += x * u - y * v; i += x * v + y * u; }
    }
    float p = 0, q = 0;
    for (int l = 0; l < 8; l++) { p += r[l]; q += i[l]; }
    return energy ? p : p * p + q * q;
}
DECT2_AVX2_DISPATCH(inline float, lineAt, (const float* a, const float* b, const float* c, const float* d, int n, bool energy), (a, b, c, d, n, energy))

// n points of eight signals between their samples: point m0 + i lies at sample (m0 + i) x rho - base (a cubic through the four samples around it)
DECT2_SIMD_BODY void between8Body(const float* a, const float* b, int64_t m0, int n, double rho, int64_t base, float* re, float* im) {
    for (int k = 0; k < n; k++) {
        const double at = (double)(m0 + k) * rho;
        const int64_t i = (int64_t)at;
        const float f = (float)(at - (double)i);
        Vec8f x, y;
        const float* p = a + (i - base) * 8; const float* q = b + (i - base) * 8;
        if (i < 1) { x = Vec8f{}; y = x; }
        else if (f == 0) { DECT2_VEC_LOAD(x, p); DECT2_VEC_LOAD(y, q); }
        else {
            const float w[4] = {-f * (f - 1) * (f - 2) / 6, (f + 1) * (f - 1) * (f - 2) / 2, -(f + 1) * f * (f - 2) / 2, (f + 1) * f * (f - 1) / 6};
            x = Vec8f{}; y = x;
            for (int c = 0; c < 4; c++) { Vec8f u; DECT2_VEC_LOAD(u, p + (c - 1) * 8); x += u * w[c]; DECT2_VEC_LOAD(u, q + (c - 1) * 8); y += u * w[c]; }
        }
        DECT2_VEC_STORE(re + k * 8, x); DECT2_VEC_STORE(im + k * 8, y);
    }
}
DECT2_AVX2_DISPATCH(inline void, between8, (const float* a, const float* b, int64_t m0, int n, double rho, int64_t base, float* re, float* im), (a, b, m0, n, rho, base, re, im))

class ElrsFront {
public:
    struct Found { int channel; double timeSec; lora::RxFrame frame; const lora::Params* params; };   // timeSec: its end, seconds of the samples fed since the start
    std::vector<Found> found;                 // finished frames, those of one segment in the order of their time; the owner takes them
    struct FskFound { int channel; double timeSec; ElrsFsk::Frame frame; };
    std::vector<FskFound> gfsk;
    uint64_t preambles = 0, starts = 0;       // preambles of the demodulators; how often one was started

    ElrsFront(double fs, const std::vector<double>& offsets, double bw, const std::vector<lora::Params>& ps) : fs_(fs), offsets_(offsets), ps_(ps) {
        using dect2::math::kPi;
        while (fs / (2.0 * D_) >= 2.0 * bw * (1 - 1e-9)) D_ *= 2;
        out_ = fs / D_; rho_ = out_ / bw;
        const int half = (int)std::ceil(5.0 * fs / (0.3 * bw));
        while (O_ < 2 * half || O_ < 2 * D_) O_ *= 2;
        M_ = std::max(4096, 8 * O_);
        while ((1 << lm_) < M_) lm_++;
        H_ = M_ - O_; Mc_ = M_ / D_; cnt_ = H_ / D_;
        while ((1 << lc_) < Mc_) lc_++;
        G_ = ((int)offsets.size() + 7) / 8;
        const size_t C = offsets.size(), lanes = (size_t)G_ * 8;
        const double binHz = fs / M_, fp = 0.5 * bw + std::min(25e3, 0.4 * bw), fe = std::min(fp + 0.3 * bw, 0.5 * out_ - binHz);
        // the demodulators' channels
        h_.assign(C * (size_t)Mc_, 0.f); kc_.assign(C, 0); fr_.assign(C, 0.0); turn_.resize(C * (size_t)cnt_); wide_.resize(C);
        wr_.assign((size_t)Mc_, 0.f); wi_ = wr_;
        const auto pass = [&](double f, double to) { f = std::fabs(f); return f <= fp ? 1.0 : f < to ? 0.5 * (1 + std::cos(kPi * (f - fp) / (to - fp))) : 0.0; };
        for (size_t c = 0; c < C; c++) {
            kc_[c] = (int64_t)std::llround(offsets[c] / binHz);
            fr_[c] = offsets[c] - (double)kc_[c] * binHz;
            for (int j = -Mc_ / 2; j < Mc_ / 2; j++) h_[c * (size_t)Mc_ + (size_t)((j + Mc_) % Mc_)] = (float)(pass(j * binHz - fr_[c], fe) / M_);
            for (int k = 0; k < cnt_; k++) turn_[c * (size_t)cnt_ + (size_t)k] = cf32(std::polar(1.0, -2 * kPi * fr_[c] / out_ * k));
        }
        // The channels of the looks. At two samples per chip only every second one is made (the spectrum folded). Mixed by a multiple of M / O bins, so
        // that a segment goes on in the phase of the one before: a line may lie anywhere, so the rest of the offset stays.
        half_ = std::fabs(rho_ - 2) < 1e-9;
        Ml_ = half_ ? Mc_ / 2 : Mc_;
        const int q = M_ / O_;
        const double fl = std::min(fp + 0.16 * bw, fe);
        E_ = std::min(Mc_ / 2, (int)(fl / binHz) + q / 2 + 2);
        hl_.assign(lanes * 2 * (size_t)E_, 0.f); from_.assign(lanes, 0);
        for (size_t c = 0; c < C; c++) {
            const int64_t k = (int64_t)std::llround(offsets[c] / binHz / q) * q;
            from_[c] = (int)(((k - E_) % M_ + M_) % M_);
            for (int j = 0; j < 2 * E_; j++) hl_[((c / 8) * 2 * (size_t)E_ + (size_t)j) * 8 + c % 8] = (float)(pass((double)(k + j - E_) * binHz - offsets[c], fl) / M_);
        }
        twC_ = factors(Ml_);
        ar_.assign((size_t)Ml_ * 8, 0.f); ai_ = ar_; br_ = ar_; bi_ = ar_;
        yr_.resize((size_t)G_); yi_ = yr_; cr_ = yr_; ci_ = yr_;
        int nMax = 0; int64_t back = 0;
        for (size_t i = 0; i < ps.size(); i++) {
            Look* k = nullptr;
            for (Look& x : looks_) if (x.sf == ps[i].sf) k = &x;
            if (!k) {
                Look x;
                x.sf = ps[i].sf; x.N = 1 << x.sf; x.pre = ps[i].preamble;
                x.step = (int64_t)(x.pre - 2) * x.N;           // a preamble from any chip on holds one window of two symbols
                x.next = 2 * x.N;
                for (int c = 0; c < x.N; c++) { const double ph = 2 * kPi * ((double)c * c / (2.0 * x.N) - 0.5 * c); x.re.push_back((float)std::cos(ph)); x.im.push_back((float)-std::sin(ph)); }
                for (int f = 0; f < 4; f++)
                    for (int c = 0; c < 3 * x.N; c++) { const double ph = 2 * kPi * (std::fmod((double)c * c / (2.0 * x.N) - 0.5 * c, 1.0) + (double)f * c / (4.0 * x.N)); x.sr.push_back((float)std::cos(ph)); x.si.push_back((float)-std::sin(ph)); }
                x.tw = factors(2 * x.N);
                looks_.push_back(std::move(x)); k = &looks_.back();
            }
            k->params.push_back((int)i);
            nMax = std::max(nMax, k->N);
            back = std::max(back, (int64_t)(ps[i].preamble + 8) << ps[i].sf);
        }
        keepChips_ = 11 * nMax;
        keepSegs_ = (int64_t)((double)back * rho_ + 128) / cnt_ + 3;
        xr_.resize((size_t)keepSegs_); xi_ = xr_;
        for (size_t i = 0; i < xr_.size(); i++) { xr_[i].assign((size_t)(M_ + 2 * E_), 0.f); xi_[i] = xr_[i]; }
        vr_.assign((size_t)nMax * 16, 0.f); vi_ = vr_; ur_ = vr_; ui_ = vr_; mag_ = vr_; lr_.assign((size_t)nMax * 2, 0.f); li_ = lr_;
        if (bw == 500000) fskNext_.resize(C);
        free_.resize(ps.size());
        lastEnd_.assign(C * 2 * ps.size(), 0);
        in_.assign((size_t)O_ / 2, cf32(0, 0));
    }

    void feed(const cf32* x, size_t n) { if (n > 0) open_ = true; put(x, n); }

    // the end of a recording: silence until a packet that ends with the last sample has gone through
    void flush() {
        if (!open_) return;
        open_ = false;
        int nMax = 0;
        for (const Look& k : looks_) nMax = std::max(nMax, k.N);
        const std::vector<cf32> z((size_t)(M_ + (int)(D_ * (rho_ * 6 * nMax + 128))), cf32(0, 0));
        put(z.data(), z.size());
        padSec_ += (double)z.size() / fs_;
    }

private:
    struct Look { int sf = 0, N = 0, pre = 0; int64_t step = 0, next = 0; std::vector<float> re, im, sr, si, tw; std::vector<int> params; };
    struct Wide { int64_t from = 0, to = 0; std::vector<cf32> x; };   // a channel at the demodulator's rate, of the segments from..to - 1
    struct Run {                              // a demodulator at work on one channel and polarity
        std::unique_ptr<lora::Demod> dm; std::shared_ptr<lora::ChipStream> cs; lora::ChanBuf buf;
        int channel = 0, pol = 0, param = 0;
        int64_t until = 0, have = 0; uint64_t seen = 0;
    };
    double fs_ = 0, out_ = 0, rho_ = 0;
    double padSec_ = 0;                       // the silence flush() has put into the channels' clock
    std::vector<double> offsets_;
    std::vector<lora::Params> ps_;
    int D_ = 1, M_ = 0, O_ = 2, H_ = 0, Mc_ = 0, Ml_ = 0, cnt_ = 0, G_ = 0, lm_ = 0, lc_ = 0, E_ = 0;
    int64_t block_ = 0, keepChips_ = 0, keepSegs_ = 0;
    bool open_ = false, half_ = false;
    std::vector<cf32> in_, turn_;             // in_: from input sample block_ x H_ - O_ / 2 on
    std::vector<std::vector<float>> xr_, xi_; // the transforms of the last keepSegs_ segments, the first 2 E_ bins once more at the end
    std::vector<float> twC_, h_, hl_, ar_, ai_, br_, bi_, wr_, wi_, vr_, vi_, ur_, ui_, mag_, lr_, li_;
    std::vector<int> from_;
    std::vector<int64_t> kc_, lastEnd_;       // lastEnd_: where the last frame ended (channel sample)
    std::vector<double> fr_;
    std::vector<Wide> wide_;
    std::vector<std::vector<float>> yr_, yi_, cr_, ci_;   // per eight channels: the channel samples from yBase_ on, the chips from cBase_ on
    int64_t yBase_ = 0, cBase_ = 0, fskChip_ = 0;
    std::vector<int64_t> fskNext_;
    std::vector<Look> looks_;
    std::vector<std::unique_ptr<Run>> runs_;
    std::vector<std::vector<std::unique_ptr<Run>>> free_;
    std::vector<lora::RxFrame> frames_;
    std::vector<cf32> tmp_;

    static std::vector<float> factors(int n) {
        std::vector<float> w;
        for (; n >= 4; n /= 4)
            for (int p = 0; p < n / 4; p++)
                for (int e = 1; e <= 3; e++) { const double a = -2 * dect2::math::kPi * p * e / n; w.push_back((float)std::cos(a)); w.push_back((float)std::sin(a)); }
        return w;
    }

    void put(const cf32* x, size_t n) {
        while (n > 0) {
            const size_t m = std::min(n, (size_t)M_ - in_.size()), o = in_.size();
            in_.resize(o + m);
            for (size_t i = 0; i < m; i++) {      // what is not a number counts as zero (and what would not stay finite)
                const float a = x[i].real(), b = x[i].imag();
                in_[o + i] = cf32(std::fabs(a) <= 1e12f ? a : 0.f, std::fabs(b) <= 1e12f ? b : 0.f);
            }
            x += m; n -= m;
            if (in_.size() == (size_t)M_) { segment(); in_.erase(in_.begin(), in_.begin() + H_); }
        }
    }

    void segment() {
        std::vector<float>& xr = xr_[(size_t)(block_ % keepSegs_)]; std::vector<float>& xi = xi_[(size_t)(block_ % keepSegs_)];
        for (int j = 0; j < M_; j++) { xr[(size_t)j] = in_[(size_t)j].real(); xi[(size_t)j] = in_[(size_t)j].imag(); }
        fftSplit(xr.data(), xi.data(), lm_, false);
        std::copy(xr.begin(), xr.begin() + 2 * E_, xr.begin() + M_); std::copy(xi.begin(), xi.begin() + 2 * E_, xi.begin() + M_);
        const int per = half_ ? 2 : 1, skip = O_ / 2 / D_ / per, n = cnt_ / per;
        block_++;
        for (int g = 0; g < G_; g++) {
            const float* pr[8]; const float* pi[8];
            for (int l = 0; l < 8; l++) { const int f = from_[(size_t)(g * 8 + l)]; pr[l] = xr.data() + f; pi[l] = xi.data() + f; }
            const float* h = hl_.data() + (size_t)g * 16 * (size_t)E_;
            std::fill(ar_.begin(), ar_.end(), 0.f); std::fill(ai_.begin(), ai_.end(), 0.f);
            for (int j = 0; j < 2 * E_;) {        // bin j - E_ of the channel, folded into Ml_ bins
                const int to = ((j - E_) % Ml_ + Ml_) % Ml_, m = std::min(2 * E_ - j, Ml_ - to);
                const float* a[8]; const float* b[8];
                for (int l = 0; l < 8; l++) { a[l] = pr[l] + j; b[l] = pi[l] + j; }
                gather8(a, h + j * 8, m, ar_.data() + to * 8); gather8(b, h + j * 8, m, ai_.data() + to * 8);
                j += m;
            }
            const bool other = fft8(ai_.data(), ar_.data(), nullptr, nullptr, 0, ai_.data(), ar_.data(), bi_.data(), br_.data(), twC_.data(), Ml_);   // real and imaginary part swapped: the inverse
            const float* r = (other ? br_ : ar_).data() + skip * 8; const float* i = (other ? bi_ : ai_).data() + skip * 8;
            std::vector<float>& yr = (half_ ? cr_ : yr_)[(size_t)g]; std::vector<float>& yi = (half_ ? ci_ : yi_)[(size_t)g];
            yr.insert(yr.end(), r, r + n * 8); yi.insert(yi.end(), i, i + n * 8);
        }
        if (!half_) chips();
        if (!fskNext_.empty()) lookFsk();
        for (Look& k : looks_)
            while (k.next + 6 * k.N <= cEnd()) { look(k); k.next += k.step; }
        const int64_t end = block_ * (int64_t)cnt_;
        const size_t had = found.size();
        for (size_t i = 0; i < runs_.size();) {
            Run& r = *runs_[i];
            step(r, end);
            if (!r.dm->busy() && end >= r.until) { free_[(size_t)r.param].push_back(std::move(runs_[i])); runs_.erase(runs_.begin() + (ptrdiff_t)i); }
            else i++;
        }
        std::stable_sort(found.begin() + (ptrdiff_t)had, found.end(), [](const Found& a, const Found& b) { return a.timeSec < b.timeSec; });
        for (size_t c = 0; c < wide_.size(); c++) {
            Wide& w = wide_[c];
            if (w.to > w.from && std::none_of(runs_.begin(), runs_.end(), [&](const auto& r) { return r->channel == (int)c; })) { w.from = w.to = 0; w.x.clear(); }
            else if (w.to - w.from > 2 * keepSegs_) { w.x.erase(w.x.begin(), w.x.begin() + (ptrdiff_t)((w.to - w.from - keepSegs_) * cnt_)); w.from = w.to - keepSegs_; }
        }
        // forget what no later look reads
        const int64_t keepC = cEnd() - keepChips_, keepY = (int64_t)((double)cEnd() * rho_) - 8;
        if (keepC - cBase_ > keepChips_) { for (int g = 0; g < G_; g++) { drop(cr_[(size_t)g], keepC - cBase_); drop(ci_[(size_t)g], keepC - cBase_); } cBase_ = keepC; }
        if (!half_ && keepY > yBase_) { for (int g = 0; g < G_; g++) { drop(yr_[(size_t)g], keepY - yBase_); drop(yi_[(size_t)g], keepY - yBase_); } yBase_ = keepY; }
    }
    static void drop(std::vector<float>& v, int64_t n) { v.erase(v.begin(), v.begin() + (ptrdiff_t)(n * 8)); }
    int64_t cEnd() const { return cBase_ + (int64_t)(cr_[0].size() / 8); }

    // the channels at the chip rate: chip m lies at channel sample m x rho
    void chips() {
        const int64_t end = block_ * (int64_t)cnt_, m0 = cEnd(), m1 = (int64_t)std::floor((double)(end - 4) / rho_);
        if (m1 < m0) return;
        for (int g = 0; g < G_; g++) {
            auto& cr = cr_[(size_t)g]; auto& ci = ci_[(size_t)g];
            const size_t o = cr.size();
            cr.resize(o + (size_t)(m1 - m0 + 1) * 8); ci.resize(cr.size());
            between8(yr_[(size_t)g].data(), yi_[(size_t)g].data(), m0, (int)(m1 - m0 + 1), rho_, yBase_, cr.data() + o, ci.data() + o);
        }
    }

    // the samples of a channel for a demodulator, from sample `from` to the last segment
    void widen(int channel, int64_t from) {
        using dect2::math::kPi;
        Wide& w = wide_[(size_t)channel];
        const size_t c = (size_t)channel;
        if (w.to == w.from || from < w.from * cnt_) { w.x.clear(); w.from = w.to = std::max(from / cnt_, block_ - keepSegs_); }
        for (; w.to < block_; w.to++) {
            const std::vector<float>& xr = xr_[(size_t)(w.to % keepSegs_)]; const std::vector<float>& xi = xi_[(size_t)(w.to % keepSegs_)];
            const float* h = h_.data() + c * (size_t)Mc_;
            const int64_t km = (kc_[c] % M_ + M_) % M_;
            for (int j = 0; j < Mc_; j++) {
                const size_t b = (size_t)((km + j - (j < Mc_ / 2 ? 0 : Mc_) + M_) % M_);
                wr_[(size_t)j] = xr[b] * h[j]; wi_[(size_t)j] = xi[b] * h[j];
            }
            fftSplit(wr_.data(), wi_.data(), lc_, true);
            // the shift by whole bins starts anew at every segment; the rest runs on the output's number
            const int64_t start = w.to * (int64_t)H_ - O_ / 2, sm = (start % M_ + M_) % M_;
            const cf32 z(std::polar(1.0, -2 * kPi * (std::fmod(fr_[c] / out_ * (double)(w.to * (int64_t)cnt_), 1.0) + (double)((km * sm) % M_) / M_)));
            const cf32* t = turn_.data() + c * (size_t)cnt_;
            const size_t o = w.x.size(), skip = (size_t)(O_ / 2 / D_);
            w.x.resize(o + (size_t)cnt_);
            for (size_t k = 0; k < (size_t)cnt_; k++) {
                const float a = z.real() * t[k].real() - z.imag() * t[k].imag(), b = z.real() * t[k].imag() + z.imag() * t[k].real(), r = wr_[skip + k], i = wi_[skip + k];
                w.x[o + k] = cf32(r * a - i * b, r * b + i * a);
            }
        }
    }

    // The sub-GHz LR1121 sends 136 bits at 300 kbit/s (227 chips at
    // 500 kHz). Look for its rising edge on the existing chip streams.
    // Only make the full-rate channel when the burst fits in the history.
    void lookFsk() {
        constexpr int window = 16;
        const double sps = out_ / 300000;
        const int step = (int)std::round(4 * sps);
        const int need = (int)std::ceil(136 * sps) + 3 * step + 2;
        for (; fskChip_ + 288 <= cEnd(); fskChip_ += window) {
            for (int g = 0; g < G_; ++g) {
                const auto* re = cr_[g].data() + (fskChip_ - cBase_) * 8;
                const auto* im = ci_[g].data() + (fskChip_ - cBase_) * 8;
                float before[8]{}, after[8]{};
                for (int j = 0; j < window * 8; ++j) {
                    const int k = j + 2 * window * 8;
                    before[j % 8] += re[j] * re[j] + im[j] * im[j];
                    after[j % 8] += re[k] * re[k] + im[k] * im[k];
                }
                for (int c = g * 8; c < std::min((g + 1) * 8, (int)offsets_.size()); ++c) {
                    if (after[c % 8] <= 4 * before[c % 8]) continue;
                    const int64_t from = (int64_t)(fskChip_ * rho_);
                    const int64_t to = (int64_t)((fskChip_ + 2 * window) * rho_);
                    if (fskNext_[c] >= to) continue;
                    widen(c, from);
                    const Wide& w = wide_[c];
                    auto& next = fskNext_[c];
                    next = std::max(next, from);
                    for (; next < to; next += step) {
                        const cf32* x = w.x.data() + (next - w.from * cnt_);
                        ElrsFsk::Frame frame;
                        if (!ElrsFsk::detect(x, step, need, out_, false, frame)) continue;
                        gfsk.push_back({c, (next + frame.startSample) / out_ - padSec_, frame});
                        next += (int)(125 * sps);
                    }
                }
            }
        }
    }

    // What the line of a window (or its pair of lines) must reach over the mean for a closer look, and what the lines of three windows in a row must
    // reach together, each counted up to kCap: one strong window alone is a data symbol. Noise passes the first in a tenth to a third of the windows.
    static float line(const Look& k) { return k.sf == 6 ? 7.f : 9.f; }
    static float pair(const Look& k) { return k.sf == 6 ? 9.5f : 11.5f; }
    static constexpr float kThree = 21.f, kThreePairs = 27.f, kCap = 14.f;

    void look(Look& k) {
        const int n = 2 * k.N;
        const size_t at = (size_t)(k.next - cBase_) * 8;
        for (int pol = 0; pol < 2; pol++)
            for (int g = 0; g < G_; g++) {
                const bool o = fft8(cr_[(size_t)g].data() + at, ci_[(size_t)g].data() + at, k.re.data(), k.im.data(), pol ? -1.f : 1.f, vr_.data(), vi_.data(), ur_.data(), ui_.data(), k.tw.data(), n);
                float q[16];
                const float* yr = (o ? ur_ : vr_).data(); const float* yi = (o ? ui_ : vi_).data();
                peak8(yr, yi, n, mag_.data(), q);
                for (int l = 0; l < 8 && (size_t)(g * 8 + l) < offsets_.size(); l++)
                    if ((q[l] > line(k) || q[8 + l] > pair(k)) && goesOn(k, g, l, pol, yr + l, yi + l, q[l], q[8 + l])) begin(k, g * 8 + l, pol);
            }
    }

    // Whether the line found in one channel's spectrum (yr, yi, eight apart) is in the windows beside it too. Lines are numbered in half bins.
    bool goesOn(const Look& k, int g, int l, int pol, const float* yr, const float* yi, float top, float two) {
        const int n = 2 * k.N;
        const bool one = top > line(k), both = two > pair(k);
        const float* m = mag_.data() + l;
        int t1 = 0, t2 = 0; float m1 = 0, m2 = 0, p1 = 0, p2 = 0;
        for (int b = 0; b < n; b++) {
            const float v = m[b * 8], p = v + p2;
            if (v > m1) { m1 = v; t1 = b; }
            if (p > m2) { m2 = p; t2 = b; }
            p2 = p1; p1 = v;
        }
        const auto line2 = [&](int b) { const float r = yr[b * 8], i = yi[b * 8]; return 2 * b - (m[b * 8] > r * r + i * i); };
        const int best = line2(t1), bestTwo = line2(t2);
        float a[5] = {}, b[5] = {};               // windows -2 to 2: the line, the pair of lines
        const auto at = [&](int w, bool quick) {
            const int64_t from = k.next + w * n;
            if (from < cBase_) return;
            const float* x = cr_[(size_t)g].data() + (from - cBase_) * 8 + l; const float* y = ci_[(size_t)g].data() + (from - cBase_) * 8 + l;
            const float sg = pol ? -1.f : 1.f;    // the other polarity: the conjugate of the samples
            float* u = lr_.data(); float* v = li_.data();
            for (int c = 0; c < n; c++) { u[c] = x[c * 8]; v[c] = sg * y[c * 8]; }
            const float e = lineAt(u, v, u, v, n, true) + 1e-20f;
            const auto power = [&](int h) {
                h = (h % (2 * n) + 2 * n) % (2 * n);
                const size_t o = (size_t)((h & 3) * 3 * k.N + (h >> 2));
                return lineAt(lr_.data(), li_.data(), k.sr.data() + o, k.si.data() + o, n, false) / e;
            };
            // of the other polarity the spectrum is the mirror image
            const int h1 = pol ? -best : best, h2 = pol ? -bestTwo : bestTwo, d = pol ? 4 : -4;
            if (one) { a[w + 2] = power(h1); if (!quick) a[w + 2] = std::min(kCap, std::max({power(h1 - 1), a[w + 2], power(h1 + 1)})); }
            if (both) b[w + 2] = std::min(kCap, power(h2) + power(h2 + d));
        };
        at(-1, true); at(1, true);
        if (std::max(a[1], a[3]) < 2.5f && std::max(b[1], b[3]) < 4.f) return false;   // most of the noise
        for (const int w : {-2, -1, 1, 2}) at(w, false);
        a[2] = std::min(kCap, top); b[2] = std::min(kCap, two);
        for (int w = 0; w < 3; w++) if ((one && a[w] + a[w + 1] + a[w + 2] > kThree) || (both && b[w] + b[w + 1] + b[w + 2] > kThreePairs)) return true;
        return false;
    }

    void begin(const Look& k, int channel, int pol) {
        const int64_t end = block_ * (int64_t)cnt_, until = (int64_t)((double)(k.next + (k.pre + 6) * k.N) * rho_) + 128;
        for (const int i : k.params) {
            Run* r = nullptr;
            for (auto& x : runs_) if (x->channel == channel && x->pol == pol && x->param == i) r = x.get();
            if (r) { r->until = std::max(r->until, until); continue; }
            starts++;
            auto& fr = free_[(size_t)i];
            std::unique_ptr<Run> n;
            if (!fr.empty()) { n = std::move(fr.back()); fr.pop_back(); }
            else { n = std::make_unique<Run>(); n->cs = std::make_shared<lora::ChipStream>(rho_); n->dm = std::make_unique<lora::Demod>(ps_[(size_t)i], out_, 1, n->cs); }
            n->channel = channel; n->pol = pol; n->param = i; n->until = until; n->seen = 0;
            const int64_t from = std::max<int64_t>({(int64_t)((double)(k.next - (int64_t)(k.pre + 1) * k.N) * rho_), lastEnd_[last(channel, pol, i)], 0});
            n->have = std::min(end, std::max<int64_t>({from - 96, (block_ - keepSegs_) * cnt_, 0}));
            widen(channel, n->have);
            n->buf.clear(n->have);
            *n->cs = lora::ChipStream(rho_);
            n->dm->reset(std::max(from, n->have + 2));
            runs_.push_back(std::move(n));
        }
    }
    size_t last(int channel, int pol, int param) const { return ((size_t)channel * 2 + (size_t)pol) * ps_.size() + (size_t)param; }

    void step(Run& r, int64_t end) {
        widen(r.channel, r.have);
        const Wide& w = wide_[(size_t)r.channel];
        const cf32* x = w.x.data() + (r.have - w.from * cnt_);
        if (r.pol) {
            tmp_.assign(x, x + (end - r.have));
            for (cf32& v : tmp_) v = std::conj(v);
            x = tmp_.data();
        }
        r.buf.append(x, (size_t)(end - r.have));
        r.have = end;
        r.cs->extend(r.buf);
        frames_.clear();
        r.dm->process(r.buf, frames_);
        preambles += r.dm->stats().preambles - r.seen; r.seen = r.dm->stats().preambles;
        for (lora::RxFrame& f : frames_) {
            lastEnd_[last(r.channel, r.pol, r.param)] = (int64_t)f.endSample;
            if (r.pol) f.cfoHz = -f.cfoHz;        // measured on the conjugate
            found.push_back({r.channel, f.endSample / out_ - padSec_, std::move(f), &ps_[(size_t)r.param]});
        }
        const int64_t keep = std::min(r.buf.end(), r.dm->oldestNeeded());
        r.buf.trim(keep); r.cs->trimToSample(keep);
    }
};

} // namespace dect2::rclink
