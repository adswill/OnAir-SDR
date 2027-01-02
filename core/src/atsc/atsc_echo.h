// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATSC 1.0: the equaliser for heavy echoes (echoes as strong as the direct path, before or after it, up to 44 us early and 59 us late, several of
// them, moving). It works from the impulse response instead of from least squares taps:
//   1. the response of the first field comes from everything known in a field (the field sync, the segment syncs, the next field sync), of the
//      following fields from the end of the one before;
//   2. the best decision feedback equaliser for that response (minimum mean square error) follows by spectral factorisation: S(f) = |H|^2 Pa + N
//      = G0 |G|^2 with G causal, feed-forward filter Pa H* / (G0 G*) and feedback taps G - 1. A 0 dB echo of any delay is no special case;
//   3. the decisions fed back come from the trellis code, not from a slicer: the best survivor's symbol at once, and the symbols further back are
//      corrected from its traceback, so that errors do not run away;
//   4. the response is followed inside the field (every eight segments) with those decisions;
//   5. with a whole field decided, a pass that cancels all echoes on both sides with the decided symbols and collects the energy of every path.
#pragma once
#include "dect2/atsc/atsc.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace dect2 {
namespace atsc {

class EchoEqualizer {
public:
    static constexpr int kPre = 480, kPost = 640, kSpan = kPre + kPost + 1;   // reach of the response, in symbols
    static constexpr int kTail = kSegSyms;                                    // samples used after the field (the next field sync)
    static constexpr int kHead = kSpan;                                       // samples and symbols used before the field

    void reset() { valid_ = false; tries_ = 0; forget(); }
    void forget() { nSum_ = 0; }          // the measurements for the first response start again
    void listen(const float* x, const float* fs, const float* fsNext) { load(x, fs, fsNext, nullptr); measureKnown(); }
    bool valid() const { return valid_; }
    double sigma2() const { return sigma2_; }
    // every echo further than five symbols from the strongest path together 15 dB below it: the usual equalisers do as well
    bool mild() const {
        if (!valid_) return false;
        size_t m = 0; for (size_t l = 1; l < h_.size(); l++) if (std::fabs(h_[l]) > std::fabs(h_[m])) m = l;
        double in = 0, out = 0;
        for (size_t l = 0; l < h_.size(); l++) (l + 5 >= m && l <= m + 5 ? in : out) += (double)h_[l] * h_[l];
        return out < 0.03 * in;
    }
    const std::vector<float>& response() const { return h_; }

    // One field. x: kHead + kFieldSyms + kTail unequalised symbols (index kHead = the first symbol of the field sync); fs / fsNext: the levels of this
    // and the next field sync (the first 728 symbols are used); prev: the kHead symbol levels before the field, or null when they are not known.
    // Fills lv (soft levels) and a (decided levels), both kFieldSyms.
    void run(const float* x, const float* fs, const float* fsNext, const float* prev, std::vector<float>& lv, std::vector<float>& a) {
        load(x, fs, fsNext, prev);
        if (!valid_) { acquire(); hEnd_ = h_; }
        feedbackPass();
        lv.assign(y_.begin() + kHead, y_.begin() + kHead + kFieldSyms);
        a.assign(a_.begin() + kHead, a_.begin() + kHead + kFieldSyms);
    }
    // Another decision feedback pass over the same field, with the response measured from the decisions of the last one.
    void again(std::vector<float>& lv, std::vector<float>& a) {
        refit(true);
        feedbackPass(true);
        lv.assign(y_.begin() + kHead, y_.begin() + kHead + kFieldSyms);
        a.assign(a_.begin() + kHead, a_.begin() + kHead + kFieldSyms);
    }
    // Every echo cancelled with the decided levels `a` (from the trellis decoder), then all paths combined. Fills lv.
    void cancelPass(const std::vector<float>& a, std::vector<float>& lv) {
        std::copy(a.begin(), a.end(), a_.begin() + kHead);
        refit();
        combine();
        lv.assign(y_.begin() + kHead, y_.begin() + kHead + kFieldSyms);
    }
    // The field is done: its end is the start of the next one. ok: the decisions were good enough to keep the response.
    void finish(bool ok) { valid_ = ok; if (ok) { tries_ = 0; h_ = hEnd_; forget(); } }

private:
    static constexpr double kPa = 21.0;                 // power of the data symbols (levels +-1 .. +-7)
    static constexpr int kLg = 13, kN = 1 << kLg;       // response measurements and echo replicas
    static constexpr int kLgF = 14, kNF = 1 << kLgF;    // feed-forward filter (its impulse response is long for strong echoes)
    static constexpr int kBlk = 8 * kSegSyms;           // symbols per block
    static constexpr int kBlocks = (kFieldSyms + kBlk - 1) / kBlk;
    static_assert(kBlk + kSpan <= kN, "a block and the response fit the transform");
    static constexpr int kTot = kHead + kFieldSyms + kTail;

    bool valid_ = false;
    std::vector<float> x_, a_, y_, e_;      // samples, symbol levels (0 where unknown), equalised, residual
    std::vector<float> h_, hEnd_;           // response, h[kPre + l]: the path l symbols after the reference
    std::vector<std::vector<float>> hb_;    // per block, after refit()
    std::vector<uint8_t> known_;
    double sigma2_ = 1, bias_ = 0, px_ = 21;   // noise, constant part, power of the samples
    // the equaliser of the response in use
    std::vector<float> Wr_, Wi_, g_;        // feed-forward filter (kNF), feedback taps g_[j]: j + 1 symbols back
    int gLen_ = 0;
    double eps_ = 0;
    std::vector<float> hDes_; double sDes_ = 0;
    std::vector<float> re_, im_, re2_, im2_, Hr_, Hi_;
    std::vector<float> Ar_[kBlocks], Ai_[kBlocks];   // spectra of the decided symbols, per block
    std::vector<float> HbR_[kBlocks], HbI_[kBlocks];   // spectra of hb_, per block, after a full refit

    static int blkLen(int b) { return std::min(kBlk, kFieldSyms - b * kBlk); }
    static int measLen(int b) { return b == kBlocks - 1 ? blkLen(b) + 728 - kPre : blkLen(b); }   // the last block also uses the next field sync

    void load(const float* x, const float* fs, const float* fsNext, const float* prev) {
        x_.assign(x, x + kTot);
        a_.assign((size_t)kTot, 0.f);
        known_.assign((size_t)kTot, 0);
        y_.assign((size_t)kTot, 0.f);
        e_.assign((size_t)kTot, 0.f);
        if (prev) { std::copy(prev, prev + kHead, a_.begin()); std::fill(known_.begin(), known_.begin() + kHead, 1); }
        for (int i = 0; i < 728; i++) {
            a_[(size_t)kHead + i] = fs[i]; known_[(size_t)kHead + i] = 1;
            a_[(size_t)kHead + kFieldSyms + i] = fsNext[i]; known_[(size_t)kHead + kFieldSyms + i] = 1;
        }
        static const float sy[4] = {5, -5, -5, 5};
        for (int s = 1; s <= kFieldSegs; s++) for (int j = 0; j < 4; j++) { a_[(size_t)kHead + (size_t)s * kSegSyms + j] = sy[j]; known_[(size_t)kHead + (size_t)s * kSegSyms + j] = 1; }
        double p = 0; for (int i = kHead; i < kHead + kFieldSyms; i += 3) p += (double)x_[i] * x_[i];
        px_ = std::max(1e-3, 3.0 * p / kFieldSyms);
        re_.resize(kNF); im_.resize(kNF); re2_.resize(kNF); im2_.resize(kNF); Hr_.resize(kN); Hi_.resize(kN);
    }

    void spectrumH(const std::vector<float>& h) {   // the tap l at index l + kPre
        std::fill(Hr_.begin(), Hr_.end(), 0.f); std::fill(Hi_.begin(), Hi_.end(), 0.f);
        std::copy(h.begin(), h.end(), Hr_.begin());
        fftSplit(Hr_.data(), Hi_.data(), kLg, false);
    }
    void spectrumA(int b) {   // symbols from (start of the block - kPost)
        Ar_[b].assign(kN, 0.f); Ai_[b].assign(kN, 0.f);
        const size_t s = (size_t)kHead + (size_t)b * kBlk - kPost;
        const size_t n = std::min<size_t>((size_t)(measLen(b) + kSpan - 1), a_.size() - s);
        std::copy(&a_[s], &a_[s] + n, Ar_[b].begin());
        fftSplit(Ar_[b].data(), Ai_[b].data(), kLg, false);
    }
    // e = x - h * a - bias over the block; returns its mean square. With H in Hr_, Hi_ and the block's spectrum in place.
    double residual(int b, int cut = 0) {
        const float *ar = Ar_[b].data(), *ai = Ai_[b].data();
        for (int k = 0; k < kN; k++) { re_[k] = ar[k] * Hr_[k] - ai[k] * Hi_[k]; im_[k] = ar[k] * Hi_[k] + ai[k] * Hr_[k]; }
        fftSplit(re_.data(), im_.data(), kLg, true);
        const float sc = 1.f / kN;
        const size_t s = (size_t)kHead + (size_t)b * kBlk;
        // the replica of sample s + n: sum_l h[l] a[s + n - l] is at index n + kPost + kPre
        const int n = measLen(b) - cut;
        for (int i = n; i < n + cut; i++) e_[s + i] = 0;
        double p = 0;
        for (int i = 0; i < n; i++) { const float v = x_[s + i] - (float)bias_ - re_[(size_t)(i + kSpan - 1)] * sc; e_[s + i] = v; p += (double)v * v; }
        return p / n;
    }
    // the response error seen in the residual of block b: d[l] = sum e[n] a[n - l] / (energy of a)
    void gradient(int b, std::vector<float>& d) {
        const size_t s = (size_t)kHead + (size_t)b * kBlk;
        const int n = measLen(b);
        std::fill(re_.begin(), re_.begin() + kN, 0.f); std::fill(im_.begin(), im_.begin() + kN, 0.f);
        double pa = 0;
        for (int i = 0; i < n; i++) { re_[(size_t)(i + kSpan - 1)] = e_[s + i]; pa += (double)a_[s + i] * a_[s + i]; }
        fftSplit(re_.data(), im_.data(), kLg, false);
        const float *ar = Ar_[b].data(), *ai = Ai_[b].data();
        for (int k = 0; k < kN; k++) { const float r = re_[k] * ar[k] + im_[k] * ai[k], m = im_[k] * ar[k] - re_[k] * ai[k]; re_[k] = r; im_[k] = m; }
        fftSplit(re_.data(), im_.data(), kLg, true);
        const float sc = (float)(1.0 / (kN * std::max(pa, 1.0)));
        d.resize(kSpan);
        for (int l = 0; l < kSpan; l++) d[l] = re_[l] * sc;
        if (n < 2 * kSpan) for (float& v : d) v *= 0.25f;   // too few samples to tell all taps apart
    }

    // One path through the matched filters, at u symbols from its centre: the in-phase part and the part of a carrier turned by 90 degrees (long, 1 / u:
    // a turned path has some twenty taps, which is why the paths are looked for as paths and not as single taps)
    static constexpr int kAtomR = 26, kAtomN = 2 * kAtomR + 1, kFrac = 16;
    static const std::vector<float>& atoms() {   // [fraction][in-phase, turned][tap]
        static const std::vector<float> t = [] {
            constexpr double pi = 3.14159265358979323846, beta = 0.1152;
            std::vector<float> v((size_t)kFrac * 2 * kAtomN);
            for (int f = 0; f < kFrac; f++)
                for (int n = -kAtomR; n <= kAtomR; n++) {
                    const double u = n - (double)f / kFrac, x = 0.5 * u, d = 1 - 4 * beta * beta * x * x;
                    const double sn = std::fabs(x) < 1e-9 ? 1.0 : std::sin(pi * x) / (pi * x);
                    const double rc = sn * (std::fabs(d) < 1e-6 ? pi / 4 : std::cos(pi * beta * x) / d);
                    v[((size_t)f * 2) * kAtomN + n + kAtomR] = (float)(rc * std::cos(0.5 * pi * u));
                    v[((size_t)f * 2 + 1) * kAtomN + n + kAtomR] = (float)(rc * std::sin(0.5 * pi * u));
                }
            return v;
        }();
        return t;
    }

    // The first response: the correlation of the field with all its known symbols shows every path; the unknown data are the noise in it. Their spectrum is
    // that of the received field, so the correlation is weighted with its inverse (a least squares fit to coloured noise: the notches of the channel,
    // where the noise is weak, are then measured best, and those decide how well the equaliser does). Fields that could not be decoded add up
    // while the channel stands still.
    std::vector<float> bSum_, RSum_; double nSum_ = 0;
    void measureKnown() {
        constexpr int lg = 18, N = 1 << lg, Sm = 12;
        static_assert(kFieldSyms + 728 - kPre <= N, "a field fits the transform");
        const int n0 = kHead, n1 = kHead + kFieldSyms + 728 - kPre;
        double m = 0, px = 0;
        for (int i = n0; i < n1; i++) m += x_[i];
        bias_ = m / (n1 - n0);
        for (int i = n0; i < n1; i++) px += (x_[i] - bias_) * (x_[i] - bias_);
        px_ = std::max(1e-6, px / (n1 - n0));
        std::vector<float> re(N, 0.f), im(N, 0.f);     // the samples and the known symbols as real and imaginary part of one transform
        for (int i = n0; i < n1; i++) { re[(size_t)(i - n0)] = x_[i] - (float)bias_; if (known_[i]) im[(size_t)(i - n0)] = a_[i]; }
        fftSplit(re.data(), im.data(), lg, false);
        std::vector<double> cum(N + 2 * Sm + 2, 0.0);
        auto X = [&](int k, float& xr, float& xi, float& kr, float& ki) {
            const int c = (N - k) & (N - 1);
            xr = 0.5f * (re[k] + re[c]); xi = 0.5f * (im[k] - im[c]); kr = 0.5f * (im[k] + im[c]); ki = 0.5f * (re[c] - re[k]);
        };
        double tot = 0;
        for (int k = 0; k < N + 2 * Sm + 1; k++) { float a, b, c, d; X((k - Sm) & (N - 1), a, b, c, d); const double p = (double)a * a + (double)b * b; cum[(size_t)k + 1] = cum[(size_t)k] + p; if (k < N) tot += p; }
        const double fl = 1e-3 * tot / N;
        std::vector<float> br(N), bi(N), rr(N), ri(N, 0.f);
        for (int k = 0; k < N; k++) {
            float xr, xi, kr, ki; X(k, xr, xi, kr, ki);
            const float w = (float)(1.0 / ((cum[(size_t)k + 2 * Sm + 1] - cum[(size_t)k]) / (2 * Sm + 1) + fl));
            br[k] = (xr * kr + xi * ki) * w; bi[k] = (xi * kr - xr * ki) * w;
            rr[k] = (kr * kr + ki * ki) * w;
        }
        fftSplit(br.data(), bi.data(), lg, true); fftSplit(rr.data(), ri.data(), lg, true);
        std::vector<float> b(kSpan), rk(rr.begin(), rr.begin() + kSpan);
        for (int l = 0; l < kSpan; l++) b[l] = br[(size_t)((l - kPre) & (N - 1))];
        for (int k = 0; k < N; k++) { float xr, xi, kr, ki; X(k, xr, xi, kr, ki); rr[k] = xr * xr + xi * xi; ri[k] = 0.f; }
        fftSplit(rr.data(), ri.data(), lg, true);
        acf_.resize(kSpan);
        for (int l = 0; l < kSpan; l++) acf_[l] = (float)(rr[l] / ((double)N * (n1 - n0 - l)));
        double xy = 0, xx = 0, yy = 0;
        if (nSum_ > 0) for (int l = 0; l < kSpan; l++) { xy += (double)b[l] * bSum_[l]; xx += (double)b[l] * b[l]; yy += (double)bSum_[l] * bSum_[l]; }
        const float keep = xy > 0 && xy > 0.6 * std::sqrt(xx * yy) ? 0.75f : 0.f;
        if (keep == 0.f) { bSum_.assign(kSpan, 0.f); RSum_.assign(kSpan, 0.f); }
        for (int l = 0; l < kSpan; l++) { bSum_[l] = keep * bSum_[l] + b[l]; RSum_[l] = keep * RSum_[l] + rk[l]; }
        nSum_ = keep * nSum_ + 1;
    }
    // The strongest path is taken out of the measurement again and again (its delay to a sixteenth of a symbol), all strengths and phases being solved
    // together after each, until nothing stands out.
    // Every second try asks for 2.5 times the evidence: weak paths matter when there are many, but with a few strong ones the noise passes for dozens
    // of paths that are not there, and the equaliser never opens.
    int tries_ = 0;
    void acquire() {
        const bool few = tries_++ & 1;
        const double need = few ? 1 / 2.5 : 1.0;
        measureKnown();
        const std::vector<float>&b = bSum_, &R = RSum_;
        const std::vector<float>& at = atoms();
        std::vector<double> sol;
        std::vector<float> h(kSpan, 0.f), rho(b);
        double inv[kFrac][3];                                   // inverse of the 2 x 2 matrix of a path's two parts
        for (int f = 0; f < kFrac; f++) {
            double n[3] = {0, 0, 0};
            const float *A = &at[((size_t)f * 2) * kAtomN], *B = A + kAtomN;
            for (int i = 0; i < kAtomN; i++) for (int j = 0; j < kAtomN; j++) { const double r = R[std::abs(i - j)]; n[0] += r * A[i] * A[j]; n[1] += r * A[i] * B[j]; n[2] += r * B[i] * B[j]; }
            const double d = std::max(1e-9, n[0] * n[2] - n[1] * n[1]);
            inv[f][0] = n[2] / d; inv[f][1] = -n[1] / d; inv[f][2] = n[0] / d;
        }
        // how much a path at l + f / 16 explains of what is left, in units of the noise (chi square with two degrees of freedom without a path)
        auto score = [&](int l, int f) {
            double q[2] = {0, 0};
            const int lo = std::max(0, kAtomR - l), hi = std::min(kAtomN, kSpan + kAtomR - l);
            for (int c = 0; c < 2; c++) { const float *A = &at[((size_t)f * 2 + c) * kAtomN], *r = rho.data() + (l - kAtomR); float s = 0; for (int j = lo; j < hi; j++) s += A[j] * r[j]; q[c] = s; }
            return q[0] * q[0] * inv[f][0] + 2 * q[0] * q[1] * inv[f][1] + q[1] * q[1] * inv[f][2];
        };
        std::vector<Atom> on;
        std::vector<std::vector<float>> col, Rcol;              // two per path: its taps, and those through R
        auto place = [&](size_t i, Atom w) {
            on[i] = w;
            for (int c = 0; c < 2; c++) {
                std::vector<float>&v = col[2 * i + c], &y = Rcol[2 * i + c];
                v.assign(kSpan, 0.f); y.assign(kSpan, 0.f);
                const float* A = &at[((size_t)w.f * 2 + c) * kAtomN];
                for (int j = 0; j < kAtomN; j++) {
                    const int t = w.l + j - kAtomR;
                    if (t < 0 || t >= kSpan) continue;
                    v[t] = A[j];
                    for (int l = 0; l < t; l++) y[l] += A[j] * R[t - l];
                    for (int l = t; l < kSpan; l++) y[l] += A[j] * R[l - t];
                }
            }
        };
        // least squares over all paths (but `skip`): the response h and what is left of the measurement in rho
        auto solve = [&](int skip) {
            std::vector<int> ix;
            for (int i = 0; i < (int)col.size(); i++) if (i / 2 != skip) ix.push_back(i);
            const int n = (int)ix.size();
            std::vector<double> M((size_t)n * n);
            sol.assign(n, 0.0);
            for (int i = 0; i < n; i++) {
                const int ci = on[(size_t)ix[i] / 2].l - kAtomR;
                const float* v = col[(size_t)ix[i]].data();
                const int lo = std::max(0, ci), hi = std::min(kSpan, ci + kAtomN);
                for (int j = 0; j <= i; j++) { const float* r = Rcol[(size_t)ix[j]].data(); float q = 0; for (int l = lo; l < hi; l++) q += v[l] * r[l]; M[(size_t)i * n + j] = q; }
                M[(size_t)i * n + i] *= 1.002;
                for (int l = lo; l < hi; l++) sol[i] += (double)v[l] * b[l];
            }
            if (!cholesky(M, sol, n)) return false;
            std::fill(h.begin(), h.end(), 0.f);
            rho = b;
            for (int i = 0; i < n; i++) { const float q = (float)sol[i], *v = col[(size_t)ix[i]].data(), *r = Rcol[(size_t)ix[i]].data(); for (int l = 0; l < kSpan; l++) { h[l] += q * v[l]; rho[l] -= q * r[l]; } }
            return true;
        };
        int lo = kSpan, hi = 0;   // where paths have been found
        auto add = [&]() {
            while (on.size() < 40) {
                // among the paths found a further one is likelier than far from all of them: less evidence is asked for there
                const double in = on.empty() ? 18.0 : std::min(18.0, 2.0 + 2.0 * std::log((double)(hi - lo) / on.size()));
                double bs = 0; Atom w{-1, 0};
                for (int l = 0; l < kSpan; l++) for (int f = 0; f < kFrac; f += 4) { const double q = need * score(l, f) - (l >= lo && l < hi ? in : 18.0); if (q > bs) { bs = q; w = {l, f}; } }
                if (w.l < 0) return;
                lo = std::min(lo, w.l - 8); hi = std::max(hi, w.l + 9);
                on.push_back(w); col.resize(2 * on.size()); Rcol.resize(2 * on.size());
                place(on.size() - 1, bestNear(w, 3, score));
                if (!solve(-1)) { on.pop_back(); col.resize(2 * on.size()); Rcol.resize(2 * on.size()); solve(-1); return; }
            }
        };
        add();
        // paths close together were found as one between them: every path is looked for again with all others taken out
        for (int round = 0; round < 1 && on.size() > 1; round++) {
            for (size_t i = 0; i < on.size(); i++) if (solve((int)i)) place(i, bestNear(on[i], 14, score));
            if (!solve(-1)) break;
            add();
        }
        fitLo_ = std::max(0, lo - 24); fitHi_ = std::min(kSpan, hi + 24);
        fitOn_.assign(kSpan, 1);
        if (few) {   // only the taps around the strong paths: the others hold nothing but noise, and with two equal paths that noise is what keeps the equaliser shut
            std::vector<double> am(on.size()); double top = 0;
            for (size_t i = 0; i < on.size(); i++) top = std::max(top, am[i] = std::hypot(sol[2 * i], sol[2 * i + 1]));
            std::fill(fitOn_.begin(), fitOn_.end(), (uint8_t)0);
            for (size_t i = 0; i < on.size(); i++) if (am[i] >= 0.1 * top) for (int l = std::max(fitLo_, on[i].l - kFewR); l <= std::min(fitHi_ - 1, on[i].l + kFewR); l++) fitOn_[l] = 1;
            for (int l = 0; l < kSpan; l++) if (!fitOn_[l]) h[l] = 0;
        }
        // and on from there, a little towards the measurement and back onto the spectrum
        spectrumFit(h);
        for (int i = 0; i < 15; i++) {
            std::vector<float> q(b);
            for (int m = fitLo_; m < fitHi_; m++) { const float w = h[m]; for (int l = fitLo_; l < fitHi_; l++) q[l] -= w * R[std::abs(l - m)]; }
            for (int l = fitLo_; l < fitHi_; l++) if (fitOn_[l]) h[l] += 0.3f * q[l] / R[0];
            spectrumFit(h, 4);
        }
        h_ = h;
        double eh = 0; for (float v : h) eh += (double)v * v;
        sigma2_ = std::max(0.02 * px_, px_ - kPa * eh);
    }
    // The response's power spectrum is known far better than the response: it is that of the received field, 260 000 unknown symbols included, without
    // the noise. The response is brought to it in turns: the spectrum gets the measured magnitudes and keeps its phases, the taps stay where paths are.
    std::vector<float> acf_;     // autocorrelation of the field, lags 0 .. kSpan - 1
    int fitLo_ = 0, fitHi_ = kSpan;   // where the paths are
    std::vector<uint8_t> fitOn_;      // and the taps among them that are used
    static constexpr int kFewR = 16;  // taps kept on both sides of a path when there are few
    void spectrumFit(std::vector<float>& h, int turns = 20) {
        std::vector<float> re(kN, 0.f), im(kN, 0.f), mag(kN);
        for (int d = 0; d < kSpan; d++) { re[d] = acf_[d]; if (d) re[(size_t)(kN - d)] = acf_[d]; }
        fftSplit(re.data(), im.data(), kLg, false);
        std::vector<float> sm(re);
        std::nth_element(sm.begin(), sm.begin() + kN / 200, sm.end());
        double eh = 0; for (float v : h) eh += (double)v * v;
        const double s2 = std::max(0.0, std::min((double)sm[kN / 200], px_ - kPa * eh));
        for (int k = 0; k < kN; k++) mag[k] = (float)std::sqrt(std::max(0.0, (re[k] - s2) / kPa));
        for (int i = 0; i < turns; i++) {
            std::fill(re.begin(), re.end(), 0.f); std::fill(im.begin(), im.end(), 0.f);
            std::copy(h.begin(), h.end(), re.begin());
            fftSplit(re.data(), im.data(), kLg, false);
            for (int k = 0; k < kN; k++) { const float m = std::sqrt(re[k] * re[k] + im[k] * im[k]), g = mag[k] / std::max(m, 1e-6f); re[k] *= g; im[k] *= g; }
            fftSplit(re.data(), im.data(), kLg, true);
            std::fill(h.begin(), h.end(), 0.f);
            for (int l = fitLo_; l < fitHi_; l++) if (fitOn_[l]) h[l] = re[l] / kN;
        }
    }
    struct Atom { int l, f; };   // a path's place: tap l + f / 16
    // the best place within r sixteenths of a symbol
    template <class S> static Atom bestNear(Atom w0, int r, const S& score) {
        double bs = -1; Atom w = w0;
        for (int j = -r; j <= r; j++) { int q = w0.l * kFrac + w0.f + j; const int l = q >> 4, f = q & 15; if (q < 0 || l >= kSpan) continue; const double s = score(l, f); if (s > bs) { bs = s; w = {l, f}; } }
        return w;
    }
    static bool cholesky(std::vector<double>& A, std::vector<double>& b, int n) {
        for (int j = 0; j < n; j++) {
            double d = A[(size_t)j * n + j];
            for (int k = 0; k < j; k++) d -= A[(size_t)j * n + k] * A[(size_t)j * n + k];
            if (!(d > 1e-9)) return false;
            d = std::sqrt(d); A[(size_t)j * n + j] = d;
            for (int i = j + 1; i < n; i++) { double s = A[(size_t)i * n + j]; for (int k = 0; k < j; k++) s -= A[(size_t)i * n + k] * A[(size_t)j * n + k]; A[(size_t)i * n + j] = s / d; }
        }
        for (int i = 0; i < n; i++) { double s = b[i]; for (int k = 0; k < i; k++) s -= A[(size_t)i * n + k] * b[k]; b[i] = s / A[(size_t)i * n + i]; }
        for (int i = n - 1; i >= 0; i--) { double s = b[i]; for (int k = i + 1; k < n; k++) s -= A[(size_t)k * n + i] * b[k]; b[i] = s / A[(size_t)i * n + i]; }
        return true;
    }

    // The equaliser for the response h and the noise s2 (see the top)
    void design(const std::vector<float>& h, double s2) {
        hDes_ = h; sDes_ = s2;
        std::vector<float> hr(kNF, 0.f), hi(kNF, 0.f), cr(kNF), ci(kNF, 0.f);
        for (int l = 0; l < kSpan; l++) hr[(size_t)((l - kPre) & (kNF - 1))] = h[l];
        fftSplit(hr.data(), hi.data(), kLgF, false);
        for (int k = 0; k <= kNF / 2; k++) { const float v = std::log((float)(kPa * (hr[k] * hr[k] + hi[k] * hi[k]) + s2)); cr[k] = v; cr[(size_t)((kNF - k) & (kNF - 1))] = v; }
        fftSplit(cr.data(), ci.data(), kLgF, true);
        const float sc = 1.f / kNF;
        const double G0 = std::exp((double)cr[0] * sc);
        std::vector<float> lr(kNF, 0.f), li(kNF, 0.f);
        for (int k = 1; k < kNF / 2; k++) lr[k] = cr[k] * sc;
        fftSplit(lr.data(), li.data(), kLgF, false);
        Wr_.resize(kNF); Wi_.resize(kNF);
        std::vector<float> gr(kNF), gi(kNF);
        const float wsc = (float)(kPa / G0);
        for (int k = 0; k <= kNF / 2; k++) {
            const float m = std::exp(lr[k]), c = std::cos(li[k]), s = std::sin(li[k]);
            gr[k] = m * c; gi[k] = m * s;
            // W = Pa H* / (G0 G*):  H* / G* = conj(H / G)
            const float im = 1.f / m, qr = im * c, qi = -im * s;      // 1 / G
            const float vr = hr[k] * qr - hi[k] * qi, vi = hr[k] * qi + hi[k] * qr;
            Wr_[k] = wsc * vr; Wi_[k] = -wsc * vi;
            if (k && k < kNF / 2) { gr[kNF - k] = gr[k]; gi[kNF - k] = -gi[k]; Wr_[kNF - k] = Wr_[k]; Wi_[kNF - k] = -Wi_[k]; }
        }
        fftSplit(gr.data(), gi.data(), kLgF, true);
        eps_ = std::min(0.9, s2 / G0);
        gLen_ = 0;
        g_.assign(kSpan, 0.f);
        for (int j = 1; j < kSpan; j++) { g_[j - 1] = gr[j] * sc; if (std::fabs(g_[j - 1]) > 0.004f) gLen_ = j; }
        gLen_ = (gLen_ + 3) & ~3;
    }

    // ---- the trellis decoder inside the feedback loop: twelve encoders in turn, one symbol each
    static constexpr int kDepth = 16;    // how many of its own symbols back an encoder's survivor corrects the feedback
    struct Survivor {
        float pm[8];
        uint8_t odd[kDepth], up[kDepth];   // the ways taken: bit q of odd: into state q; up: which of the two even and of the two odd states
        uint8_t top[kDepth];             // the best state after each of them, as last traced
        int at[kDepth];                  // where those symbols are
        int t;
    };
    static constexpr float kLevA[8] = {-7, -3, -5, -1, 1, 5, 3, 7}, kLevB[8] = {-3, -7, -1, -5, 5, 1, 7, 3};   // the levels on the ways into state q
    static const std::vector<int8_t>& encoderOf() {   // the encoder of every symbol of a twelve segment block, -1: segment sync
        static const std::vector<int8_t> v = [] { std::vector<int8_t> t(12 * kSegSyms, -1); const TrellisMap& m = trellisMap(); for (int e = 0; e < kNumEnc; e++) for (int k = 0; k < 828; k++) t[(size_t)m.symPos[e][k]] = (int8_t)e; return t; }();
        return v;
    }

    static float dot64(const float* a, const float* b) {
#if defined(__GNUC__)
        typedef float v4 __attribute__((vector_size(16)));
        v4 s[4] = {};
        for (int j = 0; j < 64; j += 16) for (int u = 0; u < 4; u++) { v4 x, y; std::memcpy(&x, a + j + 4 * u, 16); std::memcpy(&y, b + j + 4 * u, 16); s[u] += x * y; }
        const v4 t = (s[0] + s[1]) + (s[2] + s[3]);
        return (t[0] + t[1]) + (t[2] + t[3]);
#else
        float s[8] = {};
        for (int j = 0; j < 64; j += 8) for (int u = 0; u < 8; u++) s[u] += a[j + u] * b[j + u];
        return ((s[0] + s[1]) + (s[2] + s[3])) + ((s[4] + s[5]) + (s[6] + s[7]));
#endif
    }
    // One symbol y into an encoder's survivors: the new path metrics, odd (bit q: state q is entered from an odd state) and up (bit j: the second of
    // the two states 4 apart was the better one). The four ways into state q come from the states 2 j + (q / 2) % 2, with the symbols kLevA[q]
    // (j even) or kLevB[q] (j odd): the better even and the better odd one are found first.
    static void trellisStep(const float* pm, float y, float* nm, unsigned& odd, unsigned& up) {
#if defined(__GNUC__)
        typedef float v4 __attribute__((vector_size(16)));
        typedef int32_t i4 __attribute__((vector_size(16)));
        v4 lo, hi;
        std::memcpy(&lo, pm, 16); std::memcpy(&hi, pm + 4, 16);
        const i4 u = (hi < lo) & i4{1, 2, 4, 8};
        const v4 m = hi < lo ? hi : lo;
        const v4 E = {m[0], m[0], m[1], m[1]}, O = {m[2], m[2], m[3], m[3]}, top = {60.f, 60.f, 60.f, 60.f};
        i4 w = {0, 0, 0, 0};
        for (int h = 0; h < 2; h++) {
            v4 la, lb;
            std::memcpy(&la, kLevA + 4 * h, 16); std::memcpy(&lb, kLevB + 4 * h, 16);
            v4 za = y - la, zb = y - lb;
            za *= za; zb *= zb;
            const v4 ma = E + (top < za ? top : za), mb = O + (top < zb ? top : zb);
            const v4 n = mb < ma ? mb : ma;
            w |= (mb < ma) & (h ? i4{16, 32, 64, 128} : i4{1, 2, 4, 8});
            std::memcpy(nm + 4 * h, &n, 16);
        }
        odd = (unsigned)(w[0] + w[1] + w[2] + w[3]);
        up = (unsigned)(u[0] + u[1] + u[2] + u[3]);
#else
        const int e0 = pm[4] < pm[0], e1 = pm[5] < pm[1], o0 = pm[6] < pm[2], o1 = pm[7] < pm[3];
        const float ev[2] = {e0 ? pm[4] : pm[0], e1 ? pm[5] : pm[1]}, od[2] = {o0 ? pm[6] : pm[2], o1 ? pm[7] : pm[3]};
        odd = 0;
        up = (unsigned)(e0 | e1 << 1 | o0 << 2 | o1 << 3);
        for (int q = 0; q < 8; q++) {
            const float za = y - kLevA[q], zb = y - kLevB[q], ma = ev[q >> 1 & 1] + std::min(za * za, 60.f), mb = od[q >> 1 & 1] + std::min(zb * zb, 60.f);
            odd |= (unsigned)(mb < ma) << q; nm[q] = std::min(ma, mb);
        }
#endif
    }
    static float slice(float y) { return std::max(-7.f, std::min(7.f, 2.f * std::floor(y * 0.5f) + 1.f)); }

    void feedbackPass(bool refitted = false) {
        const std::vector<int8_t>& enc = encoderOf();
        Survivor sv[kNumEnc];
        for (auto& s : sv) { std::fill(s.pm, s.pm + 8, 0.f); s.t = 0; std::fill(s.at, s.at + kDepth, -1); }
        // the samples after the field: only what the field's own symbols put there (the next field sync is known), so that the filter runs out on zeros
        std::vector<float> xs(x_);
        for (auto& v : xs) v -= (float)bias_;
        {
            const int f1 = kHead + kFieldSyms;
            const std::vector<float>& h = refitted ? hb_.back() : h_;
            // what they put into the samples from kPre before the end of the field to kPost after it, as one correlation
            constexpr int kEdge = kPre + kPost, kKnown = 728;
            const std::vector<float> th(h.rbegin(), h.rend());
            std::vector<float> aw((size_t)kEdge + kSpan - 1, 0.f), s(kEdge);
            std::copy(&a_[(size_t)f1], &a_[(size_t)f1] + kKnown, aw.begin() + kEdge);   // aw[0] is the symbol f1 - kEdge
            convCorr(aw.data(), th.data(), s.data(), 1, kEdge, kSpan);
            for (int i = 0; i < kEdge; i++) xs[(size_t)(f1 - kPre + i)] -= s[(size_t)i];
            for (int i = f1 + kPost; i < kTot; i++) xs[(size_t)i] = 0;
        }
        std::vector<float> h = refitted ? hb_[0] : h_;
        std::vector<float> d, v(kSpan, 0.f), wr(kNF), wi(kNF), rev;
        std::vector<float> ff(kBlk);
        for (int b = 0; b < kBlocks; b++) {
            if (refitted) h = hb_[b];
            double dh = 0;
            if (!hDes_.empty()) for (int l = 0; l < kSpan; l++) dh += (double)(h[l] - hDes_[l]) * (h[l] - hDes_[l]);
            if (hDes_.empty() || dh * kPa > 0.05 * sigma2_ || std::fabs(sigma2_ / sDes_ - 1) > 0.3) design(h, sigma2_);
            const int n = blkLen(b), s0 = kHead + b * kBlk;
            // feed-forward: the filter reaches kPre back and as far as possible forward
            for (int i = 0; i < kNF; i++) { const int q = s0 - kPre + i; wr[i] = q < kTot ? xs[q] : 0.f; }
            std::fill(wi.begin(), wi.end(), 0.f);
            fftSplit(wr.data(), wi.data(), kLgF, false);
            for (int k = 0; k < kNF; k++) { const float r = wr[k] * Wr_[k] - wi[k] * Wi_[k], m = wr[k] * Wi_[k] + wi[k] * Wr_[k]; wr[k] = r; wi[k] = m; }
            fftSplit(wr.data(), wi.data(), kLgF, true);
            const float unb = (float)(1.0 / (1.0 - eps_)), sc = unb / kNF;
            for (int i = 0; i < n; i++) ff[i] = wr[(size_t)(kPre + i)] * sc;
            // feedback taps, oldest first; those from kNear on are applied kNear symbols at a time
            constexpr int kNear = 64;
            const int nFar = std::max(0, gLen_ - kNear);
            rev.assign((size_t)std::max(gLen_, kNear), 0.f);
            const int gl = (int)rev.size();
            for (int j = 0; j < gl; j++) rev[(size_t)(gl - 1 - j)] = (j < gLen_ ? g_[j] : 0.f) * unb;
            const float* nearT = &rev[(size_t)(gl - kNear)];
            float fb[kNear];
            static_assert(kNear == 64, "dot64");
            for (int i = 0; i < n; i++) {
                const int p = s0 + i;
                if (i % kNear == 0) {
                    // outputs p .. p + 63 from the symbols 65 and more back: symbols p + m - gl .. p + m - 65
                    if (nFar > 0) convCorr(&a_[(size_t)(p - gl)], rev.data(), fb, 1, kNear, nFar); else std::fill(fb, fb + kNear, 0.f);
                }
                const float s = fb[i % kNear] + dot64(&a_[(size_t)(p - kNear)], nearT);
                const float y = ff[i] - s;
                y_[p] = y;
                const int fi = b * kBlk + i;
                if (known_[p]) continue;
                if (fi < kSegSyms) { a_[p] = slice(y); continue; }
                const int e = enc[(size_t)((fi - kSegSyms) % (12 * kSegSyms))];
                Survivor& v = sv[e];
                const int t = v.t;
                float nm[8];
                unsigned w, up;
                trellisStep(v.pm, y, nm, w, up);
                const int b0 = nm[1] < nm[0], b1 = 2 + (nm[3] < nm[2]), b2 = 4 + (nm[5] < nm[4]), b3 = 6 + (nm[7] < nm[6]);
                const int c0 = nm[b1] < nm[b0] ? b1 : b0, c1 = nm[b3] < nm[b2] ? b3 : b2, best = nm[c1] < nm[c0] ? c1 : c0;
                const float mn = nm[best];
                for (int q = 0; q < 8; q++) v.pm[q] = nm[q] - mn;
                v.odd[t] = (uint8_t)w;
                v.up[t] = (uint8_t)up;
                v.at[t] = p;
                v.top[t] = 255;
                v.t = (t + 1) % kDepth;
                // the best survivor, back to where it joins the one traced before
                int st = best, tt = t;
                for (int j = 0; j < kDepth && v.at[tt] >= 0 && v.top[tt] != st; j++) {
                    v.top[tt] = (uint8_t)st;
                    const int o = v.odd[tt] >> st & 1, h = st >> 1 & 1;
                    a_[(size_t)v.at[tt]] = o ? kLevB[st] : kLevA[st];
                    st = (v.up[tt] >> (2 * o + h) & 1) * 4 + 2 * o + h; tt = (tt + kDepth - 1) % kDepth;
                }
            }
            // follow the response with this block's decisions
            spectrumA(b);
            spectrumH(h);
            // (without the last samples, where an earlier path already brings symbols that are not decided yet)
            int early = 0;
            if (!refitted && b < kBlocks - 1) { float hm = 0; for (float w : h) hm = std::max(hm, std::fabs(w)); while (early < kPre && std::fabs(h[early]) < 0.02f * hm) early++; early = kPre - early; }
            const double pe = residual(b, early);
            pe_[b] = pe;
            if (!refitted) {
                gradient(b, d);
                const double nv = pe / (kPa * measLen(b));     // spread of a tap's measurement without a change
                // a moving echo: every tap goes on at the pace it had
                for (int l = 0; l < kSpan; l++) {
                    if (d[l] * d[l] > 12.0 * nv) { v[l] += 0.2f * d[l]; h[l] += 0.8f * d[l]; }
                    else v[l] *= 0.8f;
                    h[l] += v[l];
                }
                sigma2_ += 0.15 * (std::min({pe, 4.0 * sigma2_, px_}) - sigma2_);
                double me = 0; const int m = measLen(b); for (int i = 0; i < m; i++) me += e_[(size_t)(s0 + i)];
                bias_ += 0.3 * me / m;
            }
        }
        hEnd_ = h;
    }
    double pe_[kBlocks] = {};

    // The response in every block from the decided symbols: measured per block around the last one, then smoothed over the field with as many cosine
    // terms per tap as stand out of the noise (one for a standing echo, more for a moving one).
    void refit(bool rough = false) {
        std::vector<std::vector<float>> d(kBlocks);
        std::vector<float> ref = hEnd_;
        spectrumH(ref);
        double nv = 0;
        for (int b = 0; b < kBlocks; b++) { spectrumA(b); pe_[b] = residual(b); }
        for (int b = 0; b < kBlocks; b++) { gradient(b, d[b]); nv += pe_[b] / (kPa * measLen(b)); }
        nv /= kBlocks;
        constexpr int K = 10;
        static const std::vector<float> C = [] { std::vector<float> c((size_t)K * kBlocks); for (int k = 0; k < K; k++) for (int b = 0; b < kBlocks; b++) c[(size_t)k * kBlocks + b] = (float)(std::sqrt((k ? 2.0 : 1.0) / kBlocks) * std::cos(3.14159265358979 * k * (b + 0.5) / kBlocks)); return c; }();
        hb_.assign(kBlocks, ref);
        for (int l = 0; l < kSpan; l++)
            for (int k = 0; k < (rough ? 1 : K); k++) {
                float c = 0;
                for (int b = 0; b < kBlocks; b++) c += C[(size_t)k * kBlocks + b] * d[b][l];
                if (c * c < 10.0 * nv) continue;
                for (int b = 0; b < kBlocks; b++) hb_[b][l] += c * C[(size_t)k * kBlocks + b];
            }
        double me = 0; long nm = 0;
        // (a rough fit has one cosine term, the constant: the response, and so its spectrum, is the same in every block)
        for (int b = 0; b < kBlocks; b++) { if (!rough || b == 0) spectrumH(hb_[b]); if (!rough) { HbR_[b] = Hr_; HbI_[b] = Hi_; } pe_[b] = residual(b); const int m = measLen(b); for (int i = 0; i < m; i++) me += e_[(size_t)(kHead + b * kBlk + i)]; nm += m; }
        bias_ += me / nm;
        std::vector<double> s(pe_, pe_ + kBlocks);
        std::nth_element(s.begin(), s.begin() + kBlocks / 5, s.end());
        sigma2_ = std::min(px_, std::max(1e-3, s[kBlocks / 5]));
        hEnd_ = hb_.back();
    }

    // y = a + (W * e) / mu with W = H* / (v |H|^2 + N): v is the power of the decision errors that is still in the block
    void combine() {
        for (int b = 0; b < kBlocks; b++) {
            const std::vector<float>& h = hb_[b];
            double eh = 0; for (float w : h) eh += (double)w * w;
            const double v = std::max(0.0, pe_[b] - sigma2_) / std::max(eh, 1e-9) + 0.02 * sigma2_ / std::max(eh, 1e-9);
            const float *hr = HbR_[b].data(), *hi = HbI_[b].data();   // its spectrum, from the full refit just before
            const int s0 = kHead + b * kBlk, n = blkLen(b);
            // residual samples s0 - kPre .. s0 + n + kPost
            for (int i = 0; i < kN; i++) { const int q = s0 - kPre + i; re_[i] = (i < n + kSpan && q >= kHead && q < kHead + kFieldSyms + 728 - kPre) ? e_[q] : 0.f; }
            std::fill(im_.begin(), im_.begin() + kN, 0.f);
            fftSplit(re_.data(), im_.data(), kLg, false);
            double mu = 0;
            for (int k = 0; k < kN; k++) {
                const float p = hr[k] * hr[k] + hi[k] * hi[k], w = (float)(1.0 / (v * p + sigma2_));
                mu += p * w;
                const float r = (re_[k] * hr[k] + im_[k] * hi[k]) * w, m = (im_[k] * hr[k] - re_[k] * hi[k]) * w;
                re_[k] = r; im_[k] = m;
            }
            mu /= kN;
            fftSplit(re_.data(), im_.data(), kLg, true);
            const float sc = (float)(1.0 / (mu * kN));
            // tap l sits at index l + kPre: symbol s0 + i collects e[s0 + i + l], which is at index kPre + i + l of the input
            for (int i = 0; i < n; i++) y_[(size_t)(s0 + i)] = a_[(size_t)(s0 + i)] + re_[i] * sc;
        }
    }
};

} // namespace atsc
} // namespace dect2
