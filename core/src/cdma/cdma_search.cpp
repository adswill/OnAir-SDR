// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// cdma2000 / IS-95 pilot search and Sync Channel decoding (cdma.h). The pilots are found by a segmented FFT correlation against the
// complex pilot PN sequence (32 coherent segments of 1024 chips summed in power, carrier offset hypotheses by shifting the spectrum);
// each pilot is then tracked over the block (timing and sample clock from one correlation per PN period, the carrier from the pilot's
// phase), the Sync Channel (Walsh 32) is demodulated against the pilot, de-interleaved, Viterbi decoded and its capsules reassembled.
#include "dect2/cdma/cdma.h"
#include "dect2/dsp/chip_corr.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/rrc.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>

namespace dect2::cdma {

namespace {
constexpr int kSeg = 1024, kNSeg = kPnLen / kSeg;
constexpr int kAcqN = 2 * kPnLen;                 // the acquisition looks at two PN periods at one sample per chip
constexpr int kFftLog = 13, kFftN = 1 << kFftLog, kValid = kFftN - kSeg;   // its transforms: each gives the correlation of one segment at 7168 delays
constexpr double kBinHz = kChipRate / kFftN;      // 150 Hz
using cd = std::complex<double>;

const std::vector<cf32>& pnC() {                  // conj of the chip values, (I - jQ)
    static const std::vector<cf32> v = [] {
        std::vector<cf32> r(kPnLen);
        for (int i = 0; i < kPnLen; i++) r[(size_t)i] = cf32(pnI()[(size_t)i] ? -1.f : 1.f, pnQ()[(size_t)i] ? 1.f : -1.f);
        return r;
    }();
    return v;
}
// FFT of each zero padded segment of the reference, for the acquisition correlation
const std::vector<dsp::SplitSignal>& segRefs() {
    static const std::vector<dsp::SplitSignal> v = [] {
        std::vector<dsp::SplitSignal> r(kNSeg);
        for (int s = 0; s < kNSeg; s++) {
            std::vector<cf32> c(kFftN, cf32(0, 0));
            for (int i = 0; i < kSeg; i++) c[(size_t)i] = std::conj(pnC()[(size_t)(s * kSeg + i)]);   // chip values
            r[(size_t)s].set(c.data(), kFftN);
            fftSplit(r[(size_t)s].re.data(), r[(size_t)s].im.data(), kFftLog, false);
        }
        return r;
    }();
    return v;
}
// p = a shifted by sh bins (round the end) times conj(r)
DECT2_SIMD_BODY void shiftMulBody(const float* ar, const float* ai, int sh, const float* rr, const float* ri, float* pr, float* pi) {
    const int cut = sh >= 0 ? kFftN - sh : -sh;   // from here on the source is on the other side of the end
    const int o0 = sh >= 0 ? sh : sh + kFftN, o1 = o0 - kFftN;
    for (int part = 0; part < 2; part++) {
        const int o = part ? o1 : o0;
        for (int k = part ? cut : 0, e = part ? kFftN : cut; k < e; k++) {
            const float x = ar[k + o], y = ai[k + o];
            pr[k] = x * rr[k] + y * ri[k];
            pi[k] = y * rr[k] - x * ri[k];
        }
    }
}
DECT2_AVX2_DISPATCH(void, shiftMul, (const float* ar, const float* ai, int sh, const float* rr, const float* ri, float* pr, float* pi), (ar, ai, sh, rr, ri, pr, pi))
DECT2_SIMD_BODY void addPowerBody(const float* re, const float* im, int n, float* acc) { for (int i = 0; i < n; i++) acc[i] += re[i] * re[i] + im[i] * im[i]; }
DECT2_AVX2_DISPATCH(void, addPower, (const float* re, const float* im, int n, float* acc), (re, im, n, acc))

// The even and the odd samples of the block apart (one sample a chip in each), a carrier offset taken out
struct Halves {
    dsp::SplitSignal h[2];
    size_t n = 0;
    void set(const std::vector<cf32>& y, double w, std::vector<cf32>& tmp) {
        n = y.size();
        tmp.resize(n);
        double ph = 0;
        dsp::mixBlock(y.data(), n, tmp.data(), ph, -w);
        h[0].set(tmp.data(), n / 2, 2); h[1].set(tmp.data() + 1, n / 2, 2);
    }
    // chips of the pilot PN sequence from chip c on, m of them (a multiple of 8), against the samples k, k + 2 ...
    cf32 corr(const dsp::SplitSignal& pn, int64_t k, size_t c, int m) const {
        if (k < 0 || (size_t)k + 2 * (size_t)m > n) return cf32(0, 0);
        return dsp::correlate(h[k & 1], (size_t)(k >> 1), pn, c, m);
    }
    // the same between two samples: the correlation is linear in the signal, so its two neighbours are interpolated, not the samples
    cf32 corrAt(const dsp::SplitSignal& pn, double t, size_t c, int m) const {
        const double fl = std::floor(t);
        const float f = (float)(t - fl);
        return corr(pn, (int64_t)fl, c, m) * (1 - f) + corr(pn, (int64_t)fl + 1, c, m) * f;
    }
};
const dsp::SplitSignal& pnSplit() {   // correlate() takes the conjugate of the code: (I + jQ)
    static const dsp::SplitSignal v = [] { dsp::SplitSignal s; std::vector<cf32> c(pnC()); for (auto& z : c) z = std::conj(z); s.set(c.data(), c.size()); return s; }();
    return v;
}
// Pilot energy of one PN period, non-coherent over the segments, at the sample positions pos - 4 ... pos + 4
void periodEnergies(const Halves& y, double pos, double e[9]) {
    const auto& pn = pnSplit();
    const double fl = std::floor(pos);
    const float f = (float)(pos - fl);
    std::fill(e, e + 9, 0.0);
    for (int s = 0; s < kNSeg; s++) {
        cf32 c[10];
        for (int k = 0; k < 10; k++) c[k] = y.corr(pn, (int64_t)fl + k - 4 + 2LL * s * kSeg, (size_t)(s * kSeg), kSeg);
        for (int k = 0; k < 9; k++) e[k] += std::norm(c[k] * (1 - f) + c[k + 1] * f);
    }
}

struct Cand { int d; double m; double cfo; };
}  // namespace

std::vector<Found> search(const cf32* x, size_t n, const SearchOpts& o, double* ms) {
    const auto t0c = std::chrono::steady_clock::now();
    std::vector<Found> out;
    if (n < (size_t)(2 * kAcqN + 4096)) return out;
    // matched filter (root raised cosine 0.2, 2 samples per chip)
    const int H = 12;
    std::vector<float> h(2 * H + 1);
    double he = 0;
    for (int k = -H; k <= H; k++) { h[(size_t)(k + H)] = (float)dsp::rrc(k / 2.0, 0.2); he += h[(size_t)(k + H)] * h[(size_t)(k + H)]; }
    for (auto& v : h) v = (float)(v / std::sqrt(he * 2));
    const std::vector<cf32> y = dsp::filterBlock(x, n, h);
    double io = 0;
    for (auto& v : y) io += std::norm(v);
    io /= (double)n;
    if (io <= 0) return out;

    // ---- acquisition: one sample per chip (the even samples), two PN periods, all delays of one period
    // Segment s at the delays from 7168 b on needs the samples from 1024 (s + 7 b) on: many of the pieces serve several segments.
    constexpr int kBlocks = (kPnLen + kValid - 1) / kValid, kStep = kValid / kSeg;
    std::vector<dsp::SplitSignal> A((size_t)(kNSeg + kStep * (kBlocks - 1)));
    for (size_t q = 0; q < A.size(); q++) {
        const int from = (int)q * kSeg, m = std::clamp(kAcqN - from, 0, kFftN);
        A[q].re.assign(kFftN, 0.f); A[q].im.assign(kFftN, 0.f);
        for (int i = 0; i < m; i++) { const cf32 v = y[(size_t)(2 * (from + i))]; A[q].re[(size_t)i] = v.real(); A[q].im[(size_t)i] = v.imag(); }
        fftSplit(A[q].re.data(), A[q].im.data(), kFftLog, false);
    }
    const auto& R = segRefs();
    std::vector<float> best(kPnLen, 0.f), bestCfo(kPnLen, 0.f), acc(kPnLen), pr(kFftN), pi(kFftN);
    const int binStep = 3;   // 450 Hz
    const int nb = (int)std::ceil(o.maxCfoHz / (binStep * kBinHz));
    for (int b = -nb; b <= nb; b++) {
        const int sh = b * binStep;
        std::fill(acc.begin(), acc.end(), 0.f);
        for (int s = 0; s < kNSeg; s++)
            for (int q = 0; q < kBlocks; q++) {
                const dsp::SplitSignal &a = A[(size_t)(s + kStep * q)], &r = R[(size_t)s];
                shiftMul(a.re.data(), a.im.data(), sh, r.re.data(), r.im.data(), pr.data(), pi.data());
                fftSplit(pr.data(), pi.data(), kFftLog, true);
                addPower(pr.data(), pi.data(), std::min(kValid, kPnLen - q * kValid), &acc[(size_t)(q * kValid)]);
            }
        for (int d = 0; d < kPnLen; d++) if (acc[(size_t)d] > best[(size_t)d]) { best[(size_t)d] = acc[(size_t)d]; bestCfo[(size_t)d] = (float)(sh * kBinHz); }
    }
    std::vector<float> srt(best);
    std::nth_element(srt.begin(), srt.begin() + kPnLen / 2, srt.end());
    const double med = srt[kPnLen / 2];
    std::vector<Cand> cands;
    for (int d = 0; d < kPnLen; d++) {
        const float v = best[(size_t)d];
        if (v < o.thresh * med) continue;
        bool peak = true;
        for (int k = -4; k <= 4 && peak; k++) if (k && best[(size_t)((d + k + kPnLen) % kPnLen)] > v) peak = false;
        if (peak) cands.push_back({d, v, bestCfo[(size_t)d]});
    }
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.m > b.m; });
    if ((int)cands.size() > o.maxCells + 2) cands.resize((size_t)o.maxCells + 2);
    if (getenv("ONAIR_CDMA_DEBUG")) for (auto& c : cands) fprintf(stderr, "[cdma] cand d %d m/med %.1f cfo %.0f\n", c.d, c.m / med, c.cfo);

    const int periods = (int)((n - 4096) / (2 * kPnLen));
    Halves half;
    std::vector<cf32> tmp;
    for (const Cand& c : cands) {
        Found fd;
        double w = 2 * M_PI * c.cfo / kFs;
        half.set(y, w, tmp);
        // ---- timing over the block: one correlation per PN period
        std::vector<double> px, py, pw;
        double pos = 2.0 * c.d, per = 2.0 * kPnLen;
        // the delay found refers to the first period; earlier start is pos - per if that fits
        for (int p = 0; p < periods; p++) {
            const double pred = pos + per * p;
            if (pred + per + 8 > (double)n) break;
            double e[9];
            periodEnergies(half, pred, e);
            int bk = 0;
            for (int k = 1; k < 9; k++) if (e[k] > e[bk]) bk = k;
            double frac = 0;
            if (bk > 0 && bk < 8) { const double a = e[bk - 1], b = e[bk], cc = e[bk + 1], den = a - 2 * b + cc; if (den < 0) frac = 0.5 * (a - cc) / den; }
            px.push_back(p); py.push_back(pred + (bk - 4) + frac); pw.push_back(e[bk]);
            if (px.size() >= 2) {   // refit for the next prediction
                double sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
                for (size_t i = 0; i < px.size(); i++) { sw += pw[i]; sx += pw[i] * px[i]; sy += pw[i] * py[i]; sxx += pw[i] * px[i] * px[i]; sxy += pw[i] * px[i] * py[i]; }
                const double den = sw * sxx - sx * sx;
                if (den > 0) { per = (sw * sxy - sx * sy) / den; pos = (sy - per * sx) / sw; }
            } else pos = py[0];
        }
        if (px.size() < 4) continue;
        fd.clockPpm = (per / (2.0 * kPnLen) - 1) * 1e6;
        const double scale = per / (2.0 * kPnLen);   // samples per half chip
        // ---- despread the pilot and the Sync Channel per Walsh period (64 chips)
        const int nW = (int)px.size() * (kPnLen / 64);
        std::vector<cd> zp((size_t)nW), zs((size_t)nW);
        const auto& pn = pnSplit();
        double pyr = 0;
        for (int k = 0; k < nW; k++) {   // the sample clock's error moves the chips by 0.01 samples at most within a Walsh period
            const size_t ch = (size_t)(k * 64);
            const double t = pos + 2.0 * scale * (double)ch;
            const cd a = half.corrAt(pn, t + 31 * (scale - 1), ch % kPnLen, 32), b = half.corrAt(pn, t + 64 * scale + 31 * (scale - 1), (ch + 32) % kPnLen, 32);
            zp[(size_t)k] = a + b; zs[(size_t)k] = a - b;   // W32 of 64: + for the first 32 chips, - for the last 32
            if ((k & 15) == 0 && t >= 0) for (int ww = 0; ww < 64; ww++) {
                const double u = t + 2.0 * scale * ww;
                const size_t q = (size_t)u;
                if (q + 1 < n) pyr += std::norm(y[q] * (float)(1 - (u - (double)q)) + y[q + 1] * (float)(u - (double)q));
            }
        }
        // carrier: the pilot's phase advance over 8, then 64 Walsh periods
        for (int lag : {8, 64}) {
            cd d = 0;
            for (int k = 0; k + lag < nW; k++) d += zp[(size_t)(k + lag)] * std::conj(zp[(size_t)k]);
            const double dw = std::arg(d) / lag;   // rad per Walsh period
            for (int k = 0; k < nW; k++) { const cd rr = std::polar(1.0, -dw * k); zp[(size_t)k] *= rr; zs[(size_t)k] *= rr; }
            w += dw / (64 * 2.0 * scale);
        }
        fd.cfoHz = w * kFs / (2 * M_PI);
        // ---- Sync Channel symbols (4 Walsh periods each) against the pilot
        const int nSym = nW / 4;
        std::vector<float> soft((size_t)nSym);
        double ep = 0;
        for (int m = 0; m < nSym; m++) {
            cd pr = 0;
            for (int k = 4 * m - 6; k < 4 * m + 10; k++) if (k >= 0 && k < nW) pr += zp[(size_t)k];
            cd s = 0;
            for (int k = 4 * m; k < 4 * m + 4; k++) s += zs[(size_t)k];
            const double ap = std::abs(pr);
            soft[(size_t)m] = ap > 0 ? (float)(std::real(s * std::conj(pr)) / ap) : 0.f;
            ep += std::norm(pr) / (16.0 * 16.0 * 64.0 * 64.0 * 2.0);   // |chip|^2 = 2
        }
        ep /= std::max(1, nSym);
        const double iod = pyr / std::max(1.0, (double)((nW + 15) / 16) * 64);
        fd.ecIoDb = 10 * std::log10(std::max(1e-12, ep / std::max(1e-20, iod)));
        fd.pilotDbfs = 10 * std::log10(std::max(1e-20, ep));
        // noise scale of the soft values: the Sync Channel is weak, so normalise by the spread
        double sv = 0;
        for (float v : soft) sv += v * v;
        sv = std::sqrt(sv / std::max(1, nSym));
        // ---- de-interleave, combine the repeats, decode
        const int nFr = nSym / 128;
        std::vector<float> llr;
        llr.reserve((size_t)nFr * 64);
        for (int f = 0; f < nFr; f++) {
            float in[128];
            for (int i = 0; i < 128; i++) in[interleaveAddr(i, 7, 1)] = soft[(size_t)(f * 128 + i)];
            for (int q = 0; q < 64; q++) llr.push_back(sv > 0 ? (float)((in[2 * q] + in[2 * q + 1]) / sv) : 0.f);
        }
        const Bits bits = viterbiK9(llr);
        SyncReassembler ra;
        for (int f = 0; f < nFr; f++) {
            std::vector<Bits> pdus;
            ra.frame(&bits[(size_t)f * 32], pdus);
            for (const Bits& pdu : pdus) {
                SyncMsg m;
                if (parseSyncPdu(pdu, m)) { fd.msg = m; fd.hasMsg = true; fd.msgs++; }
            }
        }
        fd.crcFails = ra.crcFails;
        fd.frames = nFr;
        fd.delaySamples = pos;
        bool dup = false;
        for (auto& e : out) {
            const double dd = std::fabs(std::remainder(e.delaySamples - pos, 2.0 * kPnLen));
            if (dd < 8 || (fd.hasMsg && e.hasMsg && e.msg.pilotPn == fd.msg.pilotPn)) dup = true;
        }
        if (dup) continue;
        if (!fd.hasMsg && fd.ecIoDb < -24) continue;
        out.push_back(fd);
        if ((int)out.size() >= o.maxCells) break;
    }
    if (!out.empty()) {
        const double ref = out[0].delaySamples;
        for (auto& f : out) {
            double d = std::fmod(f.delaySamples - ref, 2.0 * kPnLen);
            if (d < 0) d += 2.0 * kPnLen;
            f.relOffset = (int)std::lround(d / 2.0 / kOffsetUnit) % 512;
        }
    }
    if (ms) *ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0c).count();
    return out;
}

}  // namespace dect2::cdma
