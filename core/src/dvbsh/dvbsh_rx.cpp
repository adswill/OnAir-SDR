// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-SH OFDM (SH-A) receiver, EN 302 583 V1.2.1. See dvbsh_rx.h.
#include "dect2/dvbsh/dvbsh_rx.h"
#include "dect2/dvbt/dvbt.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/ofdm/echo_window.h"
#include "dect2/t2/t2ofdm.h"
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <deque>

namespace dect2 {
namespace dvbsh {

namespace {
constexpr float kLlrScale = 4.f;   // int8 LLRs in the time de-interleaver: 1/4 steps, +-31.75
constexpr double kTwoPi = 6.283185307179586;
}

struct Receiver::Impl {
    double fs = 64e6 / 7;
    bool lowPriority = false;
    size_t maxTiBytes = (size_t)768 << 20;
    std::function<void(const uint8_t*, size_t)> cb;
    RxStatus st;

    // sample buffer: buf[0] is absolute sample base
    std::vector<cf32> buf;
    long long base = 0;

    // acquisition
    int level = 0;
    int mode = 0, guard = 0, N = 0, G = 0, S = 0, K = 0, kc = 0;
    long long pos = 0;            // absolute start of the next FFT window
    double fnorm = 0;             // carrier offset in cycles per sample (removed)
    bool intKnown = false;
    int intVotes = 0, intCand = 0;
    std::unique_ptr<Fft> fft;
    std::vector<cf32> Y, Yprev;   // carriers 0..K-1 of this and of the previous symbol
    bool havePrev = false;
    std::deque<uint8_t> tpsHist;  // differential TPS bits
    int symIdx = -1, frameIdx = 0;   // of the next symbol, once frame synchronised
    int tpsFails = 0;
    uint8_t frameBits[68];
    TpsFrame tf[4];
    bool tfOk[4] = {false, false, false, false};
    int symsSinceSync = 0;

    // channel estimate: every third carrier gets a scattered pilot every fourth symbol. The symbols wait kDelay symbols, so that their channel is
    // interpolated between the pilots before and after them; the pilots are averaged over time with a gain chosen from how fast the channel moves
    // against the noise, and between the pilots only the delays of the measured paths pass (as the ISDB-T and DVB-T receivers do).
    static constexpr int kHist = 5, kDelay = 8;
    struct Pend { std::vector<cf32> Y; int l = 0, frameIdx = 0, sf = 0; long t = 0; };
    std::deque<Pend> pend;
    std::vector<cf32> Yd, cpPrev;           // this symbol with the tracked phase and slope taken out; the continual pilots of the one before
    double accPhi = 0, accSlope = 0;        // common phase, and phase per carrier (timing), taken out of the symbols
    std::vector<cf32> gAvg, raw1, raw2, gh, gi, Hs;
    std::vector<int> gCnt; std::vector<long> gt;
    double ceD1 = 0, ceD2 = 0, ceAlpha = 1; int ceStats = 0;
    GridInterpolator interp;
    ofdm::EchoWindow window;
    double cohAvg = 0; long estStart = 0;      // agreement of the continual pilots from symbol to symbol; when the estimate began
    int backoff = 0; long long winShift = 0;   // samples the window has moved since the lock, turned back in the carriers
    bool pathsKnown = false; double pathLo = 0, pathHi = 0, timingAcc = 0;
    float sigma2 = 0.1f;
    double sigAvg = 1;

    // data path
    bool paramsKnown = false;
    Params p;
    int sf = 0;                   // super-frame number in the SH frame of the current super-frame
    bool dataOn = false;
    int pat = 4;
    TimeInterleaver<int8_t> ti;
    std::vector<int> L;
    long long gIn = 0;            // IUs into the de-interleaver since the data path started
    std::vector<int8_t> iuAcc;
    std::vector<float> cwLlr;
    int cwIdx = -1;               // codeword being assembled (by SH position), -1 none
    int cwFill = 0;
    bool cwValid = false;
    long iterSum = 0;

    void resetAll() {
        buf.clear(); base = 0; level = 0; intKnown = false; intVotes = 0; havePrev = false; tpsHist.clear(); symIdx = -1; tpsFails = 0;
        for (bool& b : tfOk) b = false;
        paramsKnown = false; dataOn = false; fnorm = 0; pend.clear();
        RxStatus keep;
        keep.codewordsOk = st.codewordsOk; keep.codewordsBad = st.codewordsBad; keep.packetsOk = st.packetsOk; keep.packetsBad = st.packetsBad;
        keep.tpsFrames = st.tpsFrames;
        st = keep;
    }

    // ------------------------------------------------------------------ search: FFT size, guard, timing, fractional offset
    bool search() {
        const size_t need = 80000;
        if (buf.size() < need) return false;
        const int len = (int)need;
        double best = 0;
        int bm = -1, bg = 0, bt = 0;
        double bphase = 0;
        std::vector<std::complex<double>> c, acc;
        std::vector<double> e, en;
        for (int m : {k1K, k2K, k4K, k8K}) {
            const int n = fftN(m);
            const int L = len - n;
            c.assign(L, 0); e.assign(L, 0);
            for (int i = 0; i < L; i++) {
                c[i] = std::complex<double>(buf[i]) * std::conj(std::complex<double>(buf[i + n]));
                e[i] = 0.5 * (std::norm(buf[i]) + std::norm(buf[i + n]));
            }
            for (int g = 0; g < 4; g++) {
                const int gl = guardSamples(m, g), s = n + gl;
                if (L - gl < 3 * s) continue;
                acc.assign(s, 0); en.assign(s, 0);
                std::complex<double> w = 0;
                double we = 0;
                for (int i = 0; i < gl; i++) { w += c[i]; we += e[i]; }
                for (int i = 0; i + gl < L; i++) {
                    acc[i % s] += w; en[i % s] += we;
                    w += c[i + gl] - c[i]; we += e[i + gl] - e[i];
                }
                for (int t = 0; t < s; t++) {
                    const double r = std::abs(acc[t]) / (en[t] + 1e-30);
                    // Eight symbols of 1K with a guard interval of 1/32 last as long as one of 8K, and their pilots correlate over it (0.7): when two equal
                    // paths halve the peak of the 1K signal that would win, so a larger size has to be clearly better than a smaller one
                    if (r > (bm >= 0 && m != bm && best > 0.25 ? 1.5 * best : best)) { best = r; bm = m; bg = g; bt = t; bphase = std::arg(acc[t]); }
                }
            }
        }
        if (bm < 0 || best < 0.25) {   // nothing OFDM-like: drop most of the buffer and wait
            buf.erase(buf.begin(), buf.begin() + (long)(need / 2));
            base += (long long)(need / 2);
            return false;
        }
        mode = bm; guard = bg; N = fftN(mode); G = guardSamples(mode, guard); S = N + G; K = carriersK(mode); kc = (K - 1) / 2;
        fft = std::make_unique<Fft>(N);
        fnorm = -bphase / (kTwoPi * N);
        ncoPhase = 0; ncoPos = base;
        backoff = std::max(1, G / 8);
        pos = base + bt + G - backoff;
        Y.assign(K, 0); Yprev.assign(K, 0); startEstimate(); window.reset(N, G); winShift = 0;
        level = 1; st.level = 1;
        if (getenv("DVBSH_DEBUG")) fprintf(stderr, "dvbsh: search %s GI %d metric %.3f t %d fnorm %.6f\n", modeName(mode), guard, best, bt, fnorm);
        intKnown = false; intVotes = 0; havePrev = false; symIdx = -1; tpsHist.clear();
        return true;
    }

    // ------------------------------------------------------------------ one OFDM symbol
    std::vector<cf32> X, lastX;
    double ncoPhase = 0;          // carrier phase removed at sample ncoPos (cycles)
    long long ncoPos = 0;
    void fftAt(long long at) {
        X.resize(N);
        const long long off = at - base;
        // a phase accumulator: a change of fnorm only bends the phase from here on
        ncoPhase += fnorm * (double)(at - ncoPos);
        ncoPhase -= std::floor(ncoPhase);
        ncoPos = at;
        for (int i = 0; i < N; i++) {
            const double ph = -kTwoPi * (ncoPhase + fnorm * i);
            X[i] = buf[(size_t)(off + i)] * cf32((float)std::cos(ph), (float)std::sin(ph));
        }
        fft->forward(X.data());
    }
    inline int bin(int k) const { return ((k - kc) % N + N) % N; }

    void processSymbol() {
        const long long start = pos - G + backoff;   // where the symbol's guard interval begins
        fftAt(pos);
        pos += S;
        if (!intKnown) {
            // integer offset: the continual pilots repeat from symbol to symbol, the data do not
            std::vector<cf32>& last = lastX;
            if (last.size() == (size_t)N) {
                const auto& cp = continualPilots(mode);
                const int dmax = std::min(N / 8, 160);
                double bestm = 0, sum = 0;
                int bd = 0;
                for (int d = -dmax; d <= dmax; d++) {
                    std::complex<double> z = 0;
                    for (int k : cp) { const int b = (bin(k) + d + N) % N; z += std::complex<double>(X[b]) * std::conj(std::complex<double>(last[b])); }
                    const double m = std::abs(z);
                    sum += m;
                    if (m > bestm) { bestm = m; bd = d; }
                }
                const double mean = sum / (2 * dmax + 1);
                if (bestm > 3 * mean) {
                    if (intVotes > 0 && bd == intCand) intVotes++;
                    else { intCand = bd; intVotes = 1; }
                }
                if (intVotes >= 3) {
                    intKnown = true;
                    if (getenv("DVBSH_DEBUG")) fprintf(stderr, "dvbsh: integer offset %d\n", intCand);
                    fnorm += (double)intCand / N;
                    last.clear();
                    havePrev = false;
                    return;
                }
            }
            last = X;
            return;
        }
        for (int k = 0; k < K; k++) Y[k] = X[bin(k)];
        if (!havePrev) { Yprev = Y; havePrev = true; return; }

        // common phase between symbols on the continual pilots: the residual carrier offset
        const auto& cp = continualPilots(mode);
        std::complex<double> zc = 0;
        for (int k : cp) zc += std::complex<double>(Y[k]) * std::conj(std::complex<double>(Yprev[k]));
        const double cpe = std::arg(zc);
        fnorm += 0.05 * cpe / (kTwoPi * S);
        st.cfoHz = fnorm * fs;

        // TPS: differential BPSK, the same bit on every TPS carrier
        std::complex<double> zt = 0;
        for (int k : tpsCarriers(mode)) zt += std::complex<double>(Y[k]) * std::conj(std::complex<double>(Yprev[k]));
        const uint8_t tb = zt.real() < 0 ? 1 : 0;

        if (symIdx < 0) {
            tpsHist.push_back(tb);
            if (tpsHist.size() > 68) tpsHist.pop_front();
            if (tpsHist.size() == 68) {
                uint8_t b[68];
                for (int i = 0; i < 68; i++) b[i] = tpsHist[i];
                TpsFrame f;
                if (tpsDecode(b, f, 1) && f.mode == mode && f.guard == guard) {
                    if (getenv("DVBSH_DEBUG")) fprintf(stderr, "dvbsh: TPS sync frame %d\n", f.frameIdx);
                    symIdx = 0; frameIdx = (f.frameIdx + 1) & 3; symsSinceSync = 0; tpsFails = 0; startEstimate();
                    tf[f.frameIdx] = f; tfOk[f.frameIdx] = true;
                    for (int i = 0; i < 4; i++) if (i != f.frameIdx) tfOk[i] = false;
                    level = std::max(level, 1);
                    st.tpsFrames++;
                }
            }
            Yprev = Y;
            return;
        }
        const int l = symIdx;
        frameBits[l] = tb;
        if (start - S >= base && (!window.anchored() || l % 4 == 0)) window.foldPrefix(&buf[(size_t)(start - S - base)], start - S);   // (the symbol before: all of it is there)
        symbolData(l);
        if (l == 67) endOfFrame();
        Yprev = Y;
        if (++symIdx == 68) { symIdx = 0; frameIdx = (frameIdx + 1) & 3; }
    }

    void endOfFrame() {
        TpsFrame f;
        if (tpsDecode(frameBits, f, 2) && f.frameIdx == frameIdx && f.mode == mode && f.guard == guard && f.sh) {
            tpsFails = 0;
            tf[frameIdx] = f; tfOk[frameIdx] = true;
            st.tpsFrames++;
        } else {
            tfOk[frameIdx] = false;
            if (++tpsFails >= 3) { lostLock(); return; }
        }
        if (frameIdx == 3 && tfOk[0] && tfOk[1] && tfOk[2] && tfOk[3]) {
            Params q;
            int sfq = 0;
            if (tpsCombine(tf, q, sfq)) {
                q.bwMhz = p.bwMhz;
                const bool same = paramsKnown && q.mode == p.mode && q.guard == p.guard && q.mod == p.mod && q.hier == p.hier && q.patHp == p.patHp &&
                                  q.patLp == p.patLp && q.ti == p.ti;
                if (!same) { p = q; paramsKnown = true; dataOn = false; }
                p.cellId = q.cellId;
                sf = (sfq + 1) % superFramesPerShFrame(p);   // the next super-frame
                level = std::max(level, 2);
                st.level = std::max(st.level, 2);
                st.p = p; st.sfInSh = sf;
                if (!dataOn) startData();
            }
        } else if (frameIdx == 3 && paramsKnown) {
            sf = (sf + 1) % superFramesPerShFrame(p);
        }
    }

    void lostLock() {
        level = 0; st.level = 0; symIdx = -1; paramsKnown = false; dataOn = false; intKnown = false; intVotes = 0; havePrev = false; lastX.clear();
        tpsHist.clear();
        for (bool& b : tfOk) b = false;
        // restart the search from here
        const long long drop = std::min<long long>((long long)buf.size(), pos - base);
        if (drop > 0) { buf.erase(buf.begin(), buf.begin() + (long)drop); base += drop; }
    }

    void startData() {
        st.tiTooLarge = false;
        if (!tiDelays(p.ti, kShFrameCu, L)) { dataOn = false; return; }
        int lmax = 0;
        size_t bytes = 0;
        for (int v : L) { lmax = std::max(lmax, v); bytes += (size_t)v * kIuBits; }
        st.tiLmax = lmax; st.tiBytes = bytes;
        if (bytes > maxTiBytes) { st.tiTooLarge = true; dataOn = false; return; }
        ti.configure(L, true);
        pat = lowPriority && p.hier ? p.patLp : p.patHp;
        gIn = 0; iuAcc.clear(); cwIdx = -1; cwFill = 0; cwValid = false;
        cwLlr.assign(nbil(pat), 0.f);
        dataOn = true;
        dataStarted = false;
    }
    bool dataStarted = false;

    // ------------------------------------------------------------------ channel estimate, equaliser, demapper, de-interleavers
    std::vector<uint8_t> roles;
    std::vector<cf32> cells, deint;
    std::vector<float> n0, n0d, llr, stream;
    std::vector<std::complex<double>> zbuf;
    void startEstimate() {
        const size_t M = (size_t)(K + 2) / 3;
        gAvg.assign(M, cf32(0, 0)); raw1 = gAvg; raw2 = gAvg; gCnt.assign(M, 0); gh.assign(M * kHist, cf32(0, 0)); gt.assign(M * kHist, -1);
        pend.clear(); cpPrev.clear(); accPhi = accSlope = 0; ceStats = 0; ceAlpha = 1; pathsKnown = false; timingAcc = 0; cohAvg = 0; estStart = 0;
    }
    // the averaged pilots at symbol m: a cubic through the two before and the two after it, a line or the nearest at the ends. Every fourth grid
    // point got its pilots in the same symbols, so there are four sets of weights.
    void inTime(long m, std::vector<cf32>& out) const {
        const size_t M = gAvg.size(); out.resize(M);
        for (size_t c = 0; c < 4; c++) {
            const long* t = &gt[c * kHist]; float w[kHist] = {};
            int j = 0; while (j < kHist && (t[j] < 0 || t[j] <= m)) j++;
            if (j == kHist) w[kHist - 1] = 1;
            else if (j == 0 || t[j - 1] < 0) w[j] = 1;
            else if (j >= 2 && j + 1 < kHist && t[j - 2] >= 0) {
                for (int a = j - 2; a < j + 2; a++) { double v = 1; for (int b = j - 2; b < j + 2; b++) if (b != a) v *= (double)(m - t[b]) / (double)(t[a] - t[b]); w[a] = (float)v; }
            } else { w[j] = (float)(m - t[j - 1]) / (float)(t[j] - t[j - 1]); w[j - 1] = 1 - w[j]; }
            for (size_t g = c; g < M; g += 4) { cf32 s(0, 0); for (int a = 0; a < kHist; a++) s += gh[g * kHist + (size_t)a] * w[a]; out[g] = s; }
        }
    }
    float stepR[64], stepI[64];
    void symbolData(int l) {
        const auto& w = dvbt::prbsW();
        const auto& cp = continualPilots(mode);
        auto pv = [&](int k) { return (w[k] ? -1.f : 1.f) * 4.f / 3.f; };
        const long now = ++symsSinceSync;
        // common phase and phase slope (the drift of the clock) since the last symbol, from the continual pilots
        double slope = 0;
        if (!cpPrev.empty()) {
            std::complex<double> z0 = 0; zbuf.resize(cp.size()); double kbar = 0;
            for (size_t i = 0; i < cp.size(); i++) { zbuf[i] = std::complex<double>(Y[(size_t)cp[i]]) * std::polar(1.0, -(accPhi + accSlope * (cp[i] - kc))) * std::conj(std::complex<double>(cpPrev[i])); z0 += zbuf[i]; }
            double sw = 0, num = 0, den = 0;
            for (const auto& z : zbuf) sw += std::abs(z);
            const double coh = sw > 0 ? std::abs(z0) / sw : 1; sw = 0;
            const bool jump = coh < 0.3 && cohAvg > 0.6;   // samples were lost: the carriers have turned by whole turns across the band
            if (!jump) cohAvg += 0.1 * (coh - cohAvg);
            else {
                while (!pend.empty()) { const Pend q = std::move(pend.front()); pend.pop_front(); equalise(q); }   // these still have their channel
                std::fill(gCnt.begin(), gCnt.end(), 0); std::fill(gt.begin(), gt.end(), -1L);
                pathsKnown = false; window.reset(N, G); estStart = now; z0 = 1; zbuf.assign(zbuf.size(), 0);
            }
            for (size_t i = 0; i < cp.size(); i++) { const double a = std::abs(zbuf[i]); sw += a; kbar += a * cp[i]; }
            kbar /= std::max(sw, 1e-30);
            for (size_t i = 0; i < cp.size(); i++) { const double a = std::abs(zbuf[i]), dk = cp[i] - kbar; num += a * dk * std::arg(zbuf[i] * std::conj(z0)); den += a * dk * dk; }
            if (den > 0) slope = num / den;
            if (!std::isfinite(slope)) slope = 0;
            if (!jump) { accSlope += slope; accPhi += std::arg(z0) - slope * (kbar - kc); }
            accPhi = std::remainder(accPhi, kTwoPi);
        }
        Yd.resize((size_t)K);
        for (int k0 = 0; k0 < K; k0 += 64) {   // (a table of 64 steps, and the start of every 64 carriers)
            const std::complex<double> z0 = std::polar(1.0, -(accPhi + accSlope * (k0 - kc))); const float zr = (float)z0.real(), zi = (float)z0.imag();
            if (k0 == 0) for (int j = 0; j < 64; j++) { stepR[j] = (float)std::cos(accSlope * j); stepI[j] = (float)-std::sin(accSlope * j); }
            const int n = std::min(64, K - k0); const float* y = reinterpret_cast<const float*>(&Y[(size_t)k0]); float* o = reinterpret_cast<float*>(&Yd[(size_t)k0]);
            for (int j = 0; j < n; j++) { const float a = zr * stepR[j] - zi * stepI[j], b = zr * stepI[j] + zi * stepR[j]; o[2 * j] = y[2 * j] * a - y[2 * j + 1] * b; o[2 * j + 1] = y[2 * j] * b + y[2 * j + 1] * a; }
        }
        cpPrev.resize(cp.size()); for (size_t i = 0; i < cp.size(); i++) cpPrev[i] = Yd[(size_t)cp[i]];
        // the pilots of this symbol
        double d1 = 0, d2 = 0, pw = 0; long n1 = 0, n2 = 0;
        for (int k = 3 * (l % 4); k < K; k += 12) {
            const size_t g = (size_t)k / 3; const cf32 v = Yd[(size_t)k] / pv(k);
            if (gCnt[g] >= 1) { d1 += std::norm(v - raw1[g]); n1++; }
            if (gCnt[g] >= 2) { d2 += std::norm(v - raw2[g]); n2++; }
            pw += std::norm(v);
            raw2[g] = raw1[g]; raw1[g] = v; gCnt[g]++;
            gAvg[g] += (float)std::max(ceAlpha, 1.0 / gCnt[g]) * (v - gAvg[g]);
            cf32* h = &gh[g * kHist]; long* t = &gt[g * kHist];
            for (int j = 0; j + 1 < kHist; j++) { h[j] = h[j + 1]; t[j] = t[j + 1]; }
            h[kHist - 1] = gAvg[g]; t[kHist - 1] = now;
        }
        sigAvg = pw / ((K + 11 - 3 * (l % 4)) / 12);
        // E|p - p(-4)|^2 = 2 r + q, E|p - p(-8)|^2 = 2 r + 4 q (r: the noise of a pilot, q: how far the channel moves in four symbols)
        if (n1) {
            d1 /= (double)n1; d2 = n2 ? d2 / (double)n2 : d1;
            const double a = std::max(0.08, 1.0 / ++ceStats); ceD1 += a * (d1 - ceD1); ceD2 += a * (d2 - ceD2);
            const double r = ceStats < 8 ? 0.5 * ceD1 : std::max(0.02 * ceD1, (4 * ceD1 - ceD2) / 6), q = std::max(0.0, (ceD2 - ceD1) / 3);
            double least = 1e300; ceAlpha = 1;
            if (ceStats >= 8) for (int i = 2; i <= 20; i++) { const double b = i / 20.0, e = q * ((1 - b) / b) * ((1 - b) / b) + r * b / (2 - b); if (e < least) { least = e; ceAlpha = b; } }
            sigma2 = (float)std::max(1e-12, r * 16.0 / 9.0);
        }
        if (sigma2 > 0) st.snrDb = 10 * std::log10(std::max(1e-6, sigAvg / sigma2));
        // the window: whole samples of the drift, and where the impulse response wants it (from the next symbol on)
        int shift = 0;
        timingAcc -= slope * N / kTwoPi;
        if (std::fabs(timingAcc) >= 1) { shift = (int)std::lround(timingAcc); timingAcc -= shift; }
        pend.push_back({Yd, l, frameIdx, sf, now});
        if (now - estStart >= 12 && ((now - estStart) == 12 || now % 16 == 0)) {
            inTime(now - kDelay, gi);
            window.addGrid(gi.data(), (int)gi.size());
            const double offs = backoff + accSlope * N / kTwoPi; int move = 0; double lo = 0, hi = 0;   // a path `d` after the window's symbol start: delay d + offs in the grid
            if (window.place(pos - G + backoff, offs, move, lo, hi)) {
                pathsKnown = true; pathLo = lo; pathHi = hi; shift += move;
                if (getenv("DVBSH_DEBUG")) fprintf(stderr, "dvbsh: paths %.0f .. %.0f, window moved %d\n", lo - offs, hi - offs, move);
            }
        }
        if (shift) { pos += shift; accSlope += shift * kTwoPi / N; shiftPrev(shift); }
        if (pend.size() > (size_t)kDelay) { const Pend q = std::move(pend.front()); pend.pop_front(); equalise(q); }
    }
    // the carriers of the symbol before, as the moved window would have shown them (the differential TPS and carrier tracking compare with it)
    void shiftPrev(int shift) { const std::complex<double> s1 = std::polar(1.0, shift * kTwoPi / N); std::complex<double> z = std::polar(1.0, -shift * kTwoPi / N * kc); for (int k = 0; k < K; k++) { Y[(size_t)k] *= cf32((float)z.real(), (float)z.imag()); z *= s1; } }
    void equalise(const Pend& pe) {
        const int l = pe.l;
        if (!dataOn || pe.t < 5) return;
        if (!dataStarted) { if (l != 0 || pe.frameIdx != 0) return; dataStarted = true; }
        carrierRoles(mode, l, roles);
        inTime(pe.t, gi);
        const double half = 0.5 * (pathHi - pathLo) * 1.4 + 48 * N / 8192.0 + 8;
        if (pathsKnown) interp.run(gi, 3, K, N, 0.5 * (pathLo + pathHi), Hs, std::min(1.0, half / (N / 6.0)));
        else interp.run(gi, 3, K, N, G / 2.0 + accSlope * N / kTwoPi, Hs, 1.0);

        // equalise the data cells
        const int Nd = dataCarriers(mode);
        cells.resize(Nd); n0.resize(Nd); deint.resize(Nd); n0d.resize(Nd);
        int q = 0;
        for (int k = 0; k < K; k++) {
            if (roles[k] != 0) continue;
            const cf32 h = Hs[(size_t)k];
            const float hh = std::max(1e-12f, std::norm(h));
            cells[q] = pe.Y[(size_t)k] * std::conj(h) / hh;
            n0[q] = 0.5f * sigma2 / hh;   // per axis (dvbt::demap)
            q++;
        }
        const auto& H = symbolPermutation(mode);
        if (l % 2) for (int i = 0; i < Nd; i++) { deint[H[i]] = cells[i]; n0d[H[i]] = n0[i]; }
        else for (int i = 0; i < Nd; i++) { deint[i] = cells[H[i]]; n0d[i] = n0[H[i]]; }
        const int vb = p.mod == k16Qam ? 4 : 2;
        llr.resize((size_t)Nd * vb);
        dvbt::demap(deint.data(), n0d.data(), Nd, p.mod, p.hier, llr.data());
        // bit de-multiplexing back to the stream
        const int v = streamBitsPerCell(p);
        stream.resize((size_t)Nd * v);
        for (int i = 0; i < Nd; i++) {
            const float* b = &llr[(size_t)i * vb];
            if (p.hier) { const int o = lowPriority ? 2 : 0; stream[2 * i] = b[o]; stream[2 * i + 1] = b[o + 1]; }
            else if (v == 4) { stream[4 * i] = b[0]; stream[4 * i + 1] = b[2]; stream[4 * i + 2] = b[1]; stream[4 * i + 3] = b[3]; }
            else { stream[2 * i] = b[0]; stream[2 * i + 1] = b[1]; }
        }
        // position in the SH frame
        const int fps = framesPerShFrame(p);
        const int frameNo = pe.sf * 4 + pe.frameIdx;
        const long long bitPos = (long long)(frameNo % std::max(1, fps)) * 68 * (Nd * v) + (long long)l * (Nd * v);
        if (bitPos % ((long long)kShFrameIu * kIuBits) == 0 && gIn % kShFrameIu != 0) { startData(); if (!dataOn) return; dataStarted = true; }
        if (gIn == 0 && bitPos % ((long long)kShFrameIu * kIuBits) != 0) return;   // wait for a SH frame start
        for (size_t i = 0; i < stream.size(); i++) {
            const float t = std::max(-127.f, std::min(127.f, std::round(stream[i] * kLlrScale)));
            iuAcc.push_back((int8_t)(t == 0 ? (stream[i] >= 0 ? 1 : -1) : t));
            if (iuAcc.size() == (size_t)kIuBits) { pushIu(); iuAcc.clear(); }
        }
        level = 3;
    }

    void pushIu() {
        int8_t out[kIuBits];
        const int branch = (int)(gIn % kBranches);
        ti.setBranch(branch);
        ti.process(iuAcc.data(), out);
        const bool valid = gIn >= 48LL * L[branch];
        const long long gOut = gIn - 48LL * ti.lmax();
        gIn++;
        const long long posOut = ((gOut % kShFrameIu) + kShFrameIu) % kShFrameIu;
        const int cwIu = codewordIu(pat), ncw = codewordsPerShFrame(pat);
        if (posOut >= (long long)ncw * cwIu) return;   // padding
        const int c = (int)(posOut / cwIu), off = (int)(posOut % cwIu);
        if (off == 0) { cwIdx = c; cwFill = 0; cwValid = true; }
        if (cwIdx != c || off != cwFill) { cwIdx = -1; return; }
        if (!valid) cwValid = false;
        for (int i = 0; i < kIuBits; i++) cwLlr[(size_t)off * kIuBits + i] = out[i] / kLlrScale;
        if (++cwFill == cwIu) {
            if (cwValid) decodeCodeword(c);
            cwIdx = -1;
        }
    }

    std::vector<float> coded;
    std::vector<uint8_t> info;
    void decodeCodeword(int /*c*/) {
        coded.resize(ntcb(pat));
        bitDeinterleave(cwLlr.data(), pat, coded.data());
        const int it = turboDecode(coded.data(), kTcInput, pat, 8, info, [](const uint8_t* b) { return eframeChecks(b); });
        uint8_t pk[188 * kPackets];
        const EframeInfo e = parseEframe(info.data(), pk);
        iterSum += it;
        if (e.headerOk && e.packetsOk == kPackets) st.codewordsOk++;
        else st.codewordsBad++;
        st.packetsOk += e.packetsOk;
        st.packetsBad += kPackets - e.packetsOk;
        const long n = st.codewordsOk + st.codewordsBad;
        st.avgIterations = n ? (double)iterSum / n : 0;
        st.level = 3;
        if (cb) cb(pk, kPackets);
    }

    void feed(const cf32* x, size_t n) {
        buf.insert(buf.end(), x, x + n);
        for (;;) {
            if (level == 0) { if (!search()) break; continue; }
            if (pos < base) pos = base;
            if (pos + N > base + (long long)buf.size()) break;
            const int lvl = level;
            processSymbol();
            if (level == 0 && lvl != 0) continue;
            // drop what is behind the window
            const long long keep = pos - base - 2 * S;
            if (keep > (long long)S * 8) { buf.erase(buf.begin(), buf.begin() + (long)keep); base += keep; }
        }
        st.level = std::max(st.level, level);
        if (level < st.level && level < 3) st.level = level;
    }
};

Receiver::Receiver() : d_(std::make_unique<Impl>()) {}
Receiver::~Receiver() = default;
void Receiver::configure(double fs) { d_->fs = fs; d_->resetAll(); }
void Receiver::reset() { d_->resetAll(); }
void Receiver::setLowPriority(bool lp) { if (lp != d_->lowPriority) { d_->lowPriority = lp; d_->dataOn = false; if (d_->paramsKnown) d_->startData(); } }
void Receiver::setPacketCallback(std::function<void(const uint8_t*, size_t)> cb) { d_->cb = std::move(cb); }
void Receiver::feed(const cf32* x, size_t n) { d_->feed(x, n); }
RxStatus Receiver::status() const { return d_->st; }

} // namespace dvbsh
} // namespace dect2
