// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/isdbt/isdbt_rx.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/window_table.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/isdbt/isdbt_resample.h"
#include "dect2/common/stage_prof.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/spin.h"
#include "dect2/isdbt/isdbt.h"
#include "dect2/isdbt/isdbt_demod.h"
#include "dect2/ofdm/echo_window.h"
#include "dect2/t2/t2ofdm.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <mutex>
#include <thread>
#include <complex>

namespace dect2 {

using namespace isdbt;
using cd = std::complex<double>;

namespace {
std::vector<int> tmccCarriers(int mode, int pos, bool diff) { return tmccCarrierList(mode, pos, diff); }

constexpr size_t kBlock = 2048;          // input samples handled at a time, counted from the reset: the caller's block size changes nothing
constexpr size_t kChunk = 65536;         // ... and copied at a time; between two chunks a reset or a flush can come in
constexpr float kMaxIn = 1e9f;           // a component beyond this (or not a number) is not a signal: the sample counts as zero
constexpr double kLookSeconds = 0.064;   // from one look to the next. The shortest signal that can be read (424 symbols of mode 1) lasts longer
constexpr double kLookMost = 1 << 21;    // ... in input samples at most, which bounds what is kept at the high rates
constexpr double kLookLevel = 0.1;       // correlation that answers (1 = no noise; acquire() wants 0.12)
constexpr double kLookPower = 14;        // ... and its power above the mean of the positions away from the peak (acquire(): 3 times the mean, of fewer symbols)
constexpr int kThin = 4;                 // a look takes every fourth sample first
constexpr double kLookPowerThin = 12;    // ... and all of them where these answer this well: one look at noise in fifty
constexpr double kLookPowerTsb = 18;     // ISDB-TSB: guards of 8 samples give many more independent positions, and a signal that can be read reaches 60
constexpr double kReadable = 0.64;       // agreement of the TMCC carriers from symbol to symbol at 0 dB: below it no layer can be read (QPSK 1/2 needs 2 dB)
constexpr double kPauseLeast = 0.1, kPauseMost = 0.8;   // seconds from a failed search for the TMCC to the next look, doubled at every failure
constexpr int kTries3 = 4;               // failed searches with the three segments a TMCC spoke of, after which it is one segment again
constexpr int kMisses = 4;               // failed acquisitions in a row after which the search rests again
}

struct IsdbtReceiver::Impl {
    // ---- input
    // Without a signal the input is only kept (raw), and one window of every 64 ms is looked at (lookAt): a guard interval correlation over the
    // symbols of all modes. When it answers, everything kept since the look before goes through the receiver, so that a signal that began in
    // between loses nothing.
    std::recursive_mutex run;                   // feed, flush, reset and the setters (a packet callback may call back)
    std::atomic<int> waiting{0};                // calls that want in while another thread feeds
    uint64_t setup = 0;                         // counts the resets: samples of a feed that began before one are dropped
    std::vector<cf32> raw;
    int64_t rawBase = 0, arrived = 0, pos = 0;  // input samples: of raw[0]; taken in whole blocks so far; the next one for the receiver
    bool resting = true, unseen = true;         // unseen: nothing published since the reset
    int64_t lookAt = 0, wokenAt = 0, awakeTo = 0;   // the next look; the start and the end of the look that answered
    int misses = 0;
    double pause = 0; int64_t quietUntil = 0;   // after a search for the TMCC that failed: no look before this input sample
    std::vector<float> lagRe, lagIm, lagEn, foldRe, foldIm, foldEn, sumRe, sumIm, sumEn;
    std::atomic<int> tsbShown{0};
    double inRate = 0;
    int bwSet = 6;                              // the channel width asked for: 6, 7, 8, or 0 automatic
    std::atomic<int> bw{6};                     // the width in use (automatic: the current guess)
    double fs = kSampleRate;                    // the IFFT rate of that width
    // ISDB-TSB (configureTsb): the segments of the narrow band, 1 or 3 (0: the 13-segment ISDB-T receiver). tsbAuto: starts with one segment
    // (which also takes the partial-reception segment of a three-segment or a 13-segment signal) and moves to three when the TMCC says so.
    int tsb = 0;
    bool tsbAuto = false;
    int wantTsb = 0;          // the TMCC of a one-segment search says three segments: change over after the search
    bool tried3 = false;      // ... and three segments have not been locked since: stay with one, until there is no signal
    int fails3 = 0;           // failed searches with three segments
    bool shown3 = false;      // three segments were tried because the spectrum shows a block of that width
    int dec() const { return tsbDecimation(tsb); }
    double occupied(int w) const { return tsb ? occupiedHz(tsb, w) : 5.572e6 * w / 6.0; }
    TrackingResampler resampler;
    bool decimate = false, rateOk = true;
    std::vector<cf32> buf;
    int64_t base = 0;
    int64_t end() const { return base + (int64_t)buf.size(); }
    const cf32& at(int64_t i) const {
        static const cf32 kZero(0.f, 0.f);
        const int64_t k = i - base;
        return (k >= 0 && k < (int64_t)buf.size()) ? buf[(size_t)k] : kZero;
    }

    // ---- where the channel sits in the input band. The receiver first assumes the centre; the power spectrum of the first samples gives a
    // second guess (a recording made beside the channel), and the receiver goes through the guesses whenever the TMCC cannot be found.
    std::vector<double> mixCand{0.0};
    // I and Q swapped (a mirrored spectrum, from some radios and file formats). It is no guess: the search for the TMCC reads the same symbols
    // both ways round (hunt) and takes the way that fits best.
    bool mirror = false;
    size_t candIdx = 0;
    double mixHz = 0;
    double mixPhase = 0, mixStep = 0;
    bool estDone = false;
    std::vector<cf32> estBuf;
    std::vector<double> estPow;
    int estBlocks = 0, estTries = 0;
    int64_t searchedSince = 0;                 // input samples since the current guess was taken (without a lock)
    std::vector<cf32> pre;

    // ---- state
    int state = 0;                 // 0 searching, 1 tracking and looking for the TMCC, 2 locked
    int modeIdx = -1, gi = -1, mode = 0, N = 0, G = 0, K = 0, kc = 0;   // mode: 1, 2, 3
    double symStart = 0, timingAcc = 0, epsFrac = 0;
    ofdm::EchoWindow window; int64_t placed = 0; double lastDelay = 0;   // the window's place from the impulse response; samples it was moved for that
    int64_t cumStep = 0;                // whole samples the symbol position was moved by the timing loop
    uint64_t clockMarkSym = 0; double clockMarkTau = 0, sroPpm = 0;
    double cfoPhase = 0; int64_t cfoPhaseW = 0; bool cfoPhaseValid = false;
    int intShift = 0;
    int back = 0;
    std::unique_ptr<Fft> fft;
    std::vector<cf32> fbuf;
    std::atomic<int> detect{0};
    int agreeCount = 0, agreeMode = -1, agreeGi = -1;
    uint64_t absSym = 0, symbols = 0;

    // ---- TMCC search and lock
    int R = 12;                                    // carriers searched on both sides
    std::vector<std::vector<cf32>> spec;           // spectra of consecutive symbols, window of K + 2R bins
    uint64_t specBase = 0;
    int huntFails = 0, sinceHunt = 0;
    cd doubtCorr{0, 0}; double doubtEnergy = 0; int doubtSymbols = 0;   // the guard interval of the symbols followed (noGuard)
    bool tmccOk = false;
    Params prm;
    Tmcc tmcc;
    int tmccSeg = -1; bool tmccDiff = false; std::vector<int> tmccK;
    uint64_t frameStartAbs = 0;
    std::vector<cf32> prevTmcc;                    // TMCC carriers of the previous symbol
    std::vector<float> tmccSoft;                   // soft bit values of the symbols of the current frame
    std::vector<cf32> tmccShow;                    // differentially detected TMCC carriers of a recent symbol, for the display
    int tmccFailures = 0;
    double secSinceTmcc = 0;
    Demod demod;
    std::vector<cf32> Y;
    std::vector<uint8_t> pktBuf;
    double streamSecs = 0;
    uint64_t packetsOut = 0;
    std::function<void(const uint8_t*, size_t, double)> cb;

    // ---- telemetry
    std::mutex mu;
    RxTelemetry tel;
    uint64_t seq = 0;

    void reset() {
        state = 0; modeIdx = -1; gi = -1; N = G = K = kc = mode = 0; symStart = 0; timingAcc = 0; epsFrac = 0; intShift = 0;
        fft.reset(); agreeCount = 0; agreeMode = agreeGi = -1; absSym = 0; symbols = 0;
        spec.clear(); specBase = 0; huntFails = 0; sinceHunt = 0; tmccOk = false; tmccSeg = -1; prevTmcc.clear(); tmccSoft.clear(); tmccFailures = 0; secSinceTmcc = 0;
        streamSecs = 0; packetsOut = 0; detect = 0; sroPpm = 0;
        wantTsb = 0; tried3 = shown3 = false; fails3 = 0; pause = 0; quietUntil = 0;
        buf.clear(); base = 0; resampler.reset();
        raw.clear(); rawBase = arrived = pos = 0; unseen = true; setup++;
        mixCand = {0.0}; candIdx = 0; mirror = false; setMix(0); estimateAgain(); searchedSince = 0;
        searchAgain();
        std::lock_guard<std::mutex> lk(mu);
        tel = RxTelemetry();   // nothing to report until new samples come: the last report is the old channel's (the numbers go on)
    }

    // ------------------------------------------------------------------ the channel's place in the input band
    void setMix(double hz) {
        mixHz = hz; mixPhase = 0;
        mixStep = -2.0 * M_PI * hz / std::max(1.0, inRate);
    }
    // a new guess: everything received so far was mixed with the old one
    void takeCandidate(size_t i) {
        candIdx = i % mixCand.size();
        setMix(mixCand[candIdx]);
        state = 0; agreeCount = 0; detect = 0; tmccOk = false; symStart = 0;
        buf.clear(); base = 0; resampler.reset(); spec.clear(); searchedSince = 0; searchAgain();
        if (getenv("ISDBT_DEBUG")) fprintf(stderr, "[isdbt] channel guess %zu: %.1f kHz\n", candIdx, mixHz / 1e3);
    }
    void nextCandidate() {
        if (tsbAuto && tsb == 3 && (mixCand.size() <= 1 || (candIdx + 1) % mixCand.size() == 0)) { setTsb(1); return; }
        // automatic width: once every guess of the channel's place failed with this width, the next width (6 -> 8 -> 7 -> 6)
        if (bwSet == 0 && (mixCand.size() <= 1 || (candIdx + 1) % mixCand.size() == 0)) {
            int w = bw;
            for (int k = 0; k < 3; k++) { w = w == 6 ? 8 : w == 8 ? 7 : 6; if (widthFits(w)) break; }
            setWidth(widthFits(w) ? w : 6);
            if (mixCand.size() > 1) takeCandidate(0); else { state = 0; agreeCount = 0; detect = 0; tmccOk = false; symStart = 0; searchedSince = 0; }
            return;
        }
        if (mixCand.size() > 1) takeCandidate(candIdx + 1); else searchedSince = 0;
    }
    void setTsb(int t) {
        tsb = t; tsbShown = t; fails3 = 0; setWidth(bw);
        state = 0; agreeCount = 0; detect = 0; tmccOk = false; symStart = 0; searchedSince = 0; estimateAgain();
        if (getenv("ISDBT_DEBUG")) fprintf(stderr, "[isdbt] ISDB-TSB: %d segment(s)\n", t);
    }
    // the IFFT rate follows the channel width; everything already resampled for the old one is dropped
    bool widthFits(int w) const { return tsb ? inRate >= occupiedHz(tsb, w) * 1.05 : inRate >= 6.0e6 * w / 6.0 * 0.95; }   // a rate the channel fits in: about 6 Msps per 6 MHz
    bool setWidth(int w) {
        bw = w; fs = sampleRateFor(w) / dec();
        rateOk = widthFits(w) && resampler.configure(inRate, fs, false, true);   // never a plain pass-through: the clock tracking works through the resampler's step
        decimate = rateOk && !resampler.passthrough();
        buf.clear(); base = 0; resampler.reset(); spec.clear(); searchAgain();
        if (getenv("ISDBT_DEBUG")) fprintf(stderr, "[isdbt] channel width %d MHz (%.4f Msps)\n", w, fs / 1e6);
        return rateOk;
    }

    // The ISDB-T signal is a flat block of 13 segments (5.57 MHz): the box of that width with the most power in the averaged spectrum, if
    // its edges stand clearly above what lies outside. It is looked for where a look answered (automatic
    // width: at every look), noise has no place. true: the receiver starts again with another place or width.
    void estimateAgain() { estDone = false; estBuf.clear(); estPow.clear(); estBlocks = 0; estTries = 0; }
    bool estimateCentre(const cf32* x, size_t n) {
        constexpr int F = 1024, kBlocks = 48;
        estBuf.insert(estBuf.end(), x, x + std::min(n, (size_t)F * kBlocks));
        if (estPow.empty()) estPow.assign(F, 0.0);
        Fft f(F);
        const float* hann = dsp::hannTable(F);
        size_t used = 0;
        while (estBuf.size() - used >= (size_t)F && estBlocks < kBlocks) {
            std::vector<cf32> b(estBuf.begin() + (long)used, estBuf.begin() + (long)used + F);
            for (int i = 0; i < F; i++) b[(size_t)i] *= hann[i];
            f.forward(b.data());
            for (int i = 0; i < F; i++) estPow[(size_t)((i + F / 2) % F)] += std::norm(b[(size_t)i]);   // centred: bin F / 2 is 0 Hz
            used += F; estBlocks++;
        }
        estBuf.erase(estBuf.begin(), estBuf.begin() + (long)used);
        if (estBlocks < kBlocks) return false;
        estDone = true; estBuf.clear(); estBuf.shrink_to_fit();
        bool changed = false;
        std::vector<double> cum(F + 1, 0.0);
        for (int i = 0; i < F; i++) cum[(size_t)i + 1] = cum[(size_t)i] + estPow[(size_t)i];
        // the fullest box W bins wide, and whether the band beside it is much weaker
        auto box = [&](int W, int& at) { double bs = -1; at = -1; for (int a = 0; a + W <= F; a++) { const double v = cum[(size_t)(a + W)] - cum[(size_t)a]; if (v > bs) { bs = v; at = a; } } return bs / std::max(1, W); };
        auto clear = [&](int a0, int a1, double inside) { a0 = std::max(0, a0); a1 = std::min(F, a1); return a1 - a0 < 2 || (cum[(size_t)a1] - cum[(size_t)a0]) / (a1 - a0) < 0.25 * inside; };
        if (bwSet == 0) {
            // automatic width: the 13 segments fill 5.57 MHz per 6 MHz of channel. A box as wide as the signal is as full as a narrower one;
            // a wider one takes in the noise beside it (7 MHz in an 8 MHz box: 87 %, 6 MHz in a 7 MHz box: 86 %), and with a neighbouring
            // channel its edges land on the neighbour instead of the gap between the channels
            const int W6 = (int)std::lround(occupied(6) / inRate * F);
            int at6 = -1;
            const double m6 = W6 >= 16 && W6 <= F - 2 ? box(W6, at6) : 0;
            int pick = 6;
            for (int w : {7, 8}) {
                const int Ww = (int)std::lround(occupied(w) / inRate * F);
                if (m6 <= 0 || Ww > F - 2 || !widthFits(w)) continue;
                int a = -1;
                const double m = box(Ww, a);
                const int e = std::max(2, Ww / 40);
                if (m >= 0.94 * m6 && clear(a - e - 2, a - 2, m) && clear(a + Ww + 2, a + Ww + e + 2, m)) pick = w;
            }
            if (m6 > 0 && pick != bw && !tmccOk) {
                if (getenv("ISDBT_DEBUG")) fprintf(stderr, "[isdbt] spectrum: %d MHz wide\n", pick);
                setWidth(pick); state = 0; agreeCount = 0; detect = 0; symStart = 0; searchedSince = 0; changed = true;
            }
        }
        // One segment reads the TMCC of a three-segment signal only if that signal is in the middle of the input. Elsewhere a flat block of three
        // segments with nothing beside it is tried with three, once (it may be three signals side by side)
        if (tsbAuto && tsb == 1 && !tried3 && !shown3 && !tmccOk && inRate >= occupiedHz(3, bw) * 1.05) {
            const int W1 = (int)std::lround(occupiedHz(1, bw) / inRate * F), W3 = (int)std::lround(occupiedHz(3, bw) / inRate * F), e = std::max(2, W3 / 25);
            int a1 = -1, a3 = -1;
            if (W1 >= 16 && W3 <= F - 2) {
                const double m1 = box(W1, a1), m3 = box(W3, a3);
                const bool aside = std::fabs(((double)a3 + W3 / 2.0 - F / 2.0) * inRate / F - mixHz) >= 40e3;
                if (aside && m3 >= 0.8 * m1 && clear(a3 - e - 2, a3 - 2, m3) && clear(a3 + W3 + 2, a3 + W3 + e + 2, m3)) { shown3 = true; setTsb(3); fails3 = kTries3 - 1; estDone = true; changed = true; }
            }
        }
        const int W = (int)std::lround(occupied(bw) / inRate * F);
        if (W < 16 || W > F - 2) return changed;
        int best = -1; double bs = -1;
        for (int a = 0; a + W <= F; a++) { const double v = cum[(size_t)(a + W)] - cum[(size_t)a]; if (v > bs) { bs = v; best = a; } }
        if (best < 0 || bs <= 0) return changed;
        const double inside = bs / W;
        const int e = std::max(2, W / 25);
        auto edgeOk = [&](int a0, int a1) {          // the band beside an edge: much weaker, or outside the input band
            a0 = std::max(0, a0); a1 = std::min(F, a1);
            if (a1 - a0 < 2) return true;
            return (cum[(size_t)a1] - cum[(size_t)a0]) / (a1 - a0) < 0.25 * inside;
        };
        if (!edgeOk(best - e - 2, best - 2) || !edgeOk(best + W + 2, best + W + e + 2)) {
            // no clear channel yet (the signal has only just begun): look again at later samples, a few times
            if (++estTries < 16) { estDone = false; estPow.assign(F, 0.0); estBlocks = 0; }
            return changed;
        }
        const double hz = ((double)best + W / 2.0 - F / 2.0) * inRate / F;
        if (getenv("ISDBT_DEBUG")) fprintf(stderr, "[isdbt] spectrum: channel centre %.1f kHz\n", hz / 1e3);
        // within the receiver's own frequency search of the place in use
        if (std::fabs(hz - mixHz) < 40e3) return changed;
        if (std::fabs(hz) < 40e3) mixCand = {0.0};
        else mixCand = {hz, 0.0};
        if (tmccOk) { candIdx = mixCand.size() - 1; return changed; }
        takeCandidate(0);   // still searching: the spectrum's guess first
        return true;
    }

    // input conditioning: the guess of the channel's place, the resampler, and I and Q the right way round
    // thin: only every thin-th sample of the resampled signal, for a look
    void condition(const cf32* x, size_t n, int thin = 1) {
        DECT2_STAGE("isdbt.resample");
        const cf32* src = x;
        if (mixHz != 0) {
            pre.resize(n);
            dsp::spin(x, pre.data(), n, mixPhase, mixStep);
            mixPhase = std::remainder(mixPhase + mixStep * (double)n, 2.0 * M_PI);
            src = pre.data();
        }
        const size_t old = buf.size();
        resampler.process(src, n, buf, thin);
        if (mirror) swapIq(buf, old);
    }

    static void swapIq(std::vector<cf32>& x, size_t from = 0) { for (size_t i = from; i < x.size(); i++) x[i] = cf32(x[i].imag(), x[i].real()); }
    // the signal turned out to be the other way round: what is resampled already and the carrier offset change with it
    void turnOver() { mirror = !mirror; swapIq(buf); epsFrac = -epsFrac; cfoPhase = -cfoPhase; }

    // ------------------------------------------------------------------ the input, and the rest while there is no signal
    // NaN or infinite samples (a broken file or driver) would poison the filters and the loops for good: they become silence
    void take(const cf32* x, size_t n) {
        const size_t old = raw.size();
        const float* a = reinterpret_cast<const float*>(x);
        raw.insert(raw.end(), x, x + n);
        int broken = 0;
        for (size_t i = 0; i < 2 * n; i++) broken |= (int)!(std::fabs(a[i]) <= kMaxIn);
        if (!broken) return;
        float* b = reinterpret_cast<float*>(raw.data() + old);
        for (size_t i = 0; i < n; i++) {
            const float re = a[2 * i], im = a[2 * i + 1];
            const bool good = std::fabs(re) <= kMaxIn && std::fabs(im) <= kMaxIn;
            b[2 * i] = good ? re : 0.f; b[2 * i + 1] = good ? im : 0.f;
        }
    }
    // all: also the last block, which is not complete
    // A packet callback may reset or configure the receiver: then everything here is new and empty, and what called it goes no further.
    bool pump(bool all) {
        const uint64_t mine = setup;
        const int64_t was = arrived, end = rawBase + (int64_t)raw.size();
        while (end - arrived >= (all ? 1 : (int64_t)kBlock)) {
            const size_t n = (size_t)std::min<int64_t>(end - arrived, (int64_t)kBlock);
            arrived += (int64_t)n;
            // no lock for a long time with this guess of the channel's place (no cyclic prefix found): the next one. Not while a signal that a
            // look has just found is acquired, nor in the search for the TMCC, which ends by itself: they would start again
            if (!tmccOk) {
                searchedSince += (int64_t)n;
                const bool busy = state == 1 || (!resting && pos < awakeTo + (int64_t)lookWindow());
                if (!busy && searchedSince > (int64_t)((tsbAuto && tsb == 3 ? 6.0 : 3.0) * inRate)) nextCandidate();
            }
            work();
            if (setup != mine) return false;
        }
        int64_t keep = resting || state != 0 ? pos : pos - (int64_t)lookWindow();   // awake without a signal: enough for a look back
        if (!resting && !estDone) keep = std::min(keep, wokenAt);                   // the channel's place may still change: all of it again
        keep = std::max(std::min(keep, end), rawBase);                              // (in a pause pos lies ahead of the input)
        if (keep - rawBase > (int64_t)raw.size() / 2) { raw.erase(raw.begin(), raw.begin() + (ptrdiff_t)(keep - rawBase)); rawBase = keep; }
        return arrived != was;
    }
    // the receiver catches up with the input
    void work() {
        for (const uint64_t mine = setup; setup == mine;) {
            if (resting) { if (!rest()) return; continue; }
            if (pos >= arrived) return;
            const size_t n = (size_t)std::min<int64_t>(arrived - pos, (int64_t)kBlock);
            if (!estDone && estimateCentre(raw.data() + (pos - rawBase), n)) { pos = wokenAt; searchAgain(); continue; }
            condition(raw.data() + (pos - rawBase), n);
            pos += (int64_t)n;
            symbolLoop();
        }
    }
    // a new guess of the channel or a new start: looks from the next sample on, or from the first one kept
    void searchAgain() { resting = true; misses = 0; lookAt = pos; }
    // of the resampled signal, for an acquisition or a look: 7 symbols of mode 3, or 32 where the guards are only an eighth or a quarter as long
    size_t searchSamples() const { return tsb ? (size_t)(32 * (8192 + 2048) + 8192) / (size_t)dec() : (size_t)(6.0 * (8192 + 2048) + 8192 + 2048); }
    size_t lookWindow() const { const double r = inRate / fs; return (size_t)std::ceil((double)(searchSamples() + 64) * r + 36.0 * std::max(1.0, r)) + 16; }
    // false: not enough input for the next look
    bool rest() {
        if (lookAt < quietUntil) pos = lookAt = quietUntil;
        if (arrived < lookAt + (int64_t)lookWindow()) return false;
        if (look(lookAt)) { wake(lookAt); return true; }
        if (bwSet == 0) {   // with the wrong width no look answers: the spectrum may show the right one, and the same window is looked at again
            const int64_t here = lookAt;
            estimateAgain();
            const bool changed = estimateCentre(raw.data() + (here - rawBase), lookWindow());
            estimateAgain();
            if (changed) { lookAt = here; return true; }
        }
        pause = pause > kPauseLeast / 2 ? 0.7 * pause : 0;
        if (tsb == 1) tried3 = shown3 = false;   // the next signal may have three segments
        pos = lookAt;   // this window stays: a signal may have begun in it
        lookAt += (int64_t)std::max(std::min(kLookSeconds * inRate, kLookMost), (double)lookWindow());
        return true;
    }
    void wake(int64_t at) {
        resting = false; misses = 0; wokenAt = at; awakeTo = at + (int64_t)lookWindow();
        frontStart();
        agreeCount = 0;
    }
    void frontStart() { buf.clear(); base = 0; resampler.reset(); setMix(mixHz); }
    bool look(int64_t at) { return (tsb || lookOnce(at, kThin)) && lookOnce(at, 1); }   // (the guards of ISDB-TSB are too short to thin)
    // With every fourth sample first: a guard interval repeats sample by sample, whatever folds onto it, and at 0 dB, below all that can be
    // read, the shortest guards still answer nine times as strongly as needed. Noise answers so few samples now and then; all of them settle it.
    bool lookOnce(int64_t at, int thin) {
        frontStart();
        condition(raw.data() + (at - rawBase), lookWindow(), thin);
        const bool r = guardAnswers(buf.data(), std::min(buf.size(), searchSamples() / (size_t)thin), nullptr, (size_t)thin);
        buf.clear();
        return r;
    }
    // Is there a guard interval of any mode in these samples? The products over the symbol length are folded over the symbols with their phase
    // (the carrier offset turns all of them alike), so the noise averages away faster than in acquire(), which settles the rest.
    // best: the clearest answer of all modes and guard intervals, not only whether there is one.
    struct Answer { double over = 0; int m = -1, g = -1; size_t at = 0; cd corr{0, 0}; };   // at: where a guard interval begins
    // thin: only every thin-th sample is there.
    bool guardAnswers(const cf32* all, size_t given, Answer* best = nullptr, size_t thin = 1) {
        for (int m = 1; m <= 3; m++) {
            const size_t n = (size_t)(isdbt::fftN(m) / dec()) / thin;
            // ISDB-TSB: the last 64 symbols are plenty, and a clock error does not smear the short guards of mode 1 over them
            const size_t have = tsb ? std::min(given, 64 * (n + n / 4) + n) : given;
            const cf32* x = all + (given - have);
            if (have < 2 * n) continue;
            const size_t len = have - n;
            lagRe.resize(len); lagIm.resize(len); lagEn.resize(len);
            const float* a = reinterpret_cast<const float*>(x);
            const float* b = a + 2 * n;
            for (size_t i = 0; i < len; i++) {
                const float ar = a[2 * i], ai = a[2 * i + 1], br = b[2 * i], bi = b[2 * i + 1];
                lagRe[i] = ar * br + ai * bi; lagIm[i] = ai * br - ar * bi;
                lagEn[i] = 0.5f * (ar * ar + ai * ai + br * br + bi * bi);
            }
            for (int g = 0; g < 4; g++) {
                const size_t G_ = (size_t)(isdbt::guardSamples(m, g) / dec()) / thin, P = n + G_;
                if (len < 3 * P + G_) continue;
                Answer a;
                if (!foldAnswers(P, G_, (len - G_) / P, a, thin)) continue;
                if (!best) return true;
                if (a.over > best->over) { *best = a; best->m = m; best->g = g; best->at = given - have + a.at; }
            }
        }
        return best && best->m > 0;
    }
    bool foldAnswers(size_t P, size_t G_, size_t symbols_, Answer& out, size_t thin) {
        const bool longGuard = G_ * thin >= 256;
        foldRe.assign(P + G_, 0.f); foldIm.assign(P + G_, 0.f); foldEn.assign(P + G_, 0.f);
        for (size_t j = 0; j < symbols_; j++) {
            const float *r = &lagRe[j * P], *i = &lagIm[j * P], *e = &lagEn[j * P];
            for (size_t k = 0; k < P + G_; k++) { foldRe[k] += r[k]; foldIm[k] += i[k]; foldEn[k] += e[k]; }
        }
        sumRe.resize(P); sumIm.resize(P); sumEn.resize(P);
        double r = 0, i = 0, e = 0, mr = 0, mi = 0;
        for (size_t k = 0; k < G_; k++) { r += foldRe[k]; i += foldIm[k]; e += foldEn[k]; }
        for (size_t k = 0; k < P; k++) {
            sumRe[k] = (float)r; sumIm[k] = (float)i; sumEn[k] = (float)e;
            mr += r; mi += i;
            r += foldRe[k + G_] - foldRe[k]; i += foldIm[k + G_] - foldIm[k]; e += foldEn[k + G_] - foldEn[k];
        }
        mr /= (double)P; mi /= (double)P;
        size_t top = 0; double best = -1, flatMean = 0;
        for (size_t k = 0; k < P; k++) {
            const double dr = sumRe[k] - mr, di = sumIm[k] - mi, en = sumEn[k];
            if (!(en > 1e-12)) continue;
            const double v = (dr * dr + di * di) / (en * en);
            if (v > best) { best = v; top = k; }
            if (longGuard) flatMean += std::sqrt((double)sumRe[k] * sumRe[k] + (double)sumIm[k] * sumIm[k]) / en;
        }
        if (!(best > 0)) return false;
        // two strong paths a long guard interval apart: a peak of three guard intervals (as in acquire())
        const double E = sumEn[top], whole = std::hypot((double)sumRe[top], (double)sumIm[top]) / E;
        if (!tsb && longGuard && whole > 0.2 && whole > 1.8 * flatMean / (double)P) return true;
        // a steady carrier correlates at every position alike: what the positions away from the peak have in common is taken off
        const size_t skip = G_ + G_ / 4, count = P - 2 * skip;
        double cr = 0, ci = 0, rest = 0;
        for (size_t k = 0, at = (top + skip) % P; k < count; k++) { cr += sumRe[at]; ci += sumIm[at]; if (++at == P) at = 0; }
        cr /= (double)count; ci /= (double)count;
        for (size_t k = 0, at = (top + skip) % P; k < count; k++) { const double dr = sumRe[at] - cr, di = sumIm[at] - ci; rest += dr * dr + di * di; if (++at == P) at = 0; }
        rest /= (double)count;
        const double pr = sumRe[top] - cr, pi = sumIm[top] - ci, power = pr * pr + pi * pi, ref = std::max(E - std::hypot(cr, ci), 0.02 * E);
        out.over = power / std::max(rest, 1e-30); out.at = top; out.corr = cd(pr, pi);
        return power > kLookLevel * kLookLevel * ref * ref && out.over > (tsb ? kLookPowerTsb : thin > 1 ? kLookPowerThin : kLookPower);
    }
    // the resampled samples: acquisition, then symbol by symbol
    void symbolLoop() {
        for (;;) {
            if (state == 0) {
                const size_t need = searchSamples();
                if (buf.size() < need) break;
                if (acquire()) { misses = 0; continue; }
                misses = agreeCount ? 0 : misses + 1;
                const size_t drop = buf.size() - need / 2;
                buf.erase(buf.begin(), buf.begin() + (long)drop);
                base += (int64_t)drop;
                if (misses >= kMisses && pos >= awakeTo) {   // nothing there: rest, from a look at the last samples on
                    pos = std::max(rawBase, pos - (int64_t)lookWindow());
                    searchAgain();
                    estimateAgain();                 // the next signal may be somewhere else
                    // looks that answer time after time with nothing to acquire: a signal far too weak
                    if (pause > 0) longerPause(); else pause = kPauseLeast / 2;
                }
                break;
            }
            if (!step()) break;
            if (resting) break;                  // the search started again (another guess of the channel's place)
            if (state == 0) continue;
            const int64_t keep = (int64_t)std::llround(symStart) - 2 * (N + G) - 64;
            if (keep - base > (int64_t)(1 << 18)) {
                const size_t drop = (size_t)(keep - base);
                buf.erase(buf.begin(), buf.begin() + (long)drop);
                base += (int64_t)drop;
            }
        }
    }
    // The end of the input: the block that is not complete, a last look at the end (a signal may have begun after the one before), and the
    // packets the decoder thread still has.
    void finish() {
        const uint64_t mine = setup;
        pump(true);
        if (setup != mine) return;
        const int64_t last = arrived - (int64_t)lookWindow();
        if (resting && last > pos && look(last)) { wake(last); work(); }
        if (setup != mine) return;
        demod.drain();
        deliver();
        if (setup != mine) return;
        publish();
    }
    void deliver() {
        pktBuf.clear();
        const size_t n = demod.takeMerged(pktBuf);
        if (n) { packetsOut += n; detect = 3; if (cb) cb(pktBuf.data(), n, streamSecs); streamSecs = 0; }
    }

    // ------------------------------------------------------------------ acquisition: mode and guard interval from the cyclic prefix
    bool acquire() {
        struct Cand { double score; int m, g; int64_t pos; cd corr; };
        Cand best{0, -1, -1, 0, cd(0, 0)};
        const int64_t b0 = base;
        // ISDB-TSB: with guards of 8 or 16 samples the magnitude of one window's correlation is mostly noise (it never averages away); the complex
        // sum over many symbols does, as the carrier offset turns every symbol's prefix the same way: the same measure as a look
        if (tsb) {
            Answer a;
            if (guardAnswers(buf.data(), buf.size(), &a)) { best.m = a.m; best.g = a.g; best.pos = b0 + (int64_t)a.at; best.corr = a.corr; }
        } else
        for (int m = 1; m <= 3; m++) {
            const int n = isdbt::fftN(m);
            const int64_t avail = (int64_t)buf.size();
            if (avail < (int64_t)(6.0 * (n + n / 4) + n + n / 4)) continue;
            const int64_t B = std::min<int64_t>(avail, (int64_t)(8 * (n + n / 4) + n));
            const int64_t Dn = B - n;
            std::vector<cd> cum((size_t)Dn + 1);
            std::vector<double> en((size_t)Dn + 1);
            cd acc = 0; double ea = 0;
            cum[0] = 0; en[0] = 0;
            for (int64_t i = 0; i < Dn; i++) {
                const cf32 a = buf[buf.size() - (size_t)B + (size_t)i], b = buf[buf.size() - (size_t)B + (size_t)i + (size_t)n];
                acc += cd(a.real(), a.imag()) * std::conj(cd(b.real(), b.imag()));
                ea += 0.5 * (std::norm(a) + std::norm(b));
                cum[(size_t)i + 1] = acc; en[(size_t)i + 1] = ea;
            }
            for (int g = 0; g < 4; g++) {
                const int G_ = isdbt::guardSamples(m, g), P = n + G_;
                const int64_t D = Dn - G_;
                if (D < (int64_t)P * 3) continue;
                std::vector<double> F((size_t)P, 0.0);
                std::vector<cd> Fc((size_t)P, cd(0, 0));
                std::vector<int> cnt((size_t)P, 0);
                for (int64_t d = 0; d < D; d++) {
                    const cd c = cum[(size_t)(d + G_)] - cum[(size_t)d];
                    const double e = en[(size_t)(d + G_)] - en[(size_t)d];
                    const double r = e > 1e-12 ? std::abs(c) / e : 0.0;
                    F[(size_t)(d % P)] += r; Fc[(size_t)(d % P)] += c; cnt[(size_t)(d % P)]++;
                }
                double mx = 0, mean = 0; int arg = 0;
                for (int i = 0; i < P; i++) { if (cnt[(size_t)i]) F[(size_t)i] /= cnt[(size_t)i]; mean += F[(size_t)i]; if (F[(size_t)i] > mx) { mx = F[(size_t)i]; arg = i; } }
                mean /= P;
                const double ratio = mean > 0 ? mx / mean : 0;
                const double score = mx * std::min(ratio, 12.0) / 12.0;
                // Two strong paths a long guard interval apart flatten the peak to twice its width and half its height (a ratio of 2.5 at 1/4)
                const bool flat = G_ >= 256 && mx > 0.2 && ratio > 1.8;
                if (mx > 0.12 && (ratio > 3.0 || flat) && score > best.score) {
                    best.score = score; best.m = m; best.g = g;
                    const int64_t first = b0 + (int64_t)buf.size() - B;
                    best.pos = first + arg;
                    best.corr = Fc[(size_t)arg] / (double)std::max(1, cnt[(size_t)arg]);
                }
            }
        }
        if (best.m < 0) { agreeCount = 0; return false; }
        detect = std::max(detect.load(), 1);
        if (best.m == agreeMode && best.g == agreeGi) agreeCount++; else { agreeMode = best.m; agreeGi = best.g; agreeCount = 1; }
        if (agreeCount < 2) return false;
        mode = best.m; gi = best.g; N = isdbt::fftN(mode) / dec(); G = isdbt::guardSamples(mode, gi) / dec(); K = totalCarriers(mode); kc = centerCarrier(mode);
        const int P = N + G;
        int64_t s = best.pos;
        while (s < base + (int64_t)buf.size() - (int64_t)(6 * P)) s += P;
        while (s - P >= base + 16) s -= P;
        symStart = (double)s;
        timingAcc = 0; cumStep = 0; placed = 0; window.reset(N, G); clockMarkSym = 0; cfoPhase = 0; cfoPhaseValid = false;
        epsFrac = -std::arg(best.corr) / (2 * M_PI);
        intShift = 0;
        back = std::min(G / 4, 24);
        fft = std::make_unique<Fft>(N);
        fbuf.assign((size_t)N, cf32(0, 0));
        const double spacing = fs / N;
        R = std::max(8, std::min(80, (int)std::ceil(60e3 / spacing)));
        spec.clear(); specBase = 0; huntFails = 0; sinceHunt = 0; tmccOk = false; prevTmcc.clear(); tmccSoft.clear(); tmccFailures = 0;
        doubtCorr = 0; doubtEnergy = 0; doubtSymbols = 0;
        absSym = 0;
        state = 1;
        return true;
    }

    // ------------------------------------------------------------------ one symbol
    void transform(int64_t s) {
        DECT2_STAGE("isdbt.fft");
        const int64_t w = s + G - back;
        // once the whole-carrier part of the offset is known it is removed here as well: it makes the carriers turn by 2 pi * shift * G / N
        // from one symbol to the next, which the differential detection must not see
        const double eps = epsFrac + (state == 2 ? (double)intShift : 0.0);
        // the phase of the derotation is accumulated from symbol to symbol: a change of the estimate then only changes the rate, it does not
        // make the phase of everything that follows jump by 2 pi * change * (time since the start)
        if (cfoPhaseValid) cfoPhase -= 2.0 * M_PI * eps * (double)(w - cfoPhaseW) / N;
        cfoPhaseW = w; cfoPhaseValid = true;
        cfoPhase = std::fmod(cfoPhase, 2.0 * M_PI);
        dsp::spin(&at(w), fbuf.data(), (size_t)N, cfoPhase, -2.0 * M_PI * eps / N);
        fft->forward(fbuf.data());
        // Every whole-sample step of the timing loop moved the window and gave the carriers a phase ramp of 2 pi k / N; take the steps back out so
        // that the carriers stay comparable from one symbol to the next (the slope that remains is the clock drift, which the demodulator follows)
        if (cumStep != 0 && !getenv("ISDBT_NOCOMP")) {
            const double stepPh = -2.0 * M_PI * (double)(cumStep % N) / N;   // a window d samples later sees X[k] e^{+j 2 pi k d / N}
            dsp::spin(fbuf.data(), fbuf.data(), (size_t)N / 2, 0, stepPh);
            dsp::spin(fbuf.data() + N / 2, fbuf.data() + N / 2, (size_t)N / 2, -stepPh * (N / 2), stepPh);
        }
    }

    // the sum of a[i] conj(b[i]): in vectors of four, single precision over short pieces and double over all
    static cd guardSum(const cf32* a, const cf32* b, int n) {
        typedef float V4 __attribute__((vector_size(16)));
        const float* x = reinterpret_cast<const float*>(a);
        const float* y = reinterpret_cast<const float*>(b);
        double re = 0, im = 0;
        int i = 0;
        while (i + 8 <= n) {
            V4 r[4] = {}, q[4] = {};
            for (const int e = i + std::min(256, (n - i) / 8 * 8); i < e; i += 8)
                for (int k = 0; k < 4; k++) {
                    V4 u, v;
                    std::memcpy(&u, x + 2 * i + 4 * k, 16); std::memcpy(&v, y + 2 * i + 4 * k, 16);
                    r[k] += u * v;                                                // the real part in pairs
                    q[k] += u * V4{v[1], v[0], v[3], v[2]};                        // re im', im re'
                }
            const V4 rs = (r[0] + r[1]) + (r[2] + r[3]), qs = (q[0] + q[1]) + (q[2] + q[3]);
            re += (double)(rs[0] + rs[1] + rs[2] + rs[3]);
            im += (double)((qs[1] - qs[0]) + (qs[3] - qs[2]));
        }
        for (; i < n; i++) { const cd p = cd(a[i].real(), a[i].imag()) * std::conj(cd(b[i].real(), b[i].imag())); re += p.real(); im += p.imag(); }
        return {re, im};
    }

    void cpTrack(int64_t s, double& err, double& epsRaw, double& mag) {
        DECT2_STAGE("isdbt.guard");
        double bestM = -1; int bestD = 0; cd bestC = 0;
        double ms[13];
        // one long sum, then a product leaves and a product enters for every step of the window
        const cf32* const a0 = &at(s - 6);
        const cf32* const b0 = a0 + N;
        (void)at(s + 5 + G + N);
        auto product = [&](int i) { const cf32 a = a0[i], b = b0[i]; return cf32(a.real() * b.real() + a.imag() * b.imag(), a.imag() * b.real() - a.real() * b.imag()); };
        cd c = guardSum(a0, b0, G);
        for (int d = -6; d <= 6; d++) {
            if (d > -6) { const cf32 in = product(d + 5 + G), out = product(d + 5); c += cd((double)in.real() - out.real(), (double)in.imag() - out.imag()); }
            const double m = std::abs(c);
            ms[d + 6] = m;
            if (m > bestM) { bestM = m; bestD = d; bestC = c; }
        }
        double frac = 0;
        if (bestD > -6 && bestD < 6) {
            const double a = ms[bestD + 5], b = ms[bestD + 6], c = ms[bestD + 7];
            const double den = a - 2 * b + c;
            if (den < 0) frac = 0.5 * (a - c) / den;
        }
        err = bestD + frac;
        epsRaw = -std::arg(bestC) / (2 * M_PI);
        mag = bestM;
    }
    // The search for the TMCC takes up to 1224 symbols, 1.5 s in mode 3 of ISDB-TSB: it ends where the symbols it follows have no guard interval.
    // Noise reaches about 1 to 3 (the filter colours it) of the measure below, a signal that can be read 100 and more.
    bool noGuard(int64_t s) {
        cd c = 0; double e = 0;
        for (int i = 0; i < G; i++) { const cf32 a = at(s + i), b = at(s + i + N); c += cd(a.real(), a.imag()) * std::conj(cd(b.real(), b.imag())); e += 0.5 * (std::norm(a) + std::norm(b)); }
        doubtCorr += c; doubtEnergy += e;
        if (++doubtSymbols < 64) return false;
        const bool none = std::norm(doubtCorr) * 64.0 * G < 8.0 * doubtEnergy * doubtEnergy;
        doubtCorr = 0; doubtEnergy = 0; doubtSymbols = 0;
        return none;
    }
    static double wrap(double v) { while (v > 0.5) v -= 1; while (v < -0.5) v += 1; return v; }

    // The radio's sample clock is a few ppm off: the symbols then drift against the window. The drift of the timing loop over a few hundred
    // symbols gives the error, and the resampler's ratio follows it (otherwise the carriers turn into each other at the band edges).
    void trackClock() {
        if (decimate == false && !rateOk) return;
        const double tau = (double)(cumStep - placed) + timingAcc;
        if (clockMarkSym == 0 || symbols < clockMarkSym) { clockMarkSym = symbols + 1; clockMarkTau = tau; return; }
        const uint64_t span = symbols - (clockMarkSym - 1);
        if (span < 200) return;
        // the timing loop wanders a few samples on its own (echoes, noise): only a drift well beyond that counts, however long it takes
        if (std::fabs(tau - clockMarkTau) < 8.0) return;
        const double eps = (tau - clockMarkTau) / ((double)span * (double)(N + G));   // window moved later by eps of the symbol length per symbol
        const double adj = std::max(-2e-4, std::min(2e-4, eps)) * 0.8;
        resampler.scaleStep(1.0 + adj);
        sroPpm += adj * 1e6;
        if (getenv("ISDBT_DEBUG")) fprintf(stderr, "[isdbt] clock: drift %.1f ppm, resampler adjusted, total %.1f ppm\n", eps * 1e6, sroPpm);
        clockMarkSym = symbols + 1; clockMarkTau = tau;
    }

    bool step() {
        const int P = N + G;
        int64_t s = (int64_t)std::llround(symStart);
        if (s + P + N + 32 > end()) return false;
        if (s - 16 < base) { symStart += P; return true; }
        double terr, eraw, mag;
        cpTrack(s, terr, eraw, mag);
        if (tsb && state == 1 && noGuard(s)) { state = 0; detect = 0; agreeCount = 0; spec.clear(); return true; }
        // Under strong echoes the correlation's peak wanders between the paths: once the impulse response has placed the window, only the drift of
        // the clock moves it (processLocked), and the next look at the impulse response
        const bool ir = state == 2 && window.anchored();
        if (!ir) timingAcc += 0.08 * terr;
        // a whole-sample step moves the window from the next symbol on (this one's start s is already taken), so its compensation (cumStep)
        // starts with the next symbol too; counting it for this symbol gave it a phase ramp of one sample across the band
        int64_t stepNow = 0;
        if (std::fabs(timingAcc) >= 1.0) { const double stp = std::round(timingAcc); symStart += stp; timingAcc -= stp; stepNow = (int64_t)stp; }
        const double d = wrap(eraw - epsFrac);
        epsFrac += 0.15 * d;
        // (not in the search for the TMCC: near half a carrier the stored symbols would jump from one carrier to the next and back)
        if (state == 2 && (epsFrac > 0.5 || epsFrac < -0.5)) {
            const double stp = epsFrac > 0 ? 1.0 : -1.0;
            epsFrac -= stp;
            intShift += (int)stp;
        }
        transform(s);
        cumStep += stepNow;
        trackClock();
        symStart += P;
        if (state == 1) { huntStore(); absSym++; }
        else {
            if (!tsb && (!ir || absSym % 4 == 0)) window.foldPrefix(&at(s), s);
            const uint64_t mine = setup;
            processLocked();
            if (setup != mine) return false;
            absSym++;
            if (state == 2) followPaths();
        }
        symbols++;
        return true;
    }

    void followPaths() {
        if (demod.takeJump()) window.reset(N, G);
        const double d = -demod.slopeDelay();
        if (window.anchored()) timingAcc += d - lastDelay;
        lastDelay = d;
        const std::vector<cf32>& g = demod.windowGrid();
        if (g.empty()) return;
        window.addGrid(g.data(), (int)g.size());
        int move = 0; double lo = 0, hi = 0;
        if (!window.place((int64_t)std::llround(symStart), (double)back + (double)cumStep - d, move, lo, hi)) return;
        symStart += move; cumStep += move; placed += move;
        demod.setPaths(lo, hi);
        if (getenv("ISDBT_DEBUG")) fprintf(stderr, "[isdbt] paths %.0f .. %.0f samples from the window, moved %d\n", lo - (back + (double)cumStep - d), hi - (back + (double)cumStep - d), move);
    }

    // ------------------------------------------------------------------ TMCC search
    void huntStore() {
        std::vector<cf32> w((size_t)(K + 2 * R));
        // window bin j holds carrier k with the shift s: j = k + s + R, the FFT bin is k + s - kc
        for (int j = 0, b = (((-R - kc) % N) + N) % N; j < K + 2 * R; j++) { w[(size_t)j] = fbuf[(size_t)b]; if (++b == N) b = 0; }
        if (spec.empty()) specBase = absSym;
        spec.push_back(std::move(w));
        sinceHunt++;
        const bool due = (int)spec.size() >= 2 * kSymbolsPerFrame + 16 && sinceHunt >= 100;
        // 13 segments show after 100 symbols already whether there is a TMCC and whether it is strong enough
        if ((due || (!tsb && spec.size() == 100)) && !promising()) { giveUp(); return; }
        if (!due) return;
        sinceHunt = 0;
        if (hunt()) { state = 2; spec.clear(); spec.shrink_to_fit(); }
        else if (wantTsb) { const int w = wantTsb; wantTsb = 0; tried3 = true; spec.clear(); setTsb(w); }
        else if (++huntFails >= 8) giveUp();
        else {
            const size_t drop = 100;
            spec.erase(spec.begin(), spec.begin() + (long)drop);
            specBase += drop;
        }
    }
    // Nothing that can be read here: the next guess of the channel's place, after a pause that grows from failure to failure. A signal that is
    // too weak, or another one with the same guard interval, would keep the search busy for ever.
    void giveUp() {
        state = 0; detect = 1; agreeCount = 0; tmccOk = false; spec.clear();
        if (!(tsbAuto && tsb == 3 && ++fails3 < kTries3)) {
            const bool all = mixCand.size() <= 1 || candIdx + 1 >= mixCand.size();
            nextCandidate();
            if (all) estimateAgain();        // every place failed: the signal may have moved
        }
        searchAgain();
        longerPause();
    }
    void longerPause() {
        pause = std::min(std::max(2 * pause, kPauseLeast), kPauseMost);
        quietUntil = pos + (int64_t)(pause * inRate);
    }

    // The TMCC carriers of all segments carry the same bits, as sign changes from symbol to symbol. Their products with the symbol before, each
    // divided by the carrier's mean power, add up to a real value of either sign where the carriers are the right ones, and to a value of any
    // phase elsewhere. (The carriers of a differential segment include those of a synchronous one, which are enough here.)
    struct Place { double fit = 0, level = 0; int s = 0; bool mir = false; };   // fit: 1 real values only, 0 any phase; level: see kReadable
    std::vector<int> commonCarriers() const {
        std::vector<int> ks;
        for (int p = firstPosition(tsb); p <= lastPosition(tsb); p++) for (int k : tmccCarriers(mode, p, false)) ks.push_back(k);
        return ks;
    }
    // the shifts and directions that fit the last H symbols, the best first
    std::vector<Place> places(size_t H) const {
        const std::vector<int> ks = commonCarriers();
        const size_t W = spec[0].size(), from = spec.size() - H, shifts = (size_t)(2 * R + 1);
        std::vector<float> scale(W, 0.f), re(W), im(W);
        for (size_t n = from; n < spec.size(); n++) for (size_t j = 0; j < W; j++) scale[j] += std::norm(spec[n][j]);
        for (float& v : scale) v = v > 0 ? (float)H / v : 0.f;
        std::vector<cd> square(2 * shifts, cd(0, 0));
        std::vector<double> power(2 * shifts, 0.0);
        for (size_t n = from + 1; n < spec.size(); n++) {
            const float* a = reinterpret_cast<const float*>(spec[n].data());
            const float* c = reinterpret_cast<const float*>(spec[n - 1].data());
            for (size_t j = 0; j < W; j++) {
                re[j] = (a[2 * j] * c[2 * j] + a[2 * j + 1] * c[2 * j + 1]) * scale[j];
                im[j] = (a[2 * j + 1] * c[2 * j] - a[2 * j] * c[2 * j + 1]) * scale[j];
            }
            for (size_t i = 0; i < shifts; i++) {
                float r0 = 0, i0 = 0, r1 = 0, i1 = 0;
                for (int k : ks) { const size_t j = (size_t)k + i, m = W - 1 - j; r0 += re[j]; i0 += im[j]; r1 += re[m]; i1 -= im[m]; }
                square[2 * i] += cd(r0 * r0 - i0 * i0, 2 * r0 * i0); power[2 * i] += r0 * r0 + i0 * i0;
                square[2 * i + 1] += cd(r1 * r1 - i1 * i1, 2 * r1 * i1); power[2 * i + 1] += r1 * r1 + i1 * i1;
            }
        }
        std::vector<Place> out;
        for (size_t i = 0; i < 2 * shifts; i++) {
            Place q; q.s = (int)(i / 2) - R; q.mir = i % 2 != 0;
            const double real = (square[i] * std::polar(1.0, -4.0 * M_PI * q.s * (double)G / (double)N)).real();   // the turn by the shift, twice
            q.fit = power[i] > 0 ? real / power[i] : 0;
            q.level = std::sqrt(std::max(0.0, real) / (double)(H - 1)) / (double)ks.size();
            if (q.fit > (tsb ? 0.25 : 0.3)) out.push_back(q);
        }
        std::sort(out.begin(), out.end(), [](const Place& x, const Place& y) { return x.fit != y.fit ? x.fit > y.fit : x.s != y.s ? x.s < y.s : x.mir < y.mir; });
        return out;
    }
    // the level of the better half of the 13 segments: the others may lie under an interferer or in a fade
    double betterHalf(const Place& q, size_t H) const {
        const size_t from = spec.size() - H, W = spec[0].size();
        const cd unturn = std::polar(1.0, -2.0 * M_PI * q.s * (double)G / (double)N);
        const std::vector<int> ks = commonCarriers();
        const size_t each = ks.size() / kSegments;
        std::vector<double> scale(ks.size(), 0.0), v(ks.size());
        std::array<double, kSegments> level{};
        auto cell = [&](size_t n, size_t i) { const size_t j = (size_t)(ks[i] + q.s + R); return q.mir ? std::conj(spec[n][W - 1 - j]) : spec[n][j]; };
        for (size_t i = 0; i < ks.size(); i++) { for (size_t n = from; n < spec.size(); n++) scale[i] += std::norm(cell(n, i)); scale[i] = scale[i] > 0 ? 1 / scale[i] : 0; }
        for (size_t n = from + 1; n < spec.size(); n++) {
            double sum = 0;
            for (size_t i = 0; i < ks.size(); i++) sum += v[i] = (cd(cell(n, i) * std::conj(cell(n - 1, i))) * unturn).real() * scale[i];
            for (size_t i = 0; i < ks.size(); i++) level[i / each] += (sum < 0 ? -v[i] : v[i]) / (double)each;
        }
        std::sort(level.begin(), level.end(), std::greater<double>());
        double m = 0;
        for (int i = 0; i < 7; i++) m += level[(size_t)i] / 7;
        return m;
    }
    bool promising() const {
        const size_t H = std::min(spec.size(), (size_t)(tsb ? kSymbolsPerFrame : 100));
        const std::vector<Place> found = places(H);
        for (size_t i = 0; i < found.size() && (tsb || i < 3); i++) if ((tsb ? found[i].level : betterHalf(found[i], H)) >= kReadable) return true;
        return false;
    }

    // the carriers of a mirrored signal are the other way round and conjugated
    void mirrorSpec() {
        for (std::vector<cf32>& w : spec) {
            std::reverse(w.begin(), w.end());
            for (cf32& v : w) v = std::conj(v);
        }
    }
    // a TMCC word that was read: its place, and the start of its frame in spec
    struct Hit { double score = -1; Place at; int f = 0, pos = 0; bool diff = false; Tmcc t; Params q; uint8_t info[kTmccInfoBits] = {}; };
    // The TMCC alone does not always tell the direction: in one segment of mode 2 its two carriers, mirrored, are the same pair 15 carriers
    // further. So everything that can be read is, and the place where the pilots fit too is taken.
    bool hunt() {
        std::vector<Place> found = places(spec.size());
        if (!tsb && found.size() > 8) found.resize(8);
        Hit best;
        for (bool mir : {false, true}) {
            if (mir) mirrorSpec();
            for (const Place& q : found) { Hit h; h.at = q; if (q.mir == mir && !wantTsb && huntAt(h) && h.score > best.score) best = h; }
        }
        if (wantTsb || best.score < 0) { mirrorSpec(); return false; }
        if (best.at.mir) turnOver();
        accept(best);
        return true;
    }
    bool huntAt(Hit& h) {
        const int H = (int)spec.size(), s = h.at.s;
        std::vector<float> b((size_t)H);
        std::vector<double> num((size_t)H), den((size_t)H);
        // a shift of s carriers turns every carrier by 2 pi s G / N between symbols: take it out of the products
        const double th = 2.0 * M_PI * (double)s * (double)G / (double)N;
        const cf32 unturn((float)std::cos(th), (float)-std::sin(th));
        for (int pos = firstPosition(tsb); pos <= lastPosition(tsb) && !wantTsb; pos++) {
            for (int type = 0; type < 2; type++) {
                const bool diff = type == 0;
                const auto ks = tmccCarriers(mode, pos, diff);
                // soft bit values: a flip of the carrier's sign between consecutive symbols is a 1
                b[0] = 0;
                std::fill(num.begin(), num.end(), 0.0); std::fill(den.begin(), den.end(), 0.0);
                const float ur = unturn.real(), ui = unturn.imag();
                for (int k : ks) {   // carrier by carrier: each value is the new one once and the old one once, its magnitude is worked out once
                    const size_t j = (size_t)(k + s + R);
                    cf32 c = spec[0][j];
                    float mc = std::sqrt(std::norm(c));
                    for (int n = 1; n < H; n++) {
                        const cf32 a = spec[(size_t)n][j];
                        const float ma = std::sqrt(std::norm(a));
                        const float pr = a.real() * c.real() + a.imag() * c.imag(), pi = a.imag() * c.real() - a.real() * c.imag();
                        num[(size_t)n] += pr * ur - pi * ui;
                        den[(size_t)n] += ma * mc;
                        c = a; mc = ma;
                    }
                }
                for (int n = 1; n < H; n++) b[(size_t)n] = den[(size_t)n] > 0 ? (float)(-num[(size_t)n] / den[(size_t)n]) : 0.f;
                if (tryDecode(b, H, pos, diff, h)) return true;
            }
        }
        return false;
    }

    bool allSegmentsAgree(int s, int f, const uint8_t* info, bool even, const Params& q) {
        SegmentInfo seg[kSegments];
        if (!segmentLayout(q, seg)) return false;
        const double th = 2.0 * M_PI * (double)s * (double)G / (double)N;
        const cf32 unturn((float)std::cos(th), (float)-std::sin(th));
        uint8_t exp[2][kSymbolsPerFrame];
        tmccFrameBits(info, even, true, exp[0]);
        tmccFrameBits(info, even, false, exp[1]);
        // one pooled measure over the TMCC carriers of all segments: a carrier in a deep fade adds nothing and costs little, where a vote per segment
        // would lose the segments whose few carriers all fade together
        int used = 0;
        double c = 0, mag = 0;
        for (int pos = 0; pos < kSegments; pos++) {
            const int sn = kSegmentAtPosition[pos];
            if (seg[sn].layer < 0) continue;
            used++;
            const auto ks = tmccCarriers(mode, pos, seg[sn].diff);
            const uint8_t* e = exp[seg[sn].diff ? 0 : 1];
            for (int i = 1; i < kSymbolsPerFrame; i++) {
                const int n = f + i;
                if (n >= (int)spec.size()) break;
                for (int k : ks) {
                    const cf32 a = spec[(size_t)n][(size_t)(k + s + R)], cc = spec[(size_t)(n - 1)][(size_t)(k + s + R)];
                    const double num = (a * std::conj(cc) * unturn).real();
                    c += -num * (e[i] ? 1.0 : -1.0);
                    mag += math::mag(a) * math::mag(cc);
                }
            }
        }
        return used > 0 && mag > 0 && c / mag > 0.3;
    }

    // how well the TMCC carriers of all segments and the scattered pilots (the same again four symbols later) fit a word that was read
    double pilotsFit(int s, int f, const uint8_t* info, bool even, const Params& q) const {
        SegmentInfo seg[kSegments];
        if (!segmentLayout(q, seg)) return 0;
        const cd turn1 = std::polar(1.0, -2.0 * M_PI * s * (double)G / (double)N), turn4 = turn1 * turn1 * turn1 * turn1;
        uint8_t bits[2][kSymbolsPerFrame];
        tmccFrameBits(info, even, true, bits[0]);
        tmccFrameBits(info, even, false, bits[1]);
        double sum = 0, power = 0;
        std::vector<uint8_t> roles((size_t)carriersPerSegment(mode));
        for (int pos = firstPosition(tsb); pos <= lastPosition(tsb); pos++) {
            const int sn = kSegmentAtPosition[pos];
            if (seg[sn].layer < 0) continue;
            const size_t first = (size_t)(pos * carriersPerSegment(mode) + s + R);
            cd pilots = 0;
            for (int i = 0; i < kSymbolsPerFrame && f + i < (int)spec.size(); i++) {
                const std::vector<cf32>& a = spec[(size_t)(f + i)];
                segmentRoles(mode, sn, seg[sn].diff, i, roles.data());
                for (size_t k = 0; k < roles.size(); k++) {
                    const int back_ = roles[k] == kTMCC ? 1 : roles[k] == kSP ? 4 : 0;
                    if (!back_ || i < back_) continue;
                    const cf32 v = a[first + k], old = spec[(size_t)(f + i - back_)][first + k];
                    const cd c = cd(v * std::conj(old));
                    if (back_ == 4) pilots += c * turn4; else sum += (c * turn1).real() * (bits[seg[sn].diff ? 0 : 1][i] ? -1.0 : 1.0);
                    power += 0.5 * (std::norm(v) + std::norm(old));
                }
            }
            sum += std::abs(pilots);
        }
        return power > 0 ? std::max(0.0, sum / power) : 0;
    }

    bool tryDecode(const std::vector<float>& b, int H, int pos, bool diff, Hit& h) {
        for (int f = 0; f + kSymbolsPerFrame <= H; f++) {
            if (f >= kSymbolsPerFrame) break;
            // synchronising word and segment type
            double c = 0, mag = 0;
            for (int i = 0; i < 16; i++) { c += b[(size_t)(f + 1 + i)] * (kTmccSync0[i] ? 1.0 : -1.0); mag += std::fabs(b[(size_t)(f + 1 + i)]); }
            if (mag < 1e-6 || std::fabs(c) / mag < 0.55) continue;
            const bool even = c > 0;
            double ty = 0;
            for (int i = 17; i <= 19; i++) ty += b[(size_t)(f + i)];
            if ((ty > 0) != diff) continue;
            uint8_t w[184]; float rel[184];
            for (int i = 0; i < 184; i++) { const float v = b[(size_t)(f + 20 + i)]; w[i] = v > 0 ? 1 : 0; rel[i] = std::fabs(v); }
            if (!tmccCorrect(w, rel)) continue;
            Tmcc t;
            tmccUnpack(w, t);
            Params q; q.mode = mode; q.guard = gi; q.bwMhz = bw; q.tsb = tsb;
            if (!paramsFromTmcc(t, q)) continue;
            if (tsbAuto && tsb == 1 && !tried3 && t.sysId == 1 && inRate >= occupiedHz(3, bw) * 1.05) {
                int total = 0;
                for (int i = 0; i < 3; i++) if (t.cur[i].segments >= 1 && t.cur[i].segments <= 13) total += t.cur[i].segments;
                if (total == 3) { wantTsb = 3; return false; }   // a three-segment band: all of it, not only the centre
            }
            // every segment carries the same TMCC data: with the right shift the others agree as well (a wrong shift can land one carrier on a
            // TMCC carrier of another segment and look right on its own)
            uint8_t info[kTmccInfoBits];
            std::memcpy(info, w, kTmccInfoBits);
            if (!allSegmentsAgree(h.at.s, f, info, even, q)) continue;
            h.f = f; h.pos = pos; h.diff = diff; h.t = t; h.q = q;
            std::memcpy(h.info, info, kTmccInfoBits);
            h.score = pilotsFit(h.at.s, f, info, even, q);
            return true;
        }
        return false;
    }
    void accept(const Hit& h) {
        intShift = h.at.s; tmccSeg = kSegmentAtPosition[h.pos]; tmccDiff = h.diff; tmccK = tmccCarriers(mode, h.pos, h.diff);
        tmcc = h.t; prm = h.q; tmccOk = true;
        frameStartAbs = specBase + (uint64_t)h.f;
        tmccFailures = 0; secSinceTmcc = 0;
        pause = 0; fails3 = 0;
        if (tsb == 3) tried3 = shown3 = false;
        demod.configure(prm); window.reset(N, G); lastDelay = 0;
        demod.setDelayCentre((double)back + G / 2.0);
        demod.setTmccInfo(h.info);
        prevTmcc.clear(); tmccSoft.clear();
        detect = 2;
    }

    // ------------------------------------------------------------------ locked
    void processLocked() {
        Y.resize((size_t)K);
        if (tsb) {   // the narrow band only: the FFT bins of the other carrier numbers belong to other carriers
            std::fill(Y.begin(), Y.end(), cf32(0, 0));
            for (int k = firstPosition(tsb) * carriersPerSegment(mode); k <= edgeCarrier(mode, tsb); k++) Y[(size_t)k] = fbuf[(size_t)((((k - kc) % N) + N) % N)];
        } else
        for (int k = 0; k < K; k++) Y[(size_t)k] = fbuf[(size_t)((((k - kc) % N) + N) % N)];
        const int symIdx = (int)((absSym - frameStartAbs) % kSymbolsPerFrame);
        secSinceTmcc += (double)(N + G) / fs;
        demod.pushSymbol(Y.data(), symIdx);
        // TMCC bit of this symbol, from the corrected carriers
        const std::vector<cf32>& Yc = demod.corrected();
        float soft = 0;
        if (!prevTmcc.empty() && (int)Yc.size() == K) {
            double num = 0, den = 0;
            for (size_t j = 0; j < tmccK.size(); j++) { const cf32 a = Yc[(size_t)tmccK[j]], c = prevTmcc[j]; num += (a * std::conj(c)).real(); den += math::mag(a) * math::mag(c); }
            soft = den > 0 ? (float)(-num / den) : 0.f;
        }
        if (symbols % 3 == 0 && !prevTmcc.empty() && (int)Yc.size() == K) {
            tmccShow.clear();
            for (size_t j = 0; j < tmccK.size() && j < prevTmcc.size(); j++) { const cf32 z = Yc[(size_t)tmccK[j]] * std::conj(prevTmcc[j]); const float m = math::mag(z); if (m > 1e-9f) tmccShow.push_back(z / m); }
        }
        prevTmcc.resize(tmccK.size());
        if ((int)Yc.size() == K) for (size_t j = 0; j < tmccK.size(); j++) prevTmcc[j] = Yc[(size_t)tmccK[j]];
        if (symIdx == 0) tmccSoft.clear();
        tmccSoft.push_back(soft);
        streamSecs += (double)(N + G) / fs;
        deliver();
        if (symIdx == kSymbolsPerFrame - 1) verifyFrame();
    }

    void verifyFrame() {
        if ((int)tmccSoft.size() != kSymbolsPerFrame) return;
        const auto& b = tmccSoft;
        double c = 0, mag = 0;
        for (int i = 0; i < 16; i++) { c += b[(size_t)(1 + i)] * (kTmccSync0[i] ? 1.0 : -1.0); mag += std::fabs(b[(size_t)(1 + i)]); }
        bool ok = false;
        if (mag > 1e-6 && std::fabs(c) / mag > 0.4) {
            uint8_t w[184]; float rel[184];
            for (int i = 0; i < 184; i++) { const float v = b[(size_t)(20 + i)]; w[i] = v > 0 ? 1 : 0; rel[i] = std::fabs(v); }
            if (getenv("ISDBT_DEBUG2")) {
                uint8_t info[kTmccInfoBits]; tmccPack(tmcc, info);
                uint8_t ex[kSymbolsPerFrame]; tmccFrameBits(info, c > 0, tmccDiff, ex);
                int err = 0; std::string pos;
                for (int i = 0; i < 184; i++) if (w[i] != ex[20 + i]) { err++; char tmp[16]; snprintf(tmp, sizeof tmp, " %d(%.2f)", 20 + i, b[(size_t)(20 + i)]); pos += tmp; }
                fprintf(stderr, "[isdbt] raw bit errors %d:%s\n", err, pos.c_str());
            }
            if (tmccCorrect(w, rel)) {
                Tmcc t; tmccUnpack(w, t);
                Params q; q.mode = mode; q.guard = gi; q.bwMhz = bw; q.tsb = tsb;
                if (paramsFromTmcc(t, q)) {
                    ok = true;
                    tmcc = t;
                    if (!(q == prm)) { prm = q; demod.configure(prm); window.reset(N, G); lastDelay = 0; demod.setDelayCentre((double)back + G / 2.0); }
                    // the word can change without a change of the parameters (the switching countdown, the next parameters): the demodulator
                    // uses its TMCC bits as pilots
                    uint8_t inf2[kTmccInfoBits]; std::memcpy(inf2, w, kTmccInfoBits); demod.setTmccInfo(inf2);
                }
            }
        }
        if (getenv("ISDBT_DEBUG")) fprintf(stderr, "[isdbt] frame end abs %llu: tmcc %s (sync corr %.2f) eps %.3f shift %d\n", (unsigned long long)absSym, ok ? "ok" : "FAILED", mag > 0 ? c / mag : 0.0, epsFrac, intShift);
        if (ok) { tmccFailures = 0; secSinceTmcc = 0; }
        else if (++tmccFailures >= 4) { state = 0; detect = 1; agreeCount = 0; tmccOk = false; if (getenv("ISDBT_DEBUG")) fprintf(stderr, "[isdbt] lost\n"); }
    }

    // ------------------------------------------------------------------ telemetry
    void publish() {
        DECT2_STAGE("isdbt.telemetry");
        unseen = false;
        RxTelemetry t;
        t.standard = tsb ? 731 : 5;   // ISDB-TSB: family 730 (engine standard 732)
        t.rateOk = rateOk;
        t.decimating = decimate;
        t.inputRate = inRate; t.nativeRate = fs; t.isdbt.bwMhz = bw;
        t.state = state == 0 ? 0 : tmccOk ? 2 : 1;
        t.fftN = N; t.guard = G; t.giIdx = gi; t.carriers = K;
        t.cfoHz = (epsFrac + intShift) * fs / std::max(1, N) + (mirror ? -mixHz : mixHz);
        t.sroPpm = sroPpm;
        t.symbolsPerFrame = kSymbolsPerFrame;
        t.frameMs = N ? (double)kSymbolsPerFrame * (N + G) / fs * 1e3 : 0;
        t.symbols = symbols;
        t.dataValid = tmccOk;
        t.dataSnrDb = (float)demod.snrDb();
        t.cpSnrDb = t.dataSnrDb;
        t.eqData = demod.eqCells();
        t.eqCells = demod.pilotCells();
        t.p1Const = tmccShow;
        if (state == 2) {
            std::vector<cf32> Hf;
            demod.channel(Hf);
            const int dec = std::max(1, K / 2048);
            t.chMagDb.clear(); t.chPhase.clear();
            bool any = false;
            for (int k = 0; k < K; k += dec) { const float m = math::mag(Hf[(size_t)k]); any |= m > 0; t.chMagDb.push_back(20.f * std::log10(std::max(1e-6f, m))); t.chPhase.push_back(std::arg(Hf[(size_t)k])); }
            t.chValid = any; t.chDecim = dec; t.chCarriers = K;
            if (any) {
                t.irTauMin = -N / 16;
                if (tsb) {   // the narrow band only (its centre is the ISDB-T centre carrier): the whole carrier range does not fit the smaller FFT
                    const int k0 = firstPosition(tsb) * carriersPerSegment(mode), k1 = edgeCarrier(mode, tsb);
                    const std::vector<cf32> Hn(Hf.begin() + k0, Hf.begin() + k1 + 1);
                    impulseResponse(Hn, N, t.irTauMin, G + std::max(8, G / 4), back + G / 8, t.irDb);
                } else impulseResponse(Hf, N, t.irTauMin, G + std::max(8, G / 4), back + G / 8, t.irDb);
            }
            const std::vector<cf32>& Yc = demod.corrected();
            t.rawCells.clear();
            if ((int)Yc.size() == K) {
                const int st2 = std::max(1, K / 1500);
                for (int k = 0; k < K; k += st2) { const float m = math::mag(Hf[(size_t)k]); if (m > 1e-6f) t.rawCells.push_back(Yc[(size_t)k] / m); }
            }
        }
        t.secSinceP1 = secSinceTmcc;
        t.l1preOk = tmccOk; t.l1postOk = tmccOk;
        t.isdbt.tmccOk = tmccOk; t.isdbt.mode = mode; t.isdbt.guard = gi; t.isdbt.intShift = intShift; t.isdbt.secSinceTmcc = secSinceTmcc;
        t.isdbt.symbolIdx = tmccOk ? (int)((absSym - frameStartAbs) % kSymbolsPerFrame) : -1;
        uint64_t ok = 0, bad = 0;
        if (tmccOk) {
            t.isdbt.partial = prm.partial; t.isdbt.switching = tmcc.switching; t.isdbt.emergency = tmcc.emergency;
            for (int i = 0; i < 3; i++) {
                auto& L = t.isdbt.layer[i];
                const Layer& l = prm.layer[i];
                L.segments = l.segments; L.mod = l.mod; L.rate = l.rate; L.ti = l.ti;
                const LayerStats& st = demod.layerStats(i);
                L.packets = st.packets; L.rsClean = st.rsClean; L.rsCorrected = st.rsCorrected; L.rsFailed = st.rsFailed; L.viterbi = st.viterbiMargin; L.synced = st.synced;
                ok += st.rsClean + st.rsCorrected; bad += st.rsFailed;
            }
        }
        t.blocksOk = ok; t.blocksBad = bad;
        t.plpValid = tmccOk; t.plpFrames = ok + bad;
        t.plpMerDb = demod.snrDb();
        std::lock_guard<std::mutex> lk(mu);
        t.seq = ++seq;
        tel = std::move(t);
    }
};

namespace {
// for a call from another thread than the one that feeds: that one waits before its next chunk
struct Entry {
    std::atomic<int>& w;
    std::unique_lock<std::recursive_mutex> lk;
    template <class I> explicit Entry(I& i) : w(i.waiting), lk(i.run, std::defer_lock) { w++; lk.lock(); w--; }
};
}

IsdbtReceiver::IsdbtReceiver() : p_(new Impl) {}
IsdbtReceiver::~IsdbtReceiver() = default;

void IsdbtReceiver::configure(double inputRateHz, int bwMhz) {
    Impl& I = *p_;
    const Entry in(I);
    I.reset();
    I.tsb = 0; I.tsbAuto = false; I.tsbShown = 0;
    I.inRate = inputRateHz;
    I.bwSet = bwMhz == 6 || bwMhz == 7 || bwMhz == 8 ? bwMhz : 0;
    I.setWidth(I.bwSet ? I.bwSet : 6);
}

void IsdbtReceiver::configureTsb(double inputRateHz, int bwMhz, int segments) {
    Impl& I = *p_;
    const Entry in(I);
    I.reset();
    I.inRate = inputRateHz;
    I.tsbAuto = segments != 1 && segments != 3;
    I.tsb = I.tsbAuto ? 1 : segments; I.tsbShown = I.tsb;
    I.bwSet = bwMhz == 6 || bwMhz == 7 || bwMhz == 8 ? bwMhz : 0;
    I.setWidth(I.bwSet ? I.bwSet : 6);
}

int IsdbtReceiver::tsbSegments() const { return p_->tsbShown; }

void IsdbtReceiver::reset() {
    Impl& I = *p_;
    const Entry in(I);
    if (I.tsb || I.tsbAuto) configureTsb(I.inRate, I.bwSet, I.tsbAuto ? 0 : I.tsb); else configure(I.inRate, I.bwSet);
}
int IsdbtReceiver::channelWidth() const { return p_->bw.load(); }
void IsdbtReceiver::setPacketCallback(std::function<void(const uint8_t*, size_t, double)> cb) { const Entry in(*p_); p_->cb = std::move(cb); }
int IsdbtReceiver::detectLevel() const { return p_->detect.load(); }

void IsdbtReceiver::feed(const cf32* x, size_t n) {
    Impl& I = *p_;
    uint64_t was = 0;
    for (size_t i = 0; i < n;) {
        while (I.waiting > 0) std::this_thread::yield();
        const std::lock_guard<std::recursive_mutex> lk(I.run);
        if (i == 0) was = I.setup;
        if (!I.rateOk || I.setup != was) return;   // (after a reset the rest of this block is the old channel's)
        const size_t k = std::min(n - i, kChunk);
        I.take(x + i, k);
        i += k;
        const bool more = I.pump(false);
        if (I.setup != was) return;
        if (more || I.unseen) I.publish();
    }
}

void IsdbtReceiver::flush() {
    Impl& I = *p_;
    const Entry in(I);
    if (I.rateOk && !I.unseen) I.finish();
}

bool IsdbtReceiver::telemetry(RxTelemetry& out, uint64_t lastSeq) {
    Impl& I = *p_;
    std::lock_guard<std::mutex> lk(I.mu);
    if (I.tel.seq <= lastSeq) return false;
    out = I.tel;
    return true;
}

ModeTuning isdbtsbTuning() {
    ModeTuning t;
    t.stdMode = 732; t.id = "isdbtsb"; t.name = "ISDB-TSB";
    t.minMhz = 90; t.maxMhz = 770; t.defMhz = 100.0;
    t.sampleRate = 2.048e6;        // three segments of a 6 MHz raster are 1.29 MHz wide; one segment 0.43 MHz
    t.minSampleRate = 0.5e6;       // one segment
    t.bandwidthMhz = 1.3;
    return t;
}

} // namespace dect2
