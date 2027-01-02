// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dvbt_look.h"
#include "dvbt_simd.h"
#include "dect2/ofdm/csi_erase.h"
#include "dect2/common/mathconst.h"
#include "dect2/dvbt/dvbt_rx.h"
#include "dect2/dvbt/dvbt_fec.h"
#include "dect2/dsp/gpu_viterbi.h"
#include "dect2/common/stage_pipeline.h"
#include "dect2/common/stage_prof.h"
#include "dect2/channels/chan_locate.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/dsp/fast_phase.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/resampler.h"
#include "dect2/t2/t2.h"
#include "dect2/t2/t2ofdm.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <complex>
#include <cstdint>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

namespace dect2 {

using namespace dvbt;
using cd = std::complex<double>;

struct DvbtReceiver::Impl {
    // ---- input
    double inRate = 0, fn = 0, bwMhz = 8;
    double recentreHz = 40e3;     // the channel locator moves the mixer when the channel sits further than this from it (configure())
    RationalResampler resampler;
    bool decimate = false, rateOk = true;
    std::vector<cf32> dcOut;      // the input with the radio's DC offset taken out
    cf32 dc = cf32(0, 0);         // slow estimate of that offset
    // Sample clock correction. An 8K symbol is 10240 samples: a clock 80 ppm off moves the window by 0.8 samples per symbol, and inside one
    // symbol it spreads carrier k by k * 80e-6 of a carrier (a third of a carrier at the band edges), which the timing loop, moving only the
    // FFT window, cannot undo. Once the loop has learnt the drift it is handed to this resampler, which corrects the samples themselves.
    // Off (no cost) until the clock is measurably off. Local to this receiver; a shared clock_correct.h can replace it.
    // Merged (a radio rate that has to be resampled anyway, 10 Msps for 8 MHz): one ExactResampler takes the radio's samples straight to the native
    // rate and the clock correction only steers its step, instead of the rational resampler followed by a second, near-unity resampler: one
    // filter per sample instead of two (32 taps instead of 32 + 32 once the clock is corrected, which with a real radio is all the time).
    struct ClockCorrector {
        ExactResampler rs;
        bool on = false;
        bool merged = false;
        double nominal = 1.0;   // merged: input samples per output sample at the nominal rates
        std::vector<cf32> out;
        // 14 lobes: 32 taps at 10 -> 9.14 Msps (a whole number of 8-tap blocks; worst in-band error -42 dB, at the band-edge carriers only)
        void setMerged(double inRate, double outRate) { merged = rs.configure(inRate, outRate, 14) && !rs.passthrough(); nominal = rs.step(); }
        double ppm() const { return merged ? (rs.step() / nominal - 1.0) * 1e6 : on ? (rs.step() - 1.0) * 1e6 : 0.0; }
        void reset() { on = false; out.clear(); if (merged) { rs.reset(); rs.setStep(nominal); } }
        // the samples run fast by rel (positive: more samples than nominal): take that much more input per output sample
        void adjust(double rel, double rate) {
            if (merged) { rs.scaleStep(1.0 + rel); return; }
            if (!on) { rs.configure(rate, rate * (1.0 + 1e-9)); rs.scaleStep(1.0 + 1e-9); on = true; }
            rs.scaleStep(1.0 + rel);
        }
        void process(std::vector<cf32>& io) { if (!on || merged) return; out.clear(); rs.process(io.data(), io.size(), out); io.swap(out); }
    } clk;
    std::vector<cf32> stage;      // the input at the native rate, before the clock correction
    std::vector<cf32> buf;
    int64_t base = 0;
    int64_t end() const { return base + (int64_t)buf.size(); }
    // outside the buffered range reads as silence (a misplaced symbol must not crash the receiver)
    const cf32& at(int64_t i) const {
        static const cf32 kZero(0.f, 0.f);
        const int64_t k = i - base;
        return (k >= 0 && k < (int64_t)buf.size()) ? buf[(size_t)k] : kZero;
    }

    // ---- geometry / state
    int state = 0;                // 0 searching, 1 tracking (CP locked, waiting for TPS), 2 TPS locked and decoding
    int mode = -1, gi = -1, N = 0, G = 0, K = 0, kc = 0;
    double symStart = 0;          // absolute index of the CP start of the next symbol (kept integer; steps are rare)
    int tOff = 0;                 // where the cyclic-prefix correlation peak sits against symStart: moved off zero when the impulse response
                                  // shows paths outside the guard interval of the window that the peak gives (strong echoes, a pre-echo)
    double timingAcc = 0;         // fractional timing error accumulated by the loop
    double timingDrift = 0;       // samples per symbol the window drifts (sample clock offset), learnt by the loop
    int64_t prevWin = INT64_MIN;  // start of the previous symbol's FFT window
    int winShift = 0;             // this window's start minus (previous start + one symbol)
    double accPhi = 0, accSlope = 0;   // running common phase and phase ramp relative to the continual-pilot reference
    double epsFrac = 0;           // fractional carrier-frequency offset in subcarrier spacings (tracked)
    double rhoAvg = 0;            // usual strength of the cyclic-prefix correlation (|sum| / energy), from the symbols that were fine
    int edgeRun = 0;              // symbols in a row whose correlation peak sits at the edge of the tracking range
    int lowRun = 0;               // symbols in a row whose correlation has collapsed: the receiver has lost the symbol timing
    int intShift = 0;
    int intRange = 20;            // whole carriers the integer search covers each way: 50 ppm at the top of UHF (43 kHz), with margin
    bool intLocked = false;
    std::vector<double> intScore; // accumulated pilot-coherence metric per candidate shift
    std::vector<double> intScoreM;// the same for a mirrored spectrum (I and Q swapped by the radio or the file format)
    bool mirror = false;          // the input is conjugated on the way in (set when the mirrored pilot pattern wins)
    int intSymbols = 0;
    uint64_t absSym = 0;          // symbols processed since lock
    uint64_t followedSym = UINT64_MAX;   // the symbol at which the window last followed the timing peak (resync())
    int back = 0;
    std::unique_ptr<Fft> fft;
    std::vector<cf32> fbuf;
    std::vector<float> fre, fim;   // transform() works on these split arrays
    std::atomic<int> detect{0};
    std::atomic<bool> lpReq{false};
    std::atomic<int> computeMode{2};
    int agreeCount = 0, agreeMode = -1, agreeGi = -1;
    std::vector<double> acqCumR, acqCumI, acqEn, acqRr, acqF, acqMed;   // scratch of acquire()
    uint64_t searchSamples = 0;   // samples the acquisition has gone through without finding a signal (reduced search rate after 2 s)
    int64_t acqLastEnd = 0;

    // ---- TPS / frame sync
    std::vector<int8_t> tpsBitsSeen;  // per processed symbol (index = absSym - tpsBase)
    uint64_t tpsBase = 0;
    std::vector<cf32> prevTps;        // previous symbol's TPS carriers
    std::vector<cf32> prevCp;         // and its continual pilots (for the common phase turn between the two)
    bool prevValid = false;
    bool tpsOk = false;
    Params prm;
    int frameStartMod = 0;            // (absSym - frameStart) mod 68 = symbol index inside the frame
    uint64_t frameStartAbs = 0;
    int frameIdx = 0;
    uint64_t frameRefAbs = 0;         // the start of a frame whose index (in the super-frame of four) is frameRefIdx
    int frameRefIdx = 0;
    // After a resync the scattered pilots tell how many symbols were lost only modulo four. The symbols that follow are held back from the
    // error correction until their TPS bits have said the rest, then go in behind the right number of erased symbols.
    struct HeldSym { std::vector<cf32> eq; std::vector<float> n0; int symIdx; };
    std::vector<HeldSym> held;
    bool holding = false;
    uint64_t holdFrom = 0;
    int tpsFailures = 0;
    double secSinceTps = 0;
    int hypVotes[4] = {0, 0, 0, 0};   // scattered-pilot phase votes
    double hypScore[4] = {0, 0, 0, 0};

    // ---- channel estimation
    // The pilot grid, spacing 3 carriers. The points n = q + 4 m get their pilots in the same symbols, every fourth one: each of the four
    // classes q has a ring of rows, its last kHist estimates and the symbols they were made in (-1: none).
    static constexpr int kHist = 5, kTiDelay = 8;
    std::vector<cf32> grid;           // the newest estimates of all points; gatherGrid() fills it
    std::vector<float> gvRe[4], gvIm[4], pilotInv[4]; int gridM = 0, gvHead[4] = {0, 0, 0, 0};   // gridM: points of a row; pilotInv: 1 / the value sent
    int64_t gvT[4][kHist] = {}; int gridAge[4] = {255, 255, 255, 255}, gridCnt[4] = {0, 0, 0, 0};   // symbols since the last pilot, pilots averaged since it was last fresh
    void ageGrid() { for (int& a : gridAge) a = 255; }
    cf32 gridPoint(size_t n) const { const size_t q = n & 3, at = (size_t)(gvHead[q] * gridM) + (n >> 2); return cf32(gvRe[q][at], gvIm[q][at]); }   // its newest estimate
    void gatherGrid() {
        for (size_t n = 0; n < grid.size(); n++) grid[n] = gridPoint(n);
        if (lostPilot >= 0) grid[(size_t)lostPilot] = guessLost([&](size_t n) { return grid[n]; });
    }
    std::vector<float> cpInv;         // 1 / the value sent, for each continual pilot
    std::vector<cf32> cpRef;          // continual-pilot reference (channel at the continual pilot carriers)
    bool cpRefValid = false;
    GridInterpolator interp;
    std::vector<cf32> H;
    std::vector<cf32> Y;
    int gridFilled = 0;
    double sigma2 = 0.05;             // noise variance of Y (per complex carrier)
    double snrDb = 0;
    FecDecoder fec;
    uint64_t symbols = 0;
    std::function<void(const uint8_t*, size_t, double)> cb;

    // ---- telemetry
    std::mutex mu;
    RxTelemetry tel;
    uint64_t seq = 0;
    std::vector<cf32> eqShow, rawShow, tpsShow, pilotShow;
    // scratch of estimateAndDecode, kept between symbols (no allocation per symbol)
    std::vector<cf32> scrGrid, scrEq;
    std::vector<float> scrN0;
    ofdm::CarrierInterference carrierErase;   // erases carriers hit by a narrowband interferer (core/include/dect2/ofdm/csi_erase.h)
    const bool flatN0 = ofdm::envOn("DECT2_OFDM_FLAT_N0");   // A/B tests only: no channel-state weighting
    // the plots are read about 30 times a second: they are rebuilt every ~25 ms of signal, not every six symbols, and only copied into the telemetry when new
    uint64_t showSeq = 0, pubShowSeq = ~0ull;
    uint64_t lastShowSym = 0; bool showEver = false;
    std::vector<float> chMag, chPh;
    std::vector<float> irDb;
    int irTauMin = 0;
    double cfoHz = 0;
    int64_t lastPublishSym = -100;

    ChannelLocator locator;       // where the channel sits in the input band (not reset with the acquisition)
    ChannelMixer mixer;

    // ---- rest on noise. Without a signal the input is only kept, and at fixed places of it (every restEvery samples, whatever the blocks it
    // comes in) the last lookLen samples are searched for a cyclic prefix (dvbt_look.h). When they hold one, everything kept goes through the
    // receiver, so the start of a signal is not lost. The times below are in native-rate samples, a narrow channel is slower in everything, but
    // for those a listener waits: kLookEvery and kPause are real seconds.
    static constexpr double kSec = 64e6 / 7;         // a second of an 8 MHz channel
    static constexpr int64_t kStartAwake = (int64_t)(0.25 * kSec);   // awake without any sign of a signal: after configure(),
    static constexpr int64_t kLookAwake = (int64_t)(0.25 * kSec);    // after a look that found something
    static constexpr int64_t kLostAwake = (int64_t)(5 * kSec);       // and after a signal that was received (a fade)
    static constexpr int64_t kFirstTry = (int64_t)(2 * kSec), kNextTry = (int64_t)(1 * kSec);   // awake with a prefix but no continual pilots: not DVB-T, or far too weak
    static constexpr double kLookEvery = 0.2, kPause = 0.4;   // the longest time between two looks (unless one look is longer), and what is left alone after a try
    static constexpr size_t kMostKept = 3u << 20;    // input samples; a rate that needs more for one look does not rest
    PrefixLook looker;
    bool canRest = false, resting = false, keptGap = false;
    size_t lookLen = 0, restEvery = 0, restNeed = 0;   // input samples
    std::vector<cf32> kept, lookBuf;
    int64_t quiet = 0, awakeFor = kStartAwake;       // native samples without a sign of a signal, and how many of them are waited for
    int64_t tried = 0, tryFor = kFirstTry;           // native samples awake without TPS or pilots since the last look that found nothing
    int64_t pauseLeft = 0;                           // the same answer again is left alone for a while
    uint64_t taken = 0;                              // input samples so far: the end of what is kept
    PrefixLook::Answer before;                       // of the last look in this pause
    double beforeAt = 0; bool beforeSet = false;     // and where in the input its prefix was
    int nothing = 0, otherMode = -1, otherGi = -1;
    PrefixLook::Answer answer;                       // of the look that woke the receiver last
    void restConfigure() {
        const double r = inRate / fn;
        lookLen = (size_t)std::ceil((double)PrefixLook::kSamples * r) + 64;
        restEvery = std::min(std::max((size_t)(std::min(0.08 * kSec, kLookEvery * fn) * r), lookLen), kMostKept);
        canRest = rateOk && lookLen <= kMostKept / 2;
        restReset();
    }
    void restReset() {
        resting = keptGap = false; std::vector<cf32>().swap(kept); quiet = tried = 0; awakeFor = kStartAwake; tryFor = kFirstTry;
        pauseLeft = 0; taken = 0; beforeSet = false; nothing = 0; otherMode = otherGi = -1; answer = PrefixLook::Answer();
    }
    void startRest() { resting = true; keptGap = false; kept.clear(); restNeed = lookLen; quiet = 0; awakeFor = kLookAwake; }
    // after n native samples went through the receiver
    void restCheck(int64_t n) {
        if (!canRest) return;
        if (tpsOk) { quiet = tried = 0; awakeFor = kLostAwake; tryFor = kLostAwake + kFirstTry; nothing = 0; return; }
        // continual pilots at a whole carrier offset: this is DVB-T, and only an undamaged frame of its TPS is missing (impulses or a pulsed
        // interferer hit most of them). Another start would wait for the same frame, and miss those that go by in the pause
        if (state == 0 || !intLocked) tried += n;
        quiet = state == 0 && agreeCount == 0 ? quiet + n : 0;
        if (tried >= tryFor && fn > kSec / 4) {   // in a narrow channel a try takes so long that a pause of kPause saves nothing
            // a prefix, or something like it, that brings no TPS: another service, or a signal far below what decodes
            if (state != 0) { state = 0; agreeCount = 0; detect = 1; keptGap = true; }
            pauseLeft = (int64_t)(kPause * fn); beforeSet = false; tried = 0; tryFor = kNextTry; otherMode = otherGi = -1;
            startRest(); keptGap = true;
        } else if (quiet >= awakeFor) startRest();
    }
    // Is this another signal of the same kind than at the last look of the pause? The symbols of one transmitter follow each other without a gap
    // and its carrier stays: a prefix that is not a whole number of symbols further on, or that turned otherwise, is not the same signal
    bool moved(const PrefixLook::Answer& a, size_t len) {
        const double where = (double)(taken - len) * fn / inRate + a.place;
        bool m = false;
        if (beforeSet && a.mode == before.mode && a.gi == before.gi) {
            const int g = dvbt::guardSamples(a.mode, a.gi);
            m = std::fabs(std::remainder(where - beforeAt, (double)(fftN(a.mode) + g))) > g / 2 + 16 || std::fabs(std::remainder(a.turn - before.turn, 1.0)) > 0.1;
        }
        before = a; beforeAt = where; beforeSet = true;
        return m;
    }
    bool lookKept(size_t len) {
        DECT2_STAGE("dvbt.look");
        lookBuf.assign(kept.end() - (std::ptrdiff_t)len, kept.end());
        mixer.apply(lookBuf.data(), len);
        const std::vector<cf32>* v = &lookBuf;
        if (decimate) { stage.clear(); resampler.reset(); resampler.process(lookBuf.data(), len, stage); resampler.reset(); v = &stage; }
        const PrefixLook::Answer a = looker.look(v->data(), v->size());
        if (!a.yes) { if (++nothing >= 4) { tried = 0; tryFor = kFirstTry; pauseLeft = 0; } return false; }
        nothing = 0;
        if (pauseLeft > 0) {
            // what brought nothing last time is left alone, unless it has grown or is something else (seen twice)
            const bool other = a.mode != answer.mode || a.gi != answer.gi, again = other && a.mode == otherMode && a.gi == otherGi;
            otherMode = other ? a.mode : -1; otherGi = other ? a.gi : -1;
            if (!again && !moved(a, len) && a.strength < 1.3 * answer.strength) return false;
            pauseLeft = 0; tried = 0; tryFor = kFirstTry;
        }
        answer = a;
        return true;
    }
    void wake() {
        resting = false; quiet = 0;
        if (keptGap) { buf.clear(); agreeCount = 0; }   // samples between what the search still holds and what was kept are gone
        std::vector<cf32> k; k.swap(kept);
        const size_t used = work(k.data(), k.size(), false);
        if (used < k.size()) {   // at rest again already: the rest of it counts towards the next look
            kept.assign(k.begin() + (std::ptrdiff_t)used, k.end());
            restNeed = kept.size() < lookLen ? lookLen - kept.size() : restEvery;
        }
    }
    // the input from here on, DC taken out: kept and looked at while resting
    void take(cf32* x, size_t n) {
        while (n > 0) {
            if (!resting) { const size_t used = work(x, n, true); x += used; n -= used; taken += used; continue; }
            const size_t k = std::min(n, restNeed);
            locate(x, k);
            kept.insert(kept.end(), x, x + k); taken += k;
            x += k; n -= k; restNeed -= k; pauseLeft = std::max<int64_t>(0, pauseLeft - (int64_t)((double)k * fn / inRate));
            if (restNeed > 0) return;
            restNeed = restEvery;
            if (lookKept(lookLen)) { wake(); continue; }
            kept.erase(kept.begin(), kept.end() - (std::ptrdiff_t)lookLen);   // the end stays: a signal may have begun in it, too short to show
            keptGap = true;
        }
    }
    // The recording ends (or the caller waits for the decoder): what came since the last look gets one too
    void lookAtRest() {
        if (!resting || kept.size() < lookLen || restNeed == restEvery) return;
        if (lookKept(lookLen)) wake();
    }

    void restartAt(double hz) {
        const cf32 d = dc;
        reset();
        dc = d;
        mixer.set(hz, inRate);
    }

    void reset() {
        state = 0; mode = gi = -1; N = G = K = 0; symStart = 0; epsFrac = 0; intShift = 0; intLocked = false; rhoAvg = 0; lowRun = 0; streaming = false; phaseCheck = false; postResync = 0;
        intScore.clear(); intSymbols = 0; absSym = 0; followedSym = UINT64_MAX; fft.reset(); agreeCount = 0; agreeMode = agreeGi = -1; acqLastEnd = 0; searchSamples = 0;
        tpsBitsSeen.clear(); tpsBase = 0; prevTps.clear(); prevCp.clear(); prevValid = false; prevWin = INT64_MIN; tpsOk = false; tpsFailures = 0; secSinceTps = 0;
        for (int i = 0; i < 4; i++) { hypVotes[i] = 0; hypScore[i] = 0; }
        grid.clear(); ageGrid(); cpRef.clear(); cpRefValid = false; gridFilled = 0;
        fecReset(); held.clear(); holding = false; symbols = 0; detect = 0; pend.clear();
        buf.clear(); base = 0; resampler.reset(); dc = cf32(0, 0); clk.reset(); mirror = false;
        eqShow.clear(); rawShow.clear(); chMag.clear(); chPh.clear(); irDb.clear();
    }

    // ------------------------------------------------------------------ acquisition: FFT size and guard interval from the cyclic prefix
    bool acquire() {
        DECT2_STAGE("dvbt.acquire");
        struct Cand { double score; int mode, gi; int64_t pos; cd corr; };
        Cand best{0, -1, -1, 0, cd(0, 0)};
        const int64_t b0 = base;
        for (int m = 0; m < 3; m++) {   // 2K, 8K and the 4K mode of DVB-H
            const int n = fftN(m);
            // 6 symbols of the longest guard plus the correlation lag
            const int64_t avail = (int64_t)buf.size();
            if (avail < (int64_t)(6.0 * (n + n / 4) + n + n / 4)) continue;
            const int64_t B = std::min<int64_t>(avail, (int64_t)(8 * (n + n / 4) + n));
            const int64_t Dn = B - n;
            // products y[i] conj(y[i+n]) and energies, as cumulative sums (split real / imaginary rows, kept between calls: they were
            // allocated, 1.3 MB for 8K, on every search)
            acqCumR.resize((size_t)Dn + 1); acqCumI.resize((size_t)Dn + 1); acqEn.resize((size_t)Dn + 1);
            double* cumR = acqCumR.data(); double* cumI = acqCumI.data(); double* en = acqEn.data();
            {
                // the product written out: the same multiplications and sums as cd(a) * conj(cd(b)), one per statement (nothing fused), without
                // std::complex's NaN check per product
                double accR = 0, accI = 0, ea = 0;
                cumR[0] = 0; cumI[0] = 0; en[0] = 0;
                const cf32* pa = buf.data() + (buf.size() - B);
                const cf32* pb = pa + n;
                for (int64_t i = 0; i < Dn; i++) {
                    const double ar = pa[i].real(), ai = pa[i].imag(), br = pb[i].real(), bi = -(double)pb[i].imag();
                    const double ac = ar * br, bd = ai * bi, ad = ar * bi, bc = ai * br;
                    const double pr = ac - bd, pi = ad + bc;
                    accR += pr; accI += pi;
                    ea += 0.5 * (std::norm(pa[i]) + std::norm(pb[i]));
                    cumR[i + 1] = accR; cumI[i + 1] = accI; en[i + 1] = ea;
                }
            }
            for (int g = 0; g < 4; g++) {
                const int G_ = dvbt::guardSamples(m, g), P = n + G_;
                const int64_t D = Dn - G_;
                if (D < P * 3) continue;
                acqF.assign((size_t)P, 0.0);
                double* F = acqF.data();
                // runs on every block while searching, so keep it lean: the normalised magnitudes in one plain loop the compiler can
                // vectorise (sqrt of the norm: std::abs goes through the much slower overflow-safe hypot), then the fold by symbol phase
                // one period at a time (each F[ph] gets its terms in the same order as a walk over d, and the loop over ph vectorises)
                acqRr.resize((size_t)D);
                double* rr = acqRr.data();
                for (int64_t d = 0; d < D; d++) {
                    const double cr = cumR[d + G_] - cumR[d], ci = cumI[d + G_] - cumI[d];
                    const double e = en[d + G_] - en[d];
                    rr[d] = e > 1e-12 ? std::sqrt(cr * cr + ci * ci) / e : 0.0;
                }
                for (int64_t b = 0; b < D; b += P) {
                    const int64_t len = std::min<int64_t>(P, D - b);
                    const double* r = rr + b;
                    for (int64_t ph = 0; ph < len; ph++) F[ph] += r[ph];
                }
                const int64_t full = D / P, rem = D % P;   // how many d fall on each phase
                auto cntOf = [&](int i) { return (int)(full + (i < rem ? 1 : 0)); };
                double mx = 0, mean = 0; int arg = 0;
                for (int i = 0; i < P; i++) { const int c = cntOf(i); if (c) F[i] /= c; mean += F[i]; if (F[i] > mx) { mx = F[i]; arg = i; } }
                mean /= P;
                // against the floor (the median), not the mean: under a strong echo the correlation is a plateau as wide as the echo delay
                // (a 0 dB echo at 0.9 of the guard: 0.4 of the symbol at the plateau's level), which pulled the mean up to within 3 times
                // the peak and the signal was never found. Noise alone stays near its median (ratio 1.2 to 1.6).
                acqMed.assign(F, F + P);
                std::nth_element(acqMed.begin(), acqMed.begin() + P / 2, acqMed.end());
                const double floorF = acqMed[(size_t)P / 2];
                const double ratio = floorF > 0 ? mx / floorF : mean > 0 ? mx / mean : 0;
                // a clean cyclic prefix gives a folded peak far above the floor; wrong (N, G) hypotheses stay flat
                const double score = mx * std::min(ratio, 12.0) / 12.0;
                if (mx > 0.12 && ratio > 3.0 && score > best.score) {
                    best.score = score; best.mode = m; best.gi = g;
                    // symbol start in absolute samples: the first occurrence of the peak phase after the oldest used sample
                    const int64_t first = b0 + (int64_t)buf.size() - B;
                    best.pos = first + arg;
                    // the mean correlation at the peak phase, summed in the order of d (only for the phase that is used)
                    cd fc(0, 0);
                    for (int64_t d = arg; d < D; d += P) fc += cd(cumR[d + G_], cumI[d + G_]) - cd(cumR[d], cumI[d]);
                    best.corr = fc / (double)std::max(1, cntOf(arg));
                }
            }
        }
        if (best.mode < 0) { agreeCount = 0; return false; }
        detect = std::max(detect.load(), 1);
        if (best.mode == agreeMode && best.gi == agreeGi) agreeCount++; else { agreeMode = best.mode; agreeGi = best.gi; agreeCount = 1; }
        if (agreeCount < 2) return false;
        mode = best.mode; gi = best.gi; N = fftN(mode); G = dvbt::guardSamples(mode, gi); K = carriersK(mode); kc = (K - 1) / 2;
        const int P = N + G;
        // place the symbol start somewhere ahead of the oldest sample we still hold
        int64_t s = best.pos;
        while (s < base + (int64_t)buf.size() - (int64_t)(6 * P)) s += P;
        while (s - P >= base + 16) s -= P;
        symStart = (double)s;
        timingAcc = 0; timingDrift = 0; accPhi = accSlope = 0; rhoAvg = 0; lowRun = 0; tOff = 0; profN = 0; plateauKnown = false;
        epsFrac = -std::arg(best.corr) / (2 * M_PI);   // c = sum y[n] conj(y[n+N]) has phase -2 pi eps
        back = std::min(G / 4, 24);
        fft = std::make_unique<Fft>(N);
        fbuf.assign(N, cf32(0, 0));
        // a radio 50 ppm off at 860 MHz is 43 kHz away: 38 carriers in 8K at 8 MHz, 62 at 5 MHz. Search +-55 kHz.
        intRange = std::max(20, (int)std::ceil(55e3 / (fn / N)));
        intScore.assign((size_t)(2 * intRange + 1), 0.0); intScoreM.assign(intScore.size(), 0.0); intSymbols = 0; intLocked = false; intShift = 0;
        tpsBitsSeen.clear(); tpsBase = 0; prevValid = false; prevWin = INT64_MIN; tpsOk = false; absSym = 0; followedSym = UINT64_MAX;
        grid.assign((size_t)(K + 2) / 3 + 1, cf32(0, 0)); ageGrid(); gridM = ((int)grid.size() + 3) / 4;
        for (int q = 0; q < 4; q++) {
            gvRe[q].assign((size_t)(gridM * kHist), 0.f); gvIm[q].assign((size_t)(gridM * kHist), 0.f); gvHead[q] = 0; std::fill_n(gvT[q], kHist, (int64_t)-1);
            pilotInv[q].clear(); for (int k = 3 * q; k < K; k += 12) pilotInv[q].push_back(1.f / pilotValue(k));
        }
        cpInv.clear(); for (int k : continualPilots(mode)) cpInv.push_back(1.f / pilotValue(k));
        cpRef.assign(continualPilots(mode).size(), cf32(1, 0)); cpRefValid = false; gridFilled = 0; cpHist = 0; ceStats = 0; ceAlpha = 1; ceDelayKnown = false; protoReset();
        for (int i = 0; i < 4; i++) { hypVotes[i] = 0; hypScore[i] = 0; }
        fecReset(); streaming = false; phaseCheck = false; postResync = 0; pend.clear();
        state = 1;
        return true;
    }

    // ------------------------------------------------------------------ one symbol
    // Transforms the symbol whose CP starts at `s` (integer) into carriers Y[0..K-1]
    double blankFrac = 0; std::vector<cf32> blk;
    void transform(int64_t s) {
        DECT2_STAGE("dvbt.fft");
        const int64_t w = s + G - back;
        const double ph0 = -2.0 * M_PI * epsFrac * (double)(w % 1048576) / N;
        const double dph = -2.0 * M_PI * epsFrac / N;
        // fractional carrier-offset correction: an exact phasor at the start of every block of 64 samples and a table for the
        // offsets inside it, so no phasor recurrence runs through the whole symbol (and the multiplications vectorise)
        constexpr int B = 64;
        float tr[B], ti[B];
        for (int i = 0; i < B; i++) { tr[i] = (float)std::cos(dph * i); ti[i] = (float)std::sin(dph * i); }
        const cf32* src = &at(w);
        // straight into the transform's split real / imaginary arrays (the same values Fft::forward made from fbuf, without its two copies)
        fre.resize((size_t)N); fim.resize((size_t)N);
        float* __restrict re = fre.data();
        float* __restrict im = fim.data();
        constexpr bool kBl = true; blankFrac = 0; const cf32* srcB = src;
        if (irOn && kBl) {   // runs of 8 samples with far more power than the symbol's own are impulse noise
            float e[1024]; const int Q = N / 8; double m = 0;
            const float lim = energies8((const float*)src, e, Q) / 8.99f;
            int below = 0; for (int q = 0; q < Q; q++) below += e[q] < lim;
            int nb = 0;
            if (below > Q / 2) {   // otherwise the median is at least a ninth of the largest: no run stands out, no need to look for it
                static thread_local std::vector<float> t; t.assign(e, e + Q); std::nth_element(t.begin(), t.begin() + Q / 2, t.end()); m = t[Q / 2];
                for (int q = 0; q < Q; q++) nb += e[q] > 9 * m;
            }
            if (nb && nb < Q / 10) { blk.assign(src, src + N); int z = 0; for (int q = 0; q < Q; q++) { bool hit = false; for (int d = -1; d <= 1; d++) hit |= q + d >= 0 && q + d < Q && e[q + d] > 9 * m; if (hit) { for (int j = 0; j < 8; j++) blk[8 * q + j] = 0; z += 8; } } srcB = blk.data(); blankFrac = (double)z / N; }
        }
        src = srcB;
        for (int i0 = 0; i0 < N; i0 += B) {
            const double a = ph0 + dph * i0;
            turnApart((const float*)(src + i0), (float)std::cos(a), (float)std::sin(a), tr, ti, re + i0, im + i0, B);
        }
        int lg = 0;
        while ((1 << lg) < N) lg++;
        fftSplit(re, im, lg, false);
        if (!intLocked) for (int i = 0; i < N; i++) fbuf[(size_t)i] = cf32(re[i], im[i]);   // the integer search reads the whole unshifted transform
        Y.resize(K);
        // carrier k is bin (k + intShift - kc) mod N: at most two contiguous runs of bins (no two divisions per carrier)
        {
            const int b0 = (((intShift - kc) % N) + N) % N;
            const int run1 = std::min(K, N - b0);
            for (int k = 0; k < run1; k++) Y[(size_t)k] = cf32(re[b0 + k], im[b0 + k]);
            for (int k = run1; k < K; k++) Y[(size_t)k] = cf32(re[k - run1], im[k - run1]);
        }
    }

    // CP correlation around the expected position: timing error and fractional CFO
    // sum over n samples of a[i] * conj(b[i]), in single precision with eight lanes (the compiler vectorises it)
    static cd corrSum(const cf32* a, const cf32* b, int n) {
        float re[8] = {}, im[8] = {};
        const int n8 = n & ~7;
        for (int i = 0; i < n8; i += 8)
            for (int j = 0; j < 8; j++) {
                const float ar = a[i + j].real(), ai = a[i + j].imag(), br = b[i + j].real(), bi = b[i + j].imag();
                re[j] += ar * br + ai * bi; im[j] += ai * br - ar * bi;
            }
        double sr = 0, si = 0;
        for (int j = 0; j < 8; j++) { sr += re[j]; si += im[j]; }
        for (int i = n8; i < n; i++) { sr += (double)a[i].real() * b[i].real() + (double)a[i].imag() * b[i].imag(); si += (double)a[i].imag() * b[i].real() - (double)a[i].real() * b[i].imag(); }
        return cd(sr, si);
    }
    void cpTrack(int64_t s, double& err, double& epsRaw, double& mag, double& rho) {
        DECT2_STAGE("dvbt.sync");
        double bestM = -1; int bestD = 0; cd bestC = 0;
        double ms[13];
        // the 13 windows (offsets -6..6) overlap in all but two samples: one full sum, then each step drops one product and adds one
        const cf32* x = &at(s - 6);
        cd c = corrSum(x, x + N, G);
        for (int d = -6; d <= 6; d++) {
            if (d > -6) {
                const cf32 o = x[d + 5], on = x[d + 5 + N], n1 = x[d + 5 + G], n1n = x[d + 5 + G + N];
                c += cd(n1.real(), n1.imag()) * std::conj(cd(n1n.real(), n1n.imag())) - cd(o.real(), o.imag()) * std::conj(cd(on.real(), on.imag()));
            }
            const double m = std::abs(c);
            ms[d + 6] = m;
            if (m > bestM) { bestM = m; bestD = d; bestC = c; }
        }
        cpEdgeGain = ms[6] > 0 ? bestM / ms[6] : 1.0;
        double frac = 0;
        if (bestD > -6 && bestD < 6) {
            const double a = ms[bestD + 5], b = ms[bestD + 6], c = ms[bestD + 7];
            const double den = a - 2 * b + c;
            if (den < 0) frac = 0.5 * (a - c) / den;
        }
        err = bestD + frac;
        epsRaw = -std::arg(bestC) / (2 * M_PI);
        mag = bestM;
        // correlation coefficient: |sum| against the energy of the two copies; near 1 on a clean signal, near 0 where there is none
        double e = 0;
        {
            const cf32* pa = &at(s + bestD);
            float ea[8] = {};
            for (int i = 0; i < G; i += 8) for (int j = 0; j < 8; j++) ea[j] += std::norm(pa[i + j]) + std::norm(pa[i + j + N]);
            for (int j = 0; j < 8; j++) e += 0.5 * (double)ea[j];
        }
        rho = e > 1e-12 ? bestM / e : 0.0;
    }

    // The cyclic-prefix correlation has collapsed for good: the symbol timing is wrong by more than the tracking loop can pull in (samples were
    // lost, the clock jumped) or the signal is gone. Look for the symbol boundary anywhere in one symbol length, using running sums so that the
    // whole search is about as cheap as one symbol. Found: carry on at the new timing, keeping the frame position and the channel type. Not
    // found: start the acquisition at once instead of waiting for three failed TPS frames (a quarter of a second).
    // Returns false when more samples are needed first.
    // After lost samples the channel is what it was, only the window sits elsewhere: the continual pilots and the TPS carriers of a new symbol
    // against those of the last good one show by how many samples (their phase ramp), exactly, also under echoes where the correlation is flat.
    std::vector<cf32> refCp, refTps; double cohAvg = 0.9, tpsCoh = 1, tpsAvg = 0.8; bool collapsedNow = false, refValid = false, jumpSeen = false;   // jumpSeen: the pilots stopped fitting; stays until the window is matched again (the next symbol may be a collapsed one)
    std::unique_ptr<Fft> mFft; int mN = 0; std::vector<cf32> mA, mB;
    double matchPilots(int64_t w, double& m) {   // window start w; returns the coherence 0..1, m: samples to add to w
        const auto& cpK = continualPilots(mode); const auto& tpsK = tpsCarriers(mode);
        if (!refValid || refCp.size() != cpK.size() || refTps.size() != tpsK.size() || w - 16 < base || w + N + G + 32 > end()) return 0;
        transform(w);
        if (mN != N) { mFft = std::make_unique<Fft>(N); mN = N; }
        mA.assign((size_t)N, cf32(0, 0)); mB.assign((size_t)N, cf32(0, 0)); double mag = 0;
        for (size_t i = 0; i < cpK.size(); i++) { const cf32 z = Y[cpK[i]] * std::conj(refCp[i]); mA[(size_t)((cpK[i] - kc + N) % N)] = z; mag += math::mag(z); }
        for (size_t i = 0; i < tpsK.size(); i++) { const cf32 z = Y[tpsK[i]] * std::conj(refTps[i]); mB[(size_t)((tpsK[i] - kc + N) % N)] = z; mag += math::mag(z); }
        mFft->inverse(mA.data()); mFft->inverse(mB.data());   // bin d: sum of z exp(+j 2 pi f d / N)
        const int Rg = std::min(N / 2 - 1, G + G / 8 + 16); int b = 0; double bv = -1;
        for (int d = -Rg; d <= Rg; d++) { const size_t q = (size_t)((d + N) % N); const double v = math::mag(mA[q]) + math::mag(mB[q]); if (v > bv) { bv = v; b = d; } }
        double fb = b, fv = -1;
        for (double d = b - 1; d <= b + 1.001; d += 0.125) { cd x = 0, y = 0; const double st = 2 * M_PI * d / N;
            for (size_t i = 0; i < cpK.size(); i++) { const cf32 z = Y[cpK[i]] * std::conj(refCp[i]); x += cd(z.real(), z.imag()) * std::polar(1.0, st * (cpK[i] - kc)); }
            for (size_t i = 0; i < tpsK.size(); i++) { const cf32 z = Y[tpsK[i]] * std::conj(refTps[i]); y += cd(z.real(), z.imag()) * std::polar(1.0, st * (tpsK[i] - kc)); }
            const double v = std::abs(x) + std::abs(y); if (v > fv) { fv = v; fb = d; } }
        m = fb; return mag > 0 ? fv / mag : 0;
    }
    bool resync(int64_t s, bool early = false) {
        const int P = N + G;
        const int64_t need = s + 2 * (int64_t)P + N + 64;
        if (need > end()) return false;
        std::vector<cd> cum((size_t)(P + G) + 1);
        std::vector<double> en((size_t)(P + G) + 1);
        cum[0] = 0; en[0] = 0;
        for (int i = 0; i < P + G; i++) {
            const cf32 a = at(s + i), b = at(s + i + N);
            cum[(size_t)i + 1] = cum[(size_t)i] + cd(a.real(), a.imag()) * std::conj(cd(b.real(), b.imag()));
            en[(size_t)i + 1] = en[(size_t)i] + 0.5 * ((double)std::norm(a) + (double)std::norm(b));
        }
        int bestD = 0; double bestRho = -1;
        for (int d = 0; d < P; d++) {
            const double e = en[(size_t)(d + G)] - en[(size_t)d];
            const double r = e > 1e-12 ? std::abs(cum[(size_t)(d + G)] - cum[(size_t)d]) / e : 0.0;
            if (r > bestRho) { bestRho = r; bestD = d; }
        }
        const bool found = bestRho >= std::max(0.3, 0.5 * rhoAvg);
        if (early && irOn && irAnchored && refValid && placedShift == 0 && (found || edgeRun == 2)) {
            const int64_t c0 = found ? s + bestD - tOff : s; int64_t at0 = 0; double m = 0, best = 0;
            for (int64_t c : {c0 >= s + P / 2 ? c0 - P : c0, c0 >= s + P / 2 ? c0 : c0 + P, s}) { double mm = 0; const double v = matchPilots(c, mm); if (v > best) { best = v; m = mm; at0 = c; } if (best > 0.6) break; }
            if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [match] sym %llu lowRun %d edge %d off %lld m %.2f coherence %.2f\n", (unsigned long long)absSym, lowRun, edgeRun, (long long)(at0 - s), m, best);
            if (best > 0.5) {
                const int mi = (int)std::lround(m);
                lowRun = 0; edgeRun = 0; pilCoh = 1; tpsCoh = 1; moveValid = false; jumpSeen = false;
                if (at0 + mi == s) return true;   // nothing moved: a passing disturbance
                drainAll();
                symStart = (double)(at0 + mi); timingAcc = 0; accSlope -= 2 * M_PI * (m - mi) / N;
                prevValid = false; prevWin = INT64_MIN; winShift = 0;
                cvN = 0; for (int& v : covJ) v = 0; twReady = false; rawFill = 0; cpFoldN = 0; xPrevT = -5;   // what counts symbols or samples across the gap
                resyncs++; phaseCheck = true; postResync = 2;
                return true;
            }
            if (edgeRun == 2 && lowRun == 0) { edgeRun = 0; pilCoh = 1; tpsCoh = 1; jumpSeen = false; return true; }
        }
        if (early) {
            // Two symbols in a row have collapsed while the receiver was locked: most likely the radio dropped samples (a USB stall) and the
            // timing jumped. Act at once when the boundary has clearly moved; otherwise (a fade, a burst of interference) leave everything as
            // it is and let the normal rule (a dozen collapsed symbols) decide.
            int off = bestD - tOff;
            off = ((off % P) + P) % P; if (off >= P / 2) off -= P;
            if (!found || std::abs(off) <= 8) return true;
            // (bounded by the channel's measured delay spread: on a single path a move like this is a loss of whole symbols plus a few samples)
            const int spread = ceDelayKnown ? (int)std::lround((ceDelayHalf - 48) / 0.7) : 0;
            if (std::abs(off) <= std::max(16, std::min(G / 16, spread + 16)) && lowRun == 0) {
                // The peak has walked to the edge of the tracking range, a few dozen samples: under fading multipath the strongest path changes
                // (a TU6 profile spans 46 samples). No samples are lost and no symbol is skipped: move the window (the channel estimate and
                // the TPS differential follow its known phase ramp) and carry on, without the hold and the checks that follow a sample loss.
                // (a gap of whole symbols plus a few samples looks the same: the scattered pilots of the next good symbol tell, and only then
                // does the full recovery run)
                // Once per symbol: two peaks of the same strength a few samples apart (a burst in the guard interval) would send the window to
                // and fro at the same symbol for ever.
                if (followedSym == absSym) return true;
                followedSym = absSym;
                symStart += off; placedShift = off; edgeRun = 0; phaseCheck = true; phaseCheckLight = true;
                if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] timing peak moved by %d samples at sym %llu: window follows\n", off, (unsigned long long)absSym);
                return true;
            }
            // under a strong echo the correlation has a flat top: the point tracked is as good as the best one
            if (tOff != 0 || plateauKnown) {
                const int d0 = ((tOff % P) + P) % P;
                const double e0 = en[(size_t)(d0 + G)] - en[(size_t)d0];
                const double r0 = e0 > 1e-12 ? std::abs(cum[(size_t)(d0 + G)] - cum[(size_t)d0]) / e0 : 0.0;
                if (r0 >= 0.85 * bestRho) return true;
            }
        }
        profN = 0;
        const int run = lowRun;   // a jump caught on the first collapsed symbol: the boundary one step back still straddles the gap
        lowRun = 0; edgeRun = 0;
        if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] resync%s at sym %llu (rx %lld): best offset %d (rho %.2f, usual %.2f)\n", early ? " (early)" : "", (unsigned long long)absSym, (long long)s, bestD >= P / 2 ? bestD - P : bestD, bestRho, rhoAvg);
        if (found) {
            // The boundary repeats every P samples. Take the shift nearest to zero, not the first one ahead: if some samples (less than half a
            // symbol) went missing, the symbol that follows starts a little earlier than expected, and stepping back keeps the receiver's count of
            // symbols (and so the frame position and the transport stream alignment) right. A step ahead by almost a whole symbol would skip one.
            // Soon after the gap, though, the symbol one step back can still straddle it: then go ahead (the scattered-pilot check below puts the
            // frame position right, it counts up to three symbols).
            if (bestD >= P / 2) {
                const int64_t c = s + bestD - P;
                double e = 0;
                const cd cc = corrSum(&at(c), &at(c + N), G);
                for (int i = 0; i < G; i++) e += 0.5 * ((double)std::norm(at(c + i)) + (double)std::norm(at(c + i + N)));
                const double rc = e > 1e-12 ? std::abs(cc) / e : 0.0;
                if (!early || (run != 1 && rc >= 0.7 * bestRho)) bestD -= P;
            }
            // the symbols still waiting for the pilots after them go out now, with what there is: the pilots after a jump are taken at
            // another window and would not fit them
            drainAll();
            symStart = (double)(s + bestD - tOff);
            timingAcc = 0;
            prevValid = false; prevWin = INT64_MIN; winShift = 0;
            if (early) {
                // Caught within two symbols of the jump: the channel and the carrier are what they were, only the window moved. Put it back on
                // the correlation peak to the sample, where the tracking loop held it before, and keep the channel estimate and the pilot phase
                // reference: the symbols after the gap decode at once instead of after four symbols of rebuilding.
                double terr, eraw, mag, rho;
                cpTrack(s + bestD, terr, eraw, mag, rho);
                symStart += std::round(terr);
            } else {
                drainAll();   // the symbols still waiting for their next pilots: with what there is
                accPhi = accSlope = 0;
                cpRefValid = false; ageGrid(); gridFilled = 0; cpHist = 0; ceDelayKnown = false; protoReset();
            }
            resyncs++;
            if (irOn) { protoReset(); gridFilled = 0; ageGrid(); cpHist = 0; }   // where the paths lie against the new window is measured again
            phaseCheck = true; postResync = 2;
            return true;
        }
        tpsOk = false; state = 0; detect = 1; agreeCount = 0;
        return true;
    }
    uint64_t resyncs = 0;
    double cpEdgeGain = 1;        // the CP correlation's peak against its centre value in the last cpTrack
    // FFT window placement from the shape of the cyclic-prefix correlation, averaged over symbols. One path: a peak with slopes G wide each
    // side. A strong echo tau samples later: a flat top tau wide, and the peak sits anywhere on it; a window placed there overlaps the next
    // symbol of the first path (a 0 dB echo at 0.9 of the guard never decoded). The earliest path starts where the top begins.
    std::vector<double> prof;
    std::vector<cd> profCum;
    int profN = 0, profSkip = 0, placedShift = 0;
    int64_t profRef = 0; uint64_t profRefSym = 0;
    bool plateauKnown = false;    // the last profile showed a flat top (a strong echo): edge peaks and resync offsets on it mean nothing
    void placeWindow(int64_t s) {
        if (ceNoPlace) return;
        if (profSkip > 0) { profSkip--; return; }   // the previous symbol still sat at the old window
        const int R = 2 * G + G / 8;   // a strong echo up to G late puts the first path's rise up to 2 G before the tracked point
        // The previous symbol's neighbourhood (all of it is in the buffer), on a grid fixed in the input samples from the first symbol of
        // the average: the window may move meanwhile (the timing loop, a small resync) without smearing what is averaged.
        if (profN == 0) { profRef = s - (N + G) + tOff; profRefSym = absSym; }
        const int64_t c = profRef + (int64_t)(absSym - profRefSym) * (N + G);
        if (c - R < base || c + R + G + N + 1 > end()) return;
        profCum.resize((size_t)(2 * R + G) + 1);
        profCum[0] = 0;
        for (int i = 0; i < 2 * R + G; i++) {
            const cf32 a = at(c - R + i), b = at(c - R + i + N);
            profCum[(size_t)i + 1] = profCum[(size_t)i] + cd(a.real(), a.imag()) * std::conj(cd(b.real(), b.imag()));
        }
        prof.resize((size_t)(2 * R + 1), 0.0);
        if (profN == 0) std::fill(prof.begin(), prof.end(), 0.0);
        for (int d = 0; d <= 2 * R; d++) prof[(size_t)d] += std::abs(profCum[(size_t)(d + G)] - profCum[(size_t)d]);
        if (++profN < (placements == 0 && !plateauKnown ? 12 : 24)) return;   // (the first answer sooner)
        profN = 0;
        int am = 0;
        for (int d = 1; d <= 2 * R; d++) if (prof[(size_t)d] > prof[(size_t)am]) am = d;
        const double m = prof[(size_t)am];
        // The top's level wanders by several per cent over the symbols averaged, so its edge is not found from the top: the earliest path's
        // correlation rises from zero G samples before its symbol starts, steeply and alone. Where the profile (over its floor: the first
        // G/8 samples, outside every path's ramp) first reaches a quarter of the peak, a single path is 0.25 G into that ramp.
        double floorP = 0;
        for (int d = 0; d < G / 8; d++) floorP += prof[(size_t)d];
        floorP /= std::max(1, G / 8);
        if (m < 3 * floorP) return;   // too little signal to tell
        // (the floor is the magnitude of a sum of unrelated products: it adds to the correlation in power, not in magnitude)
        const double lvl = std::sqrt(floorP * floorP + 0.0625 * (m * m - floorP * floorP));
        int d = 0, run = 0;
        for (; d < am; d++) { run = prof[(size_t)d] >= lvl ? run + 1 : 0; if (run == 3) break; }
        if (run < 3) return;
        d -= 2;   // the first of the three
        if (d < 1) return;   // already above at the left edge: the profile does not reach back far enough
        const double a = prof[(size_t)(d - 1)], b = prof[(size_t)d];
        const double dl = d - 1 + (b > a ? (lvl - a) / (b - a) : 1.0);
        const double x = dl + 0.75 * G - R;
        const int xi = (int)std::lround(x);
        const int delta = (int)(c + xi + (N + G) - s);   // the next symbol's start, from the earliest path of the previous one
        // One path: the rise is 0.75 G before the peak, and the window stays where the peak put it (as it always did). Only a top wider
        // than that (a strong echo) or a path before the peak moves it the first time.
        // Once moved, the point tracked wanders freely on the flat top: from then on the window follows the rise alone.
        plateauKnown = (double)am - dl >= 0.75 * G + std::max(8, G / 16);   // a top wider than one path's: a strong echo
        if (tOff == 0 && !plateauKnown) return;
        if (std::abs(delta) < std::max(8, G / 32)) return;
        if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] earliest path's symbol starts %d samples from the tracked point (peak %d, rise %.0f, sym %llu): FFT window moved by %d\n", xi, am - R, dl - R, (unsigned long long)absSym, delta);
        // the move is known, so the channel estimate and the TPS differential carry over (they turn by its phase ramp, as for a step of the
        // timing loop)
        symStart += delta; tOff -= delta; placements++; profSkip = 1; placedShift = delta;
        if (std::abs(delta) > G) {   // (cannot happen with a top at most G wide; kept as a guard) rebuild the channel estimate
            drainAll();
            accPhi = accSlope = 0;
            cpRefValid = false; ageGrid(); gridFilled = 0; cpHist = 0; ceDelayKnown = false; protoReset();
        }
    }
    bool streaming = false;       // the error correction has been fed symbols without a break since the last acquisition
    bool phaseCheckLight = false; // the check after a small move of the window (only a loss it finds starts the hold)
    bool phaseCheck = false;      // after a resync: check once which of the four scattered-pilot positions the next good symbol has
    int postResync = 0;           // frame checks still to come after a resync: the first one is expected to fail (that frame holds the gap)

    static double wrap(double v) { while (v > 0.5) v -= 1; while (v < -0.5) v += 1; return v; }

    // integer CFO: continual pilots keep their value in every symbol, so Y_l[k+s] conj(Y_{l-1}[k+s]) has one common phase when s is right
    std::vector<cf32> prevRawFull;     // previous symbol's full FFT (for the integer search over a range of shifts)
    void integerSearch(int64_t s) {
        DECT2_STAGE("dvbt.sync");
        // transform without carrier shift into fbuf for the next symbol, keep the previous one
        if (prevRawFull.size() != (size_t)N) prevRawFull.assign(N, cf32(0, 0));
        std::vector<cf32> cur(fbuf.begin(), fbuf.end());
        (void)s;
        if (intSymbols > 0) {
            const auto& cp = continualPilots(mode);
            // a carrier-wave interferer is hundreds of times a carrier: unlimited, it lined up with one pilot or another outweighs all the rest
            double lim = 0; for (int i = 0; i < N; i++) lim += std::abs(cd(cur[(size_t)i].real(), cur[(size_t)i].imag())) * std::abs(cd(prevRawFull[(size_t)i].real(), prevRawFull[(size_t)i].imag()));
            lim *= 4.0 / N;
            auto limited = [&](cd z) { const double a = std::abs(z); return a > lim && a > 0 ? z * (lim / a) : z; };
            for (int sh = -intRange; sh <= intRange; sh++) {
                cd acc = 0; double mag = 0;
                for (int k : cp) {
                    const int idx = (((k + sh - kc) % N) + N) % N;
                    const cd z = limited(cd(cur[idx].real(), cur[idx].imag()) * std::conj(cd(prevRawFull[idx].real(), prevRawFull[idx].imag())));
                    acc += z; mag += std::abs(z);
                }
                intScore[sh + intRange] += mag > 0 ? std::abs(acc) / mag : 0;
                // mirrored: carrier k sits at bin -(k - kc) + sh
                acc = 0; mag = 0;
                for (int k : cp) {
                    const int idx = (((sh - (k - kc)) % N) + N) % N;
                    const cd z = limited(cd(cur[idx].real(), cur[idx].imag()) * std::conj(cd(prevRawFull[idx].real(), prevRawFull[idx].imag())));
                    acc += z; mag += std::abs(z);
                }
                intScoreM[sh + intRange] += mag > 0 ? std::abs(acc) / mag : 0;
            }
        }
        prevRawFull = cur;
        intSymbols++;
        if (intSymbols >= 12) {
            int best = 0; double bm = -1, second = -1;
            const int nS = 2 * intRange + 1;
            for (int i = 0; i < nS; i++) if (intScore[i] > bm) { bm = intScore[i]; best = i; }
            for (int i = 0; i < nS; i++) if (i != best && intScore[i] > second) second = intScore[i];
            const double bmM = *std::max_element(intScoreM.begin(), intScoreM.end());
            if (bmM > 1.5 * bm) {
                // the continual pilots line up only with the spectrum turned round: conjugate the input from here on (and what is buffered)
                // and start the acquisition again, since the carrier offset and the timing were measured on the mirror image
                mirror = !mirror;
                for (auto& v : buf) v = std::conj(v);
                tpsOk = false; state = 0; detect = 1; agreeCount = 0;
                return;
            }
            if (bm > 0 && bm > 1.5 * second) { intShift = best - intRange; intLocked = true; }
            else { std::fill(intScore.begin(), intScore.end(), 0.0); std::fill(intScoreM.begin(), intScoreM.end(), 0.0); intSymbols = 0; }
        }
    }

    // process the next symbol; returns false if the data is not yet available
    bool step() {
        const int P = N + G;
        int64_t s = (int64_t)std::llround(symStart);
        if (s + P + N + 32 > end()) return false;
        if (s - 16 < base) { symStart += P; return true; } // fell behind the buffer: skip
        double terr, eraw, mag, rho;
        cpTrack(s + tOff, terr, eraw, mag, rho);
        // how reliable is this symbol's correlation? Against its usual strength, from the symbols that were fine
        const bool collapsed = rhoAvg > 0 && absSym > 40 && rho < 0.3 * rhoAvg;
        if (!collapsed) rhoAvg = rhoAvg == 0 ? rho : rhoAvg + (absSym < 200 ? 0.05 : 0.005) * (rho - rhoAvg);
        lowRun = collapsed ? lowRun + 1 : 0; collapsedNow = collapsed;
        if (lowRun >= 12) {
            if (!resync(s)) return false;
            return true;
        }
        // The correlation peak at the edge of the tracking range in two symbols running: the timing has jumped by more than the loop can follow
        // but less than collapses the correlation (a few hundred samples lost, the rest of a whole symbol), the window now overlaps the next
        // symbol and everything decodes wrong. Same remedy.
        // (once the window is placed under a strong echo, an edge peak that stands barely above the centre is the flat top of its
        // correlation, not a jump; elsewhere a jump of a few hundred samples puts both on the slope, barely apart)
        if (irOn) edgeRun = !collapsed && irAnchored && jumpSeen ? 2 : 0;
        else edgeRun = !collapsed && std::fabs(terr) >= 5.99 && ((tOff == 0 && !plateauKnown) || cpEdgeGain > 1.05) ? edgeRun + 1 : 0;
        if ((lowRun == 2 || edgeRun == 2) && tpsOk) {
            const double before = symStart;
            if (!resync(s, true)) { if (lowRun) lowRun = 1; else edgeRun = 1; return false; }   // more samples first; this symbol comes round again
            if (symStart != before) return true;
        }
        // timing loop (the CP correlation peak sits at the symbol start). Proportional plus integral: the integral learns the drift
        // of the sample clock, so the proportional part can stay small. With echoes the CP correlation peak is broad and noisy, and a
        // fast loop dithered the window by a sample tens of times a second, each step disturbing the channel estimate. It runs fast
        // for the first symbols after acquisition (to learn a clock offset of tens of ppm) and then slow.
        // A symbol whose correlation has collapsed says nothing about timing or frequency: noise would walk both loops away (a swing of half a
        // subcarrier was seen on a real recording), so they hold still until the correlation is back or the receiver has resynchronised.
        const bool pullIn = absSym < 500;
        // Under a strong echo (the window placed from the correlation's shape, tOff != 0) the peak sits anywhere on a flat top: following it
        // would walk the window (and the loop's drift estimate) at random. The placement keeps the window there; the loop only holds the drift.
        if (irOn && intLocked) {
            // the continual pilots' phase ramp measures the drift; the impulse response anchors the position
            if (moveValid) { timingAcc += moveMeas; moveAvg += std::max(1.0 / 32, 1.0 / ++moveN) * (moveMeas - moveAvg); if (driftSkip > 0) { if (--driftSkip == 0) moveN = 0; } else { driftAcc += moveMeas; driftN++; } }
            moveValid = false;
            if (driftN >= (absSym < 200 ? 24 : 64)) { timingDrift = driftAcc / driftN; driftAcc = 0; driftN = 0;
                if (std::fabs(timingDrift) > 2e-6 * P) { clk.adjust(timingDrift / P, fn); driftSkip = 1 + (int)((end() - s) / P); }   // (what is buffered still has the old clock)
                timingDrift = 0; }
        } else if (irOn) { if (!collapsed) timingAcc += 0.08 * terr; }
        else if (!collapsed && tOff == 0) {
            timingDrift += (pullIn ? 0.0016 : 0.000025) * terr;
            timingAcc += (pullIn ? 0.08 : 0.01) * terr + timingDrift;
        } else timingAcc += timingDrift;
        if (std::fabs(timingAcc) >= 1.0) { const double stp = std::round(timingAcc); symStart += stp; timingAcc -= stp; }
        // hand the learnt drift to the clock correction (every 16 symbols, once it says more than a couple of ppm); the loop then measures what is left
        if (!irOn && !collapsed && absSym >= 60 && absSym % 16 == 0 && std::fabs(timingDrift) > 2e-6 * P) {
            clk.adjust(timingDrift / P, fn);
            timingDrift = 0;
        }
        // fractional CFO loop
        const double d = wrap(eraw - wrapFrac(epsFrac));
        if (!collapsed) epsFrac += 0.15 * d;
        if (epsFrac > 0.5 || epsFrac < -0.5) {
            // roll the integer part into the carrier shift
            const double step = epsFrac > 0 ? 1.0 : -1.0;
            epsFrac -= step;
            if (intLocked) intShift += (int)step;
        }
        // how far this window moved against the previous one beyond one symbol (the timing loop's steps), for the TPS differential
        winShift = prevWin == INT64_MIN ? 0 : (int)(s - prevWin - P);
        if (std::abs(winShift - placedShift) > 16) { winShift = 0; prevValid = false; }   // a skipped symbol: no valid previous one
        placedShift = 0;
        prevWin = s;
        // (takes effect from the next symbol; an average over a collapsed symbol, samples perhaps lost, says nothing: start it again)
        if (collapsed) profN = 0;
        else if (!irOn && tpsOk && absSym % 2 == 0) placeWindow(s);
        transform(s);
        if (irOn && !collapsed) foldCp(s);
        if (!intLocked) {
            // search needs the unshifted transform: the shifted Y is only a re-indexing of fbuf, which is intact after transform()
            integerSearch(s);
            if (state == 0) return true;
            symStart += P;
            absSym++;
            if (intLocked) { prevValid = false; tpsBitsSeen.clear(); tpsBase = absSym; }
            return true;
        }
        processCarriers();
        symStart += P;
        absSym++;
        symbols++;
        return true;
    }
    static double wrapFrac(double v) { return v; }
    // ---- timing and channel statistics from the impulse response of the scattered pilots
    static constexpr bool irOn = true, wienOn = true;
    double pilCoh = 1, moveMeas = 0; bool moveValid = false;
    double driftAcc = 0, moveAvg = 0; int driftN = 0, moveN = 0, driftSkip = 0;
    double phPow[4] = {0, 0, 0, 0}; int phN = 0, prePhase = -1;   // scattered-pilot position before the TPS is known, from the pilots' extra power
    bool irAnchored = false; int irLooks = 0; double irPeakDelay = 0;
    std::vector<double> pdp; double pdpNoise = 0;
    int irLen = 0;
    std::unique_ptr<Fft> irFft; std::vector<cf32> irBuf;
    void protoReset() { refValid = false; jumpSeen = false; erP.clear(); cvN = 0; rawFill = 0; for (int& v : covJ) v = 0; twReady = false; cpFoldN = 0; paths.clear(); irAnchored = false; irLooks = 0; wReady = false; lostPilot = -1; phN = 0; prePhase = -1; for (double& v : phPow) v = 0; driftAcc = 0; driftN = 0; moveAvg = 0; moveN = 0; driftSkip = 0; pilCoh = 1; tpsCoh = 1; moveValid = false; }
    void preScattered() {
        double pw[4] = {0, 0, 0, 0};
        for (int h = 0; h < 4; h++) { int n = 0; for (int k = 3 * h + 12; k < K - 12; k += 12) { pw[h] += std::norm(Y[k]); n++; } pw[h] /= n; }
        const double t = pw[0] + pw[1] + pw[2] + pw[3];
        for (int h = 0; h < 4; h++) phPow[h] = 0.94 * phPow[h] + (t > 0 ? pw[(h + absSym) & 3] / t : 0);
        phN++;
        int b = 0; for (int h = 1; h < 4; h++) if (phPow[h] > phPow[b]) b = h;
        double s2 = 0; for (int h = 0; h < 4; h++) if (h != b) s2 = std::max(s2, phPow[h]);
        prePhase = phN >= 6 && phPow[b] > 1.25 * s2 ? b : -1;
    }
    std::vector<float> irWin; double irWinPow = 0;
    // power delay profile over the N/3 samples the pilots can tell apart; index i = delay in the derotated grid's frame, in samples
    void measurePdp() {
        const int M = (K + 2) / 3, L = N / 2;   // FFT length N/2 over pilots 3 carriers apart: bins of 2/3 sample
        if (irLen != L) { irFft = std::make_unique<Fft>(L); irLen = L; irBuf.assign(L, cf32(0, 0)); }
        std::fill(irBuf.begin(), irBuf.end(), cf32(0, 0));
        if ((int)irWin.size() != M) { irWin.resize((size_t)M); irWinPow = 0; for (int n = 0; n < M; n++) { const float w = irWin[(size_t)n] = 0.5f - 0.5f * (float)std::cos(2 * M_PI * (n + 0.5) / M); irWinPow += w * w; } }
        gatherGrid();
        const double wsum = irWinPow;
        for (int n = 0; n < M; n++) irBuf[n] = grid[n] * irWin[(size_t)n];
        irFft->inverse(irBuf.data());
        if ((int)pdp.size() != L || irLooks == 0) pdp.assign(L, 0.0);
        const double a = std::max(0.25, 1.0 / (irLooks + 1)), sc = 1.0 / (wsum * L);   // sum over all bins = mean |H|^2
        for (int i = 0; i < L; i++) pdp[i] += a * (std::norm(irBuf[i]) * sc - pdp[i]);
        irLooks++;
        std::vector<double> t(pdp); std::nth_element(t.begin(), t.begin() + L / 4, t.end());
        pdpNoise = t[L / 4] / (irLooks < 2 ? 0.288 : 0.6);   // quartile of exponential / averaged taps -> mean
    }
    // the cyclic-prefix products folded over the symbol period (absolute sample index modulo N + G), averaged coherently: tells which of the
    // arrangements the pilots allow (delays modulo N/3) is the real one
    std::vector<cf32> cpFold; int cpFoldN = 0;
    void foldCp(int64_t s) {
        const int P = N + G;
        if ((int)cpFold.size() != P || cpFoldN == 0) { cpFold.assign(P, cf32(0, 0)); cpFoldN = 0; }
        if (cpFoldN > 64 && (absSym & 3)) return;
        if (s + P + N > end() || s < base) return;
        cpFoldN++;
        const float a = 1.f / (float)std::min(cpFoldN, 64);
        int64_t ph = s % P; if (ph < 0) ph += P;
        const cf32* x = &at(s);
        for (int i = 0; i < P; i++) {
            const float ar = x[i].real(), ai = x[i].imag(), br = x[i + N].real(), bi = x[i + N].imag();
            const cf32 z(ar * br + ai * bi, ai * br - ar * bi);
            cf32& f = cpFold[(size_t)(ph + i >= P ? ph + i - P : ph + i)];
            f += a * (z - f);
        }
    }
    static void boxSum(const std::vector<double>& in, std::vector<double>& out, int g) {   // out[x] = sum in[x .. x + g - 1], circular
        const int P = (int)in.size(); out.resize(P); double a = 0; for (int i = 0; i < g; i++) a += in[i];
        for (int x = 0; x < P - g; x++) { out[x] = a; a += in[(size_t)(x + g)] - in[x]; }
        for (int x = P - g; x < P; x++) { out[x] = a; a += in[(size_t)(x + g - P)] - in[x]; }
    }
    std::vector<std::pair<double, double>> paths;   // unwrapped delay (derotated grid's frame), power
    void placeByIr(int64_t sNow) {
        const int L = irLen, P = N + G; const double bin = N / 3.0 / L, U = N / 3.0;
        const double slopeDelay = accSlope * (double)N / (2 * M_PI);
        int pk = 0; for (int i = 1; i < L; i++) if (pdp[i] > pdp[pk]) pk = i;
        const double peak = pdp[pk], thr = std::max(4 * pdpNoise, peak * 2e-4);
        if (peak < 12 * pdpNoise) return;
        std::vector<int> on; for (int i = 0; i < L; i++) if (pdp[i] > thr) on.push_back(i);
        if (on.empty() || on.size() > 2500) return;
        // where the circle of delays can be cut: before a path that follows a gap
        std::vector<std::pair<int, int>> cuts;   // gap, index into on
        for (size_t i = 0; i < on.size(); i++) { const int prev = i ? on[i - 1] : on.back() - L; if ((on[i] - prev) * bin > 48) cuts.push_back({on[i] - prev, (int)i}); }
        if (cuts.empty()) return;
        std::sort(cuts.rbegin(), cuts.rend()); if (cuts.size() > 10) cuts.resize(10);
        const int off = (int)(((sNow % P) + P) % P);
        // measured correlation, turned onto the real axis by its strongest point
        std::vector<double> fr(P), fi(P), cr, ci; for (int i = 0; i < P; i++) { fr[i] = cpFold[i].real(); fi[i] = cpFold[i].imag(); }
        boxSum(fr, cr, G); boxSum(fi, ci, G);
        int cm = 0; double cb = 0; for (int i = 0; i < P; i++) { const double v = cr[i] * cr[i] + ci[i] * ci[i]; if (v > cb) { cb = v; cm = i; } }
        const double ur = cr[cm] / std::sqrt(cb), ui = ci[cm] / std::sqrt(cb);
        for (int i = 0; i < P; i++) cr[i] = cr[i] * ur + ci[i] * ui;
        double bestScore = -1e300, second = -1e300; int bestCut = 0, bestM = 0;
        struct Arr { double score, a; int cut, m; }; std::vector<Arr> arr;
        std::vector<double> imp(P), b1, tri;
        for (size_t c = 0; c < cuts.size(); c++) {
            std::fill(imp.begin(), imp.end(), 0.0);
            const int first = on[cuts[c].second];
            // delay against the symbol start now used: grid delay - slopeDelay - back
            for (int i : on) { double d = (i < first ? i + L : i) * bin - slopeDelay - back; long x = std::lround(d) + off; x %= P; if (x < 0) x += P; imp[(size_t)x] += pdp[i]; }
            // triangle of half-width G about every delay (the correlation window starting at d + u holds G - |u| samples of its prefix)
            boxSum(imp, b1, G); boxSum(b1, tri, G);
            // tri[x] = sum over imp in x .. x + 2G - 2: centred on x + G - 1
            const double pp = dotRow(tri.data(), tri.data(), P);
            for (int m = -2; m <= 2; m++) {
                const int sh = (int)std::lround(m * U) + (G - 1); const int j = (int)((((int64_t)-sh) % P + P) % P);   // pred(x) = tri[x - shift]
                const double mp = dotRow(cr.data(), &tri[(size_t)j], P - j) + dotRow(cr.data() + (P - j), tri.data(), j);
                // pred(x) centred on d + m U: tri index x - m U - ... see sh
                const double sc = mp > 0 ? mp * mp / pp : 0;
                arr.push_back({sc, mp > 0 ? mp / pp : 0, (int)c, m});
                if (sc > bestScore) { second = bestScore; bestScore = sc; bestCut = (int)c; bestM = m; } else second = std::max(second, sc);
            }
        }
        const double etot = dotRow(cr.data(), cr.data(), P);
        // An arrangement that explains hardly anything of the measured correlation (0.9 and more is usual, 0.4 under strong impulses) is no answer:
        // a burst sat in the symbols of this look. The window put there, thousands of samples off, never saw another pilot
        if (bestScore < 0.2 * etot) return;
        // A weak path beside the cut hardly changes the fit: where the correlation cannot tell two arrangements apart (the difference is within
        // its own noise), the one that fits the guard interval best is right far more often than the one that fits the noise best.
        {
            auto model = [&](const Arr& q, std::vector<double>& t) {   // the correlation this arrangement predicts
                std::fill(imp.begin(), imp.end(), 0.0); const int first = on[cuts[(size_t)q.cut].second];
                for (int i : on) { double d = (i < first ? i + L : i) * bin + q.m * U - slopeDelay - back; long x = (std::lround(d) + off - (G - 1)) % P; if (x < 0) x += P; imp[(size_t)x] += pdp[i] * q.a; }
                boxSum(imp, b1, G); boxSum(b1, t, G); };
            auto spill = [&](const Arr& q) {   // power times samples outside the best guard interval
                const int first = on[cuts[(size_t)q.cut].second]; std::vector<std::pair<double, double>> p; for (int i : on) p.push_back({(i < first ? i + L : i) * bin, pdp[i] - pdpNoise});
                std::sort(p.begin(), p.end()); double b = 1e300; const double a0 = p.front().first - G, a1 = p.back().first;
                for (int k = 0; k <= 100; k++) { const double w = a0 + (a1 - a0) * k / 100; double c = 0; for (auto& t : p) { const double z = t.first - w; c += z < 0 ? -t.second * z : z > G ? t.second * (z - G) : 0; } b = std::min(b, c); } return b; };
            const Arr* top = nullptr; for (auto& q : arr) if (q.cut == bestCut && q.m == bestM) top = &q;
            std::vector<double> t0, t1; model(*top, t0); const double res = std::max(0.0, etot - bestScore) / P;
            double least = spill(*top); const double same = least; int cut = bestCut, mm = bestM;
            if (least > 0) for (auto& q : arr) if (&q != top && q.score > 0.98 * bestScore) {
                model(q, t1); double dd = 0; for (int x = 0; x < P; x++) dd += (t1[x] - t0[x]) * (t1[x] - t0[x]);
                if (bestScore - q.score > 6 * std::sqrt(res * G * dd) + 2e-5 * etot) continue;
                const double c = spill(q); if (c < 0.7 * least && c < 0.7 * same) { least = c; cut = q.cut; mm = q.m; }
            }
            bestCut = cut; bestM = mm;
        }
        const int first = on[cuts[bestCut].second];
        paths.clear(); double tot = 0; for (int i : on) { paths.push_back({(i < first ? i + L : i) * bin + bestM * U, pdp[i] - pdpNoise}); tot += paths.back().second; }
        std::sort(paths.begin(), paths.end());
        // the window position with the least interference: q = the earliest delay (grid frame) that is still inside the guard interval
        auto cost = [&](double q) { double c = 0; for (auto& t : paths) { const double r = t.first - q; if (r < 0) c -= t.second * r; else if (r > G) c += t.second * (r - G); } return c; };
        const double a0 = paths.front().first - G - 8, a1 = paths.back().first + 8; const int Q = 400; const double st = (a1 - a0) / Q;
        double best = 1e300; int bi = 0; std::vector<double> cs(Q + 1); for (int i = 0; i <= Q; i++) { cs[i] = cost(a0 + i * st); if (cs[i] < best) { best = cs[i]; bi = i; } }
        const double tol = best + tot * 0.3; double lo = a0 + bi * st, hi = lo; while (cost(lo - 1) <= tol && lo > a0) lo -= 1; while (cost(hi + 1) <= tol && hi < a1) hi += 1;
        const double q0 = hi - std::min(0.5 * (hi - lo), std::max(12.0, G / 8.0)), x = q0 - slopeDelay;
        const int delta = (int)std::lround(x); const double now = cost(slopeDelay);
        const bool move = !irAnchored ? std::abs(delta) >= 2 : ((now > best + tot * 0.5 && std::abs(delta) >= 2) || std::abs(delta) > std::max(64, G / 4));
        if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [ir] sym %llu bins %zu span %.0f..%.0f cut %d m %d fit %.3f next %.3f best %.2f now %.2f x %.1f width %.0f tOff %d slope %.1f move %d\n", (unsigned long long)absSym, on.size(), paths.front().first - slopeDelay - back, paths.back().first - slopeDelay - back, bestCut, bestM, bestScore / etot, second / etot, best / tot, now / tot, x, hi - lo, tOff, slopeDelay, move);
        irAnchored = true;
        if (move) { symStart += delta; tOff -= delta; placedShift += delta; placements++; }
        double pd = 0, pp = 0; for (auto& t : paths) if (t.second > pp) { pp = t.second; pd = t.first; }
        tOff = (int)std::lround(pd - slopeDelay - back) - (move ? delta : 0);
        tOff = std::clamp(tOff, -G, 2 * G);
        plateauKnown = true;
    }
    // ---- Wiener interpolation over time, fitted to the measured autocorrelation of the continual pilots
    static constexpr int TJ = 12, ACL = 52;
    static constexpr bool twOn = true; static constexpr int tD = 8;
    std::vector<float> cvHist; int cvPos = 0, cvN = 0;   // rows of C real and C imaginary parts, a ring
    // the correlations between rows a multiple of four symbols apart: each is needed by all four classes and again every fourth symbol, and made once
    uint64_t cvId = 0, cvTag[ACL][TJ] = {}; cd cvCorr[ACL][TJ];
    cd cvLag(int l, int d) {   // sum over the pilots, over C: the row 4 d symbols before row l, times the conjugate of row l
        const size_t q = (size_t)((cvPos - l + ACL) % ACL); const uint64_t id = cvId - (uint64_t)l;
        if (cvTag[q][d] != id) { cvTag[q][d] = id; cvCorr[q][d] = cvPair(l + 4 * d, l); }
        return cvCorr[q][d];
    }
    cd cvPair(int a, int b) const { const size_t C = ceCv.size(); float o[2]; rowCorr(cvRow(a), cvRow(b), (int)C, o); return cd(o[0], o[1]) / (double)C; }
    const float* cvRow(int l) const { return &cvHist[(size_t)((cvPos - l + ACL) % ACL) * 2 * ceCv.size()]; }
    // the last TJ raw pilots of every grid point: the points n = q + 4 m get theirs in the same symbols and share a ring of rows (the newest at twHead[q])
    std::vector<float> twRe[4], twIm[4]; int twHead[4] = {0, 0, 0, 0}, twM = 0; int rawFill = 0, twCnt = 0, twAge = 0; double twErr = 0;
    cf32 twW[4][TJ]; bool twReady = false;
    void acfUpdate() {
        const int C = (int)ceCv.size();
        if ((int)cvHist.size() != 2 * C * ACL || cvN == 0) { cvHist.assign((size_t)(2 * C * ACL), 0.f); cvPos = 0; }
        cvPos = (cvPos + 1) % ACL; cvId++; cvN = std::min(cvN + 1, ACL);
        { float* q = &cvHist[(size_t)(2 * cvPos * C)]; for (int i = 0; i < C; i++) { q[i] = ceCv[(size_t)i].real(); q[C + i] = ceCv[(size_t)i].imag(); } }
        // least squares: the pilot tD symbols back from the TJ spaced ones, trained on the continual pilots, which are there in every symbol.
        // One class of grid points (c: symbols since its newest pilot) per symbol; the sample covariance is positive definite by construction.
        const int c = (int)(absSym & 3); if (cvN < c + 1 + 4 * 2) return;
        const int J = std::min(TJ, (cvN - c + 3) / 4);
        if (J != covJ[c]) { covJ[c] = J; covN[c] = 0; }   // (a longer history: start again, the parts must come from the same symbols)
        constexpr double kG = 64; const double g = std::max(1.0 / kG, 1.0 / ++covN[c]);
        for (int i = 0; i < J; i++) { covB[c][i] += g * (cvPair(c + 4 * i, tD) - covB[c][i]); for (int j = 0; j <= i; j++) covA[c][i][j] += g * (cvLag(c + 4 * j, i - j) - covA[c][i][j]); }
        covT[c] += g * (cvPair(tD, tD).real() - covT[c]);
    }
    cd covA[4][TJ][TJ], covB[4][TJ]; double covT[4] = {}; int covJ[4] = {}, covN[4] = {};
    void buildTime() {
        constexpr int kJ = TJ; const int J = std::min({kJ, rawFill / 4, covJ[0], covJ[1], covJ[2], covJ[3]}); if (J < 3) { twReady = false; return; }
        for (int c = 0; c < 4; c++) if (covN[c] < 2) return;
        twCnt = J; twAge = 0; twErr = 0;
        const double r = std::max(0.0, std::min((4 * ceD1 - ceD2) / 6, 0.5 * covT[0]));   // one pilot's noise
        double s0 = 0; constexpr double kRid = 0.02;
        for (int c = 0; c < 4; c++) {
            cd A[TJ][TJ], x[TJ]; const double P0 = covT[c]; s0 = P0;
            for (int i = 0; i < J; i++) for (int j = 0; j <= i; j++) A[i][j] = covA[c][i][j] + (i == j ? kRid * r + 1e-5 * P0 : 0.0);
            for (int j = 0; j < J; j++) { double d = A[j][j].real(); for (int k = 0; k < j; k++) d -= std::norm(A[j][k]); d = std::sqrt(std::max(d, 1e-7 * P0)); A[j][j] = d; for (int i = j + 1; i < J; i++) { cd q = A[i][j]; for (int k = 0; k < j; k++) q -= A[i][k] * std::conj(A[j][k]); A[i][j] = q / d; } }
            double e = P0 - r;
            for (int i = 0; i < J; i++) { cd q = covB[c][i] - (c + 4 * i == tD ? r : 0.0); for (int k = 0; k < i; k++) q -= A[i][k] * x[k]; x[i] = q / A[i][i].real(); e -= std::norm(x[i]); }
            for (int i = J - 1; i >= 0; i--) { cd q = x[i]; for (int k = i + 1; k < J; k++) q -= std::conj(A[k][i]) * x[k]; x[i] = q / A[i][i].real(); }
            double nw = 0; for (int i = 0; i < J; i++) { nw += std::norm(x[i]); twW[c][i] = cf32((float)x[i].real(), (float)-x[i].imag()); }
            twErr += 0.25 * std::max(e, nw * r);
        }
        twReady = true;
        if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [tw] sym %llu J %d s0 %.4g r/s0 %.2f dB err %.2f dB\n", (unsigned long long)absSym, J, s0, 10 * std::log10(r / s0), 10 * std::log10(twErr / s0));
    }
    std::vector<float> twOut;
    // four rows of grid points, one of each class, into one row in the order of the carriers: the grid that runWiener() takes
    void weaveGrid() {
        const float *re[4], *im[4]; for (int q = 0; q < 4; q++) { re[q] = &twOut[(size_t)(2 * q * gridM)]; im[q] = re[q] + gridM; }
        wGr.resize((size_t)(4 * gridM)); wGi.resize((size_t)(4 * gridM)); weave4(re, wGr.data(), gridM); weave4(im, wGi.data(), gridM);
        if (lostPilot >= 0) { const cf32 v = guessLost([&](size_t n) { return cf32(wGr[n], wGi[n]); }); wGr[(size_t)lostPilot] = v.real(); wGi[(size_t)lostPilot] = v.imag(); }
    }
    // the grid tD symbols back, from each point's last twCnt raw pilots
    void runTime(int l4) {
        twOut.resize((size_t)(8 * gridM));
        for (int q = 0; q < 4; q++) {
            const int c = (l4 - q) & 3; const float *re[TJ], *im[TJ];
            for (int i = 0; i < twCnt; i++) { const size_t at = (size_t)(((twHead[q] - i + TJ) % TJ) * twM); re[i] = &twRe[q][at]; im[i] = &twIm[q][at]; }
            float* const r = &twOut[(size_t)(2 * q * gridM)]; rowSum(re, im, (const float*)twW[c], twCnt, r, r + gridM, gridM);
        }
        weaveGrid();
    }
    // ---- echoes past the guard interval: the neighbour symbols' parts are taken out and the missing part of this symbol put back,
    // from soft decisions (twice), sample by sample for the taps of the channel's impulse response that lie outside
    static constexpr bool icOn = true; static constexpr int icIts = 2;
    struct Pend; Pend* curPend = nullptr; std::vector<cf32> icY, xPrev, xCur, xNext, icC, icH; int64_t xPrevT = -5; std::unique_ptr<Fft> icFft; int icN = 0;
    std::vector<float> ssV, ssG, ssM, ssNum, ssDen;
    void softSymbol(const std::vector<cf32>& Yv, int symIdx, double s2, std::vector<cf32>& X) {   // the carriers' expected values (H: joinH() before)
        X.resize(K); const int l4 = symIdx % 4; const int lv = 1 << (prm.mod + 1); const float A = prm.mod == kQpsk ? 0.70710678f : prm.mod == k16Qam ? 0.31622777f : 0.15430335f;
        for (int k : tpsCarriers(mode)) { const cf32 z = Yv[k] * std::conj(H[k]); X[k] = cf32(z.real() < 0 ? -1.f : 1.f, 0); }
        for (int k : continualPilots(mode)) X[k] = cf32(pilotValue(k), 0);
        for (int k = 3 * l4; k < K; k += 12) X[k] = cf32(pilotValue(k), 0);
        // the mean of the levels, each weighted by its likelihood; plain loops over the cells, which vectorise (exp(x) as (1 + x / 256)^256)
        const std::vector<int>& dk = dataIdx[l4]; const int n = (int)dk.size();
        ssV.resize((size_t)(2 * n)); ssG.resize((size_t)(2 * n)); ssM.resize((size_t)(2 * n)); ssNum.assign((size_t)(2 * n), 0.f); ssDen.assign((size_t)(2 * n), 0.f);
        float* __restrict v = ssV.data(); float* __restrict g = ssG.data(); float* __restrict mn = ssM.data(); float* __restrict num = ssNum.data(); float* __restrict den = ssDen.data();
        for (int i = 0; i < n; i++) { const int k = dk[(size_t)i]; const float r = 1.f / std::max(1e-9f, std::norm(H[k])); const cf32 z = Yv[k] * std::conj(H[k]) * r; const float q = 0.5f / std::max(1e-5f, (float)(0.5 * s2 + 0.5 * hErr[k]) * r); v[i] = z.real(); v[n + i] = z.imag(); g[i] = g[n + i] = q; }
        const float top = (float)(lv - 1) * A;
        for (int i = 0; i < 2 * n; i++) { float t = std::fabs(v[i]) / A; t = t > lv - 1 ? (float)(lv - 1) : t; const float a = (2.f * (float)(int)(0.5f * t) + 1.f) * A; const float d = std::fabs(v[i]) - std::min(a, top); mn[i] = d * d; }   // the nearest level
        for (int l = 0; l < lv; l++) { const float a = (float)(2 * l - lv + 1) * A;
            for (int i = 0; i < 2 * n; i++) { const float d = v[i] - a; float e = 1.f - (d * d - mn[i]) * g[i] * (1.f / 256); e = e < 0.f ? 0.f : e; e *= e; e *= e; e *= e; e *= e; e *= e; e *= e; e *= e; e *= e; num[i] += e * a; den[i] += e; } }
        for (int i = 0; i < n; i++) X[(size_t)dk[(size_t)i]] = cf32(num[i] / den[i], num[n + i] / den[n + i]);
    }
    void toTime(const std::vector<cf32>& X, std::vector<cf32>& x) { x.assign(N, cf32(0, 0)); for (int k = 0; k < K; k++) x[(size_t)((k - kc + N) % N)] = X[k]; icFft->inverse(x.data()); const float g = 1.f / N; for (auto& v : x) v *= g; }
    static void addTap(cf32* o, const cf32* a, const cf32* b, cf32 h, int n) {   // o += h (a - b)
        float* __restrict q = (float*)o; const float* __restrict x = (const float*)a; const float* __restrict y = (const float*)b; const float hr = h.real(), hi = h.imag();
        for (int i = 0; i < n; i++) { const float r = x[2 * i] - y[2 * i], m = x[2 * i + 1] - y[2 * i + 1]; q[2 * i] += hr * r - hi * m; q[2 * i + 1] += hr * m + hi * r; }
    }
    // the power of the late and early paths' parts that the neighbour symbols bring in, and that of the early ones alone; false: not worth taking out
    bool isiWorth(double s2, double& isi, double& preI) {
        const double sd = curPend->slope * N / (2 * M_PI);
        double pin = 0; isi = preI = 0; for (auto& q : paths) { const double d = q.first - sd; pin += q.second; if (d > G) isi += q.second * 2 * (d - G) / N; else if (d < 0) { isi -= q.second * 2 * d / N; preI -= q.second * 2 * d / N; } }
        // Worth its time (it doubles the receiver's) only where the late or early paths are a real part of the noise: below a tenth, 0.5 dB at most
        // are left on the table. One pass is enough until they are half of it.
        if (isi < 3e-4 * pin || isi < 0.1 * s2) { xPrevT = -5; return false; }
        return true;
    }
    bool cancelIsi(std::vector<cf32>& Yv, int symIdx, int64_t t, double& s2, double isi, double preI) {
        const double phi = curPend->phi, slope = curPend->slope;
        const int its = isi < 0.5 * s2 ? 1 : icIts;
        if (icN != N) { icFft = std::make_unique<Fft>(N); icN = N; }
        std::vector<cf32> rot(K); { cd u = std::polar(1.0, phi - slope * kc); const cd st = std::polar(1.0, slope); for (int k = 0; k < K; k++) { rot[k] = cf32((float)u.real(), (float)u.imag()); u *= st; } }
        std::vector<cf32> tmp(K); for (int k = 0; k < K; k++) tmp[k] = H[k] * rot[k];
        toTime(tmp, icH);
        std::vector<std::pair<float, int>> tp; float pk = 0; for (auto& v : icH) pk = std::max(pk, std::norm(v));
        for (int d = G + 1; d < G + N / 4; d++) if (std::norm(icH[d]) > 3e-4f * pk) tp.push_back({std::norm(icH[d]), d});
        for (int d = -N / 6; d < 0; d++) if (std::norm(icH[d + N]) > 3e-4f * pk) tp.push_back({std::norm(icH[d + N]), d});
        if (tp.empty()) { xPrevT = -5; return false; }
        std::sort(tp.rbegin(), tp.rend()); if (tp.size() > 64) tp.resize(64);
        const std::vector<cf32> Y0 = Yv; std::vector<cf32> X, xp, xn, xc;
        const bool haveP = xPrevT == t - 1; if (haveP) xp = xPrev;
        bool haveN = false;
        if (preI > 0.02 * isi && !pend.empty() && !pend.front().erase) { softSymbol(pend.front().Yc, pend.front().symIdx, s2, X); toTime(X, xn); haveN = true; }
        const double base = std::max(0.02 * s2, s2 - isi * 16.0 / 16.0); double sNow = s2;
        for (int it = 0; it < its; it++) {
            softSymbol(Yv, symIdx, sNow, X); toTime(X, xc);
            icC.assign(N, cf32(0, 0));
            for (auto& q : tp) { const int d = q.second; const cf32 h = d >= 0 ? icH[d] : icH[d + N];
                if (d > 0) { if (!haveP) continue; addTap(&icC[0], &xc[(size_t)(N - d)], &xp[(size_t)(N - d + G)], h, d - G); }
                else { if (!haveN) continue; addTap(&icC[(size_t)(N + d)], &xc[0], &xn[(size_t)(N - G)], h, std::min(G, -d)); if (-d > G) addTap(&icC[(size_t)(N + d + G)], &xc[(size_t)G], &xn[0], h, -d - G); } }
            icFft->forward(icC.data());
            for (int k = 0; k < K; k++) Yv[k] = Y0[k] + icC[(size_t)((k - kc + N) % N)] * std::conj(rot[k]);
            sNow = base + 0.1 * isi;
        }
        softSymbol(Yv, symIdx, sNow, X); toTime(X, xPrev); xPrevT = t; s2 = sNow;
        return true;
    }
    // ---- Wiener interpolation in frequency fitted to the measured profile
    static constexpr int WT = 32;
    std::vector<cf32> wW; std::vector<float> wErr; bool wReady = false, wFresh = false;   // [position] x WT taps; positions inside the block of WT pilots
    PilotFilters<WT> wFilters;
    // The DC removal in feed() cannot tell the radio's spike from the pilot in the middle of the signal when that stands within a few hertz of
    // zero: it takes both. Its grid point (-1: not lost) is then worked out from its neighbours, or the carriers around it suffer in every symbol.
    static constexpr double kDcTau = 0.05;   // seconds, the time constant of the DC removal
    static constexpr int kLostAt = WT / 2 - 1;
    int lostPilot = -1; cf32 lostW[WT]; double lostErr = 0;   // the weights of the points from lostPilot - kLostAt on; the variance of the error
    template <class At> cf32 guessLost(At at) const {
        float a = 0, b = 0;
        for (int i = 0; i < WT; i++) { const cf32 v = at((size_t)(lostPilot - kLostAt + i)), w = lostW[i]; a += v.real() * w.real() - v.imag() * w.imag(); b += v.real() * w.imag() + v.imag() * w.real(); }
        return cf32(a, b);
    }
    void findLost(double power, double noiseGrid) {   // after wFilters.build(); power: of the channel
        lostPilot = -1;
        const auto& cp = continualPilots(mode);
        // what the filter takes: all of a pilot sent in every symbol, a quarter of one sent in every fourth (the middle of 2K), less with the offset
        const double hz = (epsFrac + intShift) * fn / N + (mirror ? -mixer.hz : mixer.hz), corner = 1 / (2 * M_PI * kDcTau);
        const double taken = power * (std::binary_search(cp.begin(), cp.end(), kc) ? 1.0 : 1.0 / 16) / (1 + hz * hz / (corner * corner));
        // The best guess of one point from the others: its column of the inverse of the covariance A = L L^H
        cd y[WT]; const auto& lr = wFilters.lr; const auto& li = wFilters.li;
        for (int i = 0; i < WT; i++) { cd v = i == kLostAt ? 1.0 : 0.0; for (int j = 0; j < i; j++) v -= cd(lr[i * WT + j], li[i * WT + j]) * y[j]; y[i] = v / lr[i * WT + i]; }
        for (int i = WT - 1; i >= 0; i--) { cd v = y[i]; for (int j = i + 1; j < WT; j++) v -= cd(lr[j * WT + i], -li[j * WT + i]) * y[j]; y[i] = v / lr[i * WT + i]; }
        const double c = 1.0 / y[kLostAt].real();
        lostErr = std::max(0.0, c - noiseGrid);
        if (taken <= lostErr) return;   // the guess would be further off
        lostPilot = kc / 3;   // a grid point in every mode
        for (int i = 0; i < WT; i++) lostW[i] = i == kLostAt ? cf32(0, 0) : cf32((float)(-y[i].real() * c), (float)(y[i].imag() * c));
    }
    void buildWiener(double noiseGrid) {
        const int L = irLen; const double bin = N / 3.0 / L;
        double peak = 0, tot = 0; for (double v : pdp) { peak = std::max(peak, v); }
        const double thr = std::max(3 * pdpNoise, peak * 1e-4);
        if (paths.empty()) return;
        std::vector<std::pair<double, double>> tp;
        const double cen = 0.5 * (paths.front().first + paths.back().first), U = N / 3.0;
        for (int i = 0; i < L; i++) if (pdp[i] > thr) { double d = i * bin; d -= U * std::round((d - cen) / U); tp.push_back({d, pdp[i] - pdpNoise}); tot += tp.back().second; }
        if (tp.empty()) return;
        const double c = cen;
        const double fl = 1e-3 * tot;   // a floor over the guard interval: an echo that appears is not suppressed altogether
        std::vector<cd> r(3 * WT, cd(0, 0));
        for (auto& t : tp) { const cd st = std::polar(1.0, -2 * M_PI * t.first / N); cd z = t.second; for (int m = 0; m < 3 * WT; m++) { r[m] += z; z *= st; } }
        for (int m = 0; m < 3 * WT; m++) { const double a = M_PI * m * (double)G / N; r[m] += fl * (m ? std::sin(a) / a : 1.0) * std::polar(1.0, -2 * M_PI * m * c / N); }
        wFilters.build(r.data(), noiseGrid + 1e-6 * tot, wW, wErr);   // r[m]: E H[k] H*[k - m]
        findLost(r[0].real(), noiseGrid + 1e-6 * tot);
        wFresh = true;
        wReady = true;
    }
    std::vector<float> erP, erQ, erN;
    int symWinShiftPending = 0, nowL4 = 0; uint64_t lastEstSym = ~0ull - 5;
    // wGr, wGi: the grid of the symbol in hand; Hr, Hi: the channel of its carriers, and H the same in one row, which few symbols need: joinH()
    std::vector<float> wGr, wGi, hErr, wOut, Hr, Hi, wEndR, wEndI; bool apartH = false;
    void joinH() {
        if (!apartH) return;
        apartH = false; H.resize((size_t)K); for (int k = 0; k < K; k++) H[(size_t)k] = cf32(Hr[(size_t)k], Hi[(size_t)k]);
    }
    void runWiener() {
        const int M = (K + 2) / 3, mid = M - WT + 1, lo = WT / 2 - 1, left = 3 * lo, right = K - 3 * (lo + mid), ends = left + right;
        Hr.resize((size_t)K); Hi.resize((size_t)K); apartH = true;
        if (wFresh || (int)hErr.size() != K) {
            wFresh = false; hErr.resize(K); for (int k = 0; k < K; k++) hErr[k] = wErr[k - 3 * std::clamp(k / 3 - lo, 0, M - WT)];
            if (lostPilot >= 0) for (int k = std::max(0, 3 * (lostPilot - WT)); k < std::min(K, 3 * (lostPilot + WT)); k++) {   // the error of the guess, as far as it gets through
                const int first = std::clamp(k / 3 - lo, 0, M - WT), tap = lostPilot - first;
                if (tap >= 0 && tap < WT) hErr[k] += (float)lostErr * std::norm(wW[(size_t)((k - 3 * first) * WT + tap)]);
            }
            // the filters of the ends, tap by tap: one row for all positions
            wEndR.resize((size_t)(WT * ends)); wEndI.resize((size_t)(WT * ends));
            for (int e = 0; e < ends; e++) for (int i = 0; i < WT; i++) { const cf32 v = wW[(size_t)((e < left ? e : 3 * (lo + mid) + e - left - 3 * (M - WT)) * WT + i)]; wEndR[(size_t)(i * ends + e)] = v.real(); wEndI[(size_t)(i * ends + e)] = v.imag(); }
        }
        // The pilots lo + m, m < mid, stand at the same place among their WT pilots: three filters, each along the whole row
        wOut.resize((size_t)(6 * mid)); float* o = wOut.data();
        for (int q = 0; q < 3; q++) firRow(wGr.data(), wGi.data(), (const float*)&wW[(size_t)(left + q) * WT], WT, o + q * mid, o + (3 + q) * mid, mid);
        weave3(o, o + mid, o + 2 * mid, &Hr[(size_t)left], mid); weave3(o + 3 * mid, o + 4 * mid, o + 5 * mid, &Hi[(size_t)left], mid);
        // The ends: always the first and the last WT pilots, so here the filters of all positions run side by side
        for (int side = 0; side < 2; side++) {
            float x[2 * WT]; const float *re[WT], *im[WT]; const int n0 = side ? M - WT : 0, e0 = side ? left : 0, k0 = side ? K - right : 0;
            for (int i = 0; i < WT; i++) { x[2 * i] = wGr[(size_t)(n0 + i)]; x[2 * i + 1] = wGi[(size_t)(n0 + i)]; re[i] = &wEndR[(size_t)(i * ends + e0)]; im[i] = &wEndI[(size_t)(i * ends + e0)]; }
            rowSum(re, im, x, WT, &Hr[(size_t)k0], &Hi[(size_t)k0], side ? right : left);
        }
    }
    // e^(j (phase + slope (k - kc))) for every carrier k: exact at the first one, from there on by products, which lose nothing that a float shows
    struct Ramp {
        static constexpr int B = 64;
        std::vector<cd> block; cd in[B];
        void set(double phase, double slope, int kc, int K) {
            const cd step = std::polar(1.0, slope); in[0] = 1; for (int j = 1; j < B; j++) in[j] = in[j - 1] * step;
            const cd next = in[B - 1] * step; block.resize((size_t)((K + B - 1) / B)); cd u = std::polar(1.0, phase - slope * kc); for (cd& b : block) { b = u; u *= next; }
        }
        cd at(int k) const { return block[(size_t)(k / B)] * in[k % B]; }
    } ramp;

    // ------------------------------------------------------------------ carriers: TPS, frame sync, channel estimation, equalisation
    void processCarriers() {
        const auto& tpsK = tpsCarriers(mode);
        const auto& cpK = continualPilots(mode);
        {
        DECT2_STAGE("dvbt.tps");
        // ---- TPS bit for this symbol: differential BPSK against the previous symbol
        if (prevValid && prevTps.size() == tpsK.size() && prevCp.size() == cpK.size()) {
            // When the timing loop moved the FFT window by d samples since the previous symbol, carrier f turned by 2 pi f d / N:
            // turn the previous symbol's cells the same way, or the differential products partly cancel and the bit can flip.
            auto prevTurned = [&](const cf32& v, int k) {
                if (winShift == 0) return v;
                const double a = 2 * M_PI * (double)(k + intShift - kc) * winShift / N;
                return v * cf32((float)std::cos(a), (float)std::sin(a));
            };
            // All carriers also turn by one common phase from one symbol to the next. Most of it is the whole-carrier part of the carrier
            // offset: it is taken out by moving the carrier index, not by turning the samples, so its phase still advances by
            // 2 pi intShift (N + G) / N per symbol. With guard 1/4 that is a quarter turn for every carrier of offset: at 7 carriers (8 kHz
            // in 8K, a real capture) the real part of the differential is only noise, at 2 carriers every bit comes out inverted, and the
            // TPS never decodes. The rest is what the fractional loop has not taken out yet. The continual pilots carry the same value in
            // every symbol, so their differential measures that common turn directly: take it out of the TPS differential.
            cd turn = 0;
            for (size_t i = 0; i < cpK.size(); i++) {
                const cf32 z = Y[cpK[i]] * std::conj(prevTurned(prevCp[i], cpK[i]));
                turn += cd(z.real(), z.imag());
            }
            const double tm = std::abs(turn);
            if (irOn) {   // how far the signal moved against the window since the last symbol, from the phase ramp over the continual pilots
                std::vector<cd>& q = ceZ; q.resize(cpK.size()); double mag = 0;
                for (size_t i = 0; i < cpK.size(); i++) { const cf32 z = Y[cpK[i]] * std::conj(prevTurned(prevCp[i], cpK[i])); q[i] = cd(z.real(), z.imag()); mag += std::abs(q[i]); }
                auto coh = [&](double m) { cd a = 0; const double st = 2 * M_PI * m / N; for (size_t i = 0; i < cpK.size(); i++) a += q[i] * std::polar(1.0, st * (cpK[i] - kc)); return a; };
                double bm = 0, bv = tm; if (tm < 0.8 * mag) for (double m = -3; m <= 3; m += 0.25) { const double v = std::abs(coh(m)); if (v > 1.02 * bv) { bv = v; bm = m; } }
                const cd bt = coh(bm), u = std::abs(bt) > 1e-12 ? std::conj(bt) / std::abs(bt) : cd(1, 0);
                double sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
                for (size_t i = 0; i < cpK.size(); i++) { const double x = cpK[i] - kc; const cd z = q[i] * u * std::polar(1.0, 2 * M_PI * bm / N * x); const double w = std::abs(z), y = z.imag(); sw += w; sx += w * x; sy += y; sxx += w * x * x; sxy += x * y; }
                const double det = sw * sxx - sx * sx;
                pilCoh = mag > 0 ? std::abs(bt) / mag : 0;
                cd ts = 0; double tmag = 0; for (size_t i = 0; i < tpsK.size(); i++) { const cf32 z0 = Y[tpsK[i]] * std::conj(prevTurned(prevTps[i], tpsK[i])); const cd z(z0.real(), z0.imag()); ts += z * std::polar(1.0, 2 * M_PI * bm / N * (tpsK[i] - kc)); tmag += std::abs(z); }
                tpsCoh = tmag > 0 ? std::abs(ts) / tmag : 1;   // (the continual pilots alone are too regular: a jump can leave them 0.6 coherent)
                moveMeas = det > 0 && pilCoh > 0.5 ? bm - (sw * sxy - sx * sy) / det * N / (2 * M_PI) : 0;
                moveValid = pilCoh > 0.5 && std::fabs(moveMeas) < 3;
            }
            const cf32 unturn = tm > 1e-12 ? cf32((float)(turn.real() / tm), (float)(-turn.imag() / tm)) : cf32(1, 0);
            double acc = 0;
            for (size_t i = 0; i < tpsK.size(); i++) acc += (Y[tpsK[i]] * std::conj(prevTurned(prevTps[i], tpsK[i])) * unturn).real();
            tpsBitsSeen.push_back(acc < 0 ? 1 : 0);
            if (symbols % 3 == 0) {
                tpsShow.clear();
                for (size_t i = 0; i < tpsK.size(); i++) { const cf32 z = Y[tpsK[i]] * std::conj(prevTurned(prevTps[i], tpsK[i])) * unturn; const float m = math::mag(z); if (m > 1e-9f) tpsShow.push_back(z / m); }
                showSeq++;   // new TPS cells for the plot
            }
        } else tpsBitsSeen.push_back(-1);
        prevTps.resize(tpsK.size());
        for (size_t i = 0; i < tpsK.size(); i++) prevTps[i] = Y[tpsK[i]];
        prevCp.resize(cpK.size());
        for (size_t i = 0; i < cpK.size(); i++) prevCp[i] = Y[cpK[i]];
        prevValid = true;
        if (tpsBitsSeen.size() > 4000) { tpsBitsSeen.erase(tpsBitsSeen.begin(), tpsBitsSeen.begin() + 2000); tpsBase += 2000; }
        }

        // ---- frame sync from the TPS block (sync word + BCH)
        if (!tpsOk) {
            findTps();
        } else {
            secSinceTps += (double)(N + G) / fn;
        }
        // ---- the scattered pilots tell the position inside the 4-symbol cycle even before TPS is known
        const int hypBefore = tpsOk ? (int)((absSym - frameStartAbs) % 68) : -1;
        (void)hypBefore;
        int symIdx = tpsOk ? (int)((absSym - frameStartAbs) % 68) : -1;
        if (!tpsOk && !pend.empty()) drainAll();
        if (!tpsOk && holding) flushHeld(0);
        if (!tpsOk) {
            if (irOn && lowRun == 0) { preScattered(); if (prePhase >= 0) estimateAndDecode(scatPos(), true); }
            return;
        }
        if (phaseCheck && lowRun == 0) {
            drainAll();   // the symbols from before the gap go out first, ahead of the erasures and the hold
            // the first good symbol after a resync: whole symbols may have gone missing with the lost samples. Move the frame position on by that
            // many and give the error correction the same number of erased symbols, so that its bit stream stays aligned.
            phaseCheck = false;
            const int delta = scatteredPhaseDelta(symIdx);
            const bool light = phaseCheckLight;
            phaseCheckLight = false;
            if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] scattered pilot check at sym %llu: the real stream is %d symbol(s) ahead of the count\n", (unsigned long long)absSym, delta);
            if (delta > 0) {
                if (streaming) for (int i = 0; i < delta; i++) pushErasure((symIdx + i) % 68);
                frameStartAbs -= (uint64_t)delta; frameRefAbs -= (uint64_t)delta;
                symIdx = (symIdx + delta) % 68;
            }
            if (streaming && !(light && delta == 0)) { holding = true; holdFrom = absSym; }
        }
        // (the continual pilots do not fit the previous symbol's at all: samples went missing inside it, nothing in it is worth learning)
        const bool torn = irOn && irAnchored && (jumpSeen || pilCoh < std::min(0.6, 0.6 * cohAvg) || (pilCoh < 0.85 * cohAvg && tpsCoh < std::min(0.6, tpsAvg - 4 * std::sqrt(std::max(0.0, 1 - tpsAvg * tpsAvg) / (2.0 * (double)tpsCarriers(mode).size()))))); if (irOn && lowRun == 0 && !torn) { cohAvg += 0.05 * (pilCoh - cohAvg); tpsAvg += 0.05 * (tpsCoh - tpsAvg); } if (torn) jumpSeen = true;
        if (irOn && irAnchored && !torn && lowRun == 0) { refCp = prevCp; refTps = prevTps; refValid = true; }
        if (lowRun > 0 || torn) { if (streaming) pushErasure(symIdx); }   // this symbol's correlation has collapsed: nothing to decode, nothing to learn from
        else estimateAndDecode(symIdx);
        if (holding && held.size() >= 24) realign();
        // per-frame TPS re-check at the frame boundary
        if (symIdx == 67) verifyFrame();
    }

    // the scattered-pilot position of this symbol from the power vote (phPow[h]: the position h + absSym)
    int scatPos() const { return (int)((prePhase + absSym) & 3); }
    void findTps() {
        // look for the 16-bit sync word in the bit history
        const size_t n = tpsBitsSeen.size();
        if (n < 68 + 2) return;
        // search the newest 68+ window start positions
        for (size_t p = n >= 140 ? n - 140 : 0; p + 70 <= n; p++) {
            // bits s1..s16 live at symbols p+1..p+16 when the frame starts at p
            if (tpsBitsSeen[p + 1] < 0) continue;
            uint8_t b[68];
            bool ok = true;
            for (int i = 0; i < 68; i++) { const int v = tpsBitsSeen[p + i]; if (v < 0 && i > 0) { ok = false; break; } b[i] = v < 0 ? 0 : (uint8_t)v; }
            if (!ok) continue;
            Params q; int fi; bool odd;
            if (tpsDecode(b, q, fi, odd)) {
                if (q.mode != mode || q.guard != gi) { continue; }
                prm = q;
                frameStartAbs = tpsBase + p;
                frameIdx = fi;
                frameRefAbs = frameStartAbs; frameRefIdx = fi;
                // the frame of the symbols the error correction gets from now on (the in-depth interleaver of the 2K mode needs it); fecPush
                // counts the frames on from here
                pushFrame = (int)((fi + (absSym - frameStartAbs) / 68) & 3); lastPushSym = (int)((absSym - frameStartAbs) % 68) - 1;
                tpsOk = true;
                secSinceTps = 0;
                tpsFailures = 0;
                fecPrm = prm;
                // everything before this point has been consumed; the symbols after p+67 are processed from now on, but the
                // symbol index of the current symbol is derived from the frame start
                return;
            }
        }
    }

    void verifyFrame() {
        // after a full frame: re-read its TPS bits (symbols frameStart.. +67 of the frame that just ended)
        const uint64_t f0 = absSym - 67;
        if (f0 < tpsBase || f0 - tpsBase + 68 > tpsBitsSeen.size()) return;
        uint8_t b[68];
        for (int i = 0; i < 68; i++) { const int v = tpsBitsSeen[f0 - tpsBase + i]; b[i] = v < 0 ? 0 : (uint8_t)v; }
        Params q; int fi; bool odd;
        const bool frameOk = tpsDecode(b, q, fi, odd, 2) && q.mode == mode && q.guard == gi;
        if (frameOk) {
            postResync = 0;
            tpsFailures = 0;
            secSinceTps = 0;
            frameIdx = fi;
            frameRefAbs = f0; frameRefIdx = fi;
            if (!(q == prm)) { prm = q; fecPrm = prm; }
        } else if (postResync > 0) {
            // After a resync the first frame that comes round holds the gap and is expected to fail. If the second one fails too, whole symbols went
            // missing (more than the scattered-pilot check can tell, which is only the position modulo four): look for the TPS block again at once,
            // keeping the symbol timing, the carrier offset and the channel, instead of waiting for three failures and starting from scratch.
            if (--postResync == 0) { tpsOk = false; tpsFailures = 0; if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] TPS still wrong after the resync at sym %llu: look for it again\n", (unsigned long long)absSym); }
        } else if (++tpsFailures >= 3) {
            if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] TPS verification failed 3 times at sym %llu: start over\n", (unsigned long long)absSym);
            // lost: start over with a fresh acquisition
            tpsOk = false; state = 0; detect = 1; agreeCount = 0;
        }
    }

    // A symbol that carries no information (its correlation has collapsed, or the channel estimate is still being rebuilt after a resync) must
    // still go through the error correction as a symbol of erased cells. Leaving it out would shift the bit stream by a whole symbol, and the
    // sync bytes, which bypass the interleaver, would still look right while every block fails.
    // Which of the four scattered-pilot positions does this symbol (in Y) have, against the one the receiver's symbol count says? The pilots sit on
    // carriers 3 * (symbol index mod 4) + 12 j with known signs, so the right position shows as pilots whose neighbours (12 carriers apart) agree
    // in phase, and a wrong one does not. Returns how many symbols the real stream is ahead of the count (0..3), or 0 when it cannot tell.
    int scatteredPhaseDelta(int symIdx) const {
        double score[4];
        for (int h = 0; h < 4; h++) {
            cd sum = 0, prev = 0; double mag = 0; bool have = false;
            for (int k = 3 * h; k < K; k += 12) {
                const cd v = cd(Y[k].real(), Y[k].imag()) * (double)pilotValue(k);
                if (have) { const cd z = v * std::conj(prev); sum += z; mag += std::abs(z); }
                prev = v; have = true;
            }
            if (irOn && refValid && gridFilled >= 4) {   // against the channel known from before the gap (the window is back on its place): neighbouring pilots say nothing when the echoes are long
                sum = 0; mag = 0;
                for (int k = 3 * h; k < K; k += 12) { const cf32 g = gridPoint((size_t)(k / 3)); const cd z = cd(Y[k].real(), Y[k].imag()) * (double)pilotValue(k) * std::conj(cd(g.real(), g.imag())) * std::polar(1.0, -accSlope * (k - kc)); sum += z; mag += std::abs(z); }
                score[h] = mag > 0 ? std::abs(sum) / mag : 0; continue;
            }
            score[h] = mag > 0 ? std::abs(sum) / mag : 0;
        }
        int best = 0;
        for (int h = 1; h < 4; h++) if (score[h] > score[best]) best = h;
        double second = 0;
        for (int h = 0; h < 4; h++) if (h != best) second = std::max(second, score[h]);
        if (score[best] < 0.5 || score[best] < 1.5 * second) return 0;
        return ((best - symIdx % 4) % 4 + 4) % 4;
    }

    void pushErasure(int symIdx) {
        if (ti && !pend.empty()) { Pend p = takePend(); p.symIdx = symIdx; p.erase = true; p.t = (int64_t)absSym; pend.push_back(std::move(p)); return; }
        pushErasureNow(symIdx);
    }
    void pushErasureNow(int symIdx) {
        const int Nd = dataCarriers(mode);
        std::vector<cf32> eq((size_t)Nd, cf32(0, 0));
        std::vector<float> n0((size_t)Nd, 1e6f);
        fecPush(eq.data(), n0.data(), symIdx);
    }
    // one symbol into the error correction (or into the hold after a resync), and the packets that come out to the callback
    int pushFrame = 0, lastPushSym = -1;   // the frame (0..3) of the symbols going into the error correction, counted at each wrap of symIdx
    void fecPush(const cf32* eq, const float* n0, int symIdx) {
        const int Nd = dataCarriers(mode);
        if (holding) { held.push_back({std::vector<cf32>(eq, eq + Nd), std::vector<float>(n0, n0 + Nd), symIdx}); return; }
        if (symIdx < lastPushSym) pushFrame = (pushFrame + 1) & 3;
        lastPushSym = symIdx;
        FecJob j = takeJob();
        j.eq.assign(eq, eq + Nd); j.n0.assign(n0, n0 + Nd);
        j.symIdx = symIdx; j.frame = pushFrame; j.prm = fecPrm; j.lp = lpReq.load(); j.secs = (double)(N + G) / fn; j.seq = fecSeqOut++;
        fecPipe->push(std::move(j));
    }
    void flushHeld(int extra) {
        holding = false;
        if (held.empty()) return;
        const int Nd = dataCarriers(mode);
        if (extra > 0) {
            std::vector<cf32> eq((size_t)Nd, cf32(0, 0));
            std::vector<float> n0((size_t)Nd, 1e6f);
            for (int i = 0; i < extra; i++) fecPush(eq.data(), n0.data(), (held[0].symIdx + i) % 68);
        }
        for (auto& h : held) fecPush(h.eq.data(), h.n0.data(), (h.symIdx + extra) % 68);
        held.clear();
    }
    // Which whole number of four-symbol steps (beyond what the scattered pilots said) puts the TPS bits seen since the resync where they belong?
    // Every bit of the 68-bit block is known from the parameters and the frame number, so two dozen symbols leave one answer. Not clear: none.
    void realign() {
        std::array<std::array<uint8_t, 68>, 4> tb;
        for (int f = 0; f < 4; f++) tb[(size_t)f] = tpsBits(prm, f);
        int best = 0, bestMis = 1 << 30, secondMis = 1 << 30;
        for (int extra = 0; extra < 68; extra += 4) {
            int mis = 0;
            for (uint64_t a = holdFrom; a <= absSym; a++) {
                if (a < tpsBase || a - tpsBase >= tpsBitsSeen.size()) continue;
                const int v = tpsBitsSeen[(size_t)(a - tpsBase)];
                if (v < 0) continue;
                const int64_t rel = (int64_t)a - (int64_t)frameRefAbs + extra + 68 * frameRefIdx;
                const int pos = (int)(((rel % 272) + 272) % 272);
                if (pos % 68 == 0) continue;
                mis += v != tb[(size_t)(pos / 68)][(size_t)(pos % 68)];
            }
            if (mis < bestMis) { secondMis = bestMis; bestMis = mis; best = extra; }
            else if (mis < secondMis) secondMis = mis;
        }
        const bool sure = best > 0 && bestMis <= 2 && secondMis >= bestMis + 4;
        if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] TPS realignment at sym %llu: %d more symbol(s) lost (%d wrong bits, next best %d)%s\n", (unsigned long long)absSym, best, bestMis, secondMis, sure ? "" : ", kept");
        if (!sure) { flushHeld(0); return; }
        frameStartAbs -= (uint64_t)best; frameRefAbs -= (uint64_t)best;
        flushHeld(best);
    }

    void estimateAndDecode(int symIdx, bool probe = false) {
        DECT2_STAGE_VAR(est, "dvbt.chanest");
        const auto& cp = continualPilots(mode);
        // ---- per-symbol common phase and timing slope from the continual pilots, relative to their running reference
        // (the work buffers are members, kept from symbol to symbol: nothing is allocated per symbol)
        std::vector<cf32>& c = ceC;
        c.resize(cp.size());
        for (size_t i = 0; i < cp.size(); i++) c[i] = Y[cp[i]] * cpInv[i];
        if (cpRefValid) {
            // The symbol's common phase and phase ramp (timing) relative to the continual-pilot reference. The running totals
            // accumulate small per-symbol corrections, so nothing ever has to be unwrapped even when the clock drifts for minutes.
            // A step of the timing loop is not small: moving the window by d samples turns carrier f by 2 pi f d / N, nearly +-pi at
            // the band edges in 8K, so the fit below wraps and misses most of it, and the next symbols decode against a wrong channel.
            // The step is known, so add its ramp first and let the fit measure only what is left.
            if (irOn) accSlope -= 2 * M_PI * moveAvg / N;
            if (winShift != 0) {
                accSlope += 2 * M_PI * winShift / N;
                accPhi += 2 * M_PI * (double)intShift * winShift / N;
            }
                        std::vector<cd>& z = ceZ;
            z.resize(cp.size());
            cd tot = 0;
            constexpr int kRef = 1; const bool prevRef = irOn && kRef && cpHist >= 1 && ceH1.size() == cp.size();
            ramp.set(-accPhi, -accSlope, kc, K);
            for (size_t i = 0; i < cp.size(); i++) {
                z[i] = cd(c[i].real(), c[i].imag()) * ramp.at(cp[i]) * std::conj(prevRef ? cd(ceH1[i].real(), ceH1[i].imag()) : cd(cpRef[i].real(), cpRef[i].imag()));
                tot += z[i];
            }
            const double phi0 = std::arg(tot);
            const cd rot0 = std::polar(1.0, -phi0);
            double sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
            ceArg.resize(cp.size());
            for (size_t i = 0; i < cp.size(); i++) { z[i] *= rot0; ceArg[i] = fastAtan2((float)z[i].imag(), (float)z[i].real()); }
            for (size_t i = 0; i < cp.size(); i++) {
                const double w = std::norm(z[i]), x = (double)(cp[i] - kc), y = ceArg[i];
                sw += w; sx += w * x; sy += w * y; sxx += w * x * x; sxy += w * x * y;
            }
            double dSlope = 0, dPhi = phi0;
            const double det = sw * sxx - sx * sx;
            if (det > 1e-12) { dSlope = (sw * sxy - sx * sy) / det; dPhi = phi0 + (sy - dSlope * sx) / sw; }
            if (prevRef) { constexpr double kS = 0.1; dPhi = phi0; dSlope *= kS; }
            accPhi += dPhi; accSlope += dSlope;
        }
        const double phi = accPhi, slope = accSlope;
        // derotate the whole symbol by (phi + slope*(k-kc)): a phasor for every block of 64 carriers and a table for the steps inside it
        std::vector<cf32>& Yc = ceYc;
        Yc.resize(K);
        {
            constexpr int B = Ramp::B;
            ramp.set(-phi, -slope, kc, K);
            float tr[B], ti[B];
            for (int j = 0; j < B; j++) { tr[j] = (float)ramp.in[j].real(); ti[j] = (float)ramp.in[j].imag(); }
            for (int k0 = 0; k0 < K; k0 += B) { const cd& b = ramp.block[(size_t)(k0 / B)]; turnRow((const float*)&Y[(size_t)k0], (float)b.real(), (float)b.imag(), tr, ti, (float*)&Yc[(size_t)k0], std::min(B, K - k0)); }
        }
        ceCv.resize(cp.size());
        for (size_t i = 0; i < cp.size(); i++) ceCv[i] = Yc[cp[i]] * cpInv[i];
        for (size_t i = 0; i < cp.size(); i++) {
            const cf32 v = ceCv[i];
            cpRef[i] = cpRefValid ? cpRef[i] * 0.85f + v * 0.15f : v;
        }
        cpRefValid = true;
        // ---- noise from the continual pilots against their smoothed reference
        {
            double e = 0;
            for (size_t i = 0; i < cp.size(); i++) e += std::norm(ceCv[i] - cpRef[i]);
            e /= (double)cp.size();
            const double s2 = std::max(1e-6, e * (16.0 / 9.0) * 1.2); // Y-domain variance; mild correction for the reference's own noise
            sigma2 = 0.9 * sigma2 + 0.1 * s2;
        }
        // ---- how fast does the channel change against the noise? The continual pilots one and two symbols back (in the same derotated
        // frame) answer it: E|c_l - c_l-1|^2 = 2 r + q and E|c_l - c_l-2|^2 = 2 r + 4 q for a channel that changes smoothly (q: its change
        // over one symbol, r: the noise of one pilot). That sets how much the scattered pilots are averaged over time below.
        {
            if (cpHist >= 2 && ceH1.size() == cp.size() && ceH2.size() == cp.size()) {
                double d1 = 0, d2 = 0;
                for (size_t i = 0; i < cp.size(); i++) { d1 += std::norm(ceCv[i] - ceH1[i]); d2 += std::norm(ceCv[i] - ceH2[i]); }
                d1 /= (double)cp.size(); d2 /= (double)cp.size();
                if (ceStats == 0) { ceD1 = d1; ceD2 = d2; } else { ceD1 += 0.08 * (d1 - ceD1); ceD2 += 0.08 * (d2 - ceD2); }
                ceStats++;
                constexpr bool kSg = true;
                if (irOn && kSg && ceStats >= 4) sigma2 = std::max(1e-6, 16.0 / 9.0 * std::max((4 * ceD1 - ceD2) / 6, 0.05 * ceD1));   // without the channel's own movement
            }
            if (irOn && twOn) acfUpdate();
            ceH2.swap(ceH1); ceH1 = ceCv; cpHist = std::min(cpHist + 1, 2);
            if (ceStats >= 8) {
                const double r = std::max(1e-12, (4 * ceD1 - ceD2) / 6), q = std::max(0.0, (ceD2 - ceD1) / 3);
                // The gain a of the average over a grid point's pilots (one every fourth symbol): its noise is r a / (2 - a), and a channel
                // moving by v per pilot (|v|^2 = 16 q: a smooth change) leaves it (1 - a) / a pilots behind, an error of |v|^2 ((1 - a) / a)^2.
                // The gain with the least of the two (a Kalman gain for a random walk lags a moving receiver's channel: at 10 Hz in 8K the
                // MER stopped at 27 dB).
                double best = 1, bestE = 1e300;
                for (int i = 1; i <= 20; i++) {
                    const double a = i / 20.0;
                    const double e = 16 * q * ((1 - a) / a) * ((1 - a) / a) + r * a / (2 - a);
                    if (e < bestE) { bestE = e; best = a; }
                }
                ceAlpha = std::max(1.0 / 10, best);
            } else ceAlpha = 1;
        }
        // ---- scattered pilots of this symbol refresh one quarter of the grid (carriers 3 * (4j + l mod 4)). A still channel: averaged over
        // time with the gain above (noise of the estimate down by up to 10 dB, worth up to 1.9 dB of threshold); a fast one: the newest pilot.
        const int l4 = symIdx % 4;
        {
            const int nq = (int)pilotInv[l4].size(), age = gridAge[l4], from = gvHead[l4], to = (from + 1) % kHist;
            twHead[l4] = (twHead[l4] + 1) % TJ;
            if (twM != gridM) { twM = gridM; for (int q = 0; q < 4; q++) { twRe[q].assign((size_t)(gridM * TJ), 0.f); twIm[q].assign((size_t)(gridM * TJ), 0.f); } }
            float* __restrict vr = &twRe[l4][(size_t)(twHead[l4] * gridM)]; float* __restrict vi = &twIm[l4][(size_t)(twHead[l4] * gridM)];   // this symbol's row of raw pilots
            { const cf32* y = &Yc[(size_t)(3 * l4)]; const float* inv = pilotInv[l4].data(); for (int j = 0; j < nq; j++, y += 12) { vr[j] = y->real() * inv[j]; vi[j] = y->imag() * inv[j]; } }
            if (age > 8) std::fill_n(gvT[l4], kHist, (int64_t)-1);   // stale: start again
            const bool first = ceOld || age > 8;
            gridCnt[l4] = first ? 1 : std::min(1000, gridCnt[l4] + 1);
            const float a = first ? 1.f : (float)std::max(ceAlpha, 1.0 / gridCnt[l4]);
            const float* was = &gvRe[l4][(size_t)(from * gridM)]; const float* wasI = &gvIm[l4][(size_t)(from * gridM)];
            float* __restrict nr = &gvRe[l4][(size_t)(to * gridM)]; float* __restrict ni = &gvIm[l4][(size_t)(to * gridM)];
            if (first) { std::copy(vr, vr + nq, nr); std::copy(vi, vi + nq, ni); }
            else for (int j = 0; j < nq; j++) { nr[j] = was[j] + a * (vr[j] - was[j]); ni[j] = wasI[j] + a * (vi[j] - wasI[j]); }
            gvHead[l4] = to; gvT[l4][to] = (int64_t)absSym; gridAge[l4] = 0;
        }
        // grid points that coincide with continual pilots get the better (smoothed) estimate (not with the time interpolation: the smoothed
        // reference lags a fast channel, and those points get a scattered pilot every fourth symbol like all others)
        if (!ti) for (size_t i = 0; i < cp.size(); i++) if (cp[i] % 3 == 0) { const int n = cp[i] / 3, q = n & 3; const size_t at = (size_t)(gvHead[q] * gridM + n / 4); gvRe[q][at] = cpRef[i].real(); gvIm[q][at] = cpRef[i].imag(); }
        for (int& a : gridAge) if (a < 250) a++;
        gridFilled++;
        if (irOn && twOn) { rawFill = lastEstSym + 1 == absSym ? rawFill + 1 : 1; lastEstSym = absSym; twAge++; if (rawFill / 4 < 3) twReady = false; else if (rawFill <= 4 * TJ ? rawFill % 4 == 0 : twAge >= 16) buildTime(); }
        if (irOn && gridFilled >= 4 && (!wReady || gridFilled == 8 || gridFilled == 12 || gridFilled % 16 == 0)) {
            measurePdp(); const double before = symStart; placeByIr((int64_t)prevWin); symWinShiftPending = (int)(symStart - before);
            // the noise left on a grid point after the averaging over time
            buildWiener(twReady ? twErr : sigma2 * 9.0 / 16.0 * ceAlpha / (2 - ceAlpha));
        }
        if (probe) return;
        if (gridFilled < 4) { est.stop(); if (probe) return; if (streaming || !pend.empty()) pushErasure(symIdx); return; }
        if (!ti) { equalise(Yc, symIdx, (int64_t)absSym); return; }
        // Time interpolation: every grid point gets a pilot every fourth symbol. The symbol kTiDelay back has two pilots on each grid point
        // before it and two after it (by now): its channel is interpolated between them, not the newest pilot, which for a moving receiver is
        // up to three symbols stale (at 100 Hz Doppler in 2K: a third of a radian, enough to wreck 16-QAM).
        Pend pe = takePend();
        pe.Yc.assign(Yc.begin(), Yc.end()); pe.symIdx = symIdx; pe.t = (int64_t)absSym; pe.erase = false; pe.phi = accPhi; pe.slope = accSlope;
        pend.push_back(std::move(pe));
        nowL4 = symIdx % 4;
        drainPend((int64_t)absSym - (irOn && twOn ? tD : kTiDelay));
    }
    // the delay line of the time interpolation: symbols (or erasures) in the order they go to the error correction
    struct Pend { double phi = 0, slope = 0; std::vector<cf32> Yc; int symIdx = 0; int64_t t = 0; bool erase = false; };
    std::deque<Pend> pend;
    std::vector<Pend> pendSpare;
    Pend takePend() { if (pendSpare.empty()) return Pend(); Pend p = std::move(pendSpare.back()); pendSpare.pop_back(); return p; }
    void drainPend(int64_t upTo) {
        while (!pend.empty() && (pend.front().erase || pend.front().t <= upTo)) {
            Pend p = std::move(pend.front());
            pend.pop_front();
            if (p.erase) pushErasureNow(p.symIdx);
            else {
                if (irOn && twOn && twReady && p.t + tD == (int64_t)absSym && lastEstSym == absSym) runTime(nowL4);
                else { twOut.resize((size_t)(8 * gridM)); for (int q = 0; q < 4; q++) timeInterp(q, p.t, &twOut[(size_t)(2 * q * gridM)]); weaveGrid(); }
                curPend = &p; equalise(p.Yc, p.symIdx, p.t, true); curPend = nullptr;
            }
            pendSpare.push_back(std::move(p));
        }
    }
    void drainAll() { drainPend(INT64_MAX); }
    // Each grid point's last estimates (one every fourth symbol) and when they were taken. The delayed symbol's channel is a cubic through
    // the two estimates before it and the two after (a straight line between two loses 16 dB of MER at 40 Hz Doppler in 8K: the pilots are
    // 4.5 ms apart, a path turns by more than a radian in between); a line where fewer are known, the newest where nothing follows.
    // All points of a class have theirs at the same symbols, so the weights are the class's. out: a real and an imaginary row.
    void timeInterp(int q, int64_t m, float* out) const {
        int64_t ht[kHist]; int at[kHist];   // oldest first
        for (int j = 0; j < kHist; j++) { at[j] = (gvHead[q] + 1 + j) % kHist; ht[j] = gvT[q][at[j]]; }
        int j1 = -1;   // the first estimate after m
        for (int j = 0; j < kHist; j++) if (ht[j] >= 0 && ht[j] > m) { j1 = j; break; }
        int from = kHist - 1, terms = 1; float w[8] = {1};
        if (j1 >= 0) {
            if (j1 == 0 || ht[j1 - 1] < 0) from = j1;
            else if (j1 >= 2 && j1 + 1 < kHist && ht[j1 - 2] >= 0 && ht[j1 + 1] >= 0) {
                from = j1 - 2; terms = 4; const int64_t* t = &ht[from];
                for (int a = 0; a < 4; a++) { double v = 1; for (int b = 0; b < 4; b++) if (b != a) v *= (double)(m - t[b]) / (double)(t[a] - t[b]); w[2 * a] = (float)v; }
            } else { from = j1 - 1; terms = 2; w[2] = (float)((double)(m - ht[from]) / (double)(ht[j1] - ht[from])); w[0] = 1.f - w[2]; }
        }
        const float *re[4], *im[4]; for (int a = 0; a < terms; a++) { const size_t r = (size_t)(at[from + a] * gridM); re[a] = &gvRe[q][r]; im[a] = &gvIm[q][r]; }
        rowSum(re, im, w, terms, out, out + gridM, gridM);
    }
    const bool ti = !getenv("DECT2_DVBT_NOTI");   // A/B switch: DECT2_DVBT_NOTI=1 uses the newest pilot on each grid point (as before)

    // ---- equalise one symbol with the channel interpolated from the grid (the current one, or the time-interpolated one for a delayed symbol)
    void equalise(const std::vector<cf32>& Yc, int symIdx, int64_t tSym, bool gridAt = false) {   // gridAt: wGr, wGi are the grid
        DECT2_STAGE_VAR(est, "dvbt.chanest");
        (void)tSym;
        const auto& cp = continualPilots(mode);
        const auto& tpsK = tpsCarriers(mode);
        const int l4 = symIdx % 4;
        if (!gridAt) { gatherGrid(); wGr.resize(grid.size()); wGi.resize(grid.size()); for (size_t n = 0; n < grid.size(); n++) { wGr[n] = grid[n].real(); wGi[n] = grid[n].imag(); } }
        // The carriers were turned by the running phase ramp (accSlope), which carries every step of the window since the reference was set:
        // in the turned carriers a path at delay tau sits at tau + accSlope N / 2 pi. The delay window must move with it, or after the window
        // has moved by a few dozen samples (the timing loop over minutes of clock drift, or one placement under a strong echo) a path falls out
        // of it and the channel estimate folds it to the wrong delay.
        const double slopeDelay = accSlope * (double)N / (2 * M_PI);
        const int slopeD = (int)std::lround(slopeDelay);
        const double tau0 = (double)back + (double)G / 2.0 + slopeDelay;
        const bool wien = irOn && wienOn && wReady;
        std::vector<cf32>& g = scrGrid;
        if (!wien) { apartH = false; g.resize((size_t)(K + 2) / 3); for (size_t n = 0; n < g.size(); n++) g[n] = cf32(wGr[n], wGi[n]); }
        // the delay window: by default G/2 +- N/6 around the main path (all the pilot grid can tell apart). Once the channel's real delay
        // spread is known (from its impulse response, measured again every 16 symbols) only that much, with margin: the interpolator then
        // passes less noise (a single path in 8K: a window of ~100 samples instead of 2730, the estimate's noise down by more than 10 dB).
        if (wien) runWiener();
        else if (!ceNoNarrow && ceDelayKnown) interp.run(g, 3, K, N, (double)back + slopeDelay + ceDelayCentre, H, std::min(1.0, ceDelayHalf / ((double)N / 6.0)));
        else interp.run(g, 3, K, N, tau0, H, 1.0);
        if (!wien && !ceNoNarrow && (gridFilled == 8 || (gridFilled > 8 && gridFilled % 16 == 0))) {
            // measured on the full-window estimate (a narrowed one cannot show an echo that has just appeared outside it)
            if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] chanest sym %llu: alpha %.3f d1 %.3g d2 %.3g sigma2 %.3g window %s %.0f +- %.0f\n", (unsigned long long)absSym, ceAlpha, ceD1, ceD2, sigma2, ceDelayKnown ? "narrow" : "full", ceDelayCentre, ceDelayHalf);
            std::vector<cf32>& Hw = ceHw;
            if (ceDelayKnown) interp.run(g, 3, K, N, tau0, Hw, 1.0); else Hw = H;
            int tMin, tMax;
            const int lo = std::max(-std::max(G / 2, 64), G / 2 - N / 6), hi = std::min(G * 3 / 2, G / 2 + N / 6);
            if (delaySpan(Hw, N, lo, hi, back + slopeD, tMin, tMax)) {
                const double centre = 0.5 * (tMin + tMax), half = 0.5 * (tMax - tMin) * 1.4 + 48;
                ceDelayKnown = half / ((double)N / 6.0) < 0.9;
                ceDelayCentre = centre; ceDelayHalf = half;
            } else ceDelayKnown = false;
        }
        // ---- equalise the data carriers
        const std::vector<cf32>* YcU = &Yc;
        if (roleMode != mode) {   // the pattern repeats every 4 symbols: the data carriers of each of the four, in order
            for (int l = 0; l < 4; l++) {
                std::vector<uint8_t> roles;
                carrierRoles(mode, l, roles);
                dataIdx[l].clear();
                for (int k = 0; k < K && k < (int)roles.size(); k++) if (roles[k] == 0) dataIdx[l].push_back(k);
                dataOn[l].assign((size_t)K, 0.f); for (int k : dataIdx[l]) dataOn[l][(size_t)k] = 1.f;
                dataRuns[l].clear(); for (int k : dataIdx[l]) { if (dataRuns[l].empty() || dataRuns[l].back().first + dataRuns[l].back().second != k) dataRuns[l].push_back({k, 0}); dataRuns[l].back().second++; }
            }
            roleMode = mode;
            carrierErase.reset(K);
        }
        double s2u = sigma2;
        double isi = 0, preI = 0;
        if (wien && icOn && curPend && isiWorth(s2u, isi, preI)) { joinH(); icY = Yc; if (cancelIsi(icY, symIdx, tSym, s2u, isi, preI)) YcU = &icY; }
        const std::vector<int>& dk = dataIdx[symIdx % 4];
        const int Nd = dataCarriers(mode);
        if ((int)dk.size() < Nd) return;
        std::vector<cf32>& eq = scrEq;
        std::vector<float>& n0 = scrN0;
        eq.resize((size_t)Nd); n0.resize((size_t)Nd);
        const bool watch = carrierErase.enabled();
        if (wien && !flatN0) {
            // all carriers in one row, then the data carriers out of it. watch: received against expected power per carrier, both averaged before the
            // division: a moving notch is no interferer
            constexpr int kCopy = 8;   // cells copied at a time
            if (watch && (int)erP.size() != K) { erP.assign(K, 0.f); erQ.assign(K, 0.f); erN.assign(K, 0.f); std::fill_n(erSeen, 4, 0); }
            eqK.resize((size_t)(K + kCopy)); eqN0.resize((size_t)(K + kCopy)); eq.resize((size_t)(Nd + kCopy)); n0.resize((size_t)(Nd + kCopy));
            const std::vector<float>& on = dataOn[symIdx % 4];
            // a carrier is a data carrier in three of the four patterns at least
            if (watch && erOthers() < 32) erSeen[symIdx % 4]++;
            if (watch && erOthers() >= 32) equaliseSettled({(const float*)YcU->data(), Hr.data(), Hi.data(), hErr.data(), on.data(), erP.data(), erQ.data(), (float*)eqK.data(), eqN0.data()}, (float)s2u, K);
            else { joinH(); equaliseRow({(const float*)YcU->data(), (const float*)H.data(), hErr.data(), on.data(), erP.data(), erQ.data(), erN.data(), (float*)eqK.data(), eqN0.data()}, (float)s2u, watch, K); }
            int at = 0;   // the data carriers, run by run (what is copied too much the next run covers)
            for (const auto& r : dataRuns[symIdx % 4]) {
                if (at + r.second > Nd) break;
                for (int j = 0; j < r.second; j += kCopy) { std::memcpy((void*)&eq[(size_t)(at + j)], &eqK[(size_t)(r.first + j)], kCopy * sizeof(cf32)); std::memcpy(&n0[(size_t)(at + j)], &eqN0[(size_t)(r.first + j)], kCopy * sizeof(float)); }
                at += r.second;
            }
        } else {
        joinH();
        // the data carriers' channel and value side by side first, then one plain loop over them (the same operations, which now vectorise)
        hD.resize((size_t)Nd); yD.resize((size_t)Nd);
        for (int i = 0; i < Nd; i++) { hD[(size_t)i] = H[(size_t)dk[(size_t)i]]; yD[(size_t)i] = (*YcU)[(size_t)dk[(size_t)i]]; }
        {
            const cf32* __restrict hp = hD.data();
            const cf32* __restrict yp = yD.data();
            cf32* __restrict ep = eq.data();
            float* __restrict np = n0.data();
            // one reciprocal per carrier for the cell and its noise (instead of two float and one double division; the values move in
            // the last bits, the decoded stream does not)
            float s2h = (float)(0.5 * s2u);
            if (flatN0) { double sr = 0; for (int i = 0; i < Nd; i++) sr += 1.0 / std::max(1e-9f, std::norm(hp[i])); s2h *= (float)(sr / Nd); }   // A/B: the mean noise variance for all
            for (int i = 0; i < Nd; i++) {
                const float r = 1.f / std::max(1e-9f, std::norm(hp[i]));
                ep[i] = yp[i] * std::conj(hp[i]) * r;
                np[i] = flatN0 ? s2h : s2h * r;
            }
        }
        carrierErase.apply(eq.data(), n0.data(), dk.data(), Nd, K);
        }
        est.stop();
        fecPush(eq.data(), n0.data(), symIdx);
        streaming = true;
        // ---- display data
        const uint64_t showEvery = (uint64_t)std::max(6.0, std::ceil(0.025 * fn / (double)(N + G)));
        if (!showEver || symbols - lastShowSym >= showEvery) {
            DECT2_STAGE("dvbt.telemetry");
            showEver = true; lastShowSym = symbols; showSeq++; joinH();
            eqShow.clear();
            const int step = std::max(1, Nd / 1500);
            for (int i = 0; i < Nd; i += step) eqShow.push_back(eq[i]);
            rawShow.clear();
            const int st2 = std::max(1, K / 1500);
            for (int k = 0; k < K; k += st2) rawShow.push_back(Yc[k] / std::max(1e-3f, math::mag(H[k])));
            chMag.clear(); chPh.clear();
            const int dec = std::max(1, K / 2048);
            for (int k = 0; k < K; k += dec) { chMag.push_back(20.f * std::log10(std::max(1e-6f, math::mag(H[k])))); chPh.push_back(std::arg(H[k])); }
            chDecimV = dec;
            pilotShow.clear();   // equalised pilots (BPSK, +-1 after removing the 4/3 boost): a quick picture of the channel estimate's quality
            for (int k = 3 * l4; k < K; k += 12) pilotShow.push_back(Yc[k] / H[k] * 0.75f);
            for (int k : cp) if (k % 12 != 3 * l4) pilotShow.push_back(Yc[k] / H[k] * 0.75f);
            const int back0 = G / 8;
            irTauMin = -N / 16;
            impulseResponse(H, N, irTauMin, G + std::max(8, G / 4), back + back0 + (int)std::lround(accSlope * (double)N / (2 * M_PI)), irDb);
            double sn = 0;
            for (int k = 0; k < K; k += 7) sn += std::norm(H[k]);
            sn /= (double)((K + 6) / 7);
            snrDb = 10 * std::log10(std::max(1e-9, sn / sigma2));
        }
        lastTpsK = tpsK.size();
    }
    int chDecimV = 1;
    size_t lastTpsK = 0;
    std::vector<cf32> ceC, ceYc, ceCv;   // estimateAndDecode()'s work buffers
    std::vector<cf32> ceH1, ceH2;     // the continual pilots one and two symbols back (for the noise / channel-change estimate)
    int cpHist = 0, ceStats = 0;
    double ceD1 = 0, ceD2 = 0, ceAlpha = 1;
    const bool ceOld = getenv("DECT2_DVBT_CE_OLD") != nullptr;   // A/B: the newest pilot only (as before 3.0)
    const bool ceNoNarrow = getenv("DECT2_DVBT_NONARROW") != nullptr;   // A/B: the full delay window always
    const bool ceNoPlace = getenv("DECT2_DVBT_NOPLACE") != nullptr;      // A/B: the window where the cyclic-prefix peak puts it
    uint64_t placements = 0;
    bool ceDelayKnown = false;
    double ceDelayCentre = 0, ceDelayHalf = 0;
    std::vector<cf32> ceHw;
    std::vector<cd> ceZ; std::vector<float> ceArg;
    std::vector<float> dataOn[4], eqN0; std::vector<cf32> eqK;   // 1 on the data carriers of each pattern; one symbol's cells by carrier
    std::vector<int> dataIdx[4];   // the data carriers of the four symbol patterns (estimateAndDecode)
    std::vector<std::pair<int, int>> dataRuns[4];   // the same as first carrier and length
    int erSeen[4] = {0, 0, 0, 0};   // symbols of each pattern in the averages erP, erQ
    int erOthers() const { return erSeen[0] + erSeen[1] + erSeen[2] + erSeen[3] - *std::max_element(erSeen, erSeen + 4); }
    int roleMode = -1;
    std::vector<cf32> hD, yD;

    // ------------------------------------------------------------------ the error correction stage
    // Demapping, Viterbi and Reed-Solomon of one symbol after another. Synchronous by default (feed() returns with everything decoded); with
    // setPipelined(true) (live radios) on a thread of its own behind a bounded queue, so the thread that feeds the receiver (the one the radio's
    // ring waits for) only resamples, synchronises and equalises: in 8K 64-QAM 2/3 the decoder is more than half of the work. A queue that
    // overflows (the decoder is too slow for this machine) drops the oldest symbols; the decoder then starts afresh at the next one (it finds
    // the packet sync again within a block) and the drops are counted (fecDrops, logged with DECT2_DEBUG).
    struct FecJob { std::vector<cf32> eq; std::vector<float> n0; int symIdx = 0, frame = 0; Params prm; bool lp = false; double secs = 0; uint64_t seq = 0; };
    Params fecPrm;                   // what the decoder is configured with: applied in order with the symbols (producer)
    uint64_t fecSeqOut = 0;          // producer: sequence number of the next symbol
    uint64_t fecSeqIn = 0;           // decoder: the one it expects
    std::atomic<uint64_t> fecDrops{0};
    std::vector<uint8_t> pktBuf;     // decoder thread from here on
    double streamSecs = 0;
    uint64_t packetsOut = 0;
    std::mutex fecMu;                // guards fecSnap and spare
    FecStats fecSnap;
    std::vector<FecJob> spare;       // jobs whose buffers can be used again
    FecJob takeJob() {
        std::lock_guard<std::mutex> lk(fecMu);
        if (spare.empty()) return FecJob();
        FecJob j = std::move(spare.back());
        spare.pop_back();
        return j;
    }
    void fecRun(FecJob&& j) {
        if (j.seq != fecSeqIn) {   // the queue overflowed: symbols are missing
            fecDrops += j.seq - fecSeqIn;
            if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] DVB-T decoder too slow (stages dvbt.viterbi, dvbt.demap, dvbt.rs): %llu symbols dropped\n", (unsigned long long)(j.seq - fecSeqIn));
            fec.reset();
        }
        fecSeqIn = j.seq + 1;
        fec.configure(j.prm);
        if (j.lp != fec.lowPriority()) fec.setLowPriority(j.lp);
        fec.setComputeMode(computeMode.load(std::memory_order_relaxed));
        fec.pushSymbol(j.eq.data(), j.n0.data(), j.symIdx, j.frame);
        streamSecs += j.secs;
        fec.takePackets(pktBuf);
        if (!pktBuf.empty()) {
            packetsOut += pktBuf.size() / 188;
            detect = 3;
            if (cb) cb(pktBuf.data(), pktBuf.size() / 188, streamSecs);
            streamSecs = 0;
            pktBuf.clear();
        } else if (detect.load() < 2) detect = 2;
        std::lock_guard<std::mutex> lk(fecMu);
        fecSnap = fec.stats();
        if (spare.size() < 16) spare.push_back(std::move(j));
    }
    // drops what is queued, waits for the decoder to be idle, then resets it (producer)
    void fecReset() {
        if (fecPipe) fecPipe->reset();
        fec.reset();
        fecSeqIn = fecSeqOut;
        streamSecs = 0; packetsOut = 0; pktBuf.clear();
        std::lock_guard<std::mutex> lk(fecMu);
        fecSnap = fec.stats();
    }
    bool fecBlocking = false;
    void makeFecPipe(bool threaded, bool blocking) {
        fecPipe.reset();
        fecBlocking = blocking;
        fecPipe = std::make_unique<StagePipeline<FecJob>>("onair-dvbt-fec", [this](FecJob&& j) { fecRun(std::move(j)); }, 192,
                                                          blocking ? QueuePolicy::Block : QueuePolicy::DropOldest, threaded);
    }
    std::unique_ptr<StagePipeline<FecJob>> fecPipe;   // last: destroyed first, so no job runs on a half-destroyed receiver

    // ------------------------------------------------------------------ telemetry
    void publish() {
        DECT2_STAGE("dvbt.telemetry");
        RxTelemetry t;
        t.standard = 1;
        t.rateOk = rateOk;
        t.decimating = decimate;
        t.inputRate = inRate; t.nativeRate = fn;
        t.state = state == 0 ? 0 : tpsOk ? 2 : 1;
        t.fftN = N; t.guard = G; t.giIdx = gi; t.carriers = K;
        t.cfoHz = (epsFrac + intShift) * fn / std::max(1, N) + mixer.hz;
        t.symbolsPerFrame = 68;
        t.frameMs = N ? 68.0 * (N + G) / fn * 1e3 : 0;
        t.symbols = symbols;
        t.dataValid = tpsOk && gridFilled >= 4;
        t.dataSnrDb = (float)snrDb;
        t.cpSnrDb = (float)snrDb;
        const bool fresh = showSeq != pubShowSeq;
        if (fresh) {
            t.eqData = eqShow;
            t.rawCells = rawShow;
            t.eqCells = pilotShow;
            t.p1Const = tpsShow;
            t.chMagDb = chMag; t.chPhase = chPh;
            t.irDb = irDb;
        }
        t.chValid = !chMag.empty();
        t.chDecim = chDecimV; t.chCarriers = K;
        t.irTauMin = irTauMin;
        t.secSinceP1 = secSinceTps;
        t.l1preOk = tpsOk; t.l1postOk = tpsOk;
        t.dvbt.tpsOk = tpsOk; t.dvbt.mode = mode; t.dvbt.guard = gi;
        if (tpsOk) { t.dvbt.mod = prm.mod; t.dvbt.hier = prm.hier; t.dvbt.crHp = prm.crHp; t.dvbt.crLp = prm.crLp; t.dvbt.cellId = prm.cellId; t.dvbt.frameIdx = frameIdx;
                     t.dvbt.indepth = prm.indepth; t.dvbt.dvbh = prm.dvbh; t.dvbt.timeSlicing = prm.timeSlicing; t.dvbt.mpeFec = prm.mpeFec; }
        FecStats fs;
        { std::lock_guard<std::mutex> lk(fecMu); fs = fecSnap; }
        t.dvbt.fecSync = fs.syncLocked; t.dvbt.packets = fs.packets; t.dvbt.rsClean = fs.rsClean; t.dvbt.rsCorrected = fs.rsCorrected; t.dvbt.rsFailed = fs.rsFailed;
        t.dvbt.viterbiMargin = fs.viterbiMargin; t.dvbt.punctPhase = fs.punctPhase; t.dvbt.secSinceTps = secSinceTps;
        t.dvbt.symbolIdx = tpsOk ? (int)((absSym - frameStartAbs) % 68) : -1;
        t.dvbt.fecDropped = fecDrops.load();
        t.dvbt.viterbiOnGpu = fs.viterbiOnGpu;
        t.plpOnGpu = fs.viterbiOnGpu;   // (the field the T2 status shows for its LDPC: "which device decodes")
        t.gpuAvailable = GpuViterbi::instance().available(); t.computeMode = computeMode.load();
        t.blocksOk = fs.rsClean + fs.rsCorrected; t.blocksBad = fs.rsFailed;
        t.plpValid = tpsOk; t.plpFrames = fs.packets;
        t.plpMerDb = snrDb;
        std::lock_guard<std::mutex> lk(mu);
        if (!fresh) {   // the plots did not change since the last publish: keep the ones in the telemetry (moved, not copied)
            t.eqData = std::move(tel.eqData); t.rawCells = std::move(tel.rawCells); t.eqCells = std::move(tel.eqCells); t.p1Const = std::move(tel.p1Const);
            t.chMagDb = std::move(tel.chMagDb); t.chPhase = std::move(tel.chPhase); t.irDb = std::move(tel.irDb);
        } else { pubShowSeq = showSeq; }
        t.seq = ++seq;
        tel = std::move(t);
    }
    void locate(const cf32* x, size_t n) {
        // A channel recorded beside the centre (gqrx, SDR#) or a radio tuned far off: until the TPS is found, the spectrum says where the channel
        // is; when that is further from the current guess than the carrier search covers, mix it to the centre and start the acquisition again.
        if (!tpsOk) {
            double hz; bool found;
            if (locator.feed(x, n, hz, found) && found && std::fabs(hz - mixer.hz) > recentreHz) {
                if (getenv("DECT2_DEBUG")) fprintf(stderr, "  [dbg] channel found %.1f kHz from the centre\n", hz / 1e3);
                restartAt(hz);
            }
        }
    }
    // Input samples through the receiver, until it goes to rest: returns how many were used. The search takes one step per call and drops what it
    // has gone over: long blocks are cut up for it. fresh: the channel locator has not had them yet
    size_t work(cf32* x, size_t n, bool fresh) {
        const size_t part = std::max<size_t>(4096, (size_t)(32768 * inRate / fn));
        size_t done = 0;
        while (done < n && !resting) {
            const size_t k = state == 0 ? std::min(n - done, part) : n - done;
            if (fresh) locate(x + done, k);
            run(x + done, k);
            done += k;
            restCheck((int64_t)((double)k * fn / inRate));
        }
        return done;
    }
    void run(cf32* x, size_t n) {
        mixer.apply(x, n);
        if (mirror) for (size_t q = 0; q < n; q++) x[q] = std::conj(x[q]);
        {
            DECT2_STAGE("dvbt.resample");
            stage.clear();
            if (decimate && clk.merged) clk.rs.process(x, n, stage);   // resampling and clock correction in one filter
            else if (decimate) resampler.process(x, n, stage);
            else stage.assign(x, x + n);
            clk.process(stage);
            buf.insert(buf.end(), stage.begin(), stage.end());
        }
        // work through the buffer
        for (int guard = 0; guard < 100000; guard++) {
            if (state == 0) {
                const size_t need = (size_t)(6.0 * (8192 + 2048) + 8192 + 2048);
                if (buf.size() < need) break;
                // acquisition every ~2 symbols of the longest mode; keep a sliding window
                if (!acquire()) {
                    // After two seconds without a cyclic prefix (no signal, an empty channel) the search looks at every sample once instead
                    // of twice: the windows still overlap by an eighth (a symbol of the longest mode), the CPU of the search halves.
                    const bool slow = searchSamples > (uint64_t)(2 * fn);
                    const size_t drop = buf.size() - (slow ? need / 8 : need / 2);
                    searchSamples += drop;
                    buf.erase(buf.begin(), buf.begin() + drop);
                    base += (int64_t)drop;
                    break;
                }
            } else {
                searchSamples = 0;
                if (!step()) break;
                // free what is no longer needed
                const int64_t keep = (int64_t)std::llround(symStart) - 2 * (N + G) - 64;
                if (keep - base > (int64_t)(1 << 20)) {
                    const size_t drop = (size_t)(keep - base);
                    buf.erase(buf.begin(), buf.begin() + drop);
                    base += (int64_t)drop;
                }
            }
        }
    }
};

DvbtReceiver::DvbtReceiver() : p_(new Impl) { p_->makeFecPipe(false, false); }
DvbtReceiver::~DvbtReceiver() = default;

void DvbtReceiver::configure(double inputRateHz, double bandwidthMhz) {
    Impl& I = *p_;
    I.reset();
    { std::lock_guard<std::mutex> lk(I.mu); I.tel = RxTelemetry(); }   // nothing to report until new samples come: the last report is the old channel's (the numbers go on)
    I.inRate = inputRateHz; I.bwMhz = bandwidthMhz;
    I.fn = nativeRateHz(bandwidthMhz);
    I.mixer.set(0, inputRateHz);
    I.locator.configure(inputRateHz, carriersK(dvbt::k8K) * I.fn / 8192.0);
    I.locator.setPreferCentre(true);
    // #955: 40 kHz is nothing at 5 - 8 MHz, but a third of a 125 kHz channel: an offset that large cuts the channel's edge off in the resampler.
    // Below 2 MHz the threshold is 2 % of the native rate, never less than three of the locator's bins (it jitters by about one).
    I.recentreHz = std::min(40e3, std::max(3.0 * inputRateHz / 1024.0, 0.02 * I.fn));
    I.rateOk = I.resampler.configure(inputRateHz, I.fn, nullptr, carriersK(dvbt::k8K) * I.fn / 8192.0) &&   // the signal fills K carriers: only what folds into them has to be stopped (a kernel half as long at 10 Msps)
                  inputRateHz >= 7.9e6 * (bandwidthMhz / 8.0);
    I.decimate = I.rateOk && !I.resampler.passthrough();
    I.clk.merged = false;
    if (I.decimate) { I.clk.setMerged(inputRateHz, I.fn); I.clk.reset(); }
    I.restConfigure();
}

void DvbtReceiver::setLowPriority(bool lp) { p_->lpReq = lp; }
void DvbtReceiver::setComputeMode(int m) { p_->computeMode = m; }   // applied with the next symbol, on the thread that decodes

void DvbtReceiver::setPipelined(bool on, bool blocking) {
    Impl& I = *p_;
    if (I.fecPipe->threaded() == (on && threadingEnabled()) && I.fecBlocking == blocking) return;
    I.fecPipe->flush();
    I.makeFecPipe(on, blocking);
}

void DvbtReceiver::flush() { p_->lookAtRest(); p_->fecPipe->flush(); p_->publish(); }   // (the telemetry then has the decoder's final counts)

void DvbtReceiver::reset() { Impl& I = *p_; const double r = I.inRate, b = I.bwMhz; configure(r, b); }

void DvbtReceiver::setPacketCallback(std::function<void(const uint8_t*, size_t, double)> cb) { p_->cb = std::move(cb); }
int DvbtReceiver::detectLevel() const { return p_->detect.load(); }

void DvbtReceiver::feed(const cf32* x, size_t n) {
    Impl& I = *p_;
    if (!I.rateOk || !n) return;
    DECT2_STAGE_VAR(inp, "dvbt.input");
    // DC removal (the radio's centre spike, a HackRF's is several times a carrier): the mean of the block moves a slow estimate. Left in,
    // it lands on the centre carrier, which is a continual pilot: that pilot's error then poisons the common phase, the noise estimate
    // and, through the pilot grid, the channel estimate of every carrier, and nothing decodes. The time constant is long (50 ms) so that
    // the centre pilot itself, which turns at the carrier offset, is not taken out with it unless that offset is within a few hertz (findLost()).
    {
        float sr4[4] = {0, 0, 0, 0}, si4[4] = {0, 0, 0, 0};
        size_t k = 0;
        for (; k + 4 <= n; k += 4) for (size_t l = 0; l < 4; l++) { sr4[l] += x[k + l].real(); si4[l] += x[k + l].imag(); }
        for (; k < n; k++) { sr4[0] += x[k].real(); si4[0] += x[k].imag(); }
        float sr = (sr4[0] + sr4[1]) + (sr4[2] + sr4[3]), si = (si4[0] + si4[1]) + (si4[2] + si4[3]);
        if (!std::isfinite(sr) || !std::isfinite(si)) {
            // NaN or infinite samples (a broken file or driver): one of them would stick in the DC estimate and the filters for good
            I.dcOut.assign(x, x + n);
            sr = si = 0;
            for (auto& v : I.dcOut) { if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) v = cf32(0, 0); sr += v.real(); si += v.imag(); }
            x = I.dcOut.data();
        }
        const float w = (float)std::min(1.0, (double)n / (Impl::kDcTau * I.inRate));
        I.dc += (cf32(sr, si) / (float)n - I.dc) * w;
        I.dcOut.resize(n);
        const float dr = I.dc.real(), di = I.dc.imag();
        for (size_t q = 0; q < n; q++) I.dcOut[q] = cf32(x[q].real() - dr, x[q].imag() - di);
        x = I.dcOut.data();
    }
    inp.stop();
    I.take(I.dcOut.data(), n);
    I.publish();
}

bool DvbtReceiver::telemetry(RxTelemetry& out, uint64_t lastSeq) {
    Impl& I = *p_;
    std::lock_guard<std::mutex> lk(I.mu);
    if (I.tel.seq <= lastSeq) return false;
    out = I.tel;
    return true;
}

} // namespace dect2
