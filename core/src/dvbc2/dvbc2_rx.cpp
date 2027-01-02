// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-C2 receiver (EN 302 769). See dvbc2_rx.h for the chain. Simulated signals only.
#include "dect2/dvbc2/dvbc2_rx.h"
#include "dect2/t2/t2interleave.h"
#include "dect2/t2/t2ofdm.h"
#include "dect2/tv/bbunpack.h"
#include "dect2/dvbs/dvbs_ip.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/resampler.h"
#include "dect2/dsp/clock_correct.h"
#include "dect2/dsp/spin.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/stage_prof.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <thread>
#include <utility>

namespace dect2 {

using namespace dvbc2;

namespace {
inline int64_t floorDiv(int64_t a, int64_t b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }
inline int64_t floorMod(int64_t a, int64_t b) { return a - floorDiv(a, b) * b; }
constexpr int kLookSymbols = 16;           // symbol periods the guard interval correlation of a look is folded over (its window is one more)
constexpr int kEndSymbols = 8;             // the same at the end of a recording, where the signal may be too short for two such looks
constexpr int kLookEvery = 64;             // symbol periods between the looks while there is no signal
constexpr float kLookLevel = 0.4f;         // correlation peak that counts as a signal (1 = no noise; the lowest one that decodes gives 0.9)
constexpr float kLookContrast = 6.f;       // ... and how far it stands above the rms of the other positions (a clean guard interval: 20 and more)
constexpr float kGuardSymbol = 0.35f;      // one symbol's guard correlation below which it is noise and not worth an FFT
constexpr float kGuardKeep = 1.f / 48;     // averaging of the guard interval's phasor while locked
constexpr float kGuardLost = 0.25f;        // its mean length (1 with a signal, about 0.1 on noise) below which the signal is gone: some 64 symbols
constexpr double kFollow = 1.0 / 8;        // the carrier while the preamble is awaited: the part of a symbol's error that goes into the offset ...
constexpr double kFollowRate = 1.0 / 128;  // ... and into its drift per symbol
constexpr float kPilotComb = 1.2f;         // preamble pilots against the other carriers (16/9 with GI 1/64, 36/25 with 1/128)
constexpr size_t kBlock = 8192;            // input samples per front end run, on a fixed raster of the stream
constexpr size_t kHistory = 2 * (kFft + 64);   // samples kept behind the current symbol
constexpr float kMaxIn = 1e6f;             // a component beyond this (or not a number) is not a signal: the sample counts as zero
constexpr float kPilotPhaseRatio = 3.0f;   // below: a preamble (no boosted pilots), above: a data symbol
constexpr float kKBaseThreshold = 0.35f;   // differential pilot correlation that confirms the absolute carrier index
constexpr int kKBaseSearch = 64;           // carriers either side of the nominal index
constexpr float kHeaderOk = 22.f;          // of 32
constexpr size_t kMaxQueue = 64;           // input chunks waiting for the worker before dropping
} // namespace

std::string dvbc2Summary(const Dvbc2Telemetry& t) {
    char b[256];
    const Dvbc2PlpRow* row = nullptr;
    for (const auto& r : t.plps) if (r.sliceId == t.selectedSlice && r.plpId == t.selectedPlp) row = &r;
    snprintf(b, sizeof b, "DVB-C2 GI 1/%s %s %s  Es/N0 %.1f dB  CFO %+.0f Hz  clock %+.1f ppm  blocks ok %llu bad %llu  packets %llu%s",
             t.guardInterval == 1 ? "64" : t.guardInterval == 0 ? "128" : "?", row ? modName(row->mod) : "", row ? codName(row->fecType, row->cod) : "",
             t.snrDb, t.cfoHz, t.clockPpm, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad, (unsigned long long)t.packets, t.l1Ok ? "  L1 ok" : "");
    return b;
}

namespace {
// What one look at the input found
struct Look {
    bool found = false;
    uint64_t at = 0;              // where its window starts in the input
    int symbols = kLookSymbols;   // the symbol periods it was folded over
    int gi = 1, m = 0;            // the guard interval and where a symbol starts (samples at 64/7 Msample/s after the window's start)
    float level = 0;              // correlation, 1 = no noise
    cf32 dir{1, 0};               // its phase: the carrier offset's fraction of a carrier
    cf32 early{1, 0}, late{1, 0}; // the same over the first and over the last half of the symbols: how the carrier drifts (when found)
};

// The equalised cells of the slice in the order they were sent, with their noise variances
class CellQueue {
public:
    size_t size() const { return z_.size() - head_; }
    const cf32* cells() const { return z_.data() + head_; }     // valid until the next put()
    const float* n0() const { return n0_.data() + head_; }
    void clear() { z_.clear(); n0_.clear(); head_ = 0; }
    void drop(size_t n) { head_ += std::min(n, size()); }
    // room for n more cells
    std::pair<cf32*, float*> put(size_t n) {
        if (head_ > z_.size() / 2) {
            z_.erase(z_.begin(), z_.begin() + (ptrdiff_t)head_); n0_.erase(n0_.begin(), n0_.begin() + (ptrdiff_t)head_);
            head_ = 0;
        }
        const size_t at = z_.size();
        z_.resize(at + n); n0_.resize(at + n);
        return {z_.data() + at, n0_.data() + at};
    }
private:
    std::vector<cf32> z_;
    std::vector<float> n0_;
    size_t head_ = 0;
};

// Which carriers of a data symbol are what. The scattered pilots and reserved tones repeat every kDy symbols.
struct SymbolTables {
    // what they were made for
    int64_t kBase = 0;
    SliceCells geom;
    int depth = 0;
    bool slice = false;
    std::vector<int> pilots[kDy];
    std::vector<int> cells[kDy];         // the bins of the slice's data cells, frequency de-interleaved
    std::vector<uint32_t> order[kDy];    // time de-interleaver of a block that starts at this symbol: places in its rows laid end to end

    bool madeFor(int64_t kb, const SliceCells& g, int d, bool sl) const {
        return depth && kb == kBase && d == depth && sl == slice && g.kMin == geom.kMin && g.kMax == geom.kMax && g.gi == geom.gi && g.notches == geom.notches &&
               g.sysKMin == geom.sysKMin && g.sysKMax == geom.sysKMax && g.reservedTones == geom.reservedTones;
    }
    void make(int64_t kb, const SliceCells& g, int d, bool sl) {
        kBase = kb; geom = g; depth = d; slice = sl;
        std::vector<int64_t> carriers;
        std::vector<std::pair<int, int>> written;
        if (slice) tiWriteOrder(depth, geom.width(), written);
        for (int ld = 0; ld < kDy; ld++) {
            pilots[ld].clear(); cells[ld].clear(); order[ld].clear();
            for (int b = 0; b < kFft; b++) {
                const int64_t k = kBase + b;
                if (k >= geom.sysKMin && k <= geom.sysKMax && floorMod(k, 6) == 0 && geom.isPilot(k, ld) && !geom.isNotch(k)) pilots[ld].push_back(b);
            }
            if (!slice) continue;
            geom.dataCarriers(ld, carriers);
            const auto& Hs = freqInterleaverSeqRef(2, (int)carriers.size(), (ld & 1) != 0);
            cells[ld].resize(carriers.size());
            for (size_t q = 0; q < carriers.size(); q++) cells[ld][(size_t)Hs[q]] = (int)(carriers[q] - kBase);
        }
        if (!slice) return;
        const size_t width = (size_t)geom.width();
        std::vector<int64_t> place((size_t)depth * width);
        for (int ld = 0; ld < kDy; ld++) {   // (a block of four symbols or more starts at a multiple of four)
            if (ld % depth) continue;
            int64_t n = 0;
            for (int r = 0; r < depth; r++) for (size_t c = 0; c < width; c++) place[(size_t)r * width + c] = geom.isData(geom.kMin + (int64_t)c, ld + r) ? n++ : -1;
            order[ld].reserve((size_t)n);
            for (const auto& rc : written) { const int64_t at = place[(size_t)rc.first * width + (size_t)rc.second]; if (at >= 0) order[ld].push_back((uint32_t)at); }
        }
    }
};

// Everything a reception leaves behind. A reset, another frequency or another rate assigns a new one, so nothing of the old one stays.
struct Reception {
    // ---- front end (64/7 Msample/s)
    double clockInt = 0;          // ppm being corrected
    double clockPpm = 0;          // the residual drift seen per symbol (display: clockInt + clockPpm)
    double cfoHz = 0, ncoPhase = 0;
    double slopeAcc = 0;          // the timing offset of the FFT window as a phase slope (rad per carrier), removed from every symbol
    double frontPpm = 0;          // the clock error the front end is taking out of the current block
    // the input is kept as it came until the front end has taken it; while there is no signal it goes back to the last look
    std::vector<cf32> raw;
    size_t rawHead = 0;           // raw[rawHead] is the next sample of the stream to be used ...
    uint64_t rawPos = 0;          // ... and this its position
    uint64_t lookAt = 0;          // where the next look starts
    std::vector<cf32> buf;        // samples waiting for symbol processing
    size_t bufPos = 0;
    uint64_t consumed = 0;        // samples taken out of buf since the start (for the time stamps)

    // ---- sync state
    enum State { Search, Timing, Preamble, Data };
    State state = Search;
    int gi = 1, gs = 64, ns = 4160, dxv = 12;
    int64_t kBase = 0;            // absolute carrier index of bin 0 of the window
    bool haveKBase = false;
    bool prevPreambleLike = false;
    int symIndex = 0;             // within the frame: 0 .. P-1 preamble, then P .. P+447
    int preambleSyms = 1, fecBlocks = 1, cellsPerBlock = 0, ksig = 0, l1Width = 0;
    PreambleHeader hdr;
    bool haveHdr = false;
    L1Part2 l1;
    bool l1Ok = false;
    std::vector<std::vector<cf32>> l1Rows;
    std::vector<std::vector<float>> l1N0;
    int preambleMiss = 0;
    // the guard interval while locked
    Look firstLook;               // a look that found one and waits for a second to agree
    bool havePending = false;
    int guardHold = 0;            // symbols from before the look that found the signal: they may be noise
    double driftHz = 0;           // the carrier's drift per symbol while the preamble is awaited: from the looks ...
    int holdDrift = 0;            // ... for this many symbols, up to the middle of the look, and from the guard intervals after it
    cf32 guardNow{0, 0};          // the phasor of the last guard interval, zero when it was noise
    cf32 guardMean{1, 0};         // mean turn of the phasor of the guard interval's correlation from one symbol to the next: what the carrier drifts
    cf32 guardLast{0, 0};         // the phasor of the symbol before
    std::vector<cf32> guardProf;  // while the preamble is awaited: the correlation around the expected guard interval, summed over some symbols
    float guardProfE = 0; int guardProfN = 0;
    double clockAtL1 = 0;         // the clock error when the last preamble decoded
    // window tables (valid with haveKBase)
    std::vector<uint8_t> wk, pilotBit;
    std::vector<int> qOf;
    // channel
    std::vector<cf32> havg;       // the averaged channel at the D_X grid (and every 6th bin from the preamble)
    std::vector<uint8_t> hvalid;
    bool dataEst = false;         // the data symbols' pilots have given a noise estimate (sigma2) since the timing was found
    std::vector<cf32> H;
    std::vector<uint8_t> presentMask;   // bins whose nearest pilot carries signal (the window reaches beyond the system and into notches)
    float sigma2 = 1;             // noise variance per bin (FFT units)
    float sigPower = 1;           // mean |H|^2 of the present pilots
    std::vector<cf32> eq;         // the window's bins over the channel, and their noise variances
    std::vector<float> eqN0;
    // the slice being decoded
    bool sliceOk = false;
    int sliceIdx = -1, plpIdx = -1;
    SliceCells geom;
    int tiDepth = 1;
    SymbolTables tables;
    std::vector<cf32> tiCells;    // the rows of the time interleaving block so far, end to end
    std::vector<float> tiN0;
    CellQueue stream;
    uint64_t frameStreamPos = 0;  // cells put into the stream since the frame start (Type 1 alignment)
    bool aligned = false, plpStartValid = false;
    int plpStart = 0;
    bool headerLocked = false;
    int headerFails = 0;
    Fec curFec;
    int curBlocks = 0, curCells = 0;
    bool curWanted = false;
    int curPlpId = 0;
    int decodeFails = 0;
    BbUnpacker unpack;
    double pendingSecs = 0;
    // telemetry
    uint64_t packets = 0, blocksOk = 0, blocksBad = 0, frames = 0, l1Good = 0, l1Bad = 0, syncLosses = 0;
    double merSum = 0; uint64_t merN = 0;
    double preBerSum = 0; uint64_t preBerN = 0;
    std::vector<cf32> cellPic;
    int lastHeaderMetric = 0;
    std::string stage = "waiting for samples";
    double lastPacketTime = -1, now = 0;
    uint64_t packetsAtMark = 0; double timeAtMark = 0, netMbps = 0;
    std::vector<float> psd; double psdSpan = 0; size_t psdCount = 0; std::vector<cf32> psdBuf;
    std::map<std::pair<int, int>, Dvbc2PlpRow> rows;

    // GSE PLPs (payload type 2, BB header TS/GS = 10): the data fields to IP packets (TS 102 606, the DVB-S2 GSE decoder)
    std::unique_ptr<dvbsip::GseIp> gse;
    uint64_t ipPackets = 0, gseFields = 0;
};
} // namespace

struct Dvbc2Receiver::Impl : Reception {
    // ---- configuration and threading
    double inRate = 0;
    bool ok = false;                               // a rate that can be received; written under mu, with no worker running
    double centerHz = 0, sigOffset = 0;            // in use by the worker
    double wantCenter = 0, wantOffset = 0;         // set from outside (under mu); a change restarts the reception
    std::function<void(const std::string&)> logCb;
    std::function<void(const uint8_t*, size_t, double)> pktCb;
    std::function<void(const uint8_t*, size_t)> ipCb;
    std::atomic<bool> blocking{false};
    std::thread th;
    std::mutex mu;
    std::condition_variable cv, idleCv;
    std::deque<std::vector<cf32>> queue;
    std::atomic<bool> stop{false};
    std::atomic<bool> closed{false};               // configure() is at work: feed() and flush() return without taking mu, which it and the worker need
    bool doReset = false, ending = false;          // under mu
    // flush(), under mu: every call takes a number and is answered when the blocks queued before it have been worked on. Blocks go in on other
    // threads all the time: the queue need never be empty.
    uint64_t queued = 0;                           // blocks put into the queue since the start
    uint64_t asked = 0, askedTo = 0, answered = 0; // the last call's number, the blocks it waits for, the last call answered
    uint64_t setup = 0;                            // under mu: counts the calls of configure(); who waits for the worker gives up when it moves on
    std::atomic<uint64_t> dropped{0};
    int selSlice = -1, selPlp = -1;
    std::atomic<int> wantSlice{-1}, wantPlp{-1};

    // ---- front end (64/7 Msample/s)
    RationalResampler rr, lookRr;
    bool useRr = false;
    // The sample clock error is taken out at the input rate, before the resampler to 64/7 Msample/s, where the signal is narrow enough for the
    // 24-tap corrector (it is flat to 0.43 of the rate; at the native rate the signal reaches 0.42 of it, so there the error is only followed
    // as a timing drift, which leaves the inter-carrier interference of the clock error: about 26 dB at 25 ppm).
    ClockCorrector clock;
    bool useClock = false;
    uint64_t mixStep = 0;                          // the signal offset per input sample, in turns of 2^64
    std::array<cf32, 64> mixTable;
    std::vector<cf32> mixed, corrected, lookIn, lookOut;
    std::vector<float> cr, ci, ce;
    Fft fft{kFft};
    GridInterpolator interp;
    std::vector<uint8_t> pktBatch;
    std::mutex telMu;
    Dvbc2Telemetry tel;
    uint64_t seq = 0;                              // goes on through a reset: the interface asks for "newer than"

    void log(const std::string& s) { if (logCb) logCb(s); }

    // ---------------------------------------------------------------- threading
    void start() {
        { std::lock_guard<std::mutex> lk(mu); stop = false; }
        th = std::thread([this] { loop(); });
    }
    void join() {
        if (!th.joinable()) return;
        { std::lock_guard<std::mutex> lk(mu); stop = true; }
        cv.notify_all();
        idleCv.notify_all();
        th.join();
    }
    void loop() {
        for (;;) {
            std::vector<cf32> chunk;
            bool fresh, all = false, end = false;
            uint64_t call = 0;
            {
                std::unique_lock<std::mutex> lk(mu);
                cv.wait(lk, [&] { return stop || doReset || answered != asked || !queue.empty(); });
                if (stop) return;
                fresh = std::exchange(doReset, false);
                if (fresh) { centerHz = wantCenter; sigOffset = wantOffset; }
                if (!queue.empty()) { chunk = std::move(queue.front()); queue.pop_front(); }
                if (answered != asked && queued - queue.size() >= askedTo) { all = true; call = asked; end = std::exchange(ending, false); }
            }
            if (fresh) resetState();
            take(chunk);
            pump(all, end);
            publish();
            {
                std::lock_guard<std::mutex> lk(mu);
                if (all) answered = call;
            }
            idleCv.notify_all();
        }
    }
    // under mu: what is still waiting belongs to the old reception
    void restart() { queue.clear(); doReset = true; ending = false; }
    void change(double& want, double hz) {
        if (!std::isfinite(hz)) return;
        {
            std::lock_guard<std::mutex> lk(mu);
            if (want == hz) return;
            want = hz;
            restart();
        }
        cv.notify_one();
    }

    // ---------------------------------------------------------------- configuration
    void configure(double rate) {
        closed = true;
        join();
        {   // the worker is not running; until the new rate is in place feed() and flush() from other threads return at once
            std::lock_guard<std::mutex> lk(mu);
            ok = false;
            queue.clear(); doReset = ending = false; answered = asked;
            centerHz = wantCenter; sigOffset = wantOffset;
            setup++;
        }
        idleCv.notify_all();
        inRate = rate;
        bool good = std::isfinite(rate) && rate >= 8e6 - 1;
        useRr = good && std::fabs(rate - kSampleRate) > 1.0;
        if (useRr) { double err = 0; if (!rr.configure(rate, kSampleRate, &err, 7.8e6)) good = false; else lookRr = rr; }
        useClock = good && rate >= 1.07 * kSampleRate;
        { std::lock_guard<std::mutex> lk(mu); ok = good; }
        resetState();
        if (good) start();
        closed = false;
    }
    // the state of a new receiver with the present settings
    void resetState() {
        static_cast<Reception&>(*this) = Reception();
        rr.reset();
        clock.prime(nullptr, 0);
        pktBatch.clear();
        dropped = 0;
        havg.assign(kFft, cf32(0, 0)); hvalid.assign(kFft, 0); H.assign(kFft, cf32(0, 0)); presentMask.assign(kFft, 0);
        unpack.setSink([this](const uint8_t* p) { pktBatch.insert(pktBatch.end(), p, p + 188); });
        stage = ok ? "searching for a signal" : "the input rate is too low (8 Msample/s needed)";
        double f = ok ? sigOffset / inRate : 0;
        f -= std::floor(f);
        mixStep = f < 1 ? (uint64_t)std::ldexp(f, 64) : 0;
        for (size_t i = 0; i < mixTable.size(); i++) mixTable[i] = turn(mixStep * i);
        std::lock_guard<std::mutex> lk(telMu);
        tel = Dvbc2Telemetry();
        tel.seq = seq;
    }

    // ---------------------------------------------------------------- front end
    static cf32 turn(uint64_t phase) { const double a = -2 * math::kPi * std::ldexp((double)phase, -64); return cf32((float)std::cos(a), (float)std::sin(a)); }
    // the signal offset out of n samples from stream position `at` on: the phase depends on the position only
    void mix(const cf32* in, size_t n, uint64_t at, std::vector<cf32>& out) const {
        out.resize(n);
        for (size_t i = 0; i < n;) {
            const size_t k0 = (size_t)((at + i) % mixTable.size()), m = std::min(n - i, mixTable.size() - k0);
            const cf32 w = turn(mixStep * (at + i - k0));
            for (size_t j = 0; j < m; j++) {
                const cf32 t = mixTable[k0 + j], x = in[i + j];
                const float c = t.real() * w.real() - t.imag() * w.imag(), s = t.real() * w.imag() + t.imag() * w.real();
                out[i + j] = cf32(x.real() * c - x.imag() * s, x.real() * s + x.imag() * c);
            }
            i += m;
        }
    }
    double ratio() const { return useRr ? (double)rr.M() / rr.L() : 1.0; }   // input samples per sample at 64/7 Msample/s
    void take(const std::vector<cf32>& in) {
        DECT2_STAGE("dvbc2.take");
        const size_t old = raw.size();
        raw.resize(old + in.size());
        const float* x = reinterpret_cast<const float*>(in.data());
        float* y = reinterpret_cast<float*>(raw.data() + old);
        for (size_t i = 0; i < in.size(); i++) {
            const float a = x[2 * i], b = x[2 * i + 1];
            const bool good = std::fabs(a) <= kMaxIn && std::fabs(b) <= kMaxIn;
            y[2 * i] = good ? a : 0.f; y[2 * i + 1] = good ? b : 0.f;
        }
        // spectrum picture of the input
        if (const size_t n = std::min(in.size(), 1024 - std::min<size_t>(1024, psdBuf.size()))) {
            const cf32* s = raw.data() + old;
            if (mixStep) { mix(s, n, rawPos + (old - rawHead), mixed); s = mixed.data(); }
            psdBuf.insert(psdBuf.end(), s, s + n);
        }
    }
    // everything that can be done with the input so far; all: also the last block, which is not complete; end: no more input will come
    void pump(bool all, bool end) {
        for (;;) {
            if (state == Search) { if (!search() && !(end && searchEnd())) break; continue; }
            const size_t have = raw.size() - rawHead, left = kBlock - (size_t)(rawPos % kBlock);
            if (have == 0 || (have < left && !all)) break;
            const size_t n = std::min(have, left);
            if (left == kBlock) frontPpm = clockInt;
            frontEnd(raw.data() + rawHead, n);
            rawHead += n; rawPos += n;
            process();
        }
        if (rawHead > raw.size() / 2) { raw.erase(raw.begin(), raw.begin() + (ptrdiff_t)rawHead); rawHead = 0; }
    }
    void frontEnd(const cf32* src, size_t n) {
        DECT2_STAGE("dvbc2.front");
        if (mixStep) { mix(src, n, rawPos, mixed); src = mixed.data(); }
        if (useClock) { corrected.clear(); clock.setPpm(frontPpm); clock.process(src, n, corrected); src = corrected.data(); n = corrected.size(); }
        // (no time-domain clock correction: the sample clock error is followed as a timing drift, a phase slope per symbol and a whole
        // sample of window shift when it adds up to one; the 24-tap corrector is not flat enough at 0.42 of the native rate)
        if (useRr) rr.process(src, n, buf);
        else buf.insert(buf.end(), src, src + n);
        if (bufPos > kHistory + (size_t)ns * 16) { const size_t d = bufPos - kHistory; buf.erase(buf.begin(), buf.begin() + (ptrdiff_t)d); bufPos = kHistory; }
    }
    void advance(size_t n) { bufPos += n; consumed += n; now = (double)consumed / kSampleRate; }

    // ---------------------------------------------------------------- symbol timing (guard interval correlation)
    // Without a signal the input is only kept. One window of 17 symbols in every 64 is resampled and correlated; what a look finds has to be
    // there in a second window with the same timing and phase, and then the reception starts at the look before, so a preamble sent in between
    // is not lost.
    size_t lookWindow(int symbols = kLookSymbols) const { return (size_t)std::ceil((double)((symbols + 1) * (kFft + 64)) * ratio()); }
    Look look(uint64_t at, int symbols = kLookSymbols) {
        DECT2_STAGE("dvbc2.look");
        Look r;
        r.at = at; r.symbols = symbols;
        const size_t W = lookWindow(symbols);
        const cf32* x = raw.data() + rawHead + (size_t)(at - rawPos);
        if (mixStep) { mix(x, W, at, lookIn); x = lookIn.data(); }
        size_t have = W;
        if (useRr) {
            lookOut.clear();
            lookRr.reset();
            lookRr.process(x, W, lookOut);
            const std::vector<cf32> tail((size_t)(64 * ratio()) + 3 * (size_t)rr.M() + 64, cf32(0, 0));   // brings out what the filter still holds
            lookRr.process(tail.data(), tail.size(), lookOut);
            x = lookOut.data(); have = lookOut.size();
        }
        const size_t len = (size_t)symbols * (kFft + 64) + 64;
        if (have < len + kFft) return r;
        cr.resize(len); ci.resize(len); ce.resize(len);
        const float* a = reinterpret_cast<const float*>(x);
        const float* b = a + 2 * kFft;
        for (size_t n = 0; n < len; n++) {
            const float ar = a[2 * n], ai = a[2 * n + 1], br = b[2 * n], bi = b[2 * n + 1];
            cr[n] = ar * br + ai * bi; ci[n] = ai * br - ar * bi;
            ce[n] = 0.5f * (ar * ar + ai * ai + br * br + bi * bi);
        }
        float best = 0;
        std::vector<float> fr, fi, fe, lv;
        for (int g = 0; g < 2; g++) {
            const int G = guardSamples(g), Ns = kFft + G;
            fr.assign((size_t)(Ns + G), 0.f); fi.assign((size_t)(Ns + G), 0.f); fe.assign((size_t)(Ns + G), 0.f);
            for (int j = 0; j < symbols; j++) {
                const float *pr = &cr[(size_t)(j * Ns)], *pi = &ci[(size_t)(j * Ns)], *pe = &ce[(size_t)(j * Ns)];
                for (int m = 0; m < Ns + G; m++) { fr[(size_t)m] += pr[m]; fi[(size_t)m] += pi[m]; fe[(size_t)m] += pe[m]; }
            }
            // a steady carrier (and noise of a few kHz) correlates at every position alike: the mean over the symbol is taken off, and its
            // power out of the reference
            double mr = 0, mi = 0;
            for (int m = 0; m < Ns; m++) { mr += fr[(size_t)m]; mi += fi[(size_t)m]; }
            mr *= (double)G / Ns; mi *= (double)G / Ns;
            const double flat = std::hypot(mr, mi);
            double sr = 0, si = 0, se = 0, sum = 0;
            for (int m = 0; m < G; m++) { sr += fr[(size_t)m]; si += fi[(size_t)m]; se += fe[(size_t)m]; }
            lv.resize((size_t)Ns);
            int top = 0; double topR = 0, topI = 0;
            for (int m = 0; m < Ns; m++) {
                const double dr = sr - mr, di = si - mi, e = std::max(se - flat, 0.02 * se);
                lv[(size_t)m] = e > 0 ? (float)((dr * dr + di * di) / (e * e)) : 0.f;
                sum += lv[(size_t)m];
                if (m == 0 || lv[(size_t)m] > lv[(size_t)top]) { top = m; topR = dr; topI = di; }
                sr += fr[(size_t)(m + G)] - fr[(size_t)m]; si += fi[(size_t)(m + G)] - fi[(size_t)m]; se += fe[(size_t)(m + G)] - fe[(size_t)m];
            }
            for (int d = -2 * G; d <= 2 * G; d++) sum -= lv[(size_t)((top + d + Ns) % Ns)];
            const float level = lv[(size_t)top], rest = (float)std::max(sum / (Ns - 4 * G - 1), 0.0);
            if (level > best) {
                best = level;
                r.found = level > kLookLevel * kLookLevel && level > kLookContrast * kLookContrast * rest;
                r.gi = g; r.m = top; r.level = std::sqrt(level);
                const double h = std::hypot(topR, topI);
                r.dir = h > 0 ? cf32((float)(topR / h), (float)(topI / h)) : cf32(1, 0);
            }
        }
        if (r.found) { r.early = lookPhase(r, 0); r.late = lookPhase(r, symbols / 2); }
        return r;
    }
    // the phase at the peak over half the symbols of the look just made, from symbol `first` on
    cf32 lookPhase(const Look& l, int first) const {
        const int G = guardSamples(l.gi), Ns = symbolSamples(l.gi);
        double pr = 0, pi = 0, mr = 0, mi = 0;
        for (int j = first; j < first + l.symbols / 2; j++) {
            const size_t at = (size_t)(j * Ns);
            for (size_t n = at; n < at + (size_t)Ns; n++) { mr += cr[n]; mi += ci[n]; }
            for (size_t n = at + (size_t)l.m; n < at + (size_t)(l.m + G); n++) { pr += cr[n]; pi += ci[n]; }
        }
        pr -= mr * G / Ns; pi -= mi * G / Ns;
        const double h = std::hypot(pr, pi);
        return h > 0 ? cf32((float)(pr / h), (float)(pi / h)) : cf32(1, 0);
    }
    // Two looks at one signal: the same timing, and the phase that the carrier's drift makes of the earlier one's. The drift is taken from the
    // later look alone, the signal may have begun within the earlier one; when it ends within the later one there is no drift to be had, and
    // the phases of the whole looks are compared as they are. turn: the phase per symbol, measured over both.
    bool sameSignal(const Look& a, const Look& b, double& turn) const {
        if (!a.found || !b.found || a.gi != b.gi) return false;
        const double d = ((double)b.at - (double)a.at) / ratio() + b.m - a.m, half = b.symbols / 2, apart = d / symbolSamples(a.gi);
        if (std::fabs(std::remainder(d, symbolSamples(a.gi))) > guardSamples(a.gi) / 2) return false;
        const double t = std::arg(b.late * std::conj(b.early)) / half;
        const double off = std::remainder(std::arg(b.early * std::conj(a.late)) - t * (apart - half), 2 * math::kPi);
        turn = t + off / apart;
        if (std::cos(off) > 0.8) return true;
        const cf32 step = b.dir * std::conj(a.dir);
        turn = std::arg(step) / apart;
        return step.real() > 0.8f;
    }
    void dropInput(uint64_t to) { rawHead += (size_t)(to - rawPos); rawPos = to; }
    // false: not enough input for the next look
    bool search() {
        const uint64_t end = rawPos + (raw.size() - rawHead);
        const size_t W = lookWindow();
        if (end < lookAt + W) return false;
        const uint64_t most = (uint64_t)(kLookEvery * (kFft + 64) * ratio()) + 2 * W;   // from the last look to the second window after the next
        if (lookAt - rawPos > most) dropInput(lookAt - most);
        const Look l = look(lookAt);
        consumed = (uint64_t)((double)l.at / ratio()); now = (double)consumed / kSampleRate;
        double turn = 0;
        if (havePending && sameSignal(firstLook, l, turn)) { lockOn(l, turn); return true; }
        const bool second = std::exchange(havePending, false);
        if (l.found) {
            if (!second && l.at >= rawPos + W && sameSignal(look(l.at - W), l, turn)) { lockOn(l, turn); return true; }
            if (second) dropInput(firstLook.at);   // they disagree: no signal before the earlier one, but one may have begun in it
            firstLook = l; havePending = true;
            lookAt = l.at + W;
            return true;
        }
        dropInput(l.at);   // this window stays: a signal may have begun in it
        lookAt = l.at + (uint64_t)(kLookEvery * (kFft + 64) * ratio());
        return true;
    }
    // At the end of a recording a signal may have begun after the last look, or the input may end before the second one: short looks from the
    // last sample back to the start of the kept input, until two neighbours agree (a signal of 18 symbols, 8 ms).
    bool searchEnd() {
        const size_t W = lookWindow(kEndSymbols);
        const uint64_t end = rawPos + (raw.size() - rawHead);
        if (end < rawPos + 2 * W) return false;
        Look later = look(end - W, kEndSymbols);
        while (later.at >= rawPos + W) {
            const Look l = look(later.at - W, kEndSymbols);
            double turn = 0;
            if (sameSignal(l, later, turn)) { lockOn(later, turn); return true; }
            later = l;
        }
        return false;
    }
    void lockOn(const Look& l, double turn) {
        gi = l.gi; gs = guardSamples(gi); ns = symbolSamples(gi); dxv = dx(gi);
        // the look's timing carried back to the start of the kept input
        const double s = (double)(l.at - rawPos) / (ratio() * (1 + (useClock ? clockInt * 1e-6 : 0))) + l.m;
        double first = std::fmod(s, ns);
        if (first > ns - gs / 4) first = 0;   // the input starts with a symbol
        guardHold = (int)std::lround((s - first) / ns);
        rr.reset();
        clock.prime(nullptr, 0);
        frontPpm = clockInt;
        buf.clear();
        bufPos = 0; consumed = (uint64_t)((double)rawPos / ratio());
        advance((size_t)std::lround(first));
        const double eps = -std::atan2(l.dir.imag(), l.dir.real()) / (2 * math::kPi);   // carriers
        // that is the offset in the middle of the look; the first preamble may be the first symbol kept
        holdDrift = guardHold + l.symbols / 2;
        driftHz = -turn / (2 * math::kPi) * kCarrierSpacingHz;
        cfoHz = eps * kCarrierSpacingHz - holdDrift * driftHz;
        ncoPhase = 0; slopeAcc = 0;
        dataEst = false;
        guardMean = cf32(1, 0); guardLast = cf32(0, 0);
        guardProfN = 0;
        preambleMiss = 0;
        havePending = false;
        state = Timing;
        prevPreambleLike = false;
        char b[160];
        snprintf(b, sizeof b, "DVB-C2: symbol timing found, guard interval 1/%d, correlation %.2f, carrier offset %+.0f Hz", gi == 1 ? 64 : 128, l.level, eps * kCarrierSpacingHz);
        log(b);
        stage = "looking for the preamble";
    }
    // from the symbol loop: the front end's samples go, the next look starts at the next input sample
    void startSearch() {
        buf.clear(); bufPos = 0;
        lookAt = rawPos;
        havePending = false;
        stage = "searching for a signal";
    }
    // the signal has gone: what the loops made of the noise since then is worth nothing
    void leaveLock() {
        log("DVB-C2: the signal is gone: searching again");
        if (state != Timing) syncLosses++;
        clockInt = clockAtL1; clockPpm = 0;
        stream.clear(); aligned = false; plpStartValid = false; headerLocked = false; headerFails = 0;
        unpack.lost();
        state = Search;
    }

    // ---------------------------------------------------------------- the guard interval while locked
    bool guardLost() const { return std::norm(guardMean) < kGuardLost * kGuardLost; }
    cf32 lagProduct(size_t p, int n) const {
        float r = 0, i = 0;
        const cf32 *a = &buf[p], *b = a + kFft;
        for (int k = 0; k < n; k++) { r += a[k].real() * b[k].real() + a[k].imag() * b[k].imag(); i += a[k].imag() * b[k].real() - a[k].real() * b[k].imag(); }
        return cf32(r, i);
    }
    // the correlation of the guard interval at p less that of the middle of the symbol before (what a steady carrier gives); the turn of its phase goes into the mean
    cf32 watchGuard(size_t p, cf32* carrier = nullptr) {
        const cf32 ref = p >= (size_t)ns / 2 ? lagProduct(p - (size_t)ns / 2, gs) : cf32(0, 0), c = lagProduct(p, gs) - ref;
        const float h = math::mag(c);
        // not against the carrier offset being taken out: that one moves when a loop takes over, and says nothing about the signal
        const cf32 u = h > 0 ? c / h : cf32(0, 0);
        guardMean += (u * std::conj(guardLast) - guardMean) * kGuardKeep;
        guardLast = u;
        if (carrier) *carrier = ref;
        return c;
    }
    bool symbolReady() const { return buf.size() >= bufPos + (size_t)(ns + 4 * gs + 2); }   // (its place may move by one guard interval)
    // Before the preamble nothing else follows the sample clock (20 ppm are 37 samples a frame): the guard interval's place is taken from the
    // correlation around it every 16 symbols. Returns false for a symbol without a guard interval.
    bool trackGuard() {
        DECT2_STAGE("dvbc2.guard");
        const cf32* x = &buf[bufPos];
        float e = 0;
        for (int k = 0; k < gs; k++) e += 0.5f * (std::norm(x[k]) + std::norm(x[k + kFft]));
        cf32 carrier(0, 0);
        const cf32 keep = guardMean;
        const cf32 g = watchGuard(bufPos, &carrier);
        const float h = math::mag(g);
        e = std::max(e - math::mag(carrier), 0.02f * e);
        guardNow = h > kGuardSymbol * e ? g : cf32(0, 0);
        if (guardHold > 0) { guardHold--; guardMean = keep; return h > kGuardSymbol * e; }
        if (bufPos >= (size_t)gs) {
            if (guardProfN == 0) { guardProf.assign((size_t)(3 * gs), cf32(0, 0)); guardProfE = 0; }
            const cf32 *a = &buf[bufPos - (size_t)gs], *b = a + kFft, c = carrier / (float)gs;
            for (int k = 0; k < 3 * gs; k++)
                guardProf[(size_t)k] += cf32(a[k].real() * b[k].real() + a[k].imag() * b[k].imag(), a[k].imag() * b[k].real() - a[k].real() * b[k].imag()) - c;
            guardProfE += e;
            if (++guardProfN == 16) {
                guardProfN = 0;
                cf32 s(0, 0);
                float top = 0; int at = 0;
                for (int k = 0; k < gs; k++) s += guardProf[(size_t)k];
                for (int k = 0; k <= 2 * gs; k++) {
                    if (std::norm(s) > top) { top = std::norm(s); at = k; }
                    if (k < 2 * gs) s += guardProf[(size_t)(k + gs)] - guardProf[(size_t)k];
                }
                const int d = at - gs;
                if (std::abs(d) >= 2 && std::sqrt(top) > kGuardSymbol * guardProfE) { bufPos += (size_t)(ptrdiff_t)d; consumed += (uint64_t)(int64_t)d; }
            }
        }
        return h > kGuardSymbol * e;
    }
    void skipSymbol() { advance((size_t)ns); pendingSecs += symbolSeconds(gi); preambleMiss++; followDrift(); }
    // From the start of the kept input to the look that found the signal the carrier is where the looks put it. After that its offset and drift
    // are taken from the guard intervals: the preamble may be a whole frame away.
    void followDrift() {
        cfoHz += driftHz;
        if (holdDrift > 0) { holdDrift--; return; }
        if (guardNow == cf32(0, 0)) return;
        const double e = std::remainder(-std::atan2(guardNow.imag(), guardNow.real()) / (2 * math::kPi) * kCarrierSpacingHz - (cfoHz - driftHz), kCarrierSpacingHz);
        cfoHz += kFollow * e;
        driftHz += kFollowRate * e;
    }
    // a preamble: the data symbols' pilots follow the carrier now
    void endFollow() { holdDrift = 0; driftHz = 0; }

    // ---------------------------------------------------------------- one OFDM symbol -> window bins (bin 0 = lowest frequency)
    size_t symStart = 0;          // where the last symbol was taken from (for re-centring the window at a preamble)
    uint64_t consumedAtSym = 0;
    double ncoAtSym = 0;
    bool takeSymbol(std::vector<cf32>& Y) {
        // where a preamble may be, its window can move and the guard interval is looked for around its place; that must not depend on how the
        // input was cut into blocks
        const bool data = state == Data && symIndex < preambleSyms + kDataSymbols;
        if (buf.size() < bufPos + (size_t)ns + (size_t)(data ? 2 : 3 * gs + 2)) return false;
        symStart = bufPos; consumedAtSym = consumed; ncoAtSym = ncoPhase;
        extractSymbol(Y);
        return true;
    }
    // the last symbol again, with its window moved by `delta` samples (the following symbols keep the new timing); false when out of range
    bool retakeSymbol(std::vector<cf32>& Y, int delta) {
        if ((delta < 0 && (size_t)(-delta) > symStart) || symStart + (size_t)delta + (size_t)ns > buf.size()) return false;
        bufPos = symStart + (size_t)delta; consumed = consumedAtSym + (uint64_t)delta; ncoPhase = ncoAtSym;
        symStart = bufPos; consumedAtSym = consumed;
        extractSymbol(Y);
        return true;
    }
    void extractSymbol(std::vector<cf32>& Y) {
        DECT2_STAGE("dvbc2.symbol");
        const int winOff = gs / 2;   // the window starts in the middle of the guard interval: room for echoes and pre-echoes
        const cf32* x = buf.data() + bufPos + (size_t)winOff;
        std::vector<cf32> t((size_t)kFft);
        // the carrier offset: a numerically controlled oscillator with a continuous phase across the symbols (guard intervals included)
        const double dph = -2 * math::kPi * cfoHz / kSampleRate;
        dsp::spin(x, t.data(), kFft, ncoPhase + dph * winOff, dph);
        ncoPhase += dph * ns;
        // clause 10.1: the carriers sit on the absolute grid with their phase reference at each symbol's useful part, so a receiver whose
        // oscillator is at carrier k_LO sees a common phase step of -2 pi k_LO N_s / N per symbol (the fractional part of k_LO is the
        // carrier offset the oscillator above removes; the integer part is known once the window's carrier index is)
        if (haveKBase) ncoPhase += 2 * math::kPi * (double)(((kBase + kFft / 2) * (int64_t)ns) % kFft) / kFft;
        if (ncoPhase > 1e6 || ncoPhase < -1e6) ncoPhase = math::wrapPhase(ncoPhase);
        fft.forward(t.data());
        Y.resize(kFft);
        std::copy(t.begin(), t.begin() + kFft / 2, Y.begin() + kFft / 2);
        std::copy(t.begin() + kFft / 2, t.end(), Y.begin());
        if (slopeAcc != 0) dsp::spin(Y.data(), Y.data(), kFft, slopeAcc * (kFft / 2), -slopeAcc);
        advance((size_t)ns);
        // a whole sample of timing offset moves the window instead (slope -2 pi d / N for a delay of d samples)
        const double one = 2 * math::kPi / kFft;
        if (slopeAcc <= -one && buf.size() - bufPos > 1) { advance(1); slopeAcc += one; }
        else if (slopeAcc >= one && bufPos >= 1) { bufPos--; consumed--; slopeAcc -= one; }
        pendingSecs += symbolSeconds(gi);
    }
    // The delay of the useful part against the FFT window, from the phase slope between neighbouring preamble pilots (6 carriers apart:
    // unambiguous to +-341 samples). Returns false without enough pilots.
    bool preambleDelay(const std::vector<cf32>& Y, int b0, double& d) const {
        const float app = preamblePilotAmp(gi);
        std::vector<float> pw;
        for (int b = b0; b < kFft; b += 6) pw.push_back(std::norm(Y[(size_t)b]));
        std::vector<float> sorted = pw;
        std::sort(sorted.begin(), sorted.end());
        const float ref = sorted[sorted.size() / 2] * 0.2f;
        cf32 r(0, 0);
        int n = 0;
        for (int b = b0; b + 6 < kFft; b += 6) {
            if (std::norm(Y[(size_t)b]) < ref || std::norm(Y[(size_t)(b + 6)]) < ref) continue;
            r += (Y[(size_t)(b + 6)] / pilotRef(b + 6, app)) * std::conj(Y[(size_t)b] / pilotRef(b, app));
            n++;
        }
        if (n < 50) return false;
        d = -std::atan2(r.imag(), r.real()) * kFft / (2 * math::kPi * 6);
        return true;
    }

    // the boosted scattered pilots of a data symbol: the energy of the strongest of the 4 D_X phases against the median (about 5 for a data
    // symbol, 1.4 .. 1.8 for a preamble whose unboosted pilots sit on every 6th carrier)
    float pilotPhaseRatio(const std::vector<cf32>& Y) const {
        const int m = dxv * kDy;
        std::vector<float> p((size_t)m, 0.f);
        for (int b = 0; b < kFft; b++) p[(size_t)(b % m)] += std::norm(Y[(size_t)b]);
        std::vector<float> s = p;
        std::sort(s.begin(), s.end());
        const float med = s[s.size() / 2];
        return med > 0 ? s.back() / med : 0.f;
    }

    // the unboosted pilots of a preamble symbol: the mean energy of the strongest of the 6 carrier phases against the mean of the others
    // (1 on noise and on a data symbol; single strong carriers are cut off)
    float preambleComb(const std::vector<cf32>& Y) const {
        std::vector<float> p((size_t)kFft);
        for (int b = 0; b < kFft; b++) p[(size_t)b] = std::norm(Y[(size_t)b]);
        std::vector<float> s = p;
        std::nth_element(s.begin(), s.begin() + kFft / 2, s.end());
        const float top = 4 * s[(size_t)kFft / 2];
        double e[6] = {}, sum = 0;
        int n[6] = {};
        for (int b = 0; b < kFft; b++) { e[b % 6] += std::min(p[(size_t)b], top); n[b % 6]++; }
        double best = 0;
        for (int i = 0; i < 6; i++) { e[i] /= n[i]; sum += e[i]; best = std::max(best, e[i]); }
        return sum > best ? (float)(best * 5 / (sum - best)) : 0.f;
    }

    // ---------------------------------------------------------------- the absolute carrier index from the preamble pilots
    // metric of kBase hypothesis: the differential pilot products against the reference sequence
    float kBaseMetric(const std::vector<cf32>& Y, int64_t kb, const std::vector<cf32>& prod) const {
        // prod[b] = Y[b] conj(Y[b - 6]) for b >= 6
        double num = 0, den = 0;
        const int p = (int)floorMod(-kb, 6);
        for (int b = p; b < kFft; b += 6) {
            if (b < 6) continue;
            const int64_t k = kb + b;
            if (floorMod(k, kL1Carriers) == 0) continue;   // the differential reference restarts at the block start
            const uint8_t d = dataScramble(k) ^ pilotPrbs((int)(floorMod(k, kL1Carriers) / 6));   // r_k xor r_(k-6) = w^P_k
            num += d ? -prod[(size_t)b].real() : prod[(size_t)b].real();
            den += math::mag(prod[(size_t)b]);
        }
        return den > 0 ? (float)(num / den) : 0.f;
    }
    bool findKBase(const std::vector<cf32>& Y) {
        DECT2_STAGE("dvbc2.kbase");
        std::vector<cf32> prod((size_t)kFft, cf32(0, 0));
        for (int b = 6; b < kFft; b++) prod[(size_t)b] = Y[(size_t)b] * std::conj(Y[(size_t)(b - 6)]);
        float best = 0; int64_t bestK = 0;
        if (centerHz > 0) {
            const int64_t nominal = (int64_t)std::llround(centerHz / kCarrierSpacingHz) - kFft / 2;
            for (int64_t kb = nominal - kKBaseSearch; kb <= nominal + kKBaseSearch; kb++) {
                const float m = kBaseMetric(Y, kb, prod);
                if (m > best) { best = m; bestK = kb; }
            }
        } else {
            // the pilot phase from the (unboosted but still stronger) pilot energy, then every (k mod 3408, k mod 2047)
            std::vector<double> ph(6, 0.0);
            for (int b = 0; b < kFft; b++) ph[(size_t)(b % 6)] += std::norm(Y[(size_t)b]);
            int p = 0;
            for (int i = 1; i < 6; i++) if (ph[(size_t)i] > ph[(size_t)p]) p = i;
            // bins with pilots: b = p + 6 j; the reference bit at k = kb + b depends on kb mod 3408 (w') and kb mod 2047 (w)
            std::vector<float> t;
            std::vector<int> bins;
            for (int b = p; b < kFft; b += 6) if (b >= 6) { bins.push_back(b); t.push_back(prod[(size_t)b].real()); }
            double den = 0;
            for (int b : bins) den += math::mag(prod[(size_t)b]);
            if (den <= 0) return false;
            std::vector<int8_t> wsign(2047);
            for (int i = 0; i < 2047; i++) wsign[(size_t)i] = dataScramble(i) ? -1 : 1;
            std::vector<int8_t> wsign2(2 * 2047 + 16);   // wsign twice over (and a few more), so (n + b) mod 2047 needs no division
            for (size_t i = 0; i < wsign2.size(); i++) wsign2[i] = wsign[i % 2047];
            std::vector<int> bmod(bins.size());
            for (size_t i = 0; i < bins.size(); i++) bmod[i] = bins[i] % 2047;
            // scan c = kb mod 3408 over the 568 values with (c + p) % 6 == 0 and n = kb mod 2047 over its 2047 values (about a second once)
            std::vector<float> u(bins.size());
            float bestFull = 0; int bestC = 0, bestN = 0;
            for (int c = floorMod(-p, 6); c < kL1Carriers; c += 6) {
                for (size_t i = 0; i < bins.size(); i++) {
                    const int kk = (int)((c + bins[i]) % kL1Carriers);
                    u[i] = kk == 0 ? 0.f : (pilotPrbs(kk / 6) ? -t[i] : t[i]);
                }
                // eight n at a time, each sum over i in the same order as one n at a time (bit for bit), the index from a doubled sign table
                // instead of a modulo per term: the same result, about a second of CPU before 4.1
                for (int n0 = 0; n0 < 2047; n0 += 8) {
                    double acc[8] = {};
                    for (size_t i = 0; i < bins.size(); i++) {
                        const int8_t* w = &wsign2[(size_t)(n0 + bmod[i])];
                        for (int j = 0; j < 8; j++) acc[j] += u[i] * w[j];
                    }
                    for (int j = 0; j < 8 && n0 + j < 2047; j++)
                        if (acc[j] > bestFull) { bestFull = (float)acc[j]; bestC = c; bestN = n0 + j; }
                }
            }
            best = (float)(bestFull / den);
            // kb = c (mod 3408) = n (mod 2047): the two moduli are coprime; the smallest positive solution
            int64_t kb = -1;
            for (int64_t i = 0; i < 2047; i++) { const int64_t cand = bestC + (int64_t)i * kL1Carriers; if (floorMod(cand, 2047) == bestN) { kb = cand; break; } }
            if (kb < 0) return false;
            bestK = kb;
        }
        if (best < kKBaseThreshold) return false;
        setKBase(bestK);
        char b[200];
        snprintf(b, sizeof b, "DVB-C2: preamble found, window centre at carrier %lld (%.4f MHz), pilot correlation %.2f", (long long)(kBase + kFft / 2), (kBase + kFft / 2) * kCarrierSpacingHz / 1e6, best);
        log(b);
        return true;
    }
    void setKBase(int64_t kb) {
        kBase = kb; haveKBase = true;
        wk.resize(kFft); pilotBit.resize(kFft); qOf.assign(kFft, -1);
        ReferenceBlock rb;
        for (int b = 0; b < kFft; b++) {
            const int64_t k = kBase + b;
            wk[(size_t)b] = dataScramble(k);
            if (floorMod(k, 6) == 0) { rb.set(floorDiv(k, kL1Carriers)); pilotBit[(size_t)b] = rb.bit(k); }
            else { pilotBit[(size_t)b] = 0; qOf[(size_t)b] = preambleCellIndex((int)floorMod(k, kL1Carriers)); }
        }
    }
    float pilotRef(int b, float amp) const { return amp * (1.f - 2.f * pilotBit[(size_t)b]); }

    // ---------------------------------------------------------------- channel estimation from a pilot grid (spacing S, first bin b0)
    void interpolateGrid(int S, int b0, std::vector<cf32>& out) {
        DECT2_STAGE("dvbc2.chanest");
        const int M = (kFft - b0 + S - 1) / S;
        std::vector<cf32> grid((size_t)M);
        std::vector<float> pw;
        for (int n = 0; n < M; n++) { const int b = b0 + S * n; grid[(size_t)n] = hvalid[(size_t)b] ? havg[(size_t)b] : cf32(0, 0); if (hvalid[(size_t)b]) pw.push_back(std::norm(havg[(size_t)b])); }
        if (pw.empty()) { out.assign(kFft, cf32(0, 0)); presentMask.assign(kFft, 0); return; }
        std::nth_element(pw.begin(), pw.begin() + (ptrdiff_t)(pw.size() / 2), pw.end());
        float ref = 0; int cnt = 0;
        for (size_t i = pw.size() / 2; i < pw.size(); i++) { ref += pw[i]; cnt++; }
        ref /= cnt;
        sigPower = ref;
        // grid points without signal (outside the system, in a notch) take the nearest present value
        std::vector<uint8_t> present((size_t)M, 0);
        for (int n = 0; n < M; n++) present[(size_t)n] = hvalid[(size_t)(b0 + S * n)] && std::norm(grid[(size_t)n]) > 0.1f * ref;
        presentMask.resize(kFft);
        for (int n = 0, b = 0; n < M; n++) {   // each grid point speaks for the bins nearest to it
            const int e = n == M - 1 ? kFft : b0 + S * (n + 1) - S / 2;
            std::fill(presentMask.begin() + b, presentMask.begin() + e, present[(size_t)n]);
            b = e;
        }
        int last = -1, first = -1;
        for (int n = 0; n < M; n++) { if (present[(size_t)n]) { last = n; if (first < 0) first = n; } else if (last >= 0) grid[(size_t)n] = grid[(size_t)last]; }
        for (int n = 0; n < first; n++) grid[(size_t)n] = grid[(size_t)first];
        std::vector<cf32> Hs;
        // the window starts half a guard interval before the useful part, so the channel sits at a delay of gs / 2 samples: centre the
        // interpolator's delay passband there (its error grows with the distance from tau0)
        interp.run(grid, S, kFft - b0, kFft, (double)(gs - gs / 2), Hs, 0.6);
        out.assign((size_t)b0, Hs[0]);
        out.insert(out.end(), Hs.begin(), Hs.begin() + (kFft - b0));
    }
    bool present(int b) const { return presentMask[(size_t)b] != 0; }
    float n0Of(int b) const { const float h2 = std::norm(H[(size_t)b]); return h2 > 1e-12f ? 0.5f * sigma2 / h2 : 1e9f; }

    // ---------------------------------------------------------------- preamble symbol lp
    // returns false when the symbol does not decode as a preamble
    bool preambleSymbol(std::vector<cf32>& Y, int lp) {
        DECT2_STAGE("dvbc2.preamble");
        const int b0 = (int)floorMod(-kBase, 6);
        const float app = preamblePilotAmp(gi);
        // re-centre the FFT window: the useful part should start gs / 2 samples after it (the timing drifted while the preamble was
        // awaited, and the data symbols' loop only follows changes from here on)
        double d = 0;
        if (preambleDelay(Y, b0, d)) {
            const int delta = (int)std::lround(d - gs / 2);
            if (delta != 0 && std::abs(delta) < 3 * gs) {
                std::vector<cf32> Y2;
                if (retakeSymbol(Y2, delta)) { Y.swap(Y2); slopeAcc = 0; dataEst = false; }
            }
        }
        // channel at the pilots (the preamble gives every 6th carrier: better than the data symbols' grid, so it replaces the average)
        std::vector<cf32> hp;
        for (int b = b0; b < kFft; b += 6) { havg[(size_t)b] = Y[(size_t)b] / pilotRef(b, app); hvalid[(size_t)b] = 1; hp.push_back(havg[(size_t)b]); }
        interpolateGrid(6, b0, H);
        // noise from neighbouring pilot differences (the cable channel is smooth over 6 carriers)
        double acc = 0; int n = 0;
        for (size_t i = 1; i + 1 < hp.size(); i++) {
            if (std::norm(hp[i]) <= 0.1f * sigPower || std::norm(hp[i - 1]) <= 0.1f * sigPower || std::norm(hp[i + 1]) <= 0.1f * sigPower) continue;
            acc += std::norm(hp[i - 1] - 2.f * hp[i] + hp[i + 1]); n++;   // the second difference cancels the timing slope; its noise is 6 sigma^2 / A^2
        }
        // only until the data symbols have their own: this estimate also holds the channel's curvature over 12 carriers and the phase step
        // of the window delay between neighbours, which made it some 16 dB too high at good SNR; the data cells after every preamble then
        // carried LLRs that small for some 20 symbols, and blocks of the high rates across the frame start (4096-QAM 9/10) failed
        if (!dataEst) sigma2 = n > 0 ? (float)(acc / n / 6 * app * app) : sigma2;
        // the 2 840 cells of the L1 block, both copies of a cell combined
        std::vector<cf32> x((size_t)kL1DataCells, cf32(0, 0));
        std::vector<float> w((size_t)kL1DataCells, 0.f);
        for (int b = 0; b < kFft; b++) {
            const int q = qOf[(size_t)b];
            if (q < 0 || !present(b)) continue;
            cf32 z = Y[(size_t)b] / H[(size_t)b];
            if (wk[(size_t)b]) z = -z;
            const float wt = 1.f / n0Of(b);
            x[(size_t)q] += z * wt; w[(size_t)q] += wt;
        }
        std::vector<cf32> recv((size_t)kL1DataCells, cf32(0, 0));
        std::vector<float> rn0((size_t)kL1DataCells, 1e9f);
        for (int q = 0; q < kL1DataCells; q++) if (w[(size_t)q] > 0) { recv[(size_t)q] = x[(size_t)q] / w[(size_t)q]; rn0[(size_t)q] = 1.f / w[(size_t)q]; }
        // frequency de-interleaving (the parity of the preamble symbol); on the first symbol both parities are tried
        auto deinterleave = [&](bool odd, std::vector<cf32>& o, std::vector<float>& on0) {
            const auto& Hs = freqInterleaverSeqRef(2, kL1DataCells, odd);
            o.assign((size_t)kL1DataCells, cf32(0, 0)); on0.assign((size_t)kL1DataCells, 1e9f);
            for (int q = 0; q < kL1DataCells; q++) { o[(size_t)Hs[(size_t)q]] = recv[(size_t)q]; on0[(size_t)Hs[(size_t)q]] = rn0[(size_t)q]; }
        };
        std::vector<cf32> orig; std::vector<float> on0;
        deinterleave((lp & 1) != 0, orig, on0);
        float metric = 0;
        uint16_t hv = decodeHeader(orig.data(), on0.data(), false, &metric);
        if (metric < kHeaderOk) return false;
        PreambleHeader h = PreambleHeader::unpack(hv);
        int fb, ps, ks, cpb;
        if (!l1Geometry(h, fb, ps, ks, cpb)) return false;
        if (lp == 0) {
            hdr = h; haveHdr = true; fecBlocks = fb; preambleSyms = ps; ksig = ks; cellsPerBlock = cpb; l1Width = fb * cpb / ps;
            l1Rows.assign((size_t)ps, {}); l1N0.assign((size_t)ps, {});
        } else if (h.pack() != hdr.pack()) return false;
        if (lp >= preambleSyms) return false;
        // the cells after the header, averaged over the cyclic repetitions
        const int U = kPreambleHeaderCells + l1Width;
        std::vector<cf32> row((size_t)l1Width, cf32(0, 0));
        std::vector<float> rown0((size_t)l1Width, 0.f);
        for (int c = 0; c < l1Width; c++) {
            cf32 s(0, 0); float wt = 0;
            for (int q = kPreambleHeaderCells + c; q < kL1DataCells; q += U) { const float ww = 1.f / on0[(size_t)q]; s += orig[(size_t)q] * ww; wt += ww; }
            row[(size_t)c] = wt > 0 ? s / wt : cf32(0, 0);
            rown0[(size_t)c] = wt > 0 ? 1.f / wt : 1e9f;
        }
        l1Rows[(size_t)lp] = std::move(row);
        l1N0[(size_t)lp] = std::move(rown0);
        return true;
    }

    void applyL1(const L1Part2& nl) {
        const bool changed = !l1Ok || nl.startFrequency != l1.startFrequency || nl.bandwidth != l1.bandwidth || nl.slices.size() != l1.slices.size() || nl.guardInterval != l1.guardInterval;
        l1 = nl; l1Ok = true; l1Good++;
        if (changed) log("DVB-C2 L1: " + l1Summary(l1));
        if (nl.guardInterval != gi) { log("DVB-C2: the L1 signals another guard interval than the one found: resynchronising"); state = Search; return; }
        // the slice and PLP to decode
        int si = -1, pi = -1;
        const int ws = wantSlice.load(), wp = wantPlp.load();
        for (size_t i = 0; i < l1.slices.size() && si < 0; i++) {
            if (ws >= 0 && l1.slices[i].id != ws) continue;
            if (l1.slices[i].offsetRight <= l1.slices[i].offsetLeft) continue;
            si = (int)i;
        }
        if (si >= 0) {
            const auto& s = l1.slices[(size_t)si];
            for (size_t j = 0; j < s.plps.size() && pi < 0; j++) if (wp < 0 || s.plps[j].id == wp) pi = (int)j;
            if (pi < 0 && !s.plps.empty()) pi = 0;
        }
        const bool newSel = si != sliceIdx || pi != plpIdx || changed;
        sliceIdx = si; plpIdx = pi;
        rows.clear();
        for (const auto& s : l1.slices) for (const auto& p : s.plps) {
            Dvbc2PlpRow r; r.sliceId = s.id; r.plpId = p.id; r.type = p.type; r.payloadType = p.payloadType;
            if (s.type == 0) { r.fecType = p.fecType; r.mod = p.mod; r.cod = p.cod; }
            rows[{s.id, p.id}] = r;
        }
        if (si < 0 || pi < 0) { sliceOk = false; stage = "no data slice to decode"; return; }
        const L1DataSlice& s = l1.slices[(size_t)si];
        if (newSel) {
            geom = SliceCells();
            geom.gi = gi; geom.sysKMin = l1.kMin(); geom.sysKMax = l1.kMax(); geom.reservedTones = l1.reservedTone != 0;   // clause 9.7: no data there
            for (const auto& n : l1.notches) if (n.width > 0) geom.notches.push_back({l1.notchKMin(n), l1.notchKMax(n)});
            geom.kMin = l1.sliceKMin(s); geom.kMax = l1.sliceKMax(s);
            tiDepth = s.tiDepth == 0 ? 1 : 4 << (s.tiDepth - 1);
            sliceOk = geom.kMin - kBase >= 0 && geom.kMax - kBase < kFft && geom.width() <= kL1Carriers && geom.width() > 0;
            if (!sliceOk) { stage = "the data slice is outside the input window"; log("DVB-C2: data slice " + std::to_string(s.id) + " is not inside the 7.61 MHz window: tune to its tuning position"); return; }
            stream.clear(); aligned = false; headerLocked = false; headerFails = 0; decodeFails = 0;
            unpack = BbUnpacker();
            gse.reset();
            unpack.setSink([this](const uint8_t* p) { pktBatch.insert(pktBatch.end(), p, p + 188); });
            char b[200];
            snprintf(b, sizeof b, "DVB-C2: decoding data slice %d (%d carriers, %s, time interleaving %d) PLP %d", s.id, geom.width(), s.type ? "Type 2" : "Type 1", tiDepth, s.plps[(size_t)pi].id);
            log(b);
            if (s.type == 0) { curFec.fecType = s.plps[(size_t)pi].fecType; curFec.mod = s.plps[(size_t)pi].mod; curFec.cod = s.plps[(size_t)pi].cod; }
        }
        if (s.type == 0) { plpStart = s.plps[(size_t)pi].start; plpStartValid = true; }
        stage = "decoding";
    }

    // the slice's bins divided by the channel
    void equalise(const std::vector<cf32>& Y) {
        eq.resize(kFft); eqN0.resize(kFft);
        const float* y = reinterpret_cast<const float*>(Y.data());
        const float* h = reinterpret_cast<const float*>(H.data());
        float* z = reinterpret_cast<float*>(eq.data());
        float* n0 = eqN0.data();
        const float half = 0.5f * sigma2;
        const int first = (int)(geom.kMin - kBase), last = (int)(geom.kMax - kBase);
        for (int b = first; b <= last; b++) {
            const float hr = h[2 * b], hi = h[2 * b + 1], yr = y[2 * b], yi = y[2 * b + 1], h2 = hr * hr + hi * hi;
            const bool good = h2 > 1e-12f;
            const float w = 1.f / (good ? h2 : 1.f);
            z[2 * b] = (yr * hr + yi * hi) * w;
            z[2 * b + 1] = (yi * hr - yr * hi) * w;
            n0[b] = good ? half * w : 1e9f;
        }
    }

    // ---------------------------------------------------------------- data symbol ld
    void dataSymbol(std::vector<cf32>& Y, int ld) {
        DECT2_STAGE("dvbc2.data");
        if (!l1Ok) return;
        SliceCells g = geom;
        g.gi = gi; g.sysKMin = l1.kMin(); g.sysKMax = l1.kMax();
        if (!tables.madeFor(kBase, g, tiDepth, sliceOk)) tables.make(kBase, g, tiDepth, sliceOk);
        const std::vector<int>& pil = tables.pilots[ld % kDy];
        // common phase and timing slope against the averaged channel (weighted least squares on the phase)
        double sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int b : pil) {
            if (!hvalid[(size_t)b] || std::norm(havg[(size_t)b]) < 0.1f * sigPower) continue;
            const cf32 e = Y[(size_t)b] * std::conj(havg[(size_t)b] * pilotRef(b, kPilotAmp));
            const float w = math::mag(e);
            const double ph = std::atan2(e.imag(), e.real()), x = (double)(b - kFft / 2);
            sw += w; sx += w * x; sy += w * ph; sxx += w * x * x; sxy += w * x * ph;
        }
        if (sw > 0) {
            const double det = sw * sxx - sx * sx;
            const double beta = det != 0 ? (sw * sxy - sx * sy) / det : 0, a = (sy - beta * sx) / sw;
            dsp::spin(Y.data(), Y.data(), kFft, beta * (kFft / 2) - a, -beta);
            // the phase and the slope go into the oscillator and the window timing in full, so that the next measurement is the increment
            // (frequency and clock error) and the two integrators below stay first-order loops
            ncoPhase -= a;
            slopeAcc += beta;
            const double ts = symbolSeconds(gi);
            const double dfHz = a / (2 * math::kPi * ts);
            cfoHz += 0.3 * dfHz;
            const double ppm = std::clamp(-beta * kFft / (2 * math::kPi * ns) * 1e6, -2000.0, 2000.0);   // the timing drift per symbol as a clock error
            clockPpm = 0.9 * clockPpm + 0.1 * ppm;
            // the corrector works on the chunks fed later (up to a few symbols behind), so its integrator is slow
            if (useClock) clockInt = std::clamp(clockInt + 0.02 * ppm, -500.0, 500.0);
        }
        // noise from the pilots against the averaged channel, then the average
        double acc = 0; int n = 0;
        for (int b : pil) {
            const cf32 ref = havg[(size_t)b] * pilotRef(b, kPilotAmp);
            if (hvalid[(size_t)b]) { acc += std::norm(Y[(size_t)b] - ref); n++; }
        }
        if (n > 8) sigma2 = 0.8f * sigma2 + 0.2f * (float)(acc / n);
        for (int b : pil) {
            const cf32 h = Y[(size_t)b] / pilotRef(b, kPilotAmp);
            if (hvalid[(size_t)b]) havg[(size_t)b] = 0.75f * havg[(size_t)b] + 0.25f * h; else { havg[(size_t)b] = h; hvalid[(size_t)b] = 1; }
        }
        dataEst = true;
        interpolateGrid(dxv, (int)floorMod(-kBase, dxv), H);
        if (!sliceOk) return;
        // the slice's data cells of this symbol, equalised, in carrier order after the frequency de-interleaver
        const int r = ld % tiDepth;
        if (r == 0) { tiCells.clear(); tiN0.clear(); }
        const std::vector<int>& bins = tables.cells[ld % kDy];
        equalise(Y);
        const size_t nc = bins.size(), at = tiCells.size();
        tiCells.resize(at + nc); tiN0.resize(at + nc);
        for (size_t q = 0; q < nc; q++) { tiCells[at + q] = eq[(size_t)bins[q]]; tiN0[at + q] = eqN0[(size_t)bins[q]]; }
        if (cellPic.size() < 2048) for (size_t q = 0; q < nc; q += 7) cellPic.push_back(tiCells[at + q]);
        if (r != tiDepth - 1) return;
        const int ld0 = ld - r;
        const std::vector<uint32_t>& order = tables.order[ld0 % kDy];
        if (order.size() != tiCells.size()) return;
        const auto to = stream.put(order.size());
        for (size_t i = 0; i < order.size(); i++) { to.first[i] = tiCells[order[i]]; to.second[i] = tiN0[order[i]]; }
        frameStreamPos += order.size();
        parseStream(ld0 == 0);
    }

    // ---------------------------------------------------------------- Data Slice Packets out of the slice's cell stream
    void parseStream(bool frameStart) {
        const L1DataSlice& s = l1.slices[(size_t)sliceIdx];
        if (s.type == 0) {
            // Type 1: the L1 points at the first complete XFECFrame of the frame
            (void)frameStart;
            if (!aligned) {
                // the stream was emptied at the frame start, so it holds the frame's cells so far: wait for the pointer, then drop up to it
                if (!plpStartValid || stream.size() < (size_t)plpStart) return;
                stream.drop((size_t)plpStart);
                aligned = true; curCells = dims(curFec).cells; curWanted = dims(curFec).ok; curBlocks = 1; curPlpId = s.plps[(size_t)plpIdx].id;
            }
            while ((int)stream.size() >= curCells) decodeOne();
            return;
        }
        // Type 2: FECFrame headers
        const bool hem = s.fecHeaderType == 1;
        const int hc = headerCells(hem);
        for (;;) {
            if (!headerLocked) {
                if ((int)stream.size() < hc + 1) return;
                if (headerCorrelation(stream.cells(), hem) < 0.45f) { stream.drop(1); continue; }
                float metric = 0;
                const uint16_t v = decodeHeader(stream.cells(), stream.n0(), hem, &metric);
                FecFrameHeader h = FecFrameHeader::unpack(v);
                const int len = xfecFrameCells(h.fecType, h.mod);
                Fec f; f.fecType = h.fecType; f.mod = h.mod; f.cod = h.cod;
                const bool valid = len > 0 && (h.mod == 0 || modCodValid(f) || (h.mod >= 1 && h.mod <= 5 && h.cod >= 1 && h.cod <= 5));
                if (metric < kHeaderOk || !valid) { stream.drop(1); continue; }
                lastHeaderMetric = (int)metric;
                stream.drop((size_t)hc);
                headerLocked = true; headerFails = 0;
                curFec = f; curCells = len; curBlocks = h.counter + 1; curPlpId = h.plpId;
                curWanted = h.mod >= 1 && h.mod <= 5 && h.plpId == s.plps[(size_t)plpIdx].id && dims(f).ok;
                auto it = rows.find({s.id, h.plpId});
                if (it != rows.end() && h.mod != 0) { it->second.fecType = h.fecType; it->second.mod = h.mod; it->second.cod = h.cod; }
                continue;
            }
            if (curBlocks > 0) {
                if ((int)stream.size() < curCells) return;
                decodeOne();
                curBlocks--;
                continue;
            }
            // the next header
            if ((int)stream.size() < hc) return;
            float metric = 0;
            const uint16_t v = decodeHeader(stream.cells(), stream.n0(), hem, &metric);
            FecFrameHeader h = FecFrameHeader::unpack(v);
            const int len = xfecFrameCells(h.fecType, h.mod);
            Fec f; f.fecType = h.fecType; f.mod = h.mod; f.cod = h.cod;
            if (metric < kHeaderOk || len <= 0) {
                if (++headerFails >= 2) { headerLocked = false; syncLosses++; }
                else stream.drop((size_t)hc);
                continue;
            }
            lastHeaderMetric = (int)metric;
            headerFails = 0;
            stream.drop((size_t)hc);
            curFec = f; curCells = len; curBlocks = h.counter + 1; curPlpId = h.plpId;
            curWanted = h.mod >= 1 && h.mod <= 5 && h.plpId == s.plps[(size_t)plpIdx].id && dims(f).ok;
            auto it = rows.find({s.id, h.plpId});
            if (it != rows.end() && h.mod != 0) { it->second.fecType = h.fecType; it->second.mod = h.mod; it->second.cod = h.cod; }
        }
    }
    void decodeOne() {
        DECT2_STAGE("dvbc2.block");
        const cf32* c = stream.cells();
        const float* n0 = stream.n0();
        stream.drop((size_t)curCells);   // (they stay where they are until the next symbol)
        if (!curWanted) return;
        std::vector<uint8_t> bb;
        BlockResult r = decodeBlock(curFec, c, n0, bb);
        if (!r.ok) {
            blocksBad++; decodeFails++;
            unpack.lost();
            if (l1.slices[(size_t)sliceIdx].type == 0 && decodeFails >= 8) { aligned = false; plpStartValid = false; stream.clear(); decodeFails = 0; syncLosses++; }
            return;
        }
        decodeFails = 0;
        blocksOk++;
        preBerSum += r.preBer; preBerN++;
        // MER against the nearest constellation points of a few cells
        {
            const int step = std::max(1, curCells / 200);
            // per axis: the nearest level (the constellations are square and separable)
            const float top = axisLevel(curFec.mod + 1, 0), norm = cellPoint(curFec.mod, 0).real() / top;
            const auto off = [&](float v) { const float u = v / norm, l = std::clamp(2 * std::floor(u / 2) + 1, -top, top); return (u - l) * norm; };
            double sp = 0, ep = 0;
            for (int i = 0; i < curCells; i += step) {
                const float dr = off(c[i].real()), di = off(c[i].imag());
                sp += 1.0; ep += dr * dr + di * di;
            }
            if (ep > 0) { merSum += 10 * std::log10(sp / ep); merN++; }
        }
        BbHeader h;
        if (!parseBbHeader(bb.data(), h)) { unpack.lost(); return; }
        if (h.tsGs == 2) {   // GSE
            const size_t bytes = (size_t)std::min(h.dfl, (int)bb.size() - 80) / 8;
            std::vector<uint8_t> field(bytes);
            for (size_t i = 0; i < bytes; i++) { unsigned v = 0; for (int q = 0; q < 8; q++) v = v << 1 | (bb[80 + i * 8 + (size_t)q] & 1); field[i] = (uint8_t)v; }
            if (!gse) gse = std::make_unique<dvbsip::GseIp>();
            std::vector<dvbsip::IpPacket> ips;
            gse->dataField(field.data(), field.size(), ips);
            gseFields++;
            for (const auto& ip : ips) { ipPackets++; lastPacketTime = now; if (ipCb) ipCb(ip.data.data(), ip.data.size()); }
            return;
        }
        unpack.push(bb, h);
        flushPackets();
    }
    void flushPackets() {
        if (pktBatch.empty()) return;
        const size_t n = pktBatch.size() / 188;
        packets += n;
        lastPacketTime = now;
        if (pktCb) pktCb(pktBatch.data(), n, pendingSecs);
        pendingSecs = 0;
        pktBatch.clear();
    }

    // ---------------------------------------------------------------- the symbol loop
    void process() {
        for (;;) {
            if (!ok) { bufPos = buf.size(); return; }
            if (state == Search) { startSearch(); return; }
            std::vector<cf32> Y;
            if (state == Timing && !symbolReady()) return;
            if (state == Timing && !trackGuard()) {   // noise: no FFT
                skipSymbol();
                prevPreambleLike = false;
                if (guardLost()) leaveLock();
                continue;
            }
            if (!takeSymbol(Y)) return;
            if (state != Timing) watchGuard(symStart);
            if (guardLost()) { leaveLock(); continue; }
            if (state == Timing) {
                const bool pre = pilotPhaseRatio(Y) < kPilotPhaseRatio && preambleComb(Y) > kPilotComb;
                if (pre && !prevPreambleLike) {
                    bool got = false;
                    if (haveKBase) {
                        std::vector<cf32> prod((size_t)kFft, cf32(0, 0));
                        for (int b = 6; b < kFft; b++) prod[(size_t)b] = Y[(size_t)b] * std::conj(Y[(size_t)(b - 6)]);
                        got = kBaseMetric(Y, kBase, prod) >= kKBaseThreshold;
                    }
                    if (!got) got = findKBase(Y);
                    if (got) {
                        preambleMiss = 0;
                        if (preambleSymbol(Y, 0)) { endFollow(); symIndex = 1; state = Preamble; stage = "decoding the L1 signalling"; finishPreambleIfDone(); prevPreambleLike = true; continue; }
                    }
                }
                prevPreambleLike = pre;
                followDrift();
                if (++preambleMiss > 3 * (kDataSymbols + 8)) { log("DVB-C2: no preamble found in three frames: searching again"); state = Search; preambleMiss = 0; haveKBase = false; }
                continue;
            }
            if (state == Preamble) {
                if (!preambleSymbol(Y, symIndex)) { l1Bad++; state = Timing; prevPreambleLike = true; stage = "looking for the preamble"; continue; }
                symIndex++;
                finishPreambleIfDone();
                continue;
            }
            // Data
            if (symIndex >= preambleSyms + kDataSymbols) {
                // this symbol must be the next frame's first preamble symbol
                frames++;
                if (pilotPhaseRatio(Y) < kPilotPhaseRatio && preambleSymbol(Y, 0)) { symIndex = 1; state = Preamble; finishPreambleIfDone(); }
                else { syncLosses++; l1Bad++; state = Timing; symIndex = 0; prevPreambleLike = false; stage = "looking for the preamble"; log("DVB-C2: the preamble did not decode: looking for the next frame"); }
                continue;
            }
            dataSymbol(Y, symIndex - preambleSyms);
            symIndex++;
        }
    }
    void finishPreambleIfDone() {
        if (state != Preamble || symIndex < preambleSyms) return;
        L1Part2 nl;
        L1DecodeResult r = decodeL1(hdr, l1Rows, l1N0, nl);
        if (!r.ok) {
            l1Bad++;
            if (l1Ok) { state = Data; symIndex = preambleSyms; frameStreamPos = 0; plpStartValid = false; if (!aligned) { stream.clear(); } return; }   // keep the old L1 (Type 1 alignment waits for a good one)
            state = Timing; prevPreambleLike = true; stage = "looking for the preamble (L1 did not decode)";
            return;
        }
        applyL1(nl);
        clockAtL1 = clockInt;
        if (state == Search) return;
        state = Data;
        symIndex = preambleSyms;
        frameStreamPos = 0;
        if (l1.slices.size() > (size_t)sliceIdx && sliceIdx >= 0 && l1.slices[(size_t)sliceIdx].type == 0 && !aligned) { stream.clear(); }
    }

    // ---------------------------------------------------------------- telemetry
    void publish() {
        DECT2_STAGE("dvbc2.publish");
        std::lock_guard<std::mutex> lk(telMu);
        Dvbc2Telemetry& t = tel;
        t.seq = ++seq;
        t.state = state == Search ? 0 : state == Timing ? 1 : state == Preamble ? 2 : (sliceOk ? 4 : 3);
        t.cfoHz = cfoHz + (centerHz > 0 && haveKBase ? (double)(std::llround(centerHz / kCarrierSpacingHz) - (kBase + kFft / 2)) * kCarrierSpacingHz : 0.0);
        t.snrDb = sigma2 > 0 && sigPower > 0 ? (float)(10 * std::log10(sigPower / sigma2)) : 0.f;
        t.dataValid = lastPacketTime >= 0 && now - lastPacketTime < 2.0;
        t.blocksOk = blocksOk; t.blocksBad = blocksBad;
        t.guardInterval = state == Search ? -1 : gi;
        t.clockPpm = clockInt + clockPpm;
        t.windowCarrier = haveKBase ? kBase + kFft / 2 : 0;
        t.l1Ok = l1Ok; t.l1 = l1;
        t.frames = frames; t.l1Good = l1Good; t.l1Bad = l1Bad; t.syncLosses = syncLosses;
        t.plps.clear();
        for (auto& kv : rows) t.plps.push_back(kv.second);
        t.selectedSlice = l1Ok && sliceIdx >= 0 ? l1.slices[(size_t)sliceIdx].id : -1;
        t.selectedPlp = l1Ok && sliceIdx >= 0 && plpIdx >= 0 ? l1.slices[(size_t)sliceIdx].plps[(size_t)plpIdx].id : -1;
        t.merDb = merN ? merSum / merN : 0;
        t.preBer = preBerN ? preBerSum / preBerN : 0;
        if (merN > 256) { merSum /= 2; merN /= 2; }
        if (preBerN > 256) { preBerSum /= 2; preBerN /= 2; }
        t.packets = packets;
        t.keptInput = raw.size();
        t.ipPackets = ipPackets; t.gseFields = gseFields;
        if (now - timeAtMark > 1.0) { netMbps = (double)(packets - packetsAtMark) * 188 * 8 / (now - timeAtMark) / 1e6; packetsAtMark = packets; timeAtMark = now; }
        t.netMbps = netMbps;
        for (auto& p : t.plps) if (p.sliceId == t.selectedSlice && p.plpId == t.selectedPlp) p.bitrate = netMbps * 1e6;
        t.headerMetric = lastHeaderMetric;
        t.stage = stage;
        if (!cellPic.empty()) { t.cells = cellPic; cellPic.clear(); }
        if (psdBuf.size() >= 1024) {
            Fft f(1024);
            std::vector<cf32> v(psdBuf.begin(), psdBuf.begin() + 1024);
            for (int i = 0; i < 1024; i++) v[(size_t)i] *= 0.5f * (1.f - std::cos(2 * (float)math::kPi * i / 1024));
            f.forward(v.data());
            std::vector<float> p(1024);
            float mx = -1e30f;
            for (int i = 0; i < 1024; i++) { p[(size_t)((i + 512) % 1024)] = 10 * std::log10(std::norm(v[(size_t)i]) + 1e-20f); mx = std::max(mx, p[(size_t)((i + 512) % 1024)]); }
            for (auto& x : p) x -= mx;
            t.psdDb = p; t.psdSpanHz = inRate;
            psdBuf.clear();
        }
        t.dropped = dropped.load();
    }
};

Dvbc2Receiver::Dvbc2Receiver() : p_(new Impl) {}
Dvbc2Receiver::~Dvbc2Receiver() { p_->join(); }
void Dvbc2Receiver::configure(double rate) { p_->configure(rate); }
bool Dvbc2Receiver::ready() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->ok;
}
void Dvbc2Receiver::reset() {
    { std::lock_guard<std::mutex> lk(p_->mu); p_->restart(); }
    p_->cv.notify_one();
}
void Dvbc2Receiver::feed(const cf32* x, size_t n) {
    if (n == 0 || p_->closed) return;
    std::unique_lock<std::mutex> lk(p_->mu);
    if (!p_->ok) return;
    if (p_->queue.size() >= kMaxQueue) {
        if (p_->blocking) {
            const uint64_t was = p_->setup;
            p_->idleCv.wait(lk, [&] { return p_->queue.size() < kMaxQueue || p_->stop || p_->setup != was; });
            if (p_->stop || p_->setup != was) return;      // these samples have the old rate
        } else { p_->dropped += n; return; }
    }
    p_->queue.emplace_back(x, x + n);
    p_->queued++;
    lk.unlock();
    p_->cv.notify_one();
}
bool Dvbc2Receiver::telemetry(Dvbc2Telemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->telMu);
    if (p_->tel.seq == lastSeq) return false;
    out = p_->tel;
    return true;
}
void Dvbc2Receiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->logCb = std::move(cb); }
void Dvbc2Receiver::setPacketCallback(std::function<void(const uint8_t*, size_t, double)> cb) { p_->pktCb = std::move(cb); }
void Dvbc2Receiver::setIpCallback(std::function<void(const uint8_t*, size_t)> cb) { p_->ipCb = std::move(cb); }
void Dvbc2Receiver::setSignalOffset(double hz) { p_->change(p_->wantOffset, hz); }
void Dvbc2Receiver::setCenterHz(double hz) { p_->change(p_->wantCenter, hz); }
void Dvbc2Receiver::selectPlp(int sliceId, int plpId) { p_->wantSlice = sliceId; p_->wantPlp = plpId; }
void Dvbc2Receiver::setBlocking(bool b) { p_->blocking = b; }
void Dvbc2Receiver::flush(bool end) {
    if (p_->closed) return;
    std::unique_lock<std::mutex> lk(p_->mu);
    if (!p_->ok) return;
    const uint64_t was = p_->setup;
    const uint64_t call = ++p_->asked;
    p_->askedTo = p_->queued;
    if (end) p_->ending = true;
    p_->cv.notify_one();
    p_->idleCv.wait(lk, [&] { return p_->answered >= call || p_->stop || p_->setup != was; });
}

} // namespace dect2
