// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/gpu_viterbi.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/gpu_policy.h"
#include <cstdlib>
#include "dect2/common/stage_prof.h"
#include "dect2/common/thread_name.h"
#include "dect2/ofdm/csi_erase.h"
#include "dect2/isdbt/isdbt_demod.h"
#include "dect2/dsp/fast_phase.h"
#include "dect2/dsp/spin.h"
#include "dect2/dvbt/clean_viterbi.h"
#include "dect2/dvbt/dvbt_fec.h"
#include "dect2/t2/t2ofdm.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

namespace dect2 {
namespace isdbt {

namespace {
const int kBranchDelay[4][6] = {{0, 120, 0, 0, 0, 0}, {0, 120, 0, 0, 0, 0}, {0, 40, 80, 120, 0, 0}, {0, 24, 48, 72, 96, 120}};
constexpr int kSwitchAfter = 64;   // packets in a row that fail before the other alignment is tried
constexpr float kErasure = 1e9f;   // noise variance given to cells that have not been received
constexpr double kNoiseCal = 1.0;  // correction of the pilot-based noise estimate (calibrated against simulations)

// the energy dispersal by whole bytes from the start of a frame: a register of 15 bits repeats after 2^15 - 1 bits, and so do its bytes
constexpr size_t kPrbsLen = 32767;
const uint8_t* prbsBytes() {
    static const std::vector<uint8_t> t = [] {
        std::vector<uint8_t> v(kPrbsLen);
        unsigned r = 0x4A80;
        for (uint8_t& x : v) for (int j = 0; j < 8; j++) { const unsigned b = (r ^ (r >> 1)) & 1; r = (r >> 1) | (b << 14); x = (uint8_t)(x << 1 | b); }
        return v;
    }();
    return t.data();
}

typedef float V4 __attribute__((vector_size(16)));
typedef float V2 __attribute__((vector_size(8)));
typedef double D2 __attribute__((vector_size(16)));
inline V4 load4(const cf32* p) { V4 v; std::memcpy(&v, p, 16); return v; }
inline void store4(cf32* p, V4 v) { std::memcpy(static_cast<void*>(p), &v, 16); }

// z = y conj(h) / |h|^2 and its noise variance sigma2 / |h|^2; n is a multiple of 4
void divideByChannel(const cf32* y, const cf32* h, double sigma2, int n, cf32* z, float* nv) {
    const D2 s2 = {sigma2, sigma2};
    const V4 least = {1e-9f, 1e-9f, 1e-9f, 1e-9f};
    for (int k = 0; k < n; k += 4) {
        const V4 ya = load4(y + k), yb = load4(y + k + 2), ha = load4(h + k), hb = load4(h + k + 2);
        const V4 yr = __builtin_shufflevector(ya, yb, 0, 2, 4, 6), yi = __builtin_shufflevector(ya, yb, 1, 3, 5, 7);
        const V4 hr = __builtin_shufflevector(ha, hb, 0, 2, 4, 6), hi = __builtin_shufflevector(ha, hb, 1, 3, 5, 7);
        const V4 p = hr * hr + hi * hi, g2 = least < p ? p : least;
        const V4 re = (yr * hr + yi * hi) / g2, im = (yi * hr - yr * hi) / g2;
        const V4 a = __builtin_shufflevector(re, im, 0, 4, 1, 5), b = __builtin_shufflevector(re, im, 2, 6, 3, 7);
        store4(z + k, a); store4(z + k + 2, b);
        const V2 n0 = __builtin_convertvector(s2 / __builtin_convertvector(__builtin_shufflevector(g2, g2, 0, 1), D2), V2);
        const V2 n1 = __builtin_convertvector(s2 / __builtin_convertvector(__builtin_shufflevector(g2, g2, 2, 3), D2), V2);
        std::memcpy(nv + k, &n0, 8); std::memcpy(nv + k + 2, &n1, 8);
    }
}

double meanAbs(const float* v, size_t n) {
    typedef int32_t I4 __attribute__((vector_size(16)));
    const I4 noSign = {0x7FFFFFFF, 0x7FFFFFFF, 0x7FFFFFFF, 0x7FFFFFFF};
    double sum = 0;
    size_t i = 0;
    while (i + 16 <= n) {   // pieces short enough for sums in single precision
        V4 a[4] = {};
        for (const size_t e = i + std::min<size_t>(1024, (n - i) / 16 * 16); i < e; i += 16)
            for (int k = 0; k < 4; k++) { I4 x; std::memcpy(&x, v + i + 4 * k, 16); a[k] += (V4)(x & noSign); }
        const V4 t = (a[0] + a[1]) + (a[2] + a[3]);
        sum += (double)(t[0] + t[1] + t[2] + t[3]);
    }
    for (; i < n; i++) sum += std::fabs(v[i]);
    return n ? sum / (double)n : 0;
}
}

// ---------------------------------------------------------------- one layer: cells to transport stream packets

struct LayerDecoder {
    Layer cfg;
    int mode = 3, nc = 0, K = 0, m = 2;
    LayerStats st;
    std::vector<float> branch[6];    // the soft values of each bit: first the ones that wait (the bit interleaving's delay), behind them the new symbol's
    long skipCells = 120;
    bool twoSymbols = false;        // which delay adjustment the transmitter uses for the bit interleaving; flipped after a long run of failures
    bool restart = false;
    bool modelKnown = false;        // packets have decoded with this alignment: failures after that are the channel's (a dropped stretch of signal, a retune), not a different transmitter model
    bool anyGood = false;           // a packet has decoded since the last configure
    int goodRun = 0;
    bool waitFrame = false;         // after a restart: the layer begins again at the next frame
    long holdoff = 0;               // symbols before failures count: the time de-interleaver is still filling with erasures
    std::vector<float> frameLlr;    // the soft values of a frame, m per cell
    size_t framePos = 0;            // how many of them are there
    std::vector<int8_t> window;     // soft values as they were sent: the last ones of the frame before, and the new ones behind them
    dvbt::CleanViterbi clean;
    std::vector<uint8_t> dec, by, di;   // bytes: decoded, waiting for the de-interleaver, behind it
    std::vector<uint8_t> bits;          // one to a byte, from the GPU
    dvbt::ConvInterleaver deint{true};
    uint64_t t = 0;                 // bytes that went through the de-interleaver
    uint64_t u = 0;                 // bytes of the aligned stream (u = 0 starts a frame)
    std::vector<uint8_t> block;     // bytes of the Reed-Solomon block being collected
    std::vector<uint8_t> out;       // decoded packets
    std::deque<std::pair<double, std::vector<uint8_t>>> merged;   // with their position in time (frames)
    uint64_t packetsOut = 0;
    int failStreak = 0;
    float llrScale = 8.f;

    void configure(int mode_, const Layer& l) {
        cfg = l; mode = mode_;
        if (!anyGood) modelKnown = false;   // the last lock decoded nothing: a different transmitter, perhaps
        anyGood = false;
        nc = dataPerSegment(mode) * l.segments;
        K = packetsPerFrame(mode, l);
        m = bitsPerCell(l.mod);
        for (int r = 0; r < m; r++) branch[r].assign((size_t)(120 - kBranchDelay[l.mod][r] + nc), 0.f);
        frameLlr.resize((size_t)kSymbolsPerFrame * (size_t)nc * (size_t)m);
        framePos = 0;
        skipCells = twoSymbols ? 2 * nc : 0;   // the bit interleaving with its delay adjustment takes a whole frame or, in the other model, two symbols
        window.clear(); clean.reset(); by.clear(); out.clear(); merged.clear(); block.clear();
        deint = dvbt::ConvInterleaver(true);
        t = u = 0; packetsOut = 0; failStreak = 0;
        st = LayerStats();
        restart = false;
        goodRun = 0;
        holdoff = 95L * interleavingLength(mode, cfg.ti) + timeInterleaveAdjust(mode, cfg.ti) + 4 * kSymbolsPerFrame;   // the interleavers, the bit delay and the byte delay fill up one after the other
    }

    // Every packet failed for a while: the other bit interleaving delay adjustment may be the one in use. Starts the layer over with it (statistics and
    // the packet position are kept).
    void switchModel() {
        const LayerStats keep = st;
        const uint64_t pos = packetsOut;
        twoSymbols = !twoSymbols;
        configure(mode, cfg);
        st = keep;
        packetsOut = pos;
        waitFrame = true;
        holdoff = 0;
        modelKnown = false;
    }

    void pushSymbol(const cf32* cells, const float* n0, int symIdx) {
        if (waitFrame) { if (symIdx != 0) return; waitFrame = false; }
        if (holdoff > 0) holdoff--;
        DECT2_STAGE("isdbt.demap");
        // a bit is written as far behind the start of its branch as it has to wait; the starts of the branches are then the cells in order
        float* in[6] = {};
        const float* from[6] = {};
        for (int r = 0; r < m; r++) { from[r] = branch[r].data(); in[r] = branch[r].data() + (120 - kBranchDelay[cfg.mod][r]); }
        demapCells(cfg.mod, cells, n0, nc, in);
        if (skipCells > 0) skipCells -= nc;   // whole symbols
        else { joinBits(m, from, nc, frameLlr.data() + framePos); framePos += (size_t)nc * (size_t)m; }
        for (int r = 0; r < m; r++) std::copy(branch[r].begin() + nc, branch[r].end(), branch[r].begin());
        if (framePos == frameLlr.size()) {
            processFrame(frameLlr.data(), framePos);
            framePos = 0;
            if (restart) switchModel();
        }
    }

    void processFrame(const float* llr, size_t n) {
        DECT2_STAGE("isdbt.depuncture");
        const float scale = (float)std::min(40.0, 22.0 / std::max(1e-6, meanAbs(llr, n)));
        llrScale = scale;
        // the soft values in the order they were sent, behind the last ones of the frame before (whole puncturing periods, which a frame has too)
        constexpr size_t L = 192, kKeep = 840;   // steps; 840 is a multiple of every period and of 8
        const size_t per = (size_t)dvbt::CleanViterbi::period(cfg.rate), had = window.size();
        window.resize(had + n);
        dvbt::Viterbi::quantise(llr, n, scale, window.data() + had);
        const size_t steps = window.size() / (per + 1) * per;
        const size_t fromStep = had ? had / (per + 1) * per - L : 0;
        const size_t toStep = steps > L ? steps - L : 0;
        long metric = 0;
        // the GPU Viterbi gives the exact CPU decoder's bits and metric (viterbi_gpu test); Auto stays on the CPU (measured 5 to 15 times slower on the GPU, GPU-AUDIT-3.7.md): only when GPU is chosen
        static const bool noGpu = getenv("DECT2_NOGPU") != nullptr;
        const int gm = gpupol::liveMode(gpupol::IsdbT);
        bool gpu = !noGpu && gm == 1 && GpuViterbi::instance().available();
        if (gpu) {
            std::vector<int8_t> pairs(2 * steps + 2 * per + 16);
            pairs.resize(dvbt::Viterbi::spread(window.data(), window.size(), cfg.rate, 0, pairs.data()));
            gpu = GpuViterbi::instance().decode(pairs, bits, &metric);
        }
        size_t decided = steps;   // the steps the metric is of
        gpupol::reportGpu(gpupol::IsdbT, gpu);
        if (gpu) {
            clean.reset();
            dec.clear();
            for (size_t i = fromStep; i + 8 <= toStep; i += 8) { unsigned c = 0; for (size_t j = 0; j < 8; j++) c = (c << 1) | bits[i + j]; dec.push_back((uint8_t)c); }
        } else {
            clean.decode(window.data(), window.size(), cfg.rate, fromStep, toStep, dec, &metric);
            decided = toStep > fromStep ? toStep - fromStep : 0;
        }
        st.viterbiMargin = decided ? (double)metric / (double)(decided * 2 * 22) : 0;
        window.erase(window.begin(), window.end() - (ptrdiff_t)std::min(window.size(), kKeep / per * (per + 1)));
        DECT2_STAGE("isdbt.bytes");
        // byte de-interleaving, energy dispersal removal, Reed-Solomon (a frame is a whole number of packets, so all the pieces are whole bytes)
        by.insert(by.end(), dec.begin(), dec.end());
        const size_t nb = by.size() / 12 * 12;
        if (!nb) return;
        di.resize(nb);
        deint.process(by.data(), di.data(), nb);
        by.erase(by.begin(), by.begin() + (ptrdiff_t)nb);
        size_t i = 0;
        const uint64_t frame = (uint64_t)K * 204;
        if (t < frame) { i = (size_t)std::min<uint64_t>(nb, frame - t); }   // the byte interleaving and its delay adjustment take one frame: the output before it is empty memory
        t += nb;
        // whole stretches up to the end of a packet: byte 0 of a frame stands alone in front, the packet 1 .. 203 and the sync byte of the next
        const uint8_t* const seq = prbsBytes();
        while (i < nb) {
            const size_t want = u < 203 ? (size_t)(203 - u) : 204 - block.size(), n = std::min(want, nb - i);
            if (u >= 203) {
                size_t at = (size_t)(u % frame), q = at % kPrbsLen;
                const size_t old = block.size();
                block.resize(old + n);
                for (size_t k = 0; k < n; k++) {
                    block[old + k] = (u + k) % 204 == 203 ? di[i + k] : (uint8_t)(di[i + k] ^ seq[q]);
                    if (++q == kPrbsLen) q = 0;
                    if (++at == frame) { at = 0; q = 0; }
                }
            }
            u += n; i += n;
            if (block.size() == 204) { finishBlock(); block.clear(); if (restart) return; }
        }
    }

    void finishBlock() {
        DECT2_STAGE("isdbt.rs");
        const bool syncOk = block[0] == 0x47;
        const int r = dvbt::rsDecode(block.data());
        st.packets++;
        uint8_t pkt[188];
        std::memcpy(pkt, block.data(), 188);
        if (r < 0) { st.rsFailed++; pkt[1] |= 0x80; goodRun = 0; ++failStreak; if (failStreak >= kSwitchAfter && !modelKnown && holdoff <= 0) restart = true; }
        else { if (r == 0) st.rsClean++; else st.rsCorrected++; failStreak = 0; anyGood = true; if (++goodRun >= 32) modelKnown = true; }
        st.synced = failStreak < 8 && (r >= 0 || syncOk);
        out.insert(out.end(), pkt, pkt + 188);
        packetsOut++;
        // position of the packet in time: packets per frame K, the packet ends at (n + 1) / K frames
        merged.emplace_back((double)packetsOut / (double)K, std::vector<uint8_t>(pkt, pkt + 188));
    }
};

// ---------------------------------------------------------------- demodulator

struct Demod::Impl {
    Params p;
    int mode = 3, cps = 0, dps = 0, K = 0, N = 0, kEdge = 0, posEdge = kSegments - 1;
    // the carrier just above a run of synchronous segments that is a known pilot: the pilot above the band, or (ISDB-TSB, where a run can be a
    // single segment) the continual pilot that starts a differential segment; 0 when there is none
    int runTopPilot(int p1) const {
        if (p1 == posEdge) return kEdge;
        if (p.tsb && p1 + 1 < kSegments) { const int s = kSegmentAtPosition[p1 + 1]; if (seg[s].layer >= 0 && seg[s].diff) return (p1 + 1) * cps; }
        return 0;
    }
    SegmentInfo seg[kSegments];
    LayerDecoder layer[3];
    double tau0 = 0;
    bool started = false;
    uint64_t symbols = 0;
    // channel estimation, one grid per run of synchronous segments
    static constexpr int kHist = 5;
    struct Run {
        int p0, p1; std::vector<cf32> grid; std::vector<uint8_t> gv; std::vector<cf32> H; int filled = 0; std::complex<double> lag{0, 0};
        // time direction (as the DVB-T receiver): the last two raw pilots of each grid point (noise and Doppler statistics, tracking reference),
        // how many pilots the time average has seen, the last kHist averaged estimates and their symbols, the pilot above the band per symbol,
        // and the delay window of the channel once it is known
        std::vector<cf32> raw1, raw2; std::vector<uint8_t> rawN; std::vector<uint16_t> cnt;
        // the grid points g with the same g % 4 get their pilots in the same symbols: one list of times for each of the four, a ring of kHist
        // rows of estimates (the point g is at g / 4 of a row), the oldest at histAt
        std::vector<cf32> hv; int64_t ht[4][kHist]; int histAt[4] = {}; size_t row = 0;
        int slot(int c, int j) const { return (histAt[c] + j) % kHist; }
        const cf32* hist(int c, int j) const { return &hv[(size_t)(c * kHist + slot(c, j)) * row]; }
        int64_t histTime(int c, int j) const { return ht[c][slot(c, j)]; }
        void forgetHist() { for (auto& c : ht) std::fill_n(c, kHist, (int64_t)-1); }
        std::vector<int> dataK[4];   // the data carriers by symIdx % 4
        std::deque<std::pair<int64_t, cf32>> edge;
        bool dlyKnown = false; double dlyRel = 0, dlyHalf = 0;
    };
    std::vector<Run> runs;
    GridInterpolator interp, interpN;
    // ---- channel estimation in time. Every grid point (every third carrier) gets a scattered pilot every fourth symbol. The symbol kTiDelay
    // back has two estimates on each grid point before it and two after it: its channel is a cubic through them instead of the newest pilot,
    // which for a moving receiver is up to three symbols (3.4 ms in mode 3) stale: at 10 Hz Doppler an error of about -20 dB, an error floor
    // for 64-QAM 3/4 in TU6 fading. In a still channel the pilots are averaged over time with a gain chosen from how fast the channel moves
    // against the noise, and once the delay spread is known the frequency interpolator passes only that window (less noise in the estimate).
    static constexpr int kTiDelay = 8;
    struct Pend { std::vector<cf32> Y; int symIdx = 0; int64_t t = 0; };
    std::deque<Pend> pend;
    std::vector<Pend> pendSpare;
    std::vector<cf32> prevOut;            // the last symbol that went to the equaliser (differential segments)
    bool prevOutValid = false;
    double ceD1 = 0, ceD2 = 0, ceAlpha = 1;
    long ceStats = 0;
    int64_t outCount = 0;
    std::vector<cf32> scrG, scrHw;
    double cohAvg = 0; int cohBad = 0; bool jumped = false; int64_t gridAt = 4;
    std::vector<cf32> winGrid; bool pathsKnown = false; double pathLo = 0, pathHi = 0;   // the window's placement (isdbt_rx.cpp)
    const bool ceNoTi = ofdm::envOn("DECT2_ISDBT_NOTI");   // A/B tests only: the newest pilot per grid point, no averaging, full delay window (as 3.9)
    std::vector<cf32> prevY;
    bool prevValid = false;
    double sigma2 = 1e-3, snr = 0;
    ofdm::CarrierInterference carrierErase;   // erases carriers hit by a narrowband interferer (coherent segments)
    const bool flatN0 = ofdm::envOn("DECT2_OFDM_FLAT_N0");   // A/B tests only: no channel-state weighting
    // common phase and phase ramp (timing) of the symbols against the pilots, as running totals so that nothing has to be unwrapped
    double accPhi = 0, accSlope = 0;
    bool trackOn = true;
    std::vector<int> cpK;                 // carriers with a constant pilot: continual pilots of differential segments and the last carrier
    std::vector<cf32> cpRef;
    bool cpRefValid = false;
    std::vector<cf32> Yd;                 // the symbol after the correction
    std::vector<cf32> pilotShow;
    bool haveTmcc = false;
    uint8_t tmccBits[2][kSymbolsPerFrame] = {};            // [0] differential segments, [1] synchronous ones
    std::vector<std::pair<int, int>> tmccCar;              // (carrier, 0 differential / 1 synchronous)
    std::vector<cf32> eq;
    // the values of a symbol and their noise variance by carrier (meaningless on pilots); segHas: the segment has some
    std::vector<cf32> val;
    std::vector<float> nv;
    bool segHas[kSegments] = {};
    std::vector<uint16_t> carOf[4];       // the data carriers for each symIdx % 4: dps per segment (by segment number)
    bool anyDiff = false;                 // there are differential segments
    // Frequency and time de-interleaving of one layer. Cells whose number is the same modulo 96 wait equally long, whatever their segment: they lie
    // side by side in one row, so that a symbol exchanges 96 whole rows instead of thousands of cells, each in a delay line of its own.
    static constexpr int kDelays = 96;
    struct Interleaver {
        int width = 0;                    // cells of a row
        std::vector<uint16_t> from[4];    // for each symIdx % 4, kDelays rows: the carrier the cell comes from
        std::vector<cf32> v;              // the delay lines one behind the other, whole rows
        std::vector<float> n;
        size_t start[kDelays] = {}, len[kDelays] = {}, pos[kDelays] = {};   // in rows
    };
    Interleaver ti[3];
    std::vector<double> mergedLastFrac;

    // ---- the layer decoders (demapping, de-interleaving, Viterbi, Reed-Solomon) run on a worker thread of their own, one symbol per job in
    // order; the front end above hands over the cells and goes on. What the receiver reads (packets, merged packets, statistics) is what the
    // worker has published after each job. DECT2_ISDBT_THREADS=0 runs the jobs in the calling thread instead.
    struct Job { std::vector<cf32> cells[3]; std::vector<float> nn[3]; int symIdx = 0; };
    struct Published { std::vector<uint8_t> out; std::deque<std::pair<double, std::vector<uint8_t>>> merged; uint64_t packetsOut = 0; int K = 1; LayerStats st; };
    static constexpr size_t kKeepOut = 16u << 20;   // bytes of per-layer packets kept for takePackets()
    static constexpr size_t kJobs = 256;    // more than a frame's burst of decoding (about 30 symbols) needs
    std::vector<Job> jobs;
    size_t produced = 0, consumed = 0;      // jobs handed over / finished (guarded by qm)
    std::mutex qm;
    std::condition_variable cvWork, cvSpace;
    bool stopWorker = false;
    std::thread worker;
    bool threaded = true;
    int ncOf[3] = {0, 0, 0};                // cells per symbol of each layer (the front end's copy: the worker owns layer[])
    bool usedL[3] = {false, false, false};
    std::mutex mu;                          // guards pub
    Published pub[3];
    mutable LayerStats statSnap[3];
    std::vector<uint8_t> carryOut;          // merged packets released by a reconfiguration, for the next takeMerged
    size_t mergeInto(std::vector<uint8_t>& out);

    Impl() {
        const char* e = getenv("DECT2_ISDBT_THREADS");
        threaded = !(e && e[0] == '0') && std::thread::hardware_concurrency() > 1;
    }
    ~Impl() {
        if (worker.joinable()) { { std::lock_guard<std::mutex> g(qm); stopWorker = true; } cvWork.notify_all(); worker.join(); }
    }
    void publish() {
        std::lock_guard<std::mutex> g(mu);
        for (int li = 0; li < 3; li++) {
            if (!usedL[li]) continue;
            LayerDecoder& l = layer[li];
            Published& P = pub[li];
            P.out.insert(P.out.end(), l.out.begin(), l.out.end());
            l.out.clear();
            // only the merged output is read by the receiver: keep the per-layer packets for takePackets() within a bound, not for ever
            if (P.out.size() > kKeepOut) P.out.erase(P.out.begin(), P.out.begin() + (long)((P.out.size() - kKeepOut / 2) / 188 * 188));
            for (auto& m : l.merged) P.merged.push_back(std::move(m));
            l.merged.clear();
            P.packetsOut = l.packetsOut; P.K = l.K; P.st = l.st;
        }
    }
    void runJob(Job& j) {
        for (int li = 0; li < 3; li++) if (usedL[li]) layer[li].pushSymbol(j.cells[li].data(), j.nn[li].data(), j.symIdx);
        publish();
    }
    void workerLoop() {
        std::unique_lock<std::mutex> lk(qm);
        for (;;) {
            cvWork.wait(lk, [&] { return stopWorker || consumed != produced; });
            if (consumed == produced) return;   // stopping, and nothing is left
            Job& j = jobs[consumed % kJobs];
            lk.unlock();
            runJob(j);
            lk.lock();
            consumed++;
            cvSpace.notify_all();
        }
    }
    Job& acquire() {   // a free job slot to fill
        if (jobs.empty()) jobs.resize(kJobs);
        if (threaded) {
            std::unique_lock<std::mutex> lk(qm);
            cvSpace.wait(lk, [&] { return produced - consumed < kJobs; });
            if (produced == consumed) produced = consumed = 0;   // nothing waits: the first job again, which is still in the cache, not one after the other
        }
        return jobs[produced % kJobs];
    }
    void submit(Job& j) {
        if (!threaded) { runJob(j); produced++; consumed++; return; }
        {
            std::lock_guard<std::mutex> g(qm);
            if (!worker.joinable()) worker = dect2::namedThread("onair-isdbt", [this] { workerLoop(); });
            produced++;
        }
        cvWork.notify_one();
    }
    void drain() {   // everything handed over is decoded and published
        if (!threaded) return;
        std::unique_lock<std::mutex> lk(qm);
        cvSpace.wait(lk, [&] { return consumed == produced; });
    }

    void configure(const Params& pp) {
        drain();   // the worker is idle from here on
        mergeInto(carryOut);   // what the receiver would already have taken before the layers start again
        p = pp; mode = p.mode;
        cps = carriersPerSegment(mode); dps = dataPerSegment(mode); K = totalCarriers(mode); N = fftN(mode) / tsbDecimation(p.tsb);
        kEdge = edgeCarrier(mode, p.tsb); posEdge = lastPosition(p.tsb);
        carrierErase.reset(K);
        segmentLayout(p, seg);
        for (int i = 0; i < 3; i++) {
            if (p.layer[i].used()) layer[i].configure(mode, p.layer[i]); else layer[i] = LayerDecoder();
            usedL[i] = p.layer[i].used();
            ncOf[i] = layer[i].nc;
            std::lock_guard<std::mutex> g(mu);
            pub[i] = Published();
            pub[i].K = layer[i].K;
        }
        haveTmcc = false;
        tmccCar.clear();
        for (int pos = 0; pos < kSegments; pos++) {
            const int s = kSegmentAtPosition[pos];
            if (seg[s].layer < 0) continue;
            for (int k : tmccCarrierList(mode, pos, seg[s].diff)) tmccCar.push_back({k, seg[s].diff ? 0 : 1});
        }
        started = false; symbols = 0; prevValid = false; sigma2 = 1e-3;
        for (auto& pe : pend) pendSpare.push_back(std::move(pe));
        pend.clear(); prevOutValid = false; ceD1 = ceD2 = 0; ceAlpha = 1; ceStats = 0; outCount = 0;
        accPhi = accSlope = 0; cpRefValid = false; winGrid.clear(); pathsKnown = false; cohAvg = 0; cohBad = 0; jumped = false; gridAt = 4;
        cpK.clear();
        for (int pos = 0; pos < kSegments; pos++) {
            const int s = kSegmentAtPosition[pos];
            if (seg[s].layer >= 0 && seg[s].diff) cpK.push_back(pos * cps);
        }
        cpK.push_back(kEdge);
        cpRef.assign(cpK.size(), cf32(1, 0));
        // runs of adjacent synchronous segments in frequency order
        runs.clear();
        for (int pos = 0; pos < kSegments;) {
            const int s = kSegmentAtPosition[pos];
            if (seg[s].layer >= 0 && !seg[s].diff) {
                int q = pos;
                while (q + 1 < kSegments && seg[kSegmentAtPosition[q + 1]].layer >= 0 && !seg[kSegmentAtPosition[q + 1]].diff) q++;
                Run r; r.p0 = pos; r.p1 = q;
                const int carriers = (q - pos + 1) * cps + (runTopPilot(q) ? 1 : 0);
                r.grid.assign((size_t)(carriers + 2) / 3, cf32(0, 0));
                r.gv.assign(r.grid.size(), 0);
                r.raw1.assign(r.grid.size(), cf32(0, 0)); r.raw2 = r.raw1; r.rawN.assign(r.grid.size(), 0); r.cnt.assign(r.grid.size(), 0);
                r.row = (r.grid.size() + 3) / 4; r.hv.assign(r.row * 4 * kHist, cf32(0, 0)); r.forgetHist();
                runs.push_back(std::move(r));
                pos = q + 1;
            } else pos++;
        }
        val.assign((size_t)K, cf32(0, 0));
        nv.assign(val.size(), kErasure);
        configureInterleavers();
    }

    void configureInterleavers() {
        const uint16_t* rnd = mode == 1 ? tables::kRandomizing1 : mode == 2 ? tables::kRandomizing2 : tables::kRandomizing3;
        // frequency de-interleaving: in[] is the cell of val that belongs at each place, segment by segment
        anyDiff = false;
        for (int sp = 0; sp < 4; sp++) {
            std::vector<uint8_t> roles((size_t)cps);
            carOf[sp].clear();
            for (int s = 0; s < kSegments; s++) {
                const bool diff = seg[s].layer >= 0 && seg[s].diff;
                anyDiff |= diff;
                segmentRoles(mode, s, diff, sp, roles.data());
                for (int i = 0; i < cps; i++) if (roles[(size_t)i] == kData) carOf[sp].push_back((uint16_t)(positionOfSegment(s) * cps + i));
            }
            for (auto& r : runs) {
                r.dataK[sp].clear();
                for (int pos = r.p0; pos <= r.p1; pos++) { const auto at = carOf[sp].begin() + kSegmentAtPosition[pos] * dps; r.dataK[sp].insert(r.dataK[sp].end(), at, at + dps); }
            }
        }
        std::vector<uint16_t> in((size_t)(kSegments * dps), 0);
        for (int g = 0; g < 3; g++) {
            std::vector<int> members;
            for (int s = 0; s < kSegments; s++) if (seg[s].layer >= 0 && seg[s].group == g) members.push_back(s);
            const int n = (int)members.size();
            for (int k = 0; k < n; k++) for (int i = 0; i < dps; i++) {
                const int ii = (i + k) % dps, idx = g == 0 ? ii : ii * n + k;   // the partial reception segment is not interleaved with others; the rotation by k, then the cells of all members in turn
                const int to = g == 0 ? members[(size_t)k] : members[(size_t)(idx / dps)];
                in[(size_t)(to * dps + idx % dps)] = (uint16_t)(members[(size_t)k] * dps + rnd[i]);
            }
        }
        for (int li = 0, first = 0; li < 3; li++) {
            Interleaver& t = ti[li];
            t = Interleaver();
            if (!p.layer[li].used()) continue;
            t.width = ncOf[li] / kDelays;
            const int I = interleavingLength(mode, p.layer[li].ti);
            size_t rows = 0;
            for (int q = 0; q < kDelays; q++) { t.start[q] = rows; t.len[q] = (size_t)I * (size_t)(95 - (q * 5) % 96); rows += t.len[q]; }
            t.v.assign(rows * (size_t)t.width, cf32(0, 0));
            t.n.assign(rows * (size_t)t.width, kErasure);
            for (int sp = 0; sp < 4; sp++) t.from[sp].resize((size_t)ncOf[li]);
            for (int sp = 0; sp < 4; sp++) for (int q = 0; q < kDelays; q++) for (int r = 0; r < t.width; r++) t.from[sp][(size_t)(q * t.width + r)] = carOf[sp][in[(size_t)(first * dps + r * kDelays + q)]];
            first += p.layer[li].segments;
        }
    }
    // one symbol: the oldest row of each delay line goes out, the new cells take its place
    void deinterleave(Interleaver& t, int sp, cf32* out, float* outN) {
        const int w = t.width;
        const cf32* const vi = val.data();
        const float* const ni = nv.data();
        for (int q = 0; q < kDelays; q++) {
            const uint16_t* const from = &t.from[sp][(size_t)(q * w)];
            cf32* const o = out + q;
            float* const on = outN + q;
            if (!t.len[q]) { for (int r = 0; r < w; r++) { o[r * kDelays] = vi[from[r]]; on[r * kDelays] = ni[from[r]]; } continue; }
            const size_t at = (t.start[q] + t.pos[q]) * (size_t)w;
            cf32* const v = &t.v[at];
            float* const n = &t.n[at];
            for (int r = 0; r < w; r++) { o[r * kDelays] = v[r]; v[r] = vi[from[r]]; }
            for (int r = 0; r < w; r++) { on[r * kDelays] = n[r]; n[r] = ni[from[r]]; }
            if (++t.pos[q] == t.len[q]) t.pos[q] = 0;
        }
    }

    // pilot values of the carriers with constant pilots
    cf32 cpPilot(int k) const {
        if (k == kEdge) return cf32(edgeCarrierValue(mode, p.tsb), 0);
        const int pos = k / cps;
        return cf32(pilotValue(prbsW(mode, kSegmentAtPosition[pos])[0]), 0);
    }

    struct Point { int k; cf32 r; bool decided; };   // against a pilot or a known bit of the TMCC
    std::vector<Point> pts;
    void track(const cf32* Yraw, int symIdx) {
        DECT2_STAGE("isdbt.track");
        const int kc = K / 2;
        const int sp = symIdx % 4;
        // the symbol with the correction of the one before; the points are what is left against the pilots, weighted by their power
        Yd.resize((size_t)K);
        dsp::spin(Yraw, Yd.data(), (size_t)K, accSlope * kc - accPhi, -accSlope);
        pts.clear();
        auto collect = [&](int k, cf32 z, cf32 ref, bool decided = false) {
            const cf32 r(z.real() * ref.real() + z.imag() * ref.imag(), z.imag() * ref.real() - z.real() * ref.imag());
            if (std::norm(r) < 1e-24f) return;
            pts.push_back({k, r, decided});
        };
        for (auto& r : runs) {
            if (r.filled < 4) continue;
            const int k0 = r.p0 * cps;
            for (int pos = r.p0; pos <= r.p1; pos++) {
                const auto& w = prbsW(mode, kSegmentAtPosition[pos]);
                for (int i = 3 * sp; i < cps; i += 12) {
                    const int k = pos * cps + i;
                    // against the same pilot four symbols ago (the equaliser's estimate belongs to a symbol kTiDelay back)
                    const size_t g = (size_t)(k - k0) / 3;
                    if (r.rawN[g]) collect(k, Yd[(size_t)k] / pilotValue(w[(size_t)i]), r.raw1[g]);
                }
            }
        }
        // the TMCC carriers: their sign flips are known once the TMCC is decoded, so against the preceding symbol they are pilots at fixed places
        if (haveTmcc && prevValid && symIdx >= 17)
            for (const auto& tc : tmccCar) collect(tc.first, Yd[(size_t)tc.first], prevY[(size_t)tc.first] * (tmccBits[tc.second][symIdx] ? -1.f : 1.f), true);
        if (cpRefValid && runs.empty()) for (size_t j = 0; j < cpK.size(); j++) {
            // a continual pilot that belongs to a differential segment (or the last carrier)
            const int k = cpK[j];
            if (k == kEdge || (seg[kSegmentAtPosition[k / cps]].diff)) collect(k, Yd[(size_t)k] / cpPilot(k), cpRef[j]);
        }
        // Samples lost inside the symbol turn the pilots by many whole turns across the band: nothing agrees with the pilots of four symbols ago any
        // more. The phase is held, and the second symbol like that starts the channel estimate and the window's placement again.
        {
            std::complex<double> s(0, 0); double w = 0;
            for (auto& q : pts) if (!q.decided) { s += std::complex<double>(q.r); w += std::sqrt(std::norm(q.r)); }
            if (w > 0) {
                const double coh = std::abs(s) / w;
                if (coh < 0.3 && cohAvg > 0.6) {
                    pts.clear();
                    if (++cohBad == 2) {
                        for (auto& r : runs) {
                            std::fill(r.cnt.begin(), r.cnt.end(), (uint16_t)0); std::fill(r.rawN.begin(), r.rawN.end(), (uint8_t)0); r.forgetHist();
                            r.filled = 0; r.lag = {0, 0}; r.dlyKnown = false; r.edge.clear();
                        }
                        pathsKnown = false; jumped = true; cohBad = 0; gridAt = outCount + kTiDelay + 4;
                    }
                } else { cohBad = 0; cohAvg += 0.1 * (coh - cohAvg); }
            }
        }
        if (!pts.empty()) {
            std::complex<double> sum(0, 0);
            // the TMCC carriers' expected flips come from the last decoded TMCC word, which a change of the signalling (a parameter switch, its
            // countdown) makes wrong: a point that lies the wrong way round is such a bit and is left out, so that it cannot pull the
            // tracking away and with it the TMCC that would bring the new word
            {
                std::complex<double> ps(0, 0);
                for (auto& q : pts) if (!q.decided) ps += std::complex<double>(q.r);
                if (std::abs(ps) > 0) {
                    pts.erase(std::remove_if(pts.begin(), pts.end(), [&](const Point& q) { return q.decided && q.r.real() * ps.real() + q.r.imag() * ps.imag() < 0; }), pts.end());
                }
            }
            for (auto& q : pts) sum += std::complex<double>(q.r);
            const double phi0 = std::arg(sum);
            double Sw = 0, Sx = 0, Sy = 0, Sxx = 0, Sxy = 0;
            const float ur = (float)std::cos(phi0), ui = (float)std::sin(phi0);
            for (auto& q : pts) {
                const double d = fastAtan2(q.r.imag() * ur - q.r.real() * ui, q.r.real() * ur + q.r.imag() * ui), w = std::sqrt(std::norm(q.r));
                const double x = (double)(q.k - kc);
                Sw += w; Sx += w * x; Sy += w * d; Sxx += w * x * x; Sxy += w * x * d;
            }
            double dSlope = 0, dPhi = phi0;
            const double det = Sw * Sxx - Sx * Sx;
            if (pts.size() >= 6 && det > 1e-12 * Sw * Sw) { dSlope = (Sw * Sxy - Sx * Sy) / det; dPhi = phi0 + (Sy - dSlope * Sx) / Sw; }
            accPhi += dPhi; accSlope += dSlope;
            dsp::spin(Yd.data(), Yd.data(), (size_t)K, dSlope * kc - dPhi, -dSlope);
        }
        for (size_t j = 0; j < cpK.size(); j++) {
            const int k = cpK[j];
            const cf32 v = Yd[(size_t)k] / cpPilot(k);
            cpRef[j] = cpRefValid ? cpRef[j] * 0.85f + v * 0.15f : v;
        }
        cpRefValid = true;
    }

    // the time-averaged estimate of grid point g of run r at symbol m: a cubic through the two estimates before m and the two after it, a line
    // where fewer are known, the newest where nothing follows (as dvbt_rx.cpp timeInterp)
    cf32 timeInterp(const Run& r, size_t g, int64_t m) const {
        cf32 hv[kHist]; int64_t ht[kHist];
        for (int j = 0; j < kHist; j++) { hv[j] = r.hist((int)(g % 4), j)[g / 4]; ht[j] = r.histTime((int)(g % 4), j); }
        int j1 = -1;   // the first estimate after m
        for (int j = 0; j < kHist; j++) if (ht[j] >= 0 && ht[j] > m) { j1 = j; break; }
        if (j1 < 0) return r.grid[g];
        if (j1 == 0 || ht[j1 - 1] < 0) return hv[j1];
        if (j1 >= 2 && j1 + 1 < kHist && ht[j1 - 2] >= 0 && ht[j1 + 1] >= 0) {
            const double t[4] = {(double)ht[j1 - 2], (double)ht[j1 - 1], (double)ht[j1], (double)ht[j1 + 1]};
            std::complex<double> acc = 0;
            for (int a = 0; a < 4; a++) {
                double w = 1;
                for (int b = 0; b < 4; b++) if (b != a) w *= ((double)m - t[b]) / (t[a] - t[b]);
                const cf32 v = hv[j1 - 2 + a];
                acc += std::complex<double>(v.real(), v.imag()) * w;
            }
            return cf32((float)acc.real(), (float)acc.imag());
        }
        const double f = (double)(m - ht[j1 - 1]) / (double)(ht[j1] - ht[j1 - 1]);
        return hv[j1 - 1] + (hv[j1] - hv[j1 - 1]) * (float)f;
    }
    // timeInterp for the grid points c, c + 4, ... of a run. The usual case: the pilots of a grid point come every four symbols, m lies between
    // the second and the third of the last four or the first four, and the weights of the cubic depend only on how far behind the second it is
    void interpPoints(const Run& r, int c, int64_t m, std::vector<cf32>& out) const {
        static const struct Weights { float w[4][4]; Weights() { for (int d = 0; d < 4; d++) for (int a = 0; a < 4; a++) { double v = 1; for (int b = 0; b < 4; b++) if (b != a) v *= (4.0 + d - 4 * b) / (4.0 * (a - b)); w[d][a] = (float)v; } } } W;
        const int j = r.histTime(c, 2) > m ? 0 : 1;
        const int64_t t0 = r.histTime(c, j), t1 = r.histTime(c, j + 1), t2 = r.histTime(c, j + 2), t3 = r.histTime(c, j + 3), d = m - t1;
        size_t g = (size_t)c;
        if (!(t0 < 0 || d < 0 || d > 3 || t1 - t0 != 4 || t2 - t1 != 4 || t3 - t2 != 4)) {
            const float* const w = W.w[d];
            const cf32 *const h0 = r.hist(c, j), *const h1 = r.hist(c, j + 1), *const h2 = r.hist(c, j + 2), *const h3 = r.hist(c, j + 3);
            for (size_t i = 0; g + 4 < out.size(); g += 8, i += 2) {   // two points at a time
                const V4 v = (load4(h0 + i) * w[0] + load4(h1 + i) * w[1]) + (load4(h2 + i) * w[2] + load4(h3 + i) * w[3]);
                out[g] = cf32(v[0], v[1]); out[g + 4] = cf32(v[2], v[3]);
            }
        }
        for (; g < out.size(); g += 4) out[g] = timeInterp(r, g, m);
    }
    // the pilot above the band (a pilot in every symbol) at symbol m: the mean of the symbols m - 1 .. m + 1
    cf32 edgeAt(const Run& r, int64_t m, cf32 fallback) const {
        cf32 s(0, 0); int n = 0;
        for (const auto& e : r.edge) if (e.first >= m - 1 && e.first <= m + 1) { s += e.second; n++; }
        return n ? s / (float)n : fallback;
    }

    void pushSymbol(const cf32* Yraw, int symIdx) {
        symbols++;
        const cf32* Y;
        if (trackOn) { track(Yraw, symIdx); Y = Yd.data(); } else Y = Yraw;
        DECT2_STAGE("isdbt.chanest");
        const int sp = symIdx % 4;
        const int64_t now = (int64_t)symbols;
        // ---- the scattered pilots of this symbol refresh a quarter of each run's grid
        double d1 = 0, d2 = 0; long n1 = 0, n2 = 0;
        for (auto& r : runs) {
            const int k0 = r.p0 * cps;
            const int top = runTopPilot(r.p1);
            const int carriers = (r.p1 - r.p0 + 1) * cps + (top ? 1 : 0);
            const int oldest = r.histAt[sp];
            cf32* const newest = &r.hv[(size_t)(sp * kHist + oldest) * r.row];
            r.ht[sp][oldest] = now;
            r.histAt[sp] = (oldest + 1) % kHist;
            for (int pos = r.p0; pos <= r.p1; pos++) {
                const int s = kSegmentAtPosition[pos];
                const auto& w = prbsW(mode, s);
                for (int i = 3 * sp; i < cps; i += 12) {
                    const int k = pos * cps + i;
                    const size_t g = (size_t)(k - k0) / 3;
                    const cf32 v = Y[k] / pilotValue(w[(size_t)i]);
                    // the same pilot four and eight symbols ago: noise (twice) plus how far the channel moved
                    if (r.rawN[g] >= 1) { d1 += std::norm(v - r.raw1[g]); n1++; }
                    if (r.rawN[g] >= 2) { d2 += std::norm(v - r.raw2[g]); n2++; }
                    r.raw2[g] = r.raw1[g]; r.raw1[g] = v; if (r.rawN[g] < 2) r.rawN[g]++;
                    if (ceNoTi || r.cnt[g] == 0) { r.grid[g] = v; r.cnt[g] = 1; }
                    else {
                        r.cnt[g] = (uint16_t)std::min(1000, r.cnt[g] + 1);
                        const float a = (float)std::max(ceAlpha, 1.0 / r.cnt[g]);
                        r.grid[g] += a * (v - r.grid[g]);
                    }
                    newest[g / 4] = r.grid[g];   // g % 4 is sp
                    r.gv[g] = 1;
                }
            }
            if (top) {
                const cf32 v = Y[top] / cpPilot(top);
                r.grid[(size_t)(carriers - 1) / 3] = v;
                r.edge.push_back({now, v});
                while (r.edge.size() > (size_t)(2 * kTiDelay + 4)) r.edge.pop_front();
            }
            if (r.filled < 4) r.filled++;
            if (r.filled < 4) continue;
            // the delay of the channel (the phase slope of the pilot grid), so that the interpolator sees a nearly flat grid and the ends of the run are
            // extended correctly; averaged over a few symbols
            {
                std::complex<double> c(0, 0);
                for (size_t g = 0; g + 1 < r.grid.size(); g++) c += std::complex<double>(r.grid[g + 1].real(), r.grid[g + 1].imag()) * std::conj(std::complex<double>(r.grid[g].real(), r.grid[g].imag()));
                const double m = std::abs(c);
                if (m > 0) c /= m;
                r.lag = r.lag == std::complex<double>(0, 0) ? c : 0.85 * r.lag + 0.15 * c;
            }
        }
        // ---- noise and the speed of the channel: E|p - p(-4)|^2 = 2 r + q and E|p - p(-8)|^2 = 2 r + 4 q for a channel that changes smoothly
        // (r: the noise of one pilot, q: the channel's change between two pilots of a grid point). The old estimate, half the first, counted the
        // Doppler as noise. The averaging gain a: its noise r a / (2 - a), its lag behind a moving channel q ((1 - a) / a)^2 (dvbt_rx.cpp).
        if (n1 > 0) {
            const double s2old = std::max(1e-9, 0.5 * d1 / (double)n1 * (16.0 / 9.0) * kNoiseCal);
            if (ceNoTi || n2 == 0) { if (ceStats < 8 || ceNoTi) sigma2 = 0.9 * sigma2 + 0.1 * s2old; }
            else {
                d1 /= (double)n1; d2 /= (double)n2;
                if (ceStats == 0) { ceD1 = d1; ceD2 = d2; } else { ceD1 += 0.08 * (d1 - ceD1); ceD2 += 0.08 * (d2 - ceD2); }
                ceStats++;
                if (ceStats >= 8) {
                    const double rr = std::max(1e-12, (4 * ceD1 - ceD2) / 6), q = std::max(0.0, (ceD2 - ceD1) / 3);
                    double best = 1, bestE = 1e300;
                    for (int i = 1; i <= 20; i++) {
                        const double a = i / 20.0;
                        const double e = q * ((1 - a) / a) * ((1 - a) / a) + rr * a / (2 - a);
                        if (e < bestE) { bestE = e; best = a; }
                    }
                    ceAlpha = std::max(1.0 / 10, best);
                    sigma2 = 0.9 * sigma2 + 0.1 * std::max(1e-9, rr * (16.0 / 9.0) * kNoiseCal);
                } else sigma2 = 0.9 * sigma2 + 0.1 * s2old;
            }
        }
        if (runs.empty() && cpRefValid) {
            double noiseAcc = 0; long noiseCnt = 0;
            for (size_t j = 0; j + 1 < cpK.size(); j++) { noiseAcc += std::norm(Y[(size_t)cpK[j]] / cpPilot(cpK[j]) - cpRef[j]); noiseCnt++; }
            noiseAcc *= 1.2;
            if (noiseCnt > 0) sigma2 = 0.9 * sigma2 + 0.1 * std::max(1e-9, noiseAcc / (double)noiseCnt * (16.0 / 9.0) * kNoiseCal);
        }
        if (runs.empty() && sigma2 > 0) {   // without scattered pilots: the signal power of all carriers against the noise from the continual pilots
            double pw = 0; long n = 0;
            for (int k = firstPosition(p.tsb) * cps; k <= kEdge; k += 5) { pw += std::norm(Y[k]); n++; }
            if (n) snr = 10 * std::log10(std::max(1e-9, (pw / (double)n - sigma2) / sigma2));
        }
        prevY.assign(Y, Y + K);   // the tracking's reference for the TMCC carriers
        prevValid = true;
        // ---- the symbol goes to the equaliser kTiDelay symbols later, when its channel can be interpolated in time
        Pend pe;
        if (!pendSpare.empty()) { pe = std::move(pendSpare.back()); pendSpare.pop_back(); }
        pe.Y.assign(Y, Y + K); pe.symIdx = symIdx; pe.t = now;
        pend.push_back(std::move(pe));
        const int64_t upTo = now - (ceNoTi ? 0 : kTiDelay);
        while (!pend.empty() && pend.front().t <= upTo) {
            Pend q = std::move(pend.front());
            pend.pop_front();
            equalise(q);
            pendSpare.push_back(std::move(q));
        }
    }

    void equalise(const Pend& pq) {
        DECT2_STAGE("isdbt.equalise");
        const cf32* Y = pq.Y.data();
        const int symIdx = pq.symIdx;
        if (!started && symIdx == 0) started = true;   // the layer decoders begin with a whole frame; tracking and channel estimation run all the time
        outCount++;
        for (int s = 0; s < kSegments; s++) segHas[s] = false;
        const int sp = symIdx % 4;
        const uint16_t* const car = carOf[sp].data();
        winGrid.clear();
        // ---- synchronous segments: channel estimate from the scattered pilots
        for (auto& r : runs) {
            const int k0 = r.p0 * cps;
            const int top = runTopPilot(r.p1);
            const int carriers = (r.p1 - r.p0 + 1) * cps + (top ? 1 : 0);
            if (r.filled < 4) continue;
            const double tauRun = r.lag == std::complex<double>(0, 0) ? tau0 : -std::arg(r.lag) * (double)N / (2.0 * M_PI * 3.0);
            std::vector<cf32>& gi = scrG;
            if (ceNoTi) gi = r.grid;
            else {
                gi.resize(r.grid.size());
                for (int c = 0; c < 4; c++) interpPoints(r, c, pq.t, gi);
                if (top) gi[(size_t)(carriers - 1) / 3] = edgeAt(r, pq.t, r.grid[(size_t)(carriers - 1) / 3]);
            }
            if (!ceNoTi && !p.tsb && (outCount == gridAt || (outCount > gridAt && outCount % 16 == 8)) && gi.size() > winGrid.size()) winGrid = gi;
            DECT2_STAGE_VAR(si, "isdbt.interp");
            if (!ceNoTi && pathsKnown) {   // the order of the paths is known: the centroid of a long strong echo would take it for an early one
                const double half = 0.5 * (pathHi - pathLo) * 1.4 + 48;
                interpN.run(gi, 3, carriers, N, 0.5 * (pathLo + pathHi), r.H, std::min(1.0, half / ((double)N / 6.0)));
            } else if (!ceNoTi && r.dlyKnown) interpN.run(gi, 3, carriers, N, tauRun + r.dlyRel, r.H, std::min(1.0, r.dlyHalf / ((double)N / 6.0)));
            else interp.run(gi, 3, carriers, N, tauRun, r.H, 1.0);
            // the delay window: measured on the full-window estimate every 16 symbols (a narrowed one cannot show an echo that has just appeared
            // outside it): the paths' span with margin, as the DVB-T receiver does
            if (!ceNoTi && !pathsKnown && (outCount == 8 || (outCount > 8 && outCount % 16 == 0))) {
                std::vector<cf32>& Hw = scrHw;
                if (r.dlyKnown) interp.run(gi, 3, carriers, N, tauRun, Hw, 1.0); else Hw = r.H;
                const int c = (int)std::lround(tauRun), lim = N / 6 - 16;
                int tMin = 0, tMax = 0;
                if (delaySpan(Hw, N, -lim, lim, c, tMin, tMax)) {
                    const double centre = 0.5 * (tMin + tMax), half = 0.5 * (tMax - tMin) * 1.4 + 48;
                    r.dlyKnown = half / ((double)N / 6.0) < 0.9;
                    r.dlyRel = (double)c + centre - tauRun; r.dlyHalf = half;
                } else r.dlyKnown = false;
            }
            si.stop();
            if (outCount % 4 == 0) {
                if (&r == &runs.front()) pilotShow.clear();
                for (int pos = r.p0; pos <= r.p1; pos++) {
                    const auto& w = prbsW(mode, kSegmentAtPosition[pos]);
                    for (int i = 3 * sp; i < cps; i += 12) { const int k = pos * cps + i; const cf32 h = r.H[(size_t)(k - k0)]; if (std::norm(h) > 1e-12f) pilotShow.push_back(Y[k] / pilotValue(w[(size_t)i]) / h); }
                }
            }
            for (int pos = r.p0; pos <= r.p1; pos++) segHas[kSegmentAtPosition[pos]] = true;
            divideByChannel(Y + k0, r.H.data(), sigma2, (r.p1 - r.p0 + 1) * cps, &val[(size_t)k0], &nv[(size_t)k0]);
            if (flatN0) for (int pos = r.p0; pos <= r.p1; pos++) {   // A/B: the mean of the segment for all
                const uint16_t* const c = car + kSegmentAtPosition[pos] * dps;
                double m = 0;
                for (int j = 0; j < dps; j++) m += nv[c[j]];
                for (int j = 0; j < dps; j++) nv[c[j]] = (float)(m / dps);
            }
            carrierErase.applyAt(val.data(), nv.data(), r.dataK[sp].data(), (int)r.dataK[sp].size(), K);   // carriers hit by a narrowband interferer
        }
        if (!runs.empty()) {
            // power of the channel against the noise
            double hp = 0; long hn = 0;
            for (auto& rr : runs) for (size_t i = 0; i < rr.H.size(); i += 7) { hp += std::norm(rr.H[i]); hn++; }
            if (hn) snr = 10 * std::log10(std::max(1e-9, hp / (double)hn / sigma2));
        }
        static const bool showEvm = getenv("ISDBT_EVM") != nullptr;
        if (showEvm) {
            static double evm[13][8]; static long cnt[13][8];
            for (int pos = 0; pos < kSegments; pos++) {
                const int s = kSegmentAtPosition[pos];
                if (seg[s].layer < 0 || seg[s].diff || !segHas[s]) continue;
                const int mod = p.layer[seg[s].layer].mod;
                for (int i = 0; i < dps; i++) {
                    const int k = car[s * dps + i];
                    const cf32 v = val[(size_t)k];
                    if (nv[(size_t)k] > 1e5f) continue;
                    float best = 1e9f;
                    for (unsigned lab = 0; lab < (1u << bitsPerCell(mod)); lab++) best = std::min(best, std::norm(v - mapLabel(mod, lab)));
                    // position in the segment in 8 slots of data carriers (to see edge effects)
                    const int slot = i * 8 / dps;
                    evm[pos][slot] += best; cnt[pos][slot]++;
                }
            }
            if (symbols % 408 == 0) {
                fprintf(stderr, "[evm dB] ");
                for (int pos = 0; pos < kSegments; pos++) { double a = 0; long n = 0; for (int sl = 0; sl < 8; sl++) { a += evm[pos][sl]; n += cnt[pos][sl]; } fprintf(stderr, "%5.1f ", n ? 10 * std::log10(std::max(1e-12, a / (double)n)) : 0.0); }
                fprintf(stderr, "\n");
                for (auto& r : evm) for (double& x : r) x = 0;
                for (auto& r : cnt) for (long& x : r) x = 0;
            }
        }
        // ---- differential segments: phase step against the preceding symbol
        for (int pos = 0; pos < kSegments; pos++) {
            const int s = kSegmentAtPosition[pos];
            if (seg[s].layer < 0 || !seg[s].diff) continue;
            segHas[s] = true;
            for (int i = 0; i < dps; i++) {
                const size_t k = car[s * dps + i];
                val[k] = cf32(0, 0); nv[k] = kErasure;   // stays for a carrier without power
                if (!prevOutValid) continue;
                const cf32 u = Y[k] * std::conj(prevOut[k]);
                const float pw = std::max(1e-9f, 0.5f * (std::norm(Y[k]) + std::norm(prevOut[k])) - (float)sigma2);
                const float mag = math::mag(u);
                if (mag > 1e-12f) { val[k] = u / mag; nv[k] = (float)(2.0 * sigma2 / pw + sigma2 * sigma2 / (pw * pw)); }
            }
        }
        if (anyDiff) { prevOut.assign(Y, Y + K); prevOutValid = true; }
        DECT2_STAGE("isdbt.timedeint");
        for (int s = 0; s < kSegments; s++) {
            if (seg[s].layer < 0 || segHas[s]) continue;   // no channel estimate yet: erasures
            std::fill_n(val.begin() + positionOfSegment(s) * cps, cps, cf32(0, 0));
            std::fill_n(nv.begin() + positionOfSegment(s) * cps, cps, kErasure);
        }
        Job& job = acquire();
        job.symIdx = symIdx;
        for (int li = 0; li < 3; li++) {
            if (!p.layer[li].used()) continue;
            job.cells[li].resize((size_t)ncOf[li]); job.nn[li].resize((size_t)ncOf[li]);
            deinterleave(ti[li], sp, job.cells[li].data(), job.nn[li].data());
        }
        if (started) submit(job);
        if (outCount % 8 == 0) {
            eq.clear();
            for (int s = 0; s < kSegments; s++) if (segHas[s] && !seg[s].diff) for (int i = s * dps; i < (s + 1) * dps; i += 4) if (nv[car[i]] < 1e6f) eq.push_back(val[car[i]]);
            if (eq.size() > 1500) { std::vector<cf32> e2; for (size_t i = 0; i < eq.size(); i += eq.size() / 1500 + 1) e2.push_back(eq[i]); eq.swap(e2); }
        }
    }
};

Demod::Demod() : impl_(new Impl) {}
Demod::~Demod() = default;
void Demod::configure(const Params& p) { p_ = p; impl_->configure(p); }
void Demod::setTmccInfo(const uint8_t info[kTmccInfoBits]) {
    Impl& I = *impl_;
    tmccFrameBits(info, true, true, I.tmccBits[0]);
    tmccFrameBits(info, true, false, I.tmccBits[1]);
    I.haveTmcc = true;
}
void Demod::pushSymbol(const cf32* Y, int symIdx) { impl_->pushSymbol(Y, symIdx); }
void Demod::setDelayCentre(double tau0) { impl_->tau0 = tau0; }
const std::vector<cf32>& Demod::windowGrid() const { return impl_->winGrid; }
bool Demod::takeJump() { const bool j = impl_->jumped; impl_->jumped = false; return j; }
double Demod::slopeDelay() const { return impl_->accSlope * (double)impl_->N / (2.0 * M_PI); }
void Demod::setPaths(double lo, double hi) { impl_->pathsKnown = true; impl_->pathLo = lo; impl_->pathHi = hi; }
void Demod::takePackets(int layer, std::vector<uint8_t>& out) {
    std::lock_guard<std::mutex> g(impl_->mu);
    auto& l = impl_->pub[layer];
    out.insert(out.end(), l.out.begin(), l.out.end());
    l.out.clear();
}
size_t Demod::Impl::mergeInto(std::vector<uint8_t>& out) {
    Impl& I = *this;
    std::lock_guard<std::mutex> g(I.mu);
    // all layers' packets up to the time the slowest active layer has reached
    double watermark = 1e30;
    bool any = false;
    for (int li = 0; li < 3; li++) {
        auto& l = I.pub[li];
        if (!I.p.layer[li].used()) continue;
        any = true;
        if (l.merged.empty()) { watermark = std::min(watermark, l.packetsOut == 0 ? 0.0 : (double)l.packetsOut / std::max(1, l.K)); }
        else watermark = std::min(watermark, l.merged.back().first);
    }
    if (!any) return 0;
    // a layer that has not produced anything for a long time must not hold the others back
    double maxFrac = 0;
    for (int li = 0; li < 3; li++) if (I.p.layer[li].used() && !I.pub[li].merged.empty()) maxFrac = std::max(maxFrac, I.pub[li].merged.back().first);
    if (maxFrac - watermark > 3.0) watermark = maxFrac - 3.0;
    size_t n = 0;
    for (;;) {
        int best = -1;
        double bf = 1e30;
        for (int li = 0; li < 3; li++) {
            auto& l = I.pub[li];
            if (!I.p.layer[li].used() || l.merged.empty()) continue;
            if (l.merged.front().first <= watermark && l.merged.front().first < bf) { bf = l.merged.front().first; best = li; }
        }
        if (best < 0) break;
        auto& l = I.pub[best];
        out.insert(out.end(), l.merged.front().second.begin(), l.merged.front().second.end());
        l.merged.pop_front();
        n++;
    }
    return n;
}
void Demod::drain() { impl_->drain(); }
size_t Demod::takeMerged(std::vector<uint8_t>& out) {
    Impl& I = *impl_;
    size_t n = I.carryOut.size() / 188;
    out.insert(out.end(), I.carryOut.begin(), I.carryOut.end());
    I.carryOut.clear();
    return n + I.mergeInto(out);
}
const LayerStats& Demod::layerStats(int layer) const {
    std::lock_guard<std::mutex> g(impl_->mu);
    impl_->statSnap[layer] = impl_->pub[layer].st;
    return impl_->statSnap[layer];
}
double Demod::noiseVariance() const { return impl_->sigma2; }
double Demod::snrDb() const { return impl_->snr; }
const std::vector<cf32>& Demod::eqCells() const { return impl_->eq; }
const std::vector<cf32>& Demod::pilotCells() const { return impl_->pilotShow; }
void Demod::channel(std::vector<cf32>& H) const {
    const Impl& I = *impl_;
    H.assign((size_t)I.K, cf32(0, 0));
    std::vector<uint8_t> have((size_t)I.K, 0);
    for (const auto& r : I.runs) {
        const int k0 = r.p0 * I.cps;
        for (size_t i = 0; i < r.H.size() && (size_t)k0 + i < (size_t)I.K; i++) { H[(size_t)k0 + i] = r.H[i]; have[(size_t)k0 + i] = 1; }
    }
    // gaps (differential segments have no scattered pilots): hold the nearest estimate
    cf32 last(0, 0); bool seen = false;
    for (int k = 0; k < I.K; k++) { if (have[(size_t)k]) { last = H[(size_t)k]; seen = true; } else if (seen) H[(size_t)k] = last; }
    seen = false; last = cf32(0, 0);
    for (int k = I.K - 1; k >= 0; k--) { if (have[(size_t)k]) { last = H[(size_t)k]; seen = true; } else if (!have[(size_t)k] && std::norm(H[(size_t)k]) == 0 && seen) H[(size_t)k] = last; }
}
const std::vector<cf32>& Demod::corrected() const { return impl_->trackOn ? impl_->Yd : impl_->prevY; }

} // namespace isdbt
} // namespace dect2
