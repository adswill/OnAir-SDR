// CMMB (GY/T 220.1-2006): the receiver's forward error correction (see cmmb_chain.h).
//
// The chain walks the standard backwards:
//
//   the carriers of a slot (descrambled) -> the data carriers -> the soft demapper (5.4) -> the
//   bit de-interleaver (5.3) -> the LDPC decoder (5.2) -> the byte de-interleaver (5.1) -> the
//   Reed-Solomon decoder -> the payload -> the transport stream packets
//
// The numbers of a slot (8 MHz channel, 10 MHz sample rate, 4.3.1 and 5.5.3):
//
//   53 OFDM symbols of 3076 valid carriers; 2610 data carriers per symbol, 138330 per slot of
//   which the first 138240 carry symbols; 138240 * bps coded bits per slot; 15 * bps LDPC
//   codewords of 9216 bits; MI/2 Reed-Solomon codewords per slot, because the byte interleaver
//   block of MI rows spans two slots.
//
// The LDPC decoding runs on the worker threads. The slots come back in order through poll(), so a
// slot that is late never reorders the packets; when the workers are too far behind the oldest
// waiting slot is dropped (the stream keeps flowing) and counted.
#include "dect2/common/incognito.h"
#include "dect2/common/mathconst.h"
#include "dect2/cmmb/cmmb_chain.h"
#include "dect2/common/stage_prof.h"
#include <cstdlib>
#include <cstdio>

#include "dect2/cmmb/cmmb_fec.h"
#include "dect2/cmmb/cmmb_mfs.h"
#include "dect2/cmmb/cmmb_ofdm.h"
#include "dect2/cmmb/cmmb_payload.h"
#include "cmmb_slotinfo.h"
#include "dect2/common/platform.h"
#include "dect2/common/thread_name.h"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <thread>

namespace dect2::cmmb {

namespace {

// One slot is 25 ms (4.3.1).
constexpr double kSlotSeconds = 0.025;
// The slots waiting for a worker: four, about 100 ms of signal.
constexpr size_t kQueueLimit = 4;

bool looksBpskSlot(const std::vector<cf32>& sym) {
    const size_t n = std::min<size_t>(2048, sym.size());
    if (n == 0) return false;
    size_t pos = 0;
    for (size_t i = 0; i < n; i++) {
        if (sym[i].real() * sym[i].imag() > 0.f) pos++;
    }
    return pos * 100 >= n * 58;
}

bool sameRouteMf(const CmctMf& a, const CmctMf& b) {
    return a.mfId == b.mfId && a.rs == b.rs && a.interleave == b.interleave && a.ldpc == b.ldpc &&
           a.mod == b.mod && a.modValid == b.modValid && a.ldpcValid == b.ldpcValid &&
           a.scrambler == b.scrambler && a.slots == b.slots;
}

} // namespace

// The nearest scattered pilot of every carrier: the scattered pilots only depend on the parity of
// the symbol number, so the table is built once.
// ---------------------------------------------------------------------------------------------------
// The state of the chain: the configuration, the worker threads, their queues and the counters.
struct ChainState {
    struct Job {
        uint64_t seq = 0;
        bool sync = false;            // the byte interleaver starts a new block in this slot
        int slotNumber = -1;
        bool isClch = false;
        bool trackClch = false;
        int mfId = -1;
        LdpcRate rate = LdpcRate::Half;
        int nCw = 0;
        uint64_t skippedBefore = 0;
        bool hasRoutedMf = false;
        CmctMf routedMf;
        std::vector<float> llr;      // the coded bits of the slot, in the transmitted order
        std::vector<float> clchProbeLlr;
    };
    struct Result {
        uint64_t seq = 0;
        std::vector<uint8_t> bytes;  // the bytes of the byte interleaver that this slot carries
        std::vector<uint8_t> allBits;  // TEMPORARY: every decoded bit of the slot, codeword after codeword
        std::vector<uint8_t> clchProbeBytes;
        std::vector<uint8_t> clchFrameBytes;
        int ok = 0, bad = 0;         // the codewords that decoded and the ones that did not
        int iterations = 0;
        int slotNumber = -1;
        bool isClch = false;
        bool clchMatched = false;
        bool clchHasCmct = false;
        std::map<int, CmctMf> clchMfs;
        int mfId = -1;
        int nCw = 0;
        uint64_t skippedBefore = 0;
        bool hasRoutedMf = false;
        CmctMf routedMf;
        bool sync = false;
        bool dropped = false;
    };

    struct MfCollect {
        bool hasRoute = false;
        CmctMf routedMf;
        std::vector<uint8_t> bytes;
        size_t expectIdx = 0;
    };

    TxConfig cfg;
    int bps = 2;                    // the bits per symbol of the constellation
    int mi = 0;                     // the rows of the byte interleaver (Table 2)
    int krs = 0;                    // the information bytes of the Reed-Solomon code
    int kldpc = 0;                  // the information bits of the LDPC code
    int nCw = 0;                    // the LDPC codewords of a slot: 15 * bps
    int slotBytes = 0;              // the bytes of the byte interleaver that a slot carries
    int blockBytes = 0;             // the byte interleaver block: MI * 240 bytes, two slots
    // Annex C: the codeword position of every transmitted bit, and the other way round
    // the position of every information bit in the transmitted codeword, by rate
    std::vector<uint16_t> infoPos[2];
    int colMode = 0;              // TEMPORARY: where the information bits sit (0 tail, 1 Annex C, 2 inverse)
    int byteOrder = 0;            // TEMPORARY: the bit order inside a byte (0 the low bit first)
    int cwOrder = 0;              // TEMPORARY: the order of the codewords in the slot

    // CMCT-driven slot routing (guarded by cmctMu)
    std::mutex cmctMu;
    bool cmctActive = false;
    bool hasAppliedClchSeq = false;
    uint64_t appliedClchSeq = 0;
    int cmctNetworkId = 0;
    int cmctFreqNo = -1;
    int slotToMf[40];
    std::map<int, CmctMf> cmctMfs;
    uint64_t esgMfMask = 0;
    int mfFilter = -1;
    bool forceTs = false;
    uint64_t pendingSkipBeforeNext = 0;

    // the worker pool
    int workers = 0;
    std::vector<std::thread> threads;
    std::unique_ptr<LdpcDecoder> inlineDecHalf;
    std::unique_ptr<LdpcDecoder> inlineDecThreeQ;
    std::mutex mu;
    std::condition_variable cv, doneCv, spaceCv;
    std::atomic<bool> blocking{false};
    std::atomic<bool> paused{false};   // test hook: the workers take no slot while set
    int clchInFlight = 0;
    std::deque<Job> queue;
    std::map<uint64_t, Result> done;
    uint64_t nextSeq = 0, nextOut = 0;
    int running = 0;
    bool stop = false;

    // the buffers of the collector: the bytes of the byte interleaver and the payload
    std::mutex bufMu;
    std::mutex rawCbMu;
    Chain::RawMfsCb rawMfsCb;
    std::vector<uint8_t> byteBuf, block;
    PayloadSplitter splitter;
    bool collectCmctActive = false;
    std::map<int, CmctMf> collectCmctMfs;
    std::map<int, MfCollect> mfBufs;
    int lastCollectSlot = -1;
    bool aligned = false;
    bool legacyClearedForCmct = false;
    int dumpedBlocks = 0;   // TEMPORARY: the number of payload blocks written out
    // GY/T 220.2 / 220.3 MFS → MPEG-TS so the existing TV player path can show H.264 with SDT/NIT names.
    MfsToTs mfsToTs;
    bool mfsToTsReady = false;
    std::vector<uint8_t> tsOut;

    Chain::Stats st;
    double pendingSecs = 0;

    // the working buffers of pushSlot
    std::vector<cf32> symBuf;
    std::vector<float> llrBuf, deintBuf, probeDeintBuf;

    void start(const TxConfig& c, int w);
    void shutdown();
    void workerLoop();
    void decodeCodewords(LdpcDecoder& dec, LdpcRate rate, int cwCount, const std::vector<float>& llr,
                         std::vector<uint8_t>& outBytes, int* okOut, int* badOut, int* itOut,
                         uint64_t jobSeq, bool isProbe, std::vector<uint8_t>* allBitsOut);
    void decodeSlot(LdpcDecoder& decHalf, std::unique_ptr<LdpcDecoder>& decThreeQ, const Job& job, Result& r);
    void submit(Job&& j);
    void ensureMfsToTs();
    void emitMfsFrame(const uint8_t* frame, size_t frameBytes, const Chain::PacketCb& cb);
    bool extractAndApplyClch(const std::vector<uint8_t>& bytes, uint64_t jobSeq, std::vector<uint8_t>& outFrameBytes,
                             bool& outHasCmct, std::map<int, CmctMf>& outCmctMfs);
    void finishCmctMf(const CmctMf& mf, const std::vector<uint8_t>& stream, const Chain::PacketCb& cb);
    void collect(const Chain::PacketCb& cb, bool wait);
    void processBlocks(const Chain::PacketCb& cb);
    void buildSoftLlr(Modulation mod, bool applyLegacyHyp, std::vector<float>& outDeint);
    void pushSlot(const cf32* carriers, size_t count);
};

void ChainState::start(const TxConfig& c, int w) {
    cfg = c;
    bps = bitsPerSymbol(cfg.mod);
    mi = byteInterleaverRows((int)cfg.mod, (int)cfg.rate);
    if (const char* e = std::getenv("CMMB_MI")) mi = atoi(e);   // TEMPORARY: the rows of the byte interleaver
    krs = rsInfoBytes(cfg.rs);
    kldpc = ldpcInfoBits(cfg.rate);
    nCw = 15 * bps;
    slotBytes = nCw * kldpc / 8;          // the bytes of the byte interleaver in one slot
    blockBytes = mi * 240;                // the block of 5.1: it spans two slots
    // TEMPORARY: real IQ needs COL_ORDER (eq.10); default on. CMMB_COL=0 disables.
    colMode = 1;
    if (const char* e = std::getenv("CMMB_COL")) colMode = std::atoi(e);
    if (const char* e = std::getenv("CMMB_BORDER")) byteOrder = std::atoi(e);   // TEMPORARY
    if (const char* e = std::getenv("CMMB_CWORD")) cwOrder = std::atoi(e);   // TEMPORARY
    std::fill(slotToMf, slotToMf + 40, -1);
    if (const char* mf = std::getenv("CMMB_MF")) mfFilter = std::atoi(mf);
    if (const char* e = std::getenv("CMMB_TS")) forceTs = std::atoi(e) != 0;
    splitter.setTsOnly(forceTs);
    for (LdpcRate rate : {LdpcRate::Half, LdpcRate::ThreeQuarters}) {
        const uint16_t* order = rate == LdpcRate::ThreeQuarters ? kColOrderThreeQuarters : kColOrderHalf;
        const int n = ldpcInfoBits(rate), first = kLdpcLength - n;
        std::vector<uint16_t>& pos = infoPos[rate == LdpcRate::ThreeQuarters];
        pos.resize((size_t)n);
        for (int j = 0; j < n; j++) pos[(size_t)j] = colMode == 1 ? order[first + j] : (uint16_t)(first + j);
        if (colMode == 2)
            for (int i = 0; i < kLdpcLength; i++)
                if (order[i] >= first) pos[(size_t)(order[i] - first)] = (uint16_t)i;
    }
    workers = dect2::fecWorkers(std::max(0, w));
    inlineDecHalf = std::make_unique<LdpcDecoder>(LdpcRate::Half);
    for (int i = 0; i < workers; i++) threads.emplace_back(dect2::namedThread("onair-cmmb-w", [this] { workerLoop(); }));
}

void ChainState::shutdown() {
    {
        std::lock_guard<std::mutex> lk(mu);
        stop = true;
    }
    cv.notify_all();
    doneCv.notify_all();
    spaceCv.notify_all();
    for (auto& t : threads) t.join();
    threads.clear();
}

// ---------------------------------------------------------------------------------------------------
// The decoding of one slot: the LDPC codewords of the slot, then the bytes of the byte interleaver.
std::vector<int> gErrHist[2];   // TEMPORARY diagnostic
std::vector<std::pair<int,int>> gSlotErr;   // TEMPORARY: the slot and the bit errors
std::atomic<uint64_t> gSlotSeq{0};   // TEMPORARY
std::vector<int> gCodeSyn;   // TEMPORARY: the syndrome of the raw decision of every codeword
std::vector<int> gCodeCw;    // TEMPORARY: the index of the codeword inside its slot
std::mutex gDiagMu;   // TEMPORARY: the diagnostics below are filled by the workers

// TEMPORARY: one row per slot, one column per codeword: the syndrome of the raw decision.
std::vector<std::vector<int>> gSlotMatrix;   // TEMPORARY
std::vector<std::vector<int>> gSlotErrMatrix;   // TEMPORARY
std::vector<std::vector<int>> gSlotOnes;   // TEMPORARY: the ones of the raw decision per codeword
uint64_t gSlotsDropped = 0;   // TEMPORARY
std::vector<int> gRawOnes;   // TEMPORARY: the ones of the raw decision of every codeword
std::vector<int> gDecOnes;   // TEMPORARY: the ones of the decoded codeword: the bit errors per codeword

void ChainState::decodeCodewords(LdpcDecoder& dec, LdpcRate rate, int cwCount, const std::vector<float>& llr,
                                 std::vector<uint8_t>& outBytes, int* okOut, int* badOut, int* itOut,
                                 uint64_t jobSeq, bool isProbe, std::vector<uint8_t>* allBitsOut) {
    DECT2_STAGE("cmmb.bits out");
    const int infoBits = ldpcInfoBits(rate);
    const uint16_t* pos = infoPos[rate == LdpcRate::ThreeQuarters].data();
    outBytes.assign((size_t)cwCount * (size_t)infoBits / 8, 0);
    std::vector<uint8_t> bits((kLdpcLength + 7) / 8, 0);
    std::vector<uint8_t> dumpCw;
    static const bool diag = std::getenv("CMMB_DIAG") != nullptr;
    static const bool dumpBits = std::getenv("CMMB_DUMPBITS") != nullptr;
    static const bool dump3 = std::getenv("CMMB_DUMP3") != nullptr;
    static const bool dump = std::getenv("CMMB_DUMP2") != nullptr;
    if (!isProbe && dump) dumpCw.reserve((size_t)cwCount * (kLdpcLength + 7) / 8);
    uint8_t* packed = diag || dumpBits || dump ? bits.data() : nullptr;   // only the diagnostics want the whole codeword
    int okCnt = 0, badCnt = 0, lastIt = 0;
    for (int c = 0; c < cwCount; c++) {
        const float* cl = &llr[(size_t)c * kLdpcLength];
        bool ok;
        { DECT2_STAGE("cmmb.ldpc"); ok = dec.decode(cl, packed); }
        lastIt = dec.iterations();
        if (ok) okCnt++;
        else badCnt++;
        if (!isProbe && dump) dumpCw.insert(dumpCw.end(), bits.begin(), bits.end());
        if (!isProbe && dumpBits && allBitsOut) allBitsOut->insert(allBitsOut->end(), bits.begin(), bits.end());
        if (!isProbe && diag) {
            int err = 0;
            int rawOnes = 0;
            for (int i = 0; i < kLdpcLength; i++) {
                const int inBit = cl[i] < 0.f ? 1 : 0;
                const int outBit = (bits[(size_t)(i >> 3)] >> (i & 7)) & 1;
                rawOnes += inBit;
                if (inBit != outBit) err++;
            }
            int decOnes = 0;
            for (int i = 0; i < kLdpcLength; i++)
                decOnes += (bits[(size_t)(i >> 3)] >> (i & 7)) & 1;
            gRawOnes.push_back(rawOnes);
            gDecOnes.push_back(decOnes);
            gErrHist[ok ? 1 : 0].push_back(err);
            gSlotErr.push_back({(int)gSlotSeq, err});
            const int syn = dec.syndrome(cl);
            gCodeSyn.push_back(syn);
            gCodeCw.push_back(c);
            {
                std::lock_guard<std::mutex> lk(gDiagMu);
                if ((int)gSlotMatrix.size() <= (int)jobSeq) {
                    gSlotMatrix.resize((size_t)jobSeq + 1);
                    gSlotErrMatrix.resize((size_t)jobSeq + 1);
                    gSlotOnes.resize((size_t)jobSeq + 1);
                }
                gSlotMatrix[(size_t)jobSeq].resize((size_t)cwCount, -1);
                gSlotErrMatrix[(size_t)jobSeq].resize((size_t)cwCount, -1);
                gSlotMatrix[(size_t)jobSeq][(size_t)c] = syn;
                gSlotErrMatrix[(size_t)jobSeq][(size_t)c] = err;
                gSlotOnes[(size_t)jobSeq].resize((size_t)cwCount, -1);
                gSlotOnes[(size_t)jobSeq][(size_t)c] = rawOnes;
            }
        }
        const uint8_t* hard = dec.hardBits();
        uint8_t* o = &outBytes[(size_t)(cwOrder == 1 ? cwCount - 1 - c : c) * (size_t)infoBits / 8];
        for (int j = 0; j < infoBits / 8; j++) {
            const uint16_t* q = pos + 8 * j;
            unsigned v = 0;
            if (byteOrder == 1) for (int k = 0; k < 8; k++) v |= (unsigned)hard[q[k]] << (7 - k);
            else for (int k = 0; k < 8; k++) v |= (unsigned)hard[q[k]] << k;
            o[j] = (uint8_t)v;
        }
    }
    if (okOut) *okOut = okCnt;
    if (badOut) *badOut = badCnt;
    if (itOut) *itOut = lastIt;
    if (!isProbe && dump && jobSeq < 2) {
        FILE* f = dect2::saveFopen("/Volumes/data-ext/tmp/cmmb_cw.bin", jobSeq == 0 ? "wb" : "ab");
        if (f) {
            std::fwrite(dumpCw.data(), 1, dumpCw.size(), f);
            std::fclose(f);
        }
    }
    if (!isProbe && dump3 && jobSeq < 40) {
        FILE* f = dect2::saveFopen("/Volumes/data-ext/tmp/cmmb_raw.bin", "ab");
        if (f) {
            std::fwrite(outBytes.data(), 1, outBytes.size(), f);
            std::fclose(f);
        }
    }
    if (!isProbe && dumpBits && jobSeq < 2 && allBitsOut) {
        FILE* f = dect2::saveFopen("/Volumes/data-ext/tmp/cmmb_bits.bin", "ab");
        if (f) {
            std::fwrite(allBitsOut->data(), 1, allBitsOut->size(), f);
            std::fclose(f);
        }
    }
}

void ChainState::decodeSlot(LdpcDecoder& decHalf, std::unique_ptr<LdpcDecoder>& decThreeQ, const Job& job, Result& r) {
    LdpcDecoder* dec = &decHalf;
    if (job.rate == LdpcRate::ThreeQuarters) {
        if (!decThreeQ) decThreeQ = std::make_unique<LdpcDecoder>(LdpcRate::ThreeQuarters);
        dec = decThreeQ.get();
    }
    decodeCodewords(*dec, job.rate, job.nCw, job.llr, r.bytes, &r.ok, &r.bad, &r.iterations, job.seq, false,
                    &r.allBits);
    int probeOk = 0, probeBad = 0, probeIt = 0;
    if (!job.clchProbeLlr.empty()) {
        decodeCodewords(decHalf, LdpcRate::Half, 15, job.clchProbeLlr, r.clchProbeBytes, &probeOk, &probeBad,
                        &probeIt, job.seq, true, nullptr);
    }
    if (!forceTs && job.slotNumber == 0) {
        if (job.isClch) {
            r.clchMatched = extractAndApplyClch(r.bytes, job.seq, r.clchFrameBytes, r.clchHasCmct, r.clchMfs);
        } else if (!r.clchProbeBytes.empty()) {
            r.clchMatched = extractAndApplyClch(r.clchProbeBytes, job.seq, r.clchFrameBytes, r.clchHasCmct, r.clchMfs);
            if (r.clchMatched) {
                r.ok = probeOk;
                r.bad = probeBad;
                r.iterations = probeIt;
            }
        } else if (cfg.mod == Modulation::Bpsk && cfg.rate == LdpcRate::Half) {
            r.clchMatched = extractAndApplyClch(r.bytes, job.seq, r.clchFrameBytes, r.clchHasCmct, r.clchMfs);
        }
    }
}

void ChainState::workerLoop() {
    dect2::fecWorkerPriority();
    LdpcDecoder decHalf(LdpcRate::Half);
    std::unique_ptr<LdpcDecoder> decThreeQ;
    for (;;) {
        Job job;
        {
            std::unique_lock<std::mutex> lk(mu);
            cv.wait(lk, [this] { return stop || (!paused.load() && !queue.empty()); });
            if (stop) return;
            job = std::move(queue.front());
            queue.pop_front();
            running++;
            spaceCv.notify_one();
        }
        Result r;
        r.seq = job.seq;
        r.sync = job.sync;
        r.slotNumber = job.slotNumber;
        r.isClch = job.isClch;
        r.mfId = job.mfId;
        r.nCw = job.nCw;
        r.skippedBefore = job.skippedBefore;
        r.hasRoutedMf = job.hasRoutedMf;
        r.routedMf = std::move(job.routedMf);
        decodeSlot(decHalf, decThreeQ, job, r);
        {
            std::lock_guard<std::mutex> lk(mu);
            running--;
            if (job.trackClch && clchInFlight > 0) clchInFlight--;
            done[r.seq] = std::move(r);
        }
        doneCv.notify_all();
    }
}

void ChainState::submit(Job&& j) {
    std::unique_lock<std::mutex> lk(mu);
    if (workers > 0 && blocking.load()) spaceCv.wait(lk, [this] { return stop || queue.size() < kQueueLimit; });
    j.seq = nextSeq++;
    j.trackClch = (!forceTs && j.slotNumber == 0);
    if (workers == 0) {                   // no workers: the decoding happens inside the call
        Result r;
        r.seq = j.seq;
        r.sync = j.sync;
        r.slotNumber = j.slotNumber;
        r.isClch = j.isClch;
        r.mfId = j.mfId;
        r.nCw = j.nCw;
        r.skippedBefore = j.skippedBefore;
        r.hasRoutedMf = j.hasRoutedMf;
        r.routedMf = j.routedMf;
        decodeSlot(*inlineDecHalf, inlineDecThreeQ, j, r);
        done[r.seq] = std::move(r);
        doneCv.notify_all();
        return;
    }
    if (queue.size() >= kQueueLimit) {
        // the workers are behind: the oldest waiting slot goes, the newest is the most useful
        Result r;
        r.seq = queue.front().seq;
        r.dropped = true;
        r.slotNumber = queue.front().slotNumber;
        r.isClch = queue.front().isClch;
        r.mfId = queue.front().mfId;
        r.nCw = queue.front().nCw;
        r.skippedBefore = queue.front().skippedBefore;
        r.hasRoutedMf = queue.front().hasRoutedMf;
        r.routedMf = std::move(queue.front().routedMf);
        if (queue.front().trackClch && clchInFlight > 0) clchInFlight--;
        done[r.seq] = std::move(r);
        queue.pop_front();
    }
    if (j.trackClch) clchInFlight++;
    queue.push_back(std::move(j));
    cv.notify_one();
}

void ChainState::ensureMfsToTs() {
    if (mfsToTsReady) return;
    if (mfFilter >= 0) mfsToTs.setMfFilter(mfFilter);
    mfsToTs.setSink([this](const uint8_t* pkt) {
        tsOut.insert(tsOut.end(), pkt, pkt + 188);
    });
    mfsToTsReady = true;
}

void ChainState::emitMfsFrame(const uint8_t* frame, size_t frameBytes, const Chain::PacketCb& cb) {
    if (std::getenv("CMMB_DUMP_MFS")) {
        static int mfsDumped = 0;
        if (mfsDumped < 8) {
            FILE* f = dect2::saveFopen("/Volumes/data-ext/tmp/cmmb_mfs.bin",
                                 mfsDumped == 0 ? "wb" : "ab");
            if (f) {
                std::fwrite(frame, 1, frameBytes, f);
                std::fclose(f);
            }
            mfsDumped++;
        }
    }
    Chain::RawMfsCb rawCb;
    {
        std::lock_guard<std::mutex> lk(rawCbMu);
        rawCb = rawMfsCb;
    }
    if (rawCb) {
        ensureMfsToTs();
        mfsToTs.feedMetadataOnly(frame, frameBytes);
        {
            std::lock_guard<std::mutex> lk(mu);
            st.packets += 1;
            st.bytes += (uint64_t)frameBytes;
        }
        rawCb(frame, frameBytes, pendingSecs);
        pendingSecs = 0;
        return;
    }
    ensureMfsToTs();
    tsOut.clear();
    mfsToTs.feedFrame(frame, frameBytes);
    if (!tsOut.empty()) {
        const size_t np = tsOut.size() / 188;
        {
            std::lock_guard<std::mutex> lk(mu);
            st.packets += (uint64_t)np;
            st.bytes += (uint64_t)tsOut.size();
        }
        cb(tsOut.data(), np, pendingSecs);
        pendingSecs = 0;
    }
}

bool ChainState::extractAndApplyClch(const std::vector<uint8_t>& bytes, uint64_t jobSeq,
                                     std::vector<uint8_t>& outFrameBytes, bool& outHasCmct,
                                     std::map<int, CmctMf>& outCmctMfs) {
    outFrameBytes.clear();
    outHasCmct = false;
    outCmctMfs.clear();
    if (bytes.size() < 16) return false;
    for (size_t p = 0; p + 12 < bytes.size(); p++) {
        if (bytes[p] || bytes[p + 1] || bytes[p + 2] || bytes[p + 3] != 1) continue;
        int mfId = -1, hdrBytes = 0, payBytes = 0;
        if (!mfsHeaderOk(bytes.data() + p, bytes.size() - p, &mfId, &hdrBytes, &payBytes)) continue;
        if (mfId != 0 || payBytes <= 0) continue;
        const size_t frameBytes = (size_t)hdrBytes + (size_t)payBytes;
        if (p + frameBytes > bytes.size()) continue;
        ClchInfo info;
        if (!parseClchFrame(bytes.data() + p, frameBytes, info)) continue;
        const int incomingNetId = info.hasNit ? (info.networkId > 0 ? info.networkId : 1) : 0;
        if (info.hasCmct) {
            int newSlotToMf[40];
            std::fill(newSlotToMf, newSlotToMf + 40, -1);
            std::map<int, CmctMf> newCmctMfs;
            uint64_t newEsgMfMask = 0;
            for (const CmctMf& mf : info.mfs) {
                if (mf.mfId < 1 || mf.slots.empty()) continue;
                newCmctMfs[mf.mfId] = mf;
                for (int s : mf.slots) {
                    if (s >= 1 && s < 40) newSlotToMf[s] = mf.mfId;
                }
                if (mf.mfId < 64) {
                    for (const CmctSubframe& sf : mf.subframes) {
                        if (sf.serviceId >= 0x40 && sf.serviceId <= 0xFF) {
                            newEsgMfMask |= (1ull << mf.mfId);
                            break;
                        }
                    }
                }
            }
            outHasCmct = true;
            outCmctMfs = newCmctMfs;
            const int freq = info.freqNo & 0xFF;
            std::lock_guard<std::mutex> lk(cmctMu);
            if (!hasAppliedClchSeq || jobSeq >= appliedClchSeq) {
                hasAppliedClchSeq = true;
                appliedClchSeq = jobSeq;
                if (info.hasNit) cmctNetworkId = incomingNetId;
                else if (cmctFreqNo >= 0 && freq != cmctFreqNo) cmctNetworkId = 0;
                cmctFreqNo = freq;
                bool routeChanged = !cmctActive || esgMfMask != newEsgMfMask ||
                                    std::memcmp(slotToMf, newSlotToMf, sizeof(slotToMf)) != 0 ||
                                    cmctMfs.size() != newCmctMfs.size();
                if (!routeChanged) {
                    for (const auto& kv : newCmctMfs) {
                        auto it = cmctMfs.find(kv.first);
                        if (it == cmctMfs.end() || !sameRouteMf(it->second, kv.second)) {
                            routeChanged = true;
                            break;
                        }
                    }
                }
                if (routeChanged) {
                    cmctActive = true;
                    std::memcpy(slotToMf, newSlotToMf, sizeof(slotToMf));
                    cmctMfs = std::move(newCmctMfs);
                    esgMfMask = newEsgMfMask;
                }
            }
        } else if (info.hasNit) {
            std::lock_guard<std::mutex> lk(cmctMu);
            if (!hasAppliedClchSeq || jobSeq >= appliedClchSeq) {
                if (cmctNetworkId > 0 && incomingNetId != cmctNetworkId) {
                    hasAppliedClchSeq = true;
                    appliedClchSeq = jobSeq;
                    cmctNetworkId = incomingNetId;
                    cmctFreqNo = -1;
                    std::fill(slotToMf, slotToMf + 40, -1);
                    cmctMfs.clear();
                    esgMfMask = 0;
                    if (cmctActive) {
                        outHasCmct = true;
                        outCmctMfs.clear();
                    }
                } else if (cmctNetworkId == 0) {
                    cmctNetworkId = incomingNetId;
                }
            }
        }
        // Forward any CRC-valid control frame (including standalone NIT updates).
        outFrameBytes.assign(bytes.begin() + (long)p, bytes.begin() + (long)(p + frameBytes));
        return true;
    }
    return false;
}

void ChainState::finishCmctMf(const CmctMf& mf, const std::vector<uint8_t>& stream, const Chain::PacketCb& cb) {
    const int mfMi = byteInterleaverRowsMode(mf.interleave, mf.ldpc);
    if (mfMi <= 0) return;
    const size_t blk = (size_t)mfMi * 240;
    if (stream.size() < blk) return;
    const int mfKrs = rsInfoBytes(mf.rs);
    const size_t nBlocks = stream.size() / blk;
    std::vector<std::vector<uint8_t>> cleanSegs;
    std::vector<uint8_t> curSeg;
    block.resize((size_t)mfMi * (size_t)mfKrs);
    uint64_t totalOk = 0, totalBad = 0;
    for (size_t bi = 0; bi < nBlocks; bi++) {
        const int good = rsDecodeBlock(mf.rs, mfMi, stream.data() + bi * blk, block.data());
        totalOk += (uint64_t)good;
        totalBad += (uint64_t)(mfMi - good);
        if (good == mfMi) {
            curSeg.insert(curSeg.end(), block.begin(), block.end());
        } else if (!curSeg.empty()) {
            cleanSegs.push_back(std::move(curSeg));
            curSeg.clear();
        }
    }
    if (!curSeg.empty()) cleanSegs.push_back(std::move(curSeg));
    {
        std::lock_guard<std::mutex> lk(mu);
        st.rsBlocksOk += totalOk;
        st.rsBlocksBad += totalBad;
    }
    auto emitCleanPayload = [&](const std::vector<uint8_t>& buf) {
        for (size_t p = 0; (p = findMfsStart(buf.data(), buf.size(), p)) + 12 < buf.size();) {
            int hdrMf = -1, hdrBytes = 0, payBytes = 0;
            if (!mfsHeaderOk(buf.data() + p, buf.size() - p, &hdrMf, &hdrBytes, &payBytes)) {
                p++;
                continue;
            }
            const size_t frameBytes = (size_t)hdrBytes + (size_t)std::max(0, payBytes);
            if (hdrBytes <= 0 || payBytes < 0 || p + frameBytes > buf.size()) {
                p++;
                continue;
            }
            if (hdrMf != mf.mfId) {
                p += frameBytes;
                continue;
            }
            emitMfsFrame(buf.data() + p, frameBytes, cb);
            p += frameBytes;
        }
    };
    for (const auto& seg : cleanSegs) emitCleanPayload(seg);
}

// ---------------------------------------------------------------------------------------------------
// The byte interleaver block (5.1) and the payload it carries.
void ChainState::processBlocks(const Chain::PacketCb& cb) {
    DECT2_STAGE("cmmb.packets");
    const size_t blk = (size_t)blockBytes;
    const auto frame = [&](const uint8_t* p, size_t n) { emitMfsFrame(p, n, cb); };
    const auto packet = [&](const uint8_t* p, size_t n) {
        {
            std::lock_guard<std::mutex> lk(mu);
            st.packets += 1;
            st.bytes += (uint64_t)n;
        }
        cb(p, 1, pendingSecs);
        pendingSecs = 0;
    };
    block.resize((size_t)mi * (size_t)krs);
    size_t at = 0;                    // the blocks in front of it are done
    while (byteBuf.size() - at >= blk) {
        const uint8_t* in = byteBuf.data() + at;
        int good;
        { DECT2_STAGE("cmmb.rs"); good = rsDecodeBlock(cfg.rs, mi, in, block.data()); }
        {
            std::lock_guard<std::mutex> lk(mu);
            st.rsBlocksOk += (uint64_t)good;
            st.rsBlocksBad += (uint64_t)(mi - good);
        }
        if (good != mi) {
            // still looking for the start of a block: shift by half a block (one slot) and try
            at += aligned ? blk : std::min(blk, (size_t)slotBytes);
            continue;
        }
        aligned = true;
        at += blk;
        // TEMPORARY: the payload of the first blocks, to look at the byte stream itself
        if (std::getenv("CMMB_DUMP2") && dumpedBlocks < 2) {
            dumpedBlocks++;
            FILE* f = dect2::saveFopen("/Volumes/data-ext/tmp/cmmb_payload.bin", dumpedBlocks == 1 ? "wb" : "ab");
            if (f) {
                // the whole matrix of the byte interleaver, the MI rows of 240 bytes: the
                // information region and the parity region of every row
                std::vector<uint8_t> rows(blk);
                byteDeinterleave(mi, in, blk, rows.data());
                std::fwrite(rows.data(), 1, blk, f);
                std::fclose(f);
            }
        }
        // GY/T 220.2: the PHY payload is a multiplex frame stream (MFS), start code 0x00000001.
        // Prefer a CRC-valid MFS header; fall back to the legacy 0x47 / 188 grid so in-tree
        // loopback tests that still feed bare MPEG-TS keep working (or set CMMB_TS=1).
        splitter.feed(block.data(), block.size(), frame, packet);
    }
    byteBuf.erase(byteBuf.begin(), byteBuf.begin() + (std::ptrdiff_t)at);
}

// ---------------------------------------------------------------------------------------------------
// The slots, in order.
void ChainState::collect(const Chain::PacketCb& cb, bool wait) {
    for (;;) {
        Result r;
        {
            std::unique_lock<std::mutex> lk(mu);
            if (wait)
                doneCv.wait(lk, [this] {
                    return done.count(nextOut) || (queue.empty() && running == 0 && nextOut >= nextSeq);
                });
            auto it = done.find(nextOut);
            if (it == done.end()) return;
            r = std::move(it->second);
            done.erase(it);
            nextOut++;
            if (r.dropped) {
                const int dropCw = r.nCw > 0 ? r.nCw : (r.isClch ? 15 : nCw);
                st.codewordsDropped += (uint64_t)dropCw;
                gSlotsDropped++;
                st.slotsDropped++;
            } else {
                st.codewordsOk += (uint64_t)r.ok;
                st.codewordsBad += (uint64_t)r.bad;
            }
            if (r.iterations) st.iterations = r.iterations;
        }
        pendingSecs += (double)(1 + r.skippedBefore) * kSlotSeconds;
        std::lock_guard<std::mutex> lk(bufMu);
        const bool crossedFrame =
            (r.slotNumber == 0) ||
            (r.slotNumber >= 0 && lastCollectSlot >= 0 &&
             (r.slotNumber <= lastCollectSlot ||
              (uint64_t)lastCollectSlot + 1 + r.skippedBefore > (uint64_t)r.slotNumber));
        if (crossedFrame) {
            mfBufs.clear();
        }
        if (r.slotNumber >= 0) {
            lastCollectSlot = r.slotNumber;
        }
        if (r.isClch) {
            if (!r.dropped && r.clchMatched && !r.clchFrameBytes.empty()) {
                if (r.clchHasCmct) {
                    collectCmctActive = true;
                    collectCmctMfs = std::move(r.clchMfs);
                }
                if (!legacyClearedForCmct) {
                    byteBuf.clear();
                    splitter.clear();
                    aligned = false;
                    legacyClearedForCmct = true;
                }
                emitMfsFrame(r.clchFrameBytes.data(), r.clchFrameBytes.size(), cb);
            }
            continue;
        }
        if (!r.dropped && r.clchMatched && !r.clchFrameBytes.empty()) {
            if (r.clchHasCmct) {
                collectCmctActive = true;
                collectCmctMfs = std::move(r.clchMfs);
            }
            if (!legacyClearedForCmct) {
                byteBuf.clear();
                splitter.clear();
                aligned = false;
                legacyClearedForCmct = true;
            }
            emitMfsFrame(r.clchFrameBytes.data(), r.clchFrameBytes.size(), cb);
            continue;
        }
        if (r.mfId >= 1) {
            if (r.dropped || !r.hasRoutedMf || r.routedMf.slots.empty()) {
                mfBufs.erase(r.mfId);
                continue;
            }
            if (collectCmctActive) {
                auto cit = collectCmctMfs.find(r.mfId);
                if (cit == collectCmctMfs.end() || !sameRouteMf(cit->second, r.routedMf)) {
                    mfBufs.erase(r.mfId);
                    continue;
                }
            }
            const CmctMf& mf = r.routedMf;
            MfCollect& mc = mfBufs[r.mfId];
            if (!mc.hasRoute || !sameRouteMf(mc.routedMf, mf)) {
                mc.bytes.clear();
                mc.expectIdx = 0;
                mc.routedMf = mf;
                mc.hasRoute = true;
            }
            if (r.slotNumber == mf.slots.front()) {
                mc.bytes.clear();
                mc.expectIdx = 0;
            }
            if (mc.expectIdx < mf.slots.size() && mf.slots[mc.expectIdx] == r.slotNumber) {
                mc.bytes.insert(mc.bytes.end(), r.bytes.begin(), r.bytes.end());
                mc.expectIdx++;
            } else {
                mc.bytes.clear();
                mc.expectIdx = 0;
                continue;
            }
            if (mc.expectIdx == mf.slots.size()) {
                finishCmctMf(mf, mc.bytes, cb);
                mc.bytes.clear();
                mc.expectIdx = 0;
            }
            continue;
        }
        if (collectCmctActive) continue;
        if (r.sync) {
            // the byte interleaver starts a new block in this slot (5.5.1, bit 6)
            byteBuf.clear();
            aligned = true;
        }
        byteBuf.insert(byteBuf.end(), r.bytes.begin(), r.bytes.end());
        processBlocks(cb);
    }
}

void ChainState::buildSoftLlr(Modulation mod, bool applyLegacyHyp, std::vector<float>& outDeint) {
    const Geometry& g = geometry();
    static const bool dbg = std::getenv("CMMB_DBG") != nullptr;
    static const bool inv = std::getenv("CMMB_INV") != nullptr;
    static const int hypVal = []() { const char* h = std::getenv("CMMB_HYP"); return h ? std::atoi(h) : 0; }();
    static const bool dumpEq = std::getenv("CMMB_DUMP") != nullptr;

    // Skip the full 138,240-symbol noise variance scan when per-carrier scales from the front end are active.
    float noiseVar = 1e-6f;
    if ((applyLegacyHyp && dbg) || !hasCarrierNoise(symBuf.size())) {
        const QamPoint* cp = constellation(mod);
        const int cn = constellationSize(mod);
        if (cp && cn > 0) {
            double acc = 0;
            for (size_t i = 0; i < symBuf.size(); i++) {
                double best = 1e30;
                for (int k = 0; k < cn; k++) {
                    const double dr = (double)symBuf[i].real() - cp[k].re;
                    const double di = (double)symBuf[i].imag() - cp[k].im;
                    const double d = dr * dr + di * di;
                    if (d < best) best = d;
                }
                acc += best;
            }
            noiseVar = (float)std::max(acc / (double)symBuf.size(), 1e-12);
        }
    }

    const int modBps = bitsPerSymbol(mod);
    llrBuf.resize((size_t)g.payloadCarriers * (size_t)modBps);
    { DECT2_STAGE("cmmb.demap"); demodulate(mod, symBuf.data(), (size_t)g.payloadCarriers, noiseVar, llrBuf.data()); }
    if (applyLegacyHyp && inv) {
        for (size_t i = 0; i < llrBuf.size(); i++) llrBuf[i] = -llrBuf[i];
    }
    if (applyLegacyHyp && hypVal == 1 && modBps >= 2) {
        for (size_t s = 0; s < (size_t)g.payloadCarriers; s++) {
            const size_t a = s * (size_t)modBps, b = a + 1;
            const float t = llrBuf[a]; llrBuf[a] = llrBuf[b]; llrBuf[b] = t;
        }
    }
    if (applyLegacyHyp && dbg) {
        double m = 0, sym = 0, err = 0;
        for (size_t i = 0; i < llrBuf.size(); i++) m += std::fabs((double)llrBuf[i]);
        for (size_t i = 0; i < symBuf.size(); i++) sym += math::mag(symBuf[i]);
        for (size_t i = 0; i < symBuf.size(); i++) {
            const cf32 v = symBuf[i];
            const double er = std::fabs(v.real()) - 0.70710678118654752;
            const double ei = std::fabs(v.imag()) - 0.70710678118654752;
            err += std::sqrt(er * er + ei * ei);
        }
        err /= (double)symBuf.size();
        if (dumpEq) {
            static int dumped = 0;
            if (dumped < 2) {
                dumped++;
                FILE* f = dect2::saveFopen("/tmp/eq_dump.txt", dumped == 1 ? "w" : "a");
                if (f) {
                    for (size_t i = 0; i < symBuf.size() && i < 40000; i++)
                        std::fprintf(f, "%zu %.6f %.6f\n", i, (double)symBuf[i].real(), (double)symBuf[i].imag());
                    std::fclose(f);
                }
            }
        }
        std::fprintf(stderr, "[dbg] chain: noiseVar=%.6g mean|llr|=%.4g mean|sym|=%.4f err=%.4f (%dB)\n",
                     (double)noiseVar, m / (double)llrBuf.size(),
                     sym / (double)symBuf.size(), err,
                     (int)(20.0 * std::log10(std::max(0.70710678118654752 / std::max(err, 1e-12), 1.0))));
    }

    // the bit de-interleaver (5.3): a 384 x 360 block, modBps blocks per slot. Tiled 16x16 transpose
    // avoids integer division/modulo and improves L1 cache locality while remaining bit-exact.
    outDeint.resize(llrBuf.size());
    {
        const size_t rowsN = (size_t)bitInterleaverRows();
        const size_t colsN = (size_t)bitInterleaverCols();
        const size_t blockBits = rowsN * colsN;
        for (int b = 0; b < modBps; b++) {
            const float* in = &llrBuf[(size_t)b * blockBits];
            float* out = &outDeint[(size_t)b * blockBits];
            for (size_t r0 = 0; r0 < rowsN; r0 += 16) {
                const size_t rEnd = std::min(r0 + 16, rowsN);
                for (size_t c0 = 0; c0 < colsN; c0 += 16) {
                    const size_t cEnd = std::min(c0 + 16, colsN);
                    for (size_t row = r0; row < rEnd; row++) {
                        float* __restrict dst = out + row * colsN;
                        for (size_t col = c0; col < cEnd; col++) {
                            dst[col] = in[col * rowsN + row];
                        }
                    }
                }
            }
        }
    }

    if (applyLegacyHyp && (hypVal == 2 || hypVal == 3)) {
        const size_t blockBits = (size_t)bitInterleaverRows() * (size_t)bitInterleaverCols();
        if (hypVal == 2 && modBps >= 2) {
            for (size_t i = 0; i < blockBits; i++) {
                const float t = outDeint[i]; outDeint[i] = outDeint[blockBits + i]; outDeint[blockBits + i] = t;
            }
        } else if (hypVal == 3) {
            const size_t half = (size_t)kLdpcLength / 2;
            const int cwN = 15 * modBps;
            for (int c = 0; c < cwN; c++)
                for (size_t i = 0; i < half; i++) {
                    const size_t a = (size_t)c * kLdpcLength + i, b = a + half;
                    const float t = outDeint[a]; outDeint[a] = outDeint[b]; outDeint[b] = t;
                }
        }
    }
}

// ---------------------------------------------------------------------------------------------------
// One slot of carriers in: the data carriers, the soft bits, the bit de-interleaver, the LDPC.
void ChainState::pushSlot(const cf32* carriers, size_t count) {
    const Geometry& g = geometry();
    const size_t slotCarriers = (size_t)g.symbols * (size_t)g.validCarriers;
    if (count < slotCarriers) return;

    TxInfo info;
    slotTxInfo(carriers, info);
    const cf32 gain = slotGain(carriers);
    if (math::mag(gain) < 1e-12f) return;            // no signal at all

    symBuf.resize((size_t)g.payloadCarriers);
    {
        DECT2_STAGE("cmmb.pick");
        const DataCarriers& data = dataCarriers();
        cf32* o = symBuf.data();
        for (int n = 0, left = g.payloadCarriers; left > 0; n++) {
            const cf32* c = carriers + (size_t)n * (size_t)g.validCarriers;
            const uint16_t* pos = data.pos[n & 1].data();
            const int k = std::min(left, g.dataCarriers);
            for (int i = 0; i < k; i++) o[i] = c[pos[i]];
            o += k; left -= k;
        }
    }
    static const bool dumpP = std::getenv("CMMB_DUMPP") != nullptr;
    if (dumpP) {
        static int done = 0;
        if (done < 1) {
            done++;
            FILE* f = dect2::saveFopen("/Volumes/data-ext/tmp/cmmb_pilots.txt", "w");
            if (f) {
                for (int n = 0; n < g.symbols; n++) {
                    const cf32* c = carriers + (size_t)n * (size_t)g.validCarriers;
                    for (int i = 0; i < g.validCarriers; i++) {
                        if (!isScatteredPilot(n, i)) continue;
                        std::fprintf(f, "%d %d %.6f %.6f\n", n, i, (double)c[i].real(), (double)c[i].imag());
                    }
                }
                std::fclose(f);
            }
        }
    }

    // In blocking mode, let any in-flight Slot 0 finish updating CMCT before routing the next slot.
    if (workers > 0 && blocking.load() && !forceTs && info.slotNumber != 0) {
        std::unique_lock<std::mutex> lk(mu);
        doneCv.wait(lk, [this] { return stop || clchInFlight == 0 || !blocking.load(); });
    }

    bool active = false;
    int routedMfId = -1;
    CmctMf routedMf;
    bool haveRoutedMf = false;
    uint64_t curEsgMfMask = 0;
    {
        std::lock_guard<std::mutex> lk(cmctMu);
        active = cmctActive;
        curEsgMfMask = esgMfMask;
        if (active && info.slotNumber >= 1 && info.slotNumber < 40) {
            routedMfId = slotToMf[info.slotNumber];
            if (routedMfId >= 1) {
                auto it = cmctMfs.find(routedMfId);
                if (it != cmctMfs.end()) {
                    routedMf = it->second;
                    haveRoutedMf = true;
                }
            }
        }
    }

    gSlotSeq++;
    // Case A: Slot 0 CLCH
    if (!forceTs && info.slotNumber == 0) {
        if (active) {
            buildSoftLlr(Modulation::Bpsk, false, deintBuf);
            Job job;
            job.sync = info.byteInterleaverSync;
            job.slotNumber = 0;
            job.isClch = true;
            job.rate = LdpcRate::Half;
            job.nCw = 15;
            job.skippedBefore = pendingSkipBeforeNext;
            pendingSkipBeforeNext = 0;
            job.llr = deintBuf;
            submit(std::move(job));
            return;
        }
        buildSoftLlr(cfg.mod, true, deintBuf);
        Job job;
        job.sync = info.byteInterleaverSync;
        job.slotNumber = 0;
        job.rate = cfg.rate;
        job.nCw = nCw;
        job.skippedBefore = pendingSkipBeforeNext;
        pendingSkipBeforeNext = 0;
        job.llr = deintBuf;
        if (cfg.mod == Modulation::Bpsk && cfg.rate != LdpcRate::Half) {
            job.clchProbeLlr = deintBuf;
        } else if (cfg.mod != Modulation::Bpsk && looksBpskSlot(symBuf)) {
            buildSoftLlr(Modulation::Bpsk, false, probeDeintBuf);
            job.clchProbeLlr = probeDeintBuf;
        }
        submit(std::move(job));
        return;
    }

    // Case B: CMCT-routed business/ESG slot
    if (!forceTs && active && info.slotNumber >= 1 && info.slotNumber < 40) {
        const bool isEsgMf = (routedMfId >= 1 && routedMfId < 64) && ((curEsgMfMask & (1ull << routedMfId)) != 0);
        if (!haveRoutedMf || !routedMf.modValid || !routedMf.ldpcValid ||
            routedMf.scrambler != cfg.scramblerOption ||
            (mfFilter >= 0 && routedMfId != mfFilter && !isEsgMf)) {
            pendingSkipBeforeNext++;
            return;
        }
        buildSoftLlr(routedMf.mod, false, deintBuf);
        Job job;
        job.sync = info.byteInterleaverSync;
        job.slotNumber = info.slotNumber;
        job.mfId = routedMfId;
        job.rate = routedMf.ldpc;
        job.nCw = 15 * bitsPerSymbol(routedMf.mod);
        job.skippedBefore = pendingSkipBeforeNext;
        pendingSkipBeforeNext = 0;
        routedMf.subframes.clear();
        job.hasRoutedMf = true;
        job.routedMf = std::move(routedMf);
        job.llr = deintBuf;
        submit(std::move(job));
        return;
    }

    // Case C: Legacy fixed-config fallback (pre-CLCH or CMMB_TS=1)
    buildSoftLlr(cfg.mod, true, deintBuf);
    Job job;
    job.sync = info.byteInterleaverSync;
    job.slotNumber = info.slotNumber;
    job.rate = cfg.rate;
    job.nCw = nCw;
    job.skippedBefore = pendingSkipBeforeNext;
    pendingSkipBeforeNext = 0;
    job.llr = deintBuf;
    if (std::getenv("CMMB_DUMP2")) {
        static int dumped = 0;
        if (dumped < 1) {
            dumped++;
            FILE* f = dect2::saveFopen("/Volumes/data-ext/tmp/cmmb_slot.bin", "wb");
            if (f) {
                std::fwrite(deintBuf.data(), sizeof(float), deintBuf.size(), f);
                std::fclose(f);
            }
        }
    }
    submit(std::move(job));
}

} // namespace dect2::cmmb

namespace dect2::cmmb {

// The chain.
Chain::Chain(const TxConfig& cfg, int workers) : state_(std::make_shared<ChainState>()) {
    state_->start(cfg, workers);
}

Chain::~Chain() {
    if (state_) state_->shutdown();
}

void Chain::pushSlot(const cf32* carriers, size_t count) { state_->pushSlot(carriers, count); }

void Chain::setRawMfsCallback(RawMfsCb cb) {
    std::lock_guard<std::mutex> lk(state_->rawCbMu);
    state_->rawMfsCb = std::move(cb);
}

void Chain::poll(const PacketCb& cb) { state_->collect(cb, false); }

void Chain::flush(const PacketCb& cb) { state_->collect(cb, true); }

void Chain::setBlocking(bool on) { state_->blocking = on; }

void Chain::pauseWorkerForTest(bool on) {
    {
        std::lock_guard<std::mutex> lk(state_->mu);
        state_->paused = on;
    }
    state_->cv.notify_all();
}

Chain::Stats Chain::stats() const {
    std::lock_guard<std::mutex> lk(state_->mu);
    return state_->st;
}

bool Chain::slotConfig(int slotNumber, TxConfig& out, double* muxNetMbps) const {
    out = state_->cfg;
    std::lock_guard<std::mutex> lk(state_->cmctMu);
    if (!state_->cmctActive || state_->forceTs) {
        if (muxNetMbps) *muxNetMbps = -1.0;
        return true;
    }
    if (muxNetMbps) {
        double total = 0.0;
        const auto& pt = payloadTable();
        for (const auto& kv : state_->cmctMfs) {
            const CmctMf& mf = kv.second;
            if (!mf.modValid || !mf.ldpcValid || mf.slots.empty()) continue;
            for (const Payload& p : pt) {
                if (p.mod == mf.mod && p.rate == mf.ldpc && p.rs == mf.rs) {
                    total += p.kbpsPerSlot * (double)mf.slots.size() / 1000.0;
                    break;
                }
            }
        }
        *muxNetMbps = total;
    }
    if (slotNumber == 0) {
        out.mod = Modulation::Bpsk;
        out.rate = LdpcRate::Half;
        out.rs = RsCode::R240;
        return true;
    }
    if (slotNumber >= 1 && slotNumber < 40) {
        const int mfId = state_->slotToMf[slotNumber];
        auto it = state_->cmctMfs.find(mfId);
        if (it != state_->cmctMfs.end() && it->second.modValid && it->second.ldpcValid) {
            out.mod = it->second.mod;
            out.rate = it->second.ldpc;
            out.rs = it->second.rs;
            out.scramblerOption = it->second.scrambler;
            return true;
        }
    }
    return false;
}

} // namespace dect2::cmmb
