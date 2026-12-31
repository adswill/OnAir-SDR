// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/auracast/auracast_rx.h"
#include "auracast_bank.h"
#include "../ble/ble_simd.h"
#include "dect2/auracast/auracast_big.h"
#include "dect2/auracast/auracast_crypto.h"
#include "dect2/auracast/auracast_lc3.h"
#include "dect2/ble/ble_proto.h"
#include "dect2/common/bits.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <array>
#include <bit>
#include <map>
#include <cmath>
#include <cstring>
#include <deque>
#include <functional>
#include <mutex>

namespace dect2 {

namespace {
using dect2::math::kPi;
constexpr double kOut = 4e6;                     // the demodulators' rate: 4 samples per bit of the LE 1M PHY
constexpr int kSps = 4, kMean = 160;
constexpr int kLag = 120;                        // a bit is sliced against the mean of the kMean samples that end this much after it: from the first address bit on they are
                                                 // the packet's own. With the samples before the bit it is the noise before the packet, and an offset of 100 kHz loses the address.
constexpr int kBlock = 256;                      // 4 Msps samples of a channel made at a time, at most
constexpr int kKeep = 12288;                     // samples of the past that stay: the longest BIS subevent with the widest search (10 300), and seedBig's 8000
constexpr float kHzUnit = 2;                     // the frequencies are integers in this unit: exact sums, and room for 4 x kMean of the largest
constexpr int kMaxBytes = ble::kMaxPdu + 3;
constexpr int kNeed = (kMaxBytes * 8 + 2) * kSps + 8;
constexpr int kSps2 = 2;                         // LE 2M: 2 Msym/s in a 4 Msps channel
constexpr int kStartOff2 = 95;                   // the same for the 2M PHY (16 + 31 bits at 2 samples, plus half a bit)
constexpr int kStartOff = 158;                   // preamble start to the sample read for the last access address bit (8 + 31 bits at kSps, plus half a bit)
constexpr int kLostEvents = 150;                 // BIG events without a good PDU before the timing lock is dropped
constexpr double kAddrSec = 30;                  // a sync address nothing came on for this long, and no announcement named, leaves the search list
constexpr int kNoInfo = 3, kNoInfoMiss = 8;      // the BIG has ended: periodic packets in a row without its BIGInfo, and events in a row without a PDU

// The bits of a packet after its access address, which gave the frequency of the ones and that of the zeros. Their middle follows the carrier slowly
// (over about 1 / kTrack bits; Bluetooth allows 50 kHz of drift in a packet); a click of the discriminator counts for no more than a wrong bit.
struct BitSlicer {
    static constexpr double kTrack = 1.0 / 256;
    double mid, half;
    BitSlicer(double one, double zero) : mid((one + zero) / 2), half((one - zero) / 2) {}
    bool operator()(double v) {
        const bool one = v > mid;
        mid += kTrack * std::clamp(v - mid - (one ? half : -half), -half, half);
        return one;
    }
};

// A channel is demodulated only while there is something on it. Of every block an eighth of its outputs is made first, and their power held against the
// channel's own noise. A packet that can be read is five times the noise or more, and longer than two blocks: one that begins at the end of a block is
// seen in the next, so a channel that wakes also gets the block before, and one that goes quiet runs on for kHold blocks.
constexpr int kLook = 32, kLookStep = kBlock / kLook;
constexpr float kLoud = 2.5f, kClip = 8;         // times the noise: what wakes a channel, and what one sample counts for at most
constexpr int kHold = 2;
constexpr int kRelearn = 256;                    // blocks (16 ms, longer than any packet): loud all that time, the quietest of them is the noise

struct SyncAddr { uint32_t aa, crc; int bc; double heard = 0; };   // bc: index into the broadcast table (-1 for the advertising address); heard: when it was last of use

}

struct AuracastReceiver::Impl {
    mutable std::mutex mu;
    double rate = 0, centerHz = 0, offset = 0;
    std::vector<AuracastBroadcast> table;
    std::vector<SyncAddr> aas;
    uint64_t good = 0;
    uint64_t telSeq = 0; double telAt = -1; size_t logged = 0;     // telemetry(): the number of the last one built, when, and the broadcasts already logged
    std::function<void(const std::string&)> logCb;
    double sec = 0, swept = 0;           // swept: when the search list was last cleaned
    int64_t nIn = 0;
    // Front end: the input is mixed by the distance of the channels' grid from the centre (one mixer for all) and collected in whole blocks of K samples,
    // whatever the calls bring, so nothing depends on them; auracast_bank.h makes every channel of it.
    int L = 1, L2 = 1, K = 1, fill = 0;
    double step = 1;                     // input samples per output; output k is filtered from the L samples up to input round(k step)
    std::vector<std::complex<float>> stepTab;
    std::complex<double> lo{1, 0}, loBlock{1, 0};
    std::vector<float> hr, hi;           // the mixed input from sample inBase on
    int64_t inBase = 0, inKeep = 0, nBlock = 0, outK = 0;   // how much of it stays; the input sample the block starts at; the next output
    auracast::ChannelBank bank;
    std::vector<float> taps2;            // the filter of the LE 2M path
    // Demodulators: the samples base .. done - 1 of every channel are kept
    int64_t base = 0, done = 0;
    struct Block {                       // the outputs of a block of input
        int64_t from = 0, start = 0;     // the input sample it starts at; the position of the first output demodulated with it
        int no = 0, cnt = 0;             // outputs; samples demodulated, a multiple of 64
        int left = 0, rest = 0;          // filtered samples that wait for the next multiple of 64, before it and after it
        int at[auracast::ChannelBank::kMaxOut] = {}, idx[auracast::ChannelBank::kMaxOut] = {};   // at: from the start of the block
    };
    Block cur, prev;
    std::vector<float> lookR, lookI;     // kLook + 8 for each channel

    struct Chan {
        int idx = 0; double offHz = 0;
        std::vector<float> yr, yi;       // one sample of the past, then those filtered and not yet searched
        std::complex<float> turn{1, 0};  // from the phase of one block to that of the next
        int32_t fz[3 + kBlock + 64] = {};      // the frequency of each sample (kHzUnit), the last three of the past first
        int32_t mean = 0;                // the sum of the last kMean of sm (integers: exact, it cannot drift)
        uint64_t hard[2] = {};           // the hard bits of the last 128 samples
        std::vector<int32_t> sm;         // the frequency summed over a bit
        std::vector<float> pw;           // the power
        int64_t skipUntil = 0, doneUntil = 0;
        struct Cand { int64_t at; uint32_t aa; };
        std::deque<Cand> cands;
        float noise = 0, lower = 0, least = 0;   // the noise learnt (0: not yet); the last look if it was far below; the lowest since loud was 0
        int loud = 0, hold = 0;          // loud blocks (quiet ones count back); blocks still to run
        bool ran = false;                // the last block was demodulated
        std::vector<float> cos2, sin2;   // the LE 2M filter shifted to the channel (made when first needed)
    };
    std::vector<Chan> chans;
    std::vector<float*> outR, outI;

    // ---- BIG following
    struct Slot { double t; int bis, se, ch; uint64_t counter; };
    struct BisState { auracast::IsoalReassembler iso; };
    struct Big {
        int bc = -1; auracast::BigInfo bi;
        bool locked = false, built = false, gotAny = false, gotTiming = false;
        double a0 = 0, period = 0, nominal = 0; uint64_t eRef = 0, ev = 0;
        std::vector<Slot> slots; size_t pos = 0; int missRun = 0;
        std::vector<BisState> bis;
        bool haveKey = false; uint8_t gsk[16] = {};
        bool micGood = false, micBad = false;    // PDUs whose MIC fitted the key, and that did not
        int noInfo = 0;                          // periodic packets in a row without its BIGInfo
        // BIG Control PDUs: the last CSSN acted on, and the changes waiting for their instant (16-bit, compared with the event counter)
        int cssn = -1; bool dead = false;
        bool pendMap = false; uint64_t newMap = 0; uint16_t mapInstant = 0;
        bool pendTerm = false; uint8_t termReason = 0; uint16_t termInstant = 0;
    };
    std::vector<Big> bigs;
    std::map<uint32_t, std::array<uint8_t, 16>> codes;   // Broadcast Codes the user typed in, by broadcast ID
    std::vector<AuracastSdu> sdus;
    // LC3 sound, one stream per (broadcast, BIS)
    struct AudioStream { auracast::Lc3Stream dec; bool tried = false; bool haveLast = false; uint64_t last = 0; std::vector<float> pcm; int rate = 0, channels = 0; std::string why; };
    std::map<std::pair<int, int>, AudioStream> streams;
    // The BASE settings of BIS number bis, or false (not LC3 / no BASE yet)
    static bool lc3ConfigOf(const AuracastBroadcast& tb, int bis, auracast::Lc3Config& c) {
        if (!tb.hasBase) return false;
        for (const auto& sg : tb.base.subgroups)
            for (size_t k = 0; k < sg.bisIndex.size(); k++) {
                if (sg.bisIndex[k] != bis) continue;
                if (sg.codingFormat != 0x06) return false;
                const uint32_t alloc = k < sg.bisChanAlloc.size() && sg.bisChanAlloc[k] ? sg.bisChanAlloc[k] : sg.chanAlloc;
                c.samplingHz = sg.samplingHz; c.frameMs = sg.frameMs; c.octets = sg.octets; c.framesPerSdu = std::max(1, sg.framesPerSdu);
                c.channels = std::max(1, (int)dect2::bits::popcount((uint64_t)alloc));
                return true;
            }
        return false;
    }
    void audioSdu(int bc, int bis, uint64_t index, const std::vector<uint8_t>& data) {
        AuracastBroadcast& tb = table[(size_t)bc];
        auracast::Lc3Config cfg;
        if (!lc3ConfigOf(tb, bis, cfg)) return;
        AudioStream& st = streams[{bc, bis}];
        if (!st.tried || (st.dec.configured() && !(st.dec.config() == cfg))) {
            st.tried = true; std::string why;
            if (st.dec.configure(cfg, why)) {
                if (st.rate != cfg.samplingHz || st.channels != cfg.channels) st.pcm.clear();   // sound of another format that nobody took
                st.rate = cfg.samplingHz; st.channels = cfg.channels; st.why.clear();
            }
            else st.why = why;
            st.haveLast = false;
        }
        if (!st.dec.configured()) return;
        const int lost = st.haveLast && index > st.last + 1 ? (int)std::min<uint64_t>(index - st.last - 1, 16) : 0;
        st.haveLast = true; st.last = index;
        const size_t before = st.pcm.size();
        if (!st.dec.decodeSdu(data.data(), data.size(), lost, st.pcm)) return;
        const uint64_t frames = (st.pcm.size() - before) / ((size_t)st.dec.samplesPerFrame() * (size_t)cfg.channels);
        tb.audioFrames += frames; tb.audioConcealed = st.dec.concealed();
        if (!tb.audioReceived) { tb.audioReceived = true; refreshStatus(tb); }
        const size_t cap = (size_t)st.rate * 10 * (size_t)cfg.channels;
        if (st.pcm.size() > cap) st.pcm.erase(st.pcm.begin(), st.pcm.begin() + (ptrdiff_t)(st.pcm.size() - cap));
    }
    Impl() { aas.push_back({ble::kAdvAccess, ble::kAdvCrcInit, -1}); }

    void init() {
        chans.clear();
        bigs.clear();
        for (auto& b : table) b.bigLocked = false;
        for (auto& kv : streams) kv.second.haveLast = false;
        nIn = 0; sec = 0; swept = 0; telAt = -1;
        for (SyncAddr& a : aas) a.heard = 0;
        if (!(rate >= 7.9e6)) return;
        for (int f = 2402; f <= 2480; f += 2) {   // by frequency: the bank wants them side by side
            const double off = f * 1e6 - offset - centerHz;
            if (!(std::fabs(off) <= rate / 2 - 0.75e6)) continue;
            Chan c;
            for (int ch = 0; ch < 40; ch++) if ((int)std::lround(ble::channelMhz(ch)) == f) c.idx = ch;
            c.offHz = off;
            chans.push_back(std::move(c));
        }
        if (chans.empty()) return;
        step = rate / kOut;
        const int whole = step == std::floor(step) ? (int)step : 0;
        K = (int)std::floor(kBlock * step);
        L = std::max(15, (int)std::ceil(6.5 * rate / 1e6)) | 1;
        L2 = std::max(15, (int)std::ceil(3.5 * rate / 1e6)) | 1;
        std::vector<float> taps;
        makeTaps(taps, L, 650e3);
        makeTaps(taps2, L2, 1150e3);
        bank.configure(taps, 2e6 / rate, (int)chans.size(), whole, K);
        const double w = -2 * kPi * chans[(size_t)bank.mid].offHz / rate;
        stepTab.resize((size_t)K);
        for (int j = 0; j < K; j++) stepTab[(size_t)j] = std::complex<float>(std::polar(1.0, w * j));
        lo = 1; loBlock = std::polar(1.0, w * K);
        fill = 0; nBlock = 0; outK = 0;
        keepInput(L + K + 8);            // the block before can still be made
        inBase = -inKeep;
        std::fill(hr.begin(), hr.end(), 0.f); std::fill(hi.begin(), hi.end(), 0.f);
        base = -kKeep; done = 0; cur = prev = Block();
        lookR.assign(chans.size() * (kLook + 8), 0.f); lookI = lookR;
        for (size_t i = 0; i < chans.size(); i++) {
            Chan& c = chans[i];
            c.yr.assign((size_t)(1 + 64 + auracast::ChannelBank::kMaxOut), 0.f); c.yi = c.yr;
            c.turn = std::complex<float>(std::polar(1.0, 2 * kPi * std::remainder(((int)i - bank.mid) * 2e6 / rate * K, 1.0)));
            c.sm.assign((size_t)(2 * kKeep + 2 * kBlock), 0); c.pw.assign(c.sm.size(), 0.f);
        }
        outR.resize(chans.size()); outI.resize(chans.size());
    }

    // At least n samples of the mixed input stay from now on
    void keepInput(int64_t n) {
        inKeep = n;
        const size_t room = (size_t)(n + n / 2 + 8 * (int64_t)K + 2 * L + 32);
        if (hr.size() != room && (hr.size() < room || nBlock == 0)) { hr.resize(room, 0.f); hi.resize(room, 0.f); }
    }

    void makeTaps(std::vector<float>& t, int n, double cutoffHz) {
        t.assign((size_t)n, 0.f);
        const double fc = cutoffHz / rate;
        double sum = 0;
        for (int i = 0; i < n; i++) {
            const double m = i - (n - 1) / 2.0;
            const double s = m == 0 ? 2 * fc : std::sin(2 * kPi * fc * m) / (kPi * m);
            const double w = 0.54 - 0.46 * std::cos(2 * kPi * i / (n - 1));
            t[(size_t)i] = (float)(s * w); sum += s * w;
        }
        for (float& v : t) v = (float)(v / sum);
        std::reverse(t.begin(), t.end());
    }

    void feed(const cf32* x, size_t n) {
        while (n > 0) {
            const int k = (int)std::min<size_t>(n, (size_t)(K - fill));
            const size_t o = (size_t)(nBlock - inBase + fill);
            ble::mix(reinterpret_cast<const float*>(x), reinterpret_cast<const float*>(stepTab.data() + fill), hr.data() + o, hi.data() + o, k);   // broken samples become zeros
            fill += k; x += k; n -= (size_t)k;
            if (fill == K) { block(); fill = 0; }
        }
    }

    void block() {
        if (lo != 1.0 || loBlock != 1.0) {
            ble::rotate(hr.data() + (nBlock - inBase), hi.data() + (nBlock - inBase), (float)lo.real(), (float)lo.imag(), K);
            lo *= loBlock; lo /= std::abs(lo);
        }
        std::swap(cur, prev);
        cur.from = nBlock; cur.start = done; cur.left = prev.rest; cur.no = 0;
        const bool whole = step == std::floor(step);
        for (; cur.no < auracast::ChannelBank::kMaxOut; cur.no++, outK++) {
            const int64_t f = (int64_t)std::floor((double)outK * step + 0.5) - nBlock;
            if (f >= K) break;
            cur.at[cur.no] = (int)f - L + 1; cur.idx[cur.no] = whole ? cur.no : (int)f;
        }
        const int cnt = cur.cnt = (cur.left + cur.no) & ~63;
        cur.rest = cur.left + cur.no - cnt;
        if (done + cnt - base > (int64_t)chans[0].sm.size()) {   // the past that is still needed to the front
            const size_t drop = (size_t)(done - kKeep - base);
            for (Chan& c : chans) {
                std::memmove(c.sm.data(), c.sm.data() + drop, sizeof(int32_t) * (size_t)kKeep);
                std::memmove(c.pw.data(), c.pw.data() + drop, sizeof(float) * (size_t)kKeep);
            }
            base += (int64_t)drop;
        }
        look();
        bool again = false;
        for (Chan& c : chans) again |= c.hold > 0 && !c.ran && prev.no > 0;
        if (again) run(prev, [](const Chan& c) { return c.hold > 0 && !c.ran; });
        run(cur, [](const Chan& c) { return c.hold > 0; });
        for (Chan& c : chans) {
            if (c.hold == 0) std::fill_n(c.sm.begin() + (ptrdiff_t)(done - base), cnt, 0);   // nothing is found there
            c.ran = c.hold > 0;
        }
        done += cnt;
        nBlock += K; nIn = nBlock;
        sec = (double)nIn / rate;
        for (Chan& c : chans) process(c);
        if (!bigs.empty()) runBigs();
        if (sec - swept >= 1) {
            swept = sec;
            std::lock_guard<std::mutex> lk(mu);
            aas.erase(std::remove_if(aas.begin(), aas.end(), [&](const SyncAddr& a) { return a.bc >= 0 && sec - a.heard > kAddrSec; }), aas.end());
        }
        if ((size_t)(nBlock - inBase + K + 2 * L + 32) > hr.size()) {
            const size_t drop = (size_t)(nBlock - inKeep - inBase);
            std::memmove(hr.data(), hr.data() + drop, sizeof(float) * (size_t)inKeep);
            std::memmove(hi.data(), hi.data() + drop, sizeof(float) * (size_t)inKeep);
            inBase += (int64_t)drop;
        }
    }

    // Which channels have something on them in the block cur
    void look() {
        int at[kLook], idx[kLook];
        for (int k = 0; k < kLook; k++) { const int o = std::min(k * kLookStep + kLookStep / 2, cur.no - 1); at[k] = cur.at[o]; idx[k] = 0; }
        for (size_t i = 0; i < chans.size(); i++) { outR[i] = lookR.data() + i * (kLook + 8); outI[i] = lookI.data() + i * (kLook + 8); }
        auracast::bankRun(bank, hr.data() + (cur.from - inBase), hi.data() + (cur.from - inBase), at, idx, kLook, outR.data(), outI.data());   // the oscillators do not matter for the power
        for (size_t i = 0; i < chans.size(); i++) {
            Chan& c = chans[i];
            const float p = auracast::clippedPower(outR[i], outI[i], c.noise > 0 ? kClip * c.noise : 1e30f, kLook) / kLook;
            if (c.hold > 0) c.hold--;
            if (!(p > 0)) continue;             // lost samples: they say nothing about the noise
            c.least = c.loud > 0 ? std::min(c.least, p) : p;
            if (p > kLoud * c.noise) {
                c.hold = 1 + kHold; c.lower = 0;
                if (++c.loud >= kRelearn) { c.noise = c.least; c.loud = 0; }
                continue;
            }
            c.loud = std::max(0, c.loud - 8);
            if (p > 0.5f * c.noise) { c.noise += (p - c.noise) / 32; c.lower = 0; }
            else if (c.lower > 0) { c.noise = std::max(p, c.lower); c.lower = 0; }   // twice in a row: once is the edge of lost samples
            else c.lower = p;
        }
    }

    // Filters and demodulates a block of the channels that want it
    template <class F> void run(const Block& b, F wanted) {
        bool any = false;
        for (size_t i = 0; i < chans.size(); i++) {
            Chan& c = chans[i];
            const bool w = wanted(c);
            any |= w;
            if (w && !c.ran) {                  // nothing goes before it but what is kept of the last block that ran
                std::fill(c.yr.begin(), c.yr.end(), 0.f); std::fill(c.yi.begin(), c.yi.end(), 0.f);
                std::fill_n(c.fz, 3, 0); c.hard[0] = c.hard[1] = 0;
                const int32_t* s = c.sm.data() + (b.start - base);
                c.mean = 0;
                for (int k = 1; k <= kMean; k++) c.mean += s[-k];
            }
            outR[i] = w ? c.yr.data() + 1 + b.left : nullptr; outI[i] = w ? c.yi.data() + 1 + b.left : nullptr;
        }
        if (!any) return;
        auracast::bankRun(bank, hr.data() + (b.from - inBase), hi.data() + (b.from - inBase), b.at, b.idx, b.no, outR.data(), outI.data());
        for (size_t i = 0; i < chans.size(); i++) if (outR[i]) { demod(chans[i], b); chans[i].ran = true; }
    }

    // The samples of a block (a multiple of 64): their frequency, the smoothing, the slicer against a mean around each bit, and the access addresses in the hard bits (kLag late)
    void demod(Chan& c, const Block& b) {
        const int cnt = b.cnt, left = b.rest;
        const size_t o = (size_t)(b.start - base);
        int32_t* s = c.sm.data() + o;
        ble::discriminate(c.yr.data() + 1, c.yi.data() + 1, (float)(kOut / (2 * kPi)) / kHzUnit, c.fz + 3, cnt);
        ble::box(c.fz + 3, s, cnt);
        std::memmove(c.fz, c.fz + cnt, 3 * sizeof c.fz[0]);
        ble::power(c.yr.data() + 1, c.yi.data() + 1, c.pw.data() + o, cnt);
        std::memmove(c.yr.data(), c.yr.data() + cnt, sizeof(float) * (size_t)(left + 1));
        std::memmove(c.yi.data(), c.yi.data() + cnt, sizeof(float) * (size_t)(left + 1));
        ble::rotate(c.yr.data(), c.yi.data(), c.turn.real(), c.turn.imag(), left + 1);
        int32_t cmp[kBlock + 64];              // below 0: a one
        c.mean = ble::slice(s, kMean, kLag, c.mean, cmp, cnt);
        for (int j = 0; j < cnt; j += 64) {
            const int64_t p0 = b.start + j - kLag;    // the position of bit 0
            const uint64_t w = ble::signBits64(cmp + j), h1 = c.hard[1], h0 = c.hard[0];
            c.hard[0] = h1; c.hard[1] = w;
            for (;;) {                          // the earliest position any of the addresses ends at, the first of them if several do
                int first = 64, which = -1;
                for (size_t a = 0; a < aas.size(); a++) {
                    uint64_t one, hit = ble::matchAddress(aas[a].aa, w, h1, h0, one);
                    const int64_t from = std::max<int64_t>(c.skipUntil, kMean + 1) - p0;
                    if (from >= 64) hit = 0; else if (from > 0) hit &= ~0ull << from;
                    if (hit && std::countr_zero(hit) < first) { first = std::countr_zero(hit); which = (int)a; }
                }
                if (which < 0) break;
                c.cands.push_back({p0 + first, aas[(size_t)which].aa});
                c.skipUntil = p0 + first + kSps;
            }
        }
    }

    void process(Chan& c) {
        while (!c.cands.empty() && c.cands.front().at + kNeed < done) {
            const Chan::Cand cd = c.cands.front();
            c.cands.pop_front();
            if (cd.at < c.doneUntil) continue;
            decode(c, cd);
        }
    }

    void decode(Chan& c, const Chan::Cand& cd) {
        const auto known = std::find_if(aas.begin(), aas.end(), [&](const SyncAddr& a) { return a.aa == cd.aa; });
        if (known == aas.end()) return;               // it left the list since
        const SyncAddr sa = *known;
        auto at = [&](int64_t k) { return (float)c.sm[(size_t)(k - base)] * (kHzUnit / kSps); };
        int64_t best = -1; double bestEye = -1e30, m1b = 0, m0b = 0;
        for (int d = -1; d < kSps; d++) {
            const int64_t p = cd.at + d;
            if (p - 31 * kSps < 0) continue;
            double m1 = 0, m0 = 0; int n1 = 0, n0 = 0;
            for (int k = 0; k < 32; k++) {
                const float v = at(p - (31 - k) * kSps);
                if (sa.aa >> k & 1) { m1 += v; n1++; } else { m0 += v; n0++; }
            }
            if (!n1 || !n0) return;
            m1 /= n1; m0 /= n0;
            if (m1 - m0 > bestEye) { bestEye = m1 - m0; best = p; m1b = m1; m0b = m0; }
        }
        if (best < 0 || bestEye < 2 * 60e3) return;
        BitSlicer bit(m1b, m0b);
        auto byteAt = [&](int i) {   // data byte i after the access address: one after the other
            int v = 0;
            for (int b = 0; b < 8; b++) if (bit(at(best + (int64_t)(i * 8 + b + 1) * kSps))) v |= 1 << b;
            return v;
        };
        if (best + (int64_t)(2 * 8 + 1) * kSps >= done) return;
        const uint8_t raw[2] = {(uint8_t)byteAt(0), (uint8_t)byteAt(1)};
        uint8_t hdr[2] = {raw[0], raw[1]};
        ble::whiten(hdr, 2, c.idx);
        if ((hdr[0] & 0x0F) != 7) return;
        const int total = 2 + hdr[1] + 3;
        if (best + (int64_t)(total * 8 + 1) * kSps >= done) return;
        std::vector<uint8_t> pdu((size_t)total);
        for (int i = 0; i < total; i++) pdu[(size_t)i] = i < 2 ? raw[i] : (uint8_t)byteAt(i);
        ble::whiten(pdu.data(), pdu.size(), c.idx);
        const uint32_t crc = (uint32_t)pdu[(size_t)total - 3] | (uint32_t)pdu[(size_t)total - 2] << 8 | (uint32_t)pdu[(size_t)total - 1] << 16;
        if (ble::crc24(pdu.data(), (size_t)total - 3, sa.crc) != crc) return;
        c.doneUntil = best + (int64_t)total * 8 * kSps;
        double pw = 0; int cnt = 0;
        for (int64_t k = best - 31 * kSps; k < best + (int64_t)total * 8 * kSps && k < done; k++) { pw += c.pw[(size_t)(k - base)]; cnt++; }
        const float rssi = cnt ? (float)(10 * std::log10(pw / cnt + 1e-20)) : -200.f;
        auracast::ExtPdu e;
        if (!auracast::parseExt(pdu.data(), (size_t)total - 3, e)) return;
        std::lock_guard<std::mutex> lk(mu);
        good++;
        handle(c, sa, e, rssi, best - kStartOff);
    }

    void handle(Chan& c, const SyncAddr& sa, const auracast::ExtPdu& e, float rssi, int64_t pktStart) {
        int bc = sa.bc;
        auracast::Announce an;
        auracast::parseAnnounce(e.data, an);
        auracast::parseAcad(e.acad, an);
        if (sa.bc < 0) {
            if (!e.hasAdvA || !(an.hasId || an.hasPublic)) return;   // not an Auracast announcement
            bc = -1;
            for (size_t i = 0; i < table.size(); i++) if (!memcmp(table[i].advA, e.advA, 6) && table[i].sid == e.sid) bc = (int)i;
            if (bc < 0) {
                AuracastBroadcast b;
                memcpy(b.advA, e.advA, 6); b.sid = e.sid; b.address = ble::addrText(e.advA); b.firstSec = sec;
                table.push_back(b); bc = (int)table.size() - 1;
            }
        }
        if (bc < 0) return;
        AuracastBroadcast& b = table[(size_t)bc];
        b.lastSec = sec;
        if (sa.bc < 0) {
            b.announcements++; b.rssiDbfs = rssi; b.channel = c.idx;
            if (an.hasId) { b.hasId = true; b.broadcastId = an.broadcastId; }
            if (!an.name.empty()) b.name = an.name;
            if (an.hasPublic) { b.hasPublic = true; b.encrypted = an.encrypted; b.standardQuality = an.standardQuality; b.highQuality = an.highQuality; if (!an.metaProgram.empty()) b.programInfo = an.metaProgram; if (!an.metaLanguage.empty()) b.language = an.metaLanguage; }
            if (e.hasSync) {
                b.hasSync = true; b.sync = e.sync;
                bool known = false;
                for (auto& a : aas) if (a.aa == e.sync.aa) { known = true; if (a.bc == bc) { a.crc = e.sync.crcInit; a.heard = sec; } }
                if (!known) aas.push_back({e.sync.aa, e.sync.crcInit, bc, sec});
            }
        } else {
            b.periodics++;
            for (auto& a : aas) if (a.aa == sa.aa) a.heard = sec;
            if (an.hasBase) {
                b.hasBase = true; b.base = an.base; b.numBis = an.base.numBis(); b.presentationDelayUs = an.base.presentationDelayUs;
                if (!an.base.subgroups.empty()) {
                    const auracast::BaseSubgroup& s = an.base.subgroups[0];
                    b.codingFormat = s.codingFormat; b.samplingHz = s.samplingHz; b.frameMs = s.frameMs; b.octets = s.octets;
                    if (!s.programInfo.empty()) b.programInfo = s.programInfo;
                    if (!s.language.empty()) b.language = s.language;
                }
            }
            if (an.hasBig) {
                b.hasBig = true; b.bigEncrypted = an.bigEncrypted; b.bigInfo = an.bigInfo;
                auracast::BigInfo bi;
                if (auracast::parseBigInfo(an.bigInfo.data(), an.bigInfo.size(), bi)) { b.bigPhy = bi.phy; seedBig(bc, bi, pktStart); }
            } else if (Big* bg = bigOf(bc)) {
                if (++bg->noInfo >= kNoInfo && (!bg->locked || bg->missRun >= kNoInfoMiss)) {   // the train goes on without the BIG
                    dropBig(bc);
                    b.hasBig = false; b.bigInfo.clear(); b.bigTerminated = true;
                }
            }
        }
        refreshStatus(b);
    }

    void refreshStatus(AuracastBroadcast& b) {
        const Big* bg = bigOf((int)(&b - table.data()));
        const bool enc = b.encrypted || b.bigEncrypted;
        if (enc && !b.keyKnown) b.audioStatus = "audio not received (encrypted broadcast: type its Broadcast Code to listen, metadata only until then)";
        else if (enc && bg && bg->micBad && !bg->micGood) b.audioStatus = "audio not received (the Broadcast Code does not fit: check it and type it again)";
        else if (b.bigTerminated) b.audioStatus = "audio stopped (the broadcaster ended this broadcast)";
        else if (b.bigLocked && b.audioReceived) b.audioStatus = "LC3 sound decoded (" + std::to_string(b.samplingHz) + " Hz)";
        else if (b.bigLocked && b.codingFormat != 0xFF && b.codingFormat != 0x06) b.audioStatus = "audio not received (this broadcast does not use LC3)";
        else if (b.bigLocked && !auracast::lc3Available()) b.audioStatus = "audio not received (install liblc3 for sound, see the ? help)";
        else if (b.bigLocked) b.audioStatus = "audio not received (the audio streams are received; waiting for the first sound)";
        else if (b.hasBig && b.bigPhy == 2) b.audioStatus = "audio not received (the audio streams use the long-range radio mode, which is not built in)";
        else if (b.hasBig) b.audioStatus = "audio not received (looking for the broadcast's audio streams)";
        else b.audioStatus = "audio not received (no audio stream information yet)";
    }

    // ---- the BIG follower
    static bool bigValid(const auracast::BigInfo& b) {
        if (b.numBis < 1 || b.numBis > 31 || b.nse < 1 || b.nse > 31 || b.bn < 1 || b.bn > 7 || b.nse % b.bn) return false;
        if (b.irc < 1 || b.irc > b.nse / b.bn || b.pto > 15 || b.maxPdu < 1 || b.isoIntervalUnits < 4 || b.isoIntervalUnits > 3200) return false;
        if (b.subInterval < 400 || b.bisSpacing < 400 || b.phy > 1 || dect2::bits::popcount((uint64_t)(b.chMap & ((1ull << 37) - 1))) < 2) return false;
        const double span = (b.numBis - 1.0) * b.bisSpacing + (b.nse - 1.0) * b.subInterval;
        return span + 400 <= b.isoIntervalUs();
    }

    Big* bigOf(int bc) {
        for (Big& b : bigs) if (b.bc == bc) return &b;
        return nullptr;
    }
    void dropBig(int bc) {
        bigs.erase(std::remove_if(bigs.begin(), bigs.end(), [&](const Big& b) { return b.bc == bc; }), bigs.end());
        table[(size_t)bc].bigLocked = false;
    }

    // What stays the same as long as a BIG lives (the offset, the payload counter and the channel map do not)
    static bool sameBig(const auracast::BigInfo& a, const auracast::BigInfo& b) {
        return a.seedAa == b.seedAa && a.baseCrcInit == b.baseCrcInit && a.encrypted == b.encrypted && !memcmp(a.giv, b.giv, sizeof a.giv) && !memcmp(a.gskd, b.gskd, sizeof a.gskd) &&
               a.isoIntervalUnits == b.isoIntervalUnits && a.numBis == b.numBis && a.nse == b.nse && a.bn == b.bn && a.subInterval == b.subInterval && a.pto == b.pto &&
               a.bisSpacing == b.bisSpacing && a.irc == b.irc && a.maxPdu == b.maxPdu && a.sduInterval == b.sduInterval && a.maxSdu == b.maxSdu && a.phy == b.phy && a.framed == b.framed;
    }

    // A BIG heard for the first time, or the one that took the place of the last: nothing of the last is used again, neither its key nor its events nor the sound decoders' past
    void startBig(Big& bg, int bc, const auracast::BigInfo& bi) {
        bg = Big(); bg.bc = bc; bg.bi = bi;
        AuracastBroadcast& tb = table[(size_t)bc];
        tb.bigLocked = tb.bigTerminated = tb.keyKnown = tb.audioReceived = false; tb.bigTerminateReason = 0;
        for (auto it = streams.lower_bound({bc, 0}); it != streams.end() && it->first.first == bc;) {
            if (it->first.second > bi.numBis) { it = streams.erase(it); continue; }
            it->second.tried = it->second.haveLast = false; ++it;
        }
    }

    // A BIGInfo heard in the periodic packet that started at pktStart (output samples): the BIG anchor lies offset .. offset + one unit after it
    void seedBig(int bc, const auracast::BigInfo& bi, int64_t pktStart) {
        if (!bigValid(bi)) { dropBig(bc); return; }
        const double unit = bi.offsetUnits300 ? 300.0 : 30.0;
        const double a0 = (double)pktStart + (bi.offsetUs() + unit / 2) * 4.0;
        const uint64_t eRef = bi.payloadCount / (uint64_t)bi.bn;
        Big* bg = bigOf(bc);
        if (!bg) { bigs.emplace_back(); bg = &bigs.back(); startBig(*bg, bc, bi); }
        else if (!sameBig(bg->bi, bi) || std::fabs(anchorOf(*bg, eRef) - a0) > bg->nominal / 4) startBig(*bg, bc, bi);   // another BIG, or its counter jumped
        bg->noInfo = 0;
        if (bg->locked) return;
        if (bi.phy == 1) keepInput((int64_t)std::ceil((kKeep + 2 * kBlock) * step) + L2 + L);   // its subevents are demodulated from the input, view2()
        bg->bi = bi;
        bg->nominal = bi.isoIntervalUs() * 4.0; bg->period = bg->nominal;
        bg->a0 = a0; bg->eRef = eRef;
        if (bg->bis.size() != (size_t)bi.numBis) {
            bg->bis.assign((size_t)bi.numBis, BisState());
            const int m = std::max(1, (int)std::llround(bi.isoIntervalUs() / std::max(1, bi.sduInterval)));
            for (BisState& s : bg->bis) s.iso.configure(bi.framed, std::max(1, bi.bn / m));
        }
        if (!bg->built && bg->pos == 0 && bg->ev == 0) {   // first time: the first event not yet over
            const double minT = (double)done - 8000;
            const double k = std::ceil((minT - bg->a0) / bg->period);
            bg->ev = bg->eRef + (k > 0 ? (uint64_t)k : 0);
        }
    }

    void buildEvent(Big& bg) {
        const auracast::BigInfo& b = bg.bi;
        bg.slots.clear();
        std::vector<int> chs;
        for (int n = 1; n <= b.numBis; n++) {
            if (!auracast::csa2Subevents(auracast::channelIdentifier(auracast::bisAccessAddress(b.seedAa, n)), b.chMap, (uint16_t)(bg.ev & 0xFFFF), b.nse, chs)) continue;
            for (int s = 1; s <= b.nse; s++) {
                const int g = (s - 1) / b.bn, j = (s - 1) % b.bn;
                const uint64_t src = g < b.irc ? bg.ev : bg.ev + (uint64_t)b.pto * (uint64_t)(g - b.irc + 1);
                bg.slots.push_back({((n - 1) * (double)b.bisSpacing + (s - 1) * (double)b.subInterval) * 4.0, n, s, chs[(size_t)(s - 1)], src * (uint64_t)b.bn + (uint64_t)j});
            }
        }
        // the control subevent: one PDU on the BIG Control link (bis 0), BIG_Control_Offset after the anchor (sequential: numBis x spacing, interleaved: NSE x sub interval; the larger of the two is the right one for either)
        const double ctrlOff = std::max(b.numBis * (double)b.bisSpacing, b.nse * (double)b.subInterval);
        if (!b.encrypted && ctrlOff + 400 <= b.isoIntervalUs() &&
            auracast::csa2Subevents(auracast::channelIdentifier(auracast::bisAccessAddress(b.seedAa, 0)), b.chMap, (uint16_t)(bg.ev & 0xFFFF), 1, chs))
            bg.slots.push_back({ctrlOff * 4.0, 0, 1, chs[0], 0});
        std::stable_sort(bg.slots.begin(), bg.slots.end(), [](const Slot& a, const Slot& c) { return a.t < c.t; });
        bg.pos = 0; bg.built = true; bg.gotAny = false; bg.gotTiming = false;
    }

    // The demodulated samples a subevent is looked for in: from .. end - 1, the frequency summed over a bit
    struct View { const int32_t* s = nullptr; int64_t from = 0, end = 0; int sps = kSps; float unit = kHzUnit / kSps; };
    std::vector<float> yr2, yi2;
    std::vector<int32_t> f2;
    // LE 2M: outputs from .. end - 1 of a channel, filtered for this subevent only. false when the input is gone or the channel is too near the edge.
    bool view2(Chan& c, int64_t from, int64_t end, View& v) {
        auto inputOf = [&](int64_t k) { return (int64_t)std::floor((double)k * step + 0.5); };
        const int64_t k0 = from - 2;                                   // two more for the discriminator and the sum over a bit
        if (inputOf(k0) - L2 + 1 < std::max<int64_t>(inBase, 0) || inputOf(end - 1) >= nBlock) return false;
        const double w = 2 * kPi * ((int)(&c - chans.data()) - bank.mid) * 2e6 / rate;
        const int n = (L2 + 7) & ~7, cnt = (int)(end - k0);
        if (c.cos2.empty()) {
            c.cos2.assign((size_t)n, 0.f); c.sin2 = c.cos2;
            for (int t = 0; t < L2; t++) { c.cos2[(size_t)t] = (float)(taps2[(size_t)t] * std::cos(w * t)); c.sin2[(size_t)t] = (float)(taps2[(size_t)t] * std::sin(w * t)); }
        }
        yr2.resize((size_t)cnt); yi2.resize((size_t)cnt); f2.resize((size_t)(2 * cnt));
        const int64_t s0 = inputOf(k0);
        const int d = (int)std::floor(step);
        const std::complex<double> t0 = std::polar(1.0, -w * d), t1 = std::polar(1.0, -w * (d + 1));
        std::complex<double> osc = 1;
        for (int64_t k = 0, prev = s0; k < cnt; k++) {
            const int64_t f = inputOf(k0 + k);
            if (k) { const std::complex<double>& t = f - prev == d ? t0 : t1; osc = {osc.real() * t.real() - osc.imag() * t.imag(), osc.real() * t.imag() + osc.imag() * t.real()}; }
            prev = f;
            const float* a = hr.data() + (f - L2 + 1 - inBase); const float* b = hi.data() + (f - L2 + 1 - inBase);
            float ca, cb, sa, sb;
            ble::decimate(c.cos2.data(), n, a, b, 1, &ca, &cb, 1);
            ble::decimate(c.sin2.data(), n, a, b, 1, &sa, &sb, 1);
            const float re = ca + sb, im = cb - sa, oc = (float)osc.real(), os = (float)osc.imag();
            yr2[(size_t)k] = re * oc - im * os; yi2[(size_t)k] = re * os + im * oc;
        }
        int32_t* f = f2.data(); int32_t* s = f + cnt;
        f[0] = s[0] = s[1] = 0;
        ble::discriminate(yr2.data() + 1, yi2.data() + 1, (float)(kOut / (2 * kPi)) / kHzUnit, f + 1, cnt - 1);
        for (int k = 2; k < cnt; k++) s[k] = f[k] + f[k - 1];
        v.s = s + 2; v.from = from; v.end = end; v.sps = kSps2; v.unit = kHzUnit / kSps2;
        return true;
    }

    struct BisRx { int64_t startObs = 0; uint8_t llid = 0, hdr0 = 0; std::vector<uint8_t> data; };
    // Looks for access address aa within +-W samples of pCentre (the sample of its last bit), reads the PDU and checks the CRC
    bool bisScan(const View& c, uint32_t aa, uint32_t crcInit, int maxLen, int64_t pCentre, int W, BisRx& r) {
        const int sps = c.sps, startOff = sps == kSps ? kStartOff : kStartOff2;
        const double stepP = sps == kSps ? 1.0 : 0.5;   // the 2M path has two samples per symbol: the symbol centre is searched in half samples
        auto at = [&](double x) {
            const int64_t i = (int64_t)std::floor(x); const double f = x - (double)i;
            const float a = (float)c.s[i - c.from] * c.unit;
            return f == 0 ? a : (float)(a + ((float)c.s[i + 1 - c.from] * c.unit - a) * f);
        };
        double best = -1, bestEye = 120e3, m1b = 0, m0b = 0;
        for (double p = (double)(pCentre - W); p <= (double)(pCentre + W); p += stepP) {
            double m1 = 0, m0 = 0; int n1 = 0, n0 = 0;
            for (int k = 0; k < 32; k++) { const float v = at(p - (31 - k) * sps); if (aa >> k & 1) { m1 += v; n1++; } else { m0 += v; n0++; } }
            if (!n1 || !n0) return false;
            m1 /= n1; m0 /= n0;
            if (m1 - m0 <= bestEye) continue;
            const double thr = (m1 + m0) / 2;
            int bad = 0;
            for (int k = 0; k < 32; k++) if ((at(p - (31 - k) * sps) > thr) != (bool)(aa >> k & 1)) bad++;
            if (bad > 1) continue;
            bestEye = m1 - m0; best = p; m1b = m1; m0b = m0;
        }
        if (best < 0) return false;
        BitSlicer bit(m1b, m0b);
        auto byteAt = [&](int i) { int v = 0; for (int b = 0; b < 8; b++) if (bit(at(best + (double)((i * 8 + b + 1) * sps)))) v |= 1 << b; return v; };
        const uint8_t raw[2] = {(uint8_t)byteAt(0), (uint8_t)byteAt(1)};
        uint8_t hdr[2] = {raw[0], raw[1]};
        ble::whiten(hdr, 2, curCh);
        const int len = hdr[1];
        if (len > maxLen) return false;
        const int total = 2 + len + 3;
        if (best + (double)((total * 8 + 1) * sps) + 1 >= (double)c.end) return false;
        std::vector<uint8_t> pdu((size_t)total);
        for (int i = 0; i < total; i++) pdu[(size_t)i] = i < 2 ? raw[i] : (uint8_t)byteAt(i);
        ble::whiten(pdu.data(), pdu.size(), curCh);
        const uint32_t crc = (uint32_t)pdu[(size_t)total - 3] | (uint32_t)pdu[(size_t)total - 2] << 8 | (uint32_t)pdu[(size_t)total - 1] << 16;
        if (ble::crc24(pdu.data(), (size_t)total - 3, crcInit) != crc) return false;
        r.startObs = (int64_t)std::llround(best) - startOff; r.llid = pdu[0] & 3; r.hdr0 = pdu[0];
        r.data.assign(pdu.begin() + 2, pdu.end() - 3);
        return true;
    }
    int curCh = 0;

    double anchorOf(const Big& bg, uint64_t e) const { return bg.a0 + ((double)e - (double)bg.eRef) * bg.period; }

    void runBigs() {
        std::lock_guard<std::mutex> lk(mu);
        const int64_t end = done;
        for (Big& bg : bigs) {
            AuracastBroadcast& tb = table[(size_t)bg.bc];
            const auracast::BigInfo& b = bg.bi;
            const int maxLen = b.maxPdu + (b.encrypted ? 4 : 0);
            const int sps = b.phy == 1 ? kSps2 : kSps, startOff = b.phy == 1 ? kStartOff2 : kStartOff;
            const int need = ((2 + maxLen + 3) * 8 + 2) * sps + 4;
            const double unit = b.offsetUnits300 ? 300.0 : 30.0;
            if (bg.dead) continue;
            for (int guard = 0; guard < 20000; guard++) {
                if (bg.bis.empty()) break;
                if (!bg.built) { applyControl(bg, tb); if (bg.dead) break; buildEvent(bg); }
                if (bg.pos >= bg.slots.size()) { finishEvent(bg, tb); continue; }
                const Slot& s = bg.slots[bg.pos];
                const double t = anchorOf(bg, bg.ev) + s.t * (bg.period / bg.nominal);
                const int W = bg.locked ? 24 + 24 * std::min(bg.missRun, 8) : (int)(unit * 2) + 40;
                const int64_t pc = (int64_t)std::llround(t) + startOff;
                if (end < pc + W + need) break;
                bg.pos++;
                Chan* ch = nullptr;
                for (Chan& c : chans) if (c.idx == s.ch && (b.phy != 1 || std::fabs(c.offHz) <= rate / 2 - 1.3e6)) ch = &c;
                View v;
                const int64_t from = pc - W - 31 * sps - 1;
                bool there = ch && from >= std::max<int64_t>(base, 0);
                if (there && b.phy == 1) there = view2(*ch, from, pc + W + need, v);
                else if (there) { v.s = ch->sm.data() + (from - base); v.from = from; v.end = end; }
                if (s.bis == 0) {                                     // BIG Control subevent: not counted with the BIS slots; clear (unencrypted) BIGs only
                    if (there) { BisRx cr; curCh = s.ch; if (bisScan(v, auracast::bisAccessAddress(b.seedAa, 0), (uint32_t)b.baseCrcInit << 8, 10, pc, W, cr) && cr.llid == 3) onControl(bg, tb, cr.hdr0, cr.data); }
                    continue;
                }
                if (!ch) { tb.bisSlotsOutOfWindow++; continue; }
                if (!there) continue;                                 // the samples are gone
                tb.bisSlotsHeard++;
                BisRx r; curCh = s.ch;
                const uint32_t aa = auracast::bisAccessAddress(b.seedAa, s.bis);
                if (!bisScan(v, aa, (uint32_t)b.baseCrcInit << 8 | (uint32_t)s.bis, maxLen, pc, W, r) || r.llid == 3) continue;
                bg.gotAny = true; tb.bisPdus++;
                if (!bg.gotTiming) {                                  // timing from the first PDU of the event
                    bg.gotTiming = true;
                    const double aObs = (double)r.startObs - s.t * (bg.period / bg.nominal);
                    if (!bg.locked) { bg.a0 = aObs; bg.eRef = bg.ev; bg.locked = true; bg.missRun = 0; tb.bigLocked = true; refreshStatus(tb); }
                    else {
                        const double apred = anchorOf(bg, bg.ev), err = aObs - apred;
                        const double n = (double)bg.ev - (double)bg.eRef;
                        if (n > 0) bg.period += 0.2 * err / n;
                        bg.a0 = apred + 0.7 * err; bg.eRef = bg.ev;
                    }
                }
                if (b.encrypted) {
                    if (!bg.haveKey) {                                   // only ever with a Broadcast Code the user typed in
                        auto it = codes.find(tb.broadcastId);
                        if (!tb.hasId || it == codes.end()) continue;
                        auracast::groupSessionKey(it->second.data(), b.gskd, bg.gsk); bg.haveKey = true; tb.keyKnown = true; refreshStatus(tb);
                    }
                    if (!r.data.empty()) {                               // padding PDUs carry no payload and no MIC
                        std::vector<uint8_t> plain;
                        if (!auracast::bisDecrypt(bg.gsk, b.giv, auracast::bisAccessAddress(b.seedAa, s.bis), s.counter, (uint8_t)r.llid, r.data.data(), r.data.size(), plain)) { tb.bisMicFailures++; if (!bg.micBad) { bg.micBad = true; refreshStatus(tb); } continue; }
                        r.data.swap(plain); bg.micGood = true;
                    }
                }
                BisState& bs = bg.bis[(size_t)s.bis - 1];
                if (!bs.iso.started()) bs.iso.start(bg.ev * (uint64_t)b.bn);
                bs.iso.push(s.counter, r.llid, r.data.data(), r.data.size());
            }
        }
    }

    // A BIG Control PDU (header octet, payload): BIG_CHANNEL_MAP_IND (opcode 0: map, instant) or BIG_TERMINATE_IND (opcode 1: reason, instant).
    // Each PDU is sent in several events with the same CSSN: only a changed CSSN is acted on. An instant that has already passed is ignored.
    void onControl(Big& bg, AuracastBroadcast& tb, uint8_t hdr0, const std::vector<uint8_t>& d) {
        if (d.empty()) return;
        tb.controlPdus++;
        const int cssn = hdr0 >> 2 & 7;
        if (cssn == bg.cssn) return;
        const uint16_t ev16 = (uint16_t)(bg.ev & 0xFFFF);
        if (d[0] == 0 && d.size() >= 8) {
            uint64_t m = 0;
            for (int i = 0; i < 5; i++) m |= (uint64_t)d[(size_t)i + 1] << (8 * i);
            m &= (1ull << 37) - 1;
            const uint16_t inst = (uint16_t)(d[6] | d[7] << 8);
            bg.cssn = cssn;
            if (dect2::bits::popcount(m) < 2 || (int16_t)(ev16 - inst) >= 0) return;
            bg.pendMap = true; bg.newMap = m; bg.mapInstant = inst;
        } else if (d[0] == 1 && d.size() >= 4) {
            const uint16_t inst = (uint16_t)(d[2] | d[3] << 8);
            bg.cssn = cssn;
            if ((int16_t)(ev16 - inst) >= 0) return;
            bg.pendTerm = true; bg.termReason = d[1]; bg.termInstant = inst;
        }
    }
    // Start of an event: the changes whose instant is this event (or has passed) take effect
    void applyControl(Big& bg, AuracastBroadcast& tb) {
        const uint16_t ev16 = (uint16_t)(bg.ev & 0xFFFF);
        if (bg.pendTerm && (int16_t)(ev16 - bg.termInstant) >= 0) {
            bg.pendTerm = bg.pendMap = false; bg.dead = true; bg.locked = false;
            tb.bigTerminated = true; tb.bigTerminateReason = bg.termReason; tb.bigLocked = false; refreshStatus(tb);
            return;
        }
        if (bg.pendMap && (int16_t)(ev16 - bg.mapInstant) >= 0) { bg.bi.chMap = bg.newMap; bg.pendMap = false; tb.chMapUpdates++; }
    }

    void finishEvent(Big& bg, AuracastBroadcast& tb) {
        const auracast::BigInfo& b = bg.bi;
        bg.missRun = bg.gotAny ? 0 : bg.missRun + 1;
        if (bg.locked && bg.missRun > kLostEvents) {   // gone: what is not sent is not lost, and is not concealed when it returns
            bg.locked = false; tb.bigLocked = false; refreshStatus(tb);
            for (auto& kv : streams) if (kv.first.first == bg.bc) kv.second.haveLast = false;
        }
        for (size_t i = 0; i < bg.bis.size(); i++) {
            std::vector<auracast::IsoSdu> out;
            if (!bg.bis[i].iso.started()) continue;
            const int lost = bg.bis[i].iso.finalize((bg.ev + 1) * (uint64_t)b.bn, out);
            if (bg.locked) tb.bisLostSdus += (uint64_t)lost;
            for (auracast::IsoSdu& u : out) {
                AuracastSdu x; x.broadcast = bg.bc; x.bis = (int)i + 1; x.index = u.index; x.counter = u.counter; x.timeOffsetUs = u.timeOffsetUs;
                x.timeSec = sec; x.data = std::move(u.data);
                audioSdu(bg.bc, x.bis, u.index, x.data);
                sdus.push_back(std::move(x)); tb.bisSdus++;
            }
        }
        if (sdus.size() > 8192) sdus.erase(sdus.begin(), sdus.begin() + (ptrdiff_t)(sdus.size() - 8192));
        bg.ev++; bg.built = false;
    }
};

AuracastReceiver::AuracastReceiver() : p_(std::make_unique<Impl>()) {}
AuracastReceiver::~AuracastReceiver() = default;
void AuracastReceiver::configure(double r, double c) { std::lock_guard<std::mutex> lk(p_->mu); p_->rate = r; p_->centerHz = c; p_->init(); }
void AuracastReceiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); p_->offset = hz; p_->init(); }
void AuracastReceiver::reset() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->aas.resize(1);
    for (auto& b : p_->table) if (b.hasSync) p_->aas.push_back({b.sync.aa, b.sync.crcInit, (int)(&b - p_->table.data())});
    p_->init();
}
bool AuracastReceiver::setBroadcastCode(uint32_t id, const std::string& code) {
    std::lock_guard<std::mutex> lk(p_->mu);
    std::array<uint8_t, 16> k;
    if (!auracast::broadcastCodeOctets(code, k.data())) return false;
    if (code.empty()) p_->codes.erase(id); else p_->codes[id] = k;
    for (auto& g : p_->bigs) {
        AuracastBroadcast& t = p_->table[(size_t)g.bc];
        if (t.hasId && t.broadcastId == id) { g.haveKey = g.micGood = g.micBad = false; t.keyKnown = false; p_->refreshStatus(t); }
    }
    return true;
}
void AuracastReceiver::clearResults() { std::lock_guard<std::mutex> lk(p_->mu); p_->table.clear(); p_->bigs.clear(); p_->sdus.clear(); p_->streams.clear(); p_->aas.resize(1); p_->good = 0; }
bool AuracastReceiver::takeAudio(int bc, int bis, std::vector<float>& out, int& rateHz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    auto it = p_->streams.find({bc, bis});
    if (it == p_->streams.end() || it->second.pcm.empty()) return false;
    out.insert(out.end(), it->second.pcm.begin(), it->second.pcm.end()); it->second.pcm.clear(); rateHz = it->second.rate;
    return true;
}
int AuracastReceiver::audioChannels(int bc, int bis) const {
    std::lock_guard<std::mutex> lk(p_->mu);
    auto it = p_->streams.find({bc, bis});
    return it == p_->streams.end() || !it->second.dec.configured() ? 0 : it->second.channels;
}
std::vector<AuracastSdu> AuracastReceiver::takeSdus() { std::lock_guard<std::mutex> lk(p_->mu); std::vector<AuracastSdu> v; v.swap(p_->sdus); return v; }
void AuracastReceiver::feed(const cf32* x, size_t n) {
    if (p_->chans.empty()) return;
    p_->feed(x, n);
}
std::vector<AuracastBroadcast> AuracastReceiver::broadcasts() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->table; }
int AuracastReceiver::channelsInWindow() const { return (int)p_->chans.size(); }
bool AuracastReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return !p_->chans.empty(); }
void AuracastReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->logCb = std::move(cb); }
bool AuracastReceiver::telemetry(AuracastTelemetry& out, uint64_t lastSeq) {
    std::vector<std::string> lines; std::function<void(const std::string&)> cb;
    {
        std::lock_guard<std::mutex> lk(p_->mu);
        if (p_->telAt < 0 || p_->sec - p_->telAt >= 0.25) { p_->telSeq++; p_->telAt = p_->sec; }
        if (p_->telSeq == lastSeq) return false;
        out = AuracastTelemetry();
        out.seq = p_->telSeq;
        out.broadcasts = p_->table;
        out.state = out.broadcasts.empty() ? 0 : 1;
        out.dataValid = !out.broadcasts.empty();
        out.blocksOk = p_->good;
        out.timeSec = p_->sec; out.inputRate = p_->rate;
        out.channelsListened = (int)p_->chans.size();
        for (const auto& b : out.broadcasts) out.levelDb = std::max(out.levelDb, b.rssiDbfs);
        for (; p_->logged < p_->table.size(); p_->logged++) {
            const auto& b = p_->table[p_->logged];
            lines.push_back("Auracast: heard " + (b.name.empty() ? b.address : b.name) + (b.encrypted ? " (encrypted)" : ""));
        }
        if (p_->table.size() < p_->logged) p_->logged = p_->table.size();   // the table was cleared
        cb = p_->logCb;
    }
    if (cb) for (const auto& l : lines) cb(l);
    return true;
}

} // namespace dect2
