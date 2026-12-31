// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DECT monitor (see dect_rx.h).
#include "../dsp/gfsk_block_front.h"
#include "dect2/dect/dect_rx.h"
#include "dect2/dsp/gen_util.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <map>
#include <mutex>
#include <unordered_map>
#include <vector>
#include "dect2/common/mathconst.h"

namespace dect2 {

namespace {
using dect2::math::kPi;
constexpr double kOut = 4.608e6;          // demodulator rate: 4 samples per bit
constexpr int kSps = 4;
constexpr int kSyncBits = 32;
constexpr int kMean = kSyncBits * kSps;
constexpr int kSearch = 80;                // alignments tried each side of the estimated end of the S-field, in samples
constexpr int kNeed = (64 + 2) * kSps + 8 + kSearch;   // samples after the sync a candidate waits for (the A-field)
constexpr int kHist = kNeed + kSearch + kMean + kSps + 8;   // how far back a candidate reads once it is decoded
constexpr double kLeak = 2e-7;             // the floor follows a higher power this slowly (of the difference, per sample at 4.608 Msps)
constexpr double kPowerRate = 2.3e6;      // the filter passes +-0.65 MHz and is down to nothing at +-0.8 MHz: its power needs no more samples a second
static_assert(kNeed > kSearch + 65 * kSps);   // every alignment has its whole A-field
}

struct DectReceiver::Impl {
    std::mutex mu;
    std::function<void(const std::string&)> log;
    double rateSet = 0, offsetSet = 0;
    std::atomic<bool> resetReq{true}, clearReq{false};
    std::atomic<double> centerHz{0};

    double rate = 0, offset = 0;
    GfskBlockFront front;
    GfskPowerWatch watch;                      // the power over 32 bits
    int64_t skipUntilPkt = 0;
    struct Cand { int64_t at; bool fromBase; };
    std::deque<Cand> cands;
    DectTelemetry tel, pub;
    std::unordered_map<uint64_t, size_t> baseIdx;
    int lastBase = -1; double lastBaseSec = -1;
    double power = 0; int64_t nPower = 0;
    double nextReport = 0, lastGood = -100;
    double snrAvg = 0, thrAvg = 0;

    double sigSec() const { return rate > 0 ? front.nIn / rate : 0; }

    void resetDemod() {
        front.start(rate, offset, kOut, 13.0, kPowerRate, kHist);
        watch.start(front, kMean, kLeak);
        skipUntilPkt = 0; burstOn = false;
        cands.clear();
    }
    void resetState() {
        { std::lock_guard<std::mutex> lk(mu); rate = rateSet; offset = offsetSet; }
        resetDemod();
        power = 0; nPower = 0; nextReport = 0.25 * rate; lastGood = -100;
        tel.inputRate = rate;
        tel.timeSec = 0;
        for (auto& b : tel.bases) { b.firstSec = b.lastSec = 0; }
    }
    void clearAll() {
        const uint64_t seq = tel.seq;
        tel = DectTelemetry(); tel.seq = seq; tel.inputRate = rate;
        baseIdx.clear(); phase.clear(); lastBase = -1; snrAvg = thrAvg = 0;
    }

    bool burstOn = false;
    std::map<uint64_t, double> phase;   // frame phase of each base station's bursts, in seconds

    // The output sample at which the power crosses a level that power value q is the first to show: half a value's spacing earlier on average.
    // (Without that, every search window sits a sample late, and weak bursts, noticed last, are lost at its early edge.)
    int64_t outputOf(int64_t q) const { return (int64_t)std::llround(((double)q - 0.5) * front.decim / front.step); }

    // One look at the average power over the last 32 bits, at power value q. A burst: it rises well above the floor. The S-field ends about 22 bits
    // after that point (it depends on the signal level), so the decoder tries every alignment within +-20 bits of it, with both sync patterns.
    void look(int64_t q, double avg) {
        if (!burstOn && avg > 6.0 * watch.floor) { burstOn = true; cands.push_back({outputOf(q) + 22 * kSps, true}); }
        else if (burstOn && avg < 3.0 * watch.floor) burstOn = false;
    }

    // n input samples, GfskBlockFront::kBlock at most
    void take(const cf32* x, int n) {
        watch.take(front.take(x, n, watch.fresh(), power),
                   [this](double lo, double hi, double top) { return burstOn ? lo > 3.0 * top : hi < 6.0 * watch.floor; },
                   [this](int64_t q, double avg) { look(q, avg); });
        while (!cands.empty() && front.ready(cands.front().at + kNeed)) {
            const Cand c = cands.front();
            cands.pop_front();
            if (c.at >= skipUntilPkt) decode(c);
        }
    }

    // The samples and the frequency, averaged over a bit, are worked out around a candidate only: soft[k] belongs to output sample softAt + k.
    static constexpr int kSoft = kSyncBits * kSps + 2 * kSearch + 65 * kSps;
    float soft[kSoft] = {}, pwAll[kSoft + kSps] = {};
    int64_t softAt = 0;
    float at(int64_t k) const { return soft[(size_t)(k - softAt)]; }
    float powerAt(int64_t k) const { return pwAll[(size_t)(k - softAt + kSps)]; }

    void demod(int64_t from) {
        softAt = from;
        float re[kSoft + kSps], im[kSoft + kSps], f[kSoft + kSps];
        front.samples(from - kSps, kSoft + kSps, re, im);
        for (int k = 0; k < kSoft + kSps; k++) pwAll[k] = re[k] * re[k] + im[k] * im[k];
        for (int k = 1; k < kSoft + kSps; k++)
            f[k] = (float)(std::atan2(im[k] * re[k - 1] - re[k] * im[k - 1], re[k] * re[k - 1] + im[k] * im[k - 1]) * (kOut / (2 * kPi)));
        for (int k = 0; k < kSoft; k++) soft[k] = (f[k + 1] + f[k + 2] + f[k + 3] + f[k + 4]) / kSps;
    }

    void decode(const Cand& cd) {
        demod(cd.at - kSearch - (kSyncBits - 1) * kSps);
        if (!decodeDir(cd, true)) decodeDir(cd, false);
    }

    bool decodeDir(const Cand& cd0, bool fromBase) {
        Cand cd = cd0; cd.fromBase = fromBase;
        const uint32_t known = cd.fromBase ? dect::kSyncRfp : dect::kSyncPp;
        // sample phases ordered by the eye over the known 32 bits; the first whose A-field CRC passes wins
        struct Ph { int64_t c; double eye, m1, m0; };
        std::vector<Ph> ph;
        // (the sync correlation is flat near its peak (Gaussian filtering): the bit offsets around it are tried too)
        constexpr int kAlign = 2 * kSearch + 1;
        double m1[kAlign] = {}, m0[kAlign] = {}, half[kAlign];
        int errs[kAlign] = {}, n1 = 0;
        const auto bitOf = [known](int k) { return (int)(known >> (kSyncBits - 1 - k) & 1); };
        for (int k = 0; k < kSyncBits; k++) {      // bit k of every alignment
            const float* v = soft + k * kSps;
            double* m = bitOf(k) ? m1 : m0;
            for (int d = 0; d < kAlign; d++) m[d] += v[d];
            n1 += bitOf(k);
        }
        for (int d = 0; d < kAlign; d++) { m1[d] /= n1; m0[d] /= kSyncBits - n1; half[d] = (m1[d] + m0[d]) / 2; }
        for (int k = 0; k < kSyncBits; k++) {
            const float* v = soft + k * kSps;
            const int bit = bitOf(k);
            for (int d = 0; d < kAlign; d++) errs[d] += (v[d] > half[d] ? 1 : 0) != bit;
        }
        const int bestErrs = *std::min_element(errs, errs + kAlign);
        for (int d = 0; d < kAlign; d++)
            if (errs[d] <= 3) ph.push_back({cd.at - kSearch + d, m1[d] - m0[d], m1[d], m0[d]});   // the S-field at this alignment must be the pattern too (a CRC alone passes by chance 1 in 30000)
        std::sort(ph.begin(), ph.end(), [](const Ph& a, const Ph& b) { return a.eye > b.eye; });
        for (Ph& p : ph) {
            const double thr = (p.m1 + p.m0) / 2;
            uint64_t raw = 0;
            for (int j = 0; j < 64; j++) raw = raw << 1 | (at(p.c + (int64_t)(j + 1) * kSps) > thr ? 1u : 0u);
            const dect::AField a = dect::parseAField(raw);
            if (!a.crcOk) continue;
            // levels and noise from the 96 known bits (S-field and A-field: their values are now certain)
            double var = 0, h1 = 0, h0 = 0; int c1 = 0, c0 = 0;
            for (int pass = 0; pass < 2; pass++) {
                if (pass) { h1 /= c1; h0 /= c0; }
                for (int k = 0; k < kSyncBits + 64; k++) {
                    const int bit = k < kSyncBits ? (int)(known >> (kSyncBits - 1 - k) & 1) : (int)(raw >> (63 - (k - kSyncBits)) & 1);
                    const double v = at(p.c - (kSyncBits - 1 - k) * kSps);
                    if (!pass) { if (bit) { h1 += v; c1++; } else { h0 += v; c0++; } }
                    else { const double e = v - (bit ? h1 : h0); var += e * e; }
                }
            }
            var /= (kSyncBits + 64);
            p.m1 = h1; p.m0 = h0;
            const int64_t pEnd = p.c + 65 * kSps;
            skipUntilPkt = pEnd;
            double pw = 0; int np = 0;
            for (int64_t k = p.c - kSyncBits * kSps; k < pEnd; k++) { pw += powerAt(k); np++; }
            const float rssi = (float)(10 * std::log10(pw / std::max(1, np) + 1e-20));
            const double dev = (p.m1 - p.m0) / 2, snr = var > 0 ? 10 * std::log10(dev * dev / var) : 40;
            snrAvg = tel.blocksOk == 0 ? snr : 0.8 * snrAvg + 0.2 * snr;
            thrAvg = tel.blocksOk == 0 ? thr : 0.9 * thrAvg + 0.1 * thr;
            tel.cfoHz = thrAvg;
            accept(a, cd.fromBase, rssi, (double)(p.c - kSyncBits * kSps) / kOut);
            return true;
        }
        // no phase gave a good CRC: a sync-like pattern in noise, or a damaged burst
        if (bestErrs <= 1) { if (cd.fromBase) tel.baseBursts++; else tel.handsetBursts++; tel.blocksBad++; return true; }
        return false;
    }

    void accept(const dect::AField& a, bool fromBase, float rssi, double sec) {
        tel.blocksOk++;
        if (fromBase) tel.baseBursts++; else tel.handsetBursts++;
        if (a.crcInverted) tel.crcInverted++; else tel.crcPlain++;
        lastGood = sigSec();
        const int64_t wall = (int64_t)time(nullptr);
        DectLog l; l.wall = wall; l.sec = sec; l.fromBase = fromBase; l.crcOk = true; l.ta = a.ta; l.tail = a.tail; l.rssi = rssi;
        tel.log.insert(tel.log.begin(), l);
        if (tel.log.size() > kDectLogMax) tel.log.pop_back();
        if (!fromBase) return;
        int bi = -1;
        if (a.ta == dect::TaNt || a.ta == dect::TaNtCl) {
            const dect::Rfpi r = dect::rfpiOf(a.tail);
            auto it = baseIdx.find(r.value);
            if (it == baseIdx.end()) {
                if (tel.bases.size() >= kDectBaseMax) tel.bases.pop_back();
                DectBase b; b.rfpi = r.value; b.arc = r.arc; b.emc = r.emc; b.fpn = r.fpn;
                b.firstSec = sec; b.firstWall = wall;
                tel.bases.push_back(b);
                baseIdx.clear();
                for (size_t i = 0; i < tel.bases.size(); i++) baseIdx[tel.bases[i].rfpi] = i;
                bi = (int)tel.bases.size() - 1;
                if (log) { char s[120]; snprintf(s, sizeof s, "DECT: new base station %s%s", dect::hex40(r.value).c_str(), r.emc >= 0 ? (" (manufacturer code " + std::to_string(r.emc) + ")").c_str() : ""); log(s); }
            } else bi = (int)it->second;
            tel.bases[(size_t)bi].ntSeen++;
            phase[r.value] = std::fmod(sec, dect::kFrameSec);
        } else {
            // the other tails belong to the base station that sends in this slot of the frame (the frame clock is the same for its Nt bursts)
            const double ph = std::fmod(sec, dect::kFrameSec);
            for (size_t i = 0; i < tel.bases.size(); i++) {
                auto it = phase.find(tel.bases[i].rfpi);
                if (it == phase.end()) continue;
                double d = std::fabs(ph - it->second); d = std::min(d, dect::kFrameSec - d);
                if (d < 150e-6) { bi = (int)i; break; }
            }
            if (bi >= 0 && a.ta == dect::TaQt) { tel.bases[(size_t)bi].qtSeen++; tel.bases[(size_t)bi].qtLast = a.tail; }
        }
        if (bi < 0) return;
        lastBase = bi; lastBaseSec = sec;
        DectBase& b = tel.bases[(size_t)bi];
        b.frames++; b.rssi = rssi; b.lastSec = sec; b.lastWall = wall;
        const double rel = std::fmod(std::max(0.0, sec - b.firstSec) + dect::kFrameSec * 0.5 / dect::kSlots, dect::kFrameSec) / (dect::kFrameSec / dect::kSlots);
        b.slotsMask |= 1u << ((int)rel % dect::kSlots);
    }

    void report() {
        tel.seq++;
        tel.timeSec = sigSec();
        tel.levelDb = nPower ? (float)(10 * std::log10(power / (double)nPower + 1e-20)) : -200.f;
        power = 0; nPower = 0;
        const double c = centerHz.load();
        tel.channelMhz = c > 0 ? (c + offset) / 1e6 : 0;
        int cn = -1;
        tel.band = c > 0 ? dect::bandOf(tel.channelMhz, &cn) : -1;
        tel.carrier = tel.band >= 0 ? cn : -1;
        tel.snrDb = (float)snrAvg;
        tel.state = sigSec() - lastGood < 5 ? 1 : 0;
        tel.dataValid = tel.state >= 1;
        DectTelemetry out = tel;
        std::stable_sort(out.bases.begin(), out.bases.end(), [](const DectBase& x, const DectBase& y) { return x.lastSec > y.lastSec; });
        std::lock_guard<std::mutex> lk(mu);
        pub = std::move(out);
    }
};

DectReceiver::DectReceiver() : p_(std::make_unique<Impl>()) {}
DectReceiver::~DectReceiver() = default;
void DectReceiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->rateSet = r; p_->resetReq = true; }
void DectReceiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->offsetSet) { p_->offsetSet = hz; p_->resetReq = true; } }
void DectReceiver::setCenterHz(double hz) { p_->centerHz = hz; }
bool DectReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rateSet >= dectTuning().minSampleRate - 1; }
void DectReceiver::reset() { p_->resetReq = true; }
void DectReceiver::clearResults() {
    {
        std::lock_guard<std::mutex> lk(p_->mu);
        p_->pub.bases.clear(); p_->pub.log.clear();
        p_->pub.seq++;
    }
    p_->clearReq = true;
}

void DectReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false)) m.resetState();
    if (m.clearReq.exchange(false)) m.clearAll();
    if (m.rate < dectTuning().minSampleRate - 1 || n == 0) {
        if (m.rate > 0) { m.front.nIn += (int64_t)n; if ((double)m.front.nIn >= m.nextReport) { m.nextReport += 0.25 * m.rate; m.report(); } }
        return;
    }
    while (n > 0) {
        const double toReport = std::ceil(m.nextReport - (double)m.front.nIn);
        const int c = (int)std::clamp(toReport, 1.0, (double)std::min(n, (size_t)GfskBlockFront::kBlock));
        m.take(x, c);
        m.nPower += c;
        x += c; n -= (size_t)c;
        if ((double)m.front.nIn >= m.nextReport) { m.nextReport += 0.25 * m.rate; m.report(); }
    }
}

bool DectReceiver::telemetry(DectTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}
void DectReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }

ModeTuning dectTuning() {
    ModeTuning t;
    t.stdMode = 80; t.id = "dect"; t.name = "DECT cordless phones";
    t.minMhz = 900; t.maxMhz = 1930; t.defMhz = dect::carrierMhz(0);
    t.sampleRate = 5000000;
    t.basebandHz = 0;
    t.bandwidthMhz = 1.728;
    t.minSampleRate = 4608000;
    t.tuneOffsetHz = 1000000;
    return t;
}

}  // namespace dect2
