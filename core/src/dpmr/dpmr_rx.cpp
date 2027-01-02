// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// dPMR receiver (see dpmr_rx.h).
#include "../voice/call_audio.h"
#include "../voice/channel_front.h"
#include "dect2/common/payload_hex.h"
#include "dect2/dpmr/dpmr_rx.h"
#include "dect2/dsp/mean_afc.h"
#include "dect2/results/results_io.h"
#include "dect2/dpmr/dpmr_tel.h"
#include "dect2/dpmr/dpmr_proto.h"
#include "dect2/dpmr/dpmr_slow.h"
#include "dect2/nxdn/nxdn_ambe.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <complex>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>
#include <vector>
#include "dect2/common/mathconst.h"

namespace dect2 {

namespace {
using dect2::math::kPi;
constexpr double kFs = 48000;            // demodulator rate: 20 samples per symbol
using voice::nearestLevel;
using voice::pearson;
using voice::lsFit;
constexpr int kSps = 20;
constexpr int kYMask = 32767;
constexpr size_t kMaxEvents = 200;
constexpr double kUnit = 350.0;          // Hz per symbol level (+3 = 1050 Hz)

int pmrChannelOf(double mhz) {
    const double k = (mhz - 446.103125) / 0.00625;
    const long r = std::lround(k);
    return std::fabs(k - (double)r) < 0.05 && r >= 0 && r <= 15 ? (int)r + 1 : 0;
}
} // namespace

struct DpmrReceiver::Impl : voice::CallAudio {
    voice::CallChannel channel;              // setChannelHz
    Impl() : voice::CallAudio("dpmr") {}
    std::mutex mu;
    double rateSet = 0, offsetSet = 0, tunedSet = 0;
    std::atomic<bool> resetReq{true}, scanSet{false};
    std::function<void(const std::string&)> log;
    std::function<void(const uint8_t*)> vtapSet, vtap;
    std::atomic<bool> tapReq{false};
    DpmrTelemetry pub, tel;

    double rate = 0, offset = 0;
    int baseCh = 0, curCh = 0;       // the PMR446 channel tuned to, and the one listened to (scan)
    double lastHop = 0;
    double power = 0; int64_t nPower = 0, nIn = 0;
    double nextReport = 0;
    double sigSec() const { return rate > 0 ? (double)nIn / rate : 0; }

    // ------------------------------------------------------------ front end: mix, CIC, windowed-sinc to 48 kHz, FM discriminator
    voice::ChannelFront front;
    std::vector<float> fir;          // the channel filter
    cf32 prevZ{0, 0};
    MeanAfc afc;
    double afcHz = 0;   // frequency capture while searching: the oscillator's move to follow a carrier that is a few kHz off

    double hopHz() const { return baseCh && curCh ? (curCh - baseCh) * 6250.0 : 0; }
    void initFront() {
        afc.reset(); afc.enableFine(true, 1200.0); afcHz = 0;
        front.start(rate, offset + hopHz(), 5.5, 3000.0);   // a 6.25 kHz raster: the next channel must stay out
        front.design(fir, 3600.0 / std::max(1.0, front.midRate()));
        prevZ = cf32(0, 0);
    }

    void input(const cf32* x, size_t n) {
        front.decimate(x, n, [&](cf32 z) {
            front.resample(z, [&](int64_t first, int phase) {
                const float fq = voice::discriminatorHz(front.apply(fir, first, phase), prevZ);
                if (mode == Search) {   // never mid-call: a move there upsets the level tracking
                    if (const double a = afc.push(fq, kFs); a != 0 && std::fabs(afcHz + a) <= MeanAfc::kMaxTotalHz) {
                        afcHz += a;
                        front.tune(offset + hopHz() + afcHz);
                    }
                }
                push(fq);
                step();
            });
        });
    }

    // ------------------------------------------------------------ symbol filter and the frame state machine
    std::vector<float> y = std::vector<float>(kYMask + 1, 0.f);
    int64_t yN = 0;
    // Symbol filter: a windowed-sinc low pass to 1500 Hz (the 2400 baud raised-cosine signal reaches 1440 Hz). The discriminator's noise
    // grows with frequency, and the half-symbol box used before let much of it through: the threshold moved by about 5 dB.
    static constexpr int sD = 2 * kSps;          // the filter's delay in samples
    std::vector<float> sh, shist;      // taps, history (doubled)
    int shPos = 0;
    void initSym() {
        constexpr double lpf = 1500.0;
        const int n = 2 * sD + 1;
        sh.assign((size_t)n, 0.f);
        double sum = 0;
        for (int k = 0; k < n; k++) {
            const double t = k - sD, x = 2 * lpf / kFs * t;
            const double sc = t == 0 ? 1.0 : std::sin(kPi * x) / (kPi * x);
            const double w = 0.42 + 0.5 * std::cos(kPi * t / (sD + 1)) + 0.08 * std::cos(2 * kPi * t / (sD + 1));
            sh[(size_t)k] = (float)(sc * w); sum += sh[(size_t)k];
        }
        for (float& v : sh) v = (float)(v / sum);
        shist.assign(2 * (size_t)n, 0.f); shPos = 0;
    }
    void push(float f) {
        if (sh.empty()) initSym();
        const int n = (int)sh.size();
        shist[(size_t)shPos] = shist[(size_t)(shPos + n)] = f;
        shPos = (shPos + 1) % n;
        const float* x = shist.data() + shPos;
        float acc = 0;
        for (int k = 0; k < n; k++) acc += x[k] * sh[(size_t)(n - 1 - k)];
        y[(size_t)(yN & kYMask)] = acc;
        yN++;
    }
    float at(int64_t i) const { return y[(size_t)((i + sD) & kYMask)]; }
    void symsAt(int64_t first, int n, float* v) const { for (int k = 0; k < n; k++) v[k] = at(first + (int64_t)k * kSps); }

    enum Mode { Search, Header, Sync, Frame, EndWait } mode = Search;
    enum SyncT { S1, S2, S3, S4, S2Etsi };
    // The coding of the transmission on air (dpmr::Form); -1 until a header or a CCH has shown it. The syncs FS1 and FS4 are the same in both.
    int form = -1;
    int formTry = dpmr::kFormOld;   // while it is unknown: the one the last FS2 or colour code looked like
    int64_t candN = -1; float candR = 0; int candT = 0;
    int64_t mark = 0;            // Header / EndWait: the last sync symbol; Frame: the frame's first symbol; Sync: the expected frame start
    bool packetHdr = false, fromSearch = false, fly = false;
    int frameIdx = 0, miss = 0, bad = 0;
    double g = kUnit, d = 0;
    float pol = 1;               // the polarity of the last good frames (FS1 and FS4 differ only by it)

    bool levelOk(double gg) const { return std::fabs(gg) > 0.4 * kUnit && std::fabs(gg) < 1.8 * kUnit; }
    bool symsMatch(const float* v, const int* s, int n, double gg, double dd, int tol) const {
        int e = 0;
        for (int k = 0; k < n; k++) if (nearestLevel((v[k] - dd) / gg) != s[k]) e++;
        return e <= tol;
    }
    void fitSync(int64_t first, const int* s, int n) {
        float v[32]; double gg, dd;
        symsAt(first, n, v);
        lsFit(v, s, n, gg, dd);
        if (levelOk(gg) && (mode == Search || gg * g > 0)) { g = mode == Search ? gg : 0.5 * g + 0.5 * gg; d = mode == Search ? dd : 0.5 * d + 0.5 * dd; }
    }

    void search(int64_t last) {
        // The standard's FS3 is not searched for: twelve symbols alone are weak, and its end frame names nobody. It is found where a frame is due.
        static const int* pats[5] = {dpmr::kFs1, dpmr::kFs2, dpmr::kFs3, dpmr::kFs4, dpmr::kFs2Etsi};
        const auto isS2 = [](int t) { return t == S2 || t == S2Etsi; };
        float v[dpmr::kFsLong];
        for (int t0 : {S1, S2, S3, S2Etsi}) {   // FS4 is FS1 upside down: which one it is follows from the polarity last seen
            const int n = isS2(t0) ? dpmr::kFsShort : dpmr::kFsLong;
            const int64_t first = last - (int64_t)(n - 1) * kSps;
            symsAt(first, n, v);
            float r = pearson(v, pats[t0], n);
            int t = t0;
            if (t0 == S1 && r * pol < 0) { t = S4; r = -r; }
            const float thr = isS2(t) ? 0.9f : 0.85f;
            if (std::fabs(r) > thr && std::fabs(r) > candR) {
                double gg, dd;
                lsFit(v, pats[t], n, gg, dd);
                if (levelOk(gg) && symsMatch(v, pats[t], n, gg, dd, isS2(t) ? 0 : 1)) { candN = last; candR = std::fabs(r); candT = t; }
            }
        }
        if (candN < 0 || last - candN <= kSps / 2) return;
        const int64_t e = candN; const int t = candT;
        candN = -1; candR = 0;
        const int n = isS2(t) ? dpmr::kFsShort : dpmr::kFsLong;
        form = t == S1 || t == S4 ? -1 : t == S2Etsi ? dpmr::kFormEtsi : dpmr::kFormOld;
        fitSync(e - (int64_t)(n - 1) * kSps, pats[t], n);
        fly = false; miss = 0; bad = 0;
        if (t == S1 || t == S4) { tel.fs1 += t == S1; tel.fs4 += t == S4; packetHdr = t == S4; mark = e; mode = Header; }
        else if (t == S3) { tel.fs3++; mark = e; mode = EndWait; }
        else { tel.fs2++; mark = e - 11 * kSps; fromSearch = true; frameIdx = 0; mode = Frame; }
    }

    void step() {
        const int64_t last = yN - 1 - 2 * sD;
        if (last < 64 * kSps) return;
        switch (mode) {
        case Search: search(last); break;
        case Header:
            if (last >= mark + 132 * kSps) { decodeHeader(mark); mark += 133 * kSps; frameIdx = 0; fromSearch = false; mode = Sync; }
            break;
        case EndWait:
            if (last >= mark + 36 * kSps) { decodeEnd(mark + kSps); mode = Search; }
            break;
        case Frame:
            if (last >= mark + 191 * kSps) {
                int fn = -1;
                const bool ok = decodeFrame(mark, fn);
                if (fromSearch && !ok) { mode = Search; break; }
                fromSearch = false;
                bad = ok ? 0 : bad + 1;
                if (bad >= 3) { lost(); mode = Search; break; }
                frameIdx = (ok && fn >= 0 ? fn : frameIdx) + 1;
                mark += 192 * kSps; mode = Sync;
            }
            break;
        case Sync: {
            const int W = kSps / 4;
            if (last < mark + 23 * kSps + W) break;
            float v[dpmr::kFsLong];
            const bool even = frameIdx % 2 == 0;
            const bool haveCc = tel.cc >= 0;
            const float pol = g > 0 ? 1.f : -1.f;
            const bool startKnown = even || haveCc;                    // else a colour code frame before the colour code is known
            float b2 = -2; int64_t n2 = mark; int p2[dpmr::kFsShort] = {};
            float b3 = -2; int64_t n3 = mark; const int* p3 = dpmr::kFs3;
            for (int f : {dpmr::kFormOld, dpmr::kFormEtsi}) {
                if (form >= 0 && f != form) continue;
                const bool etsi = f == dpmr::kFormEtsi;
                int start[dpmr::kFsShort];
                if (even) std::copy_n(etsi ? dpmr::kFs2Etsi : dpmr::kFs2, dpmr::kFsShort, start);
                else if (haveCc) dpmr::ccSymbols(tel.cc, start, (dpmr::Form)f);
                const int* end = etsi ? dpmr::kFs3Etsi : dpmr::kFs3;
                const int nEnd = etsi ? dpmr::kFsShort : dpmr::kFsLong;
                for (int64_t s = mark - W; s <= mark + W; s++) {
                    if (startKnown) { symsAt(s, 12, v); const float r = pearson(v, start, 12) * pol; if (r > b2) { b2 = r; n2 = s; formTry = f; std::copy_n(start, 12, p2); } }
                    symsAt(s, nEnd, v);
                    const float r3 = pearson(v, end, nEnd) * pol;
                    if (r3 > (etsi ? 0.85f : 0.75f) && r3 > b3) { b3 = r3; n3 = s; p3 = end; }   // half the length: a higher bar
                }
            }
            if (b3 > 0 && b3 >= b2) {
                const bool etsi = p3 == dpmr::kFs3Etsi;
                const int n = etsi ? dpmr::kFsShort : dpmr::kFsLong;
                form = etsi ? dpmr::kFormEtsi : dpmr::kFormOld;
                tel.fs3++; fitSync(n3, p3, n); mark = n3 + (int64_t)(n - 1) * kSps; mode = EndWait; break;
            }
            if (startKnown && b2 > 0.6f) { if (even) tel.fs2++; fitSync(n2, p2, 12); mark = n2; fly = false; miss = 0; mode = Frame; break; }
            if (!startKnown) { fly = false; mode = Frame; break; }
            if (++miss <= 2) { fly = true; mode = Frame; break; }      // flywheel over a damaged sync
            lost(); mode = Search;
            break;
        }
        }
    }

    // ------------------------------------------------------------ frames
    double lastGood = -10;
    double berErr = 0, berBits = 0, snrAvg = 0;
    uint32_t callBer = 0, callBits = 0;
    int idHalves[4] = {-1, -1, -1, -1};
    bool statusDue = false; DpmrCall status;   // the standard: a status header seen, its code comes in the end frame
    int sdFrame = 0;                           // the standard's type 2 data: frames since the header
    bool sdOn = false; DpmrCall sd; int sdBlocks = 0; std::vector<int> sdRaw; bool sdBinary = false;
    std::unique_ptr<NxdnAmbe> ambe;

    void addBer(int e, int n) { if (e < 0) return; berErr += e; berBits += n; callBer += (uint32_t)e; callBits += (uint32_t)n; }
    void event(const std::string& s) {
        char b[24];
        const time_t t = time(nullptr);
        struct tm gt;
#ifdef _WIN32
        gmtime_s(&gt, &t);
#else
        gmtime_r(&t, &gt);
#endif
        snprintf(b, sizeof b, "%02d:%02d:%02d  ", gt.tm_hour, gt.tm_min, gt.tm_sec);
        tel.events.insert(tel.events.begin(), b + s);
        if (tel.events.size() > kMaxEvents) tel.events.pop_back();
    }
    void pushLog(const DpmrCall& c) {
        tel.log.insert(tel.log.begin(), c);
        if (tel.log.size() > kDpmrLogMax) tel.log.pop_back();
    }
    void good(double snr) {
        lastGood = sigSec();
        tel.inverted = g < 0;
        pol = g < 0 ? -1.f : 1.f;
        tel.deviationHz = (float)(3 * std::fabs(g));
        tel.cfoHz = d;
        snrAvg = snrAvg == 0 ? snr : 0.8 * snrAvg + 0.2 * snr;
        tel.snrDb = (float)snrAvg;
    }
    // hard bits of n symbols from the first one, and their SNR
    double bitsAt(int64_t first, int nSym, uint8_t* bits) {
        double mse = 0;
        for (int k = 0; k < nSym; k++) {
            const double x = (at(first + (int64_t)k * kSps) - d) / g;
            const int l = nearestLevel(x);
            mse += (x - l) * (x - l);
            bits[2 * k] = l < 0; bits[2 * k + 1] = std::abs(l) == 3;
        }
        return 10 * std::log10(5.0 / std::max(1e-4, mse / std::max(1, nSym)));
    }
    // soft values of the same bits (> 0 a 1): the first bit of a dibit is 1 below zero, the second 1 on an outer level
    void softAt(int64_t first, int nSym, float* soft) const {
        for (int k = 0; k < nSym; k++) {
            const float x = (float)((at(first + (int64_t)k * kSps) - d) / g);
            soft[2 * k] = -x; soft[2 * k + 1] = std::fabs(x) - 2.f;
        }
    }
    // a block of Hamming words, soft decision (about 1.5 dB over the hard decoder)
    int blockAt(int64_t first, int nSym, int nWords, uint8_t* info, dpmr::Form f, int pnFrom = 0) {
        float soft[288];
        softAt(first, nSym, soft);
        return dpmr::blockDecodeSoft(soft, nWords, info, f, pnFrom);
    }
    int ccAt(int64_t first) {
        float v[dpmr::kCcSym];
        for (int k = 0; k < dpmr::kCcSym; k++) v[k] = (float)((at(first + (int64_t)k * kSps) - d) / g);
        float sc = 0, best = 0.6f;
        int cc = -1;
        for (int f : {dpmr::kFormOld, dpmr::kFormEtsi}) {
            if (form >= 0 && f != form) continue;
            const int c = dpmr::ccDecode(v, &sc, (dpmr::Form)f);
            if (sc > best) { best = sc; cc = c; }
        }
        return cc;
    }
    DpmrCall fresh(int kind) {
        DpmrCall n;
        n.wallTime = (int64_t)time(nullptr); n.startSec = sigSec(); n.kind = kind; n.cc = tel.cc; n.channel = curCh;
        return n;
    }

    void decodeHeader(int64_t e) {
        tel.frames++;
        dpmr::Header h;
        bool ok = false; double snr = 0;
        // Both polarities (FS1 seen as FS4, or the other way) and both forms, each from HI0, HI1 and the two added (3 dB stronger than either).
        // The CRC-8 alone lets the wrong form through once in 256 tries, with about one correction a word: the fewest corrections win, and the
        // standard's form may not need more than kMaxFix.
        constexpr int kMaxFix = 8;
        int best = 1000, bestBits = 120;
        bool flipped = false;
        const double g0 = g;
        for (int flip = 0; flip < 2; flip++) {
            g = flip ? -g0 : g0;
            float s[3][dpmr::kHiBits];
            for (int part = 0; part < 2; part++) softAt(e + (int64_t)(1 + 72 * part) * kSps, 60, s[part]);
            for (int i = 0; i < dpmr::kHiBits; i++) s[2][i] = s[0][i] + s[1][i];
            for (int f : {dpmr::kFormOld, dpmr::kFormEtsi})
                for (int part = 0; part < 3; part++) {
                    uint8_t info[80];
                    dpmr::Header t;
                    const int fixed = dpmr::blockDecodeSoft(s[part], 10, info, (dpmr::Form)f);
                    if (fixed < 0 || fixed >= best || (f == dpmr::kFormEtsi && fixed > kMaxFix) || !dpmr::headerParse(info, t, (dpmr::Form)f)) continue;
                    ok = true; best = fixed; bestBits = part == 2 ? 240 : 120; h = t; form = f; flipped = flip == 1;
                    uint8_t air[dpmr::kHiBits];
                    snr = bitsAt(e + (int64_t)(1 + 72 * (part % 2)) * kSps, 60, air);
                }
        }
        g = flipped ? -g0 : g0;
        if (flipped) packetHdr = !packetHdr;
        if (ok) addBer(best, bestBits);
        const int cc = ccAt(e + 61 * kSps);
        if (cc >= 0) tel.cc = cc;
        if (!ok) { tel.hdrBad++; counts(); return; }
        tel.hdrOk++;
        good(snr);
        counts();
        char b[220];
        snprintf(b, sizeof b, "%s %s: %s -> %s, %s, %s, CC %d%s", packetHdr ? "FS4 packet header" : "header", dpmr::hdrTypeName(h.type, (dpmr::Form)form), dpmrId(h.own).c_str(), dpmrId(h.called).c_str(),
                 dpmr::callTypeName(h.callType), dpmr::commModeName(h.commMode), tel.cc, h.emergency ? ", EMERGENCY" : "");
        event(b);
        const bool etsi = form == dpmr::kFormEtsi;
        statusDue = false;
        const bool dataMode = h.commMode == dpmr::kData1 || h.commMode == dpmr::kData2;
        // the standard sends the status code in the end frame: a status header (5.2.9), or a data header of format 0 (5.5.19.2)
        if (etsi && (h.type == dpmr::kEtsiStatus || (h.type == dpmr::kHdrComm && dataMode && h.extra == 0x100))) {
            status = fresh(1);
            status.src = h.own; status.dst = h.called; status.callType = h.callType; status.commMode = h.commMode; status.emergency = h.emergency;
            statusDue = true;
            return;
        }
        if (!etsi && h.type == dpmr::kHdrStatus) {
            DpmrCall n = fresh(1);
            n.src = h.own; n.dst = h.called; n.callType = h.callType; n.commMode = h.commMode; n.emergency = h.emergency; n.endSeen = true;
            n.text = "status " + std::to_string(h.extra);
            pushLog(n);
            return;
        }
        if (h.type != dpmr::kHdrComm) return;
        if (dataMode || h.commMode == dpmr::kPacket) {
            endData();
            sdOn = true; sd = fresh(h.commMode == dpmr::kPacket ? 3 : 2); sdRaw.clear(); sdBinary = false;
            sd.src = h.own; sd.dst = h.called; sd.callType = h.callType; sd.commMode = h.commMode; sd.emergency = h.emergency;
            sdBlocks = etsi ? 0 : h.extra;
            sdFrame = 0;
            return;
        }
        if (tel.now.active && tel.now.src == h.own && tel.now.dst == h.called) return;
        startCall(h.own, h.called, h.callType, h.commMode, h.emergency, false);
    }

    void counts() {
        tel.blocksOk = tel.hdrOk + tel.cchOk + tel.endOk + tel.dataOk;
        tel.blocksBad = tel.hdrBad + tel.cchBad + tel.endBad + tel.dataBad;
        tel.berPct = berBits > 0 ? (float)(100 * berErr / berBits) : 0.f;
        if (tel.now.active) { tel.now.durSec = sigSec() - tel.now.startSec; tel.now.berPct = callBits ? 100.f * callBer / callBits : 0.f; }
    }

    bool decodeFrame(int64_t s, int& fn) {
        // the decision-directed level over the frame's own symbols first
        {
            float v[dpmr::kFrameSym]; int lv[dpmr::kFrameSym];
            symsAt(s, dpmr::kFrameSym, v);
            for (int k = 0; k < dpmr::kFrameSym; k++) lv[k] = nearestLevel((v[k] - d) / g);
            double gg, dd;
            lsFit(v, lv, dpmr::kFrameSym, gg, dd);
            if (gg * g > 0 && std::fabs(gg) > 0.5 * std::fabs(g) && std::fabs(gg) < 2 * std::fabs(g)) { g = gg; d = dd; }
        }
        tel.frames++;
        if (frameIdx % 2 == 1 || fromSearch) { const int cc = ccAt(s); if (cc >= 0 && frameIdx % 2 == 1) tel.cc = cc; }
        uint8_t air[dpmr::kTchBits], info[192];
        const double snr = bitsAt(s + 12 * kSps, 36, air);
        dpmr::Cch c;
        int fixed = -1;
        bool ok = false;
        for (int f : {dpmr::kFormOld, dpmr::kFormEtsi}) {
            if (form >= 0 && f != form) continue;
            uint8_t b[48];
            dpmr::Cch t;
            const int fx = blockAt(s + 12 * kSps, 36, 6, b, (dpmr::Form)f);
            if (fx < 0 || !dpmr::cchParse(b, t, (dpmr::Form)f) || (ok && fx >= fixed)) continue;
            // A CRC-7 is little proof when nothing else is known. Twelve sync symbols led here, and in the standard they start frames 0 and 2 only
            if (f == dpmr::kFormEtsi && (fromSearch || form < 0) && (fx > 4 || (fromSearch && t.frame % 2))) continue;
            ok = true; fixed = fx; c = t; formTry = f;
        }
        if (ok) form = formTry;
        const bool etsi = (form >= 0 ? form : formTry) == dpmr::kFormEtsi;
        if (ok) { tel.cchOk++; addBer(fixed, 72); fn = c.frame; tel.slowData = c.slowData; tel.cchVersion = c.version; tel.cchMode = c.commMode; good(snr); }
        else tel.cchBad++;
        if (fromSearch && !ok) { counts(); return false; }
        if (fromSearch) frameIdx = c.frame;   // late entry: the frame number places it in the superframe
        bitsAt(s + 48 * kSps, 144, air);
        const int mode = ok ? c.commMode : sdOn ? sd.commMode : tel.now.active ? tel.now.commMode : -1;
        if (etsi && (mode == dpmr::kData1 || mode == dpmr::kData2 || mode == dpmr::kPacket)) {
            if (mode == dpmr::kData2) data2Frame(s, ok, c);   // types 1 and 3 have no blocks to check here
        } else if (mode == dpmr::kData1 || mode == dpmr::kData2 || mode == dpmr::kPacket) {
            const int fx = blockAt(s + 48 * kSps, 144, 24, info, dpmr::kFormOld);
            int blk = 0; std::string txt;
            if (fx >= 0 && dpmr::dataParse(info, blk, txt)) {
                tel.dataOk++; addBer(fx, 288);
                if (sdOn && blk * 21 >= (int)sd.text.size()) {
                    if ((int)sd.text.size() < blk * 21) sd.text.append((size_t)(blk * 21) - sd.text.size(), '?');
                    sd.text += txt;
                    if (sdRaw.size() < (size_t)blk * 21 + 21) sdRaw.resize((size_t)blk * 21 + 21, -1);
                    uint8_t raw[21]; dpmr::dataBytes(info, raw);
                    for (int i = 0; i < 21; i++) { sdRaw[(size_t)blk * 21 + i] = raw[i]; sdBinary = sdBinary || dect2::payloadBinary(raw[i]); }
                }
            } else tel.dataBad++;
        } else if (mode >= 0) {
            if (ok && !tel.now.active && fromSearch) startCall(-1, -1, c.callType, c.commMode, c.emergency, true);
            if (ok && tel.now.active) {
                idHalves[c.frame & 3] = c.idPart;
                if (idHalves[0] >= 0 && idHalves[1] >= 0) tel.now.dst = ((int64_t)idHalves[0] << 12) | idHalves[1];
                if (idHalves[2] >= 0 && idHalves[3] >= 0) tel.now.src = ((int64_t)idHalves[2] << 12) | idHalves[3];
                if (etsi && tel.now.dst >= 0) tel.now.callType = dpmr::etsiCallType(c.callType == dpmr::kAllCall ? 0 : 1, (uint32_t)tel.now.dst);
                if (tel.now.cc < 0) tel.now.cc = tel.cc;
            }
            if (tel.now.active && (ok || !fly)) {
                if (!etsi) {   // the standard adds the voice after the scrambler (11.2, figure 11.4)
                    uint8_t pn[288];
                    dpmr::pn9(pn, 288);
                    for (int i = 0; i < 288; i++) air[i] ^= pn[i];
                }
                for (int vf = 0; vf < 4; vf++) voiceFrame(air + 72 * vf);
            }
        }
        counts();
        return ok;
    }

    // the standard's type 2 data: four blocks of five bytes after the CCH, on the same scrambler run; the slow data field gives the length
    void data2Frame(int64_t s, bool cchOk, const dpmr::Cch& c) {
        const dpmr::SlowFields f = dpmr::slowFields(c.slowData, dpmr::kData2);
        const int idx = sdFrame++;
        if (cchOk && f.dp != 3) return;   // no data in this frame
        const int len = cchOk ? std::min(f.dataLength, 20) : 20;
        for (int b = 0; b < 4; b++) {
            uint8_t info[48], by[5];
            const int fx = blockAt(s + (48 + 36 * b) * kSps, 36, 6, info, dpmr::kFormEtsi, 72 * (b + 1));
            if (fx < 0 || !dpmr::data2Parse(info, by)) { tel.dataBad++; continue; }
            tel.dataOk++; addBer(fx, 72);
            if (!sdOn) continue;
            for (int i = 0; i < 5 && 5 * b + i < len; i++) {
                const size_t at = (size_t)(20 * idx + 5 * b + i);
                if (sdRaw.size() <= at) sdRaw.resize(at + 1, -1);
                sdRaw[at] = by[i]; sdBinary = sdBinary || dect2::payloadBinary(by[i]);
            }
        }
        sd.text.clear();
        for (int v : sdRaw) if (v) sd.text += v < 0 ? '?' : v >= 32 && v < 127 ? (char)v : '.';
    }

    void decodeEnd(int64_t first) {
        uint8_t air[dpmr::kEndBits], info[48];
        const double snr = bitsAt(first, 36, air);
        dpmr::End e;
        const bool etsi = form == dpmr::kFormEtsi;
        int fixed = -1;
        if (etsi) {
            float soft[dpmr::kEndBits];
            softAt(first, 36, soft);
            fixed = dpmr::endDecodeEtsi(soft, e);
        } else fixed = blockAt(first, 36, 6, info, dpmr::kFormOld);
        tel.frames++;
        if (fixed >= 0 && (etsi || dpmr::endParse(info, e))) {
            tel.endOk++; addBer(fixed, 72); good(snr);
            if (sdOn) endData();
            else if (tel.now.active) { if (tel.now.src < 0 && !etsi) tel.now.src = e.own; endCall(true); }
            if (etsi && statusDue && e.type == 1) { status.text = "status " + std::to_string(e.status); status.endSeen = true; pushLog(status); }
            event(etsi ? e.type == 1 ? "end frame, status " + std::to_string(e.status) : std::string("end frame") : "end frame from " + dpmrId(e.own));
        } else { tel.endBad++; if (sdOn) endData(); else if (tel.now.active) endCall(true); }
        statusDue = false;
        counts();
    }

    void startCall(int64_t src, int64_t dst, int type, int commMode, bool emer, bool late) {
        if (tel.now.active) endCall(false);
        DpmrCall n = fresh(0);
        n.active = true; n.src = src; n.dst = dst; n.callType = type; n.commMode = commMode; n.emergency = emer; n.lateEntry = late;
        tel.now = n;
        for (int& h : idHalves) h = -1;
        callBer = callBits = 0;
        if (late) tel.lateEntries++;
        ambe = tel.ambe ? std::make_unique<NxdnAmbe>() : nullptr;
        if (late) event("voice joined late (CCH superframe)");
    }
    void endCall(bool seen) {
        if (!tel.now.active) return;
        flushAudio();
        tel.now.active = false;
        tel.now.endSeen = seen;
        tel.now.durSec = sigSec() - tel.now.startSec;
        pushLog(tel.now);
        char b[160];
        snprintf(b, sizeof b, "dPMR call %s -> %s (%s, CC %d), %.1f s%s", dpmrId(tel.now.src).c_str(), dpmrId(tel.now.dst).c_str(), dpmr::callTypeName(tel.now.callType), tel.now.cc,
                 tel.now.durSec, seen ? "" : ", signal lost");
        if (log) log(b);
    }
    void endData() {
        if (!sdOn) return;
        sdOn = false;
        sd.durSec = sigSec() - sd.startSec; sd.endSeen = true; sd.hex = dect2::payloadHex(sdRaw); sd.binary = sdBinary;
        pushLog(sd);
        event(std::string(sd.kind == 3 ? "packet data " : "short message ") + dpmrId(sd.src) + " -> " + dpmrId(sd.dst) + ": " + sd.text);
    }
    void lost() {
        endCall(false);
        endData();
    }

    void voiceFrame(const uint8_t vb[72]) {
        tel.now.voiceFrames++;
        tel.voiceFrames++;
        if (vtap) vtap(vb);
        voice::Monitor* mon = activeMonitor();
        if (mon) {   // the voice monitor (voice_monitor.h) lists the call and says whether it is played
            voice::CallInfo ci;
            ci.carrierHz = channel.at(mon);
            ci.src = tel.now.src > 0 ? (uint32_t)tel.now.src : 0; ci.dst = tel.now.dst > 0 ? (uint32_t)tel.now.dst : 0;
            ci.group = tel.now.callType == dpmr::kGroup || tel.now.callType == dpmr::kAllCall; ci.emergency = tel.now.emergency; ci.codecMissing = !ambe || !ambe->ok();
            ci.errorRate = callBits > 200 ? (float)callBer / callBits : -1.f;
            if (tel.now.cc >= 0) ci.access = "CC " + std::to_string(tel.now.cc);
            if (tel.now.channel > 0) ci.access += (ci.access.empty() ? "" : ", ") + std::string("PMR446 ch ") + std::to_string(tel.now.channel);
            if (mon->offer(ci) != voice::Verdict::Play) return;
            playing = ci;
        }
        if (!ambe || !ambe->ok()) return;
        int16_t pcm[160];
        ambe->decode(vb, pcm);
        for (int16_t s : pcm) aud8.push_back(s / 32768.f);
        tel.voiceDecoded++;
        tel.now.voice = true;
        if (aud8.size() >= 1600) flushAudio();
    }

    void resetChain() { mode = Search; form = -1; statusDue = false; candN = -1; candR = 0; g = kUnit; d = 0; std::fill(y.begin(), y.end(), 0.f); yN = 0; initSym(); }

    // The call log and the decoded headers stay through resets: Clear and a loaded file reach the feed thread's copy through these requests (mu), and the
    // published report at once
    bool clearReq = false, loadReq = false;
    DpmrTelemetry loaded;
    double loadedAt = 0;                   // the report's clock the loaded lists are on
    static void moveLists(DpmrTelemetry& to, DpmrTelemetry& from) {
        to.log = std::move(from.log); to.events = std::move(from.events);
        from.log.clear(); from.events.clear();
    }
    static void shiftTimes(DpmrTelemetry& t, double dt) {
        for (auto& c : t.log) c.startSec += dt;
    }
    void takeRequests() {   // feed thread
        std::lock_guard<std::mutex> lk(mu);
        if (clearReq) { DpmrTelemetry e; moveLists(tel, e); clearReq = false; }
        if (loadReq) { shiftTimes(loaded, tel.timeSec - loadedAt); moveLists(tel, loaded); loadReq = false; }
    }
    void resetState() {
        { std::lock_guard<std::mutex> lk(mu); rate = rateSet; offset = offsetSet; baseCh = pmrChannelOf(tunedSet); }
        if (tel.now.active) endCall(false);
        curCh = baseCh;
        initFront();
        resetChain();
        power = 0; nPower = 0; nIn = 0; nextReport = 0.25 * rate; lastHop = 0;
        lastGood = -10; berErr = berBits = 0; snrAvg = 0; sdOn = false;
        const uint64_t seq = tel.seq;
        DpmrTelemetry keep;                          // the lists stay (clearResults): the clock starts again, they move back by the time it had reached
        moveLists(keep, tel);
        shiftTimes(keep, -tel.timeSec);
        tel = DpmrTelemetry(); tel.seq = seq;
        moveLists(tel, keep);
        tel.inputRate = rate;
        tel.channel = curCh;
        tel.ambe = nxdnAmbeAvailable(&tel.ambePath);
    }

    void scanStep() {
        tel.scanning = scanSet.load() && baseCh > 0;
        if (!tel.scanning) {
            if (curCh != baseCh) { curCh = baseCh; tel.channel = curCh; initFront(); resetChain(); }
            return;
        }
        const double t = sigSec();
        if (mode != Search || tel.now.active || sdOn || t - lastGood < 1.0 || t - lastHop < 0.5) return;
        lastHop = t;
        curCh = curCh % 16 + 1;
        tel.channel = curCh;
        tel.cc = -1;
        initFront();
        resetChain();
    }

    void report() {
        if (tapReq.exchange(false)) { std::lock_guard<std::mutex> lk(mu); tap = tapSet; vtap = vtapSet; }
        tel.seq++;
        tel.timeSec = sigSec();
        tel.levelDb = nPower ? (float)(10 * std::log10(power / (double)nPower + 1e-20)) : -200.f;
        power = 0; nPower = 0;
        if (!tel.ambe && tel.seq % 40 == 0) tel.ambe = nxdnAmbeAvailable(&tel.ambePath);
        if (tel.now.active) tel.now.durSec = sigSec() - tel.now.startSec;
        if (sdOn && sigSec() - sd.startSec > 10) endData();
        if (tel.now.active && mode == Search && sigSec() - lastGood > 1.0) endCall(false);
        scanStep();
        tel.state = tel.now.active ? 2 : sigSec() - lastGood < 1.5 ? 1 : 0;
        tel.dataValid = tel.state >= 1;
        std::lock_guard<std::mutex> lk(mu);
        pub = tel;
    }
};

DpmrReceiver::DpmrReceiver() : p_(std::make_unique<Impl>()) {}
DpmrReceiver::~DpmrReceiver() = default;

void DpmrReceiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->rateSet = r; p_->resetReq = true; }
void DpmrReceiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->offsetSet) { p_->offsetSet = hz; p_->resetReq = true; } }
void DpmrReceiver::setChannel(double mhz) { std::lock_guard<std::mutex> lk(p_->mu); if (mhz != p_->tunedSet) { p_->tunedSet = mhz; p_->resetReq = true; } }
void DpmrReceiver::setScan(bool on) { p_->scanSet = on; }
bool DpmrReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rateSet >= dpmrTuning().minSampleRate - 1; }
void DpmrReceiver::reset() { p_->resetReq = true; }

void DpmrReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false)) m.resetState();
    m.takeRequests();
    if (m.tapReq.load()) { std::lock_guard<std::mutex> lk(m.mu); m.tap = m.tapSet; m.vtap = m.vtapSet; m.tapReq = false; }
    if (m.rate <= 0 || n == 0) return;
    voice::feedPieces(m, x, n, [&](const cf32* p, size_t k) { m.input(p, k); });
    m.nPower += (int64_t)n;
}

void DpmrReceiver::clearResults() {
    std::lock_guard<std::mutex> lk(p_->mu);
    DpmrTelemetry e;
    Impl::moveLists(p_->pub, e);
    p_->clearReq = true; p_->loadReq = false;
    p_->pub.seq++;
}
std::string DpmrReceiver::saveResults() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return results::pack(p_->pub.timeSec, p_->pub.log, p_->pub.events);
}
bool DpmrReceiver::loadResults(const std::string& blob) {
    double t0 = 0;
    DpmrTelemetry l;
    if (!results::unpack(blob, t0, l.log, l.events)) return false;
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl::shiftTimes(l, p_->pub.timeSec - t0);
    DpmrTelemetry c = l;
    Impl::moveLists(p_->pub, c);
    Impl::moveLists(p_->loaded, l);
    p_->loadedAt = p_->pub.timeSec;
    p_->loadReq = true;
    p_->pub.seq++;
    return true;
}
bool DpmrReceiver::telemetry(DpmrTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}
void DpmrReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }
void DpmrReceiver::setVolume(float v) { p_->volume = std::max(0.f, std::min(1.f, v)); }
void DpmrReceiver::setMuted(bool m) { p_->muted = m; }
void DpmrReceiver::setSilent(bool s) { p_->silent = s; }
void DpmrReceiver::setChannelHz(double hz) { p_->channel.set(hz); }
void DpmrReceiver::setVoiceMonitor(voice::Monitor* m) { p_->monSet = m; }
void DpmrReceiver::setAudioTap(std::function<void(const float*, size_t)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->tapSet = std::move(cb); p_->tapReq = true; }
void DpmrReceiver::setVoiceTap(std::function<void(const uint8_t bits[72])> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->vtapSet = std::move(cb); p_->tapReq = true; }

ModeTuning dpmrTuning() {
    ModeTuning t;
    t.stdMode = 47; t.id = "dpmr"; t.name = "dPMR";
    t.minMhz = 30; t.maxMhz = 1000; t.defMhz = 446.103125;   // PMR446 digital channel 1
    t.sampleRate = 2000000;
    t.basebandHz = 1750000;
    t.bandwidthMhz = 0.00625;
    t.minSampleRate = 250000;
    t.tuneOffsetHz = 50000;                  // the radio sits 50 kHz above the channel, away from its DC spike
    return t;
}

} // namespace dect2
