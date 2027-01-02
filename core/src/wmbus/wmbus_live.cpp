// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wireless M-Bus receiver for the engine (see wmbus_live.h).
#include "dect2/wmbus/wmbus_live.h"
#include "dect2/voicekeys/voice_keys.h"
#include "dect2/wmbus/wmbus_tel.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/timecompat.h"
#include "dect2/common/bits.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>

namespace dect2 {

namespace {
using dect2::math::kPi;
using namespace wmbus;


struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
    void lowpass(double fc, double fs, double q) {
        const double w = 2 * kPi * fc / fs, c = std::cos(w), al = std::sin(w) / (2 * q), a0 = 1 + al;
        b0 = (1 - c) / 2 / a0; b1 = (1 - c) / a0; b2 = b0; a1 = -2 * c / a0; a2 = (1 - al) / a0;
    }
};

constexpr size_t kMaxChips = 1000;
constexpr int kChunk = 2048;   // input samples mixed per channel before their working-rate samples are handed on

// two doubles worked on together (SSE2 / NEON): I and Q of a filter, or the oscillators of two channels
typedef double V2d __attribute__((vector_size(16)));

// atan2 for finite arguments, written out so that it sits inside the sample loop (rational approximation of Cephes atan, within about 1e-16)
inline double fastAtan2(double y, double x) {
    const double ax = std::fabs(x), ay = std::fabs(y);
    const double mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    const bool far = mn > 0.41421356237309503 * mx;   // above tan(pi / 8): turned back by pi / 4
    const double num = far ? mn - mx : mn, den = far ? mn + mx : mx;
    const double t = den > 0 ? num / den : 0.0, z = t * t;
    const double pz = (((-8.750608600031904122785e-1 * z - 1.615753718733365076637e1) * z - 7.500855792314704667340e1) * z - 1.228866684490136173410e2) * z - 6.485021904942025371773e1;
    const double qz = ((((z + 2.485846490142306297962e1) * z + 1.650270098316988542046e2) * z + 4.328810604912902668951e2) * z + 4.853903996359136964868e2) * z + 1.945506571482613964425e2;
    double a = t + t * (z * pz / qz);
    if (far) a += kPi / 4;
    if (ay > ax) a = kPi / 2 - a;
    if (std::signbit(x)) a = kPi - a;
    return std::copysign(a, y);
}

// The mixers of P pairs of channels over n samples of one bin, side by side: each oscillator is a chain of its own, so the chains overlap in the processor.
struct MixPair { V2d lr, li, sr, si, ar, ai; };
template <int P> inline void mixRun(const float* x, int n, MixPair* pairs) {
    MixPair q[P];
    for (int p = 0; p < P; p++) q[p] = pairs[p];
    for (int i = 0; i < n; i++) {
        const double re = x[2 * i], im = x[2 * i + 1];
        for (int p = 0; p < P; p++) {
            MixPair& m = q[p];
            m.ar += re * m.lr - im * m.li;
            m.ai += re * m.li + im * m.lr;
            const V2d nr = m.lr * m.sr - m.li * m.si, ni = m.lr * m.si + m.li * m.sr;
            m.lr = nr; m.li = ni;
        }
    }
    for (int p = 0; p < P; p++) pairs[p] = q[p];
}
}

struct WmbusLiveReceiver::Impl {
    std::atomic<uint32_t> phyMask{0};    // setPhyMask(): 0 every mode
    std::mutex mfrMu; std::string mfrFilter;   // setMfrFilter(): "" every manufacturer
    // ---- one chip demodulator: clock recovery, sync search and byte assembly for one mode of one channel
    struct Chip {
        Phy phy = Phy::S1;
        bool tc = false;                 // T1 and C1 share the sync word: the format marker tells them apart
        double chipRate = 0, sps = 1, invSps = 1, phase = 0, accSum = 0;
        int accN = 0;
        bool prevSlice = false;
        uint64_t sh = 0;
        int seen = 0;
        bool collecting = false, invert = false;
        Coding coding = Coding::Nrz;
        bool formatB = false;
        std::vector<uint8_t> pend;       // T / C: the first 8 chips, until the marker is known
        bool decided = false;
        int chipIdx = 0;                 // chips in the current symbol
        unsigned symAcc = 0;
        int nib = -1;
        int manPrev = -1;
        float manPrevSoft = 0;
        float symSoft[6] = {};
        int symN = 0, badSym = 0;        // symbols of this frame, and how many needed a soft decision (hard: not a code word)
        std::vector<float> pendSoft;
        std::vector<uint8_t> bytes;
        size_t need = 0;
        Phy usedPhy = Phy::S1;
        float rssi = -200;
        double cfoHz = 0;
        std::vector<float> soft;
    };
    struct Chan {
        ChannelDef def;
        double offHz = 0;
        double loRe = 1, loIm = 0, stRe = 1, stIm = 0;
        double accRe = 0, accIm = 0;
        int64_t k = 0;
        double binW = 1, norm = 1;   // norm: discriminator radians to units of the nominal deviation
        Biquad bq[2];
        V2d z1[2] = {}, z2[2] = {};  // the filter states, I and Q side by side
        double prevRe = 0, prevIm = 0;
        bool havePrev = false;
        double dc = 0, dcAlpha = 0.03;
        double pSlow = 0, pFast = 0, fastAlpha = 0.01, noise = 1e-12;
        int nColl = 0;
        std::vector<Chip> chips;
        uint64_t frames = 0, bad = 0;
        int index = 0;
    };

    std::mutex mu;
    std::function<void(const std::string&)> log;
    double rateSet = 0;
    std::atomic<double> centreReq{0};
    std::atomic<bool> resetReq{true}, clearReq{false};

    // channels with the same bin width share their bin edges, so their mixers run together
    struct Group {
        std::vector<int> ch;         // indices into chans
        double binW = 1, binEnd = 1; // the bin ends at the first input sample count >= binEnd
        int64_t nOut = 0;
        int accN = 0, loCount = 0;
    };
    struct Out { double re, im; int at, chan; };
    std::vector<Group> groups;
    std::vector<Out> outs;
    std::vector<float> xin;

    double rate = 0, centre = 0;
    std::vector<Chan> chans;
    int64_t nIn = 0;
    double nextReport = 0, nextSecond = 1;
    bool dirty = true;
    WmbusTelemetry pub;
    std::deque<WmbusFrameLog> flog;
    std::vector<WmbusDevice> devs;
    std::deque<float> levelHist;
    std::vector<int16_t> trace;
    uint64_t okN = 0, badN = 0, encN = 0, syncN = 0, falseN = 0;
    double lastCfo = 0;
    float bestSnr = 0, bestLevel = -200;
    int stateNow = 0;

    double tNow() const { return rate > 0 ? (double)nIn / rate : 0; }

    void resetState() {
        rate = rateSet;
        centre = centreReq.load();
        chans.clear();
        groups.clear();
        nIn = 0; nextReport = 0; nextSecond = 1;
        if (rate <= 0) return;
        const auto plan = channelPlan(centre, rate);
        int idx = 0;
        for (const auto& d : plan) {
            Chan c;
            c.def = d;
            c.index = idx++;
            const double c0 = centre > 0 ? centre : 868.625e6;
            c.offHz = d.freqHz - c0;
            const double w = -2 * kPi * c.offHz / rate;
            c.stRe = std::cos(w); c.stIm = std::sin(w);
            c.binW = rate / d.fsOut;
            const double q[2] = {0.5412, 1.3066};
            for (int i = 0; i < 2; i++) c.bq[i].lowpass(d.lpfHz, d.fsOut, q[i]);
            double slowest = 1e9;
            for (Phy p : d.phys) slowest = std::min(slowest, phySpec(p).chipRate);
            c.dcAlpha = 1.0 / (8.0 * d.fsOut / slowest);
            c.fastAlpha = 1.0 / (16.0 * d.fsOut / slowest);
            bool tcDone = false;
            for (Phy p : d.phys) {
                if ((p == Phy::T1 || p == Phy::C1A) && tcDone) continue;
                Chip ch;
                ch.phy = p == Phy::C1A ? Phy::T1 : p;
                ch.tc = (p == Phy::T1 || p == Phy::C1A);
                tcDone |= ch.tc;
                ch.chipRate = phySpec(p).chipRate;
                ch.sps = d.fsOut / ch.chipRate;
                ch.invSps = 1.0 / ch.sps;
                c.chips.push_back(ch);
            }
            c.norm = 1.0 / (2 * kPi * phySpec(d.phys[0]).devHz / d.fsOut);
            Group* g = nullptr;
            for (auto& o : groups) if (o.binW == c.binW && o.ch.size() < 8) g = &o;   // 8: the pairs of mixGroup
            if (!g) { groups.push_back(Group()); g = &groups.back(); g->binW = g->binEnd = c.binW; }
            g->ch.push_back((int)chans.size());
            chans.push_back(std::move(c));
        }
        xin.resize(2 * kChunk);
        outs.reserve(chans.size() * (size_t)kChunk);
        // the table of channels for the interface
        pub.channels.clear();
        for (const auto& c : chans) {
            WmbusChannelInfo ci;
            ci.name = c.def.label; ci.freqHz = c.def.freqHz;
            for (Phy p : c.def.phys) { if (!ci.modes.empty()) ci.modes += " "; ci.modes += phyName(p); }
            std::string m;
            for (Phy p : c.def.phys) { if (p == Phy::C1A) m += "C1"; else { if (!m.empty()) m += " "; m += phyName(p); } }
            ci.modes = m;
            pub.channels.push_back(ci);
        }
        dirty = true;
    }

    float toDb(double p) const { return p > 1e-20 ? (float)(10 * std::log10(p)) : -200.f; }

    void publish() {
        pub.seq++;
        pub.state = okN || badN ? 2 : (bestSnr > 10 ? 1 : 0);
        pub.cfoHz = lastCfo;
        pub.snrDb = bestSnr;
        pub.levelDb = bestLevel;
        pub.dataValid = okN > 0;
        pub.blocksOk = okN; pub.blocksBad = badN;
        pub.timeSec = tNow(); pub.inputRate = rate; pub.centreHz = centre;
        pub.syncs = syncN; pub.encryptedFrames = encN; pub.falseSync = falseN;
        for (size_t i = 0; i < chans.size() && i < pub.channels.size(); i++) {
            pub.channels[i].levelDb = toDb(chans[i].pSlow);
            pub.channels[i].frames = chans[i].frames; pub.channels[i].bad = chans[i].bad;
        }
        pub.devices = devs;
        pub.log.assign(flog.begin(), flog.end());
        pub.levelHist.assign(levelHist.begin(), levelHist.end());
        pub.trace = trace;
    }

    void abortFrame(Chan& c, Chip& ch, bool falseSync) {
        if (ch.collecting) c.nColl--;
        ch.collecting = false;
        ch.seen = 0;
        if (falseSync) falseN++;
    }

    void finish(Chan& c, Chip& ch) {
        Frame f;
        const bool fb = ch.formatB;
        const bool ok = parseFrame(ch.bytes.data(), ch.bytes.size(), fb, f);
        if (f.encrypted) {
            voicekeys::CallKeyInfo ki; ki.protocol = voicekeys::Protocol::WMBus;
            for (const auto& k : voicekeys::KeyStore::instance().candidates(ki))
                if (k.key.size() == 16 && decryptFrame(f, k.key.data())) break;
        }
        const Phy ph = ch.tc ? (fb ? Phy::C1B : (ch.coding == Coding::ThreeOfSix ? Phy::T1 : Phy::C1A)) : ch.phy;
        const int64_t now = unixNow();
        WmbusFrameLog lg;
        lg.wallTime = now; lg.phy = (int)ph; lg.channel = c.index; lg.rssiDb = ch.rssi; lg.crcOk = ok;
        lg.hex = f.hex();
        if (lg.hex.empty()) { char b[4]; for (uint8_t x : ch.bytes) { snprintf(b, sizeof b, "%02X", x); lg.hex += b; } }
        if (!ok) {
            badN++; c.bad++;
            lg.summary = f.error.empty() ? "CRC failed" : f.error;
            lg.mfr = f.mfr; lg.id = f.id;
        } else {
            okN++; c.frames++;
            lg.mfr = f.mfr; lg.id = f.id; lg.type = f.typeName; lg.encrypted = f.encrypted;
            std::string s;
            if (f.wize) {
                char w[160];
                snprintf(w, sizeof w, "Wize v%d net %d app %d msg %d, time stamp %d, %s", f.wizeVers, f.wizeNetwId, f.wizeApp, f.wizeCpt, f.wizeTStamp,
                         f.wizeKeySel ? "L7 encrypted" : "L7 in clear");
                s = w;
                if (f.encrypted) encN++;
            } else if (f.encrypted) { s = "encrypted payload"; encN++; }
            else {
                for (size_t i = 0; i < f.records.size() && i < 4; i++) { if (i) s += "; "; s += f.records[i].quantity + " " + f.records[i].value; }
                if (f.records.empty()) s = f.payload.empty() ? "no data" : (f.hasManufacturerData ? "manufacturer data" : f.ciName);
            }
            lg.summary = s;
            WmbusDevice* dv = nullptr;
            for (auto& d : devs) if (d.id == f.id && d.mfr == f.mfr && d.type == f.typeName) { dv = &d; break; }
            if (!dv) { devs.push_back(WmbusDevice()); dv = &devs.back(); dv->mfr = f.mfr; dv->id = f.id; dv->type = f.typeName; dv->firstSeen = now; }
            dv->version = f.version; dv->phy = (int)ph; dv->count++; dv->lastSeen = now; dv->rssiDb = ch.rssi;
            dv->encrypted = f.encrypted; dv->last = s; dv->records = f.records; dv->status = f.statusText;
            std::stable_sort(devs.begin(), devs.end(), [](const WmbusDevice& a, const WmbusDevice& b) { return a.lastSeen > b.lastSeen; });
            if (devs.size() > kWmbusDevMax) devs.pop_back();
            if (log) { char b[200]; snprintf(b, sizeof b, "wM-Bus %s %s %s: %s", phyName(ph), f.mfr.c_str(), f.id.c_str(), s.c_str()); log(b); }
        }
        flog.push_front(lg);
        while (flog.size() > kWmbusLogMax) flog.pop_back();
        lastCfo = ch.cfoHz;
        trace.clear();
        for (float v : ch.soft) trace.push_back((int16_t)std::max(-32000.f, std::min(32000.f, v * 16384.f)));
        dirty = true;
        abortFrame(c, ch, false);
    }

    // one decoded byte; returns false when the frame is complete or dropped
    void addByte(Chan& c, Chip& ch, uint8_t b) {
        ch.bytes.push_back(b);
        if (ch.bytes.size() == 1) {
            if (b < 9) { abortFrame(c, ch, true); return; }
            ch.need = airLength(b, ch.formatB);
            if (ch.need > 300) { abortFrame(c, ch, true); return; }
        }
        if (ch.bytes.size() >= ch.need && ch.need) finish(c, ch);
    }

    // a coded symbol that was not a code word: decided by the soft values; a frame with too many of them is noise (a false sync)
    bool softSymbol(Chan& c, Chip& ch) {
        ch.badSym++;
        if (ch.badSym * 4 > ch.symN + 8) { abortFrame(c, ch, true); return false; }
        return true;
    }

    void symbolChip(Chan& c, Chip& ch, int bit, float soft) {
        switch (ch.coding) {
        case Coding::Nrz:
            ch.symAcc = (ch.symAcc << 1) | (unsigned)bit;
            if (++ch.chipIdx == 8) { const uint8_t b = (uint8_t)ch.symAcc; ch.chipIdx = 0; ch.symAcc = 0; addByte(c, ch, b); }
            break;
        case Coding::Manchester: {
            if (ch.manPrev < 0) { ch.manPrev = bit; ch.manPrevSoft = soft; break; }
            ch.symN++;
            int b = ch.manPrev;
            if (ch.manPrev == bit) {   // 00 or 11: the chip pair says which of 10 / 01 is nearer
                if (!softSymbol(c, ch)) return;
                b = ch.manPrevSoft - soft > 0 ? 1 : 0;
            }
            ch.symAcc = (ch.symAcc << 1) | (unsigned)b;
            ch.manPrev = -1;
            if (++ch.chipIdx == 8) { const uint8_t v = (uint8_t)ch.symAcc; ch.chipIdx = 0; ch.symAcc = 0; addByte(c, ch, v); }
            break;
        }
        case Coding::ThreeOfSix:
            ch.symSoft[ch.chipIdx] = soft;
            ch.symAcc = (ch.symAcc << 1) | (unsigned)bit;
            if (++ch.chipIdx == 6) {
                int n = decode36(ch.symAcc);
                ch.chipIdx = 0; ch.symAcc = 0;
                ch.symN++;
                if (n < 0) {   // the code word nearest to the soft chips (largest correlation)
                        if (!softSymbol(c, ch)) return;
                    float best = -1e30f;
                    for (int k = 0; k < 16; k++) {
                        const int w = encode36((unsigned)k);
                        float m = 0;
                        for (int i = 0; i < 6; i++) m += ((w >> (5 - i)) & 1) ? ch.symSoft[i] : -ch.symSoft[i];
                        if (m > best) { best = m; n = k; }
                    }
                }
                if (ch.nib < 0) ch.nib = n; else { const uint8_t b = (uint8_t)(ch.nib << 4 | n); ch.nib = -1; addByte(c, ch, b); }
            }
            break;
        }
    }

    void onChip(Chan& c, Chip& ch, int bit, double soft) {
        ch.sh = (ch.sh << 1) | (uint64_t)bit;
        if (ch.seen < 64) ch.seen++;
        if (!ch.collecting) {
            if (ch.seen < 48) return;
            const PhySpec& sp = phySpec(ch.tc ? Phy::T1 : ch.phy);
            const uint64_t w = ch.sh & 0xFFFF;
            int e = bits::popcount64(w ^ sp.sync), ei = bits::popcount64((~w & 0xFFFF) ^ sp.sync);
            bool nB = false;   // mode N format B (Wize): its own sync word
            if (!ch.tc && (ch.phy == Phy::N1 || ch.phy == Phy::N24) && e > 1 && ei > 1) {
                e = bits::popcount64(w ^ kSyncNFormatB); ei = bits::popcount64((~w & 0xFFFF) ^ kSyncNFormatB); nB = true;
            }
            if (e > 1 && ei > 1) return;
            const bool inv = ei < e;
            uint64_t pre = (ch.sh >> 16) & 0xFFFFFFFFull;
            if (inv) pre = ~pre & 0xFFFFFFFFull;
            if (bits::popcount64((pre ^ (pre >> 1)) & 0x7FFFFFFFull) < 26) return;
            if (!c.def.wide) {   // 12.5 kHz neighbours overlap: the strongest of them owns the signal
                for (const auto& o : chans) if (&o != &c && !o.def.wide && std::fabs(o.def.freqHz - c.def.freqHz) < 15e3 && o.pFast > 1.5 * c.pFast) return;
            }
            ch.collecting = true; ch.invert = inv; c.nColl++;
            syncN++;
            ch.formatB = false; ch.decided = !ch.tc; ch.coding = ch.tc ? Coding::Nrz : sp.coding;
            if (!ch.tc) ch.coding = sp.coding;
            if (ch.phy == Phy::N1 || ch.phy == Phy::N24) { ch.coding = Coding::Nrz; ch.formatB = nB; }
            ch.pend.clear(); ch.pendSoft.clear(); ch.bytes.clear(); ch.need = 0; ch.chipIdx = 0; ch.symAcc = 0; ch.nib = -1; ch.manPrev = -1; ch.soft.clear();
            ch.symN = 0; ch.badSym = 0;
            ch.rssi = toDb(c.pFast);
            ch.cfoHz = c.dc * c.def.fsOut / (2 * kPi);
            return;
        }
        if (ch.soft.size() < kMaxChips) ch.soft.push_back((float)(ch.invert ? -soft : soft));
        const int b = ch.invert ? !bit : bit;
        const float sv = (float)(ch.invert ? -soft : soft);
        if (ch.tc && !ch.decided) {
            ch.pend.push_back((uint8_t)b);
            ch.pendSoft.push_back(sv);
            if (ch.pend.size() < 8) return;
            unsigned v = 0;
            for (size_t i = 0; i < ch.pend.size(); i++) v = (v << 1) | ch.pend[i];
            // mode C: 0x54 then 0xCD (format A) or 0x3D (format B); 010101 is not a 3-of-6 word, so T1 never starts with 0x54
            if (ch.pend.size() == 8 && v == 0x54) return;
            if (ch.pend.size() > 8 && ch.pend.size() < 16) return;
            ch.decided = true;
            if (ch.pend.size() == 16 && ((v & 0xFF) == 0xCD || (v & 0xFF) == 0x3D)) { ch.coding = Coding::Nrz; ch.formatB = (v & 0xFF) == 0x3D; }
            else {
                ch.coding = Coding::ThreeOfSix;
                const std::vector<uint8_t> pend = ch.pend;
                const std::vector<float> ps = ch.pendSoft;
                for (size_t i = 0; i < pend.size(); i++) { if (!ch.collecting) return; symbolChip(c, ch, pend[i], ps[i]); }
            }
            return;
        }
        symbolChip(c, ch, b, sv);
    }

    // one working-rate sample of a channel
    void sampleOut(Chan& c, double re, double im) {
        c.k++;
        V2d v = {re, im};
        for (int i = 0; i < 2; i++) {
            const Biquad& b = c.bq[i];
            const V2d y = b.b0 * v + c.z1[i];
            c.z1[i] = b.b1 * v - b.a1 * y + c.z2[i];
            c.z2[i] = b.b2 * v - b.a2 * y;
            v = y;
        }
        const double ar = v[0], ai = v[1];
        const double p = ar * ar + ai * ai;
        c.pSlow += (p - c.pSlow) * (1.0 / 2000);
        c.pFast += (p - c.pFast) * c.fastAlpha;
        double d = 0;
        if (c.havePrev) d = fastAtan2(ai * c.prevRe - ar * c.prevIm, ar * c.prevRe + ai * c.prevIm);
        c.prevRe = ar; c.prevIm = ai; c.havePrev = true;
        if (c.nColl == 0) c.dc += (d - c.dc) * c.dcAlpha;
        if ((c.k & 255) == 0) {   // noise floor: the lowest slow power, creeping up
            if (c.k > 8000) c.noise = std::min(c.noise * 1.0003, c.pSlow);
            if (c.noise < 1e-12) c.noise = 1e-12;
        }
        const double dn = d - c.dc;
        const double norm = c.norm;
        const bool s = dn > 0;
        for (auto& ch : c.chips) {
            if (s != ch.prevSlice) {
                const double err = ch.phase < 0.5 ? ch.phase : ch.phase - 1.0;
                ch.phase -= 0.12 * err;
                ch.prevSlice = s;
            }
            ch.phase += ch.invSps;
            // the chip value: the discriminator averaged over 80 % of the chip (3.9: was the middle half; about 1 dB for T1 and C1)
            if (ch.phase >= 0.1 && ch.phase < 0.9) { ch.accSum += dn; ch.accN++; }
            if (ch.phase >= 1.0) {
                ch.phase -= 1.0;
                const double avg = ch.accN ? ch.accSum / ch.accN : dn;
                ch.accSum = 0; ch.accN = 0;
                onChip(c, ch, avg > 0 ? 1 : 0, avg * norm);
            }
        }
    }

    // Mixes and decimates n <= kChunk input samples of one group; the working-rate samples go into outs with the input sample at which each is complete.
    void mixGroup(Group& g, int n) {
        const int nc = (int)g.ch.size(), np = (nc + 1) / 2;
        MixPair q[4] = {};
        for (int j = 0; j < nc; j++) {
            const Chan& c = chans[g.ch[j]];
            MixPair& m = q[j / 2];
            const int l = j & 1;
            m.lr[l] = c.loRe; m.li[l] = c.loIm; m.sr[l] = c.stRe; m.si[l] = c.stIm; m.ar[l] = c.accRe; m.ai[l] = c.accIm;
        }
        for (int i = 0; i < n;) {
            const int64_t at = nIn + i;   // samples before this one
            int64_t left = (int64_t)std::ceil(g.binEnd) - at;
            if (left < 1) left = 1;
            int run = (int)std::min<int64_t>(left, n - i);
            run = std::min(run, 4096 - g.loCount);
            const float* x = xin.data() + 2 * i;
            for (int p = 0; p < np; p += 3) {
                switch (std::min(3, np - p)) {
                case 1: mixRun<1>(x, run, q + p); break;
                case 2: mixRun<2>(x, run, q + p); break;
                default: mixRun<3>(x, run, q + p); break;
                }
            }
            i += run; g.accN += run; g.loCount += run;
            if (g.loCount >= 4096) {
                g.loCount = 0;
                for (int j = 0; j < nc; j++) {
                    MixPair& m = q[j / 2];
                    const int l = j & 1;
                    const double r = m.lr[l], s = m.li[l], a = 1.0 / std::sqrt(r * r + s * s);
                    m.lr[l] = r * a; m.li[l] = s * a;
                }
            }
            if ((double)(nIn + i) >= g.binEnd) {
                const double inv = 1.0 / (double)g.accN;
                for (int j = 0; j < nc; j++) {
                    MixPair& m = q[j / 2];
                    const int l = j & 1;
                    outs.push_back({m.ar[l] * inv, m.ai[l] * inv, i - 1, g.ch[j]});
                    m.ar[l] = 0; m.ai[l] = 0;
                }
                g.accN = 0;
                g.nOut++;
                g.binEnd = (double)(g.nOut + 1) * g.binW;
            }
        }
        for (int j = 0; j < nc; j++) {
            Chan& c = chans[g.ch[j]];
            const MixPair& m = q[j / 2];
            const int l = j & 1;
            c.loRe = m.lr[l]; c.loIm = m.li[l]; c.accRe = m.ar[l]; c.accIm = m.ai[l];
        }
    }

    // the meters every quarter second of input
    void report() {
        nextReport += 0.25;
        std::lock_guard<std::mutex> lk(mu);
        float best = -200, snr = 0;
        for (auto& c : chans) {
            const float lv = toDb(c.pSlow);
            const float sn = toDb(c.pSlow / std::max(c.noise, 1e-12));
            if (lv > best) { best = lv; snr = sn; }
        }
        bestLevel = best; bestSnr = snr;
        if (tNow() >= nextSecond) {
            nextSecond += 1;
            levelHist.push_back(best);
            while (levelHist.size() > kWmbusHist) levelHist.pop_front();
        }
        publish();
        dirty = false;
    }

    // one chunk: no meter report falls inside it except at its last sample
    void chunk(const cf32* x, int n) {
        for (int i = 0; i < n; i++) {
            float re = x[i].real(), im = x[i].imag();
            if (!std::isfinite(re) || !std::isfinite(im)) re = im = 0;
            xin[2 * (size_t)i] = re; xin[2 * (size_t)i + 1] = im;
        }
        // each group's samples come out in time order: merged into the order of the input sample, then of the channel, as a receiver
        // that works sample by sample would see them
        outs.clear();
        for (auto& g : groups) {
            const auto mid = (std::ptrdiff_t)outs.size();
            mixGroup(g, n);
            if (mid) std::inplace_merge(outs.begin(), outs.begin() + mid, outs.end(), [](const Out& a, const Out& b) { return a.at != b.at ? a.at < b.at : a.chan < b.chan; });
        }
        const int64_t base = nIn;
        const size_t no = outs.size();
        size_t o = 0;
        // a change still to be published (set before this chunk) goes out with the first sample
        int at = dirty ? 0 : (no ? outs[0].at : n - 1);
        for (;;) {
            for (; o < no && outs[o].at == at; o++) sampleOut(chans[outs[o].chan], outs[o].re, outs[o].im);
            nIn = base + at + 1;
            if (tNow() >= nextReport) report();
            else if (dirty) {
                std::lock_guard<std::mutex> lk(mu);
                publish();
                dirty = false;
            }
            if (o >= no) break;
            at = outs[o].at;
        }
        nIn = base + n;
        if (at < n - 1 && tNow() >= nextReport) report();
    }
};

WmbusLiveReceiver::WmbusLiveReceiver() : p_(std::make_unique<Impl>()) {}
WmbusLiveReceiver::~WmbusLiveReceiver() = default;

void WmbusLiveReceiver::configure(double inputRateHz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->rateSet = inputRateHz;
    p_->resetReq = true;
}
void WmbusLiveReceiver::setSignalOffset(double) {}
void WmbusLiveReceiver::setCenterHz(double hz) { if (hz != p_->centreReq.exchange(hz)) p_->resetReq = true; }
bool WmbusLiveReceiver::ready() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->rateSet >= wmbusTuning().minSampleRate - 1;
}
void WmbusLiveReceiver::reset() { p_->resetReq = true; }
void WmbusLiveReceiver::clearResults() { p_->clearReq = true; }
void WmbusLiveReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }

bool WmbusLiveReceiver::telemetry(WmbusTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    std::string mfr; { std::lock_guard<std::mutex> ml(p_->mfrMu); mfr = p_->mfrFilter; }
    if (const uint32_t m = p_->phyMask.load(std::memory_order_relaxed); m || !mfr.empty()) {   // a view onto some modes or one manufacturer: their meters and frames only
        std::vector<WmbusDevice> dk; std::vector<WmbusFrameLog> lk;
        uint64_t ok = 0, enc = 0;
        for (const auto& d : out.devices) if ((!m || ((m >> d.phy) & 1u)) && (mfr.empty() || d.mfr == mfr)) { dk.push_back(d); ok += d.count; }
        for (const auto& l : out.log) if ((!m || ((m >> l.phy) & 1u)) && (mfr.empty() || l.mfr == mfr)) { lk.push_back(l); if (l.crcOk && l.encrypted) enc++; }
        out.devices.swap(dk); out.log.swap(lk);
        out.blocksOk = ok; out.encryptedFrames = enc;
        out.dataValid = out.dataValid && !out.devices.empty();
        if (out.state == 2 && out.devices.empty()) out.state = 1;
    }
    return true;
}

void WmbusLiveReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false)) {
        std::lock_guard<std::mutex> lk(m.mu);
        m.resetState();
        m.publish();
    }
    if (m.clearReq.exchange(false)) {
        std::lock_guard<std::mutex> lk(m.mu);
        m.devs.clear(); m.flog.clear(); m.okN = m.badN = m.encN = m.syncN = m.falseN = 0;
        for (auto& c : m.chans) c.frames = c.bad = 0;
        m.dirty = true;
    }
    if (n == 0 || m.rate < wmbusTuning().minSampleRate - 1 || m.chans.empty()) return;
    for (size_t i = 0; i < n;) {
        // up to the sample at which the next meter report is due
        const double due = std::ceil(m.nextReport * m.rate) - (double)m.nIn;
        int len = (int)std::min<size_t>(kChunk, n - i);
        if (due < len) {
            len = std::max(1, (int)due);
            while (len > 1 && (double)(m.nIn + len - 1) / m.rate >= m.nextReport) len--;
            while ((size_t)len < n - i && len < kChunk && (double)(m.nIn + len) / m.rate < m.nextReport) len++;
        }
        m.chunk(x + i, len);
        i += (size_t)len;
    }
}

void WmbusLiveReceiver::setPhyMask(uint32_t m) { p_->phyMask.store(m, std::memory_order_relaxed); }
void WmbusLiveReceiver::setMfrFilter(const std::string& code) { std::lock_guard<std::mutex> lk(p_->mfrMu); p_->mfrFilter = code; }

ModeTuning wmbusTuning() {
    ModeTuning t;
    t.stdMode = 88; t.id = "wmbus"; t.name = "Wireless M-Bus (meters)";
    t.minMhz = 150; t.maxMhz = 880; t.defMhz = 868.625;
    t.sampleRate = 2e6;
    t.basebandHz = 0;
    t.bandwidthMhz = 1.6;
    t.minSampleRate = 1e6;
    t.tuneOffsetHz = 0;
    return t;
}

} // namespace dect2
