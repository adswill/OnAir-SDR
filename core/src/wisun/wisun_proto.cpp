// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The parts of wisun_proto.h that are not parsing: the channel plan tables, the MPDU builder and the
// address texts (shared with the 2.4 GHz 802.15.4 mode). Parsing is in wisun_proto_rs.cpp.
#include "dect2/wisun/wisun_proto.h"
#include "dect2/common/endian.h"
#include "dect2/zigbee/zigbee_proto.h"
#include <cmath>

namespace dect2 {
namespace wisun {

void addFcs(std::vector<uint8_t>& psdu, bool fcs2) {
    if (fcs2) endian::putLe16(psdu, crc16(psdu.data(), psdu.size()));
    else endian::putLe32(psdu, crc32(psdu.data(), psdu.size()));
}

const std::vector<BandPlan>& bandPlans() {
    static const std::vector<BandPlan> t = {
        {"ANZ", "Australia / New Zealand", 0x08, 915, 928, 0, 0},
        {"NA", "North America", 0x01, 902, 928, 0, 0},
        {"MX", "Mexico", 0x06, 902, 928, 0, 0},
        {"BZ", "Brazil", 0x07, 902, 928, 907.5, 915},
        {"JP", "Japan", 0x02, 920, 928, 0, 0},
        {"KR", "Korea", 0x09, 917, 923.5, 0, 0},
        {"PH", "Philippines", 0x0A, 915, 918, 0, 0},
        {"MY", "Malaysia", 0x0B, 919, 923, 0, 0},
        {"HK", "Hong Kong", 0x0C, 920, 925, 0, 0},
        {"SG", "Singapore (920 MHz)", 0x0D, 920, 925, 0, 0},
        {"SG866", "Singapore (866 MHz)", 0x10, 866, 869, 0, 0},
        {"TH", "Thailand", 0x0E, 920, 925, 0, 0},
        {"VN", "Vietnam", 0x0F, 920, 925, 0, 0},
        {"EU863", "Europe (863 MHz)", 0x03, 863, 870, 0, 0},
        {"EU870", "Europe (870 MHz)", 0x03, 870, 876, 0, 0},
        {"IN", "India", 0x05, 865, 867, 0, 0},
        {"CN470", "China (470 MHz)", 0x04, 470, 510, 0, 0},
        {"CN779", "China (779 MHz)", 0x04, 779, 787, 0, 0},
        {"CN920", "China (920 MHz)", 0x04, 920.5, 924.5, 0, 0},
        {"WW", "Worldwide 2.4 GHz", 0x00, 2400, 2483.5, 0, 0},
    };
    return t;
}

const BandPlan* bandPlan(const std::string& id) {
    for (const BandPlan& b : bandPlans())
        if (id == b.id) return &b;
    return nullptr;
}

const BandPlan& bandPlanFor(double mhz) {
    static const struct { double lo, hi; const char* id; } ranges[] = {
        {900, 914.5, "NA"}, {862, 870, "EU863"}, {870, 877, "EU870"}, {469, 511, "CN470"}, {778, 788, "CN779"}, {2399, 2485, "WW"},
    };
    for (const auto& r : ranges)
        if (mhz >= r.lo && mhz < r.hi) return *bandPlan(r.id);
    return bandPlans().front();
}

const std::vector<ChannelPlan>& channelPlans() {
    // PHY rates of the operating classes
    static const PhyRate no{0, 0}, r50w{50000, 1.0}, r50{50000, 0.5}, r100{100000, 0.5}, r150{150000, 0.5}, r200{200000, 0.5}, r300{300000, 0.5};
    static const std::vector<ChannelPlan> t = {
        {"ANZ", 1, 915.2, 200, 64, {r50w, no}}, {"ANZ", 2, 915.4, 400, 32, {r100, r150}},
        {"NA", 1, 902.2, 200, 129, {r50w, no}}, {"NA", 2, 902.4, 400, 64, {r100, r150}}, {"NA", 3, 902.6, 600, 42, {r200, r300}},
        {"MX", 1, 902.2, 200, 129, {r50w, no}}, {"MX", 2, 902.4, 400, 64, {r100, r150}},
        {"BZ", 1, 902.2, 200, 129, {r50w, no}}, {"BZ", 2, 902.4, 400, 64, {r100, r150}}, {"BZ", 3, 902.6, 600, 42, {r200, r300}},
        {"JP", 1, 920.6, 200, 38, {r50w, no}}, {"JP", 2, 920.9, 400, 18, {r100, r150}}, {"JP", 3, 920.8, 600, 12, {r200, r300}},
        {"KR", 1, 917.1, 200, 32, {r50w, no}}, {"KR", 2, 917.3, 400, 16, {r100, r150}},
        {"PH", 1, 915.2, 200, 14, {r50w, no}}, {"PH", 2, 915.4, 400, 7, {r100, r150}},
        {"MY", 1, 919.2, 200, 19, {r50w, no}}, {"MY", 2, 919.4, 400, 10, {r100, r150}},
        {"HK", 1, 920.2, 200, 24, {r50w, no}}, {"HK", 2, 920.4, 400, 12, {r100, r150}},
        {"SG", 1, 920.2, 200, 24, {r50w, no}}, {"SG", 2, 920.4, 400, 12, {r100, r150}},
        {"SG866", 1, 866.1, 100, 29, {r50, no}}, {"SG866", 2, 866.1, 200, 15, {r100, no}}, {"SG866", 3, 866.3, 400, 7, {r150, no}},
        {"TH", 1, 920.2, 200, 24, {r50w, no}}, {"TH", 2, 920.4, 400, 12, {r100, r150}},
        {"VN", 1, 920.2, 200, 24, {r50w, no}}, {"VN", 2, 920.4, 400, 12, {r100, r150}},
        {"EU863", 1, 863.1, 100, 69, {r50, no}}, {"EU863", 2, 863.1, 200, 35, {r100, no}},
        {"EU870", 1, 870.1, 100, 59, {r50, no}}, {"EU870", 2, 870.2, 200, 30, {r100, no}},
        {"IN", 1, 865.1, 100, 19, {r50, no}}, {"IN", 2, 865.1, 200, 10, {r100, no}},
        {"CN470", 1, 470.2, 200, 199, {r50w, no}},
        {"CN779", 1, 779.2, 200, 39, {r50w, no}}, {"CN779", 2, 779.4, 400, 19, {r100, r150}},
        {"CN920", 1, 920.625, 250, 16, {r50w, r100}},
        {"WW", 1, 2400.2, 200, 416, {r50w, no}}, {"WW", 2, 2400.4, 400, 207, {r100, r150}},
    };
    return t;
}

std::vector<ChannelPlan> plansOf(const std::string& region) {
    std::vector<ChannelPlan> v;
    for (const ChannelPlan& p : channelPlans())
        if (region == p.region) v.push_back(p);
    return v;
}

bool channelUsable(const ChannelPlan& p, int ch) {
    if (ch < 0 || ch >= p.channels) return false;
    const BandPlan* b = bandPlan(p.region);
    if (!b || b->gapHiMhz <= b->gapLoMhz) return true;
    // the whole channel has to be outside the gap; touching an edge is allowed (1 kHz of slack for rounding)
    const double c = channelMhz(p, ch), half = p.spacingKhz / 2000.0;
    return c + half <= b->gapLoMhz + 0.001 || c - half >= b->gapHiMhz - 0.001;
}

int channelOf(const ChannelPlan& p, double mhz) {
    const double step = p.spacingKhz / 1000.0;
    const int ch = (int)std::lround((mhz - p.ch0Mhz) / step);
    if (!channelUsable(p, ch) || std::fabs(mhz - channelMhz(p, ch)) > step / 2 + 1e-9) return -1;
    return ch;
}

const char* frameTypeName(int t) { return zigbee::frameTypeName(t); }
std::string euiText(uint64_t eui) { return zigbee::addrText(eui); }

std::string srcText(const Frame& f) {
    if (f.srcMode == 3) return euiText(f.srcExt);
    if (f.srcMode == 2) return zigbee::shortText(f.srcShort);
    return "-";
}

std::string dstText(const Frame& f) {
    if (f.destMode == 3) return euiText(f.destExt);
    if (f.destMode == 2) return f.destShort == 0xFFFF ? std::string("broadcast") : zigbee::shortText(f.destShort);
    return f.type == Data || f.type == Ack ? "broadcast" : "-";
}

// ---- MPDU builder ----
namespace {

using Bytes = std::vector<uint8_t>;

void put24(Bytes& v, uint32_t x) { endian::putLe16(v, x); v.push_back((uint8_t)(x >> 16)); }
void append(Bytes& v, const Bytes& x) { v.insert(v.end(), x.begin(), x.end()); }

// Wi-SUN header IE: element id 0x2A, the first content octet is the sub-id
void headerIe(Bytes& m, uint8_t sub, const Bytes& body) {
    endian::putLe16(m, (uint32_t)((body.size() + 1) & 0x7F) | 0x2Au << 7);
    m.push_back(sub);
    append(m, body);
}
void payloadIe(Bytes& m, unsigned group, const Bytes& body) {
    endian::putLe16(m, (uint32_t)(body.size() & 0x7FF) | group << 11 | 0x8000u);
    append(m, body);
}
void shortIe(Bytes& m, unsigned sub, const Bytes& body) {
    endian::putLe16(m, (uint32_t)(body.size() & 0xFF) | sub << 8);
    append(m, body);
}
void longIe(Bytes& m, unsigned sub, const Bytes& body) {
    endian::putLe16(m, (uint32_t)(body.size() & 0x7FF) | sub << 11 | 0x8000u);
    append(m, body);
}

// dwell interval, clock drift, timing accuracy and the channel information of a US-IE or BS-IE
void scheduleBody(Bytes& v, const Schedule& s) {
    v.push_back((uint8_t)s.dwellMs);
    v.push_back((uint8_t)s.clockDrift);
    v.push_back((uint8_t)s.timingAccuracy);
    v.push_back((uint8_t)((s.chPlan & 7) | (s.chFunction & 7) << 3));
    if (s.chPlan == 0) {
        v.push_back((uint8_t)s.regDomain);
        v.push_back((uint8_t)s.opClass);
    } else if (s.chPlan == 1) {
        put24(v, (uint32_t)std::llround(s.ch0Mhz * 1000));
        v.push_back((uint8_t)s.spacingCode);
        endian::putLe16(v, (uint32_t)s.numChannels);
    } else if (s.chPlan == 2) {
        v.push_back((uint8_t)s.regDomain);
        v.push_back((uint8_t)s.chPlanId);
    }
    if (s.chFunction == 0) endian::putLe16(v, (uint32_t)s.fixedChannel);
}

// the nested IEs of the Wi-SUN payload IE
Bytes wisunIes(const Build& b) {
    Bytes w;
    if (b.us.present) {
        Bytes v;
        scheduleBody(v, b.us);
        longIe(w, 1, v);
    }
    if (b.bs.present) {
        Bytes v;
        endian::putLe32(v, b.bs.bcastIntervalMs);
        endian::putLe16(v, (uint32_t)b.bs.bsi);
        scheduleBody(v, b.bs);
        longIe(w, 2, v);
    }
    if (b.panIe) {
        Bytes v;
        endian::putLe16(v, (uint32_t)b.panSize);
        endian::putLe16(v, (uint32_t)b.routingCost);
        v.push_back((uint8_t)((b.useParentBs ? 1 : 0) | 2 | (b.tpsVersion & 7) << 5));
        shortIe(w, 0x04, v);
    }
    if (!b.netName.empty()) shortIe(w, 0x05, Bytes(b.netName.begin(), b.netName.end()));
    if (b.panVersion >= 0) {
        Bytes v;
        endian::putLe16(v, (uint32_t)b.panVersion);
        shortIe(w, 0x06, v);
    }
    if (b.gtkHash) shortIe(w, 0x07, Bytes(32, 0x5A));
    if (!b.phyModes.empty()) {
        Bytes v(1, (uint8_t)b.phyModes.size());
        for (int m : b.phyModes) v.push_back((uint8_t)m);
        shortIe(w, 0x08, v);
    }
    return w;
}

} // namespace

std::vector<uint8_t> buildMpdu(const Build& b) {
    const bool hasDst = b.dst != 0, hasSrc = b.src != 0;
    const bool compress = hasDst || !b.srcPanPresent;
    unsigned fc = Data;
    if (b.secured) fc |= 1u << 3;
    if (b.ackReq) fc |= 1u << 5;
    if (compress) fc |= 1u << 6;
    if (b.seq < 0) fc |= 1u << 8;
    fc |= 1u << 9;                       // information elements present
    if (hasDst) fc |= 3u << 10;
    fc |= 2u << 12;                      // frame version
    if (hasSrc) fc |= 3u << 14;

    Bytes m;
    endian::putLe16(m, fc);
    if (b.seq >= 0) m.push_back((uint8_t)b.seq);
    if (!hasDst && hasSrc && b.srcPanPresent) endian::putLe16(m, b.pan);
    if (hasDst) endian::putLe64(m, b.dst);
    if (hasSrc) endian::putLe64(m, b.src);
    if (b.secured) {
        m.push_back(0x0E);               // ENC-MIC-64, key identifier mode 1
        endian::putLe32(m, b.frameCounter);
        m.push_back((uint8_t)b.keyIndex);
    }

    {
        Bytes v(1, (uint8_t)(b.utt & 0x0F));
        put24(v, b.ufsi);
        headerIe(m, 0x01, v);
    }
    if (b.bt) {
        Bytes v;
        endian::putLe16(v, (uint32_t)b.bsn);
        put24(v, b.bio);
        headerIe(m, 0x02, v);
    }
    if (b.rslDbm > -999) headerIe(m, 0x04, Bytes(1, (uint8_t)(b.rslDbm + 174)));
    if (b.ea) {
        Bytes v;
        endian::putLe64(v, b.ea);
        headerIe(m, 0x09, v);
    }
    if (b.lbc) {
        Bytes v;
        put24(v, b.lfnBcastMs);
        v.push_back(5);
        headerIe(m, 0x80, v);
    }

    // payload IEs; a secured frame carries none in the clear
    Bytes ies;
    bool mpx = false;
    if (!b.secured) {
        const Bytes w = wisunIes(b);
        if (!w.empty()) payloadIe(ies, 0x4, w);
        if (b.mpxId >= 0) {
            Bytes v(1, 0x00);            // transaction control: full frame
            endian::putLe16(v, (uint32_t)b.mpxId);
            if (b.kmpId >= 0) v.push_back((uint8_t)b.kmpId);
            append(v, b.payload);
            payloadIe(ies, 0x3, v);
            mpx = true;
        }
    }
    // header termination: 0x7E when payload IEs (or ciphertext) follow, 0x7F before a plain payload
    const unsigned term = !ies.empty() || b.secured ? 0x7E : 0x7F;
    endian::putLe16(m, term << 7);
    append(m, ies);
    if (b.secured || !mpx) append(m, b.payload);
    return m;
}

} // namespace wisun
} // namespace dect2
