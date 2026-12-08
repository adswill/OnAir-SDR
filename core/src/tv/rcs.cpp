// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-RCS forward link signalling. The syntax follows ETSI EN 301 790 V1.5.1 clause 8.5 and, for the DVB-S2X form of the forward link descriptor,
// the linkage type 0x82 and the RCS2 table ids, EN 301 545-2 V1.3.1 clause 6.4.
// The RCS2 forms of SCT, FCT2, BCT and TBTP2 are counted, not parsed. A composition table is read only when its loops fill the section exactly.
#include "dect2/tv/rcs.h"
#include "dect2/dvbs/dvbs_ip.h"
#include <algorithm>
#include <cstdio>

namespace dect2 {

namespace {

constexpr size_t kMaxEntries = 512;          // per list of the view
constexpr size_t kMaxTerminals = 1u << 17;
constexpr uint64_t kPcrWrap = (uint64_t(1) << 33) * 300;
constexpr double kPcrHz = 27e6;

// big-endian reader that remembers whether it ran off the end
struct Reader {
    const uint8_t* p;
    size_t n, at = 0;
    bool ok = true;
    Reader(const uint8_t* d, size_t len) : p(d), n(len) {}
    size_t left() const { return n - at; }
    uint64_t get(size_t bytes) {
        if (bytes > left()) { ok = false; at = n; return 0; }
        uint64_t v = 0;
        for (size_t i = 0; i < bytes; i++) v = v << 8 | p[at++];
        return v;
    }
    void skip(size_t bytes) { if (bytes > left()) { ok = false; at = n; } else at += bytes; }
    Reader sub(size_t bytes) {
        if (bytes > left()) { ok = false; bytes = left(); }
        Reader r(p + at, bytes);
        at += bytes;
        return r;
    }
};

int32_t signed24(uint64_t v) { return (int32_t)(v & 0x7FFFFF) - (int32_t)(v & 0x800000); }
// a PCR-coded count of 24 or 32 bits: the low 9 bits are the extension, the rest the base
double pcrCount(uint64_t v) { return (double)((v >> 9) * 300 + (v & 0x1FF)) / kPcrHz; }
double orbit(uint64_t bcd, bool east) {
    const double d = (double)((bcd >> 12 & 15) * 1000 + (bcd >> 8 & 15) * 100 + (bcd >> 4 & 15) * 10 + (bcd & 15)) / 10.0;
    return east ? d : -d;
}

template <class T, class Same> void upsert(std::vector<T>& v, const T& item, Same same) {
    for (auto& x : v) if (same(x, item)) { x = item; return; }
    if (v.size() < kMaxEntries) v.push_back(item);
}

template <class F> void descriptors(Reader r, F f) {
    while (r.left() >= 2) {
        const int tag = (int)r.get(1);
        const size_t len = (size_t)r.get(1);
        if (len > r.left()) return;
        f(tag, r.sub(len));
    }
}

bool forwardLink(Reader d, RcsForwardLink& f) {
    f.satelliteId = (int)d.get(1);
    f.beamId = (int)d.get(2);
    f.nccId = (int)d.get(1);
    const int use = (int)d.get(1);
    f.usage = use >> 5;
    f.localLinkId = use & 31;
    f.frequencyHz = (double)d.get(4) * 100.0;
    const uint64_t pos = d.get(2);
    const int b = (int)d.get(1);
    f.orbitalDeg = orbit(pos, b & 0x80);
    f.polarization = b >> 5 & 3;
    f.standard = b >> 3 & 3;
    f.symbolRate = (double)d.get(3) * 100.0;
    if (f.standard == 1 || f.standard == 2) {
        static const double rollOff[4] = {0, 0.20, 0.25, 0.35};
        f.rollOff = rollOff[b & 3];
        f.isi = (int)d.get(1);
    } else if (f.standard == 3) {
        static const double rollOff[8] = {0.35, 0.25, 0.20, 0, 0.15, 0.10, 0.05, 0};
        f.s2xMode = b & 7;
        f.isi = (int)d.get(1);
        f.rollOff = rollOff[d.get(1) & 7];
    }
    return d.ok;
}

bool returnLink(Reader d, RcsReturnLink& l) {
    l.satelliteId = (int)d.get(1);
    l.beamId = (int)d.get(2);
    l.gatewayId = (int)d.get(1);
    d.skip(1);
    const uint64_t pos = d.get(2);
    l.orbitalDeg = orbit(pos, d.get(1) & 1);
    l.superframeId = (int)d.get(1);
    l.txOffsetHz = (double)signed24(d.get(3)) * 100.0;
    return d.ok;
}

} // namespace

const char* rcsTableName(int id) {
    switch (id) {
        case 0x3E: return "Multiprotocol encapsulation";
        case 0x41: return "RCS Map Table";
        case 0xA0: return "Superframe Composition Table";
        case 0xA1: return "Frame Composition Table";
        case 0xA2: return "Timeslot Composition Table";
        case 0xA3: return "Satellite Position Table";
        case 0xA4: return "Correction Message Table";
        case 0xA5: return "Terminal Burst Time Plan";
        case 0xA6: return "PCR packet payload";
        case 0xAA: return "Transmission Mode Support";
        case 0xAB: return "Frame Composition Table 2";
        case 0xAC: return "Broadcast Configuration";
        case 0xAD: return "Terminal Burst Time Plan 2";
        case 0xAE: return "Transmission Mode Support 2";
        case 0xAF: return "Fragment Association Table";
        case 0xB0: return "Terminal Information Message";
        case 0xB1: return "Link layer FEC parity";
        case 0xB2: return "Multicast Mapping Table 2";
        default: return id >= 0xC0 && id <= 0xFE ? "user defined" : "reserved";
    }
}

std::string rcsTableLabel(int id) {
    switch (id) {
        case 0x3E: return "MPE";
        case 0x41: return "RMT";
        case 0xA0: return "SCT";
        case 0xA1: return "FCT";
        case 0xA2: return "TCT";
        case 0xA3: return "SPT";
        case 0xA4: return "CMT";
        case 0xA5: return "TBTP";
        case 0xAA: return "TMST";
        case 0xAB: return "FCT2";
        case 0xAC: return "BCT";
        case 0xAD: return "TBTP2";
        case 0xAE: return "TMST2";
        case 0xAF: return "FAT";
        case 0xB0: return "TIM";
        case 0xB2: return "MMT2";
        default: break;
    }
    char b[16];
    snprintf(b, sizeof b, id >= 0xC0 && id <= 0xFE ? "user %02Xh" : "%02Xh", id & 255);
    return b;
}

const char* rcsDescriptorName(int tag) {
    static const char* const names[] = {
        "network layer info", "correction message", "logon initialize", "ACQ assign", "SYNC assign", "encrypted logon id", "echo value",
        "RCS content", "satellite forward link", "satellite return link", "table update", "contention control", "correction control",
        "forward interaction path", "return interaction path", "connection control", "mobility control", "correction message extension",
        "return transmission modes", "mesh logon initialize", "reserved", "implementation type", "link layer FEC identifier"};
    // names[] follows table 50 from tag 0xA0 on
    if (tag == 0x40) return "network name";
    if (tag == 0x4A) return "linkage";
    if (tag >= 0xA0 && tag <= 0xB6) return names[tag - 0xA0];
    return tag >= 0xE0 && tag <= 0xFE ? "user defined" : "reserved";
}

const char* rcsRateName(int code) {
    static const char* const r[16] = {"1/2", "2/3", "3/4", "5/6", "7/8", "1/3", "2/5", "4/5", "6/7", "1/4", "3/5", "8/9", "9/10", "reserved", "reserved", "uncoded"};
    return code >= 0 && code < 16 ? r[code] : "reserved";
}

const char* rcsModulationName(int m) {
    static const char* const plain[6] = {"not defined", "QPSK", "8PSK", "16APSK", "32APSK", "pi/2-BPSK"};
    if (m >= 0 && m < 6) return plain[m];
    if (m >= 16 && m < 24) return "pi/2-BPSK spread";
    if (m >= 24 && m < 32) return "QPSK spread";
    return "reserved";
}

const char* rcsPayloadName(int p) {
    static const char* const t[14] = {
        "reserved", "TRF, one ATM cell", "TRF, two ATM cells", "reserved", "TRF, four ATM cells", "TRF, MPEG-TS packets", "CSC", "ACQ", "SYNC",
        "DVB-S2 normal frame, pilots", "DVB-S2 normal frame, no pilots", "DVB-S2 short frame, pilots", "DVB-S2 short frame, no pilots",
        "DVB-S2 very short frame, pilots"};
    if (p >= 0 && p < 14) return t[p];
    return p >= 0x80 && p <= 0xFF ? "user defined" : "reserved";
}

// the flags of a broadcast TIM (network status, table 48)
std::vector<std::string> rcsTimFlags(int status) {
    static const char* const bit[8] = {"scheduler failure", "NCC receive failure", "return link failure", "link failure recovery",
                                       "CSC link failure recovery", nullptr, nullptr, "logon ID encryption"};
    std::vector<std::string> out;
    for (int i = 7; i >= 0; i--) if (status >= 0 && (status >> i & 1) && bit[i]) out.push_back(bit[i]);
    return out;
}

void RcsRx::packet(const uint8_t* p, double clockS) {
    if (p[0] != 0x47 || (p[1] & 0x80)) return;
    clock_ = clockS;
    const int pid = (p[1] & 0x1F) << 8 | p[2];
    const bool start = p[1] & 0x40, hasField = p[3] & 0x20, hasPayload = p[3] & 0x10;
    size_t at = 4;
    if (hasField) {
        const size_t len = p[4];
        if (pid == ncrPid_ && len >= 7 && len <= 183 && (p[5] & 0x10)) {
            const uint64_t base = (uint64_t)p[6] << 25 | (uint64_t)p[7] << 17 | (uint64_t)p[8] << 9 | (uint64_t)p[9] << 1 | p[10] >> 7;
            ncr(base * 300 + ((p[10] & 1) << 8 | p[11]));
        }
        at += 1 + len;
    }
    if (!hasPayload || (p[3] & 0xC0) || at >= 188) return;
    if (pid != 0 && !pmts_.count(pid) && !declared_.count(pid)) return;

    Asm& a = asm_[pid];
    auto drain = [&] {
        while (a.active && a.partial.size() >= 3) {
            if (a.partial[0] == 0xFF) { a.active = false; a.partial.clear(); break; }
            const size_t len = 3 + ((a.partial[1] & 0x0F) << 8 | a.partial[2]);
            if (a.partial.size() < len) break;
            const std::vector<uint8_t> s(a.partial.begin(), a.partial.begin() + (long)len);
            a.partial.erase(a.partial.begin(), a.partial.begin() + (long)len);
            section(pid, s.data(), (int)s.size());
        }
    };
    if (start) {
        const size_t pointer = p[at++];
        if (at + pointer > 188) { a.active = false; a.partial.clear(); return; }
        if (a.active) { a.partial.insert(a.partial.end(), p + at, p + at + pointer); drain(); }
        a.partial.assign(p + at + pointer, p + 188);
        a.active = true;
    } else if (a.active) {
        a.partial.insert(a.partial.end(), p + at, p + 188);
    }
    drain();
}

void RcsRx::section(int pid, const uint8_t* s, int len) {
    if (len < 12 || !(s[1] & 0x80)) return;
    const bool good = dvbsip::crc32Mpeg2(s, (size_t)len) == 0;
    const bool current = s[5] & 1;
    const int id = s[0], body = len - 4;
    if (pid == 0) { if (good && current && id == 0x00) pat(s, body); return; }
    if (good && current && id == 0x02 && pmts_.count(pid)) pmt(s, body);
    const auto d = declared_.find(pid);
    if (d == declared_.end() || id == 0x02) return;

    RcsTableTally& t = view_.tables[id];
    t.pid = pid;
    if (!good) { t.crcBad++; return; }
    if (t.sections == 0) t.firstS = clock_;
    t.lastS = clock_;
    t.sections++;
    t.bytes += (uint64_t)len;
    if (!current) return;
    switch (id) {
        case 0x41: rmt(s, body); break;
        case 0xA0: sct(s, body); break;
        case 0xA1: fct(s, body); break;
        case 0xA2: tct(s, body); break;
        case 0xA4: cmt(s, body); break;
        case 0xA5: tbtp(s, body); break;
        case 0xB0: tim(s, body); break;
        default: break;
    }
}

void RcsRx::pat(const uint8_t* b, int n) {
    for (int i = 8; i + 4 <= n; i += 4) {
        const int program = b[i] << 8 | b[i + 1], pid = (b[i + 2] & 0x1F) << 8 | b[i + 3];
        if (program != 0 && pmts_.size() < kMaxEntries) pmts_.insert(pid);
    }
}

void RcsRx::pmt(const uint8_t* b, int n) {
    Reader r(b, (size_t)n);
    r.skip(8);
    const int pcrPid = (int)(r.get(2) & 0x1FFF);
    r.skip((size_t)(r.get(2) & 0x0FFF));
    bool rcsHere = false;
    while (r.ok && r.left() >= 5) {
        r.skip(1);
        const int pid = (int)(r.get(2) & 0x1FFF);
        descriptors(r.sub((size_t)(r.get(2) & 0x0FFF)), [&](int tag, Reader d) {
            if (tag != 0xA7) return;
            std::vector<int> ids;
            while (d.left()) {
                const int id = (int)d.get(1);
                if (id != 0x41 && (id < 0xA0 || id > 0xFE)) return;   // somebody else's use of this private tag
                ids.push_back(id);
            }
            if (ids.empty() || pid == 0) return;
            declared_[pid] = ids;
            rcsHere = true;
        });
    }
    if (rcsHere && pcrPid != 0x1FFF && pcrPid != ncrPid_) {
        ncrPid_ = pcrPid;
        ncrHave_ = false;
        ncrPackets_ = 0;
    }
}

void RcsRx::rmt(const uint8_t* b, int n) {
    Reader r(b, (size_t)n);
    r.skip(3);
    view_.networkId = (int)r.get(2);
    r.skip(3);
    descriptors(r.sub((size_t)(r.get(2) & 0x0FFF)), [&](int tag, Reader d) {
        if (tag == 0x40) {
            std::string name;
            while (d.left()) { const int c = (int)d.get(1); if (c >= 0x20 && c < 0x7F) name += (char)c; }
            view_.networkName = name;
        } else if (tag == 0x4A) {
            RcsLinkage l;
            d.skip(4);
            l.serviceId = (int)d.get(2);
            l.linkageType = (int)d.get(1);
            if (!d.ok) return;
            if (l.linkageType == 0x81 || l.linkageType == 0x82) {
                l.interactiveNetworkId = (int)d.get(2);
                const int count = (int)d.get(1) + 1;
                for (int i = 0; i < count && d.left() >= 4; i++) {
                    const int base = (int)d.get(2), mask = (int)d.get(2);
                    l.populations.emplace_back(base, mask);
                }
            }
            upsert(view_.linkages, l, [](const RcsLinkage& x, const RcsLinkage& y) {
                return x.linkageType == y.linkageType && x.serviceId == y.serviceId && x.interactiveNetworkId == y.interactiveNetworkId;
            });
        }
    });
    Reader loop = r.sub((size_t)(r.get(2) & 0x0FFF));
    while (loop.ok && loop.left() >= 6) {
        loop.skip(4);
        descriptors(loop.sub((size_t)(loop.get(2) & 0x0FFF)), [&](int tag, Reader d) {
            if (tag == 0xA8) {
                RcsForwardLink f;
                if (forwardLink(d, f))
                    upsert(view_.forward, f, [](const RcsForwardLink& x, const RcsForwardLink& y) {
                        return x.satelliteId == y.satelliteId && x.beamId == y.beamId && x.nccId == y.nccId && x.localLinkId == y.localLinkId && x.frequencyHz == y.frequencyHz;
                    });
            } else if (tag == 0xA9) {
                RcsReturnLink l;
                if (returnLink(d, l))
                    upsert(view_.returns, l, [](const RcsReturnLink& x, const RcsReturnLink& y) {
                        return x.satelliteId == y.satelliteId && x.beamId == y.beamId && x.gatewayId == y.gatewayId && x.superframeId == y.superframeId;
                    });
            }
        });
    }
}

void RcsRx::sct(const uint8_t* b, int n) {
    Reader r(b, (size_t)n);
    r.skip(8);
    const int count = (int)r.get(1) + 1;
    std::vector<RcsSuperframe> found;
    for (int i = 0; i < count && r.ok; i++) {
        RcsSuperframe s;
        s.id = (int)r.get(1);
        r.skip(1 + 6);                     // polarization, start time
        s.durationS = pcrCount(r.get(4));
        s.centreHz = (double)r.get(4) * 100.0;
        s.counter = (int)r.get(2);
        const int frames = (int)(r.get(1) & 31) + 1;
        for (int j = 0; j < frames && r.ok; j++) {
            RcsSuperframe::Frame f;
            f.type = (int)r.get(1);
            f.startS = pcrCount(r.get(4));
            f.offsetHz = (double)signed24(r.get(3)) * 100.0;
            s.frames.push_back(f);
        }
        found.push_back(std::move(s));
    }
    if (!r.ok || r.left()) return;
    for (const auto& s : found) upsert(view_.superframes, s, [](const RcsSuperframe& x, const RcsSuperframe& y) { return x.id == y.id; });
}

void RcsRx::fct(const uint8_t* b, int n) {
    Reader r(b, (size_t)n);
    r.skip(8);
    const int count = (int)r.get(1) + 1;
    std::vector<RcsFrameType> found;
    for (int i = 0; i < count && r.ok; i++) {
        RcsFrameType f;
        f.id = (int)r.get(1);
        f.durationS = pcrCount(r.get(4));
        f.timeslots = (int)(r.get(2) & 0x7FF);
        r.skip(2);                         // first timeslot number of this section
        const int groups = (int)r.get(1) + 1;
        for (int j = 0; j < groups && r.ok; j++) {
            RcsFrameType::Group g;
            g.offsetHz = (double)signed24(r.get(3)) * 100.0;
            g.startS = pcrCount(r.get(4));
            g.timeslotType = (int)r.get(1);
            g.count = (int)r.get(1) + 1;
            f.groups.push_back(g);
        }
        found.push_back(std::move(f));
    }
    if (!r.ok || r.left()) return;
    for (const auto& f : found) upsert(view_.frameTypes, f, [](const RcsFrameType& x, const RcsFrameType& y) { return x.id == y.id; });
}

void RcsRx::tct(const uint8_t* b, int n) {
    Reader r(b, (size_t)n);
    r.skip(8);
    const int count = (int)r.get(1) + 1;
    std::vector<RcsTimeslot> found;
    for (int i = 0; i < count && r.ok; i++) {
        RcsTimeslot t;
        t.id = (int)r.get(1);
        t.symbolRate = (double)r.get(3);
        t.durationS = pcrCount(r.get(3));
        r.skip(2);                         // burst start offset
        const int code = (int)r.get(1);
        t.turbo = code & 0x80;
        t.codeRate = code & 15;
        t.modulation = (int)(r.get(1) >> 3);
        t.payload = (int)r.get(1);
        r.skip(1);                         // route, ACM and mobility flags, SAC length
        const bool newPermutation = r.get(1) & 1;
        if (t.turbo && newPermutation) r.skip(7);
        t.preambleSymbols = (int)r.get(1);
        r.skip((size_t)(t.preambleSymbols + 3) / 4);
        found.push_back(t);
    }
    if (!r.ok || r.left()) return;
    for (const auto& t : found) upsert(view_.timeslots, t, [](const RcsTimeslot& x, const RcsTimeslot& y) { return x.id == y.id; });
}

void RcsRx::tbtp(const uint8_t* b, int n) {
    Reader r(b, (size_t)n);
    r.skip(8);
    const int group = (int)r.get(1);
    r.skip(2);                             // superframe count
    const int frames = (int)(r.get(1) & 31) + 1;
    for (int i = 0; i < frames && r.ok; i++) {
        r.skip(1);                         // frame number
        const int entries = (int)(r.get(2) & 0x7FF) + 1;
        for (int j = 0; j < entries && r.ok; j++) {
            const int logon = (int)r.get(2);
            const uint64_t w = r.get(2);
            if (w & 0x8000) r.skip(1);     // channel id
            r.skip(1);                     // assignment count
            if (!r.ok) break;
            view_.tbtpAssignments++;
            if (tbtpLogons_.size() < kMaxTerminals) tbtpLogons_.insert(group << 16 | logon);
        }
    }
}

void RcsRx::cmt(const uint8_t* b, int n) {
    Reader r(b, (size_t)n);
    r.skip(8);
    const int entries = (int)r.get(1) + 1;
    for (int i = 0; i < entries && r.ok; i++) {
        const int group = (int)r.get(1), logon = (int)r.get(2), flags = (int)r.get(1);
        if (flags & 0x80) r.skip(1);       // burst time
        if (flags & 0x40) r.skip(1);       // power or Es/N0
        if (flags & 0x20) r.skip(2);       // frequency
        if (!r.ok) break;
        view_.cmtEntries++;
        if (cmtLogons_.size() < kMaxTerminals) cmtLogons_.insert(group << 16 | logon);
    }
}

// The destination address is split over the DSM-CC private section header. Unicast messages are only counted.
void RcsRx::tim(const uint8_t* s, int len) {
    if (len < 12) return;
    uint64_t mac = 0;
    for (int i : {11, 10, 9, 8, 4, 3}) mac = mac << 8 | s[i];
    if (mac != 0xFFFFFFFFFFFFull) {
        view_.timUnicast++;
        if (timMacs_.size() < kMaxTerminals) timMacs_.insert(mac);
        return;
    }
    if (len < 14 || (s[5] & 0x3C)) return;                      // too short, or scrambled
    view_.timStatus = s[12];
    int left = s[13] + 1;
    descriptors(Reader(s + 14, (size_t)len - 14), [&](int tag, Reader) {
        if (left-- <= 0) return;
        if (std::find(view_.timDescriptors.begin(), view_.timDescriptors.end(), tag) == view_.timDescriptors.end()) view_.timDescriptors.push_back(tag);
    });
}

// Network Clock Reference: its rate against the stream clock gives the error in ppm. A jump restarts the measurement.
void RcsRx::ncr(uint64_t ticks) {
    if (ncrHave_) {
        const double step = (double)((ticks + kPcrWrap - ncrLastT_ % kPcrWrap) % kPcrWrap) / kPcrHz;
        if (step > 10.0) { ncrHave_ = false; ncrPackets_ = 0; }
    }
    if (!ncrHave_) { ncrHave_ = true; ncrFirstT_ = ticks; ncrFirstS_ = clock_; }
    ncrLastT_ = ticks;
    ncrLastS_ = clock_;
    ncrPackets_++;
}

RcsView RcsRx::view() const {
    RcsView v = view_;
    v.active = active();
    for (const auto& d : declared_)
        for (int id : d.second) {
            const auto t = v.tables.find(id);
            if (t == v.tables.end() || t->second.sections == 0) v.declaredMissing.emplace_back(d.first, id);
        }
    v.haveNcr = ncrPackets_ > 0;
    if (v.haveNcr) {
        v.ncr.pid = ncrPid_;
        v.ncr.packets = ncrPackets_;
        v.ncr.latest = ncrLastT_;
        const double counted = (double)((ncrLastT_ + kPcrWrap - ncrFirstT_) % kPcrWrap) / kPcrHz;
        if (ncrPackets_ > 1) v.ncr.intervalS = counted / (double)(ncrPackets_ - 1);
        const double span = ncrLastS_ - ncrFirstS_;
        if (span >= 1.0) { v.ncr.havePpm = true; v.ncr.ppm = (counted / span - 1.0) * 1e6; }
    }
    v.tbtpLogons = tbtpLogons_.size();
    v.cmtLogons = cmtLogons_.size();
    v.timMacs = timMacs_.size();
    return v;
}

namespace {

// big-endian writer for the test tables
struct Writer {
    std::vector<uint8_t> v;
    Writer& put(uint64_t x, int bytes) { for (int i = bytes - 1; i >= 0; i--) v.push_back((uint8_t)(x >> (8 * i))); return *this; }
    Writer& add(const std::vector<uint8_t>& d) { v.insert(v.end(), d.begin(), d.end()); return *this; }
};

std::vector<uint8_t> descriptor(int tag, const Writer& body) {
    Writer w;
    w.put((uint64_t)tag, 1).put(body.v.size(), 1).add(body.v);
    return w.v;
}

// table id, length, the bytes after the length field, CRC
std::vector<uint8_t> closeSection(int tableId, int flags, const Writer& after) {
    Writer w;
    w.put((uint64_t)tableId, 1).put((uint64_t)flags << 12 | (after.v.size() + 4), 2).add(after.v);
    w.put(dvbsip::crc32Mpeg2(w.v.data(), w.v.size()), 4);
    return w.v;
}

std::vector<uint8_t> siSection(int tableId, int extension, const Writer& body) {
    Writer w;
    w.put((uint64_t)extension, 2).put(0xC1, 1).put(0, 2).add(body.v);
    return closeSection(tableId, 0xB, w);
}

uint64_t pcr32(double seconds) {
    const uint64_t ticks = (uint64_t)(seconds * kPcrHz + 0.5);
    return (ticks / 300) << 9 | ticks % 300;
}

} // namespace

RcsTestNetwork buildRcsTestNetwork() {
    constexpr int kPmt = 0x100, kRmt = 0x20, kComposition = 0x22, kTim = 0x28, kTbtp = 0x29, kNetwork = 0x6E;
    RcsTestNetwork net;
    auto add = [&](int pid, std::vector<uint8_t> s) { net.pids.push_back(pid); net.sections.push_back(std::move(s)); };

    Writer pat;
    pat.put(1, 2).put(0xE000 | kPmt, 2);
    add(0, siSection(0x00, 1, pat));

    Writer pmt;
    pmt.put(0xE000 | (uint64_t)net.ncrPid, 2).put(0xF000, 2);
    auto stream = [&](int pid, std::initializer_list<int> tables) {
        Writer ids;
        for (int t : tables) ids.put((uint64_t)t, 1);
        const auto d = descriptor(0xA7, ids);
        pmt.put(0x05, 1).put(0xE000 | (uint64_t)pid, 2).put(0xF000 | d.size(), 2).add(d);
    };
    stream(kRmt, {0x41});
    stream(kComposition, {0xA0, 0xA1, 0xA2});
    stream(kTim, {0xB0});
    stream(kTbtp, {0xA5});                 // declared, never sent
    add(kPmt, siSection(0x02, 1, pmt));

    Writer name;
    for (char c : std::string("TEST NET")) name.put((uint8_t)c, 1);
    Writer linkage;
    linkage.put(1, 2).put(1, 2).put(1, 2).put(0x81, 1).put(kNetwork, 2).put(0, 1).put(0, 2).put(0xFFFF, 2);
    Writer forward;
    forward.put(0x22, 1).put(1511, 2).put(10, 1).put(0, 1).put(117000000, 4).put(0x0192, 2);
    forward.put(0x80 | 2 << 3 | 0x4 | 1, 1).put(20000, 3).put(0, 1);   // east, H, S2 ACM, default scrambling, roll-off 0.20, ISI 0
    Writer back;
    back.put(0x22, 1).put(1511, 2).put(1, 1).put(0, 1).put(0x0192, 2).put(1, 1).put(3, 1).put((uint64_t)(0x1000000 - 10), 3);
    Writer networkLoop, linkLoop, ts, rmt;
    networkLoop.add(descriptor(0x40, name)).add(descriptor(0x4A, linkage));
    linkLoop.add(descriptor(0xA8, forward)).add(descriptor(0xA9, back));
    ts.put(1, 2).put(1, 2).put(0xF000 | linkLoop.v.size(), 2).add(linkLoop.v);
    rmt.put(0xF000 | networkLoop.v.size(), 2).add(networkLoop.v).put(0xF000 | ts.v.size(), 2).add(ts.v);
    add(kRmt, siSection(0x41, 1, rmt));

    Writer sct;
    sct.put(0, 1).put(3, 1).put(0, 1).put(0, 6).put(pcr32(0.5), 4).put(142500000, 4).put(0, 2);
    sct.put(0, 1).put(1, 1).put(0, 4).put(0, 3);
    add(kComposition, siSection(0xA0, kNetwork, sct));

    Writer fct;
    fct.put(0, 1).put(1, 1).put(pcr32(0.5), 4).put(24, 2).put(0, 2);
    fct.put(0, 1).put(0, 3).put(0, 4).put(5, 1).put(23, 1);
    add(kComposition, siSection(0xA1, kNetwork, fct));

    Writer tct;
    tct.put(0, 1).put(5, 1).put(256000, 3).put(pcr32(0.02), 3).put(0, 2);
    tct.put(0x80 | 1, 1).put(1 << 3, 1).put(5, 1).put(0, 1).put(0, 1).put(8, 1).put(0x1B1B, 2);   // turbo 2/3, QPSK, TS packets, 8 preamble symbols
    add(kComposition, siSection(0xA2, kNetwork, tct));

    Writer tim;
    tim.put(0xFFFF, 2).put(0xC1, 1).put(0, 2).put(0xFFFFFFFF, 4);
    Writer control;
    control.put(0, 4);
    tim.put(0, 1).put(0, 1).add(descriptor(0xAC, control));
    add(kTim, closeSection(0xB0, 0xB, tim));
    return net;
}

} // namespace dect2
