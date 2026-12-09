// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola LRRP over IPv4/UDP (public reverse-engineered layout, UDP port 4001): a document id, a document length, then tokens.
// Numbers are "uintvar" (7 bits per byte, most significant group first, high bit = more follows) and "ufloatvar" (an integer part
// and a fraction, each a uintvar; the fraction is divided by 128 per byte it used).
#include "dect2/dmr/dmr_lrrp.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace {

constexpr uint32_t kTokRequestId = 0x22, kTokCircle2d = 0x51, kTokPoint2d = 0x66, kTokSpeed = 0x6C, kTokDirection = 0x56, kTokResult = 0x37, kTokInfoTime = 0x34;

struct Reader {
    const uint8_t* p;
    size_t pos, end;
    size_t left() const { return end - pos; }
    bool var(uint32_t& v, int* used = nullptr) {
        v = 0;
        for (int i = 0; i < 5; i++) {
            if (pos >= end) return false;
            const uint8_t b = p[pos++];
            v = (v << 7) | (b & 0x7F);
            if (!(b & 0x80)) { if (used) *used = i + 1; return true; }
        }
        return false;
    }
    bool ufloat(double& v) {
        uint32_t ip = 0, fr = 0;
        int used = 0;
        if (!var(ip) || !var(fr, &used)) return false;
        v = (double)ip + (double)fr / std::pow(128.0, used);
        return true;
    }
    bool u32(uint32_t& v) {
        if (left() < 4) return false;
        v = ((uint32_t)p[pos] << 24) | ((uint32_t)p[pos + 1] << 16) | ((uint32_t)p[pos + 2] << 8) | p[pos + 3];
        pos += 4;
        return true;
    }
};

bool readPoint(Reader& r, DmrLocation& o) {
    uint32_t la = 0, lo = 0;
    if (!r.u32(la) || !r.u32(lo)) return false;
    o.lat = (double)(int32_t)la * 90.0 / 2147483648.0;
    double lon = (double)lo * 360.0 / 4294967296.0;
    if (lon > 180.0) lon -= 360.0;
    o.lon = lon;
    o.hasFix = true;
    return true;
}

// The document at p[0..n): id, length, tokens. strict: every token known, tokens fill the document exactly.
bool parseDocument(const uint8_t* p, size_t n, bool strict, DmrLocation& o) {
    Reader r{p, 0, n};
    uint32_t id = 0, len = 0;
    if (!r.var(id) || !r.var(len)) return false;
    if (len > r.left()) {
        if (strict) return false;
    } else {
        r.end = r.pos + len;
    }
    bool gotResult = false;
    bool ok = true;
    while (r.pos < r.end) {
        uint32_t tok = 0;
        if (!r.var(tok)) { ok = false; break; }
        bool good = true;
        switch (tok) {
        case kTokRequestId: {
            uint32_t k = 0;
            good = r.var(k) && k <= r.left();
            if (good) r.pos += k;
            break;
        }
        case kTokCircle2d: {
            double rad = 0;
            good = readPoint(r, o) && r.ufloat(rad);
            if (good) { o.hasRadius = true; o.radiusM = rad; }
            break;
        }
        case kTokPoint2d: good = readPoint(r, o); break;
        case kTokSpeed: {
            double v = 0;
            good = r.ufloat(v);
            if (good) { o.hasSpeed = true; o.speedMs = v; }
            break;
        }
        case kTokDirection:
            good = r.left() >= 1;
            if (good) { o.hasHeading = true; o.headingDeg = 2.0 * r.p[r.pos++]; }
            break;
        case kTokResult: {
            uint32_t c = 0;
            good = r.var(c);
            if (good) { o.resultCode = (int)c; gotResult = true; }
            break;
        }
        case kTokInfoTime:
            good = r.left() >= 5;
            if (good) r.pos += 5;
            break;
        default: good = false; break;
        }
        if (!good) { ok = false; break; }
    }
    if (strict && !ok) return false;
    if (strict && r.pos != r.end) return false;
    return o.hasFix || gotResult;
}

void putVar(std::vector<uint8_t>& v, uint32_t x) {
    uint8_t t[5];
    int n = 0;
    do { t[n++] = (uint8_t)(x & 0x7F); x >>= 7; } while (x);
    while (n--) v.push_back((uint8_t)(t[n] | (n ? 0x80 : 0)));
}

void putUfloat(std::vector<uint8_t>& v, double x) {
    if (!(x > 0)) x = 0;
    const double ip = std::floor(x);
    putVar(v, (uint32_t)ip);
    putVar(v, (uint32_t)std::lround((x - ip) * 128.0) & 0x7F);
}

void put32(std::vector<uint8_t>& v, uint32_t x) {
    for (int s = 24; s >= 0; s -= 8) v.push_back((uint8_t)(x >> s));
}

uint16_t ipChecksum(const uint8_t* h, size_t n) {
    uint32_t sum = 0;
    for (size_t i = 0; i + 1 < n; i += 2) sum += ((uint32_t)h[i] << 8) | h[i + 1];
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    return (uint16_t)sum;
}

std::vector<uint8_t> wrap(const std::vector<uint8_t>& tokens) {
    std::vector<uint8_t> doc;
    putVar(doc, 0x0D);
    putVar(doc, (uint32_t)tokens.size());
    doc.insert(doc.end(), tokens.begin(), tokens.end());
    const size_t udpLen = 8 + doc.size(), total = 20 + udpLen;
    std::vector<uint8_t> pkt = {0x45, 0x00, (uint8_t)(total >> 8), (uint8_t)total, 0, 0, 0, 0, 64, 17, 0, 0, 10, 0, 0, 1, 10, 0, 0, 2};
    const uint16_t cs = (uint16_t)~ipChecksum(pkt.data(), 20);
    pkt[10] = (uint8_t)(cs >> 8);
    pkt[11] = (uint8_t)cs;
    pkt.insert(pkt.end(), {0x0F, 0xA1, 0x0F, 0xA1, (uint8_t)(udpLen >> 8), (uint8_t)udpLen, 0, 0});
    pkt.insert(pkt.end(), doc.begin(), doc.end());
    return pkt;
}

void putRequestId(std::vector<uint8_t>& t, uint16_t id) {
    putVar(t, kTokRequestId);
    putVar(t, 2);
    t.push_back((uint8_t)(id >> 8));
    t.push_back((uint8_t)id);
}

}  // namespace

bool dmrIpv4HeaderOk(const uint8_t* data, size_t size) {
    if (!data || size < 20 || (data[0] >> 4) != 4) return false;
    const size_t hl = (size_t)(data[0] & 0x0F) * 4;
    if (hl < 20 || hl > size) return false;
    return ipChecksum(data, hl) == 0xFFFF;
}

bool parseDmrLrrp(const uint8_t* data, size_t size, DmrLocation& out) {
    out = DmrLocation();
    if (!data || size < 28 || (data[0] >> 4) != 4) return false;
    const size_t hl = (size_t)(data[0] & 0x0F) * 4;
    if (hl < 20 || hl + 8 > size || data[9] != 17) return false;
    const size_t total = ((size_t)data[2] << 8) | data[3];
    if (total < hl + 8 || total > size) return false;
    const size_t udp = ((size_t)data[hl + 4] << 8) | data[hl + 5];
    if (udp < 8 || hl + udp > total) return false;
    return parseDocument(data + hl + 8, udp - 8, false, out);
}

bool parseDmrLrrpCompressed(const uint8_t* data, size_t size, DmrLocation& out) {
    out = DmrLocation();
    if (!data) return false;
    for (size_t off = 0; off + 4 <= size && off <= 8; off++) {
        if ((data[off] & 0x80) || (data[off + 1] & 0x80)) continue;
        if (off + 2 + data[off + 1] != size) continue;
        DmrLocation tmp;
        if (parseDocument(data + off, size - off, true, tmp)) { out = tmp; return true; }
    }
    return false;
}

std::vector<uint8_t> dmrLrrpEncode(double lat, double lon, double radiusM, bool hasSpeed, double speedMs, bool hasHeading, double headingDeg, uint16_t requestId) {
    lat = std::max(-90.0, std::min(90.0, lat));
    lon = std::fmod(lon + 180.0, 360.0);
    if (lon < 0) lon += 360.0;
    lon -= 180.0;
    const double la = std::min(std::round(lat * 2147483648.0 / 90.0), 2147483647.0);
    const uint64_t lo = (uint64_t)std::llround((lon < 0 ? lon + 360.0 : lon) * 4294967296.0 / 360.0);
    std::vector<uint8_t> t;
    putRequestId(t, requestId);
    putVar(t, kTokCircle2d);
    put32(t, (uint32_t)(int32_t)la);
    put32(t, (uint32_t)(lo & 0xFFFFFFFFu));
    putUfloat(t, radiusM);
    if (hasSpeed) { putVar(t, kTokSpeed); putUfloat(t, speedMs); }
    if (hasHeading) { putVar(t, kTokDirection); t.push_back((uint8_t)(std::lround(headingDeg / 2.0) & 0xFF)); }
    return wrap(t);
}

std::vector<uint8_t> dmrLrrpEncodeNoFix(uint16_t requestId) {
    std::vector<uint8_t> t;
    putRequestId(t, requestId);
    putVar(t, kTokResult);
    putVar(t, 16);
    return wrap(t);
}

}  // namespace dect2
