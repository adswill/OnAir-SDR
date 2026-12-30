// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// WirelessHART DLPDU and network header reader (see whart_proto.h).
#include "dect2/whart/whart_proto.h"
#include "dect2/common/endian.h"
#include "dect2/zigbee/zigbee_proto.h"
#include <cstdio>

namespace dect2 {
namespace whart {

namespace {
constexpr size_t kMic = 4, kFcs = 2;
}

const char* typeName(int t) {
    switch (t) {
        case Ack: return "ACK"; case Advertise: return "Advertise"; case KeepAlive: return "Keep-Alive";
        case Disconnect: return "Disconnect"; case Data: return "Data"; default: return "?";
    }
}
const char* priorityName(int p) {
    switch (p) { case Alarm: return "alarm"; case Normal: return "normal"; case ProcessData: return "process data"; case Command: return "command"; default: return "?"; }
}
std::string eui64Text(uint64_t v) { return zigbee::addrText(v); }
std::string nicknameText(uint16_t v) { return zigbee::shortText(v); }
std::string srcText(const Dlpdu& d) { return d.srcLong ? eui64Text(d.srcExt) : nicknameText(d.srcShort); }
std::string dstText(const Dlpdu& d) { return d.destLong ? eui64Text(d.destExt) : (d.destShort == 0xFFFF ? std::string("broadcast") : nicknameText(d.destShort)); }

bool analyse(const uint8_t* p, size_t n, Dlpdu& d) {
    d = Dlpdu();
    if (n < 16 || p[0] != 0x41) return false;
    const uint8_t as = p[1];
    if (as != 0x88 && as != 0x8C && as != 0xC8 && as != 0xCC) return false;
    d.destLong = (as & 0x04) != 0; d.srcLong = (as & 0x40) != 0;
    const size_t dl = d.destLong ? 8 : 2, sl = d.srcLong ? 8 : 2;
    const size_t hdr = 5 + dl + sl;
    if (n < hdr + 1 + kMic + kFcs) return false;
    d.seq = p[2]; d.networkId = endian::loadLe16(p + 3);
    if (d.destLong) d.destExt = endian::loadLe64(p + 5); else d.destShort = endian::loadLe16(p + 5);
    if (d.srcLong) d.srcExt = endian::loadLe64(p + 5 + dl); else d.srcShort = endian::loadLe16(p + 5 + dl);
    d.broadcast = !d.destLong && d.destShort == 0xFFFF;
    d.specifier = p[hdr];
    if (d.specifier & 0xC0) return false;
    d.priority = d.specifier >> 4 & 3; d.networkKey = (d.specifier & 8) != 0; d.type = d.specifier & 7;
    d.payloadAt = hdr + 1;
    d.payloadLen = n - kFcs - kMic - d.payloadAt;
    const uint8_t* pl = p + d.payloadAt;
    d.mic = (uint32_t)(p[n - 6] | p[n - 5] << 8 | p[n - 4] << 16 | (uint32_t)p[n - 3] << 24);
    char b[200];
    switch (d.type) {
    case Ack:
        if (d.payloadLen > 4) return false;
        snprintf(b, sizeof b, "ACK to %s", dstText(d).c_str());
        break;
    case KeepAlive:
        if (d.payloadLen != 0) return false;
        snprintf(b, sizeof b, "Keep-Alive %s > %s", srcText(d).c_str(), dstText(d).c_str());
        break;
    case Disconnect:
        if (d.payloadLen != 0) return false;
        snprintf(b, sizeof b, "Disconnect from %s", srcText(d).c_str());
        break;
    case Advertise: {
        // ASN (5), join control (1), channel map size in bits (1), the map (ceil(size / 8) bytes), then the graph ID and the superframe list (not read)
        if (!d.broadcast || d.payloadLen < 8) return false;
        uint64_t asn = 0;
        for (int i = 4; i >= 0; i--) asn = asn << 8 | pl[i];
        const int mapBits = pl[6], mapBytes = (mapBits + 7) / 8;
        if (mapBits < 1 || mapBits > 16 || d.payloadLen < (size_t)(7 + mapBytes)) return false;
        const uint16_t map = mapBytes == 1 ? pl[7] : endian::loadLe16(pl + 7);
        // the sequence number is the low byte of the ASN of the slot the advertisement is sent in; the ASN is a 40-bit slot count from the network's start
        const int diff = (int)((asn - (uint64_t)d.seq) & 0xFF);
        if (!(diff == 0 || diff == 1 || diff == 0xFF)) return false;
        if ((asn >> 36) != 0 || map == 0 || (map & 0x8000)) return false;
        d.asn = asn; d.joinControl = pl[5]; d.channelMap = map;
        for (int k = 0; k < 16; k++) if (map >> k & 1) d.mapChannels++;
        snprintf(b, sizeof b, "Advertise: ASN %llu, join control 0x%02X, %d channels in the map, from %s", (unsigned long long)asn, d.joinControl, d.mapChannels, srcText(d).c_str());
        break;
    }
    case Data: {
        std::string route;
        if (d.payloadLen >= 10) {
            const int c = pl[0];
            size_t at = 6;
            d.netControl = c; d.ttl = pl[1]; d.asnSnippet = endian::loadLe16(pl + 2); d.graphId = endian::loadLe16(pl + 4);
            d.netDestLong = (c & 0x80) != 0; d.netSrcLong = (c & 0x40) != 0;
            const size_t nd = d.netDestLong ? 8 : 2, ns = d.netSrcLong ? 8 : 2;
            bool good = at + nd + ns <= d.payloadLen;
            if (good) {
                if (d.netDestLong) d.netDestExt = endian::loadLe64(pl + at); else d.netDestShort = endian::loadLe16(pl + at);
                at += nd;
                if (d.netSrcLong) d.netSrcExt = endian::loadLe64(pl + at); else d.netSrcShort = endian::loadLe16(pl + at);
                at += ns;
                if (c & 0x20) { if (at + 2 <= d.payloadLen) { d.proxyRoute = true; d.proxy = endian::loadLe16(pl + at); at += 2; } else good = false; }
            }
            if (good && (c & 0x10)) {
                const int cnt = at < d.payloadLen ? pl[at] : 99;
                if (cnt <= 15 && at + 1 + 2 * (size_t)cnt <= d.payloadLen) {
                    d.sourceRoute = true;
                    for (int i = 0; i < cnt; i++) d.route.push_back(endian::loadLe16(pl + at + 1 + 2 * (size_t)i));
                } else good = false;
            }
            d.npdu = good;
        }
        const std::string nsrc = d.npdu ? (d.netSrcLong ? eui64Text(d.netSrcExt) : nicknameText(d.netSrcShort)) : srcText(d);
        const std::string ndst = d.npdu ? (d.netDestLong ? eui64Text(d.netDestExt) : nicknameText(d.netDestShort)) : dstText(d);
        if (d.npdu) {
            snprintf(b, sizeof b, "Data (%s) %s > %s, graph %d, TTL %d%s%s, encrypted",
                     priorityName(d.priority), nsrc.c_str(), ndst.c_str(), d.graphId, d.ttl,
                     d.sourceRoute ? (", source route " + std::to_string(d.route.size()) + " hops").c_str() : "",
                     d.proxyRoute ? ", proxy route" : "");
        } else {
            snprintf(b, sizeof b, "Data (%s) %s > %s, network header not readable", priorityName(d.priority), srcText(d).c_str(), dstText(d).c_str());
        }
        break;
    }
    default:
        return false;
    }
    d.info = b;
    d.ok = true;
    return true;
}

std::vector<uint8_t> build(const DlBuild& b) {
    std::vector<uint8_t> v;
    v.push_back(0x41);
    v.push_back((uint8_t)(0x88 | (b.srcLong ? 0x40 : 0) | (b.destLong ? 0x04 : 0)));
    v.push_back(b.seq);
    endian::putLe16(v, b.networkId);
    if (b.destLong) endian::putLe64(v, b.destExt); else endian::putLe16(v, b.destShort);
    if (b.srcLong) endian::putLe64(v, b.srcExt); else endian::putLe16(v, b.srcShort);
    v.push_back((uint8_t)((b.priority & 3) << 4 | (b.networkKey ? 8 : 0) | (b.type & 7)));
    v.insert(v.end(), b.payload.begin(), b.payload.end());
    for (int i = 0; i < 4; i++) v.push_back((uint8_t)(b.mic >> (8 * i)));
    const uint16_t fcs = zigbee::crc16(v.data(), v.size());
    endian::putLe16(v, fcs);
    return v;
}

std::vector<uint8_t> buildAdvertise(uint64_t asn, int joinControl, uint16_t channelMap) {
    std::vector<uint8_t> v;
    for (int i = 0; i < 5; i++) v.push_back((uint8_t)(asn >> (8 * i)));
    v.push_back((uint8_t)joinControl);
    v.push_back(16);   // channel map size in bits
    endian::putLe16(v, channelMap);
    endian::putLe16(v, 0x0001);   // graph ID
    return v;
}

std::vector<uint8_t> buildNpdu(const NpduBuild& b) {
    std::vector<uint8_t> v;
    v.push_back((uint8_t)((b.destLong ? 0x80 : 0) | (b.srcLong ? 0x40 : 0) | (b.proxy ? 0x20 : 0) | (b.sourceRoute ? 0x10 : 0)));
    v.push_back((uint8_t)b.ttl);
    endian::putLe16(v, b.asnSnippet);
    endian::putLe16(v, (uint16_t)b.graphId);
    if (b.destLong) endian::putLe64(v, b.destExt); else endian::putLe16(v, b.destShort);
    if (b.srcLong) endian::putLe64(v, b.srcExt); else endian::putLe16(v, b.srcShort);
    if (b.proxy) endian::putLe16(v, b.proxyNick);
    if (b.sourceRoute) { v.push_back((uint8_t)b.route.size()); for (uint16_t r : b.route) endian::putLe16(v, r); }
    v.insert(v.end(), b.secured.begin(), b.secured.end());
    return v;
}

} // namespace whart
} // namespace dect2
