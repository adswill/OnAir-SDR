// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdr/hdr_audio_pdu.h"
#include "dect2/hdr/hdr_fec.h"
#include <algorithm>
#include <cstring>

namespace dect2 { namespace hdr {

namespace {
constexpr int kParity = 8, kControl = 6, kFixedHeader = kParity + kControl;
constexpr int kCodeword = 96;                   // the shortened Reed-Solomon codeword at the start of the PDU
constexpr int kMaxExpansion = 16;
constexpr int kPsdReach = 256;                  // the control word gives the last PSD byte in 8 bits
constexpr uint8_t kFlag = 0x7E;
constexpr uint8_t kMore = 0x80;                 // top bit of an expansion byte: another one follows
constexpr int kEndOnlyMode = 15;

enum Expansion { kClass = 0, kProgramNumber = 1, kProgramType = 2, kSegmentId = 3, kPduMarker = 4 };

int locatorBytes(int packets, int bits) { return (packets * bits + 7) / 8; }

// Locators are packed least significant bit first, one after the other
void putBits(uint8_t* p, int at, int bits, unsigned v) {
    for (int i = 0; i < bits; i++)
        if ((v >> i) & 1) p[(at + i) / 8] |= (uint8_t)(1 << ((at + i) % 8));
}
unsigned getBits(const uint8_t* p, int at, int bits) {
    unsigned v = 0;
    for (int i = 0; i < bits; i++) v |= (unsigned)((p[(at + i) / 8] >> ((at + i) % 8)) & 1) << i;
    return v;
}

// The expansion bytes of a PDU, in ascending order of their ID. The main program names itself only when something else follows.
int expansionFor(const AudioPduSpec& s, uint8_t (&e)[kMaxExpansion]) {
    int n = 0;
    const bool core = s.streamId == 0;
    const bool restricted = s.access != 0;
    const bool type = core && (s.progType != 0 || restricted);
    if (restricted && s.program != 0) e[n++] = (uint8_t)((kClass << 4) | 1);          // class 1: conditional access
    if (s.program != 0 || type) e[n++] = (uint8_t)((kProgramNumber << 4) | ((s.program & 7) << 1));
    if (type) {
        e[n++] = (uint8_t)((kProgramType << 4) | (restricted ? 2 : 0) | ((s.progType >> 7) & 1));
        e[n++] = (uint8_t)(s.progType & 0x7F);
    }
    // every byte but the last announces a successor; inside a field the bit is always set
    for (int i = 0; i + 1 < n; i++) e[i] |= kMore;
    return n;
}

int packetCount(const AudioPduSpec& s) { return (int)std::min(s.packetBytes.size(), (size_t)kMaxAudioPackets); }

// Reads the expansion bytes starting at `at`; returns the offset after them, or -1 when they are damaged.
int readExpansion(const uint8_t* d, int at, int limit, AudioPdu& out, int& endByte) {
    const int first = at;
    bool more = true;
    while (more) {
        if (at >= limit) return -1;
        const uint8_t b = d[at];
        const int id = (b >> 4) & 7;
        int len = 1;
        if (id == kProgramNumber) len = (b & 1) ? 3 : 1;
        else if (id == kProgramType) len = 2;
        else if (id == kSegmentId) len = (b & 8) ? 5 : 4;
        else if (id == kPduMarker) len = (b & 8) ? 4 : 2;
        if (at + len > limit || at + len - first > kMaxExpansion) return -1;
        const uint8_t* f = d + at;
        if (id == kClass) out.classId = b & 15;
        else if (id == kProgramNumber) {
            out.program = (b >> 1) & 7;
            if (len == 3) endByte = ((f[1] & 0x7F) << 7) | (f[2] & 0x7F);
        } else if (id == kProgramType) {
            out.access = (b >> 1) & 1;
            out.progType = ((b & 1) << 7) | (f[1] & 0x7F);
        } else if (id == kPduMarker && len == 4) {
            out.hasMarker = true;
            out.encrypted = (b & 7) == 1;
            out.marker = (uint32_t)(((f[1] & 0x7F) << 14) | ((f[2] & 0x7F) << 7) | (f[3] & 0x7F));
        }
        more = (f[len - 1] & kMore) != 0;
        at += len;
    }
    return at;
}
}

uint8_t audioCrc8(const uint8_t* p, size_t n) {
    unsigned r = 0xFF;
    for (size_t i = 0; i < n; i++) {
        r ^= p[i];
        for (int b = 0; b < 8; b++) r = ((r << 1) ^ ((r & 0x80) ? 0x31u : 0u)) & 0xFF;   // x^8 + x^5 + x^4 + 1
    }
    return (uint8_t)r;
}

// Table 5-2, with the reserved modes mapped to their backward compatible defaults (table 5-3)
int audioLocatorBits(int codecMode, int streamId) {
    if (streamId < 0 || streamId > 1) return 0;
    int mode = codecMode;
    switch (codecMode) {
        case 4: case 5: mode = 2; break;
        case 6: case 7: if (streamId) return 0; mode = 2; break;
        case 8: mode = 0; break;
        case 9: mode = 3; break;
        case 11: if (streamId) return 0; mode = 3; break;
        case 12: mode = 1; break;
        case 14: if (streamId) return 0; mode = 1; break;
        default: break;
    }
    switch (mode) {
        case 0: return streamId ? 0 : 16;
        case 1: case 2: case 3: return streamId ? 16 : 12;
        case 10: return 12;
        case 13: return streamId ? 0 : 12;
        default: return 0;
    }
}

int audioPduHeaderBytes(const AudioPduSpec& s) {
    uint8_t e[kMaxExpansion];
    return kFixedHeader + locatorBytes(packetCount(s), audioLocatorBits(s.codecMode, s.streamId)) + expansionFor(s, e);
}

std::vector<uint8_t> audioPdu(const AudioPduSpec& s, std::vector<uint8_t>& psd) {
    const int count = packetCount(s);
    const int lc = audioLocatorBits(s.codecMode, s.streamId);
    uint8_t e[kMaxExpansion];
    const int expansions = expansionFor(s, e);
    const int expansionAt = kFixedHeader + locatorBytes(count, lc);
    const int header = expansionAt + expansions;

    int audio = 0;
    for (int i = 0; i < count; i++) audio += s.packetBytes[(size_t)i] + 1;
    int room = std::max({s.psdRoom, kCodeword - header - audio, 0});
    room = std::min(room, kPsdReach - header);

    std::vector<uint8_t> d((size_t)std::max(header + room + audio, kCodeword), 0);
    const int blend = s.blend >= 0 ? s.blend : s.program == 0 ? 1 : 0;
    uint8_t* c = d.data() + kParity;
    c[0] = (uint8_t)((s.codecMode & 15) | ((s.streamId & 3) << 4) | ((s.pduSeq & 3) << 6));
    c[1] = (uint8_t)(((s.pduSeq >> 2) & 1) | ((blend & 3) << 1) | ((s.gain & 31) << 3));
    c[2] = (uint8_t)((s.commonDelay & 63) | ((s.latency & 3) << 6));
    c[3] = (uint8_t)(((s.latency >> 2) & 1) | ((s.seq & 31) << 3));      // no partial packets
    c[4] = (uint8_t)(((s.seq >> 5) & 1) | (count << 1) | (expansions ? kMore : 0));
    c[5] = (uint8_t)(header + room - 1);

    std::copy(e, e + expansions, d.begin() + expansionAt);

    const int taken = (int)std::min(psd.size(), (size_t)room);
    std::copy(psd.begin(), psd.begin() + taken, d.begin() + header);
    std::fill(d.begin() + header + taken, d.begin() + header + room, kFlag);
    psd.erase(psd.begin(), psd.begin() + taken);

    int at = header + room;
    for (int i = 0; i < count; i++) {
        const int len = s.packetBytes[(size_t)i];
        std::fill(d.begin() + at, d.begin() + at + len, s.fill);
        d[(size_t)(at + len)] = audioCrc8(d.data() + at, (size_t)len);
        putBits(d.data() + kFixedHeader, i * lc, lc, (unsigned)(at + len));
        at += len + 1;
    }
    rsEncodeHeader(d.data());
    return d;
}

bool parseAudioPdu(uint8_t* data, size_t n, AudioPdu& out) {
    out = AudioPdu{};
    if (n < (size_t)kFixedHeader) return false;
    uint8_t word[kCodeword] = {};
    const size_t covered = std::min(n, (size_t)kCodeword);
    std::memcpy(word, data, covered);
    if (!rsDecodeHeader(word, &out.corrected)) return false;
    std::memcpy(data, word, covered);

    const uint8_t* c = data + kParity;
    out.codecMode = c[0] & 15;
    if (out.codecMode == kEndOnlyMode) {            // only the position of the last byte
        const size_t length = (size_t)(c[1] | (c[2] << 8)) + 1;
        if (length < (size_t)(kParity + 3) || length > n) return false;
        out.length = (int)length;
        return true;
    }
    out.streamId = (c[0] >> 4) & 3;
    out.pduSeq = (c[0] >> 6) | ((c[1] & 1) << 2);
    out.blend = (c[1] >> 1) & 3;
    out.gain = c[1] >> 3;
    if (out.streamId == 0 && out.gain >= 16) out.gain -= 32;
    out.commonDelay = c[2] & 63;
    out.latency = (c[2] >> 6) | ((c[3] & 1) << 2);
    const bool partialFirst = (c[3] & 2) != 0, partialLast = (c[3] & 4) != 0;
    const int seq = (c[3] >> 3) | ((c[4] & 1) << 5);
    const int count = (c[4] >> 1) & 63;
    const int lastPsd = c[5];

    const int lc = audioLocatorBits(out.codecMode, out.streamId);
    if (!lc) return false;
    const int limit = (int)std::min(n, (size_t)1 << 17);
    int at = kFixedHeader + locatorBytes(count, lc);
    if (at > limit) return false;
    int endByte = -1;
    if (c[4] & kMore) {
        at = readExpansion(data, at, limit, out, endByte);
        if (at < 0) return false;
    }
    // the last PSD position can fall inside the header when the expansion bytes take the whole PSD allowance
    out.psdOffset = at;
    out.psdLength = std::max(lastPsd + 1 - at, 0);
    int pos = at + out.psdLength;
    if (pos > limit) return false;

    out.packets.reserve((size_t)count);
    for (int i = 0; i < count; i++) {
        const int crcAt = (int)getBits(data + kFixedHeader, i * lc, lc);
        if (crcAt < pos || crcAt >= limit) return false;
        AudioPacket p;
        p.offset = pos;
        p.length = crcAt - pos;
        // the starting number belongs to the first packet that begins in this PDU
        p.seq = (seq + i - (partialFirst ? 1 : 0)) & 63;
        p.crcOk = audioCrc8(data + pos, (size_t)p.length) == data[crcAt];
        p.continued = partialFirst && i == 0;
        p.unfinished = partialLast && i == count - 1;
        out.packets.push_back(p);
        pos = crcAt + 1;
    }
    if (endByte >= 0) {                             // anything between the last packet and this position is reserved
        if (endByte + 1 < pos || endByte >= limit) return false;
        pos = endByte + 1;
    }
    out.length = pos;
    return true;
}

}} // namespace dect2::hdr
