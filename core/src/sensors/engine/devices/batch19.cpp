// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Remotes, wall switches, blinds and gates. Bytes are numbered MSB first from the first bit named.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <algorithm>
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string fmt(const char* f, unsigned v) {
    char buf[16];
    snprintf(buf, sizeof buf, f, v);
    return buf;
}

std::string hexText(const uint8_t* d, size_t n, const char* f = "%02x") {
    std::string s;
    for (size_t i = 0; i < n; i++) s += fmt(f, d[i]);
    return s;
}

Record rec(const char* model) {
    Record r;
    r.add("model", model);
    return r;
}

int one(const RecordSink& sink, const Record& r) {
    sink(r);
    return 1;
}

int rfTech(BitRows& rows, const RecordSink& sink) {
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 24 || rows.countEqual(i) < 3) continue;
        const Bytes b = rows[i].extract(0, 24);
        if (!(b[0] | b[1] | b[2])) return kRejectContent;
        const double t = ((b[1] & 0x7f) * 10 + (b[2] & 15)) / 10.0;
        Record r = rec("RF-tech");
        r.add("id", b[0]).add("battery_ok", b[2] >> 7).add("temperature_C", b[1] & 0x80 ? -t : t).add("button", b[2] & 0x60 ? 1 : 0);
        return one(sink, r);
    }
    return kRejectLength;
}

int mcPower(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    const uint8_t preamble[2] = {0xaa, 0xaa};
    int why = kRejectNotMine;
    // a longer preamble matches several times; the CRC picks the right start
    for (unsigned pos = row.find(preamble, 16); pos < row.size(); pos = row.find(preamble, 16, pos + 1)) {
        if (pos + 64 > row.size()) break;
        const Bytes b = row.extract(pos + 16, 48);
        if (crc16(b.data(), 4, 0x1021, 0xaa55) != (b[4] << 8 | b[5])) { why = kRejectIntegrity; continue; }
        Record r = rec("McPower-Kinetic");
        r.add("id", fmt("%04x", b[0] << 8 | b[1])).add("button_left", (b[2] >> 6) & 1).add("button_right", (b[2] >> 5) & 1)
            .add("counter", b[2] & 15).add("flags", fmt("%02x", b[3])).add("mic", "CRC");
        return one(sink, r);
    }
    return why;
}

int quinetic(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 110 || rows[0].size() > 140) return kRejectLength;
    const uint8_t sync[2] = {0xa4, 0x23};
    const unsigned pos = rows[0].find(sync, 16);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 56 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(pos + 16, 40);
    if (crc16(b.data(), 5, 0x1021, 0x1d0f)) return kRejectIntegrity;
    if (b[2] == 192) return kRejectContent;   // release
    Record r = rec("Quinetic");
    r.add("id", fmt("%04x", b[0] << 8 | b[1])).add("channel", b[2]).add("mic", "CRC");
    return one(sink, r);
}

// the high and low nibbles are subtracted separately, without borrow
uint8_t subNibbles(uint8_t v, uint8_t k) { return (uint8_t)((((v >> 4) - (k >> 4)) & 15) << 4 | ((v - k) & 15)); }

int elero(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    const uint8_t sync[4] = {0xa7, 0x23, 0xa7, 0x23};
    const unsigned pos = row.find(sync, 31);
    if (pos >= row.size()) return kRejectNotMine;
    const unsigned start = pos + 31;
    const unsigned have = std::min(40u, (row.size() - start) / 8);
    if (!have) return kRejectLength;
    Bytes b = row.extract(start, 8 * have);
    whitenIbm(b.data(), b.size());
    const unsigned total = b[0] + 3u;
    if (total > have || total < 29) return kRejectLength;
    const unsigned n = b[16];
    if (17 + n + 12 > total) return kRejectContent;
    if (crc16(b.data(), total - 2, 0x8005, 0xffff) != (b[total - 2] << 8 | b[total - 1])) return kRejectIntegrity;

    static const uint8_t table[16] = {0xa, 3, 1, 0xc, 0xd, 7, 0xf, 6, 0, 8, 0xb, 0xe, 9, 2, 5, 4};
    static const uint8_t keys[8] = {0xfe, 0xdc, 0xba, 0x98, 0x76, 0x54, 0x32, 0x10};
    uint8_t c[8];
    for (int i = 0; i < 8; i++) {
        const uint8_t v = b[19 + n + i];
        c[i] = (uint8_t)(table[v >> 4] << 4 | table[v & 15]);
    }
    c[0] = subNibbles(c[0], keys[0]);
    c[1] = subNibbles(c[1], keys[1]);
    const uint8_t x = c[0], y = c[1];
    for (int i = 0; i < 8; i++) c[i] ^= (i & 1) ? y : x;
    for (int i = 2; i < 8; i++) c[i] = subNibbles(c[i], keys[i]);

    const char* command = c[2] == 0x20 ? "Up" : c[2] == 0x10 ? "Stop" : c[2] == 0x40 ? "Down" : "?";
    Record r = rec("Elero");
    r.add("id", hexText(&b[7], 3, "%02X")).add("channel", hexText(b.data() + 17, std::min(n, 5u), "%02X")).add("command", command)
        .add("counter", b[1]).add("mic", "CRC");
    return one(sink, r);
}

const char* rojaCommand(unsigned id) {
    switch (id) {
    case 0x0a: return "Stop";
    case 0x1a: return "Up";
    case 0x8a: return "Down";
    case 0x9a: return "Save/Unsave position";
    case 0xda: return "Go saved position";
    case 0xea: return "Request Status";
    case 0x85: return "Pos. Status 0%";
    case 0x95: return "Pos. Status 20%";
    case 0xa5: return "Pos. Status 40%";
    case 0xb5: return "Pos. Status 60%";
    case 0xc5: return "Pos. Status 80%";
    case 0xd5: return "Pos. Status 100%";
    default: return "unknown";
    }
}

int rojaFlex(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    const uint8_t sync[6] = {0xaa, 0xaa, 0xd3, 0x91, 0xd3, 0x91};
    const unsigned pos = row.find(sync, 48);
    if (pos >= row.size()) return kRejectNotMine;
    const unsigned left = (row.size() - pos - 48) & ~1u;
    if (left < 72 || left > 88) return kRejectLength;
    const bool crc = left == 88;
    const Bytes b = row.extract(pos + 48, 88);
    if (crc && crc16(b.data(), 9, 0x8005, 0xffff) != (b[9] << 8 | b[10])) return kRejectIntegrity;
    const unsigned cmd = b[5];
    const char* model = (cmd & 15) == 5 ? "RojaFlex-Shutter" : (cmd & 15) == 0xa ? (crc ? "RojaFlex-Remote" : "RojaFlex-Bridge") : "RojaFlex-Other";
    const unsigned id = (unsigned)b[1] << 20 | b[2] << 12 | b[3] << 4 | b[4] >> 4;
    Record r = rec(model);
    r.add("id", fmt("%07x", id)).add("channel", b[4] & 15).add("token", fmt("%04x", b[7] << 8 | b[8])).add("cmd_id", fmt("%02x", cmd))
        .add("cmd_name", rojaCommand(cmd)).add("cmd_value", b[6]).addIf(crc, "mic", "CRC");
    return one(sink, r);
}

int markisol(BitRows& rows, const RecordSink& sink) {
    int why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 41 && rows[i].size() != 42) continue;
        Bytes b = rows[i].extract(1, 40);
        for (uint8_t& v : b) v = (uint8_t)~reverse8(v);
        if ((sumBytes(b.data(), 5) & 0xff) != 1) { why = kRejectIntegrity; continue; }
        const int control = ((b[2] >> 4) & 1) | ((b[3] >> 4) & 1) << 1 | ((b[2] >> 6) & 1) << 2 | ((b[2] >> 7) & 1) << 3;
        static const char* const named[16] = {"Limit (0)", "Down (1)", "? (2)", "H-Down (3)", "Confirm (4)", "Stop (5)", "? (6)", "? (7)",
            "? (8)", "? (9)", "? (10)", "? (11)", "Up (12)", "Limit (13)", "H-Up (14)", "? (15)"};
        Record r = rec("Markisol");
        r.add("id", fmt("%04X", b[0] << 8 | b[1])).add("control", named[control]).add("channel", b[2] & 15)
            .add("zone", 1 + ((b[2] >> 5) & 1) + 2 * (b[3] >> 7)).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return why;
}

std::string somfyControl(unsigned control, unsigned seed) {
    static const char* const named[11] = {"? (0)", "My (1)", "Up (2)", "My + Up (3)", "Down (4)", "My + Down (5)", "Up + Down (6)",
        "My + Up + Down (7)", "Prog (8)", "Sun + Flag (9)", "Flag (10)"};
    if (control < 11) return named[control];
    if (control < 15) return "? (" + std::to_string(control) + ")";
    const unsigned k = seed & 15;
    const char* word = k == 5 ? "Stop" : k == 6 ? "Up" : k == 8 ? "Down" : k == 12 ? "Prog" : "?";
    return std::string(word) + " (" + std::to_string(k) + ")";
}

int somfyRts(BitRows& rows, const RecordSink& sink) {
    static const uint8_t first[4] = {0xf0, 0xf0, 0xff, 0x00};
    static const uint8_t again[7] = {0xf0, 0xf0, 0xf0, 0xf0, 0xf0, 0xff, 0x00};
    static const uint8_t shortHigh[6] = {0xf0, 0xf0, 0xf0, 0xf0, 0xf0, 0xfe};
    int chosen = -1;
    unsigned data = 0;
    bool repeat = false;
    for (unsigned i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        if (row.size() < 131) continue;
        const bool isRepeat = row.size() > 170;
        const unsigned len = isRepeat ? 49 : 25;
        unsigned at = row.find(isRepeat ? again : first, len);
        unsigned end = at + len;
        if (isRepeat && (at >= row.size() || end + 112 > row.size())) {
            at = row.find(shortHigh, 48);
            end = at + 48;
        }
        if (at >= row.size() || end + 112 > row.size()) continue;
        chosen = (int)i;
        data = end;
        repeat = isRepeat;
    }
    if (chosen < 0) return kRejectLength;
    Row bits;
    rows[chosen].manchesterDecode(data, bits, 80);
    if (bits.size() < 56) return kRejectLength;
    Bytes b = bits.extract(0, 56);
    for (int i = 6; i > 0; i--) b[i] ^= b[i - 1];
    const uint8_t x = xorBytes(b.data(), 7);
    if ((x >> 4) ^ (x & 15)) return kRejectIntegrity;
    Record r = rec("Somfy-RTS");
    r.add("id", fmt("%06X", (unsigned)b[6] << 16 | b[5] << 8 | b[4])).add("control", somfyControl(b[1] >> 4, b[0]))
        .add("counter", b[2] << 8 | b[3]).add("retransmission", repeat ? 1 : 0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int somfyIo(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const uint8_t sync[3] = {0x57, 0xfd, 0x99};
    const unsigned pos = rows[0].find(sync, 24);
    if (pos >= rows[0].size()) return kRejectNotMine;
    Bytes b = uart8n1(rows[0], pos + 24);
    if (b.size() > 34) b.resize(34);
    if (b.size() < 11) return kRejectLength;
    const unsigned len = b[0] & 0x1f;
    if (len < 8 || b.size() < len + 3) return kRejectLength;
    if (crc16Lsb(b.data(), len + 3, 0x8408, 0)) return kRejectIntegrity;
    const bool oneWay = b[0] & 0x20;
    unsigned msgLen = len - 8;
    const bool sealed = oneWay && msgLen >= 8;
    if (sealed) msgLen -= 8;
    const unsigned tail = 9 + msgLen;
    Record r = rec("Somfy-IOHC");
    r.add("id", hexText(b.data() + 5, 3)).add("dst_id", hexText(b.data() + 2, 3)).add("msg_type", fmt("%02x", b[8]))
        .add("msg", hexText(b.data() + 9, msgLen)).add("mode", oneWay ? "One-way" : "Two-way").add("version", b[1] & 3);
    if (oneWay) r.add("counter", sealed ? b[tail] << 8 | b[tail + 1] : 0).add("mac", sealed ? hexText(b.data() + tail + 2, 6) : std::string());
    r.add("flag_end", b[0] >> 7).add("flag_start", (b[0] >> 6) & 1).add("flag_mode", (b[0] >> 5) & 1).add("flag_beacon", b[1] >> 7)
        .add("flag_routed", (b[1] >> 6) & 1).add("flag_lpm", (b[1] >> 5) & 1).add("mic", "CRC");
    return one(sink, r);
}

int niceFlorS(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 2 || !rows[1].empty() || (rows[0].size() != 52 && rows[0].size() != 72)) return kRejectLength;
    unsigned s[13];
    bool any = false;
    for (const uint8_t v : rows[0].bytes()) any = any || v;
    if (!any) return kRejectContent;
    for (unsigned i = 0; i < 13; i++) s[i] = ~(rows[0].byteAt(4 * i) >> 4) & 15;
    static const uint8_t t[32] = {25, 5, 63, 97, 203, 109, 69, 10, 3, 7, 64, 5, 71, 134, 180, 74,
        41, 158, 102, 199, 93, 118, 175, 101, 60, 77, 143, 174, 103, 148, 29, 85};
    const auto pair = [&](int a, int b) { return (uint8_t)~(s[a] << 4 | s[b]); };
    uint8_t q[6] = {pair(3, 4), pair(5, 6), pair(11, 12), pair(9, 10), pair(7, 8), (uint8_t)~s[2]};
    const auto mix = [&](uint8_t k) {
        for (int i = 1; i < 6; i++) q[i] ^= k;
        q[5] &= 15;
    };
    for (int round = 0; round < 2; round++) {
        if (round) std::swap(q[0], q[1]);
        uint8_t k = (uint8_t)(t[q[0] >> 3] + 0x25);
        mix(k);
        q[0] ^= k & 0x07;
        k = t[q[0] & 0x1f];
        mix(k);
        q[0] ^= k & 0xe0;
    }
    const unsigned serial = (unsigned)q[5] << 24 | q[4] << 16 | q[3] << 8 | q[2];
    Record r = rec("Nice-FlorS");
    r.add("button", s[0]).add("serial", fmt("%07x", serial)).add("code", fmt("%04x", q[1] << 8 | q[0])).add("count", s[1] ^ s[0] ^ 15);
    return one(sink, r);
}

int cardin(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 24) return kRejectLength;
    const Bytes b = rows[0].extract(0, 24);
    const char* button = nullptr;
    switch (b[2] & 0x3f) {
    case 0x03: button = "11R"; break;
    case 0x06: button = "10R"; break;
    case 0x09: button = "01R"; break;
    case 0x0c: button = "00L?"; break;
    default: return kRejectContent;
    }
    std::string dip;
    for (int sw = 0; sw < 9; sw++) {
        int first, second;
        if (sw == 5) {
            first = (b[2] >> 7) & 1;
            second = (b[2] >> 6) & 1;
        } else {
            const int bit = sw < 5 ? sw + 3 : sw - 6;
            first = (b[0] >> bit) & 1;
            second = (b[1] >> bit) & 1;
        }
        if (!first && second) return kRejectContent;
        dip += first ? (second ? '+' : 'o') : '-';
    }
    Record r = rec("Cardin-S466");
    r.add("dipswitch", dip).add("rbutton", button);
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch19() {
    return {{17, cardin}, {72, rfTech}, {167, somfyRts}, {169, niceFlorS}, {187, rojaFlex}, {189, somfyIo}, {191, markisol},
            {270, quinetic}, {372, elero}, {376, mcPower}};
}

}  // namespace dect2::subghz
