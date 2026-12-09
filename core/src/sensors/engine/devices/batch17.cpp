// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Remote controls and switches. Bits are numbered from the first bit of a row, multi-bit values MSB first unless stated.
#include "../decoders.h"
#include <cstdio>

namespace dect2::subghz {
namespace {

uint32_t bitsAt(const Row& r, unsigned pos, unsigned count) {
    uint32_t v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (uint32_t)r.bit(pos + i);
    return v;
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

int genericRemote(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 25) return kRejectLength;
    const Row& row = rows[0];
    if (!row.bit(24)) return kRejectContent;
    const uint32_t v = ~bitsAt(row, 0, 24) & 0xffffff;
    const unsigned id = v >> 8, cmd = v & 0xff;
    if (!id || !cmd) return kRejectContent;
    std::string tri;
    for (int i = 22; i >= 0; i -= 2) tri += "0ZX1"[(v >> i) & 3];
    Record r = rec("Generic-Remote");
    r.add("id", id).add("cmd", cmd).add("tristate", tri);
    return one(sink, r);
}

// Switches that send every logical bit as a raw pair (10 = 1, 01 = 0). `dimPair` allows 11 in the on/off position.
bool pairs(const Row& row, std::vector<int>& out, bool dimPair, bool& dim) {
    dim = false;
    out.clear();
    for (unsigned i = 0; i + 1 < row.size(); i += 2) {
        const unsigned p = bitsAt(row, i, 2);
        if (p == 2) out.push_back(1);
        else if (p == 1) out.push_back(0);
        else if (p == 3 && dimPair && i == 54) { out.push_back(1); dim = true; }
        else return false;
    }
    return true;
}

uint32_t value(const std::vector<int>& bits, unsigned pos, unsigned count) {
    uint32_t v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (uint32_t)bits[pos + i];
    return v;
}

int klikAanKlikUit(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || (rows[0].size() != 64 && rows[0].size() != 72)) return kRejectLength;
    if (rows[0].syncs() != 1) return kRejectNotMine;
    std::vector<int> b;
    bool dim = false;
    if (!pairs(rows[0], b, true, dim)) return kRejectContent;
    Record r = rec("KlikAanKlikUit-Switch");
    r.add("id", value(b, 0, 26)).add("unit", value(b, 28, 4)).add("group_call", b[26] ? "Yes" : "No").add("command", b[27] ? "On" : "Off")
        .add("dim", dim ? "Yes" : "No").add("dim_value", b.size() == 36 ? value(b, 32, 4) : 0u);
    return one(sink, r);
}

int nexaLike(BitRows& rows, const RecordSink& sink, const char* model, bool longForm) {
    if (rows.empty() || (rows[0].size() != 64 && !(longForm && rows[0].size() == 72))) return kRejectLength;
    if (rows[0].syncs() != 1) return kRejectNotMine;
    std::vector<int> b;
    bool dim = false;
    if (!pairs(rows[0], b, false, dim)) return kRejectContent;
    Record r = rec(model);
    r.add("id", value(b, 0, 26)).add("channel", ~value(b, 28, 2) & 3).add("state", b[27] ? "ON" : "OFF").add("unit", ~value(b, 30, 2) & 3)
        .add("group", b[26]);
    return one(sink, r);
}

int nexa(BitRows& rows, const RecordSink& sink) { return nexaLike(rows, sink, "Nexa-Security", true); }
int proove(BitRows& rows, const RecordSink& sink) { return nexaLike(rows, sink, "Proove-Security", false); }

int intertechno(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2) return kRejectLength;
    const uint8_t first = rows[1].byteAt(0);
    if (rows[0].byteAt(0) || (first != 0x56 && first != 0x69)) return kRejectNotMine;
    char id[11];
    for (int i = 0; i < 5; i++) std::snprintf(id + 2 * i, 3, "%02x", rows[1].byteAt(8 * i));
    const uint8_t b6 = rows[1].byteAt(48), b7 = rows[1].byteAt(56);
    Record r = rec("Intertechno-Remote");
    r.add("id", id).add("slave", b7 & 15).add("master", b7 >> 4).add("command", b6 & 7);
    return one(sink, r);
}

int x10(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2 || rows[1].size() != 32) return kRejectLength;
    uint8_t b[4];
    rows[1].extract(0, 32, b);
    if ((b[0] ^ b[1]) != 0xff || (b[2] ^ b[3]) != 0xff) return kRejectIntegrity;
    if ((b[0] & 0x0b) || (b[1] & 0x0b) != 0x0b || (b[2] & 0x07) || (b[3] & 0x07) != 0x07) return kRejectContent;
    const int h0 = b[0] >> 7 & 1, h1 = b[0] >> 6 & 1, h2 = b[0] >> 5 & 1, h3 = b[0] >> 4 & 1;
    const int house = !(h0 ^ h1) << 3 | !h1 << 2 | (h1 ^ h2) << 1 | h3;
    int id = ((b[0] >> 2 & 1) << 3 | (b[2] >> 6 & 1) << 2 | (b[2] >> 3 & 1) << 1 | (b[2] >> 4 & 1)) + 1;
    const char* state = b[2] & 0x20 ? "OFF" : "ON";
    if (b[2] & 0x80) {
        id = 0;
        state = b[2] == 0x98 ? "DIM" : b[2] == 0x88 ? "BRI" : b[2] == 0x90 ? "ALL LTS ON" : b[2] == 0x80 ? "ALL OFF" : "UNKNOWN";
    }
    const unsigned data = (unsigned)b[0] << 24 | (unsigned)b[1] << 16 | (unsigned)b[2] << 8 | (unsigned)b[3];
    Record r = rec("X10-RF");
    r.add("id", id).add("channel", std::string(1, (char)('A' + house))).add("state", state).add("data", data).add("mic", "PARITY");
    return one(sink, r);
}

int waveman(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 25) return kRejectLength;
    const Row& row = rows[0];
    if (bitsAt(row, 0, 24) == 0xffffff) return kRejectContent;
    int n[3] = {0, 0, 0};
    for (unsigned i = 0; i < 12; i++) {
        if (!row.bit(2 * i)) return kRejectNotMine;
        if (!row.bit(2 * i + 1)) n[i / 4] |= 1 << (i % 4);
    }
    if (n[2] != 0xe && n[2] != 0x6) return kRejectContent;
    Record r = rec("Waveman-Switch");
    r.add("id", std::string(1, (char)('A' + n[0]))).add("channel", (n[1] >> 2) + 1).add("button", (n[1] & 3) + 1).add("state", n[2] == 0xe ? "ON" : "OFF");
    return one(sink, r);
}

int silvercrest(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2 || rows[1].size() != 33) return kRejectLength;
    const Row& row = rows[1];
    if (row.byteAt(0) != 0x7c || row.byteAt(8) != 0x26) return kRejectNotMine;
    static const uint8_t match[16] = {2, 3, 0, 1, 4, 5, 7, 6, 0xc, 0xd, 0xf, 0xe, 8, 9, 0xb, 0xa};
    const int button = row.byteAt(16) & 15;
    if ((row.byteAt(24) & 15) != match[button]) return kRejectIntegrity;
    Record r = rec("Silvercrest-Remote");
    r.add("button", button);
    return one(sink, r);
}

int brennenstuhl(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        if (row.size() != 25) continue;
        unsigned p = 0;
        bool framed = row.bit(24) != 0;
        for (unsigned k = 0; k < 12; k++) {
            framed = framed && row.bit(2 * k);
            p = p << 1 | (unsigned)row.bit(2 * k + 1);
        }
        if (!framed) { why = kRejectNotMine; continue; }
        const unsigned keys = p >> 2 & 31, state = p & 3;
        if (!keys || (keys & (keys - 1)) || (state != 2 && state != 1)) { why = kRejectContent; continue; }
        int key = 0;
        while (!(keys & (16u >> key))) key++;
        Record r = rec("Brennenstuhl-RCS2044");
        r.add("id", p >> 7).add("key", std::string(1, (char)('A' + key))).add("state", state == 2 ? "ON" : "OFF");
        n += one(sink, r);
    }
    return n ? n : why;
}

}  // namespace

std::vector<DecoderEntry> batch17() {
    return {{1, silvercrest}, {4, waveman}, {14, intertechno}, {15, klikAanKlikUit}, {22, x10}, {24, brennenstuhl}, {30, genericRemote},
            {51, proove}, {96, nexa}};
}

}  // namespace dect2::subghz
