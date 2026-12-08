// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Car remotes and keyless entry fobs. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string fmt(const char* f, unsigned v) {
    char buf[32];
    snprintf(buf, sizeof buf, f, v);
    return buf;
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

uint32_t be(const Bytes& b, unsigned at, unsigned count) {
    uint32_t v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 8 | b[at + i];
    return v;
}

unsigned bitsAt(const Row& r, unsigned from, unsigned count) {
    unsigned v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (unsigned)r.bit(from + i);
    return v;
}

void join(std::string& out, const char* name) {
    if (!out.empty()) out += "; ";
    out += name;
}

struct Names { const char* name; std::vector<unsigned> codes; };

// every name whose list holds the code, in table order
std::string matches(const std::vector<Names>& table, unsigned code) {
    std::string out;
    for (const Names& n : table)
        for (unsigned c : n.codes)
            if (c == code) { join(out, n.name); break; }
    return out;
}

int chrysler(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        Row row = rows[k];
        if (row.size() < 48) continue;
        row.invert();
        Bytes b = row.extract(row.size() >= 49 ? row.size() - 49 : 0, 48);
        reverseBuffer(b.data(), 6);
        const unsigned sum = sumBytes(b.data(), 5);
        if (sum == 0 || sum == 1275) { why = kRejectContent; continue; }
        if ((sum & 0xff) != b[5]) { why = kRejectIntegrity; continue; }
        const unsigned mask = b[4] >> 4;
        std::string name;
        int set = 0;
        if (mask & 1) { join(name, "Unlock"); set++; }
        if (mask & 2) { join(name, "Lock"); set++; }
        if (mask & 4) { join(name, "Panic"); set++; }
        const bool multi = (b[4] & 0x04) != 0;
        if (!set || (set > 1 && !multi) || (set == 1 && multi)) { why = kRejectContent; continue; }
        Record r = rec("Chrysler-CarRemote");
        r.add("id", fmt("%08X", be(b, 0, 4))).add("button_code", mask).add("button_str", name).add("mic", "CHECKSUM");
        n += one(sink, r);
    }
    return n ? n : why;
}

int codeAlarm(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 60) return kRejectLength;
    if (bitsAt(rows[0], 0, 16)) return kRejectNotMine;
    const Bytes b = rows[0].extract(19, 40), c = rows[0].extract(23, 36);
    const unsigned sum = sumBytes(b.data(), 5), button = bitsAt(rows[0], 19, 4);
    if (sum == 0 || sum >= 1275) return kRejectContent;
    std::string data;
    for (uint8_t v : b) data += fmt("%02X", v);
    std::string name = matches({{"Multiple", {7}}, {"Lock", {6, 4}}, {"Panic", {1, 3}}, {"Start", {0, 3}}, {"Unlock", {5, 4}}}, button);
    if (name.empty()) name = "?";
    Record r = rec("CodeAlarm-FRDPC2002");
    r.add("id", fmt("%06X", (unsigned)(c[0] ^ c[1]) << 16 | (c[1] ^ c[2]) << 8 | (c[2] ^ c[3])))
        .add("button_code", button).add("button_str", name).add("data", data);
    return one(sink, r);
}

int continental(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 132) return kRejectLength;
    static const uint8_t sync[3] = {0xf0, 0xf0, 0x60};
    const unsigned pos = rows[0].find(sync, 20);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 132 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(pos + 20, 112);
    if (xorBytes(b.data(), 14)) return kRejectIntegrity;
    const uint32_t id = be(b, 0, 4), seq = be(b, 6, 3), enc = be(b, 9, 4);
    const unsigned button = b[5] >> 4;
    if (!id || id == 0x0fffffff || !button || !seq || seq == 0xffffff || enc == 0x0fffffff) return kRejectContent;
    const char* name = button == 1 ? "Lock" : button == 3 ? "Unlock" : button == 9 ? "Trunk Long Press"
                       : button == 0xa ? "Trunk/Panic Short Press" : button == 0xb ? "Panic Long Press" : "?";
    Record r = rec("Continental-KR5V2X");
    r.add("id", fmt("%08X", id)).add("encrypted", fmt("%08X", enc)).add("sequence", seq).add("button_code", button)
        .add("button_str", name).add("mic", "CHECKSUM");
    return one(sink, r);
}

int hondaKr5(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 150 || rows[0].size() > 184) return kRejectLength;
    static const uint8_t sync[3] = {0xec, 0x0f, 0x62};
    const unsigned pos = rows[0].find(sync, 24);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 16 + 120 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(pos + 16, 120);
    if (crc8(b.data(), 14, 0x2f, 0) != b[14]) return kRejectIntegrity;
    const unsigned e = b[6];
    const char* event = e == 0x21 ? "Lock" : e == 0x22 ? "Unlock" : e == 0x24 ? "Trunk" : e == 0x27 ? "Emergency"
                        : e == 0x2d ? "RemoteStart" : "?";
    Record r = rec("Honda-KR5V2X1X");
    r.add("id", be(b, 2, 4)).add("event", event).add("counter", be(b, 7, 3)).add("code", be(b, 10, 4)).add("mic", "CRC");
    return one(sink, r);
}

const char* fourButtons(unsigned v) { return v == 1 ? "Unlock" : v == 2 ? "Lock" : v == 3 ? "Trunk" : v == 4 ? "Panic" : "?"; }

int gmAbo(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 113) return kRejectLength;
    const Bytes b = rows[0].extract(rows[0].size() - 113, 112);
    if (b[0] != 0xff) return kRejectNotMine;
    const unsigned sum = sumBytes(b.data() + 1, 13);
    if ((b[2] >> 4) + (b[2] & 15) != 16 || !sum || (sum & 0xff)) return kRejectIntegrity;
    const unsigned button = b[2] & 7;
    Record r = rec("GM-ABO1502T");
    r.add("id", fmt("%02X", b[1]) + fmt("%08X", be(b, 3, 4))).add("encrypted", fmt("%06X", be(b, 10, 3))).add("button_code", button)
        .add("button_str", fourButtons(button)).add("sequence", be(b, 7, 3)).add("mic", "CHECKSUM");
    return one(sink, r);
}

int mic6sc2(BitRows& rows, const RecordSink& sink) {
    unsigned k = 0;
    while (k < rows.size() && rows[k].size() < 48) k++;
    if (k >= rows.size() || rows[k].size() > 88) return kRejectLength;
    Bytes b = rows[k].extract(0, 88);
    if (b[0] != 0x55 || b[1] != 0x54) return kRejectNotMine;
    if (xorBytes(b.data() + 2, 9)) return kRejectIntegrity;
    reverseBuffer(b.data(), 11);
    const unsigned button = b[6] & 15;
    Record r = rec("MIC6SC2-CarRemote");
    r.add("encrypted", fmt("%08X", (unsigned)b[5] << 24 | b[4] << 16 | b[3] << 8 | b[2])).add("button_code", button)
        .add("button_str", fourButtons(button)).add("sequence", b[8] << 8 | b[7]).add("mic", "CHECKSUM");
    return one(sink, r);
}

int nidec(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 128) return kRejectLength;
    static const uint8_t sync[4] = {0xff, 0xff, 0xff, 0xf0};
    Row row = rows[0];
    const unsigned pos = row.find(sync, 32);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 32 + 56 > row.size()) return kRejectLength;
    const unsigned after = row.size() - pos - 32, secBits = after - 48 < 16 ? after - 48 : 16;
    row.invert();
    const Bytes b = row.extract(pos + 32, 64);
    const uint32_t seq = be(b, 0, 2), id = be(b, 2, 3), sec = be(b, 6, 2);
    if ((b[5] >> 4) != 5) return kRejectNotMine;
    if (!id || id == 0xffffff || !seq || seq == 0xffff || !sec || sec == 0xffff) return kRejectContent;
    const unsigned button = b[5] & 15;
    const char* name = button == 3 ? "Lock" : button == 4 ? "Unlock" : button == 5 ? "Trunk/Panic Short Press"
                       : button == 6 ? "Panic Long Press" : button == 0xf ? "Trunk Long Press" : nullptr;
    if (!name) return kRejectContent;
    Record r = rec("Nidec-OUCG8D");
    r.add("id", fmt("%06X", id)).add("security", fmt("%04X", sec)).add("security_bits", secBits).add("sequence", seq)
        .add("button_code", button).add("button_str", name);
    return one(sink, r);
}

int akhan(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 25) return kRejectLength;
    Row row = rows[0];
    row.invert();
    const unsigned cmd = bitsAt(row, 20, 4);
    const char* data = cmd == 1 ? "0x1 (Lock)" : cmd == 2 ? "0x2 (Unlock)" : cmd == 4 ? "0x4 (Mute)" : cmd == 8 ? "0x8 (Alarm)" : nullptr;
    if (!data) return kRejectContent;
    Record r = rec("Akhan-100F14");
    r.add("id", bitsAt(row, 0, 20)).add("data", data);
    return one(sink, r);
}

int astrostart(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 52) return kRejectLength;
    const Bytes b = rows[0].extract(0, 48);
    if ((uint8_t)~b[0] != b[1]) return kRejectNotMine;
    if ((sumNibbles(b.data() + 2, 4) & 15) != bitsAt(rows[0], 48, 4)) return kRejectIntegrity;
    static const std::vector<Names> table = {
        {"Lock", {0x2b, 0x03, 0x27, 0x0f, 0x35, 0x37}}, {"Panic", {0x1f, 0x35, 0x0d, 0x25, 0x15, 0x2d}},
        {"Start", {0x13, 0x37, 0x2d, 0x33, 0x3d, 0x3b}}, {"Stop", {0x2f, 0x0d, 0x33, 0x03, 0x1d, 0x17}},
        {"Trunk", {0x23, 0x25, 0x3d, 0x1d, 0x27, 0x07}}, {"Unlock", {0x0b, 0x15, 0x3b, 0x17, 0x07, 0x0f}}, {"Multiple", {0x3f}}};
    std::string name = matches(table, b[0]);
    if (name.empty()) name = "?";
    Record r = rec("Astrostart-2000");
    r.add("id", fmt("%08X", be(b, 2, 4))).add("button_code", b[0]).add("button_str", name).add("mic", "CHECKSUM");
    return one(sink, r);
}

int compustar(BitRows& rows, const RecordSink& sink) {
    static const std::vector<Names> table = {
        {"Lock", {0x03, 0x05, 0x09, 0x0b, 0x0d, 0x0f, 0x1f, 0x17, 0x13, 0x15, 0x19, 0x1b, 0x1d}},
        {"Panic", {0x18}},
        {"Start", {0x09, 0x0a, 0x0c, 0x0b, 0x0e, 0x0d, 0x04, 0x1f, 0x08, 0x19, 0x1a, 0x1c, 0x1b, 0x1e, 0x1d, 0x12}},
        {"Trunk", {0x05, 0x06, 0x0c, 0x0e, 0x0d, 0x1f, 0x17, 0x02, 0x15, 0x16, 0x1c, 0x1e, 0x1d, 0x08, 0x14}},
        {"Unlock", {0x03, 0x06, 0x0a, 0x0b, 0x0e, 0x1f, 0x07, 0x17, 0x13, 0x16, 0x1a, 0x1b, 0x1e}},
        {"Long Press", {0x23, 0x31, 0x13, 0x16, 0x17, 0x1a, 0x1b, 0x1e, 0x15, 0x1c, 0x1d, 0x08, 0x14, 0x19, 0x12}}};
    int n = 0, why = kRejectLength, last = -1;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() == 5 && bitsAt(row, 0, 5) == 0x1f) { last = -1; continue; }
        if (row.size() < 35) continue;
        const unsigned id = bitsAt(row, 0, 16), code = bitsAt(row, 27, 8);
        if (!id || id == 0xffff || bitsAt(row, 16, 3) != 7 || row.bit(35) || row.bit(39)) { why = kRejectNotMine; continue; }
        if ((bitsAt(row, 19, 8) ^ code) != 0xff) { why = kRejectIntegrity; continue; }
        if (last >= 0 && row.sameAs(rows[(unsigned)last])) continue;
        last = (int)k;
        std::string name = matches(table, code & 0x7f);
        if (code & 0x80) {
            if (name.empty()) name = "?Secondary Mode";
            else join(name, "Secondary Mode");
        } else if (name.empty()) {
            name = "?";
        }
        Record r = rec("Compustar-1WG3R");
        r.add("id", fmt("%04X", id)).add("button_code", code).add("button_str", name).add("mic", "CHECKSUM");
        n += one(sink, r);
    }
    return n ? n : why;
}

int fordKey(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned k = 0; k + 3 < rows.size(); k++) {
        if (rows[k].size() != 1 || rows[k + 1].size() != 9 || rows[k + 2].size() != 1 || rows[k + 3].size() < 78) continue;
        if (bitsAt(rows[k + 1], 0, 8)) { why = kRejectNotMine; continue; }
        const Bytes b = rows[k + 3].extract(0, 64);
        if (!sumBytes(b.data(), 8)) { why = kRejectContent; continue; }
        Record r = rec("Ford-CarRemote");
        r.add("id", be(b, 0, 3)).add("code", b[7]);
        n += one(sink, r);
    }
    return n ? n : why;
}

int hondaKey(BitRows& rows, const RecordSink& sink) {
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() < 385 || row.size() > 394 || row.byteAt(0) != 0xff || row.byteAt(38 * 8) != 0xff) continue;
        const unsigned c = row.byteAt(46 * 8);
        Record r = rec("Honda-CarRemote");
        r.add("id", row.byteAt(44 * 8) << 8 | row.byteAt(45 * 8)).add("code", c == 0xaa ? "boot" : c == 0xab ? "unlock" : c == 0xac ? "lock" : "unknown");
        return one(sink, r);
    }
    return kRejectLength;
}

int alps(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 76) return kRejectLength;
    const Bytes b = rows[0].extract(0, 72);
    const uint32_t id = be(b, 1, 4);
    if (b[0] != 0x55) return kRejectNotMine;
    if (b[5] != b[6]) return kRejectIntegrity;
    if (!id || id == 0xffffffffu) return kRejectContent;
    const unsigned button = b[5] >> 4;
    const char* name = button == 0xe ? "Lock" : button == 0xc ? "Panic" : button == 5 ? "Panic Held" : button == 1 ? "Unlock" : "?";
    Record r = rec("Alps-FWB1U545");
    r.add("id", fmt("%08X", id)).add("button_code", button).add("button_str", name).add("sequence", be(b, 7, 2));
    return one(sink, r);
}

// four bytes, least significant first
uint32_t reverseBytes(const Bytes& b, unsigned at) { return (uint32_t)b[at + 3] << 24 | b[at + 2] << 16 | b[at + 1] << 8 | b[at]; }

int siemens(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 113) return kRejectLength;
    static const uint8_t sync[2] = {0x60, 0x01};
    const unsigned pos = rows[0].find(sync, 16);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 16 + 96 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(pos + 16, 96);
    const unsigned sum = sumBytes(b.data(), 12);
    if (sum == 0 || sum == 3060) return kRejectContent;
    if (xorBytes(b.data(), 12)) return kRejectIntegrity;
    static const char* const names[6] = {"Lock", "Unlock", "Trunk", "Panic", "Left Door", "Right Door"};
    std::string name;
    for (unsigned i = 0; i < 6; i++)
        if (b[4] >> i & 1) join(name, names[i]);
    Record r = rec("Siemens-5WY72XX");
    r.add("id", fmt("%08X", reverseBytes(b, 0))).add("encrypted", fmt("%08X", reverseBytes(b, 7))).add("button_code", b[4])
        .add("button_str", name).add("sequence", be(b, 5, 2)).add("mic", "CHECKSUM");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch32() {
    return {{48, akhan}, {64, hondaKey}, {93, fordKey}, {301, astrostart}, {302, compustar}, {303, chrysler}, {304, nidec},
            {312, mic6sc2}, {313, gmAbo}, {314, siemens}, {315, alps}, {316, continental}, {317, codeAlarm}, {327, hondaKr5}};
}

}  // namespace dect2::subghz
