// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Meters, oil tank monitors and tags.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>
#include <initializer_list>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string hexText(const uint8_t* d, size_t n) {
    static const char* digits = "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; i++) { s += digits[d[i] >> 4]; s += digits[d[i] & 15]; }
    return s;
}

uint32_t le(const uint8_t* d, int n) {
    uint32_t v = 0;
    while (n--) v = v << 8 | d[n];
    return v;
}
uint32_t be(const uint8_t* d, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) v = v << 8 | d[i];
    return v;
}

// first position at or after `from` where the pattern starts, the row's size when there is none
unsigned seek(const Row& r, std::initializer_list<uint8_t> pattern, unsigned bits, unsigned from = 0) {
    const Bytes p(pattern);
    return r.find(p.data(), bits, from);
}

// Manchester data from `from`, at most `max` bits
Row manchester(const Row& r, unsigned from, unsigned max) {
    Row out;
    r.manchesterDecode(from, out, max);
    return out;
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

// ---------------------------------------------------------------- Marlec iBoost+

int marlec(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 96) return kRejectLength;
    const Row& row = rows[0];
    unsigned at = seek(row, {0xaa, 0xaa, 0xd3, 0x91, 0xd3, 0x91}, 48);
    if (at >= row.size()) return kRejectNotMine;
    at += 48;
    const unsigned len = row.byteAt(at);
    if (len > 105 || at + 8 * (len + 3) > row.size()) return kRejectLength;
    const Bytes b = row.extract(at, 8 * (len + 3));
    if (crc16(b.data(), len + 1, 0x8005, 0xffff) != be(&b[len + 1], 2)) return kRejectIntegrity;
    Record r = rec("Marlec-Solar");
    if (len >= 29 && b[3] == 0x22) {
        r.add("boost_time", b[6]).add("solar_off", b[7]).add("tank_hot", b[8]).add("battery_low", b[13])
            .add("heating", (int)(int16_t)le(&b[17], 2)).add("import_val", (int)le(&b[19], 4));
        static const char* const saved[5] = {"saved_today", "saved_yesterday", "saved_last_7", "saved_last_28", "saved_total"};
        if (b[25] >= 0xca && b[25] <= 0xce) r.add(saved[b[25] - 0xca], (int)le(&b[26], 4));
    }
    r.add("raw", hexText(b.data() + 1, len)).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- CTT tags

int cttTag(BitRows& rows, const RecordSink& sink) {
    static const uint8_t motus[32] = {0x00, 0x07, 0x19, 0x1e, 0x2a, 0x2d, 0x33, 0x34, 0x4b, 0x4c, 0x52, 0x55, 0x61, 0x66, 0x78, 0x7f,
                                      0x80, 0x87, 0x99, 0x9e, 0xaa, 0xad, 0xb3, 0xb4, 0xcb, 0xcc, 0xd2, 0xd5, 0xe1, 0xe6, 0xf8, 0xff};
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        if (row.size() < 56) continue;
        const unsigned at = seek(row, {0xd3, 0x91}, 16);
        if (at + 56 > row.size()) { why = kRejectNotMine; continue; }
        const Bytes b = row.extract(at + 16, 40);
        if (crc8(b.data(), 4, 0x07, 0) != b[4]) { why = kRejectIntegrity; continue; }
        int valid = 1;
        for (int k = 0; k < 4; k++) {
            bool found = false;
            for (const uint8_t m : motus) found = found || m == b[k];
            if (!found) valid = 0;
        }
        char id[16];
        std::snprintf(id, sizeof id, "0x%08X", (unsigned)be(b.data(), 4));
        Record r = rec("CTT-Tag");
        r.add("id", std::string(id)).add("valid_motus", valid).add("mic", "CRC");
        n += one(sink, r);
    }
    return n ? n : why;
}

// ---------------------------------------------------------------- BM5-v2 battery monitor

int bm5(BitRows& rows, const RecordSink& sink) {
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 88) continue;
        Row row = rows[i];
        row.invert();   // a long pulse is a one here
        const Bytes b = row.extract(0, 88);
        if (!(b[0] | b[1] | b[2] | b[10])) return kRejectContent;
        if (!(b[6] | b[7])) return kRejectContent;
        if ((sumBytes(b.data(), 10) & 0xff) != b[10]) return kRejectIntegrity;
        const int health = b[3] >> 1, charge = b[4] >> 1;
        const double volts = le(&b[6], 2) * 0.000625, starting = le(&b[8], 2) * 0.000625;
        if (health > 100 || charge > 100 || volts > 20 || starting > 20) return kRejectContent;
        const double t = b[5] & 1 ? -(b[5] >> 1) : (b[5] >> 1);
        Record r = rec("BM5-v2");
        r.add("id", be(b.data(), 3)).add("health_pct", health).add("cranking_error", b[4] & 1).add("charge_pct", charge)
            .add("charging_error", b[3] & 1).add("temperature_C", t).add("battery_V", volts).add("starting_V", starting).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return kRejectLength;
}

// ---------------------------------------------------------------- oil tank monitors

int oilSmart(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    int n = 0, why = kRejectNotMine;
    for (unsigned at = seek(row, {0x55, 0x58}, 16); at < row.size(); at = seek(row, {0x55, 0x58}, 16, at + 1)) {
        const Row data = manchester(row, at + 16, 64);
        if (data.size() < 64) { why = kRejectLength; continue; }
        const Bytes b = data.extract(0, 64);
        if (crc8Reflected(b.data(), 7, 0x31, 0) != b[7]) { why = kRejectIntegrity; continue; }
        Record r = rec("Oil-Ultrasonic");
        r.add("id", hexText(b.data(), 4)).add("depth_cm", (b[5] & 1) << 8 | b[6]).add("txstatus", b[4] & 0x40 ? "Rapid" : "Normal")
            .add("temp_ok", b[4] & 0x30 ? 1 : 0).add("battery_ok", (b[4] >> 2) & 1).add("sensor", b[4] & 3).add("counter", b[5] >> 4)
            .add("unknown", (b[5] & 0x0c) >> 1).add("mic", "CRC");
        n += one(sink, r);
    }
    return n ? n : why;
}

int oilStandard(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    int n = 0, why = kRejectNotMine;
    for (unsigned at = 0; at + 78 <= row.size(); at++) {
        const unsigned word = (unsigned)row.byteAt(at) << 8 | row.byteAt(at + 8);
        if (word != 0x555d && word != 0x5562) continue;
        const unsigned start = at + 14;
        if (start >= 24 && row.byteAt(start - 24) == 0x55 && row.byteAt(start - 16) == 0x55 && row.byteAt(start - 8) == 0x58) continue;
        const Row data = manchester(row, start, 41);
        if (data.size() < 32 || data.size() > 40) { why = kRejectLength; continue; }
        const Bytes b = data.extract(0, 40);
        if (b[4] & 0xfe) { why = kRejectContent; continue; }   // bits 32 to 38
        const bool rebinding = b[2] & 1;
        const int depth = rebinding ? 0 : (b[2] & 2) << 7 | b[3];
        if (depth > 305) { why = kRejectContent; continue; }
        const uint8_t flags = (uint8_t)(b[2] & ~0x0a);
        Record r = rec("Oil-SonicStd");
        r.add("id", hexText(b.data(), 2)).add("flags", hexText(&flags, 1)).add("alarm", (b[2] >> 3) & 1)
            .add("binding_countdown", rebinding ? b[3] : 0).add("depth_cm", depth);
        n += one(sink, r);
    }
    return n ? n : why;
}

int watchmanSonic(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    int n = 0, why = kRejectNotMine;
    for (unsigned at = seek(row, {0xe0}, 6); at + 136 <= row.size(); at = seek(row, {0xe0}, 6, at + 1)) {
        const Row data = manchester(row, at + 6, 64);
        if (data.size() < 64) { why = kRejectLength; continue; }
        const int last = data.bit(63);
        if (row.bit(at + 134) != last || row.bit(at + 135) != last) { why = kRejectContent; continue; }
        const Bytes b = data.extract(0, 64);
        if (crc8Reflected(b.data(), 7, 0x31, 0) != b[7]) { why = kRejectIntegrity; continue; }
        const int maybeTemp = b[5] >> 2;
        const bool rebinding = b[4] & 1;
        char id[16];
        std::snprintf(id, sizeof id, "%06x", (unsigned)be(b.data(), 4));
        Record r = rec("Oil-SonicSmart");
        r.add("id", std::string(id)).add("flags", hexText(&b[4], 1)).add("maybetemp", maybeTemp)
            .add("temperature_C", (145 - 5 * maybeTemp) / 3.0).add("binding_countdown", rebinding ? b[6] : 0)
            .add("depth_cm", rebinding ? 0 : (b[5] & 3) << 8 | b[6]);
        n += one(sink, r);
    }
    return n ? n : why;
}

int watchmanAdvanced(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    const unsigned at = seek(row, {0xaa, 0xaa, 0xaa, 0x2d, 0xd4, 0x0e}, 48);
    if (at >= row.size()) return kRejectNotMine;
    if (at + 48 + 129 > row.size()) return kRejectLength;
    const unsigned start = at + 40;
    const Bytes b = row.extract(start, 136);
    const uint16_t crc = crc16(b.data(), 15, 0x8005, 0);
    const Bytes shifted = row.extract(start + 121, 16);
    if (crc != be(&b[15], 2) && crc != be(shifted.data(), 2)) return kRejectIntegrity;
    const unsigned code = be(&b[1], 2);
    if (code != 0x0401 && code != 0x0106 && code != 0x0101) return kRejectContent;
    char id[16];
    std::snprintf(id, sizeof id, "%08u", (unsigned)be(&b[3], 3));
    std::string version;
    for (int i = 11; i <= 14; i++) {
        if (i > 11) version += ".";
        version += std::to_string(b[i] & 15);
    }
    Record r = rec("Oil-SonicAdv");
    r.add("id", std::string(id)).add("version", version).add("temperature_C", (double)((b[7] - 72) / 2))
        .add("depth_cm", (int)(be(&b[9], 2) & 0xfff)).add("status", hexText(&b[6], 1)).add("mic", "CRC");
    return one(sink, r);
}

int watchmanPlus(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 53) return kRejectLength;
    const Row& row = rows[0];
    int why = kRejectNotMine;
    for (unsigned at = seek(row, {0xff, 0xf0}, 13); at + 53 <= row.size(); at = seek(row, {0xff, 0xf0}, 13, at + 1)) {
        const unsigned p = at + 13;
        auto field = [&](unsigned from, unsigned n) {
            unsigned v = 0;
            for (unsigned i = 0; i < n; i++) v = v << 1 | (unsigned)row.bit(p + from + i);
            return v;
        };
        if (field(8, 2) != 2 || field(18, 2) != 2 || field(28, 2) != 2 || field(38, 2) != 2) { why = kRejectIntegrity; continue; }
        unsigned level = 0;
        for (unsigned i = 0; i < 4; i++) level |= (unsigned)row.bit(p + 30 + i) << i;
        if (level > 10) { why = kRejectContent; continue; }
        const uint32_t joined = field(0, 8) << 16 | field(10, 8) << 8 | field(20, 8);
        const uint32_t turned = reverse32(joined) >> 8;
        std::string id;
        for (int shift = 21; shift >= 0; shift -= 3) id += (char)('0' + ((turned >> shift) & 7));
        Record r = rec("Watchman-Plus");
        r.add("id", id).add("level", level == 10 ? std::string("F") : std::to_string(level)).add("battery_ok", row.bit(p + 37) ? 0 : 1);
        return one(sink, r);
    }
    return why;
}

// ---------------------------------------------------------------- Mueller Hot Rod

int hotRod(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 96) return kRejectLength;
    const Row& row = rows[0];
    const unsigned at = seek(row, {0xfe, 0xb1, 0x00}, 24);
    if (at >= row.size()) return kRejectNotMine;
    if (at + 24 + 72 > row.size()) return kRejectLength;
    const Bytes b = row.extract(at + 24, 72);
    if ((uint8_t)(crc8(b.data(), 8, 0x07, 0) ^ 0x55) != b[8]) return kRejectIntegrity;
    unsigned volume = 0;
    for (int i = 0; i < 7; i++) {
        const unsigned digit = i & 1 ? b[4 + i / 2] & 15u : b[4 + i / 2] >> 4;
        if (digit > 9) return kRejectContent;
        volume = volume * 10 + digit;
    }
    static const char* digits = "0123456789abcdef";
    Record r = rec("Mueller-HotRod");
    r.add("id", hexText(b.data(), 4)).add("volume_gal", volume).add("flag", std::string(1, digits[b[7] & 15])).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Norgo NGE101

int norgo(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const unsigned size = rows[0].size();
    if (size != 55 && size != 56 && size != 71 && size != 72) return kRejectLength;
    Row row = rows[0];
    row.invert();   // a long interval is a one here
    Bytes b = row.extract(0, 72);
    reverseBuffer(b.data(), b.size());   // bytes are sent LSB first
    if (b[0] != 0x5f) return kRejectNotMine;
    const bool longPacket = b[1] & 1;
    if (size < (longPacket ? 71u : 55u)) return kRejectLength;
    const int covered = longPacket ? 6 : 4;   // data bytes after byte 0
    if (xorBytes(&b[1], covered + 1)) return kRejectIntegrity;
    unsigned s = 1, c = 0;
    for (int i = covered; i >= 1; i--)
        for (int k = 7; k >= 0; k--) {
            unsigned next = s >> 1;
            if (s & 1) next ^= 0x4880;
            if (s & 0x100) next ^= 0x2080;
            for (int j = 9; j <= 14; j++)
                if (s >> j & 1) next ^= 0x4000;
            s = next;
            if (b[i] >> k & 1) c ^= s;
        }
    if ((c >> 8) != (b[covered + 2] & 0x7fu)) return kRejectIntegrity;
    Record r = rec("Norgo-NGE101");
    r.add("id", (b[1] >> 4) | (b[2] & 15) << 4).add("channel", ((b[1] >> 1) & 7) + 1);
    if (longPacket) {
        const uint32_t impulses = (uint32_t)(b[2] >> 4) | (uint32_t)b[3] << 4 | (uint32_t)b[4] << 12 | (uint32_t)b[5] << 20 |
                                  (uint32_t)(b[6] & 0x3f) << 28;
        r.add("impulses", impulses).add("battery_ok", b[6] & 0x40 ? 0 : 1);
    } else {
        r.add("gap", (b[2] >> 4) + b[3] * 16 + (b[4] & 0x7f) * 4096);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch16() {
    return {{43, watchmanSonic},     {81, oilStandard}, {83, oilStandard},  {139, norgo},  {188, marlec}, {234, watchmanAdvanced},
            {235, oilSmart},         {255, hotRod},     {285, bm5},         {320, cttTag}, {359, watchmanPlus}};
}

}  // namespace dect2::subghz
