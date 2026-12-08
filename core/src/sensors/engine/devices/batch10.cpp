// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// More tyre pressure sensors. Bytes are numbered from the first decoded bit, MSB first.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string hexText(const uint8_t* d, size_t n) {
    static const char* digits = "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; i++) { s += digits[d[i] >> 4]; s += digits[d[i] & 15]; }
    return s;
}

Record rec(const char* model) {
    Record r;
    r.add("model", model).add("type", "TPMS");
    return r;
}

int one(const RecordSink& sink, const Record& r) {
    sink(r);
    return 1;
}

// calls fn(row, position) at every match of the sync pattern in every row; fn returns records emitted or a Reject
template <class Fn>
int eachSync(BitRows& rows, const Bytes& sync, unsigned bits, Fn fn) {
    int n = 0, why = kRejectNotMine;
    for (unsigned i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        for (unsigned pos = row.find(sync.data(), bits); pos < row.size(); pos = row.find(sync.data(), bits, pos + 1)) {
            const int got = fn(row, pos);
            if (got > 0) n += got; else why = got;
        }
    }
    return n ? n : why;
}

// `count` Manchester decoded bytes from `from`, empty when the row does not hold them
Bytes manchester(const Row& row, unsigned from, unsigned count) {
    Row mc;
    row.manchesterDecode(from, mc, 8 * count);
    return mc.size() < 8 * count ? Bytes() : mc.extract(0, 8 * count);
}

int ford(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    return eachSync(rows, {0xaa, 0xa9}, 16, [&](const Row& row, unsigned pos) -> int {
        if (row.size() - pos < 144) return kRejectLength;
        const Bytes b = manchester(row, pos + 16, 8);
        if (b.empty()) return kRejectLength;
        if ((sumBytes(b.data(), 7) & 0xff) != b[7]) return kRejectIntegrity;
        const int mode = b[6] & 0x4c;
        if ((mode != 0x08 && mode != 0x04 && mode != 0x44) || (b[6] & 0x90)) return kRejectContent;
        const char low[2] = {"0123"[b[6] & 3], 0};
        Record r = rec("Ford");
        r.add("id", hexText(b.data(), 4)).add("pressure_PSI", (b[4] + (b[6] & 0x20 ? 256 : 0)) * 0.25)
            .addIf(!(b[5] & 0x80), "temperature_C", (double)(b[5] - 56)).add("moving", mode == 0x44 ? 1 : 0).add("learn", mode == 0x08 ? 1 : 0)
            .add("code", hexText(&b[4], 3)).add("unknown", "00").add("unknown_3", low).add("mic", "CHECKSUM");
        return one(sink, r);
    });
}

int gearHive(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, {0x25, 0x94}, 16, [&](const Row& row, unsigned pos) -> int {
        if (row.size() - pos < 16 + 72) return kRejectLength;
        const Bytes w = row.extract(pos + 16, 72);
        Bytes p(9);
        p[0] = w[0] ^ 0x94;
        for (unsigned i = 1; i < 9; i++) p[i] = w[i] ^ w[i - 1];
        if ((p[6] & 0x3c) != 0x20 || (p[7] & 0x3f) != 0x35) return kRejectIntegrity;
        const int k = p[1] & 15;
        Record r = rec("Gear-Hive");
        r.add("id", hexText(&p[2], 3)).add("counter", (p[1] >> 4) << 8 | p[0]).add("pressure_kPa", ((p[5] - (80 + 64 * k)) & 0xff) * 6.25)
            .add("temperature_C", (double)(((p[6] & 3) << 2 | p[7] >> 6) + 21)).add("mic", "CHECKSUM");
        return one(sink, r);
    });
}

int gmAftermarket(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 130) return kRejectLength;
    const Bytes b = rows[0].extract(0, 128);
    for (unsigned i = 0; i < 6; i++) if (b[i]) return kRejectNotMine;
    bool any = false;
    for (unsigned i = 6; i < 16; i++) any = any || b[i];
    if (!any) return kRejectContent;
    if ((sumBytes(&b[6], 9) & 0xff) != b[15]) return kRejectIntegrity;
    const int flags = b[6] << 8 | b[7];
    long long id = 0;
    for (unsigned i = 8; i < 13; i++) id = id << 8 | b[i];
    Record r = rec("GM-Aftermarket");
    r.add("id", id).add("flags", flags).add("learn_mode", flags & 0x103 ? 0 : 1).add("battery_ok", flags & 0x20 ? 0 : 1)
        .add("pressure_kPa", b[13] * 2.75).add("temperature_C", (double)(b[14] - 60)).add("mic", "CHECKSUM");
    return one(sink, r);
}

int honda(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Bytes marker = {0xda, 0xe3, 0x54};
    if (rows[0].find(marker.data(), 23) != 0) return kRejectNotMine;
    const Bytes b = manchester(rows[0], 23, 8);
    if (b.empty()) return kRejectLength;
    if (crc8(b.data(), 7, 0x07, 0) != b[7]) return kRejectIntegrity;
    if (b[0] >= 1 && b[0] <= 49) return kRejectContent;
    Record r = rec("Honda-TRW");
    r.add("id", hexText(&b[2], 4)).add("pressure_PSI", b[0] * 0.2).add("temperature_C", b[1] - 50).add("flags", b[6]).add("mic", "CRC");
    return one(sink, r);
}

int hyundaiVdo(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    return eachSync(rows, {0xaa, 0xaa, 0xaa, 0xa9}, 32, [&](const Row& row, unsigned pos) -> int {
        const Bytes b = manchester(row, pos + 32, 10);
        if (b.empty()) return kRejectLength;
        if (crc8(b.data(), 9, 0x07, 0xaa) != b[9]) return kRejectIntegrity;
        Record r = rec("Hyundai-VDO");
        r.add("id", hexText(&b[1], 4)).add("state", b[0]).add("flags", b[5] >> 4).add("repeat", b[5] & 15)
            .add("pressure_kPa", b[6] * 1.375).add("temperature_C", (double)(b[7] - 50)).add("maybe_battery", b[8]).add("mic", "CRC");
        return one(sink, r);
    });
}

// the eight bytes iMars T240 and Jansite TY-468 share; empty, with the reason in `why`, when this is not such a frame
Bytes t240Frame(BitRows& rows, int& why) {
    why = kRejectLength;
    if (rows.size() != 1) return {};
    const Bytes preamble = {0xaa, 0xaa, 0xaa};
    const unsigned pos = rows[0].find(preamble.data(), 24);
    if (pos >= rows[0].size()) { why = kRejectNotMine; return {}; }
    if (rows[0].size() - pos < 160) return {};
    Bytes b = manchester(rows[0], pos + 32, 8);
    if (b.empty()) return {};
    for (uint8_t& v : b) v = (uint8_t)~v;
    if (b[7] != b[0] || (b[0] & 15) != (b[1] & 15)) { why = kRejectIntegrity; return {}; }
    return b;
}

int imarsT240(BitRows& rows, const RecordSink& sink) {
    int why = 0;
    const Bytes b = t240Frame(rows, why);
    if (b.empty()) return why;
    const int s = (b[3] + b[4]) & 0xff;
    if (s != 0x41 && s != 0x3c) return kRejectIntegrity;
    Record r = rec("iMars-T240");
    r.add("code", hexText(b.data(), 7)).add("mic", "CHECKSUM");
    return one(sink, r);
}

int jansiteTy468(BitRows& rows, const RecordSink& sink) {
    int why = 0;
    const Bytes b = t240Frame(rows, why);
    if (b.empty()) return why;
    const int s = (b[3] + b[4]) & 0xff;
    if (s != 0xfb && s != 0x64) return kRejectIntegrity;
    const int tc = s == 0xfb ? 224 : 153, pc = s == 0xfb ? 273 : 201;
    Record r = rec("Jansite-TY468");
    r.add("temperature_C", (double)(tc - ((b[2] + b[5]) & 0xff))).add("pressure_kPa", (pc - ((b[5] + b[6]) & 0xff)) * 2.5)
        .add("code", hexText(b.data(), 7)).add("mic", "CHECKSUM");
    return one(sink, r);
}

// no known check: off unless the user turns it on
int jansite(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    return eachSync(rows, {0xaa, 0xaa, 0xa9}, 24, [&](const Row& row, unsigned pos) -> int {
        const Bytes b = manchester(row, pos + 24, 7);
        if (b.empty()) return kRejectLength;
        Record r = rec("Jansite");
        r.add("id", hexText(b.data(), 4).substr(0, 7)).add("flags", b[3] & 15).add("pressure_kPa", b[4] * 1.7)
            .add("temperature_C", (double)(b[5] - 50)).add("code", hexText(b.data(), 7));
        return one(sink, r);
    });
}

int jansiteSolar(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, {0xa6, 0xa6, 0x5a}, 24, [&](const Row& row, unsigned pos) -> int {
        Bytes b = manchester(row, pos, 11);
        if (b.empty()) return kRejectLength;
        for (uint8_t& v : b) v = (uint8_t)~v;
        if (b[0] != 0xdd || b[1] != 0x33) return kRejectNotMine;
        if (crc16(&b[2], 7, 0x8005, 0) != (b[9] << 8 | b[10])) return kRejectIntegrity;
        Record r = rec("Jansite-Solar");
        r.add("id", hexText(&b[2], 3)).add("flags", b[5]).add("pressure_kPa", b[7] * 1.6).add("temperature_C", (double)(b[6] - 55))
            .add("code", hexText(&b[2], 9)).add("mic", "CRC");
        return one(sink, r);
    });
}

}  // namespace

std::vector<DecoderEntry> batch10() {
    return {{89, ford}, {322, gearHive}, {275, gmAftermarket}, {381, honda}, {186, hyundaiVdo}, {354, imarsT240}, {355, jansiteTy468},
            {123, jansite}, {180, jansiteSolar}};
}

}  // namespace dect2::subghz
