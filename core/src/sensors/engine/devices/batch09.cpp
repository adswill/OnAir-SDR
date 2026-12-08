// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tyre pressure sensors. Bytes are numbered from the first bit after the sync, MSB first.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>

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

int abarth(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    return eachSync(rows, {0xaa, 0xaa, 0xa9}, 24, [&](const Row& row, unsigned pos) -> int {
        const bool tg1c = row.size() >= 151 && row.size() <= 209;
        const bool q85 = row.size() >= 211 && row.size() <= 399;
        if (!tg1c && !q85) return kRejectLength;
        const Bytes b = manchester(row, pos + 24, q85 ? 12 : 9);
        if (b.empty()) return kRejectLength;
        if (xorBytes(b.data(), 9)) return kRejectIntegrity;
        if (q85 && crc16(b.data(), 10, 0x1021, 0xffff) != (b[10] | b[11] << 8)) return kRejectIntegrity;
        const int t = b[6] - (q85 ? 55 : 50);
        if (q85 ? (t < -20 || t > 80) : (t < -50 || t > 125)) return kRejectContent;
        Record r = rec(q85 ? "Shenzhen-EGQQ85" : "Abarth-124Spider");
        r.add("id", hexText(b.data(), 4)).add("flags", hexText(&b[4], 1)).add("pressure_kPa", b[5] * (q85 ? 3.0 : 1.38))
            .add("temperature_C", (double)t).add("status", b[7]).add("mic", q85 ? "CRC" : "CHECKSUM");
        return one(sink, r);
    });
}

int airpuxem(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    return eachSync(rows, {0xaa, 0xaa, 0xa9}, 24, [&](const Row& row, unsigned pos) -> int {
        Row mc;
        row.manchesterDecode(pos + 24, mc, 88);
        if (mc.size() < 84) return kRejectLength;
        if (mc.extract(0, 4)[0] != 0x50) return kRejectNotMine;
        const Bytes b = mc.extract(4, 80);
        if (crc8(b.data(), 8, 0x2f, 0xaa) != b[8]) return kRejectIntegrity;
        const int raw = ((b[4] >> 3) & 1) << 9 | (b[4] >> 7) << 8 | b[5];
        const Bytes all = mc.extract(0, 88);
        Record r = rec("Airpuxem-TYH11EU6ZQ");
        r.add("id", hexText(b.data(), 4)).add("position", b[4] & 7).add("flags", (b[4] >> 4) & 7).add("pressure_kPa", (double)(raw - 100))
            .add("temperature_C", (double)(int8_t)b[6]).add("battery_V", b[7] * 0.02).add("code", hexText(all.data(), 11)).add("mic", "CRC");
        return one(sink, r);
    });
}

int ave(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, {0xcc, 0xcc, 0xcc, 0xcd}, 32, [&](const Row& row, unsigned pos) -> int {
        Row dm;
        row.diffManchesterDecode(pos + 32, dm, 64);
        if (dm.size() < 64) return kRejectLength;
        const Bytes b = dm.extract(0, 64);
        if (crc8(b.data(), 7, 0x31, 0xff) != b[7]) return kRejectIntegrity;
        static const double offset[4] = {47, 0, 18.2, 0}, scale[4] = {2.352, 2.352, 5.491, 5.491};
        const int mode = b[6] >> 6, batt = (b[6] >> 3) & 7;
        Record r = rec("AVE");
        r.add("id", hexText(b.data(), 4)).add("mode", mode).add("pressure_kPa", (b[4] - offset[mode]) * scale[mode])
            .add("temperature_C", (double)(b[5] - 50)).add("battery_ok", batt != 7 ? 1 : 0)
            .add("battery_pct", batt == 7 ? 25 : batt == 6 ? 75 : 100).add("flags", b[6] & 7).add("mic", "CRC");
        return one(sink, r);
    });
}

// BMW Gen4/Gen5 and the Audi pressure alert
int bmwGen45(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    return eachSync(rows, {0xaa, 0x59}, 16, [&](const Row& row, unsigned pos) -> int {
        Row mc;
        row.manchesterDecode(pos + 16, mc, 88);
        if (mc.size() < 64) return kRejectLength;
        mc.invert();
        const bool bmw = mc.size() == 88;
        const unsigned len = bmw ? 11 : 8;
        const Bytes b = mc.extract(0, 8 * len);
        if (crc8(b.data(), len - 1, 0x2f, 0xaa) != b[len - 1]) return kRejectIntegrity;
        Record r = rec(bmw ? "BMW-GEN5" : "Audi-PressureAlert");
        r.addIf(!bmw, "alert", "Alert Pressure increase/decrease !").add("brand", b[0]).add("id", hexText(&b[1], 4))
            .add("pressure_kPa", b[5] * 2.45).add("temperature_C", (double)(b[6] - 52));
        if (bmw) r.add("flags1", b[7]).add("flags2", b[8]).add("flags3", b[9]);
        r.add("msg", hexText(b.data(), len)).add("mic", "CRC");
        return one(sink, r);
    });
}

// BMW Gen2/Gen3
int bmwGen23(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    return eachSync(rows, {0xcc, 0xcd}, 16, [&](const Row& row, unsigned pos) -> int {
        Row dm;
        row.diffManchesterDecode(pos + 16, dm, 88);
        if (dm.size() < 80) return kRejectLength;
        const bool gen3 = dm.size() == 88;
        const unsigned len = gen3 ? 11 : 10;
        const Bytes b = dm.extract(0, 8 * len);
        if (crc16(b.data(), len - 2, 0x1021, 0) != (b[len - 2] << 8 | b[len - 1])) return kRejectIntegrity;
        const uint32_t id = (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3];
        Record r = rec(gen3 ? "BMW-GEN3" : "BMW-GEN2");
        r.add("id", id).add("uid", std::to_string(id)).add("pressure_kPa", (b[4] - 43) * 2.5).add("temperature_C", (double)(b[5] - 40))
            .add("flags1", b[6]).add("flags2", b[7]).addIf(gen3, "flags3", b[8]).add("msg", hexText(b.data(), len)).add("mic", "CRC");
        return one(sink, r);
    });
}

int citroen(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    return eachSync(rows, {0xaa, 0xa9}, 16, [&](const Row& row, unsigned pos) -> int {
        if (row.size() - pos < 178) return kRejectLength;
        const Bytes b = manchester(row, pos + 16, 10);
        if (b.empty()) return kRejectLength;
        if (xorBytes(&b[1], 9)) return kRejectIntegrity;
        if (!b[6] || !b[7]) return kRejectContent;
        Record r = rec("Citroen");
        r.add("id", hexText(&b[1], 4)).add("state", hexText(b.data(), 1)).add("flags", b[5] >> 4).add("repeat", b[5] & 15)
            .add("pressure_kPa", b[6] * 1.364).add("temperature_C", (double)(b[7] - 50)).add("maybe_battery", b[8]).add("mic", "CHECKSUM");
        return one(sink, r);
    });
}

int eeztire(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 80) return kRejectLength;
    rows.invert();
    const Bytes all = rows[0].extract(0, 80);
    if (all[0] != 0xff || all[1] != 0xff) return kRejectNotMine;
    const uint8_t* d = &all[3];
    unsigned sum = sumBytes(d, 7);
    if (sum > 255) sum |= 0x80;
    if ((sum & 0xff) != all[2]) return kRejectIntegrity;
    const bool inflate = d[5] & 0x20, fast = d[5] & 0x10;
    Record r = rec("EezTire-E618");
    r.add("id", hexText(d, 3)).add("battery_ok", d[5] & 0x80 ? 0 : 1).add("pressure_kPa", ((d[6] & 1) << 8 | d[3]) * 2.5)
        .add("temperature_C", (double)(d[4] - 50)).add("flags", hexText(d + 5, 2)).add("fast_leak", fast && !inflate ? 1 : 0)
        .add("inflate", inflate ? 1 : 0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int elantra(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, {0x71, 0x55}, 16, [&](const Row& row, unsigned pos) -> int {
        const Bytes b = manchester(row, pos + 16, 8);
        if (b.empty()) return kRejectLength;
        if (crc8(b.data(), 7, 0x07, 0) != b[7]) return kRejectIntegrity;
        char flags[3];
        snprintf(flags, sizeof flags, "%x", b[6]);
        Record r = rec("Elantra2012");
        r.add("id", hexText(&b[2], 4)).add("pressure_kPa", (double)(b[0] + 60)).add("temperature_C", (double)(b[1] - 50))
            .add("battery_ok", b[6] & 2 ? 0 : 1).add("triggered", b[6] & 1).add("storage", (b[6] >> 2) & 1).add("flags", flags).add("mic", "CRC");
        return one(sink, r);
    });
}

}  // namespace

std::vector<DecoderEntry> batch09() {
    return {{156, abarth}, {295, airpuxem}, {208, ave}, {252, bmwGen45}, {257, bmwGen23}, {82, citroen}, {241, eeztire}, {140, elantra}};
}

}  // namespace dect2::subghz
