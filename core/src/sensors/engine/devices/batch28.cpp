// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Barbecue thermometers and weather sensors. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cmath>
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string fmt(const char* f, unsigned v) {
    char buf[16];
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

int signed12(unsigned v) { return v & 0x800 ? (int)v - 0x1000 : (int)v; }

int maverickEt73(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(3, 48);
    if (k < 0 || rows[(unsigned)k].size() != 48) return kRejectLength;
    const Bytes b = rows[(unsigned)k].extract(0, 48);
    const uint32_t head = (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | b[2] << 8 | b[3];
    if (head == 0 || head == 0xffffffffu) return kRejectContent;
    Record r = rec("Maverick-ET73");
    r.add("id", b[0]).add("temperature_1_C", signed12(b[1] << 4 | b[2] >> 4) / 10.0)
        .add("temperature_2_C", signed12((b[2] & 15) << 8 | b[3]) / 10.0);
    return one(sink, r);
}

// the state nibble, two 10-bit temperatures and the check word of the ET-73x and XR-30
int maverickRecord(const char* model, const uint8_t* m, unsigned check, uint16_t key, unsigned normal, unsigned init,
                   const RecordSink& sink) {
    const unsigned state = m[0] >> 4;
    Record r = rec(model);
    r.add("id", lfsrDigest16(m, 3, 0x8810, key) ^ check)
        .add("status", state == normal ? "default" : state == init ? "init" : "unknown")
        .add("temperature_1_C", (double)(((m[0] & 15) << 6 | m[1] >> 2) - 532))
        .add("temperature_2_C", (double)(((m[1] & 3) << 8 | m[2]) - 532));
    return one(sink, r);
}

int maverickEt73x(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 104) return kRejectLength;
    const Row& row = rows[0];
    if (row.byteAt(0) != 0x55 || row.byteAt(8) != 0x66 || row.byteAt(16) != 0x6a) return kRejectNotMine;
    Row bits;
    row.manchesterDecode(0, bits);
    if (bits.size() < 52) return kRejectLength;
    const Bytes m = bits.extract(12, 24);
    const unsigned check = (unsigned)(bits.byteAt(36) << 8 | bits.byteAt(44));
    return maverickRecord("Maverick-ET73x", m.data(), check, 0xdd38, 2, 7, sink);
}

int maverickXr30(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 104) return kRejectLength;
    const unsigned first = rows[0].byteAt(0);
    if (first != 0x55 && first != 0xaa) return kRejectNotMine;
    const Bytes b = rows[0].extract(first == 0x55 ? 7 : 8, 96);
    static const uint8_t head[7] = {0xaa, 0xaa, 0xaa, 0xd3, 0x91, 0xd3, 0x91};
    for (unsigned i = 0; i < 7; i++) if (b[i] != head[i]) return kRejectNotMine;
    return maverickRecord("Maverick-XR30", &b[7], (unsigned)(b[10] << 8 | b[11]), 0x0d42, 0, 5, sink);
}

int maverickXr50(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t sync[4] = {0xd2, 0xaa, 0x2d, 0xd4};
    const unsigned p = rows[0].find(sync, 32);
    if (p >= rows[0].size()) return kRejectNotMine;
    if (rows[0].size() - p < 184) return kRejectLength;
    const Bytes b = rows[0].extract(p + 32, 184);
    if (crc8(b.data(), 23, 0x31, 0)) return kRejectIntegrity;
    Record r = rec("Maverick-XR50");
    r.add("id", fmt("%04x", (unsigned)(b[0] << 8 | b[1])));
    for (unsigned n = 0; n < 4; n++) {
        const uint8_t* x = &b[2 + 5 * n];
        const int t = (x[0] & 15) << 8 | x[1];
        const std::string i = std::to_string(n + 1);
        r.add("probe_" + i + "_flags", fmt("%x", x[0] >> 4))
            .addIf(t != 0, "temperature_" + i + "_C", (t - 500) / 10.0)
            .add("setpoint_high_" + i + "_C", ((x[2] << 4 | x[3] >> 4) - 500) / 10.0)
            .add("setpoint_low_" + i + "_C", (((x[3] & 15) << 8 | x[4]) - 500) / 10.0);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int mebus(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 13) return kRejectLength;
    const Row& row = rows[1];
    const Bytes b = row.extract(0, 40);
    if (rows[0].byteAt(0) || !b[4] || !(b[0] & 0x60) || b[3] != rows[5].byteAt(24) || b[4] != rows[12].byteAt(32))
        return kRejectNotMine;
    Record r = rec("Mebus-433");
    r.add("id", b[0] & 0x1f).add("channel", (b[1] >> 4 & 3) + 1).add("battery_ok", b[1] >> 7).add("unknown1", b[1] >> 6 & 1)
        .add("unknown2", b[3] >> 4).add("temperature_C", signed12((b[1] & 15) << 8 | b[2]) / 10.0)
        .add("humidity", (b[3] & 15) << 4 | b[4] >> 4);
    return one(sink, r);
}

int missil(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(5, 40);
    if (k < 0 || rows[(unsigned)k].size() != 40 || !rows[0].empty()) return kRejectLength;
    const Bytes b = rows[(unsigned)k].extract(0, 40);
    if ((b[4] & 15) != 15) return kRejectNotMine;
    const unsigned a = b[2] << 4 | b[3] >> 4, w = (b[3] & 15) << 4 | b[4] >> 4;
    Record r = rec("Missil-ML0757");
    r.add("id", b[0]).add("battery_ok", b[1] & 0x80 ? 0 : 1);
    if (b[1] & 4) {
        const double wind = w == 0 ? 0.0 : w == 0x80 ? 1.4 : w == 0xc0 ? 2.8 : (w + 2) * 1.4;
        r.add("rain_mm", a * 0.45).add("wind_avg_km_h", wind);
    } else {
        r.add("temperature_C", signed12(a) / 10.0);
    }
    return one(sink, r);
}

int netatmo(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t sync[4] = {0xaa, 0xaa, 0xe7, 0x12};
    const unsigned p = row.find(sync, 32);
    if (p >= row.size()) return kRejectNotMine;
    const unsigned length = row.byteAt(p + 32);
    if (length < 6 || p + 32 + 8 * (length + 3) > row.size()) return kRejectLength;
    const Bytes b = row.extract(p + 32, 8 * (length + 3));
    if (crc16(b.data(), length + 1, 0x8005, 0xffff) != (b[length + 1] << 8 | b[length + 2])) return kRejectIntegrity;
    auto word = [&](unsigned i) { return (int)(int16_t)(b[i] | b[i + 1] << 8); };
    const bool th = length == 0x19, wind = length == 0x31;
    char id[12];
    snprintf(id, sizeof id, "%02x%02x%02x%02x", b[1], b[2], b[3], b[4]);
    Record r = rec(wind ? "NetAtmo-Wind" : th || length == 6 ? "NetAtmo-TH" : "NetAtmo-THW");
    r.add("id", id);
    if (th) r.add("battery_mV", 2 * (b[7] | b[8] << 8));
    if (wind) r.add("battery_mV", b[7] | b[8] << 8);
    r.add("signal_dB", (int)(int8_t)b[6]);
    if (th) r.add("temperature_C", word(22) / 10.0).add("humidity", b[25]);
    if (wind) {
        const int a = word(25), c = word(27), d = word(29), e = word(31);
        const double x = a + c, y = d + e;
        const double deg = std::atan2(y, x) * 180.0 / 3.14159265358979323846;
        r.add("raw_a_315", a).add("raw_b_315", c).add("raw_c_045", d).add("raw_d_045", e)
            .add("wind_spd_km_h", std::sqrt(x * x + y * y) * 0.05).add("wind_dir_deg", (int)(deg + 315) % 360);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int opusXt300(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() != 48) continue;
        const Bytes b = rows[k].extract(0, 48);
        if (!(b[0] | b[1] | b[2] | b[3]) || (b[0] != 0xff && ((b[1] | 1) & 0xfd) == 0x55)) {
            why = kRejectNotMine;
            continue;
        }
        const unsigned s = sumBytes(&b[1], 4) & 0xff;
        if (s && s != b[5]) {
            why = kRejectIntegrity;
            continue;
        }
        const int t = b[3] - 40;
        if (t > 100 || b[2] > 101) {
            why = kRejectContent;
            continue;
        }
        Record r = rec("Opus-XT300");
        r.add("channel", b[1] & 3).add("temperature_C", (double)t).add("moisture", b[2]).add("mic", "CHECKSUM");
        n += one(sink, r);
    }
    return n ? n : why;
}

int oria(BitRows& rows, const RecordSink& sink) {
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() != 227) continue;
        Row row = rows[k];
        if (row.byteAt(0) != 0xaa || row.byteAt(8) != 0xaa || row.byteAt(16) != 0xaa || row.byteAt(216) != 0x69)
            return kRejectNotMine;
        row.invert();
        Row bits;
        row.manchesterDecode(0, bits);
        if (bits.size() < 96) return kRejectLength;
        auto reversed = [&](unsigned i) { return (unsigned)(reverse8(bits.byteAt(4 * i) & 0xf0) & 15); };
        unsigned sum = 0;
        for (unsigned i = 7; i <= 21; i++) sum += reversed(i);
        if ((sum & 0xff) != reversed(22) + 16 * reversed(23)) return kRejectIntegrity;
        Bytes b = bits.extract(0, 96);
        reverseBuffer(b.data(), b.size());
        const double t = (b[8] >> 4) * 10 + (b[8] & 15) + (b[7] >> 4) / 10.0;
        Record r = rec("Oria-WA150KM");
        r.add("id", b[6]).add("channel", (b[5] >> 4) + 1).add("temperature", b[9] & 8 ? -t : t).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return kRejectLength;
}

}  // namespace

std::vector<DecoderEntry> batch28() {
    return {{13, mebus}, {71, maverickEt73x}, {114, maverickEt73}, {121, opusXt300}, {157, missil}, {220, maverickXr30},
            {281, maverickXr50}, {288, oria}, {336, netatmo}};
}

}  // namespace dect2::subghz
