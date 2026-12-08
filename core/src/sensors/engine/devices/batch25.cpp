// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A thermostat, power meters and weather sensors. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string fmt(const char* f, unsigned v) {
    char buf[24];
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

int signExtend(unsigned v, unsigned bits) { return (v >> (bits - 1)) & 1 ? (int)v - (1 << bits) : (int)v; }

unsigned msbFirst(const Row& r, unsigned from, unsigned count) {
    unsigned v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (unsigned)r.bit(from + i);
    return v;
}

unsigned lsbFirst(const Row& r, unsigned from, unsigned count) {
    unsigned v = 0;
    for (unsigned i = 0; i < count; i++) v |= (unsigned)r.bit(from + i) << i;
    return v;
}

int celsia(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[8] = {0xcc, 0xcc, 0xcc, 0xcc, 0x55, 0x55, 0x55, 0x55};
    if (rows.size() != 1 || rows[0].size() < 144) return kRejectLength;
    const Row& row = rows[0];
    const unsigned pos = row.find(sync, 64);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 64 + 132 > row.size()) return kRejectLength;
    Row bits;
    const Bytes& raw = row.bytes();
    for (size_t i = (pos + 64) / 8; i < raw.size() && raw[i] != 0xf0; i++) {
        if (raw[i] == 0x55) bits.pushBits(0, 2);
        else if (raw[i] == 0x5a) bits.pushBits(1, 2);
        else if (raw[i] == 0xa5) bits.pushBits(2, 2);
        else if (raw[i] == 0xaa) bits.pushBits(3, 2);
    }
    if (bits.size() < 32) return kRejectLength;
    const unsigned type = bits.byteAt(16);
    if (type != 0xf0 && type != 0x00) return kRejectContent;
    const unsigned n = type == 0xf0 ? 5 : 4;
    if (bits.size() < 8 * n) return kRejectLength;
    const Bytes b = bits.extract(0, 8 * n);
    if (crc8(b.data(), n, 0x31, 0xd7)) return kRejectIntegrity;
    Record r = rec("Celsia-CZC1");
    r.add("id", fmt("%x", b[0] << 8 | b[1]));
    if (type == 0xf0) r.add("heat", reverse8(b[3]));
    r.add("mic", "CRC");
    return one(sink, r);
}

int clipsal(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 350 || rows[0].size() > 450) return kRejectLength;
    const Row& raw = rows[0];
    if (raw.byteAt(0) != 0xb0 || raw.byteAt(8) || raw.byteAt(16)) return kRejectNotMine;
    Row bits;
    int prev = 0;
    unsigned i = 0;
    while (i + 3 < raw.size()) {
        if (!raw.bit(i) && !raw.bit(i + 1)) {
            bits.push(prev);
            i += 2;
        } else if (!raw.bit(i) && raw.bit(i + 1) && raw.bit(i + 2)) {
            prev ^= 1;
            bits.push(prev);
            i += 3;
        } else if (i == 0) {
            i = 1;
        } else {
            return kRejectContent;
        }
    }
    if (bits.size() < 168) return kRejectLength;
    for (unsigned k = 0; k < 83; k++) if (bits.bit(k) != bits.bit(85 + k)) return kRejectIntegrity;
    Record r = rec("Clipsal-CMR113");
    r.add("current_1_A", lsbFirst(bits, 36, 10) * 0.1).add("current_2_A", lsbFirst(bits, 46, 10) * 0.1)
        .add("current_3_A", lsbFirst(bits, 56, 10) * 0.1);
    return one(sink, r);
}

int companion(BitRows& rows, const RecordSink& sink) {
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() != 14 || rows.countEqual(k) < 3) continue;
        Row r14 = rows[k];
        r14.invert();
        unsigned ones = 0;
        for (unsigned i = 0; i < 14; i++) ones += (unsigned)r14.bit(i);
        if (r14.bit(5) || !(ones & 1)) return kRejectIntegrity;
        const unsigned d = lsbFirst(r14, 0, 5);
        const unsigned w = (unsigned)(r14.bit(8) | r14.bit(9) << 1 | r14.bit(10) << 2 | r14.bit(11) << 3 | r14.bit(6) << 4 |
                                      r14.bit(7) << 5 | r14.bit(12) << 6);
        if (d < 10 || d > 19 || w < 11 || w > 111) return kRejectContent;
        Record r = rec("Companion-WTR001");
        r.add("temperature_C", w + (d - 10) * 0.1 - 41).add("mic", "PARITY");
        return one(sink, r);
    }
    return kRejectLength;
}

int cotechRain(BitRows& rows, const RecordSink& sink) {
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() != 60 || rows.countEqual(k) < 8) continue;
        if (msbFirst(row, 0, 12) != 0xab8) return kRejectNotMine;
        if (msbFirst(row, 24, 24)) return kRejectContent;
        Record r = rec("Cotech-367900");
        r.add("id", fmt("%04x", msbFirst(row, 0, 16))).add("temperature_C", signExtend(msbFirst(row, 12, 12), 12) * 0.1)
            .add("rain_raw", msbFirst(row, 48, 12));
        return one(sink, r);
    }
    return kRejectLength;
}

int cotechStation(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[2] = {0x01, 0x40};
    if (rows.empty() || rows.size() > 2) return kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() < 112) continue;
        const unsigned pos = row.find(sync, 12);
        if (pos >= row.size() || pos + 12 + 112 > row.size()) continue;
        const Bytes b = row.extract(pos + 12, 112);
        if (crc8(b.data(), 14, 0x31, 0xc0)) return kRejectIntegrity;
        const bool light = b[12] <= 150;
        Record r = rec("Cotech-367959");
        r.add("id", (b[0] & 15) << 4 | b[1] >> 4).add("battery_ok", b[1] & 8 ? 0 : 1)
            .add("temperature_F", (((b[7] & 15) << 8 | b[8]) - 400) * 0.1).add("humidity", b[9])
            .add("rain_mm", ((b[5] & 15) << 8 | b[6]) * 0.1).add("wind_dir_deg", (b[1] & 4) << 6 | b[4])
            .add("wind_avg_m_s", ((b[1] & 1) << 8 | b[2]) * 0.1).add("wind_max_m_s", ((b[1] & 2) << 7 | b[3]) * 0.1)
            .addIf(light, "light_lux", (b[7] >> 7) << 16 | b[10] << 8 | b[11]).addIf(light, "uvi", b[12] * 0.1).add("mic", "CRC");
        return one(sink, r);
    }
    return kRejectNotMine;
}

int cotechWind(BitRows& rows, const RecordSink& sink) {
    int why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        for (unsigned at = 0; at + 72 <= row.size(); at++) {
            why = kRejectNotMine;
            if (row.byteAt(at) != 0x14 || row.byteAt(at + 48) != 0xff || row.byteAt(at + 56) != 0xff) continue;
            const Bytes b = row.extract(at, 72);
            if (crc8(b.data(), 9, 0x31, 0xc0)) continue;
            Record r = rec("Cotech-FT0203");
            r.add("id", b[1] << 3 | b[2] >> 5).add("battery_ok", (b[2] >> 4) & 1).add("wind_dir_deg", (b[2] & 4) << 6 | b[5])
                .add("wind_avg_m_s", ((b[2] & 1) << 8 | b[3]) * 0.1).add("wind_max_m_s", ((b[2] & 2) << 7 | b[4]) * 0.1)
                .add("mic", "CRC");
            return one(sink, r);
        }
    }
    return why;
}

int digitech(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync = 0x5f;
    Bytes first;
    int good = 0, why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() < 48) continue;
        for (unsigned at = row.find(&sync, 8); at + 48 <= row.size(); at = row.find(&sync, 8, at + 48)) {
            const Bytes b = row.extract(at, 48);
            if (xorBytes(b.data(), 6)) { why = kRejectIntegrity; continue; }
            if (!good++) first = b;
        }
    }
    if (!good) return why;
    // 12 temperature bits and 8 humidity bits, both sent lowest bit first
    const int t = reverse8(first[2]) | reverse8((uint8_t)(first[3] & 0xf0)) << 8;
    Record r = rec("Digitech-XC0324");
    r.add("id", fmt("%02X", first[1])).add("temperature_C", (t - 400) * 0.1).add("humidity", reverse8(first[4]))
        .add("mic", "CHECKSUM").add("message_num", good);
    return one(sink, r);
}

int ecodhome(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[4] = {0xaa, 0xaa, 0x2d, 0xd4};
    if (rows.size() != 1 || rows[0].size() < 128) return kRejectLength;
    const Row& row = rows[0];
    const unsigned pos = row.find(sync, 32);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 32 + 96 >= row.size()) return kRejectLength;
    const Bytes b = row.extract(pos + 32, 96);
    const uint32_t id = (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3];
    const unsigned type = (unsigned)(b[4] << 8 | b[5]);
    const bool socket = type == 0x7700;
    if (socket) {
        if (b[11] != (sumBytes(b.data(), 11) & 0xff) || b[10] != 0x53) return kRejectIntegrity;
    } else {
        if (b[9] != ((sumBytes(b.data(), 9) + 0x35) & 0xff) || b[10] != 0x55 || b[11]) return kRejectIntegrity;
    }
    Record r = rec(socket ? "EcoDHOME-SmartSocket" : "EcoDHOME-Transmitter");
    r.add("id", fmt("%08x", id)).add("message_type", fmt("%04x", type));
    if (socket) {
        const unsigned sub = (unsigned)(b[6] << 8 | b[7]);
        r.add("message_subtype", fmt("%04x", sub)).addIf(sub == 0x414b, "power_W", (double)(b[9] << 8 | b[8]))
            .add("raw", fmt("%06x", b[8] << 8 | b[9]));
    } else {
        const unsigned power = (unsigned)(((b[7] - 0x33) & 0xff) << 8 | ((b[6] - 0x33) & 0xff));
        r.addIf(type == 0x3eb3, "power_W", (double)power).add("raw", fmt("%06x", b[6] << 16 | b[7] << 8 | b[8]));
    }
    r.add("mic", "CHECKSUM");
    return one(sink, r);
}

int efth800(BitRows& rows, const RecordSink& sink) {
    BitRows in = rows;
    in.invert();
    std::string clock;
    const int c = in.findRepeated(2, 65);
    if (c > 0) {
        const Bytes b = in[c].extract(0, 64);
        if (!crc8(b.data(), 8, 0x31, 0)) {
            char text[32];
            snprintf(text, sizeof text, "%04d-%02d-%02dT%02d:%02d:%02d", 2000 + (b[5] >> 1), b[6] & 15, (b[5] & 1) << 4 | b[6] >> 4,
                     b[2] & 0x1f, b[3] & 0x3f, b[4] & 0x3f);
            clock = text;
        }
    }
    for (unsigned k = 0; k < in.size(); k++) {
        if (in[k].size() < 48 || in[k].size() > 49 || in.countEqual(k) < 2) continue;
        const Bytes b = in[k].extract(0, 48);
        if (!b[0] && !b[1] && !b[2] && !b[4]) return kRejectContent;
        if (crc8(b.data(), 6, 0x31, 0)) return kRejectIntegrity;
        Record r = rec("Eurochron-EFTH800");
        r.add("id", (b[0] & 15) << 8 | b[1]).add("channel", ((b[0] >> 4) & 7) + 1).add("battery_ok", b[2] & 0x80 ? 0 : 1)
            .add("temperature_C", signExtend((b[2] & 0x3f) << 4 | b[3] >> 4, 10) * 0.1)
            .add("humidity", (b[4] >> 4) * 10 + (b[4] & 15)).add("mic", "CRC").addIf(!clock.empty(), "radio_clock", clock);
        return one(sink, r);
    }
    return kRejectLength;
}

}  // namespace

std::vector<DecoderEntry> batch25() {
    return {{120, digitech}, {126, companion}, {152, efth800}, {153, cotechStation}, {174, ecodhome}, {193, clipsal},
            {243, celsia}, {369, cotechWind}, {382, cotechRain}};
}

}  // namespace dect2::subghz
