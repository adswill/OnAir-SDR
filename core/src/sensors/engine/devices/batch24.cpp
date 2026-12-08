// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Meat and barbecue thermometers, rain gauges, thermo-hygrometers and loggers. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>
#include <initializer_list>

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

int basicsMeat(BitRows& rows, const RecordSink& sink) {
    static const uint8_t pattern[3] = {0x55, 0xaa, 0xaa};
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() < 90 || row.size() > 120 || rows.countEqual(k) < 4) continue;
        const unsigned pos = row.find(pattern, 24);
        if (pos >= row.size() || pos < 72) return kRejectNotMine;
        Row bits;
        row.manchesterDecode(pos - 72, bits, 48);
        if (bits.size() < 48) return kRejectContent;
        bits.invert();   // here the pair 10 is a one
        const Bytes b = bits.extract(0, 48);
        const unsigned degrees = ((b[3] >> 4) * 10 + (b[3] & 15)) * 10 + (b[4] >> 4);
        Record r = rec("Basics-Meat");
        r.add("id", b[0]).add("temperature_C", (double)degrees);
        return one(sink, r);
    }
    return kRejectLength;
}

int archos(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[6] = {0xaa, 0xaa, 0xd3, 0x91, 0xd3, 0x91};
    static const uint8_t key[16] = {0x19, 0xf8, 0x28, 0x30, 0x6d, 0x0c, 0x94, 0x54, 0x22, 0xf2, 0x37, 0xc9, 0x66, 0xa3, 0x97, 0x57};
    if (rows.size() != 1 || rows[0].size() < 96) return kRejectLength;
    const Row& row = rows[0];
    const unsigned pos = row.find(sync, 48);
    if (pos >= row.size()) return kRejectNotMine;
    const unsigned start = pos + 48;
    const unsigned len = row.byteAt(start);
    if (len > 60 || len < 5 || start + 8 * (len + 3) > row.size()) return kRejectLength;
    const Bytes c = row.extract(start, 8 * (len + 3));
    if (crc16(c.data(), len + 1, 0x8005, 0xffff) != (c[len + 1] << 8 | c[len + 2])) return kRejectIntegrity;
    Bytes p(len);
    for (unsigned i = 0; i < len; i++) p[i] = (uint8_t)(c[i + 1] ^ (i ? c[i] : 0) ^ key[i % 16]);
    const uint32_t id = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    Record r = rec("Archos-TBH");
    r.add("id", fmt("%08X", id));
    switch (p[4]) {
    case 1: {
        if (len < 15) return kRejectLength;
        Bytes check;
        check.push_back((uint8_t)(len - 4));
        check.insert(check.end(), p.begin() + 5, p.end() - 1);
        if (crc8(check.data(), check.size(), 0x07, 0) != p[len - 1]) return kRejectIntegrity;
        r.add("power_idx", p[6] << 16 | p[7] << 8 | p[8]).add("power_max", p[12] << 8 | p[13])
            .add("timestamp", (p[9] << 16 | p[10] << 8 | p[11]) / 8);
        break;
    }
    case 2:
        if (len < 8) return kRejectLength;
        r.add("temperature_C", (p[5] + 256 * p[6] - 2732) * 0.1).add("humidity", p[7]);
        break;
    case 3:
        if (len < 6) return kRejectLength;
        r.add("battery_ok", p[5] * 0.01);
        break;
    case 4:
        r.add("battery_ok", 0);
        break;
    default:
        return kRejectContent;
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int arexx(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[3] = {0xaa, 0xaa, 0x55};
    if (rows.size() != 1 || rows[0].size() < 64 || rows[0].size() > 140) return kRejectLength;
    Row row = rows[0];
    row.invert();
    const unsigned pos = row.find(sync, 24);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 24 + 64 > row.size()) return kRejectLength;
    const Bytes b = row.extract(pos + 24, 64);
    const unsigned len = b[0];
    if (len < 1 || len > 7) return kRejectContent;
    if (crc8Reflected(b.data(), len, 0x31, 0) != b[len]) return kRejectIntegrity;
    uint32_t id = (uint32_t)(b[1] | b[2] << 8);
    unsigned raw = (unsigned)(b[3] << 8 | b[4]);
    if (len == 7) {
        id |= (uint32_t)b[3] << 16;
        raw = (unsigned)(b[5] << 8 | b[6]);
    }
    const int s = signExtend(raw, 16);
    const double humidity = -2.0468 + 0.0367 * s - 0.0000015955 * s * s;
    bool haveT = false, haveH = false;
    double t = 0;
    if (len == 5 && (id >> 12) == 2) {
        haveT = true;
        t = s / 128.0;
    } else if ((len == 5 && (id >> 12) == 4) || len == 7) {
        if (id & 1) haveH = true;
        else {
            haveT = true;
            t = raw * 0.01 - 40;
        }
    } else if (len == 6) {
        haveT = true;
        t = signExtend(raw & 0x1fff, 13) / 16;   // whole degrees, towards zero
    }
    Record r = rec("Arexx-ML");
    r.add("id", fmt("%06x", id)).addIf(haveT, "temperature_C", t).addIf(len == 6, "temperature_alert", fmt("%x", raw >> 13))
        .addIf(haveH, "humidity", humidity).add("sensor_raw", fmt("%04x", raw)).add("mic", "CRC");
    return one(sink, r);
}

int atech(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 2 || rows[1].size() < 58) return kRejectLength;
    Row bits;
    unsigned run = 0;
    for (unsigned i = 0; i < rows[1].size(); i++) {
        if (rows[1].bit(i)) {
            run++;
            continue;
        }
        if (run == 1) bits.push(0);
        else if (run == 3) bits.push(1);
        run = 0;
    }
    if (bits.size() < 28) return kRejectLength;
    unsigned n[7], x = 0;
    for (unsigned i = 0; i < 7; i++) {
        n[i] = bits.byteAt(4 * i) >> 4;
        x ^= n[i];
    }
    if (x) return kRejectIntegrity;
    const double t = (n[3] * 100 + n[4] * 10 + n[5]) * 0.1;
    Record r = rec("Atech-WS308");
    r.add("id", n[0] << 4 | n[1]).add("temperature_C", n[2] & 2 ? -t : t).add("mic", "CHECKSUM");
    return one(sink, r);
}

int baldrRain(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(3, 36);
    if (k < 0 || rows[k].size() > 37) return kRejectLength;
    const Bytes b = rows[k].extract(0, 40);
    if ((!b[0] && !b[2] && !b[3]) || (b[0] == 0xff && b[2] == 0xff && b[3] == 0xff)) return kRejectContent;
    const uint32_t rain = (uint32_t)(b[2] << 12 | b[3] << 4 | b[4] >> 4);
    Record r = rec("Baldr-Rain");
    r.add("id", fmt("%03x", b[0] << 4 | b[1] >> 4)).add("flags", fmt("%x", b[1] & 15)).add("rain_in", rain * 0.001);
    return one(sink, r);
}

int baldrTherm(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(8, 64);
    if (k < 0 || rows[k].size() > 65) return kRejectLength;
    const Bytes b = rows[k].extract(0, 64);
    if ((b[1] & 0x40) || (b[3] & 0xf0) != 0xf0 || (b[4] & 0x0f) || b[5] || (b[6] & 0xf7)) return kRejectContent;
    Record r = rec("Baldr-E0666TH");
    r.add("id", b[0] << 8 | b[7]).add("channel", ((b[1] >> 4) & 3) + 1).add("battery_ok", b[1] >> 7)
        .add("temperature_C", signExtend((b[1] & 15) << 8 | b[2], 12) * 0.1)
        .add("humidity", (b[3] & 15) << 4 | b[4] >> 4).add("startup", (b[6] >> 3) & 1);
    return one(sink, r);
}

int biltema(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(4, 36);
    if (i < 0 || rows[i].size() > 37) return kRejectLength;
    const Bytes b = rows[i].extract(0, 32);
    if (b[0] == 0xff && b[1] == 0xff && b[2] == 0xff && b[3] == 0xff) return kRejectContent;
    const unsigned v = (unsigned)((b[1] & 7) << 4 | b[3]);
    const unsigned m = v % 25;
    const unsigned k = m & 1 ? (m - 1) / 2 : 12 + m / 2;
    const int button = (b[1] >> 3) & 1;
    Record r = rec("Biltema-Rain");
    r.add("id", b[0]).add("channel", ((b[1] >> 4) & 3) + 1).add("battery_ok", b[1] & 0x80 ? 0 : 1)
        .add("transmit", button ? "MANUAL" : "AUTO").add("temperature_C", signExtend((b[1] & 7) << 8 | b[2], 11) * 0.1)
        .add("rain_rate_mm_h", (v + 2048 * k) * 0.052).add("button", button);
    return one(sink, r);
}

int burnhard(BitRows& rows, const RecordSink& sink) {
    static const char* const meats[8] = {"free", "beef", "veal", "pork", "chicken", "lamb", "fish", "ham"};
    static const char* const tastes[5] = {"rare", "medium rare", "medium", "medium well", "well done"};
    int why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() < 80 || rows[k].size() > 81) continue;
        Row row = rows[k];
        row.invert();
        const Bytes b = row.extract(0, 80);
        if (!b[0] && !b[9]) { why = kRejectContent; continue; }
        if (lfsrDigest8Reflect(b.data(), 9, 0x31, 0xf4) != b[9]) { why = kRejectIntegrity; continue; }
        const int set = (b[7] & 15) << 8 | b[6];
        const int temp = (b[7] >> 4) << 8 | b[8];
        const unsigned meat = b[5] >> 4, taste = b[5] & 15;
        char timer[8];
        snprintf(timer, sizeof timer, "%02x:%02x", (unsigned)b[3], (unsigned)(b[4] & 0x7f));
        Record r = rec("BurnhardBBQ");
        r.add("id", b[0]).add("channel", b[1] & 7).addIf(temp != 0, "temperature_C", (temp - 500) * 0.1)
            .add("setpoint_C", (set - 500) * 0.1).add("temperature_alarm", b[1] >> 7).add("timer", std::string(timer))
            .add("timer_active", (b[1] >> 4) & 1).add("timer_alarm", (b[1] >> 6) & 1)
            .addIf(meat < 8, "meat", meats[meat < 8 ? meat : 0]).addIf(taste < 5, "taste", tastes[taste < 5 ? taste : 0]);
        return one(sink, r);
    }
    return why;
}

unsigned scattered(const Row& r, std::initializer_list<unsigned> positions) {
    unsigned v = 0, weight = 0;
    for (const unsigned p : positions) v |= (unsigned)r.bit(p) << weight++;
    return v;
}

int calibeur(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 3) return kRejectLength;
    const Bytes raw = rows[1].extract(0, 24);
    if ((!raw[0] && !raw[1] && !raw[2]) || (raw[0] == 0xff && raw[1] == 0xff && raw[2] == 0xff)) return kRejectContent;
    Row first = rows[1], second = rows[2];
    first.invert();
    second.invert();
    if (first.size() != 21) return kRejectLength;
    unsigned ones = 0;
    for (unsigned i = 0; i < 21; i++) ones += (unsigned)first.bit(i);
    if (!(ones & 1) || first.extract(0, 24) != second.extract(0, 24)) return kRejectIntegrity;
    const unsigned f = scattered(first, {0, 1, 2, 3, 4, 5});
    const unsigned t = scattered(first, {8, 9, 10, 11, 6, 7, 12});
    const unsigned h = scattered(first, {16, 17, 18, 19, 20, 14, 15});
    Record r = rec("Calibeur-RF104");
    r.add("id", f / 10).add("temperature_C", (int)t - 41 + (f % 10) * 0.1).add("humidity", (double)h).add("mic", "PARITY");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch24() {
    return {{21, calibeur}, {118, biltema}, {144, archos}, {177, burnhard}, {181, basicsMeat}, {196, atech}, {242, baldrRain},
            {264, arexx}, {284, baldrTherm}};
}

}  // namespace dect2::subghz
