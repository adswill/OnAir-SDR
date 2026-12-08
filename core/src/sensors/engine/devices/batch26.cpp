// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Weather stations and food thermometers. Bit 0 is the first bit of a row.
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

// ---------------------------------------------------------------- Emax W6 family

int emaxFrame(const Bytes& p, const RecordSink& sink) {
    const unsigned kind = p[1] >> 4, subtype = p[3] & 3;
    unsigned sum = sumBytes(p.data(), 31);
    if (kind && subtype == 3) sum -= 0x9a;
    if ((sum & 0xff) != p[31]) return kRejectIntegrity;
    const std::string id = fmt("%03x", p[2] << 4 | p[3] >> 4);
    const unsigned channel = p[1] & 15;
    const int batteryOk = p[3] & 8 ? 0 : 1;
    const bool pairing = (p[3] & 4) != 0;
    if (kind) {
        if (subtype != 1 && subtype != 3) return kRejectContent;
        const int raw = (p[4] & 15) << 8 | (p[5] & 0xf0) | (p[6] & 15);
        Record r = rec(subtype == 1 ? "Altronics-X7064" : "Altronics-X7064A");
        r.add("id", id).add("channel", channel).add("battery_ok", batteryOk);
        if (subtype == 1) r.add("temperature_F", (raw - 900) / 10.0);
        else r.add("temperature_C", (raw - 500) / 10.0);
        r.add("humidity", p[7]).addIf(pairing, "pairing", 1).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    auto less = [&](int i) { return (unsigned)((p[i] - 1) & 0xff); };
    const int raw = (p[4] & 15) << 8 | p[5];
    const char* model;
    bool fahrenheit = true, gust = false, sun = true;
    if (p[29] == 0x17) {
        const bool imeteo = (less(13) & 0xc0) == 0xc0;
        model = imeteo ? "IMETEO-X6" : "Emax-W6";
        sun = !imeteo;
    } else if (p[29] == 0x16 && p[14] == 0x01 && p[15] == 0x01) {
        model = "Emax-EM3551H";
        gust = true;
        sun = false;
    } else if (p[29] == 0x16) {
        model = "Lacrosse-WS6262";
        fahrenheit = false;
        gust = true;
    } else {
        return kRejectContent;
    }
    const unsigned light = less(14) << 8 | less(15);
    Record r = rec(model);
    r.add("id", id).add("channel", channel).add("battery_ok", batteryOk);
    if (fahrenheit) r.add("temperature_F", (raw - 900) / 10.0);
    else r.add("temperature_C", (raw - 500) / 10.0);
    r.add("humidity", p[6]).add("wind_avg_km_h", (less(7) << 8 | less(8)) * 0.2).addIf(gust, "wind_max_km_h", p[16] / 1.5)
        .add("wind_dir_deg", (less(9) & 15) << 8 | less(10)).add("rain_mm", (less(11) << 8 | less(12)) * 0.2)
        .addIf(sun, "uvi", (double)(less(13) & 0x1f))
        .addIf(sun, "light_lux", (light & 0x7fff) * (light & 0x8000 ? 10u : 1u))
        .addIf(pairing, "pairing", 1).add("mic", "CHECKSUM");
    return one(sink, r);
}

int emax(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[5] = {0xaa, 0xaa, 0xca, 0xca, 0x54};
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    int why = kRejectNotMine;
    for (unsigned at = row.find(sync, 40); at < row.size(); at = row.find(sync, 40, at + 1)) {
        if (at + 264 > row.size()) break;
        const int n = emaxFrame(row.extract(at + 40, 256), sink);
        if (n > 0) return n;
        why = n;
    }
    return why;
}

// ---------------------------------------------------------------- EMOS

int emosStation(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeatedPrefix(3, 112);
    if (k < 0 || rows[k].size() != 120) return kRejectLength;
    Row row = rows[k];
    if (row.byteAt(0) != 0x55 || row.byteAt(8) != 0x5a || row.byteAt(16) != 0x7c) return kRejectNotMine;
    row.invert();
    const Bytes b = row.extract(0, 120);
    if ((sumBytes(b.data(), 13) & 0xff) != b[13]) return kRejectIntegrity;
    const bool station = b[4] >> 6 == 2;
    char clock[32];
    snprintf(clock, sizeof clock, "%04u-%02u-%02uT%02u:%02u:%02u", 2000 + msbFirst(row, 34, 6), msbFirst(row, 40, 4),
             msbFirst(row, 44, 5), msbFirst(row, 49, 5), msbFirst(row, 54, 6), msbFirst(row, 60, 6));
    Record r = rec(station ? "EMOS-E6016" : "EMOS-E6018");
    r.add("id", b[3]).add("channel", ((b[8] >> 4) & 3) + 1).add("battery_ok", (b[12] >> 2) & 1)
        .add("temperature_C", signExtend((b[8] & 15) << 8 | b[9], 12) / 10.0).add("humidity", b[10])
        .addIf(station, "wind_avg_m_s", b[11] * 0.295).addIf(station, "wind_dir_deg", (b[12] >> 4) * 22.5)
        .addIf(station, "radio_clock", std::string(clock)).add("mic", "CHECKSUM");
    return one(sink, r);
}

int emosRain(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(3, 72);
    if (k < 0 || rows[k].size() > 73) return kRejectLength;
    Row row = rows[k];
    if (row.byteAt(0) != 0x55 || row.byteAt(8) != 0x5a || row.byteAt(16) != 0x75) return kRejectNotMine;
    row.invert();
    const Bytes b = row.extract(0, 72);
    if ((sumBytes(b.data(), 8) & 0xff) != b[8]) return kRejectIntegrity;
    Record r = rec("EMOS-E6016R");
    r.add("id", b[3]).add("battery_ok", b[4] >> 6 ? 1 : 0).add("rain_mm", ((b[6] & 15) << 8 | b[7]) * 0.7).add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- probe thermometers

int en2058(BitRows& rows, const RecordSink& sink) {
    static const uint8_t preamble[4] = {0xff, 0xfe, 0x00, 0x00};
    if (rows.size() != 1 || rows[0].size() < 174) return kRejectLength;
    const Row& row = rows[0];
    int why = kRejectNotMine;
    for (unsigned at = row.find(preamble, 30); at < row.size(); at = row.find(preamble, 30, at + 1)) {
        const unsigned start = at + 30;
        if (start + 256 > row.size()) break;
        const Bytes id = row.extract(start + 56, 24);
        const Bytes t = row.extract(start + 80, 64);
        if (((0x56 + sumBytes(id.data(), 3) + sumBytes(t.data(), 8)) & 0xff) != row.byteAt(start + 152)) {
            why = kRejectIntegrity;
            continue;
        }
        static const char* const keys[4] = {"temperature_1_F", "temperature_2_F", "temperature_3_F", "temperature_4_F"};
        Record r = rec("EN2058");
        r.add("id", id[0] << 16 | id[1] << 8 | id[2]);
        for (int i = 0; i < 4; i++) {
            const int raw = t[2 * i] << 8 | t[2 * i + 1];
            const double f = (raw - 900) / 10.0;
            if ((raw >= 0xff && f < -4) || (i == 0 && f > 572)) return kRejectContent;
            r.addIf(raw != 0xc8, keys[i], f);
        }
        if (start + 320 <= row.size()) r.add("sequence", row.byteAt(start + 304));
        r.add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return why;
}

int esun(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(2, 40);
    if (k < 0 || rows[k].size() != 40) return kRejectLength;
    const Bytes b = rows[k].extract(0, 40);
    if (b[0] != 0xc0) return kRejectNotMine;
    unsigned check = sumBytes(b.data(), 4) & 7;
    for (unsigned i = 0; i < 4; i++) if (!parity8(b[i])) check |= 1u << (4 + i);
    if (check != b[4]) return kRejectIntegrity;
    const int first = b[1] << 4 | b[2] >> 4, second = (b[2] & 15) << 8 | b[3];
    Record r = rec("Esun-EN2053");
    r.addIf(first != 0xfd6, "temperature_1_F", first).addIf(second != 0xfd6, "temperature_2_F", second).add("mic", "CHECKSUM");
    return one(sink, r);
}

int eurochron(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(3, 36);
    if (k < 0 || rows[k].size() != 36) return kRejectLength;
    const Row& row = rows[k];
    const Bytes b = row.extract(0, 36);
    if (b[1] & 15) return kRejectContent;
    Record r = rec("Eurochron-TH");
    r.add("id", b[0]).add("battery_ok", b[1] & 0x80 ? 0 : 1).add("temperature_C", signExtend(msbFirst(row, 24, 12), 12) / 10.0)
        .add("humidity", b[2]).add("button", (b[1] >> 4) & 1);
    return one(sink, r);
}

int florabest(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(3, 30);
    if (k < 0 || rows[k].size() != 30) return kRejectLength;
    const Row& row = rows[k];
    if (row.byteAt(0) != 0x49) return kRejectNotMine;
    unsigned x = 0;
    for (unsigned i = 0; i < 30; i++) x ^= (unsigned)row.bit(i);
    if (!x) return kRejectIntegrity;
    Record r = rec("Florabest-FBTH1");
    r.add("id", fmt("%04x", msbFirst(row, 0, 16))).add("temperature_F", msbFirst(row, 16, 13) * 0.1 - 90).add("mic", "PARITY");
    return one(sink, r);
}

int ft004b(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 137 || rows[0].size() > 138) return kRejectLength;
    const Row& row = rows[0];
    Row bits;
    for (unsigned i = 0; i < 46; i++) bits.push(row.bit(i) + row.bit(46 + i) + row.bit(92 + i) >= 2);
    uint8_t m[6];
    for (unsigned i = 0; i < 6; i++) m[i] = reverse8(bits.byteAt(8 * i));
    if (m[0] != 0xf4) return kRejectNotMine;
    Record r = rec("FT-004B");
    r.add("temperature_C", ((m[4] & 7) * 256 + m[3]) * 0.05 - 40);
    return one(sink, r);
}

int gasmate(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 32) return kRejectLength;
    const Bytes b = rows[0].extract(0, 32);
    if ((b[0] & 0xf8) != 0xf0) return kRejectNotMine;
    if ((sumNibbles(b.data(), 4) & 15) != 0xc) return kRejectIntegrity;
    const int degrees = (b[0] & 3) * 100 + (b[1] >> 4) * 10 + (b[1] & 15);
    Record r = rec("Gasmate-BA1008");
    r.add("temperature_C", b[0] & 4 ? -degrees : degrees).add("unknown_1", fmt("%03x", b[2] << 4 | b[3] >> 4)).add("mic", "CHECKSUM");
    return one(sink, r);
}

int geevon(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeatedPrefix(rows.size() > 5 ? 5 : 3, 72);
    if (k < 0 || rows[k].size() != 73) return kRejectLength;
    Row row = rows[k];
    row.invert();
    const Bytes b = row.extract(0, 72);
    if ((b[3] & 15) || b[5] != 0xaa || b[6] != 0x55 || b[7] != 0xaa) return kRejectNotMine;
    if (crc8(b.data(), 8, 0x31, 0x7b) != b[8]) return kRejectIntegrity;
    Record r = rec("Geevon-TX163");
    r.add("id", b[0]).add("battery_ok", b[1] & 0x80 ? 0 : 1).add("channel", ((b[1] >> 4) & 3) + 1)
        .add("temperature_C", ((b[2] << 4 | b[3] >> 4) - 500) / 10.0).add("humidity", b[4]).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch26() {
    return {{92, ft004b}, {129, eurochron}, {214, emosStation}, {215, emax}, {217, emosRain}, {236, gasmate}, {261, geevon},
            {339, florabest}, {341, esun}, {346, en2058}};
}

}  // namespace dect2::subghz
