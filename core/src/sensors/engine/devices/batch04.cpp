// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Fine Offset, Ecowitt, Ambient Weather and Bresser sensors. Bytes are numbered from the start of the message, MSB first.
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
int hi(uint8_t b) { return b >> 4; }
int lo(uint8_t b) { return b & 15; }
int bcd(uint8_t b) { return hi(b) * 10 + lo(b); }
int be16(const Bytes& b, unsigned i) { return b[i] << 8 | b[i + 1]; }
int be24(const Bytes& b, unsigned i) { return b[i] << 16 | be16(b, i + 1); }

Record rec(const char* model) {
    Record r;
    r.add("model", model);
    return r;
}
int one(const RecordSink& sink, const Record& r) {
    sink(r);
    return 1;
}

// `n` bytes after the sync pattern in row 0; empty when there is no sync or fewer than `need` bytes follow
Bytes afterSync(const BitRows& rows, std::initializer_list<uint8_t> sync, unsigned n, unsigned need) {
    const Bytes pat(sync);
    const unsigned bits = (unsigned)pat.size() * 8;
    const unsigned at = rows[0].find(pat.data(), bits);
    if (at >= rows[0].size() || rows[0].size() - at - bits < 8 * need) return {};
    return rows[0].extract(at + bits, 8 * n);
}

// ---------------------------------------------------------------- Fine Offset

// the sensor head shared by WS80 and WS90: b1..b13
void ws80Head(Record& r, const Bytes& b, bool cap) {
    const int mv = b[6] * 20;
    int level = mv < 1400 ? 0 : (mv - 1400) / 16;
    if (cap && level > 100) level = 100;
    r.add("id", be24(b, 1)).add("battery_ok", level / 100.0).add("battery_mV", mv);
}
void ws80Weather(Record& r, const Bytes& b, bool pressure) {
    const int temp = (b[7] & 3) << 8 | b[8];
    const int avg = ((b[7] >> 4) & 1) << 8 | b[10];
    const int dir = ((b[7] >> 5) & 1) << 8 | b[11];
    const int gust = ((b[7] >> 6) & 1) << 8 | b[12];
    const int light = be16(b, 4);
    r.addIf(temp != 0x3ff, "temperature_C", (temp - 400) / 10.0).addIf(b[9] != 0xff, "humidity", b[9]);
    if (pressure) r.addIf(be16(b, 14) != 0x3fff, "pressure_hPa", (double)be16(b, 14));
    r.addIf(dir != 0x1ff, "wind_dir_deg", dir).addIf(avg != 0x1ff, "wind_avg_m_s", avg / 10.0).addIf(gust != 0x1ff, "wind_max_m_s", gust / 10.0)
        .addIf(b[13] != 0xff, "uvi", b[13] / 10.0).addIf(light != 0xffff, "light_lux", light * 10.0).add("flags", b[7]);
}

int ws80(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 168 || rows[0].size() > 240) return kRejectLength;
    const Bytes b = afterSync(rows, {0xaa, 0x2d, 0xd4}, 18, 18);
    if (b.empty() || b[0] != 0x80) return kRejectNotMine;
    if (crc8(b.data(), 17, 0x31, 0) || (sumBytes(b.data(), 17) & 0xff) != b[17]) return kRejectIntegrity;
    Record r = rec("Fineoffset-WS80");
    ws80Head(r, b, false);
    ws80Weather(r, b, false);
    r.addIf(be16(b, 14) != 0x3fff, "unknown", be16(b, 14)).add("mic", "CRC");
    return one(sink, r);
}

int ws90(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 168 || rows[0].size() > 500) return kRejectLength;
    const Bytes b = afterSync(rows, {0xaa, 0xaa, 0x2d, 0xd4}, 32, 32);
    if (b.empty() || b[0] != 0x90) return kRejectNotMine;
    if (crc8(b.data(), 31, 0x31, 0) || (sumBytes(b.data(), 31) & 0xff) != b[31]) return kRejectIntegrity;
    Record r = rec("Fineoffset-WS90");
    ws80Head(r, b, true);
    ws80Weather(r, b, true);
    r.add("rain_mm", be16(b, 19) / 10.0).add("rain_start", (b[16] >> 4) & 1).add("supercap_V", (b[21] & 0x3f) / 10.0).add("firmware", b[29])
        .add("data", hexText(&b[14], 5) + "------" + hexText(&b[22], 7)).add("mic", "CRC");
    return one(sink, r);
}

int ws85(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 168 || rows[0].size() > 500) return kRejectLength;
    const Bytes b = afterSync(rows, {0xaa, 0xaa, 0x2d, 0xd4}, 32, 31);
    if (b.empty() || b[0] != 0x85) return kRejectNotMine;
    if (crc8(b.data(), 26, 0x31, 0) != b[26] || (sumBytes(b.data(), 27) & 0xff) != b[27]) return kRejectIntegrity;
    const int mv = b[4] * 20;
    int pct = (mv - 1400) / 16;
    pct = pct < 0 ? 0 : pct > 100 ? 100 : pct;
    const int avg = ((b[5] >> 4) & 1) << 8 | b[7];
    const int dir = ((b[5] >> 5) & 1) << 8 | b[8];
    const int gust = ((b[5] >> 6) & 1) << 8 | b[9];
    Record r = rec("Fineoffset-WS85");
    r.add("id", be24(b, 1)).add("battery_ok", mv > 2400 ? 1 : 0).add("battery_pct", pct).add("battery_mV", mv)
        .addIf(dir != 0x1ff, "wind_dir_deg", dir).addIf(avg != 0x1ff, "wind_avg_m_s", avg / 10.0).addIf(gust != 0x1ff, "wind_max_m_s", gust / 10.0)
        .add("flags", b[5]).add("rain_mm", be16(b, 15) / 10.0).add("rain_start", (b[12] >> 4) & 1).add("supercap_V", (b[17] & 0x3f) / 10.0)
        .add("firmware", b[25]).add("data", hexText(&b[13], 2) + "---" + hexText(&b[18], 7) + "---" + hexText(&b[28], 1)).add("mic", "CRC");
    return one(sink, r);
}

int wh53(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const uint8_t pat[2] = {0xf5, 0x30};
    const unsigned at = rows[0].find(pat, 12);
    if (at >= rows[0].size() || rows[0].size() - at < 52) return kRejectNotMine;
    const Bytes b = rows[0].extract(at + 4, 48);
    if (crc8(b.data(), 6, 0x31, 0)) return kRejectIntegrity;
    const int channel = hi(b[2]) + 1;
    if (channel > 3 || (b[2] & 0x0c) || b[4] != 0xff) return kRejectContent;
    Record r = rec("Ecowitt-WH53");
    r.add("id", b[1]).add("channel", channel).add("temperature_C", (((b[2] & 3) << 8 | b[3]) - 400) / 10.0).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Ambient Weather

int f007th(BitRows& rows, const RecordSink& sink) {
    int why = kRejectNotMine;
    static const uint8_t pats[2][2] = {{0x01, 0x40}, {0xfd, 0x40}};
    for (unsigned i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        for (const auto& pat : pats) {
            for (unsigned at = row.find(pat, 12); at < row.size(); at = row.find(pat, 12, at + 1)) {
                if (row.size() - at < 56) break;
                const Bytes b = row.extract(at + 8, 48);
                if ((lfsrDigest8(b.data(), 5, 0x98, 0x3e) ^ 0x64) != b[5]) { why = kRejectIntegrity; continue; }
                const double f = (((b[2] & 15) << 8 | b[3]) - 400) / 10.0;
                if (b[4] > 100 || f < -40 || f >= 344) { why = kRejectContent; continue; }
                Record r = rec("Ambientweather-F007TH");
                r.add("id", b[1]).add("channel", ((b[2] >> 4) & 7) + 1).add("battery_ok", b[2] & 0x80 ? 0 : 1).add("temperature_F", f)
                    .add("humidity", b[4]).add("mic", "CRC");
                return one(sink, r);
            }
        }
    }
    return why;
}

int wh31Message(const Bytes& b, const RecordSink& sink) {
    unsigned n = 0;
    switch (b[0]) {
    case 0x30: case 0x37: n = 6; break;
    case 0x52: n = 10; break;
    case 0x40: n = 8; break;
    case 0x20: n = 9; break;
    case 0x68: n = 15; break;
    default: return kRejectNotMine;
    }
    if (crc8(b.data(), n, 0x31, 0) || (sumBytes(b.data(), n) & 0xff) != b[n]) return kRejectIntegrity;
    if (b[0] == 0x30 || b[0] == 0x37) {
        Record r = rec(b[0] == 0x30 ? "AmbientWeather-WH31E" : "AmbientWeather-WH31B");
        r.add("id", b[1]).add("channel", ((b[2] >> 4) & 7) + 1).add("battery_ok", b[2] & 4 ? 0 : 1)
            .add("temperature_C", (((b[2] & 3) << 8 | b[3]) - 400) / 10.0).add("humidity", b[4]).add("data", hexText(&b[6], 5)).add("mic", "CRC");
        return one(sink, r);
    }
    if (b[0] == 0x52) {
        char clock[32];
        snprintf(clock, sizeof clock, "%04d-%02d-%02dT%02d:%02d:%02dZ", 2000 + bcd(b[3]), bcd(b[4] & 0x1f), bcd(b[5] & 0x3f), bcd(b[6] & 0x3f),
                 bcd(b[7] & 0x7f), bcd(b[8] & 0x7f));
        Record r = rec("AmbientWeather-WH31E");
        r.add("id", b[1]).add("data", b[2]).add("radio_clock", std::string(clock)).add("mic", "CRC");
        return one(sink, r);
    }
    if (b[0] == 0x40) {
        const int v = b[4] & 0x1f;
        int level = v <= 9 ? 0 : 100 * (v - 9) / 6;
        if (level > 100) level = 100;
        Record r = rec("EcoWitt-WH40");
        r.add("id", (b[1] & 15) << 16 | be16(b, 2)).addIf(v != 0, "battery_V", v / 10.0).addIf(v != 0, "battery_ok", level / 100.0).add("rain_mm", be16(b, 5) * 0.1)
            .add("data", hexText(&b[9], 5)).add("mic", "CRC");
        return one(sink, r);
    }
    if (b[0] == 0x20) {
        int pct = b[4] <= 90 ? 0 : 100 * (b[4] - 90) / 60;
        if (pct > 100) pct = 100;
        Record r = rec("EcoWitt-WN20");
        r.add("id", be16(b, 2)).add("battery_V", b[4] * 0.02).add("battery_ok", pct > 0 ? 1 : 0).add("battery_pct", pct).add("rain_mm", be16(b, 5) * 0.1)
            .add("data", hexText(&b[10], 5)).add("mic", "CRC");
        return one(sink, r);
    }
    const int avg = ((b[7] >> 4) & 1) << 8 | b[10];
    const int dir = ((b[7] >> 5) & 1) << 8 | b[11];
    const int gust = ((b[7] >> 6) & 1) << 8 | b[12];
    Record r = rec("EcoWitt-WS68");
    r.add("id", be16(b, 2)).add("battery_raw", b[6]).add("battery_ok", b[6] > 0x20 ? 1 : 0).add("light_lux", be16(b, 4) * 10)
        .add("wind_avg_m_s", avg / 10.0).add("wind_max_m_s", gust / 10.0).add("uvi", (double)(b[13] / 10)).add("wind_dir_deg", dir)
        .add("data", hexText(&b[16], 2).substr(0, 3)).add("mic", "CRC");
    return one(sink, r);
}

int wh31(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectNotMine;
    static const uint8_t sync[3] = {0xaa, 0x2d, 0xd4};
    for (unsigned i = 0; i < rows.size(); i++) {
        const unsigned at = rows[i].find(sync, 24);
        if (at >= rows[i].size()) continue;
        const int got = wh31Message(rows[i].extract(at + 24, 144), sink);
        if (got > 0) n += got;
        else why = got;
    }
    return n ? n : why;
}

int tx8300(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 74) return kRejectLength;
    Bytes b = rows[0].extract(2, 72);
    b[0] = (uint8_t)((b[0] & 0x7f) | (~b[4] & 0x80));
    for (int i = 0; i < 4; i++) if (b[i] != (uint8_t)~b[i + 4]) return kRejectIntegrity;
    int a = 0, masked = 0;
    for (int i = 0; i < 4; i++) {
        a += hi(b[i]) + lo(b[i]);
        masked += (hi(b[i]) & 5) + (lo(b[i]) & 5);
    }
    if (b[8] != (((~a & 15) << 4) | (~masked & 15))) return kRejectIntegrity;
    const double t = lo(b[2]) * 10 + hi(b[3]) + lo(b[3]) / 10.0;
    Record r = rec("AmbientWeather-TX8300");
    r.add("id", (b[1] & 7) << 4 | hi(b[2])).add("channel", (b[1] >> 4) & 3).add("battery", b[1] >> 6).add("temperature_C", b[1] & 8 ? -t : t)
        .addIf(hi(b[0]) <= 9 && lo(b[0]) <= 9, "humidity", bcd(b[0])).add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- Bresser

int bresser3ch(BitRows& rows, const RecordSink& sink) {
    const int row = rows.findRepeated(3, 40);
    if (row < 0 || rows[(unsigned)row].size() > 42) return kRejectLength;
    Bytes b = rows[(unsigned)row].extract(0, 40);
    for (uint8_t& v : b) v = (uint8_t)~v;
    if ((sumBytes(b.data(), 4) & 0xff) != b[4]) return kRejectIntegrity;
    const int channel = (b[1] >> 4) & 3;
    const double f = (((b[1] & 15) << 8 | b[2]) - 900) / 10.0;
    if (!channel || b[3] > 100 || f < -20 || f > 160) return kRejectContent;
    Record r = rec("Bresser-3CH");
    r.add("id", b[0]).add("channel", channel).add("battery_ok", b[1] & 0x80 ? 0 : 1).add("temperature_F", f).add("humidity", b[3]).add("mic", "CHECKSUM");
    return one(sink, r);
}

int bresser5in1(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 248 || rows[0].size() > 440) return kRejectLength;
    const Bytes b = afterSync(rows, {0xaa, 0xaa, 0xaa, 0x2d, 0xd4}, 26, 26);
    if (b.empty()) return kRejectNotMine;
    for (int i = 0; i < 13; i++) if (b[i] != (uint8_t)~b[i + 13]) return kRejectIntegrity;
    const int type = b[15] & 0x7f;
    const bool gauge = type >= 0x39 && type <= 0x3b;
    double t = (lo(b[20]) + 10 * hi(b[20]) + 100 * lo(b[21])) / 10.0;
    if (lo(b[25])) t = -t;
    const double rain = (lo(b[23]) + 10 * hi(b[23]) + 100 * lo(b[24]) + 1000 * hi(b[24])) / 10.0;
    Record r = rec(gauge ? "Bresser-ProRainGauge" : "Bresser-5in1");
    r.add("id", b[14]).add("battery_ok", b[25] & 0x80 ? 0 : 1).addIf(lo(b[20]) <= 9, "temperature_C", t);
    if (!gauge) {
        r.addIf(lo(b[22]) <= 9, "humidity", bcd(b[22])).add("wind_max_m_s", (lo(b[17]) << 8 | b[16]) / 10.0)
            .add("wind_avg_m_s", (lo(b[18]) + 10 * hi(b[18]) + 100 * lo(b[19])) / 10.0).add("wind_dir_deg", hi(b[17]) * 22.5);
    }
    r.add("rain_mm", gauge ? rain * 2.5 : rain).add("mic", "CHECKSUM");
    return one(sink, r);
}

int bresser6in1(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 160 || rows[0].size() > 440) return kRejectLength;
    const Bytes b = afterSync(rows, {0xaa, 0xaa, 0x2d, 0xd4}, 18, 18);
    if (b.empty()) return kRejectNotMine;
    if (lfsrDigest16(&b[2], 15, 0x8810, 0x5412) != be16(b, 0) || (sumBytes(&b[2], 16) & 0xff) != 0xff) return kRejectIntegrity;
    const int type = hi(b[6]);
    const bool station = type != 2 && type != 4;
    const uint8_t w7 = (uint8_t)~b[7], w8 = (uint8_t)~b[8], w9 = (uint8_t)~b[9];
    const bool windOk = station && w7 <= 0x99 && w8 <= 0x99 && w9 <= 0x99;
    const bool tempOk = b[12] <= 0x99 && hi(b[13]) <= 9;
    const int raw = hi(b[12]) * 100 + lo(b[12]) * 10 + hi(b[13]);
    double t = raw / 10.0;
    if (b[13] & 8) {
        t = (raw - 1000) / 10.0;
        if (t < -50) t = -raw / 10.0;
    }
    const uint8_t u15 = (uint8_t)~b[15], u16 = (uint8_t)~b[16];
    const bool uvOk = station && lo(b[16]) == 0 && u15 <= 0x99 && hi(u16) <= 9;
    const bool rainFrame = b[16] & 1;
    int rain = 0;
    for (int i = 12; i < 15; i++) rain = rain * 100 + bcd((uint8_t)~b[i]);
    const int code = bcd(b[14]);
    const bool soil = type == 4 && tempOk && code >= 1 && code <= 16;
    static const int moisture[16] = {0, 7, 13, 20, 27, 33, 40, 47, 53, 60, 67, 73, 80, 87, 93, 99};
    Record r = rec("Bresser-6in1");
    r.add("id", (int)((uint32_t)be16(b, 2) << 16 | (uint32_t)be16(b, 4))).add("channel", b[6] & 7).addIf(!rainFrame, "battery_ok", (b[13] >> 1) & 1).addIf(tempOk, "temperature_C", t)
        .addIf(tempOk && !soil, "humidity", code).add("sensor_type", type);
    if (soil) r.add("moisture", moisture[code - 1]);
    if (windOk) {
        r.add("wind_max_m_s", (hi(w7) * 100 + lo(w7) * 10 + hi(w8)) / 10.0).add("wind_avg_m_s", (hi(w9) * 100 + lo(w9) * 10 + lo(w8)) / 10.0)
            .add("wind_dir_deg", hi(b[10]) * 100 + lo(b[10]) * 10 + hi(b[11]));
    }
    r.addIf(rainFrame, "rain_mm", rain / 10.0).addIf(uvOk, "uvi", (hi(u15) * 100 + lo(u15) * 10 + hi(u16)) / 10.0).addIf((b[6] & 8) != 0, "startup", 1)
        .add("flags", lo(b[16])).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch04() {
    return {{20, f007th}, {52, bresser3ch}, {112, tx8300}, {113, wh31}, {119, bresser5in1}, {127, wh53}, {172, bresser6in1}, {213, ws80},
            {244, ws90}, {287, ws85}};
}

}  // namespace dect2::subghz
