// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Fine Offset sensors and the weather stations sharing their layouts. Bytes are MSB first from the stated start.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <algorithm>
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

Record rec(const char* model) {
    Record r;
    r.add("model", model);
    return r;
}

int one(const RecordSink& sink, const Record& r) {
    sink(r);
    return 1;
}

int hi(uint8_t b) { return b >> 4; }
int lo(uint8_t b) { return b & 15; }
int be16(const Bytes& b, int i) { return b[i] << 8 | b[i + 1]; }
int bcdValue(uint8_t b) { return hi(b) * 10 + lo(b); }

std::string hexText(const char* format, int v) {
    char s[16];
    std::snprintf(s, sizeof s, format, v);
    return s;
}

std::string clockText(int year, int month, int day, int hour, int minute, int second) {
    char s[40];
    std::snprintf(s, sizeof s, "%04d-%02d-%02dT%02d:%02d:%02d", year, month, day, hour, minute, second);
    return s;
}

const uint8_t kSync[3] = {0xaa, 0x2d, 0xd4};

// bit position just past the sync word, size() when there is none
unsigned afterSync(const Row& r) {
    const unsigned at = r.find(kSync, 24);
    return at >= r.size() ? r.size() : at + 24;
}

bool synced(const Row& r, unsigned n, Bytes& b) {
    const unsigned at = afterSync(r);
    if (at >= r.size() || at + 8 * n > r.size()) return false;
    b = r.extract(at, 8 * n);
    return true;
}

// the last two of n bytes: CRC over what precedes it, then the sum including that CRC
bool crcAndSum(const Bytes& b, unsigned n) {
    return crc8(b.data(), n - 2, 0x31, 0) == b[n - 2] && (sumBytes(b.data(), n - 1) & 0xff) == b[n - 1];
}

// n bytes after the sync of row 0, with the family byte and the two trailing checks; 0 when they hold
int family(const BitRows& rows, int first, unsigned n, Bytes& b) {
    if (rows.empty()) return kRejectLength;
    if (!synced(rows[0], n, b)) return kRejectNotMine;
    if (b[0] != first) return kRejectNotMine;
    return crcAndSum(b, n) ? 0 : kRejectIntegrity;
}

// ---------------------------------------------------------------- WH2 family

double signMagnitude(int t) { return (t & 0x800 ? -(t & 0x7ff) : t) / 10.0; }

bool wh2Checks(const Bytes& b) { return crc8(b.data(), 4, 0x31, 0) == b[4] && hi(b[0]) == 4; }

int wh2(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    const unsigned n = row.size();
    const uint8_t first = row.byteAt(0);
    unsigned from = 0, bytes = 5;
    const char* model = nullptr;
    if (n == 48 && first == 0xff) { from = 8; model = "Fineoffset-WH2"; }
    else if (n == 55 && first == 0xfe) { from = 7; bytes = 6; model = "Fineoffset-WH2A"; }
    else if (n == 47 && first == 0xfe) { from = 7; model = "Fineoffset-WH5"; }
    else if (n == 49 && first == 0xff && row.bit(8)) { from = 9; model = "Fineoffset-TelldusProove"; }
    else return kRejectLength;
    const Bytes b = row.extract(from, 8 * bytes);
    if (!wh2Checks(b)) return kRejectIntegrity;
    const bool tfa = n == 55 && b[3] == 0xff;
    if (tfa && (sumBytes(b.data(), 5) & 0xff) != b[5]) return kRejectIntegrity;
    const int t = lo(b[1]) << 8 | b[2];
    double temp = signMagnitude(t);
    if (tfa) {
        model = "TFA-303225";
        temp = ((t & 0x7ff) - 400) / 10.0;
    } else if (n == 47) {
        temp = (t - 400) / 10.0;
        if (temp < -40 || temp > 60) return kRejectContent;
    }
    Record r = rec(model);
    r.add("id", lo(b[0]) << 4 | hi(b[1])).addIf(tfa, "battery_ok", t & 0x800 ? 0 : 1).add("temperature_C", temp)
        .addIf(b[3] != 0xff, "humidity", b[3]).add("mic", "CRC");
    return one(sink, r);
}

int rosenborg(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 47) return kRejectLength;
    if (rows[0].byteAt(0) != 0xfe) return kRejectNotMine;
    const Bytes b = rows[0].extract(7, 40);
    if (!wh2Checks(b)) return kRejectIntegrity;
    Record r = rec("Rosenborg-66796");
    r.add("id", lo(b[0]) << 4 | hi(b[1])).add("temperature_C", signMagnitude(lo(b[1]) << 8 | b[2]))
        .addIf(b[3] != 0xff, "humidity", b[3]).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- FSK, dispatched by length

int wh24(const Row& row, const RecordSink& sink) {
    if (row.size() < 190 || row.size() > 268) return kRejectLength;
    const unsigned p = afterSync(row);
    if (p >= row.size() || p + 136 > row.size()) return kRejectNotMine;
    const Bytes b = row.extract(p, 136);
    if (b[0] != 0x24) return kRejectNotMine;
    if (crc8(b.data(), 16, 0x31, 0) || (sumBytes(b.data(), 16) & 0xff) != b[16]) return kRejectIntegrity;

    const bool wh = row.size() - p - 136 < 8 && p < 61;
    const bool ws69 = row.size() > 215;
    const char* model = ws69 ? "Fineoffset-WS69" : wh ? "Fineoffset-WH24" : "Fineoffset-WH65B";
    const bool old = wh && !ws69;
    const double factor = old ? 1.12 : 0.51;

    int pressure = -1;
    if (ws69 && p + 200 <= row.size()) {
        const Bytes x = row.extract(p, 200);
        const int raw = x[17] << 16 | x[18] << 8 | x[19];
        if (!crc8(x.data(), 24, 0x31, 0) && (sumBytes(x.data(), 24) & 0xff) == x[24] && raw < 0x01ffff) pressure = raw;
    }
    const int dir = b[2] | (b[3] & 0x80) << 1;
    const int temp = (b[3] & 7) << 8 | b[4];
    const int wind = b[6] | (b[3] & 0x10) << 4;
    const int uv = be16(b, 10);
    const int light = b[12] << 16 | b[13] << 8 | b[14];
    static const int limits[13] = {432, 851, 1210, 1570, 2017, 2450, 2761, 3100, 3512, 3918, 4277, 4650, 5029};
    int uvi = 0;
    for (const int v : limits) uvi += v < uv;

    Record r = rec(model);
    r.add("id", b[1]).add("battery_ok", b[3] & 0x08 ? 0 : 1)
        .addIf(temp != 0x7ff, "temperature_C", (temp - 400) / 10.0)
        .addIf(b[5] != 0xff, "humidity", b[5])
        .addIf(pressure >= 0, "pressure_hPa", pressure / 100.0)
        .addIf(dir != 0x1ff, "wind_dir_deg", dir)
        .addIf(wind != 0x1ff, "wind_avg_m_s", wind / 8.0 * factor)
        .addIf(b[7] != 0xff, "wind_max_m_s", b[7] * factor)
        .add("rain_mm", be16(b, 8) * (old ? 0.3 : 0.254))
        .addIf(uv != 0xffff, "uv", uv)
        .addIf(uv != 0xffff, "uvi", (double)uvi)
        .addIf(light != 0xffffff, "light_lux", light / 10.0)
        .add("mic", "CRC");
    return one(sink, r);
}

int wh0290(const Row& row, const RecordSink& sink) {
    Bytes b;
    if (!synced(row, 8, b)) return kRejectNotMine;
    if (!sumBytes(b.data(), 8) || !crcAndSum(b, 8)) return kRejectIntegrity;
    const int bars = (b[2] & 0x40) >> 4 | b[4] >> 6;
    Record r = rec("Fineoffset-WH0290");
    r.add("id", b[1]).add("battery_ok", bars * 0.2).add("pm2_5_ug_m3", ((b[2] & 0x3f) << 8 | b[3]) / 10)
        .add("estimated_pm10_0_ug_m3", ((b[4] & 0x3f) << 8 | b[5]) / 10).add("family", b[0]).add("unknown1", b[2] >> 7).add("mic", "CRC");
    return one(sink, r);
}

int wh25(const Row& row, bool barometer, const RecordSink& sink) {
    Bytes b;
    if (!synced(row, 8, b)) return kRejectNotMine;
    const int type = hi(b[0]);
    if (type != 0xe && !(type == 0xd && !barometer)) return kRejectNotMine;
    if ((sumBytes(b.data(), 6) & 0xff) != b[6]) return kRejectIntegrity;
    if (barometer) {
        const uint8_t x = xorBytes(b.data(), 6);
        if ((uint8_t)(x << 4 | x >> 4) != b[7]) return kRejectIntegrity;
    }
    const int pressure = be16(b, 4);
    Record r = rec(barometer ? "Fineoffset-WH25" : type == 0xd ? "Fineoffset-WH32" : "Fineoffset-WH32B");
    r.add("id", lo(b[0]) << 4 | hi(b[1])).add("battery_ok", b[1] & 0x08 ? 0 : 1)
        .add("temperature_C", (((b[1] & 3) << 8 | b[2]) - 400) / 10.0).add("humidity", b[3])
        .addIf(pressure != 0xffff, "pressure_hPa", pressure / 10.0).add("mic", "CRC");
    return one(sink, r);
}

int fineoffsetFsk(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    const unsigned n = row.size();
    if (n < 160) return wh0290(row, sink);
    if (n < 190) return wh25(row, false, sink);
    if (n < 440) return wh24(row, sink);
    return wh25(row, n <= 510, sink);
}

int wh51(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 120) return kRejectLength;
    Bytes b;
    const int bad = family(rows, 0x51, 14, b);
    if (bad) return bad;
    const int volts = b[4] & 0x1f;
    const double ok = volts >= 16 ? 1.0 : volts == 15 ? 0.9 : volts == 14 ? 0.5 : volts == 13 ? 0.1 : 0.0;
    Record r = rec("Fineoffset-WH51");
    r.add("id", hexText("%06x", b[1] << 16 | b[2] << 8 | b[3])).add("battery_ok", ok).add("battery_mV", volts * 100)
        .add("moisture", b[6]).add("boost", b[4] >> 5).add("ad_raw", (b[7] & 1) << 8 | b[8]).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- WH0530 and WS-1200

int wh0530(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const unsigned n = rows[0].size();
    if (n != 71 && n != 63 && n != 95) return kRejectLength;
    if (rows[0].byteAt(0) >> 1 != 0x7f) return kRejectNotMine;
    const Bytes b = rows[0].extract(7, n - 7);
    const char* model = n == 71 ? "Fineoffset-WH0530" : n == 63 ? "Alecto-WS1200v1" : "Alecto-WS1200v2";
    if (hi(b[0]) == 3) {
        if (crc8(b.data(), 7, 0x31, 0) || (n != 63 && (sumBytes(b.data(), 7) & 0xff) != b[7])) return kRejectIntegrity;
        Record r = rec(model);
        r.add("id", lo(b[0]) << 4 | hi(b[1])).add("battery_ok", b[1] & 0x08 ? 0 : 1)
            .add("temperature_C", (((b[1] & 7) << 8 | b[2]) - 400) / 10.0).add("rain_mm", (b[4] << 8 | b[3]) * 0.3).add("mic", "CRC");
        return one(sink, r);
    }
    if (n != 95 || (b[0] & 0x7f) != 0x52) return kRejectNotMine;
    if (crc8(b.data(), 10, 0x31, 0) || (sumBytes(b.data(), 10) & 0xff) != b[10]) return kRejectIntegrity;
    char when[24];
    std::snprintf(when, sizeof when, "20%02x-%02x-%02xT%02x:%02x:%02x", b[4], b[5], b[6], b[7], b[8], b[9]);
    Record r = rec(model);
    r.add("id", b[1]).add("battery_ok", b[2] & 0x80 ? 0 : 1).add("radio_clock", std::string(when)).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- WH1050 and TFA 30.3151

int wh1050Payload(const Bytes& b, bool fsk, const RecordSink& sink) {
    if (!sumBytes(b.data(), 9) || crc8(b.data(), 9, 0x31, 0)) return kRejectIntegrity;
    const int type = hi(b[0]);
    if (type != 5 && type != 6) return kRejectNotMine;
    Record r = rec(fsk ? "TFA-303151" : "Fineoffset-WH1050");
    r.add("id", lo(b[0]) << 4 | hi(b[1])).add("msg_type", type).add("battery_ok", b[1] & 0x04 ? 0 : 1);
    if (type == 5) {
        const int t = (b[1] & 3) << 8 | b[2];
        const double temp = !fsk ? (t - 400) / 10.0 : (b[1] & 0x08 ? -t : t) / 10.0;
        r.add("temperature_C", temp).add("humidity", b[3]).add("wind_avg_km_h", b[4] * 0.34 * 3.6).add("wind_max_km_h", b[5] * 0.34 * 3.6)
            .add("rain_mm", be16(b, 6) * (fsk ? 0.5 : 0.3));
    } else {
        r.add("radio_clock", clockText(2000 + bcdValue(b[5]), bcdValue(b[6] & 0x1f), bcdValue(b[7]), bcdValue(b[2] & 0x3f),
                                       bcdValue(b[3]), bcdValue(b[4])));
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int wh1050(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    unsigned from = 0;
    if (row.size() == 80 && row.byteAt(0) == 0xff) from = 8;
    else if (row.size() == 79 && row.byteAt(0) == 0xfe) from = 7;
    else return kRejectLength;
    return wh1050Payload(row.extract(from, 72), false, sink);
}

int tfa303151(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 113 || rows[0].size() > 759) return kRejectLength;
    const Row& row = rows[0];
    int n = 0, why = kRejectNotMine;
    for (unsigned at = row.find(kSync, 24); at + 96 <= row.size(); at = row.find(kSync, 24, at + 123)) {
        const int got = wh1050Payload(row.extract(at + 24, 72), true, sink);
        if (got > 0) n += got;
        else why = got;
    }
    return n ? n : why;
}

// ---------------------------------------------------------------- WH1080 and WH3080

// m holds m1.. at index 0; seven marks the UV frame with a short preamble
int wh1080Message(const Bytes& m, bool fsk, bool uvFrame, bool seven, const RecordSink& sink) {
    const size_t n = uvFrame ? 7 : 10;
    if (!sumBytes(m.data(), n) || crc8(m.data(), n, 0x31, 0)) return kRejectIntegrity;
    const int kind = hi(m[0]);
    if (uvFrame ? kind != 7 : kind != 0xa && kind != 0xb) return kRejectNotMine;
    const int id = lo(m[0]) << 4 | hi(m[1]);
    Record r = rec("Fineoffset-WHx080");
    r.add("subtype", kind == 0xa ? 0 : kind == 0xb ? 1 : 2);
    if (kind == 0xa) {
        static const int directions[16] = {0, 23, 45, 68, 90, 113, 135, 158, 180, 203, 225, 248, 270, 293, 315, 338};
        const double temp = fsk ? signMagnitude(lo(m[1]) << 8 | m[2]) : (((m[1] & 3) << 8 | m[2]) - 400) / 10.0;
        r.add("id", id).add("battery_ok", hi(m[8]) == 1 ? 0 : 1).add("temperature_C", temp).add("humidity", m[3])
            .add("wind_dir_deg", directions[lo(m[8])]).add("wind_avg_km_h", m[4] * 0.34 * 3.6).add("wind_max_km_h", m[5] * 0.34 * 3.6)
            .add("rain_mm", (lo(m[6]) << 8 | m[7]) * 0.3);
    } else if (kind == 0xb) {
        r.add("id", id).add("signal", lo(m[1]) == 0xa ? "DCF77" : "WWVB/MSF")
            .add("radio_clock", clockText(2000 + bcdValue(m[5]), bcdValue(m[6] & 0x1f), bcdValue(m[7]), bcdValue(m[2] & 0x3f),
                                          bcdValue(m[3]), bcdValue(m[4])));
    } else {
        const int light = m[3] << 16 | m[4] << 8 | m[5];
        r.add("uv_sensor_id", id).add("uv_status", m[2] == 0x55 ? "OK" : "ERROR").add("uv_index", lo(m[1])).add("lux", light / 10.0)
            .add("wm", light / (seven ? 1265.8 : 6830.0));
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int wh1080(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    const unsigned n = row.size();
    const bool weather = (n >= 88 && n <= 99) || n == 87;
    const bool uv = n == 64 || n == 63;
    if (!weather && !uv) return kRejectLength;
    const bool seven = n == 87 || n == 63;
    Row frame;
    if (seven) frame.push(1);
    for (unsigned i = 0; i < n; i++) frame.push(row.bit(i));
    if (frame.byteAt(0) != 0xff) return kRejectNotMine;
    return wh1080Message(frame.extract(8, uv ? 56 : 80), false, uv, seven, sink);
}

int wh1080Fsk(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const unsigned at = afterSync(rows[0]);
    if (at >= rows[0].size()) return kRejectNotMine;
    if (at + 88 > rows[0].size()) return kRejectLength;
    return wh1080Message(rows[0].extract(at, 80), true, false, false, sink);
}

// ---------------------------------------------------------------- single layout FSK sensors

int wh31l(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    const int bad = family(rows, 0x57, 9, b);
    if (bad) return bad;
    const int state = hi(b[1]);
    const char* name = state == 0 ? "reset" : state == 1 ? "interference" : state == 4 ? "noise" : state == 8 ? "strike" : "unknown";
    const int distance = b[5] & 0x3f;
    Record r = rec("FineOffset-WH31L");
    r.add("id", lo(b[1]) << 16 | b[2] << 8 | b[3]).add("battery_ok", ((b[4] >> 1) & 3) * 0.5).add("state", name)
        .add("flags", hexText("%04x", state << 12 | b[4] << 4 | b[5] >> 4)).addIf(distance != 63, "storm_dist_km", distance)
        .add("strike_count", b[6]).add("mic", "CRC");
    return one(sink, r);
}

int wh43(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    const int bad = family(rows, 0x43, 10, b);
    if (bad) return bad;
    const int bars = (b[4] & 0x40) >> 4 | b[6] >> 6;
    Record r = rec("Fineoffset-WH43");
    r.add("id", hexText("%06x", b[1] << 16 | b[2] << 8 | b[3])).add("battery_ok", bars > 1 ? 1 : 0)
        .add("battery_pct", std::min(100, 20 * bars)).add("ext_power", bars == 6 ? 1 : 0)
        .add("pm2_5_ug_m3", ((b[4] & 0x3f) << 8 | b[5]) / 10).add("estimated_pm10_0_ug_m3", ((b[6] & 0x3f) << 8 | b[7]) / 10).add("mic", "CRC");
    return one(sink, r);
}

// the part WH45 and WH46 share
struct Air { int bars; double temp, pm25, pm10; int humidity, co2; std::string id; };
Air air(const Bytes& b) {
    Air a;
    a.id = hexText("%06x", b[1] << 16 | b[2] << 8 | b[3]);
    a.temp = ((((b[4] & 7) << 8) | b[5]) - 400) / 10.0;
    a.humidity = b[6];
    a.bars = (b[7] & 0x40) >> 4 | b[9] >> 6;
    a.pm25 = ((b[7] & 0x3f) << 8 | b[8]) / 10.0;
    a.pm10 = ((b[9] & 0x3f) << 8 | b[10]) / 10.0;
    a.co2 = be16(b, 11);
    return a;
}

int wh45(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 170 || rows[0].size() > 240) return kRejectLength;
    Bytes b;
    const int bad = family(rows, 0x45, 15, b);
    if (bad) return bad;
    const Air a = air(b);
    Record r = rec("Fineoffset-WH45");
    r.add("id", a.id).add("battery_ok", std::min(1.0, a.bars * 0.2)).add("temperature_C", a.temp).add("humidity", a.humidity)
        .add("pm2_5_ug_m3", a.pm25).add("pm10_ug_m3", a.pm10).add("co2_ppm", a.co2).add("ext_power", a.bars == 6 ? 1 : 0).add("mic", "CRC");
    return one(sink, r);
}

int wh46(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    const int bad = family(rows, 0x46, 21, b);
    if (bad) return bad;
    const Air a = air(b);
    Record r = rec("Fineoffset-WH46");
    r.add("id", a.id).add("battery_ok", a.bars > 1 ? 1 : 0).add("battery_pct", std::min(100, 20 * a.bars)).add("temperature_C", a.temp)
        .add("humidity", a.humidity).add("pm1_ug_m3", be16(b, 13) / 10.0).add("pm2_5_ug_m3", a.pm25).add("pm4_ug_m3", be16(b, 15) / 10.0)
        .add("pm10_ug_m3", a.pm10).add("co2_ppm", a.co2).add("unknown", be16(b, 17)).add("ext_power", a.bars == 6 ? 1 : 0).add("mic", "CRC");
    return one(sink, r);
}

int wh52(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 200) return kRejectLength;
    Bytes b;
    const int bad = family(rows, 0xa2, 24, b);
    if (bad) return bad;
    const int millivolts = b[20] * 20;
    Record r = rec("Fineoffset-WH52");
    r.add("id", hexText("%06x", b[1] << 16 | b[2] << 8 | b[3])).add("temperature_C", ((b[4] & 0x1f) << 8 | b[5]) / 10.0 - 40)
        .add("moisture", b[6]).add("conductivity_uS_cm", (lo(b[8]) << 16 | b[9] << 8 | b[10]) / 25.6)
        .add("battery_ok", std::clamp((millivolts - 1300) / 300.0, 0.0, 1.0)).add("battery_mV", millivolts).add("boost", b[4] >> 5)
        .add("mic", "CRC");
    return one(sink, r);
}

int wh55(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t pattern[4] = {0xaa, 0x2d, 0xd4, 0x55};
    const unsigned at = rows[0].find(pattern, 32);
    if (at >= rows[0].size()) return kRejectNotMine;
    if (at + 96 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(at + 24, 72);
    if (crc8(b.data(), 9, 0x31, 0)) return kRejectIntegrity;
    Record r = rec("Fineoffset-WH55");
    r.add("id", hexText("%05X", be16(b, 2))).add("channel", hi(b[1]) + 1).add("battery_ok", b[4] * 0.2).add("raw_value", be16(b, 5))
        .add("sensitivity", b[7] >> 7).add("alarm", (b[7] >> 6) & 1).add("mic", "CRC");
    return one(sink, r);
}

int wn34(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    Bytes b;
    if (!synced(rows[0], 9, b) || (b[0] != 0x34 && b[0] != 0x38)) return kRejectNotMine;
    if (!crcAndSum(b, 9)) return kRejectIntegrity;
    const int sub = hi(b[4]);
    int t = lo(b[4]) << 8 | b[5];
    if (t & 0x800) t -= 0x1000;
    const int millivolts = (b[6] & 0x7f) * 20;
    const int bars = millivolts > 1440 ? 5 : millivolts > 1380 ? 4 : millivolts > 1300 ? 3 : millivolts > 1200 ? 2 : 1;
    Record r = rec(b[0] == 0x38 ? "Fineoffset-WN38" : sub == 4 ? "Fineoffset-WN34D" : "Fineoffset-WN34");
    r.add("id", hexText("%x", b[1] << 16 | b[2] << 8 | b[3])).add("battery_ok", (bars - 1) * 0.25).add("battery_mV", millivolts)
        .add("temperature_C", sub == 4 ? t / 10.0 : t / 10.0 - 40).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch03() {
    return {{18, wh2},     {32, wh1080},  {69, wh1050},     {78, fineoffsetFsk}, {79, wh0530},   {142, wh51},
            {155, wh1080Fsk}, {190, wh31l}, {219, wh45},    {221, wn34},         {246, tfa303151}, {251, wh55},
            {262, wh46},   {283, wh43},   {353, wh52},      {356, rosenborg}};
}

}  // namespace dect2::subghz
