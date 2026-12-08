// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Bresser, Nexus, Prologue, Rubicson, Hideki and Alecto sensors. Bytes are numbered from the start of the message, MSB first.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>
#include <initializer_list>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string hexNumber(unsigned v, int width) {
    char s[12];
    snprintf(s, sizeof s, "%0*x", width, v);
    return s;
}
std::string hexText(const uint8_t* d, size_t n) {
    std::string s;
    for (size_t i = 0; i < n; i++) s += hexNumber(d[i], 2);
    return s;
}
int hi(uint8_t b) { return b >> 4; }
int lo(uint8_t b) { return b & 15; }
int signed12(int v) { return v & 0x800 ? v - 0x1000 : v; }

// the decimal number written by `count` nibbles from nibble `from`
int digits(const Bytes& b, unsigned from, unsigned count) {
    int v = 0;
    for (unsigned i = from; i < from + count; i++) v = v * 10 + (i & 1 ? lo(b[i / 2]) : hi(b[i / 2]));
    return v;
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

// `n` bytes after the sync pattern in the only row; empty unless more than `need` bits follow it
Bytes afterSync(const BitRows& rows, std::initializer_list<uint8_t> sync, unsigned n, unsigned need) {
    const Bytes pat(sync);
    const unsigned bits = (unsigned)pat.size() * 8;
    const unsigned at = rows[0].find(pat.data(), bits);
    if (at >= rows[0].size() || rows[0].size() - at - bits < need) return {};
    return rows[0].extract(at + bits, 8 * n);
}

// ---------------------------------------------------------------- Bresser

int bresser7in1(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 160) return kRejectLength;
    Bytes b = afterSync(rows, {0xaa, 0xaa, 0xaa, 0x2d, 0xd4}, 25, 169);
    if (b.empty()) return kRejectNotMine;
    if (!b[21]) return kRejectContent;
    const int type = hi(b[6]), channel = b[6] & 7;
    const bool startup = !(b[6] & 8);
    for (uint8_t& v : b) v ^= 0xaa;
    if (((b[0] << 8 | b[1]) ^ lfsrDigest16(&b[2], 23, 0x8810, 0xba95)) != 0x6df1) return kRejectIntegrity;
    const int id = b[2] << 8 | b[3];
    const int battery = (b[15] & 6) == 6 ? 0 : 1;
    if (type == 1 || type == 12 || type == 13) {
        const bool full = type != 12;
        int t = digits(b, 28, 3);
        if (t > 600) t -= 1000;
        const int light = digits(b, 34, 6);
        Record r = rec("Bresser-7in1");
        r.add("id", id).addIf(startup, "startup", 1).add("temperature_C", t / 10.0).add("humidity", digits(b, 32, 2));
        if (full) r.add("wind_max_m_s", digits(b, 14, 3) / 10.0).add("wind_avg_m_s", digits(b, 17, 3) / 10.0).add("wind_dir_deg", digits(b, 8, 3));
        r.add("rain_mm", digits(b, 20, 6) / 10.0);
        if (full) r.add("light_klx", light / 1000.0).add("light_lux", (double)light).add("uvi", digits(b, 40, 3) / 10.0);
        if (type == 13 && hi(b[23]) < 10) r.add("temperature_1_C", hi(b[22]) * 10 + lo(b[22]) + hi(b[23]) / 10.0);
        r.add("battery_ok", battery).add("mic", "CRC");
        return one(sink, r);
    }
    if (type != 8 && type != 10 && type != 11) return kRejectNotMine;
    Record r = rec(type == 8 ? "Bresser-7in1" : type == 10 ? "Bresser-CO2" : "Bresser-HCHOVOC");
    r.add("id", id).add("channel", channel).addIf(startup, "startup", 1).add("battery_ok", battery);
    if (type == 8) {
        r.addIf(lo(b[10]) != 15, "pm2_5_ug_m3", digits(b, 21, 4)).addIf(lo(b[12]) != 15, "pm10_0_ug_m3", digits(b, 25, 4));
    } else if (type == 10) {
        r.addIf(lo(b[5]) != 15, "co2_ppm", digits(b, 8, 4));
    } else {
        r.addIf(lo(b[5]) != 15, "hcho_ppb", digits(b, 8, 4)).addIf(lo(b[22]) != 15, "voc_level", lo(b[22]));
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

// ---- garden set: b0..b32 as received, payload from b11

int le16(const Bytes& b, unsigned i) { return b[i] | b[i + 1] << 8; }
int sle16(const Bytes& b, unsigned i) { return (int16_t)le16(b, i); }
uint32_t le32(const Bytes& b, unsigned i) { return (uint32_t)le16(b, i) | (uint32_t)le16(b, i + 2) << 16; }

Value plans(const Bytes& b, unsigned len) {
    static const char* const modes[8] = {"unknown", "every day", "odd days", "even days", "weekly", "unknown", "unknown", "unknown"};
    Value a = Value::array();
    const unsigned n = (len - 1) / 7;
    for (unsigned i = 0; i < n && i < 2; i++) {
        const uint8_t* p = &b[12 + 7 * i];
        Value v;
        v.add("plan", i + 1).add("enabled", p[0] >> 7).add("irrigation", p[2] & 0x80 ? "misting" : "normal")
            .add("start_hour", (p[2] & 7) << 2 | p[1] >> 6).add("start_minute", p[1] & 0x3f).add("day_mode", modes[(p[2] >> 3) & 7])
            .add("weekday_mask", p[0] & 0x7f).add("duration_s", p[3] | p[4] << 8).add("water_limit_l", (p[5] | p[6] << 8) / 10.0);
        a.push(v);
    }
    return a;
}

void soilReading(Record& r, const Bytes& b, unsigned battery, unsigned moisture, unsigned temp, int rssi) {
    r.add("temperature_F", sle16(b, temp) / 10.0).add("moisture", b[moisture]).addIf(rssi >= 0, "soil_rssi", rssi)
        .add("battery_ok", b[battery] & 0x10 ? 0 : 1).add("battery_level", b[battery] & 15);
}

int garden(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() > 2000) return kRejectLength;
    const Bytes b = afterSync(rows, {0xaa, 0xf3, 0xe9, 0x10, 0x5e, 0x51}, 33, 264);
    if (b.empty()) return kRejectNotMine;
    if (crc16(b.data(), 33, 0x1021, 0xd636)) return kRejectIntegrity;
    const unsigned len = b[10], type = b[9];
    if (len > 20) return kRejectContent;
    const uint32_t target = le32(b, 0), source = le32(b, 4);
    const unsigned top = source >> 24;
    const char* model = top == 0x47 ? "Bresser-SoilMoisture" : top == 0x1f ? "Bresser-WaterTimer" : top == 0x01 ? "Bresser-Gateway" : "Bresser-Garden";

    const char* name = "Unknown msg";
    Record h, f;   // fields ahead of the recipient, and after the message type
    bool ack = false, length = false, msg = false, station = false;
    const std::string payload = hexText(&b[11], len);
    if (type == 0x01 && (len == 7 || len == 8)) {
        name = "Init Pairing";
        h.add("device_type", b[11]);
        f.add("firmware", b[17]);
        length = msg = true;
    } else if (type == 0x81 && len == 16) {
        name = "Pairing ack";
        ack = length = msg = true;
    } else if (type == 0x03 && len == 7) {
        name = "Soil telemetry";
        station = true;
        h.add("device_type", b[11]);
        soilReading(f, b, 12, 14, 16, -1);
    } else if ((type == 0x09 || type == 0x0a) && len == 9) {
        name = type == 0x09 ? "Soil telemetry" : "Relay telemetry";
        station = true;
        h.add("device_type", b[11]).add("sensor_number", b[12]);
        soilReading(f, b, 14, 16, 18, type == 0x0a ? b[13] : -1);
    } else if ((type == 0x83 || type == 0x84 || type == 0x89 || type == 0x8a) && len == 1) {
        name = "Acknowledgement";
        ack = length = true;
    } else if (type == 0x04 && len == 14) {
        name = "Watering";
        station = true;
        h.add("sensor_number", b[11]);
        f.add("programme", b[14] << 8 | b[15]).add("cycle_counter", le16(b, 16))
            .add("trigger", b[18]).add("water_usage_l", le16(b, 19) / 10.0).add("duration_s", le16(b, 23));
    } else if (type == 0x85 && len == 15) {
        name = "Schedule config";
        f.add("default_duration_s", le16(b, 12)).add("mist_run_s", le16(b, 14)).add("mist_interval_s", le16(b, 16)).add("sensor_number", b[18])
            .add("stop_moisture", b[19]).add("unknown", b[22]).add("flow_rate", (int)(int8_t)b[24]);
    } else if (type == 0x20 && (len == 2 || len == 3)) {
        name = "Config change";
        f.add("config_counter", b[11]).addIf(len == 3 && b[12] == 4, "rf_channel", b[13]);
    } else if (type == 0x86 && (len == 8 || len == 15)) {
        name = "Schedule";
        f.add("more_parts", b[11] ? 1 : 0).add("plans", plans(b, len));
    } else if (type == 0x21 && len >= 3) {
        const bool run = b[12] == 2;
        const int seconds = len >= 5 ? b[14] | b[15] << 8 : b[14];
        name = !run ? "Heartbeat" : b[13] ? "Run start" : "Run stop";
        if (run) f.add("mode", b[13]);
        f.addIf(len >= 4, run ? "duration_s" : "heartbeat_interval_s", seconds);
        msg = true;
    } else if (type == 0xa0) {
        name = "Acknowledgement";
        ack = msg = true;
    } else if (type == 0xa1) {
        const bool run = len >= 13 && b[13] == 0x9f && b[18] == 0x81 && b[21] == 0xad;
        name = run ? "Run response" : "Beacon";
        if (run) f.add("trigger", b[12]).add("water_usage_l", le16(b, 14) / 10.0).add("remaining_s", le16(b, 19)).add("duration_s", le16(b, 22));
        ack = msg = true;
    } else if (type == 0x82 && len >= 2) {
        name = "Status response";
        f.add("config_counter", b[12]).addIf(len >= 5, "gateway_time", b[13] | b[14] << 8 | b[15] << 16);
        msg = true;
    } else if (type == 0x88 && len >= 3) {
        name = "Moisture response";
        f.add("moisture", b[13]);
        msg = true;
    } else if (type == 0x02 || type == 0x05 || type == 0x06 || type == 0x08) {
        name = type == 0x02 ? "Status report" : type == 0x05 ? "Config request" : type == 0x06 ? "Schedule request" : "Moisture request";
        if (type == 0x02 && len >= 15 && b[20] == 0x81 && b[23] == 0xad)
            f.add("trigger", b[14]).add("water_usage_l", le16(b, 16) / 10.0).add("remaining_s", le16(b, 21)).add("duration_s", le16(b, 24));
        length = msg = true;
    } else {
        ack = length = msg = true;
    }

    Record r = rec(model);
    r.add("msg_name", name).add("id", source);
    for (const Field& x : h.fields) r.add(x.key, x.value);
    r.add(station ? "station_id" : "target_id", target).add("msg_counter", b[8]).addIf(ack, "acknowledgement", type >> 7).add("msg_type", type);
    for (const Field& x : f.fields) r.add(x.key, x.value);
    r.addIf(length, "msg_length", len).addIf(msg, "msg", payload).add("mic", "CRC");
    return one(sink, r);
}

int leakage(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 160 || rows[0].size() > 440) return kRejectLength;
    const Bytes b = afterSync(rows, {0xaa, 0xaa, 0x2d, 0xd4}, 18, 144);
    if (b.empty()) return kRejectNotMine;
    if (crc16(&b[2], 5, 0x1021, 0) != (b[0] << 8 | b[1])) return kRejectIntegrity;
    const int channel = b[6] & 7, alarm = b[7] >> 7;
    if (hi(b[6]) != 5 || !channel || alarm == ((b[7] >> 6) & 1)) return kRejectContent;
    Record r = rec("Bresser-Leakage");
    r.add("id", (int)((uint32_t)b[2] << 24 | (uint32_t)(b[3] << 16 | b[4] << 8 | b[5]))).add("channel", channel).add("battery_ok", b[7] & 0x30 ? 1 : 0).add("alarm", alarm).addIf(!(b[6] & 8), "startup", 1);
    return one(sink, r);
}

int lightning(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 112 || rows[0].size() > 440) return kRejectLength;
    Bytes b = afterSync(rows, {0xaa, 0xaa, 0x2d, 0xd4}, 10, 80);
    if (b.empty()) return kRejectNotMine;
    if (hi(b[6]) != 9 || (b[6] & 7)) return kRejectContent;
    const bool startup = !(b[6] & 8), low = b[5] & 8;
    for (uint8_t& v : b) v ^= 0xaa;
    if (((b[0] << 8 | b[1]) ^ lfsrDigest16(&b[2], 8, 0x8810, 0xabf9)) != 0x899e) return kRejectIntegrity;
    Record r = rec("Bresser-Lightning");
    r.add("id", b[2] << 8 | b[3]).addIf(startup, "startup", 1).add("battery_ok", low ? 0 : 1).add("storm_dist_km", b[7])
        .add("strike_count", hi(b[4]) * 100 + lo(b[4]) * 10 + hi(b[5])).add("unknown1", lo(b[5]) << 8 | b[6])
        .add("unknown2", b[8] << 8 | b[9]).add("mic", "CRC");
    return one(sink, r);
}

int st1005h(BitRows& rows, const RecordSink& sink) {
    const int at = rows.findRepeated(3, 38);
    if (at < 0 || rows[(unsigned)at].size() != 38) return kRejectLength;
    const Row& row = rows[(unsigned)at];
    if (row.bit(0)) return kRejectNotMine;
    auto bits = [&](unsigned from, unsigned n) {
        int v = 0;
        for (unsigned i = from; i < from + n; i++) v = v << 1 | row.bit(i);
        return v;
    };
    Bytes c = row.extract(1, 32);
    c[3] &= 0xfe;
    const unsigned sum = sumNibbles(c.data(), 4) & 0x3f;
    if (!sum || (int)sum != bits(32, 6)) return kRejectIntegrity;
    const int channel = bits(11, 2) + 1, humidity = bits(25, 7);
    const double t = signed12(bits(13, 12)) / 10.0;
    if (channel == 4 || humidity > 110 || t < -30 || t > 160) return kRejectContent;
    Record r = rec("Bresser-ST1005H");
    r.add("id", bits(1, 8)).add("channel", channel).add("battery_ok", bits(9, 1) ? 0 : 1).add("button", bits(10, 1)).add("temperature_C", t)
        .add("humidity", humidity).add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- 36 bit thermometers

// the first row seen `repeats` times with `least`..`most` bits, as five bytes; empty when there is none
Bytes repeated(const BitRows& rows, unsigned repeats, unsigned least, unsigned most) {
    const int at = rows.findRepeated(repeats, least);
    if (at < 0 || rows[(unsigned)at].size() > most) return {};
    return rows[(unsigned)at].extract(0, 40);
}

bool rubicsonCrc(const Bytes& b) {
    const uint8_t m[5] = {b[0], b[1], b[2], (uint8_t)(b[3] & 0xf0), (uint8_t)((b[3] & 15) << 4 | b[4] >> 4)};
    return crc8(m, 5, 0x31, 0x6c) == 0;
}

int nexus(BitRows& rows, const RecordSink& sink) {
    const Bytes b = repeated(rows, 3, 36, 37);
    if (b.empty()) return kRejectLength;
    if (hi(b[3]) != 15 || (!b[0] && !b[2] && !b[3]) || (b[0] == 0xff && b[2] == 0xff && b[3] == 0xff)) return kRejectContent;
    const int channel = (b[1] >> 4) & 3;
    if (channel == 3 || rubicsonCrc(b)) return kRejectNotMine;
    const int humidity = lo(b[3]) << 4 | hi(b[4]);
    if (humidity > 100) return kRejectContent;
    Record r = rec(humidity ? "Nexus-TH" : "Nexus-T");
    r.add("id", b[0]).add("channel", channel + 1).add("battery_ok", b[1] >> 7).add("temperature_C", signed12(lo(b[1]) << 8 | b[2]) / 10.0)
        .addIf(humidity != 0, "humidity", humidity).addIf((b[1] & 0x40) != 0, "test", 1);
    return one(sink, r);
}

int nexusSauna(BitRows& rows, const RecordSink& sink) {
    const Bytes b = repeated(rows, 3, 36, 37);
    if (b.empty()) return kRejectLength;
    if (lo(b[1]) != 15 || ((b[1] >> 4) & 3) != 3 || !b[0] || !(b[4] & 0x10) || (b[0] == 0xff && b[2] == 0xff && b[3] == 0xff)) return kRejectNotMine;
    Record r = rec("Nexus-Sauna");
    r.add("id", b[0]).add("channel", 4).add("battery_ok", b[1] >> 7).add("temperature_C", (int16_t)(b[2] << 8 | b[3]) / 10.0)
        .addIf((b[1] & 0x40) != 0, "test", 1);
    return one(sink, r);
}

int prologue(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || (rows[0].size() >= 1 && rows[0].size() <= 8)) return kRejectLength;
    const Bytes b = repeated(rows, 4, 36, 37);
    if (b.empty()) return kRejectLength;
    const int subtype = hi(b[0]);
    if (subtype != 9 && subtype != 5) return kRejectNotMine;
    const int humidity = lo(b[3]) << 4 | hi(b[4]);
    Record r = rec("Prologue-TH");
    r.add("subtype", subtype).add("id", lo(b[0]) << 4 | hi(b[1])).add("channel", (b[1] & 3) + 1).add("battery_ok", (b[1] >> 3) & 1)
        .add("temperature_C", signed12(b[2] << 4 | hi(b[3])) / 10.0).addIf(humidity != 0xcc, "humidity", humidity).add("button", (b[1] >> 2) & 1);
    return one(sink, r);
}

int rubicson(BitRows& rows, const RecordSink& sink) {
    const Bytes b = repeated(rows, 3, 36, 38);
    if (b.empty()) return kRejectLength;
    if (hi(b[3]) != 15) return kRejectNotMine;
    if (!rubicsonCrc(b)) return kRejectIntegrity;
    Record r = rec("Rubicson-Temperature");
    r.add("id", b[0]).add("channel", ((b[1] >> 4) & 3) + 1).add("battery_ok", b[1] >> 7).add("temperature_C", signed12(lo(b[1]) << 8 | b[2]) / 10.0)
        .add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Hideki

int hidekiRow(const Row& row, const RecordSink& sink) {
    const unsigned symbols = (row.size() + 4) / 9;
    if (symbols != 8 && symbols != 9 && symbols != 10 && symbols != 14) return kRejectLength;
    unsigned start = 0;
    for (unsigned n = 9; n >= 6 && !start; n--) {
        unsigned v = 0;
        for (unsigned i = 0; i < n; i++) v = v << 1 | (unsigned)row.bit(i);
        if (v == 0x0d) start = n;
    }
    if (!start) return kRejectNotMine;
    Bytes p(symbols - 1);
    for (unsigned k = 0; k < p.size(); k++) {
        const unsigned at = start + 9 * k;
        if (at + 9 > row.size()) return kRejectLength;
        p[k] = (uint8_t)~row.byteAt(at);
        if (parity8(p[k]) != (row.bit(at + 8) ^ 1)) return kRejectIntegrity;
    }
    if (xorBytes(p.data(), p.size() - 1) || crc8(p.data(), p.size(), 0x07, 0)) return kRejectIntegrity;
    reverseBuffer(p.data(), p.size());
    if (((p[1] >> 1) & 0x1f) + 2u != p.size()) return kRejectContent;
    int channel = p[0] >> 5;
    if (channel >= 5) channel--;
    const bool rain = symbols == 9;
    Record r = rec(rain ? "Hideki-Rain" : symbols == 10 ? "Hideki-TS04" : symbols == 14 ? "Hideki-Wind" : "Hideki-Temperature");
    r.add("id", p[0] & 15).add("channel", channel);
    if (rain) {
        r.add("battery_ok", (p[1] >> 6) & 1).add("rain_mm", (p[4] << 8 | p[3]) * 0.7).add("mic", "CRC");
        return one(sink, r);
    }
    double t = (lo(p[4]) * 100 + hi(p[3]) * 10 + lo(p[3])) / 10.0;
    if (!(p[4] & 0x80)) t = -t;
    r.add("battery_ok", (p[4] >> 6) & 1).add("temperature_C", t);
    if (symbols == 10) r.add("humidity", hi(p[5]) * 10 + lo(p[5]));
    if (symbols == 14) {
        static const int approach[4] = {0, 1, -1, 2};
        static const int dir[16] = {0, 15, 13, 14, 9, 10, 12, 11, 1, 2, 4, 3, 8, 7, 5, 6};
        r.add("wind_avg_mi_h", (lo(p[8]) * 100 + hi(p[7]) * 10 + lo(p[7])) / 10.0)
            .add("wind_max_mi_h", (hi(p[9]) * 100 + lo(p[9]) * 10 + hi(p[8])) / 10.0)
            .add("wind_approach", approach[(p[10] >> 2) & 3]).add("wind_dir_deg", dir[hi(p[10])] * 22.5);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int hideki(BitRows& rows, const RecordSink& sink) {
    int why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        const int got = hidekiRow(rows[i], sink);
        if (got > 0) return got;
        why = got;
    }
    return why;
}

// ---------------------------------------------------------------- Alecto

bool alectoSum(const Bytes& b) {
    int s = 0;
    for (int i = 0; i < 4; i++) {
        const uint8_t v = reverse8(b[i]);
        s += hi(v) + lo(v);
    }
    const int c = (b[1] & 0x7f) == 0x6c ? s + 7 : 15 - s;
    return (reverse8((uint8_t)(c & 15)) >> 4) == hi(b[4]);
}

int alecto(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 7 || rows[1].size() != 36) return kRejectLength;
    auto bytes = [&](unsigned i) { return i < rows.size() ? rows[i].extract(0, 40) : Bytes(5, 0); };
    const Bytes b = bytes(1), c = bytes(5);
    if (b[0] != c[0] || bytes(2)[0] != bytes(6)[0] || lo(b[4]) || lo(c[4]) || !c[0] || !c[1]) return kRejectContent;
    if (!alectoSum(b) || !alectoSum(c)) return kRejectIntegrity;
    const int id = reverse8(b[0]), channel = (b[0] >> 2) & 3, battery = b[1] & 0x80 ? 0 : 1;
    if (((b[1] >> 5) & 3) == 3) {
        if (lo(b[1]) == 0x0c) {
            Record r = rec("AlectoV1-Rain");
            r.add("id", id).add("channel", channel).add("battery_ok", battery).add("rain_mm", (reverse8(b[3]) << 8 | reverse8(b[2])) * 0.25)
                .add("mic", "CHECKSUM");
            return one(sink, r);
        }
        unsigned k = 0;
        if ((b[1] & 0x0e) == 0x0e) k = 4;
        else if ((b[1] & 0x0e) != 0x08 || b[2]) return kRejectContent;
        const Bytes speed = bytes(1 + k), gust = bytes(5 + k);
        Record r = rec("AlectoV1-Wind");
        r.add("id", id).add("channel", channel).add("battery_ok", battery).add("wind_avg_m_s", reverse8(speed[3]) * 0.2)
            .add("wind_max_m_s", reverse8(gust[3]) * 0.2).add("wind_dir_deg", reverse8(gust[2]) << 1 | (gust[1] & 1)).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    for (unsigned i = 3; i <= 6; i++) if (bytes(i)[0] != bytes(2)[0]) return kRejectContent;
    if (lo(bytes(3)[4])) return kRejectContent;
    const int t = signed12(reverse8(b[2]) << 4 | hi(reverse8(b[1])));
    const uint8_t h = reverse8(b[3]);
    const int humidity = hi(h) * 10 + lo(h);
    if (humidity > 100) return kRejectContent;
    Record r = rec("AlectoV1-Temperature");
    r.add("id", id).add("channel", channel).add("battery_ok", battery).add("temperature_C", t / 10.0).add("humidity", humidity).add("mic", "CHECKSUM");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch05() {
    return {{2, rubicson}, {3, prologue}, {16, alecto}, {19, nexus}, {42, hideki}, {173, bresser7in1}, {247, leakage}, {249, lightning},
            {268, st1005h}, {279, nexusSauna}, {384, garden}};
}

}  // namespace dect2::subghz
