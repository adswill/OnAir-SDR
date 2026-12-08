// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LaCrosse, Klimalogg and Oregon Scientific sensors. Bytes are MSB first from the stated start.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <algorithm>
#include <cmath>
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

// closes an Oregon record with the kind of check it passed
int checked(const RecordSink& sink, Record& r, const char* mic = "CHECKSUM") {
    r.add("mic", mic);
    return one(sink, r);
}

int hi(uint8_t b) { return b >> 4; }
int lo(uint8_t b) { return b & 15; }
bool bcd(uint8_t b) { return hi(b) <= 9 && lo(b) <= 9; }
uint8_t swapNibbles(uint8_t b) { return (uint8_t)(b << 4 | b >> 4); }
bool within(double v, double a, double b) { return v >= a && v <= b; }

// position just past the first match of a whole byte pattern, size() when there is none
unsigned after(const Row& r, const Bytes& pattern, unsigned from = 0) {
    const unsigned bits = (unsigned)pattern.size() * 8;
    const unsigned at = r.find(pattern.data(), bits, from);
    return at >= r.size() ? r.size() : at + bits;
}

// n bytes that follow the pattern; false when the pattern is missing or the row ends early
bool following(const Row& r, const Bytes& pattern, unsigned n, Bytes& out) {
    const unsigned at = after(r, pattern);
    if (at >= r.size() || at + 8 * n > r.size()) return false;
    out = r.extract(at, 8 * n);
    return true;
}

// ---------------------------------------------------------------- LaCrosse

int tx22(const Row& row, const RecordSink& sink) {
    const unsigned at = after(row, {0xaa, 0xaa, 0x2d, 0xd4});
    if (at >= row.size()) return kRejectNotMine;
    const unsigned have = std::min(64u, (row.size() - at) / 8);
    const Bytes b = row.extract(at, 8 * have);
    unsigned count = 0;
    for (const unsigned n : {5u, 3u, 2u, 1u}) {
        if (2 * n + 4 <= have && crc8(b.data(), 2 + 2 * n, 0x31, 0) == b[2 + 2 * n]) { count = n; break; }
    }
    if (!count) return kRejectIntegrity;
    double temp = 0, rain = 0, avg = 0, gust = 0;
    int hum = 0, dir = 0;
    bool hasTemp = false, hasHum = false, hasRain = false, hasWind = false, hasGust = false;
    for (unsigned k = 0; k < count; k++) {
        const uint8_t a = b[2 + 2 * k], c = b[3 + 2 * k];
        const int value = lo(a) << 8 | c, digits = lo(a) * 100 + hi(c) * 10 + lo(c);
        switch (hi(a)) {
        case 0: temp = (digits - 400) * 0.1; hasTemp = true; break;
        case 1: hum = digits; hasHum = true; break;
        case 2: rain = value * 0.518; hasRain = true; break;
        case 3: dir = (int)(lo(a) * 22.5); avg = c * 0.1; hasWind = true; break;
        case 4: gust = value * 0.1; hasGust = true; break;
        default: break;
        }
    }
    if (!hasTemp && !hasHum && !hasRain && !hasWind && !hasGust) return kRejectContent;
    Record r = rec("LaCrosse-TX22UIT");
    r.add("id", b[0]).add("flags", b[1])
        .addIf(hasTemp && temp > -40 && temp <= 70, "temperature_C", temp)
        .addIf(hasHum && hum > 0 && hum <= 100, "humidity", hum)
        .addIf(hasRain, "rain_mm", rain)
        .addIf(hasWind && avg <= 200, "wind_avg_km_h", avg)
        .addIf(hasGust && gust <= 200, "wind_gust_km_h", gust)
        .addIf(hasWind, "wind_dir_deg", dir)
        .add("mic", "CRC");
    return one(sink, r);
}

int tx22Fsk(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    return tx22(rows[0], sink);
}

int tx22Ook(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    Row r = rows[0];
    r.invert();
    return tx22(r, sink);
}

int tx31(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t sync[4] = {0xaa, 0xaa, 0x2d, 0xd4};
    const Row& row = rows[0];
    const unsigned at = row.find(sync, 32);
    if (at >= row.size()) return kRejectNotMine;
    const unsigned have = (row.size() - at) / 8;
    if (have < 9 || have > 20) return kRejectLength;
    const Bytes m = row.extract(at, 8 * have);
    const unsigned count = m[5] & 7;
    if (7 + 2 * count > have) return kRejectLength;
    if (crc8(m.data() + 4, 2 + 2 * count, 0x31, 0) != m[6 + 2 * count]) return kRejectIntegrity;
    const bool external = !(m[5] & 0x10);
    Record r = rec("LaCrosse-TX31UIT");
    r.add("id", lo(m[4]) << 2 | m[5] >> 6).add("battery_ok", m[5] & 0x08 ? 0 : 1);
    for (unsigned k = 0; k < count; k++) {
        const uint8_t a = m[6 + 2 * k], c = m[7 + 2 * k];
        const int d1 = lo(a), d2 = hi(c), d3 = lo(c);
        switch (hi(a)) {
        case 0: r.add("temperature_C", 10 * d1 + d2 + 0.1 * d3 - 40); break;
        case 1: r.add("humidity", 100 * d1 + 10 * d2 + d3); break;
        case 2: r.addIf(external && (d1 << 8 | c) > 0, "rain", d1 << 8 | c); break;
        case 3: if (external) r.add("wind_dir_deg", d1 * 22.5).add("wind_avg_km_h", c * 0.36); break;
        case 4: r.addIf(external && !(d1 & 1), "wind_max_km_h", c * 0.36); break;
        default: break;
        }
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int tx34(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[3] = {0xa2, 0xdd, 0x40};
    int n = 0, why = kRejectNotMine;
    for (unsigned i = 0; i < rows.size(); i++) {
        const unsigned at = rows[i].find(sync, 20);
        if (at >= rows[i].size()) continue;
        if (at + 60 > rows[i].size()) { why = kRejectLength; continue; }
        const Bytes b = rows[i].extract(at + 20, 40);
        if (crc8(b.data(), 4, 0x31, 0) != b[4]) { why = kRejectIntegrity; continue; }
        if (hi(b[0]) != 5) { why = kRejectContent; continue; }
        const int count = b[2] << 8 | b[3];
        Record r = rec("LaCrosse-TX34IT");
        r.add("id", lo(b[0]) << 2 | b[1] >> 6).add("battery_ok", b[1] & 0x10 ? 0 : 1).add("newbattery", (b[1] >> 5) & 1)
            .add("rain_mm", count * 0.222).add("rain_raw", count).add("mic", "CRC");
        n += one(sink, r);
    }
    return n ? n : why;
}

const Bytes kViewSync = {0xd2, 0xaa, 0x2d, 0xd4};

int wr1(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 120 || rows[0].size() > 156) return kRejectLength;
    Bytes b;
    if (!following(rows[0], kViewSync, 11, b)) return kRejectNotMine;
    if (!sumBytes(b.data(), 11) || crc8(b.data(), 11, 0x31, 0)) return kRejectIntegrity;
    const double wind = (b[4] << 4 | b[5] >> 4) * 0.1;
    const int dir = lo(b[5]) << 8 | b[6];
    if (wind > 200 || dir > 360) return kRejectContent;
    Record r = rec("LaCrosse-WR1");
    r.add("id", b[0] << 16 | b[1] << 8 | b[2]).add("seq", (b[3] >> 1) & 7).add("flags", b[3] & 0xf1).add("wind_avg_km_h", wind)
        .add("wind_dir_deg", dir).add("rain1", b[7] << 4 | b[8] >> 4).add("rain2", lo(b[8]) << 8 | b[9]).add("mic", "CRC");
    return one(sink, r);
}

void ws6868Header(Record& r, const Bytes& b) {
    r.add("id", b[0] << 16 | b[1] << 8 | b[2]).add("channel", ((b[3] >> 4) & 3) + 1).add("battery_ok", b[3] & 0x80 ? 0 : 1)
        .add("test", (b[3] >> 6) & 1).add("counter", (b[3] >> 1) & 7);
}

int tx232(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    Bytes b;
    if (!following(rows[0], kViewSync, 8, b)) return kRejectNotMine;
    if (!sumBytes(b.data(), 8) || crc8(b.data(), 7, 0x31, 0) != b[7]) return kRejectIntegrity;
    Record r = rec("LaCrosse-TX232TH");
    ws6868Header(r, b);
    r.add("temperature_C", ((b[4] << 4 | b[5] >> 4) - 500) * 0.1).add("humidity", lo(b[5]) << 8 | b[6]).add("mic", "CRC");
    return one(sink, r);
}

int tx231(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    Bytes b;
    if (!following(rows[0], kViewSync, 12, b)) return kRejectNotMine;
    if (!sumBytes(b.data(), 12) || crc8(b.data(), 10, 0x31, 0) != b[10] || (sumBytes(b.data(), 11) & 0xff) != b[11]) return kRejectIntegrity;
    char raw[13];
    std::snprintf(raw, sizeof raw, "%02x%02x%02x%02x%02x%02x", b[4], b[5], b[6], b[7], b[8], b[9]);
    Record r = rec("LaCrosse-TX231RW");
    ws6868Header(r, b);
    r.add("data_raw", std::string(raw)).add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- Klimalogg

int klimalogg(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 88) return kRejectLength;
    Bytes b;
    if (!following(rows[0], {0xb4, 0x2b}, 9, b)) return kRejectNotMine;
    if (b[7] != 0x6a) return kRejectNotMine;
    reverseBuffer(b.data(), b.size());
    if (crc8(b.data(), 9, 0x31, 0)) return kRejectIntegrity;
    const int digits = lo(b[2]) * 100 + hi(b[3]) * 10 + lo(b[3]);
    const int hum = b[4] & 0x7f;
    Record r = rec("Klimalogg-Pro");
    r.add("id", (b[0] & 0x7f) << 8 | b[1]).add("battery_ok", b[5] & 0x80 ? 0 : 1).add("temperature_C", (digits - 400) * 0.1)
        .add("humidity", hum == 0x6a ? 100 : hum).add("sequence_nr", hi(b[6])).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Oregon Scientific

constexpr size_t kOregonBytes = 48;   // longest payload (352 bits) and some zeros

// sum of the first n nibbles against the two that follow, low one first
bool nibbleSum(const Bytes& b, unsigned n) {
    const auto nib = [&](unsigned i) { return i & 1 ? lo(b[i / 2]) : hi(b[i / 2]); };
    unsigned s = 0;
    for (unsigned i = 0; i < n; i++) s += nib(i);
    return (s & 0xff) == (unsigned)(nib(n) + 16 * nib(n + 1));
}

double oregonTemp(const Bytes& b) {
    const double t = (100 * hi(b[5]) + 10 * lo(b[4]) + hi(b[4])) / 10.0 + (b[5] & 7) * 100;
    return b[5] & 0x08 ? -t : t;
}
int oregonHumidity(const Bytes& b) { return 10 * lo(b[6]) + hi(b[6]); }

void oregonHeader(Record& r, const Bytes& b, bool button = false) {
    r.add("id", lo(b[2]) | (b[3] & 0xf0)).add("channel", hi(b[2])).addIf(button, "button", 1).add("battery_ok", b[3] & 0x04 ? 0 : 1);
}

enum class V2 { TempHum, Temp, TempDigits, Wind, Pressure856, Pressure795, PressureWide, Rain, Clock, Uv };
struct V2Type { uint16_t type, mask; unsigned bits; const char* model; unsigned sum; V2 what; };

// matched top to bottom
const V2Type kV2[] = {
    {0x1d20, 0xffff, 68, "Oregon-THGR228N", 15, V2::TempHum},
    {0x1d20, 0xffff, 76, "Oregon-THGR122N", 15, V2::TempHum},
    {0x1d30, 0xffff, 68, "Oregon-THGR968", 15, V2::TempHum},
    {0x1d30, 0xffff, 76, "Oregon-THGR968", 15, V2::TempHum},
    {0x3d00, 0xffff, 94, "Oregon-WGR968", 17, V2::Wind},
    {0x5d60, 0xffff, 92, "Oregon-BHTR968", 19, V2::Pressure856},
    {0x5d50, 0xffff, 84, "Oregon-BTHR918", 19, V2::Pressure795},
    {0x2d10, 0xffff, 80, "Oregon-RGR968", 16, V2::Rain},
    {0xec40, 0xffff, 76, "Oregon-THR228N", 12, V2::Temp},
    {0xec41, 0xffff, 76, "Oregon-AWR129", 12, V2::Temp},
    {0xec40, 0xffff, 64, "Oregon-THN132N", 12, V2::TempDigits},
    {0x0cc3, 0x0fff, 80, "Oregon-RTGN129", 15, V2::TempHum},
    {0xdcc3, 0xffff, 173, "Oregon-RTGR328N", 15, V2::TempHum},
    {0xccc3, 0xffff, 173, "Oregon-RTGR328N", 15, V2::TempHum},
    {0xbcc3, 0xffff, 173, "Oregon-RTGR328N", 15, V2::TempHum},
    {0xacc3, 0xffff, 173, "Oregon-RTGR328N", 15, V2::TempHum},
    {0x9cc3, 0xffff, 173, "Oregon-RTGR328N", 15, V2::TempHum},
    {0x8ce3, 0xffff, 100, "Oregon-RTGR328N", 21, V2::Clock},
    {0x8ae3, 0xffff, 100, "Oregon-RTGR328N", 21, V2::Clock},
    {0x0cc3, 0x0fff, 76, "Oregon-RTGN318", 15, V2::TempHum},
    {0xcc43, 0xffff, 68, "Oregon-THN129", 12, V2::Temp},
    {0x0cd3, 0x0fff, 68, "Oregon-RTHN129", 12, V2::Temp},
    {0x5d53, 0xffff, 92, "Oregon-BTHGN129", 19, V2::PressureWide},
    {0xec70, 0xffff, 148, "Oregon-UVR128", 12, V2::Uv},
    {0xcc23, 0xffff, 173, "Oregon-THGR328N", 15, V2::TempHum},
};

int oregonV2(const Row& row, const RecordSink& sink) {
    const Bytes head = row.extract(0, 56);
    const bool preamble = (head[1] == 0x55 && head[2] == 0x55) || (head[1] == 0xaa && head[2] == 0xaa);
    if (!preamble) return kRejectNotMine;
    unsigned start = 0;
    for (unsigned k = 0; k < 8 && !start; k++) {
        const unsigned word = row.byteAt(24 + k) << 8 | row.byteAt(32 + k);
        if (word == 0x5599 || word == 0xaa99) start = 40 + k;
    }
    if (!start || start >= row.size()) return kRejectNotMine;
    Row data;
    row.manchesterDecode(start, data, 173);
    Bytes b = data.bytes();
    b.resize(kOregonBytes, 0);
    reverseNibbleBuffer(b.data(), b.size());
    const unsigned type = b[0] << 8 | b[1];

    const V2Type* t = nullptr;
    for (const V2Type& e : kV2)
        if ((type & e.mask) == e.type && data.size() == e.bits) { t = &e; break; }
    if (!t) return kRejectNotMine;
    if (!nibbleSum(b, t->sum)) return kRejectIntegrity;

    Record r = rec(t->model);
    if (t->what == V2::Uv) {
        const int uvi = 10 * lo(b[4]) + hi(b[4]);
        if (!bcd(b[4]) || uvi > 25) return kRejectContent;
        r.add("id", lo(b[2]) | (b[3] & 0xf0)).add("uvi", (double)uvi).add("battery_ok", b[3] & 0x04 ? 0 : 1);
        return checked(sink, r);
    }
    oregonHeader(r, b);
    const auto tens = [&](int i) { return 10 * lo(b[i]) + hi(b[i]); };
    switch (t->what) {
    case V2::TempHum: r.add("temperature_C", oregonTemp(b)).add("humidity", oregonHumidity(b)); break;
    case V2::Temp: r.add("temperature_C", oregonTemp(b)); break;
    case V2::TempDigits:
        if (hi(b[5]) > 9 || !bcd(b[4]) || !within(oregonTemp(b), -50, 70)) return kRejectContent;
        r.add("temperature_C", oregonTemp(b));
        break;
    case V2::Wind:
        r.add("wind_max_m_s", lo(b[5]) / 10.0 + hi(b[6]) + lo(b[6]) / 10.0)
            .add("wind_avg_m_s", hi(b[7]) / 10.0 + lo(b[7]) + hi(b[8]) / 10.0)
            .add("wind_dir_deg", (double)(100 * hi(b[5]) + 10 * lo(b[4]) + hi(b[4])));
        break;
    case V2::Pressure856:
    case V2::Pressure795:
        r.add("temperature_C", oregonTemp(b)).add("humidity", oregonHumidity(b))
            .add("pressure_hPa", (lo(b[7]) | (b[8] & 0xf0)) + (t->what == V2::Pressure856 ? 856.0 : 795.0));
        break;
    case V2::PressureWide:
        r.add("temperature_C", oregonTemp(b)).add("humidity", oregonHumidity(b))
            .add("pressure_hPa", (lo(b[7]) | (b[8] & 0xf0)) * 2 + (b[8] & 1) + 600.0);
        break;
    case V2::Rain:
        r.add("rain_rate_mm_h", (100 * lo(b[4]) + 10 * hi(b[4]) + hi(b[5])) / 10.0)
            .add("rain_mm", (10000 * lo(b[7]) + 1000 * hi(b[7]) + 100 * lo(b[6]) + 10 * hi(b[6]) + lo(b[5])) / 10.0);
        break;
    case V2::Clock: {
        char when[40];
        std::snprintf(when, sizeof when, "%04d-%02d-%02dT%02d:%02d:%02d", 2000 + tens(9), hi(b[8]), tens(7), tens(6), tens(5), tens(4));
        r.add("radio_clock", std::string(when));
        break;
    }
    case V2::Uv: break;
    }
    return checked(sink, r);
}

double scaledPower(uint8_t high, uint8_t low) { return std::floor((high << 8 | (low & 0xf0)) * 1.00625); }

double bigEndian(const Bytes& b, int top, int bottom) {
    uint64_t v = 0;
    for (int i = top; i >= bottom; i--) v = v << 8 | b[i];
    return (double)v;
}

// energy monitors sharing the version 3 framing
int owl(Bytes b, unsigned bits, const RecordSink& sink) {
    const uint8_t kind = b[0];
    if (kind >= 0x20 && kind <= 0x24) {
        b[0] &= 0x0f;
        if (!nibbleSum(b, 22)) return kRejectIntegrity;
        const int amps = swapNibbles(b[3]) | hi(b[4]) << 8;
        uint64_t total = 0;
        for (int i = 10; i >= 6; i--) total = total << 8 | swapNibbles(b[i]);
        total = total << 4 | lo(b[5]);
        Record r = rec("Oregon-CM160");
        r.add("id", lo(b[1])).add("power_W", amps * 0.07 * 230).add("energy_kWh", (double)total * 230 / 3600 / 1000 * 1.12);
        return checked(sink, r);
    }
    if (kind == 0x25 || kind == 0x26) {
        const bool three = kind == 0x25;
        b[0] &= 0x0f;
        if (!three && !nibbleSum(b, 23)) return kRejectIntegrity;
        for (auto& v : b) v = swapNibbles(v);
        const int sequence = lo(b[1]), id = b[2] << 8 | (b[1] & 0xf0);
        Record r = rec(three ? "Oregon-CM180i" : "Oregon-CM180");
        r.add("id", id).add("battery_ok", b[3] & (three ? 0x40 : 0x01) ? 0 : 1);
        double energy = 0;
        if (three) {
            static const char* const keys[3] = {"power1_W", "power2_W", "power3_W"};
            for (int k = 0; k < 3; k++) r.add(keys[k], (int)scaledPower(b[4 + 2 * k], b[3 + 2 * k]));
            if (bits >= 140 && !sequence) energy = bigEndian(b, 14, 9) / 3.6e6;
        } else {
            r.add("power_W", (int)scaledPower(b[4], b[3]));
            if (!sequence) energy = bigEndian(b, 10, 5) / 3.6e6;
        }
        r.addIf(energy != 0, "energy_kWh", energy).add("sequence", sequence);
        return three ? one(sink, r) : checked(sink, r);
    }
    if (kind == 0x60) {
        if (crc8(b.data() + 1, 10, 0x07, 0) != swapNibbles(b[11])) return kRejectIntegrity;
        for (int i = 0; i < 12; i++) b[i] = swapNibbles(b[i]);
        Record r = rec("Oregon-CM130");
        r.add("id", b[2]).add("power_W", (b[4] << 8 | b[3]) * 16).add("energy_kWh", bigEndian(b, 9, 6) / 8192);
        return checked(sink, r, "CRC");
    }
    return kRejectNotMine;
}

int oregonV3(const Row& row, const RecordSink& sink) {
    const Bytes head = row.extract(0, 24);
    const bool ones = lo(head[0]) == 15 && head[1] == 0xff && (head[2] & 0xc0) == 0xc0;
    const bool zeros = lo(head[0]) == 0 && head[1] == 0 && !(head[2] & 0xc0);
    if (!ones && !zeros) return kRejectNotMine;

    struct Rule { Bytes pattern; unsigned skip, need; };
    static const Rule rules[] = {
        {{0x00, 0x05}, 16, 56}, {{0x00, 0x46}, 8, 52}, {{0x00, 0x4a}, 8, 84}, {{0x00, 0x00, 0x00, 0x60}, 24, 96}, {{0xff, 0xf5}, 16, 56}};
    unsigned start = 0, bits = 0;
    for (const Rule& rule : rules) {
        const unsigned at = row.find(rule.pattern.data(), (unsigned)rule.pattern.size() * 8);
        if (at >= row.size() || at + rule.skip + rule.need > row.size()) continue;
        start = at + rule.skip;
        bits = std::min(352u, row.size() - start);
        break;
    }
    if (!bits) return kRejectNotMine;
    Bytes b = row.extract(start, bits);
    b.resize(kOregonBytes, 0);
    reverseNibbleBuffer(b.data(), b.size());
    const unsigned type = b[0] << 8 | b[1];

    if ((type & 0xf0ff) == 0xf024 || type == 0xf8b4) {
        if (!nibbleSum(b, 15)) return kRejectIntegrity;
        if (hi(b[5]) > 9 || !bcd(b[4]) || !bcd(b[6]) || !within(oregonTemp(b), -50, 70)) return kRejectContent;
        Record r = rec("Oregon-THGR810");
        oregonHeader(r, b, b[1] & 1);
        r.add("temperature_C", oregonTemp(b)).add("humidity", oregonHumidity(b));
        return checked(sink, r);
    }
    if (type == 0xc844) {
        if (!nibbleSum(b, 12)) return kRejectIntegrity;
        Record r = rec("Oregon-THN802");
        oregonHeader(r, b);
        r.add("temperature_C", oregonTemp(b));
        return checked(sink, r);
    }
    if (type == 0xd874) {
        if (!nibbleSum(b, 13)) return kRejectIntegrity;
        Record r = rec("Oregon-UV800");
        oregonHeader(r, b);
        r.add("uvi", (double)(10 * lo(b[4]) + hi(b[4])));
        return checked(sink, r);
    }
    if (type == 0x2914 || type == 0x2d14) {
        if (!nibbleSum(b, 18)) return kRejectIntegrity;
        if (type == 0x2914)
            for (int i = 4; i <= 8; i++)
                if (!bcd(b[i])) return kRejectContent;
        Record r = rec(type == 0x2914 ? "Oregon-PCR800" : "Oregon-PCR800a");
        oregonHeader(r, b);
        r.add("rain_rate_in_h", (1000 * lo(b[5]) + 100 * hi(b[5]) + 10 * lo(b[4]) + hi(b[4])) / 100.0)
            .add("rain_in", 100 * lo(b[8]) + 10 * hi(b[8]) + lo(b[7]) + hi(b[7]) / 10.0 + lo(b[6]) / 100.0 + hi(b[6]) / 1000.0);
        return checked(sink, r);
    }
    if (type == 0x1984 || type == 0x1994) {
        if (!nibbleSum(b, 17)) return kRejectIntegrity;
        if (lo(b[5]) > 9 || !bcd(b[6]) || !bcd(b[7]) || hi(b[8]) > 9) return kRejectContent;
        const double gust = lo(b[5]) / 10.0 + hi(b[6]) + 10 * lo(b[6]);
        const double avg = hi(b[7]) / 10.0 + lo(b[7]) + 10 * hi(b[8]);
        if (gust > 56 || avg > 56) return kRejectContent;
        Record r = rec("Oregon-WGR800");
        oregonHeader(r, b);
        r.add("wind_max_m_s", gust).add("wind_avg_m_s", avg).add("wind_dir_deg", hi(b[4]) * 22.5);
        return checked(sink, r);
    }
    return owl(b, bits, sink);
}

int oregon(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 56) return kRejectLength;
    const int first = oregonV2(rows[0], sink);
    if (first > 0) return first;
    const int second = oregonV3(rows[0], sink);
    if (second > 0) return second;
    return second != kRejectNotMine ? second : first;
}

int oregonV1(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 32) continue;
        Bytes b = rows[i].extract(0, 32);
        if (b[0] == 0xff && b[1] == 0xff && b[2] == 0xff && b[3] == 0xff) continue;
        reverseBuffer(b.data(), b.size());
        const unsigned s = b[0] + b[1] + b[2];
        const bool folded = b[3] == (s & 0xff) + (s >> 8);
        const bool carried = b[3] == ((s + (s > 0x180 ? 1 : 0)) & 0xff);
        if (!b[3] || (!folded && !carried)) { why = kRejectIntegrity; continue; }
        const double t = lo(b[1]) / 10.0 + hi(b[1]) + 10 * lo(b[2]);
        Record r = rec("Oregon-v1");
        r.add("id", lo(b[0])).add("channel", (b[0] >> 6) + 1).add("battery_ok", b[2] & 0x80 ? 0 : 1)
            .add("temperature_C", b[2] & 0x20 ? -t : t);
        n += checked(sink, r);
    }
    return n ? n : why;
}

int sl109h(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 38);
    if (i < 0 || rows[i].size() != 38) return kRejectLength;
    const Row& row = rows[i];
    const Bytes b = row.extract(0, 38);
    if ((!b[0] && !b[1] && !b[2] && !b[3]) || (!b[0] && !b[1])) return kRejectContent;
    const int chk = hi(b[0]), code = (b[0] >> 2) & 3;
    unsigned s = code;
    for (unsigned k = 0; k < 8; k++) s += row.byteAt(6 + 4 * k) >> 4;
    if ((int)(s & 15) != chk) return kRejectIntegrity;
    const uint8_t hum = row.byteAt(6);
    int t = row.byteAt(14) << 4 | row.byteAt(22) >> 4;
    if (t & 0x800) t -= 0x1000;
    if (code == 3 || !bcd(hum) || !within(t / 10.0, -20, 60)) return kRejectContent;
    Record r = rec("Oregon-SL109H");
    r.add("id", row.byteAt(30)).add("channel", code ? code : 3).add("temperature_C", t / 10.0).add("humidity", hi(hum) * 10 + lo(hum))
        .add("status", row.byteAt(26) >> 4).add("mic", "CHECKSUM");
    return one(sink, r);
}

int wmr500(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    Row row = rows[0];
    row.invert();
    const unsigned at = after(row, {0x55, 0x2c, 0x6e, 0x2c, 0x6e});
    if (at >= row.size()) return kRejectNotMine;
    const unsigned length = row.byteAt(at);
    if (length != 14 && length != 25) return kRejectNotMine;
    const unsigned total = length + 3;
    if (at + 8 * total > row.size()) return kRejectLength;
    const Bytes b = row.extract(at, 8 * total);
    if (crc16(b.data(), total - 2, 0x8005, length == 14 ? 0x4ed0 : 0x1a4c) != (b[total - 2] << 8 | b[total - 1])) return kRejectIntegrity;
    if (length == 14) return kRejectNotMine;
    const int hum = 208 - b[16];
    if (hum < 0 || hum > 100) return kRejectContent;
    Record r = rec("Oregon-WMR500");
    r.add("id", b[8] << 8 | b[9]).add("temperature_C", (b[14] - 169) * 0.7).add("humidity", hum).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch02() {
    return {{12, oregon},  {50, oregonV1}, {54, sl109h}, {150, klimalogg}, {170, wr1},     {206, tx34},
            {240, tx31},   {323, tx22Fsk}, {324, tx22Ook}, {363, wmr500},  {374, tx232},   {375, tx231}};
}

}  // namespace dect2::subghz
