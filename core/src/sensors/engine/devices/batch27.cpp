// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Weather sensors and grill thermometers. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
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

int signed12(unsigned v) { return v & 0x800 ? (int)v - 0x1000 : (int)v; }

bool allZero(const Bytes& b) {
    for (const uint8_t x : b) if (x) return false;
    return true;
}

// `count` bits from `at`, the first one read being the least significant
unsigned lsbFirst(const Row& row, unsigned at, unsigned count) {
    unsigned v = 0;
    for (unsigned i = 0; i < count; i++) v |= (unsigned)row.bit(at + i) << i;
    return v;
}

// XOR of the weights picked by the set bits of x, weight[0] for bit 0
unsigned weighted(unsigned x, const uint8_t (&weight)[8]) {
    unsigned s = 0;
    for (unsigned n = 0; n < 8; n++) if (x >> n & 1) s ^= weight[n];
    return s;
}

int geevonTx19(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeatedPrefix(rows.size() > 5 ? 5 : 3, 72);
    if (k < 0 || rows[(unsigned)k].size() != 73) return kRejectLength;
    Row row = rows[(unsigned)k];
    row.invert();
    const Bytes b = row.extract(0, 72);
    if (b[5] != 0xaa || b[6] != 0x55 || b[7] != 0xaa) return kRejectNotMine;
    if (lfsrDigest8Reverse(b.data(), 8, 0x98, 0x25) != b[8]) return kRejectIntegrity;
    Record r = rec("Geevon-TX191");
    r.add("id", b[0]).add("battery_ok", b[1] & 0x80 ? 0 : 1).add("channel", (b[1] >> 4 & 3) + 1)
        .add("temperature_C", ((b[2] << 4 | b[3] >> 4) - 500) / 10.0).add("humidity", b[4]).add("mic", "CRC");
    return one(sink, r);
}

int genericTemperature(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 10) return kRejectLength;
    for (unsigned k = 1; k < 10; k++) if (rows[k].size() != 24) return kRejectLength;
    const Bytes b = rows[1].extract(0, 24);
    const uint32_t all = (uint32_t)b[0] << 16 | b[1] << 8 | b[2];
    if (all == 0 || all == 0xffffff) return kRejectContent;
    Record r = rec("Generic-Temperature");
    r.add("id", b[0]).add("battery_ok", b[1] >> 6).add("temperature_C", signed12((b[1] & 0x3f) << 6 | b[2] >> 2) / 10.0);
    return one(sink, r);
}

int grillThermometer(BitRows& rows, const RecordSink& sink) {
    bool found = false;
    int t = 0;
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() != 24) continue;
        Row row = rows[k];
        row.invert();
        const Bytes b = row.extract(0, 24);
        const unsigned sum = (b[0] + b[1]) & 0xffu;
        if (!sum || sum != b[2]) continue;
        t = (int16_t)(b[0] << 8 | b[1]);
        found = true;
    }
    if (!found) return kRejectIntegrity;
    const bool overload = t == -1029;
    Record r = rec("RF-T0912");
    r.addIf(!overload, "temperature_F", (double)t).add("overload", overload ? 1 : 0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int gtTmbbq05(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(5, 33);
    if (k < 0 || rows[(unsigned)k].size() != 33) return kRejectLength;
    const Bytes b = rows[(unsigned)k].extract(1, 32);
    if (allZero(b)) return kRejectContent;
    const uint8_t even[4] = {b[0], b[1], b[2], (uint8_t)(b[3] & 0xf0)};
    if (parityBytes(even, 4) || ((sumNibbles(b.data(), 3) + (b[3] >> 4)) & 15) != (b[3] & 15u)) return kRejectIntegrity;
    Record r = rec("GT-TMBBQ05");
    r.add("id", b[0] << 8 | b[2]).add("temperature_F", (double)(((b[3] >> 6) << 8 | b[1]) - 90)).add("mic", "CHECKSUM");
    return one(sink, r);
}

// 10 and 110 are the LL and HH of the display
bool gtHumidity(unsigned& h, unsigned top) {
    if (h == 10) h = 0;
    else if (h == 110) h = 100;
    else if (h < 20 || h > top) return false;
    return true;
}

int gtWt02(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2) return kRejectLength;
    int why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() != 37 && rows[k].size() != 39) continue;
        const Bytes b = rows[k].extract(rows[k].size() - 37, 37);
        const unsigned sum = (sumNibbles(b.data(), 3) + (b[3] >> 4) + (b[3] & 0x0e)) % 64;
        if (sum != (unsigned)((b[3] & 1) << 5 | b[4] >> 3)) {
            why = kRejectIntegrity;
            continue;
        }
        const unsigned channel = (b[1] >> 4 & 3) + 1;
        const int t = signed12((b[1] & 15) << 8 | b[2]);
        unsigned humidity = b[3] >> 1;
        if (allZero(b) || channel > 3 || t < -200 || t > 600 || !gtHumidity(humidity, 90)) {
            why = kRejectContent;
            continue;
        }
        Record r = rec("GT-WT02");
        r.add("id", b[0]).add("channel", channel).add("battery_ok", b[1] & 0x80 ? 0 : 1).add("temperature_C", t / 10.0)
            .add("humidity", (double)humidity).add("button", b[1] >> 6 & 1).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return why;
}

int gtWt03(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    int k = 0;
    if (rows.size() > 1) {
        k = -1;
        for (unsigned i = 0; i < rows.size() && k < 0; i++)
            if (rows.countEqual(i) * 2 > rows.size()) k = (int)i;
    }
    if (k < 0 || rows[(unsigned)k].size() != 41) return kRejectLength;
    Row row = rows[(unsigned)k];
    row.invert();
    const Bytes b = row.extract(0, 40);
    static const uint8_t weight[8] = {0x62, 0xc4, 0x88, 0x10, 0x20, 0x40, 0x80, 0x00};
    unsigned check = 0;
    for (unsigned i = 0; i < 4; i++) check ^= weighted(b[i], weight);
    if (allZero(b) || (check ^ b[4] ^ 0x2d)) return kRejectIntegrity;
    const int t = signed12((b[2] & 15) << 8 | b[3]);
    unsigned humidity = b[1];
    if (t <= -502 || t >= 702 || !gtHumidity(humidity, 95)) return kRejectContent;
    Record r = rec("GT-WT03");
    r.add("id", b[0]).add("channel", (b[2] >> 4 & 3) + 1).add("battery_ok", b[2] & 0x80 ? 0 : 1).add("temperature_C", t / 10.0)
        .add("humidity", (double)humidity).add("button", b[2] >> 6 & 1).add("mic", "CRC");
    return one(sink, r);
}

int aokWeather(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 192) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t sync[6] = {0xaa, 0xaa, 0xaa, 0x98, 0xf3, 0xa5};
    const unsigned p = row.find(sync, 48);
    if (p >= row.size()) return kRejectNotMine;
    if (p + 48 + 104 > row.size()) return kRejectLength;
    const Bytes b = row.extract(p + 48, 104);
    static const uint8_t weight[8] = {0x31, 0x62, 0xc4, 0x88, 0x10, 0x20, 0x40, 0x80};
    if (weighted(xorBytes(b.data(), 12), weight) != b[12]) return kRejectIntegrity;
    static const int degrees[16] = {0, 23, 45, 68, 90, 113, 135, 158, 180, 203, 225, 248, 270, 293, 315, 338};
    const unsigned rain = (b[4] & 15) << 8 | b[5];
    const unsigned lux = (unsigned)(b[8] & 0x7f) << 10 | b[9] << 2 | b[10] >> 6;
    const bool holman = row.size() < 200 && !lux;
    if (!holman && row.size() >= 221) return kRejectLength;
    Record r = rec(holman ? "Holman-WS5029" : "AOK-5056");
    r.add("id", b[0] << 8 | b[1]).add("temperature_C", signed12(b[2] << 4 | b[3] >> 4) / 10.0).add("humidity", (b[3] & 15) << 4 | b[4] >> 4)
        .add("rain_mm", rain * (holman ? 0.79 : 1.0)).add("wind_avg_km_h", (double)b[6]).add("wind_dir_deg", degrees[b[7] >> 4]);
    if (!holman)
        r.add("uvi", (double)((b[7] & 7) << 1 | b[8] >> 7)).add("light_lux", lux).add("counter", (b[10] & 15) << 8 | b[11])
            .add("battery_ok", b[10] & 0x30 ? 0 : 1);
    r.add("mic", "CHECKSUM");
    return one(sink, r);
}

int holmanPwm(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(3, 96);
    if (k < 0 || rows[(unsigned)k].size() != 96) return kRejectLength;
    Row row = rows[(unsigned)k];
    if (row.byteAt(0) != 0x55 || row.byteAt(8) != 0x5a || row.byteAt(16) != 0x67) return kRejectNotMine;
    row.invert();
    const Bytes b = row.extract(0, 96);
    const unsigned even = b[0] ^ b[2] ^ b[4] ^ b[6] ^ b[8], odd = b[1] ^ b[3] ^ b[5] ^ b[7] ^ b[9];
    if (((even ^ odd ^ (even << 4) ^ (even << 5)) & 0xff) != b[10]) return kRejectIntegrity;
    Record r = rec("Holman-WS5029");
    r.add("id", b[3]).add("battery_ok", b[4] & 0x80 ? 0 : 1).add("temperature_C", signed12((b[4] & 15) << 8 | b[5]) / 10.0)
        .add("humidity", b[6]).add("rain_mm", (b[7] << 4 | b[8] >> 4) * 0.79)
        .add("wind_avg_km_h", (double)((b[8] & 15) << 4 | b[9] >> 4)).add("wind_dir_deg", (int)((b[9] & 15) * 22.5)).add("mic", "CHECKSUM");
    return one(sink, r);
}

int inovalley(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(3, 36);
    if (k < 0 || rows[(unsigned)k].size() != 36) return kRejectLength;
    const Row& row = rows[(unsigned)k];
    unsigned sum = 0;
    for (unsigned i = 0; i < 8; i++) sum += lsbFirst(row, 4 * i, 4);
    if ((sum & 15) != lsbFirst(row, 32, 4)) return kRejectIntegrity;
    const unsigned rain = lsbFirst(row, 24, 8) | lsbFirst(row, 9, 2) << 8 | lsbFirst(row, 6, 2) << 10;
    Record r = rec("Inovalley-kw9015b");
    r.add("id", lsbFirst(row, 0, 4)).add("battery_ok", row.bit(8) ? 0 : 1)
        .add("temperature_C", signed12(lsbFirst(row, 12, 12)) / 10.0).add("rain", rain).add("rain_mm", rain * 0.45);
    return one(sink, r);
}

int kedsum(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 5) return kRejectLength;
    for (unsigned k = 0; k < 5; k++) if (!rows[k].empty()) return kRejectNotMine;
    const int k = rows.findRepeated(4, 42);
    if (k < 0 || rows[(unsigned)k].size() != 42) return kRejectLength;
    const Bytes b = rows[(unsigned)k].extract(2, 40);
    if ((crc4(b.data(), 4, 0x3, 0) ^ (b[4] >> 4)) != (b[4] & 15)) return kRejectIntegrity;
    const int raw = (b[2] & 15) << 8 | (b[2] >> 4) << 4 | (b[1] & 15);
    const unsigned level = b[1] >> 6;
    Record r = rec("Kedsum-TH");
    r.add("id", b[0]).add("channel", (b[1] >> 4 & 3) + 1).add("battery_ok", level == 2 ? 1.0 : level * 0.1)
        .add("flags", (b[1] & 0xc0) + (b[4] >> 4)).add("temperature_F", (raw - 900) / 10.0)
        .add("humidity", (b[3] & 15) << 4 | b[3] >> 4).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch27() {
    return {{25, gtWt02}, {37, inovalley}, {38, genericTemperature}, {57, kedsum}, {134, aokWeather}, {137, gtTmbbq05},
            {138, gtWt03}, {143, holmanPwm}, {291, geevonTx19}, {331, grillThermometer}, {340, holmanPwm}};
}

}  // namespace dect2::subghz
