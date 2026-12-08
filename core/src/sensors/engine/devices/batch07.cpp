// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ThermoPro thermometers and Govee detectors. Bytes are numbered from the first bit of a row (or after the sync), MSB first.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <initializer_list>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

// n bytes of a row, zeros past its end
Bytes head(const Row& r, unsigned n, unsigned from = 0) { return r.extract(from, 8 * n); }

// every one of the first n bytes equals v
bool allAre(const Bytes& b, unsigned n, uint8_t v) {
    for (unsigned i = 0; i < n; i++) if (b[i] != v) return false;
    return true;
}

std::string hexText(const uint8_t* d, size_t n) {
    static const char* digits = "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; i++) { s += digits[d[i] >> 4]; s += digits[d[i] & 15]; }
    return s;
}

int signed12(int v) { return v & 0x800 ? v - 0x1000 : v; }

Record rec(const char* model) {
    Record r;
    r.add("model", model);
    return r;
}

int one(const RecordSink& sink, const Record& r) {
    sink(r);
    return 1;
}

// the n bytes after a sync word in a single row of at most maxBits, with at least needBits counted from the match
bool afterSync(const BitRows& rows, std::initializer_list<uint8_t> sync, unsigned maxBits, unsigned needBits, unsigned n, Bytes& out) {
    if (rows.size() != 1 || rows[0].size() > maxBits) return false;
    const Bytes pattern(sync);
    const unsigned bits = 8 * (unsigned)pattern.size();
    const unsigned at = rows[0].find(pattern.data(), bits);
    if (at >= rows[0].size() || rows[0].size() - at < needBits) return false;
    out = head(rows[0], n, at + bits);
    return true;
}

// ---------------------------------------------------------------- ThermoPro

int tx2(BitRows& rows, const RecordSink& sink) {
    if (!rows.empty() && rows[0].size() >= 1 && rows[0].size() <= 8) return kRejectNotMine;
    const int i = rows.findRepeated(4, 36);
    if (i < 0 || rows[i].size() > 37) return kRejectLength;
    const Bytes b = head(rows[i], 5);
    const int type = b[0] >> 4;
    if (type != 9 && type != 5) return kRejectNotMine;
    const int flags = b[1] & 15, hum = (b[3] & 15) << 4 | b[4] >> 4;
    Record r = rec("Thermopro-TX2");
    r.add("subtype", type).add("id", (b[0] & 15) << 4 | b[1] >> 4).add("channel", (flags & 3) + 1).add("battery_ok", flags & 8 ? 0 : 1)
        .add("temperature_C", signed12(b[2] << 4 | b[3] >> 4) / 10.0).addIf(hum != 0xcc, "humidity", hum).add("button", (flags >> 2) & 1);
    return one(sink, r);
}

int tx2c(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(4, 36);
    if (i < 0 || rows[i].size() > 45) return kRejectLength;
    const Bytes b = head(rows[i], 6);
    if (allAre(b, 4, 0x00) || allAre(b, 4, 0xff) || (b[4] & 15) || b[5]) return kRejectContent;
    const int flags = b[1] & 15, hum = (b[3] & 15) << 4 | b[4] >> 4;
    Record r = rec("Thermopro-TX2C");
    r.add("id", (b[0] & 15) << 4 | b[1] >> 4).add("channel", (flags & 3) + 1).add("battery_ok", flags & 8 ? 0 : 1)
        .add("temperature_C", signed12(b[2] << 4 | b[3] >> 4) / 10.0).addIf(hum != 0x0a, "humidity", hum).add("button", (flags >> 2) & 1);
    return one(sink, r);
}

int tx7b(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    if (!afterSync(rows, {0x55, 0x2d, 0xd4}, 260, 96, 9, b)) return kRejectLength;
    if (lfsrDigest8Reverse(b.data(), 8, 0x98, 0x25) != b[8]) return kRejectIntegrity;
    if (allAre(b, 8, 0x00)) return kRejectContent;
    std::string flags;
    for (int k = 3; k >= 0; k--) flags += (b[1] >> k) & 1 ? '1' : '0';
    Record r = rec("ThermoPro-TX7B");
    r.add("id", hexText(b.data(), 1)).add("battery_ok", b[1] & 0x80 ? 0 : 1).add("button", (b[1] >> 6) & 1)
        .add("channel", ((b[1] >> 4) & 3) + 1).add("flags", flags).add("temperature_C", ((b[2] << 4 | b[3] >> 4) - 400) / 10.0)
        .add("humidity", b[4]).add("mic", "CHECKSUM");
    return one(sink, r);
}

int tp11(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 32);
    if (i < 0 || rows[i].size() > 33) return kRejectLength;
    const Bytes b = head(rows[i], 4);
    if (allAre(b, 4, 0x00) || allAre(b, 4, 0xff)) return kRejectContent;
    if (lfsrDigest8Reflect(b.data(), 3, 0x51, 0x04) != b[3]) return kRejectIntegrity;
    Record r = rec("Thermopro-TP11");
    r.add("id", b[0] << 4 | b[1] >> 4).add("temperature_C", (((b[1] & 15) << 8 | b[2]) - 200) / 10.0).add("mic", "CRC");
    return one(sink, r);
}

int tp12(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeatedPrefix(rows.size() > 5 ? 5 : 2, 40);
    if (i < 0 || rows[i].size() != 41) return kRejectLength;
    const Bytes b = head(rows[i], 5);
    if (allAre(b, 4, 0x00)) return kRejectContent;
    if (lfsrDigest8Reflect(b.data(), 4, 0x51, 0x04) != b[4]) return kRejectIntegrity;
    Record r = rec("Thermopro-TP12");
    r.add("id", b[0]).add("temperature_1_C", (((b[2] >> 4) << 8 | b[1]) - 200) / 10.0)
        .add("temperature_2_C", (((b[2] & 15) << 8 | b[3]) - 200) / 10.0).add("mic", "CRC");
    return one(sink, r);
}

// check word of the TP211B: one table entry per message bit, XORed in for each 1
const uint16_t kTp211[48] = {
    0xc881, 0xc441, 0xc221, 0xc111, 0xc089, 0xc045, 0xc023, 0xc010, 0xc01f, 0xc00e, 0x6007, 0x9002, 0x4801, 0x8401, 0xe201, 0xd101,
    0xde01, 0xcf01, 0xc781, 0xc3c1, 0xc1e1, 0xc0f1, 0xc079, 0xc03d, 0xc029, 0xc015, 0xc00b, 0xc004, 0x6002, 0x3001, 0xb801, 0xfc01,
    0xe801, 0xd401, 0xca01, 0xc501, 0xc281, 0xc141, 0xc0a1, 0xc051, 0xc061, 0xc031, 0xc019, 0xc00d, 0xc007, 0xc002, 0x6001, 0x9001};

int tp211b(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    if (!afterSync(rows, {0x55, 0x2d, 0xd4}, kMaxRowBits, 64, 8, b)) return kRejectLength;
    if (b[5] != 0xaa || allAre(b, 5, 0x00) || allAre(b, 5, 0xff)) return kRejectContent;
    unsigned check = 0x411b;
    for (unsigned k = 0; k < 48; k++)
        if ((b[k / 8] >> (7 - k % 8)) & 1) check ^= kTp211[k];
    if (check != (unsigned)(b[6] << 8 | b[7])) return kRejectIntegrity;
    Record r = rec("ThermoPro-TP211B");
    r.add("id", hexText(b.data(), 3)).add("battery_ok", b[3] & 0x80 ? 0 : 1)
        .add("temperature_C", (((b[3] & 15) << 8 | b[4]) - 500) / 10.0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int tp28b(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    if (rows.size() != 1 || rows[0].size() < 240) return kRejectLength;
    if (!afterSync(rows, {0xd2, 0xaa, 0x2d, 0xd4}, 451, 32 + 18 * 8, 18, b)) return kRejectLength;
    if ((sumBytes(b.data(), 16) & 0xff) != b[16]) return kRejectIntegrity;
    if (allAre(b, 16, 0x00)) return kRejectContent;
    // BCD, low byte first
    auto bcd = [&](unsigned o) { return ((b[o + 1] >> 4) * 1000 + (b[o + 1] & 15) * 100 + (b[o] >> 4) * 10 + (b[o] & 15)) / 10.0; };
    Record r = rec("ThermoPro-TP28b");
    r.add("id", hexText(b.data() + 14, 2)).add("temperature_1_C", bcd(0)).add("alarm_high_1_C", bcd(2)).add("alarm_low_1_C", bcd(4))
        .add("temperature_2_C", bcd(6)).add("alarm_high_2_C", bcd(8)).add("alarm_low_2_C", bcd(10)).add("flags", hexText(b.data() + 12, 2))
        .add("mic", "CHECKSUM");
    return one(sink, r);
}

// packed 12-bit value k, two per three bytes from byte 2
int packed(const Bytes& b, unsigned k) {
    const unsigned o = 2 + 3 * (k / 2);
    return k & 1 ? (b[o + 1] & 15) << 8 | b[o + 2] : b[o] << 4 | b[o + 1] >> 4;
}
double meatC(int raw) { return (raw - 500) / 10.0; }
constexpr int kNoProbe = 0xedd, kNoTarget = 0xeaa;

void meatHead(Record& r, const Bytes& b) {
    r.add("id", hexText(b.data(), 1));
    if (b[1] >> 4 == 0) r.add("display_u", "Celsius");
    else if (b[1] >> 4 == 2) r.add("display_u", "Fahrenheit");
}
std::string lowDigit(uint8_t v) { return std::string(1, "0123456789abcdef"[v & 15]); }

int tp828b(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    if (!afterSync(rows, {0x55, 0x2d, 0xd4}, 280, 96, 12, b)) return kRejectLength;
    if ((lfsrDigest8Reverse(b.data(), 11, 0x98, 0x16) ^ 0xac) != b[11]) return kRejectIntegrity;
    Record r = rec("ThermoPro-TP828b");
    meatHead(r, b);
    static const char* const names[2][3] = {{"temperature_1_C", "temperature_1_LO_C", "temperature_1_HI_C"},
                                            {"temperature_2_C", "temperature_2_LO_C", "temperature_2_HI_C"}};
    for (unsigned p = 0; p < 2; p++) {
        const int now = packed(b, 3 * p), low = packed(b, 3 * p + 1), high = packed(b, 3 * p + 2);
        r.addIf(now != kNoProbe, names[p][0], meatC(now)).addIf(low != kNoTarget, names[p][1], meatC(low)).add(names[p][2], meatC(high));
    }
    r.add("flags", lowDigit(b[1])).add("mic", "CHECKSUM");
    return one(sink, r);
}

int tp829b(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    if (!afterSync(rows, {0x55, 0x2d, 0xd4}, 260, 96, 9, b)) return kRejectLength;
    if (b[5] == 0xaa && b[6] == 0x55 && b[7] == 0xaa && b[8] == 0x00) return kRejectNotMine;
    if (lfsrDigest8Reverse(b.data(), 8, 0x98, 0x55) != b[8]) return kRejectIntegrity;
    if (allAre(b, 8, 0x00)) return kRejectContent;
    Record r = rec("ThermoPro-TP829b");
    meatHead(r, b);
    static const char* const names[4] = {"temperature_1_C", "temperature_2_C", "temperature_3_C", "temperature_4_C"};
    for (unsigned p = 0; p < 4; p++) r.addIf(packed(b, p) != kNoProbe, names[p], meatC(packed(b, p)));
    r.add("flags", lowDigit(b[1])).add("mic", "CHECKSUM");
    return one(sink, r);
}

int tempSpikeXr(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    if (rows.size() != 1 || rows[0].size() < 165) return kRejectLength;
    if (!afterSync(rows, {0xd2, 0x55, 0x2d, 0xd4}, 173, 32 + 72, 9, b)) return kRejectLength;
    if (b[7] & b[8]) return kRejectContent;
    if ((crc8(b.data(), 7, 0x07, 0) ^ 0xdb) != b[7]) return kRejectIntegrity;
    const bool docked = b[1] & 0x40, booster = (b[5] >> 6) == 3, probe = ((b[6] >> 2) & 3) == 3;
    Record r = rec("ThermoPro-TempSpikeXR");
    r.add("id", hexText(b.data(), 1)).add("color", b[1] & 0x10 ? "white" : "black").addIf(docked, "is_docked", 1)
        .add("temperature_int_C", meatC(b[2] << 4 | b[3] >> 4)).add("temperature_amb_C", meatC((b[3] & 15) << 8 | b[4]))
        .addIf(probe, "is_probe", 1).addIf(booster, "is_booster", 1).addIf(probe, "probe_batery", (b[6] >> 4) & 3)
        .addIf(booster, "booster_battery", b[6] & 3).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Govee

// the repeated 48-bit row both H5054 boards send; sent holds it as received, b inverted
bool goveeRow(const BitRows& rows, Bytes& sent, Bytes& b) {
    if (rows.size() < 3) return false;
    const int i = rows.findRepeated(3, 48);
    if (i < 0 || rows[i].size() != 48) return false;
    sent = head(rows[i], 6);
    b = sent;
    for (uint8_t& v : b) v = (uint8_t)~v;
    return true;
}

int govee(BitRows& rows, const RecordSink& sink) {
    Bytes sent, b;
    if (!goveeRow(rows, sent, b)) return kRejectLength;
    if (allAre(b, 5, 0x00) || (b[0] & b[1]) == 0xff || !b[5] || (b[2] & b[3]) == 0xff) return kRejectContent;
    const uint8_t x = xorBytes(b.data(), 5);
    if (((x >> 4) ^ (x & 15)) != ((b[5] >> 1) & 15)) return kRejectIntegrity;
    const int code = (b[2] & 15) << 8 | b[3];
    const char* event = "Unknown";
    const char* model = "Govee-Water";
    int wet = -1;
    if (code == 0xafa) { event = "Button Press"; wet = 0; }
    else if (code == 0xbfb) { event = "Water Leak"; wet = 1; }
    else if ((b[2] & 15) == 0xc) event = "Battery Report";
    else if (code == 0xdfd) event = "Heartbeat";
    else if (code == 0xe7f) { event = "Open"; model = "Govee-Contact"; }
    const bool battery = (b[2] & 15) == 0xc && b[3];
    Record r = rec(model);
    r.add("id", b[0] << 8 | b[1]).addIf(battery, "battery_ok", b[3] / 100.0).addIf(battery, "battery_mV", 1800 + 12 * b[3])
        .addIf(wet >= 0, "detect_wet", wet).add("event", event).add("code", hexText(sent.data(), 6)).add("mic", "PARITY");
    return one(sink, r);
}

int govee2021(BitRows& rows, const RecordSink& sink) {
    Bytes sent, b;
    if (!goveeRow(rows, sent, b)) return kRejectLength;
    if (crc16(b.data(), 6, 0x1021, 0x1d0f)) return kRejectIntegrity;
    const int event = b[2] & 15, data = b[3];
    Record r = rec("Govee-Water");
    r.add("id", b[0] << 8 | b[1]).addIf(event == 1, "battery_ok", data / 100.0).addIf(event == 1, "battery_mV", 1800 + 12 * data)
        .add("event", event == 0 ? "Button Press" : event == 1 ? "Battery Report" : event == 2 ? "Water Leak" : "Unknown")
        .addIf(event == 0 || event == 2, "detect_wet", event == 2 ? 1 : 0).addIf(event == 2, "leak_num", data)
        .add("code", hexText(b.data(), 6)).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch07() {
    return {{84, tp11},    {97, tp12},    {162, tx2},  {192, govee},       {231, govee2021}, {245, tx2c}, {256, tp28b},
            {259, tp829b}, {267, tp828b}, {278, tx7b}, {294, tempSpikeXr}, {297, tp211b}};
}

}  // namespace dect2::subghz
