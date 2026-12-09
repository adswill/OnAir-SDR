// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Soil, rain, pool, meat and weather sensors. Bit 0 is the first bit of a row.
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

unsigned bitsAt(const Row& r, unsigned from, unsigned count) {
    unsigned v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (unsigned)r.bit(from + i);
    return v;
}

int s12(unsigned v) { return v & 0x800 ? (int)v - 4096 : (int)v; }

int rainPointSoil(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 232 || rows[0].size() > 3000) return kRejectLength;
    static const uint8_t sync[2] = {0xaa, 0xa9};
    const unsigned pos = rows[0].find(sync, 16);
    if (pos >= rows[0].size()) return kRejectNotMine;
    Row bits;
    rows[0].manchesterDecode(pos + 14, bits, 96);
    if (bits.size() < 96) return kRejectContent;
    bits.invert();
    Bytes b = bits.extract(0, 96);
    reverseBuffer(b.data(), b.size());
    if ((sumNibbles(b.data(), 10) & 0xff) != b[10]) return kRejectIntegrity;
    const int channel = b[4] == 0x9f ? 1 : b[4] == 0xb1 ? 2 : b[4] == 0xb7 ? 3 : 0;
    Record r = rec("RainPoint-Soil");
    r.add("id", b[2] << 8 | b[3]).add("channel", channel).add("sync", b[0] << 8 | b[1]).add("flags", (int)b[4])
        .add("status", b[5] << 8 | b[6]).add("temperature_C", (double)(int8_t)b[7]).add("moisture", (int)b[8]).add("mic", "CHECKSUM");
    return one(sink, r);
}

int rainPointRain(BitRows& rows, const RecordSink& sink) {
    int found = -1;
    for (unsigned i = 0; found < 0 && i < rows.size(); i++)
        if (rows[i].size() == 163 && rows.countEqual(i) >= 4) found = (int)i;
    if (found < 0) return kRejectLength;
    Row bits;
    rows[(unsigned)found].manchesterDecode(0, bits, 80);
    if (bits.size() < 80) return kRejectContent;
    bits.invert();
    Bytes b = bits.extract(0, 80);
    reverseBuffer(b.data(), b.size());
    if (b[0] != 0xa5) return kRejectNotMine;
    if ((sumBytes(b.data() + 1, 8) & 0xff) != b[9]) return kRejectIntegrity;
    Record r = rec("RainPoint-HCS012ARF");
    r.add("id", (unsigned)b[4] << 24 | b[3] << 16 | b[2] << 8 | b[1]).add("flags1", b[5] >> 2).add("flags2", (int)b[6])
        .add("battery_ok", b[5] & 2 ? 0 : 1).add("rain_mm", (b[8] << 8 | b[7]) / 10.0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int rubicsonMeat(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(10, 32);
    if (i < 0 || rows[(unsigned)i].size() > 33) return kRejectLength;
    const Bytes b = rows[(unsigned)i].extract(0, 32);
    if (((b[0] + b[1] + b[2] - b[3]) & 0xff) != 0xa6) return kRejectIntegrity;
    // a set sign bit reports -1.0 whatever the magnitude, as described
    const double f = b[1] & 4 ? -1.0 : (double)((b[1] & 3) << 8 | b[2]);
    Record r = rec("Rubicson-48659");
    r.add("id", (int)b[0]).add("temperature_F", f).add("mic", "CHECKSUM");
    return one(sink, r);
}

int rubicsonPool(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 41);
    if (i < 0 || rows[(unsigned)i].size() != 41) return kRejectLength;
    Row row = rows[(unsigned)i];
    row.invert();
    if (bitsAt(row, 28, 4) || row.bit(40)) return kRejectNotMine;
    const Bytes b = row.extract(0, 40);
    if (!(b[0] | b[2] | b[4])) return kRejectContent;
    if (crc8(b.data(), 4, 0x31, 0) != b[4]) return kRejectIntegrity;
    Record r = rec("Rubicson-48942");
    r.add("channel", bitsAt(row, 0, 4) + 1).add("id", bitsAt(row, 4, 10)).add("battery_ok", row.bit(16) ? 0 : 1)
        .add("temperature_C", ((int)bitsAt(row, 17, 11) - 1024) / 10.0).add("mic", "CRC");
    return one(sink, r);
}

int conradS3318(BitRows& rows, const RecordSink& sink) {
    if (rows.size() >= 2 && rows[0].empty() && rows[1].empty()) return kRejectNotMine;
    const int i = rows.findRepeated(4, 42);
    if (i < 0 || rows[(unsigned)i].size() != 42) return kRejectLength;
    const Bytes b = rows[(unsigned)i].extract(2, 40);
    if (!(b[0] | b[1] | b[2] | b[3])) return kRejectContent;
    if ((crc4(b.data(), 4, 0x3, 0) ^ (b[4] >> 4)) != (b[4] & 15)) return kRejectIntegrity;
    const int raw = 256 * (b[2] & 15) + 16 * (b[2] >> 4) + (b[1] & 15);
    const int humidity = (b[3] & 15) << 4 | b[3] >> 4;
    Record r = rec("Conrad-S3318P");
    r.add("id", (int)b[0]).add("channel", ((b[1] >> 4) & 3) + 1).add("battery_ok", b[4] & 0x40 ? 0 : 1)
        .add("temperature_F", (raw - 900) / 10.0);
    if (humidity) r.add("humidity", humidity);
    r.add("button", b[4] >> 7).add("mic", "CRC");
    return one(sink, r);
}

int sainlogic(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t sync[2] = {0xfc, 0x95};
    const unsigned pos = rows[0].find(sync, 16);
    if (pos >= rows[0].size()) return kRejectNotMine;
    Row data = rows[0];
    if (data.size() > pos + 16 + 410) data.truncate(pos + 16 + 410);
    const Bytes b = uart8n1(data, pos + 16);
    if (b.size() < 41) return kRejectLength;
    // LSB first with the high byte first: the form the described example frame satisfies
    if (crc16Lsb(b.data() + 3, 36, 0xa001, 0xffff) != (b[39] << 8 | b[40])) return kRejectIntegrity;
    const auto le = [&](unsigned at) { return (unsigned)b[at + 1] << 8 | b[at]; };
    char id[16];
    snprintf(id, sizeof id, "%02x%02x%02x%02x%02x%02x", b[4], b[3], b[6], b[5], b[8], b[7]);
    Record r = rec("Sainlogic-SA8");
    r.add("id", id).add("battery_ok", (b[38] >> 4) & 1).add("counter", le(15)).add("temperature_C", (int16_t)le(19) / 10.0)
        .add("humidity", (int)b[21]).add("wind_avg_km_h", le(29) * 0.036).add("wind_max_km_h", le(27) * 0.036)
        .add("wind_dir_deg", le(31)).add("rain_mm", le(33) * 0.42893617).add("unknown", le(35)).add("flags", le(37)).add("mic", "CRC");
    return one(sink, r);
}

int schou(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2) return kRejectLength;
    const int i = rows.findRepeatedPrefix(2, 64);
    if (i < 0) return kRejectLength;
    const Bytes b = rows[(unsigned)i].extract(0, 64);
    const unsigned sum = sumBytes(b.data(), 7);
    if (!sum) return kRejectContent;
    if ((sum & 0xff) != b[7]) return kRejectIntegrity;
    Record r = rec("Schou-72543");
    r.add("id", b[0] << 8 | b[1]).add("temperature_F", ((b[6] << 8 | b[5]) - 900) / 10.0).add("rain_mm", (b[4] << 8 | b[3]) / 10.0)
        .add("battery_ok", b[2] & 0x80 ? 0 : 1).add("msg_counter", (b[2] >> 1) & 7).add("msg_repeat", (b[2] >> 6) & 1)
        .add("mic", "CHECKSUM");
    return one(sink, r);
}

int sharpSpc775(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 48);
    if (i < 0) return kRejectLength;
    Row row = rows[(unsigned)i];
    row.invert();
    static const uint8_t sync[1] = {0xa5};
    const unsigned pos = row.find(sync, 8);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 48 > row.size()) return kRejectLength;
    const Bytes b = row.extract(pos, 48);
    const uint8_t x = xorBytes(b.data(), 5);
    if (lfsrDigest8Reflect(&x, 1, 0x31, 0x31) != b[5]) return kRejectIntegrity;
    if (b[4] > 100) return kRejectContent;
    Record r = rec("Sharp-SPC775");
    r.add("id", (int)b[1]).add("battery_ok", b[2] & 0x80 ? 0 : 1).add("temperature_C", s12((b[2] & 15) << 8 | b[3]) / 10.0)
        .add("humidity", (int)b[4]).add("mic", "CRC");
    return one(sink, r);
}

int waleTh6r(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeatedPrefix(2, 72);
    if (i < 0 || rows[(unsigned)i].size() > 73) return kRejectLength;
    Row row = rows[(unsigned)i];
    row.invert();
    Bytes b = row.extract(0, 72);
    for (unsigned k = 0; k < 7; k++) b[k] ^= b[7];
    const unsigned x = xorBytes(b.data(), 7), s = sumBytes(b.data(), 7);
    if ((0xa5 ^ x ^ (s & 0xff) ^ (s >> 8)) != b[8]) return kRejectIntegrity;
    const int temp = (int16_t)(b[3] << 8 | b[4]);
    if (temp < -200 || temp > 600 || b[5] > 127) return kRejectContent;
    Record r = rec("WL-TH6R");
    r.add("id", (unsigned)b[0] << 16 | b[1] << 8 | b[2]);
    if (b[6] < 20) r.add("battery_ok", 0);
    r.add("battery_pct", (int)b[6]).add("temperature_C", temp / 10.0).add("humidity", (int)b[5]);
    if (b[7] & 0x80) r.add("pairing", 1);
    r.add("cycle", b[7] & 0x40 ? 64 : b[7] & 0x3f).add("mic", "CHECKSUM");
    return one(sink, r);
}

int solightTe44(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(3, 36);
    if (i < 0 || rows[(unsigned)i].size() != 37) return kRejectLength;
    const Row& row = rows[(unsigned)i];
    if (bitsAt(row, 24, 4) != 0xf) return kRejectNotMine;
    const uint8_t b[5] = {(uint8_t)bitsAt(row, 0, 8), (uint8_t)bitsAt(row, 8, 8), (uint8_t)bitsAt(row, 16, 8), 0xf0,
                          (uint8_t)bitsAt(row, 28, 8)};
    if (crc8(b, 5, 0x31, 0x6c)) return kRejectIntegrity;
    Record r = rec("Solight-TE44");
    r.add("id", (int)b[0]).add("channel", bitsAt(row, 10, 2) + 1).add("temperature_C", s12(bitsAt(row, 12, 12)) / 10.0)
        .add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch29() {
    return {{47, conradS3318}, {85, solightTe44}, {133, rubicsonMeat}, {158, sharpSpc775}, {195, rainPointSoil},
            {222, rubicsonPool}, {250, schou}, {276, rainPointRain}, {293, sainlogic}, {319, waleTh6r}};
}

}  // namespace dect2::subghz
