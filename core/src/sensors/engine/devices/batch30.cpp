// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Weather, tank level and temperature sensors. Bit 0 is the first bit of a row.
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

int springfield(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(3, 36);
    if (i < 0 || rows[(unsigned)i].size() > 37) return kRejectLength;
    const Row& row = rows[(unsigned)i];
    const Bytes b = row.extract(0, 32);
    const unsigned all = bitsAt(row, 0, 32);
    if (!all || all == 0xffffffffu) return kRejectContent;
    const unsigned x = xorBytes(b.data(), 4);
    if ((x >> 4) ^ (x & 15)) return kRejectIntegrity;
    const int temp = s12(bitsAt(row, 12, 12));
    const int moisture = (b[3] >> 4) * 10;
    if (temp < -300 || temp > 700 || moisture > 100) return kRejectContent;
    const int button = row.bit(9);
    Record r = rec("Springfield-Soil");
    r.add("id", (int)b[0]).add("channel", bitsAt(row, 10, 2) + 1).add("battery_ok", row.bit(8) ? 0 : 1)
        .add("transmit", button ? "MANUAL" : "AUTO").add("temperature_C", temp / 10.0).add("moisture", moisture)
        .add("button", button).add("mic", "CHECKSUM");
    return one(sink, r);
}

int telldus(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows.size() > 2) return kRejectLength;
    if (rows[0].size() < 296 && (rows.size() < 2 || rows[1].size() < 296)) return kRejectLength;
    static const uint8_t sync[2] = {0x14, 0x80};   // 000101001
    int why = kRejectNotMine;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        for (unsigned pos = row.find(sync, 9); pos < row.size(); pos = row.find(sync, 9, pos + 1)) {
            if (pos + 8 + 296 > row.size()) { if (why == kRejectNotMine) why = kRejectLength; break; }
            const Bytes b = row.extract(pos + 8, 296);
            if (crc8(b.data(), 37, 0x31, 0xc0)) { why = kRejectIntegrity; continue; }
            const int out = (b[24] & 15) << 8 | b[25];
            const int in = (b[24] >> 4) << 8 | b[27];
            const double inF = (in - 400) * 0.1, pressure = (b[29] << 8 | b[30]) * 0.1;
            Record r = rec("Telldus-FT0385R");
            if (out == 0x7fb) {
                r.add("temperature_2_F", inF).add("humidity_2", (int)b[28]).add("pressure_hPa", pressure);
            } else {
                r.add("temperature_F", (out - 400) * 0.1).add("humidity", (int)b[26]).add("temperature_2_F", inF)
                    .add("humidity_2", (int)b[28]).add("pressure_hPa", pressure).add("rain_mm", (b[20] << 8 | b[21]) * 0.1)
                    .add("wind_dir_deg", (b[2] & 4) << 6 | b[5]).add("wind_avg_m_s", ((b[2] & 1) << 8 | b[3]) * 0.1)
                    .add("wind_max_m_s", ((b[2] & 2) << 7 | b[4]) * 0.1);
            }
            r.add("mic", "CRC");
            return one(sink, r);
        }
    }
    return why;
}

int thermorDg950(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 13) return kRejectLength;
    uint8_t b[13];
    for (unsigned i = 0; i < 13; i++) {
        if (rows[i].size() != 9) return kRejectLength;
        if (rows[i].bit(0)) return kRejectNotMine;
        b[i] = reverse8((uint8_t)bitsAt(rows[i], 1, 8));
    }
    const auto no = [&](unsigned i) { return (unsigned)(uint8_t)~b[i]; };
    Record r = rec("Thermor-DG950");
    bool pairing = b[0] == 0xff;
    for (unsigned i : {2u, 4u, 5u, 6u, 7u, 8u, 10u}) pairing = pairing && b[i] == b[1];
    if (pairing) {
        r.add("id", no(1)).add("pairing", 1).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    if ((int)b[3] != ((b[1] + b[10]) & 0xff) + 1) return kRejectIntegrity;
    if ((int)no(2) != (int)no(12) - 7) return kRejectIntegrity;
    const bool hasDir = b[4] != 0xff && b[5] != 0xff;
    if (hasDir && b[4] != b[5]) return kRejectIntegrity;
    if (((no(6) + no(7) + no(8)) & 0xff) != no(9)) return kRejectIntegrity;
    static const int degrees[16] = {157, 45, 135, 67, 180, 22, 112, 90, 225, 337, 247, 315, 202, 0, 270, 292};
    r.add("id", no(0)).add("temperature_C", ((int)b[1] - 195) + ((int)b[10] - 245) * 0.1).add("rain_rate_mm_h", no(2) * 0.1);
    if (hasDir) r.add("wind_dir_deg", degrees[b[4] & 15]);
    if (b[8] != 0xff) {
        const int raw = (int)(no(6) + 256 * no(7));
        const double ratio = raw < 256 ? 0.155 - 0.0001746 * raw : 0.11;
        const double speed = ratio * (raw - (int)no(8) + 45);
        r.add("wind_avg_km_h", speed < 0 ? 0.0 : speed);
    }
    r.add("pairing", 0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int thermorA6n(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 5) return kRejectLength;
    const int i = rows.findRepeated(5, 32);
    if (i < 0 || rows[(unsigned)i].size() != 32) return kRejectLength;
    const Bytes b = rows[(unsigned)i].extract(0, 32);
    const unsigned low = (b[0] & 15) + (b[1] & 15) + (b[2] & 15);
    const unsigned high = (b[0] >> 4) + (b[1] >> 4) + (b[2] >> 4);
    const unsigned carry = low >> 4, id = b[0] >> 4;
    const unsigned want = id == 4 ? (high + carry) & 1
        : (unsigned)(parity8(b[0] & 15) ^ parity8(b[1] & 15) ^ parity8(b[2])) << 3 | (((2 + (high & 1)) ^ carry) & 7);
    if ((b[3] & 15u) != (low & 15) || (unsigned)(b[3] >> 4) != want) return kRejectIntegrity;
    const int raw = b[1] << 8 | b[2];
    if (raw > 2500) return kRejectContent;
    Record r = rec("Thermor-A6N132TX");
    r.add("id", id).add("channel", (b[0] >> 2) & 3).add("temperature_C", raw / 10.0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int tsFt002(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 70 || rows[0].size() > 72) return kRejectLength;
    Row full;
    if (rows[0].size() == 71) full.push(0);
    if (rows[0].size() == 70) { full.push(1); full.push(0); }
    for (unsigned i = 0; i < rows[0].size(); i++) full.push(rows[0].bit(i));
    Bytes b = full.extract(0, 72);
    if (xorBytes(b.data(), 9)) return kRejectIntegrity;
    reverseBuffer(b.data(), 8);
    if (b[2] != 0x11) return kRejectNotMine;
    const unsigned t = b[5] >> 4;
    const int transmit = (t & 7) == 7 ? 5 : t & 8 ? 30 : t == 0 ? 180 : 0;
    Record r = rec("TS-FT002");
    r.add("id", (int)b[1]).add("depth_cm", b[3] << 4 | (b[4] & 15)).add("temperature_C", ((b[6] << 4 | (b[5] & 15)) - 400) * 0.1)
        .add("transmit_s", transmit).add("flags", b[4] >> 4).add("mic", "CHECKSUM");
    return one(sink, r);
}

int emosTtx201(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2 || rows.size() > 10) return kRejectLength;
    int why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() != 50 && row.size() != 54) continue;
        if (bitsAt(row, 0, 4)) { why = kRejectNotMine; continue; }
        const Bytes b = row.extract(10, 40);
        const unsigned sum = sumNibbles(b.data(), 5);
        if (!sum) { why = kRejectContent; continue; }
        if ((sum & 0x3f) != bitsAt(row, 4, 6)) { why = kRejectIntegrity; continue; }
        Record r = rec("Emos-TTX201");
        if (((b[1] >> 4) & 7) == 5) {
            char clock[40];
            snprintf(clock, sizeof clock, "%04d-%02d-%02dT%02d:%02d:%02d %s", 2000 + (b[0] & 0x7f), b[1] & 15, b[2] >> 3,
                     (b[2] & 7) << 2 | b[3] >> 6, b[3] & 0x3f, (b[4] >> 1) & 0x3f, b[0] & 0x80 ? "CEST" : "CET");
            r.add("radio_clock", clock);
        } else {
            r.add("id", (int)b[0]).add("channel", (b[1] & 7) + 1).add("battery_ok", b[1] & 8 ? 0 : 1)
                .add("temperature_C", s12((b[2] & 15) << 8 | b[3]) / 10.0);
        }
        r.add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return why;
}

int typhur(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[2] = {0x57, 0x54};
    int n = 0, why = kRejectNotMine;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        const unsigned pos = row.find(sync, 16);
        if (pos >= row.size()) continue;
        if (pos + 16 + 192 > row.size()) { why = kRejectLength; continue; }
        const Bytes b = row.extract(pos + 16, 192);
        if (crc16(b.data(), 22, 0x8005, 0) != (b[22] << 8 | b[23])) { why = kRejectIntegrity; continue; }
        const auto le = [&](unsigned at) { return (unsigned)b[at + 1] << 8 | b[at]; };
        Record r = rec("Typhur-SyncGold");
        r.add("id", (unsigned)b[0] << 16 | b[1] << 8 | b[2]).add("in_base", (b[4] >> 3) & 1).add("counter", le(20))
            .add("battery_V", le(18) / 100.0);
        static const char* const names[5] = {"temperature_1_C", "temperature_2_C", "temperature_3_C", "temperature_4_C",
                                             "temperature_5_C"};
        for (unsigned i = 0; i < 5; i++) r.add(names[i], le(6 + 2 * i) / 100.0);
        r.add("ambient_C", le(16) / 10.0).add("mic", "CRC");
        n += one(sink, r);
    }
    return n ? n : why;
}

int vauno(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeatedPrefix(4, 42);
    if (i < 0) return kRejectLength;
    const Row& row = rows[(unsigned)i];
    unsigned sum = 0;
    for (unsigned k = 0; k < 9; k++) sum += bitsAt(row, 4 * k, 4);
    if (!sum) return kRejectContent;
    if ((sum & 0x3f) != bitsAt(row, 36, 6)) return kRejectIntegrity;
    Record r = rec("Vauno-EN8822C");
    r.add("id", bitsAt(row, 0, 8)).add("channel", bitsAt(row, 10, 2) + 1).add("battery_ok", row.bit(35) ? 0 : 1)
        .add("temperature_C", s12(bitsAt(row, 12, 12)) / 10.0).add("humidity", bitsAt(row, 24, 7)).add("mic", "CHECKSUM");
    return one(sink, r);
}

int vevor(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t sync[5] = {0xaa, 0xaa, 0xca, 0xca, 0x54};
    int why = kRejectNotMine;
    unsigned pos = row.find(sync, 40);
    while (pos < row.size()) {
        if (pos + 264 > row.size()) return why == kRejectNotMine ? kRejectLength : why;
        Bytes b = row.extract(pos + 40, 168);
        if ((sumBytes(b.data(), 19) & 0xff) != b[19] || ((b[18] + 1) & 0xff) != b[20]) {
            why = kRejectIntegrity;
            pos = row.find(sync, 40, pos + 1);
            continue;
        }
        if (b[0] != 0xaa || b[1] != 0x00) {
            why = kRejectContent;
            pos = row.find(sync, 40, pos + 264);
            continue;
        }
        for (unsigned i : {8u, 9u, 11u, 12u, 13u, 14u, 16u, 17u}) b[i]--;
        const unsigned light = b[16] << 8 | b[17];
        Record r = rec("Vevor-7in1");
        r.add("id", b[2] << 8 | b[3]).add("channel", b[1] & 15).add("battery_ok", b[4] & 0x80 ? 0 : 1)
            .add("temperature_C", ((b[5] << 8 | b[6]) - 500) * 0.1).add("humidity", (int)b[7])
            .add("wind_avg_km_h", (b[8] << 8 | b[9]) / 8.333).add("wind_max_km_h", b[10] / 1.25)
            .add("wind_dir_deg", (b[11] & 15) << 8 | b[12]).add("rain_mm", (b[13] << 8 | b[14]) * 0.233)
            .add("uvi", (double)((b[15] & 0x1f) - 1)).add("light_lux", light & 0x8000 ? (light & 0x7fff) * 10 : light)
            .add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return why;
}

}  // namespace

std::vector<DecoderEntry> batch30() {
    return {{53, springfield}, {111, emosTtx201}, {125, tsFt002}, {205, telldus}, {230, vauno}, {254, thermorDg950},
            {263, vevor}, {325, thermorA6n}, {377, typhur}};
}

}  // namespace dect2::subghz
