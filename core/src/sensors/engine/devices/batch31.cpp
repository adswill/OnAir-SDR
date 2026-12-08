// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Weather and temperature sensors, two energy and weather receivers of the ELV family, a wind handset and a logger. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string fmt(const char* f, unsigned v) {
    char buf[32];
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

uint32_t be(const Bytes& b, unsigned at, unsigned count) {
    uint32_t v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 8 | b[at + i];
    return v;
}

unsigned bitsAt(const Row& r, unsigned from, unsigned count) {
    unsigned v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (unsigned)r.bit(from + i);
    return v;
}

int s12(unsigned v) { return v & 0x800 ? (int)v - 0x1000 : (int)v; }

int wec2103(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 6 || rows[2].size() != 42 || rows[3].size() < 40) return kRejectLength;
    const Bytes b = rows[3].extract(0, 40);
    if (!sumBytes(b.data(), 5)) return kRejectContent;
    const unsigned flags = b[1] & 15, units = b[4] >> 4, channel = b[4] & 15;
    const uint8_t msg[4] = {b[0], (uint8_t)(channel << 4 | flags), b[2], b[3]};
    if ((crc4(msg, 4, 0x3, 0) ^ units) != (unsigned)(b[1] >> 4)) return kRejectIntegrity;
    Record r = rec("WEC-2103");
    r.add("id", b[0]).add("channel", channel).add("battery_ok", 1).add("button", flags >> 3)
        .add("temperature_F", ((b[2] << 4 | b[3] >> 4) - 900) * 0.1).add("humidity", (b[3] & 15) * 10 + units)
        .add("flags", flags).add("mic", "CRC");
    return one(sink, r);
}

int ws2032(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 112);
    if (i < 0) return kRejectLength;
    const Row& row = rows[(unsigned)i];
    static const uint8_t sync[1] = {0x0a};
    const unsigned pos = row.find(sync, 8);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 112 > row.size()) return kRejectLength;
    Bytes b = row.extract(pos, 112);
    for (uint8_t& v : b) v = (uint8_t)~v;
    const unsigned sum = sumBytes(b.data(), 12);
    if (!sum || (sum & 0xff) != b[12] || crc8(b.data(), 14, 0x31, 0)) return kRejectIntegrity;
    const int mag = (b[4] & 7) << 8 | b[5];
    Record r = rec("WS2032");
    r.add("id", be(b, 1, 2)).add("battery_ok", b[3] & 1 ? 0 : 1).add("temperature_C", (b[4] & 8 ? -mag : mag) * 0.1)
        .add("humidity", b[6]).add("wind_dir_deg", (b[4] >> 4) * 22.5).add("wind_avg_km_h", b[7] * 0.43 * 3.6)
        .add("wind_max_km_h", b[8] * 0.43 * 3.6).add("rain", be(b, 9, 3)).add("flags", b[3] & 0xfe).add("mic", "CRC");
    return one(sink, r);
}

int hyundaiWs(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(4, 24);
    if (i < 0 || rows[(unsigned)i].size() != 24) return kRejectLength;
    const unsigned v = bitsAt(rows[(unsigned)i], 0, 24);
    if (v == 0 || v == 0xffffff) return kRejectContent;
    Record r = rec("Hyundai-WS");
    r.add("id", v & 0xff).add("channel", ((v >> 8) & 3) + 1).add("battery_ok", (v >> 11) & 1)
        .add("temperature_C", s12(v >> 12) * 0.1).add("button", (v >> 10) & 1);
    return one(sink, r);
}

int wt0124(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2 || rows[1].size() != 49) return kRejectLength;
    const Bytes b = rows[1].extract(0, 48);
    if ((b[0] >> 4) != 5 || !rows[1].bit(48)) return kRejectNotMine;
    unsigned s = sumBytes(b.data(), 4);
    s += s >> 8;
    if (xorBytes(b.data(), 4) != b[4] || ((s + b[4]) & 0xff) != b[5]) return kRejectIntegrity;
    Record r = rec("WT0124-Pool");
    r.add("id", (b[0] & 15) << 4 | (b[1] & 15)).add("channel", (b[3] >> 4) & 3)
        .add("temperature_C", (((b[1] & 15) << 8 | b[2]) - 0x990) * 0.1).add("mic", "CHECKSUM");
    return one(sink, r);
}

int wt450(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 36) return kRejectLength;
    const Row& row = rows[0];
    if (bitsAt(row, 0, 4) != 0xc) return kRejectNotMine;
    int parity[2] = {0, 0};
    for (unsigned i = 0; i < 36; i++) parity[i & 1] ^= row.bit(i);
    if (parity[0] || parity[1]) return kRejectIntegrity;
    const unsigned humidity = bitsAt(row, 13, 7);
    const double t = (int)bitsAt(row, 20, 8) - 50 + bitsAt(row, 28, 4) / 16.0;
    if (humidity > 100 || t < -35 || t > 75) return kRejectContent;
    Record r = rec("WT450-TH");
    r.add("id", bitsAt(row, 4, 4)).add("channel", bitsAt(row, 8, 2) + 1).add("battery_ok", row.bit(12) ? 0 : 1)
        .add("temperature_C", t).add("humidity", humidity).add("seq", bitsAt(row, 32, 2));
    return one(sink, r);
}

int omni(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 80);
    if (i < 0 || rows[(unsigned)i].size() > 82) return kRejectLength;
    const Bytes b = rows[(unsigned)i].extract(0, 80);
    if (crc8(b.data(), 9, 0x97, 0xaa) != b[9]) return kRejectIntegrity;
    const unsigned format = b[0] >> 4;
    const double temp = s12(b[1] << 4 | b[2] >> 4) * 0.1, volts = 3.0 + b[8] * 0.01;
    std::string payload;
    for (unsigned k = 1; k <= 8; k++) payload += fmt("%02x", b[k]);
    Record r = rec("Omni-Multisensor");
    r.add("id", b[0] & 15).add("channel", format);
    if (format == 0) {
        r.add("temperature_C", temp).add("voltage_V", volts).add("payload", payload);
    } else if (format == 1) {
        r.add("temperature_C", temp).add("temperature_2_C", s12((b[2] & 15) << 8 | b[3]) * 0.1).add("humidity", (double)b[4])
            .add("light_pct", (double)b[5]).add("pressure_hPa", be(b, 6, 2) * 0.1).add("voltage_V", volts);
    } else {
        r.add("payload", payload);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int elvEm1000(BitRows& rows, const RecordSink& sink) {
    // the first three rows vote byte by byte, whatever their lengths; a missing row reads as zeros
    Row all;
    for (unsigned i = 0; i < 14; i++) {
        const auto at = [&](unsigned k) -> uint8_t { return k < rows.size() ? rows[k].byteAt(8 * i) : 0; };
        const uint8_t x = at(0), y = at(1), z = at(2);
        if (x != y && x != z && y != z) return kRejectIntegrity;
        all.pushBits(x == y || x == z ? x : y, 8);
    }
    uint8_t b[9];
    for (unsigned i = 0; i < 9; i++) {
        if (!all.bit(18 + 9 * i + 8)) return kRejectContent;
        b[i] = reverse8(all.byteAt(18 + 9 * i));
    }
    if (xorBytes(b, 9) != reverse8(all.byteAt(99))) return kRejectIntegrity;
    Record r = rec("ELV-EM1000");
    r.add("id", b[1]).add("seq", b[2]).add("total", b[3] | b[4] << 8).add("current", b[5] | b[6] << 8).add("peak", b[7] | b[8] << 8);
    return one(sink, r);
}

int elvWs2000(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 16) return kRejectLength;
    const Row& row = rows[0];
    if (!row.bit(10)) return kRejectNotMine;
    // four bits, least significant first
    auto nibble = [&](unsigned at) { return (unsigned)(row.bit(at) | row.bit(at + 1) << 1 | row.bit(at + 2) << 2 | row.bit(at + 3) << 3); };
    static const unsigned lengths[16] = {5, 8, 5, 8, 12, 9, 8, 14, 8};
    static const char* const subtypes[9] = {"!AS3", "AS2000/ASH2000/S2000/S2001A/S2001IA/ASH2200/S300IA", "!S2000R", "!S2000W",
                                            "S2001I/S2001ID", "!S2500H", "!Pyrano", "KS200/KS300", "?"};
    const unsigned type = nibble(11), count = lengths[type];
    if (11 + 5 * (count + 1) + 4 > row.size()) return kRejectLength;
    unsigned n[16] = {}, x = 0, sum = 0;
    for (unsigned i = 0; i <= count; i++) {
        const unsigned at = 11 + 5 * i;
        if (!row.bit(at + 4)) return kRejectContent;
        n[i] = nibble(at);
        x ^= n[i];
        sum += n[i];
    }
    if (x || ((sum + 5) & 15) != nibble(11 + 5 * (count + 1))) return kRejectIntegrity;
    const double temp = n[4] * 10 + n[3] + n[2] * 0.1;
    const double humidity = type == 7 ? n[6] * 10.0 + n[5] : n[7] * 10 + n[6] + n[5] * 0.1;
    const int pressure = type == 4 ? (int)(200 + n[10] * 100 + n[9] * 10 + n[8]) : 0;
    Record r = rec("ELV-WS2000");
    r.add("subtype", type < 9 ? subtypes[type] : "?").add("id", n[1] & 7).add("temperature_C", n[1] & 8 ? -temp : temp)
        .add("humidity", humidity).addIf(pressure != 0, "pressure_hPa", pressure);
    if (type == 7) {
        const unsigned rain = n[10] + 16 * n[11] + 256 * n[12];
        r.add("wind_avg_km_h", n[9] * 10 + n[8] + n[7] * 0.1).add("rain_count", rain).add("rain_mm", rain * 0.295)
            .add("is_raining", (n[1] >> 1) & 1).add("unknown", n[13]);
    }
    return one(sink, r);
}

// x shifted left by k, the vacated bits set when x is odd
unsigned spread(unsigned x, unsigned k) { return ((x << k) & 0xff) | (x & 1 ? (1u << k) - 1 : 0); }

int solexa(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t sync[1] = {0x0a};
    const unsigned pos = rows[0].find(sync, 8);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 8 + 304 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(pos + 8, 304);
    if (crc16(b.data(), 36, 0x1021, 0x68b3) != be(b, 36, 2)) return kRejectIntegrity;
    auto rx = [&](unsigned n) { return (b[n >> 3] >> (7 - (n & 7))) & 1; };
    uint8_t plain[36] = {}, q[36] = {};
    for (unsigned n = 0; n < 288; n++) {
        const int v = rx(n) ^ (n >= 7 ? rx(n - 7) : 0);
        q[n >> 3] |= (uint8_t)(v << (7 - (n & 7)));
        plain[n >> 3] |= (uint8_t)((v ^ (n >= 5 ? rx(n - 5) : 0)) << (7 - (n & 7)));
    }
    std::string id, data;
    for (unsigned i = 0; i < 36; i++) (i < 4 ? id : data) += fmt("%02x", plain[i]);
    const uint8_t* p = b.data() + 4;
    const unsigned s = p[0];
    const bool valid = p[3] == ((spread(s, 3) + 0x48) & 0xff) && p[4] == ((spread(s, 4) + 0xd0) & 0xff)
                       && p[5] == ((spread(s, 5) + 0xa0) & 0xff);
    const char* command = nullptr;
    if (valid && (q[7] & 0x10)) {
        auto P = [&](unsigned m) { return parity8((uint8_t)(s & m)); };
        auto T = [](unsigned x, int base, int was, int now) { return (unsigned)(spread(x, 1) + base + now - was) & 0xff; };
        unsigned at, e1, e2;
        if (!(q[21] & 0x04)) {
            at = 13;
            e1 = T(p[12], 0x6a, P(0xf9), P(0xfd));
            e2 = T(e1, 0x30, P(0xfd), 1 - P(0xff));
        } else {
            at = 18;
            e1 = T(p[17], 0x30, P(0xfe), 1 - P(0xff));
            e2 = T(e1, 0x30, 1 - P(0xff), P(0xfe));
        }
        const unsigned token = ((p[at] - e1) & 0xff) << 8 | ((p[at + 1] - e2) & 0xff);
        command = token == 0xcc00 ? "close" : token == 0xbb00 ? "open" : token == 0xbd00 ? "stop_or_release"
                  : token == 0x00ef ? "automode_a" : token == 0x00e3 ? "automode_b" : token == 0xaac0 ? "filler"
                  : token == 0xa9c0 ? "automode_companion" : nullptr;
    }
    Record r = rec("Elsner-Solexa");
    r.add("id", id);
    if (valid) r.add("rolling", fmt("%02x", s)).add("counter", (p[1] - spread(s, 1)) & 0xff);
    if (command) r.add("command", command);
    r.add("data", data).add("mic", "CRC");
    return one(sink, r);
}

int hanwell(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[rows.size() - 1].size() != 40) return kRejectLength;
    Row row = rows[rows.size() - 1];
    row.invert();
    Bytes b = row.extract(0, 40);
    reverseBuffer(b.data(), 5);
    if ((sumBytes(b.data(), 4) & 0xff) != b[4]) return kRejectIntegrity;
    Record r = rec("Hanwell-ML4000");
    r.add("id", b[0]).add("temperature_raw", b[2] << 4 | (b[3] & 15)).add("humidity_raw", b[1] << 4 | b[3] >> 4).add("mic", "CHECKSUM");
    return one(sink, r);
}

int wallarge(BitRows& rows, const RecordSink& sink) {
    int why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() != 56) continue;
        Row row = rows[k];
        row.invert();
        const Bytes b = row.extract(0, 56);
        unsigned par = 0;
        for (unsigned i = 0; i < 5; i++) par |= (unsigned)!parity8(b[i]) << (7 - i);
        if (b[5] != par || (sumBytes(b.data(), 5) & 0xff) != b[6]) { why = kRejectIntegrity; continue; }
        Record r = rec("WallarGe-CLTX001");
        r.add("id", be(b, 0, 2)).add("channel", ((b[3] >> 4) & 3) + 1).addIf((b[3] & 0x80) != 0, "battery_ok", 0)
            .add("temperature_C", s12((b[3] & 15) << 8 | b[4]) * 0.1).addIf((b[3] & 0x40) != 0, "test", 1).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return why;
}

}  // namespace

std::vector<DecoderEntry> batch31() {
    return {{6, elvEm1000}, {7, elvWs2000}, {33, wt450}, {108, hyundaiWs}, {109, wt0124}, {145, ws2032}, {229, wec2103},
            {292, wallarge}, {337, omni}, {364, solexa}, {371, hanwell}};
}

}  // namespace dect2::subghz
