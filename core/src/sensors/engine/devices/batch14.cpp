// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Plug and panel energy monitors and electricity meters. Bytes are MSB first unless a device sends them otherwise.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

uint32_t be(const uint8_t* d, unsigned n) {
    uint32_t v = 0;
    for (unsigned i = 0; i < n; i++) v = v << 8 | d[i];
    return v;
}
uint32_t le(const uint8_t* d, unsigned n) {
    uint32_t v = 0;
    for (unsigned i = n; i-- > 0;) v = v << 8 | d[i];
    return v;
}
std::string hexText(const uint8_t* d, size_t n, bool upper = false) {
    const char* digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; i++) { s += digits[d[i] >> 4]; s += digits[d[i] & 15]; }
    return s;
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
// the `count` bytes behind the first match of a 24 or 32 bit sync word
int afterSync(const Row& row, uint32_t sync, unsigned width, unsigned count, Bytes& out) {
    uint8_t pattern[4];
    for (unsigned i = 0; i < width / 8; i++) pattern[i] = (uint8_t)(sync >> (width - 8 - 8 * i));
    const unsigned p = row.find(pattern, width);
    if (p >= row.size()) return kRejectNotMine;
    if (p + width + 8 * count > row.size()) return kRejectLength;
    out = row.extract(p + width, 8 * count);
    return 0;
}

// ---------------------------------------------------------------- Revolt

int revoltNc(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 104) return kRejectLength;
    Row row = rows[0];
    row.invert();
    const Bytes b = row.extract(0, 104);
    const unsigned sum = sumBytes(b.data(), 11) & 0xff;
    if (!sum || sum != b[11]) return kRejectIntegrity;
    Record r = rec("Revolt-NC5462");
    r.add("id", (b[0] & 0x7f) << 8 | b[1]).add("voltage_V", b[2]).add("current_A", be(&b[3], 2) * 0.01).add("frequency_Hz", b[5])
        .add("power_W", be(&b[6], 2) * 0.1).add("power_factor_VA", b[8] * 0.01).add("energy_kWh", be(&b[9], 2) * 0.01)
        .add("button", b[0] >> 7).add("mic", "CHECKSUM");
    return one(sink, r);
}

int revoltZx(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 120 || rows[0].size() > 176) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t sync = 0x2a;
    const unsigned p = row.find(&sync, 8);
    if (p > 8) return kRejectNotMine;
    Bytes b = row.extract(p + 8, (row.size() - p - 8) / 8 * 8);
    reverseBuffer(b.data(), b.size());
    if (b.empty() || b[0] < 4 || b[0] >= b.size()) return kRejectLength;
    const unsigned n = b[0];
    if ((sumBytes(b.data(), n) & 0xff) != b[n]) return kRejectIntegrity;
    Record r = rec("Revolt-ZX7717");
    r.add("id", le(&b[1], 2)).add("version", b[3]);
    const bool cold = n == 17 || n == 18;
    const unsigned type = n == 13 || n == 14 || cold ? b[cold ? 9 : 5] : 0;
    if ((n == 13 || n == 17) && type == 0x06) {
        const unsigned at = n == 13 ? 7 : 11;
        r.add("current_A", le(&b[at], 2) * 0.001).add("voltage_V", le(&b[at + 2], 2) * 0.1).add("power_W", le(&b[at + 4], 2) * 0.1);
    } else if ((n == 14 || n == 18) && type == 0x07) {
        r.add("energy_kWh", le(&b[n == 14 ? 6 : 10], 3) * 0.01);
    }
    r.add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- BlueLine

uint8_t bluelineCrc(uint16_t v) {
    const uint8_t b[2] = {(uint8_t)v, (uint8_t)(v >> 8)};
    return crc8(b, 2, 0x07, 0);
}

// The transmitter id is learned: from its id message, else from the id that most often explains failed messages.
struct BluelineIds {
    uint16_t id = 0;
    std::vector<uint16_t> votes;
    void vote(uint16_t payload, uint8_t crc) {
        if (votes.empty()) votes.assign(16384, 0);
        for (unsigned i = 0; i < 16384; i++)
            if (bluelineCrc((uint16_t)(payload - 4 * i)) == crc && votes[i] < 0xffff) votes[i]++;
        unsigned best = 0, ties = 0;
        for (unsigned i = 0; i < 16384; i++) {
            if (votes[i] > votes[best]) { best = i; ties = 0; }
            else if (i != best && votes[i] == votes[best]) ties++;
        }
        if (!ties && votes[best] >= 4) {
            id = (uint16_t)(4 * best);
            votes.clear();
        }
    }
};

int blueline(BitRows& rows, const RecordSink& sink) {
    thread_local BluelineIds ids;
    int n = 0, why = kRejectLength;
    uint32_t failed = 0xffffffff;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 32) continue;
        Row row = rows[i];
        row.invert();
        const Bytes b = row.extract(0, 32);
        if (b[0] != 0xfe) { why = kRejectNotMine; continue; }
        const uint16_t payload = (uint16_t)(b[1] | b[2] << 8);
        const unsigned type = b[1] & 3;
        const uint16_t value = type ? (uint16_t)(payload - ids.id) : payload;
        if (bluelineCrc(value) != b[3]) {
            why = kRejectIntegrity;
            // the repeats of one transmission count once
            const uint32_t key = (uint32_t)payload << 8 | b[3];
            if (type && key != failed) ids.vote(payload, b[3]);
            failed = key;
            continue;
        }
        if (!type) ids.id = payload;
        Record r = rec("Blueline-PowerCost");
        r.add("id", ids.id);
        if (type == 1) {
            r.add("gap", value);
        } else if (type == 2) {
            const unsigned flags = (value & 0xff) >> 2;
            r.add("flags", flags).add("battery_ok", flags & 0x20 ? 0 : 1).add("temperature_C", 0.436 * (value >> 8) - 30.36);
        } else if (type == 3) {
            r.add("impulses", value);
        }
        r.add("mic", "CRC");
        n += one(sink, r);
    }
    return n ? n : why;
}

// ---------------------------------------------------------------- Eco-Eye, emonTx, ELV, ESIC

int ecoEye(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    Bytes b;
    if (const int why = afterSync(rows[0], 0xaa2dd4, 24, 5, b)) return why;
    if ((sumBytes(b.data(), 4) & 0xff) != b[4]) return kRejectIntegrity;
    Record r = rec("EcoEye");
    r.add("current_used_A", be(&b[2], 2) * 0.01).add("current_pv_A", be(&b[0], 2) * 0.01).add("mic", "CHECKSUM");
    return one(sink, r);
}

int emonPacket(Bytes b, const RecordSink& sink) {
    if (b[0] != 0x2d || b[1] != 0xd2 || b[3] != 0x1a || b[32] != 0xaa) return kRejectContent;
    if (crc16Lsb(&b[1], 29, 0xa001, 0xffff) != le(&b[30], 2)) return kRejectIntegrity;
    Record r = rec("emonTx-Energy");
    r.add("node", b[2] & 0x1f);
    for (unsigned i = 0; i < 4; i++) r.add("ct" + std::to_string(i + 1), (int)(int16_t)le(&b[4 + 2 * i], 2));
    r.add("batt_Vrms", le(&b[12], 2) * 0.01).add("pulse", le(&b[26], 4));
    for (unsigned i = 0; i < 6; i++) {
        const unsigned t = le(&b[14 + 2 * i], 2);
        r.addIf(t != 3000, "temp" + std::to_string(i + 1) + "_C", t * 0.1);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int emonTx(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    int n = 0, why = kRejectNotMine;
    for (unsigned i = 0; i < row.size();) {
        unsigned e = i + 1;
        while (e < row.size() && row.bit(e) != row.bit(e - 1)) e++;
        if (e - i >= 22) {
            for (unsigned h = e - 1; h <= e + 4 && h + 33 * 8 <= row.size(); h++) {
                const unsigned head = (row.byteAt(h) << 8 | row.byteAt(h + 8)) >> 5;
                if (head != 0x16e && head != 0x691) continue;
                Bytes b = row.extract(h, 33 * 8);
                if (head == 0x691) for (uint8_t& v : b) v = (uint8_t)~v;
                const int got = emonPacket(b, sink);
                if (got > 0) { n += got; break; }
                why = got;
            }
        }
        i = e;
    }
    return n ? n : why;
}

int elvEsa(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || (rows[0].size() != 160 && rows[0].size() != 176)) return kRejectLength;
    const unsigned n = (rows[0].size() - 16) / 8;
    const Bytes in = rows[0].extract(16, 8 * n);
    const unsigned check = (be(&in[n - 2], 2) - sumBytes(in.data(), n - 2)) & 0xffff;
    const bool gira = check == 0xee11;
    if (!gira && check != 0xf00f) return kRejectIntegrity;
    if (gira && n < 20) return kRejectLength;
    Bytes b = in;
    b[0] = in[0] ^ 0x89;
    for (unsigned i = 1; i + 4 <= n; i++) b[i] = (uint8_t)(in[i] ^ (in[i - 1] + 0x24));
    b[n - 3] = (uint8_t)(in[n - 3] ^ 0xff);
    const unsigned constant = gira ? (unsigned)(b[16] << 8 | (b[17] ^ b[1])) : be(&b[14], 2) ^ b[1];
    if (!constant) return kRejectContent;
    const uint32_t total = gira ? be(&b[8], 3) : be(&b[5], 4);
    const unsigned impulses = be(&b[gira ? 11 : 9], 2);
    const char* model = gira ? "Gira-EHZ" : b[3] == 0x01 ? "ESAx000WZ" : b[3] == 0x03 ? "ESA1000Z" : "ESA-unknown";
    Record r = rec(model);
    r.add("id", be(&b[1], 2)).add("impulses", impulses).add("impulses_total", total).add("impulse_constant", constant)
        .add("total_kWh", (double)total / constant).add("impulse_kWh", (double)impulses / constant)
        .add("sequence_id", b[0] & (gira ? 0x3f : 0x7f)).add("is_retry", (b[0] >> (gira ? 6 : 7)) & 1);
    if (gira) r.add("status", be(&b[3], 2)).add("power", be(&b[6], 2));
    r.add("mic", "CRC");
    return one(sink, r);
}

int emt7110(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 120 || rows[0].size() > 140) return kRejectLength;
    Bytes b;
    if (const int why = afterSync(rows[0], 0xaa2dd4, 24, 12, b)) return why;
    if (sumBytes(b.data(), 12) & 0xff) return kRejectIntegrity;
    Record r = rec("ESIC-EMT7110");
    r.add("id", be(b.data(), 4)).add("power_W", ((b[4] & 0x3f) << 8 | b[5]) * 0.5).add("current_A", be(&b[6], 2) * 0.001)
        .add("voltage_V", 128 + b[8] * 0.5).add("energy_kWh", ((b[9] & 0x3f) << 8 | b[10]) * 0.01).add("pairing", b[4] >> 7)
        .add("connected", (b[4] >> 6) & 1).add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- Elster

// Looks at every bit offset for a length field and a matching CRC-16/X-25; each byte is XORed with `mask`.
int elsterFrame(const Row& row, uint8_t mask, unsigned lengthBytes, unsigned minLength, Bytes& out) {
    for (unsigned p = 0; p + 8 * (minLength + 2) <= row.size(); p++) {
        unsigned len = row.byteAt(p) ^ mask;
        if (lengthBytes == 2) len = len << 8 | (row.byteAt(p + 8) ^ mask);
        if (len < minLength || len > 200 || p + 8 * (len + 2) > row.size()) continue;
        Bytes b = row.extract(p, 8 * (len + 2));
        for (uint8_t& v : b) v ^= mask;
        if ((uint16_t)(crc16Lsb(b.data(), len, 0x8408, 0xffff) ^ 0xffff) != le(&b[len], 2)) continue;
        out = std::move(b);
        return (int)len;
    }
    return kRejectIntegrity;
}

int elster(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 88) return kRejectLength;
    Bytes b;
    const int len = elsterFrame(rows[0], 0x55, 1, 9, b);
    if (len < 0) return len;
    const uint32_t src = be(&b[2], 4), dst = be(&b[6], 4);
    Record r = rec("Elster-PowerMeter");
    r.add("id", std::to_string(src)).add("dst", std::to_string(dst)).add("flags", b[1]);
    r.addIf(len == 40 && b[1] == 0x08 && !dst, "frame_type", "beacon");
    if (!(src >> 31) && len >= 68 && b[16] == 0x33 && b[18] == 0xce) {
        r.add("ctr", b[19]).add("cur_hour", be(&b[22], 2)).add("last_hour", be(&b[24], 2));
        std::string hourly;
        const unsigned count = b[26] < 17 ? b[26] : 17;
        for (unsigned i = 0; i < count; i++) {
            char s[24];
            std::snprintf(s, sizeof s, "%s%.2f", i ? "," : "", be(&b[27 + 2 * i], 2) * 0.01);
            hourly += s;
        }
        r.add("hourly_kWh", hourly).add("reading_kWh", (double)be(&b[61], 3));
    }
    r.add("data_raw", len > 10 ? hexText(&b[10], len - 10) : std::string()).add("mic", "CRC");
    return one(sink, r);
}

int elster2(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 112) return kRejectLength;
    Bytes b;
    const int len = elsterFrame(rows[0], 0xaa, 2, 12, b);
    if (len < 0) return len;
    const uint32_t src = be(&b[3], 4), dst = be(&b[7], 4);
    Record r = rec("Elster-PowerMeter2");
    r.add("id", std::to_string(src)).add("dst", std::to_string(dst)).add("mesh", src >> 31);
    if (!(src >> 31) && len > 16) {
        const unsigned msg = b[16];
        r.add("msg", hexText(&b[16], 1));
        if ((msg == 0x57 || msg == 0x7f) && len > 30) {
            const unsigned count = b[28], first = msg == 0x57 ? 30 : 29;
            if (count >= 1 && count <= 8 && first + 20 * count <= (unsigned)len) {
                std::string ids;
                for (unsigned i = 0; i < count; i++) ids += (i ? "," : "") + hexText(&b[first + 20 * i], 4);
                r.add("nbr_ids", ids);
            }
        }
    }
    r.add("data_raw", len > 12 ? hexText(&b[12], len - 12) : std::string()).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- GEO minim+

// days since 2007-01-01 as year-month-day
std::string geoDate(unsigned days, unsigned hour, unsigned minute) {
    unsigned year = 2007;
    const auto leap = [](unsigned y) { return y % 4 == 0 && (y % 100 != 0 || y % 400 == 0); };
    while (days >= (leap(year) ? 366u : 365u)) days -= leap(year++) ? 366 : 365;
    static const unsigned length[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    unsigned month = 0;
    for (;; month++) {
        const unsigned n = length[month] + (month == 1 && leap(year) ? 1 : 0);
        if (days < n) break;
        days -= n;
    }
    char s[40];
    std::snprintf(s, sizeof s, "%04u-%02u-%02u %02u:%02u", year, month + 1, days + 1, hour, minute);
    return s;
}

int geoMinim(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t sync[4] = {0xaa, 0xaa, 0x7b, 0xb9}, inverted[4] = {0x55, 0x55, 0x7b, 0xb9};
    unsigned p = row.find(sync, 32);
    if (p >= row.size()) p = row.find(inverted, 32);
    if (p >= row.size()) return kRejectNotMine;
    p += 32;
    const unsigned whole = (row.size() - p) / 8;
    if (whole != 11 && whole != 48) return kRejectLength;
    const Bytes b = row.extract(p, 8 * whole);
    const unsigned len = b[3];
    if ((len != 5 && len != 42) || whole != len + 6) return kRejectContent;
    if (crc16(b.data(), 4 + len, 0x8005, 0) != be(&b[4 + len], 2)) return kRejectIntegrity;
    const std::string id = hexText(b.data(), 3, true);
    if (len == 5) {
        Record r = rec("GEO-minimCT");
        r.add("id", id).add("power_VA", 10 * ((b[4] & 15) << 8 | b[5]) + (b[4] & 0x40 ? 5 : 0))
            .addIf((b[4] & 0xb0) != 0x30, "flags4", b[4] & 0xb0).add("uptime_s", 8 * be(&b[6], 3)).add("mic", "CRC");
        return one(sink, r);
    }
    Record r = rec("GEO-minimDP");
    r.add("id", id).add("power_W", 5 * (b[4] + (b[5] & 0x7f) * 256)).add("energy_kWh", (b[14] + (b[15] & 7) * 256) * 0.001)
        .add("clock", geoDate(le(&b[30], 2), b[32] & 31, b[33] & 63)).addIf(b[5] & 0x80, "flags5", b[5] & 0x80)
        .addIf((b[15] & 0xf8) != 0x40, "flags15", b[15] & 0xf8).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- IKEA Sparsnas

// the repeating key of a sensor id
void sparsnasKey(uint32_t id, uint8_t key[5]) {
    const uint32_t k = id - 0x5d38e8cbu;
    key[0] = (uint8_t)(k >> 24);
    key[1] = (uint8_t)k;
    key[2] = (uint8_t)(k >> 8);
    key[3] = 0x47;
    key[4] = (uint8_t)(k >> 16);
}

// the id whose key turns bytes 5 to 8 back into that id, -1 when none does
long sparsnasFindId(const Bytes& b) {
    const uint32_t sent = be(&b[5], 4);
    for (uint32_t id = 0; id <= 999999; id++) {
        uint8_t key[5];
        sparsnasKey(id, key);
        if ((sent ^ be(key, 4)) == id && (b[17] ^ key[2]) <= 100) return (long)id;
    }
    return -1;
}

int sparsnas(BitRows& rows, const RecordSink& sink) {
    thread_local long known = -1;
    if (rows.empty() || rows[0].size() < 160 || rows[0].size() > 260) return kRejectLength;
    Bytes b;
    if (const int why = afterSync(rows[0], 0xaaaad201, 32, 20, b)) return why;
    if (crc16(b.data(), 18, 0x8005, 0xffff) != be(&b[18], 2)) return kRejectIntegrity;
    if (b[0] != 0x11 || b[3] != 0x07) return kRejectContent;
    if (known < 0) known = sparsnasFindId(b);
    uint8_t key[5];
    sparsnasKey(known < 0 ? 0 : (uint32_t)known, key);
    Bytes d = b;
    for (unsigned i = 5; i < 18; i++) d[i] ^= key[(i - 5) % 5];
    Record r = rec("Ikea-Sparsnas");
    r.add("id", known < 0 ? 0L : known);
    if (known >= 0 && be(&d[5], 4) == (uint32_t)known) {
        const uint32_t pulses = be(&d[13], 4);
        r.add("sequence", be(&d[9], 2)).add("battery_ok", d[17] * 0.01).add("pulses_per_kWh", 1000).add("cumulative_kWh", pulses / 1000.0)
            .add("effect", be(&d[11], 2)).add("pulses", pulses).add("mode", b[4] ^ 0x0f);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch14() {
    return {{45, emonTx}, {117, elvEsa}, {130, sparsnas}, {136, emt7110}, {176, blueline}, {224, geoMinim}, {239, revoltNc},
            {274, revoltZx}, {338, elster}, {351, ecoEye}, {373, elster2}};
}

}  // namespace dect2::subghz
