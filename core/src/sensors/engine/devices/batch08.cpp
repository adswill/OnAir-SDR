// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Govee radio sensors with scrambled payload, Auriol, Inkbird and inFactory sensors. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string fmt(const char* f, unsigned v) {
    char buf[16];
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

int signed12(unsigned v) { return v & 0x800 ? (int)v - 0x1000 : (int)v; }

// ---------------------------------------------------------------- Govee

struct Govee {
    unsigned length = 0;   // the length byte
    Bytes d;               // plain bytes
};

int goveeFrame(const BitRows& rows, Govee& out) {
    static const uint8_t sync[3] = {0x2c, 0x4c, 0x4a}, shifted[3] = {0x16, 0x26, 0x25};
    static const char key[] =
        "s6amyEvO8UslCY0eZjgc2S6APCVLgLxzFvL2Z5GWPW7fKVjy2oAU6uiKU3lZCHm6"
        "2VYQQuCtgxzPgGd8UDRPVZpDRAsh5EdYq1E4j4morJ3vd6tWx8BiWOLDc2I8wKUK";
    const Row* row = nullptr;
    unsigned at = 0;
    for (int pass = 0; pass < 2 && !row; pass++)
        for (unsigned k = 0; k < rows.size() && !row; k++) {
            if (rows[k].size() < 56) continue;
            const unsigned p = rows[k].find(pass ? shifted : sync, 24);
            if (p < rows[k].size()) {
                row = &rows[k];
                at = p + (unsigned)pass;
            }
        }
    if (!row) return kRejectNotMine;
    if (at + 24 + 32 > row->size()) return kRejectLength;
    const unsigned length = row->byteAt(at + 24), seed = row->byteAt(at + 32);
    if (length < 3 || at + 24 + 8 * (length + 1) > row->size()) return kRejectLength;
    const unsigned n = length - 3;
    const Bytes c = row->extract(at + 40, 8 * (n + 2));
    if (crc16(c.data(), n, 0x1021, 0x1d0f) != (c[n] << 8 | c[n + 1])) return kRejectIntegrity;
    out.length = length;
    out.d.resize(n);
    for (unsigned i = 0; i < n; i++) out.d[i] = (uint8_t)(c[i] ^ (uint8_t)key[(i + seed) % 128]);
    return 0;
}

Record goveeRecord(const char* model, const Bytes& d) {
    const uint32_t wire = (uint32_t)d[1] << 24 | (uint32_t)d[2] << 16 | (uint32_t)d[3] << 8 | d[4];
    Record r = rec(model);
    r.add("id", fmt("%08x", wire << 16 | wire >> 16)).add("id_wire", fmt("%08x", wire));
    return r;
}

int h5059(BitRows& rows, const RecordSink& sink) {
    Govee g;
    if (const int why = goveeFrame(rows, g)) return why;
    const Bytes& d = g.d;
    if (g.length > 127 || d.size() < 19 || d.size() > 64) return kRejectLength;
    const char* event = "Unknown";
    int wet = -1;
    if (d[0] == 0x11) {
        event = "Telemetry";
        if (d[13] == 5) {
            event = "Button Press";
            wet = 0;
        } else if (d[13] == 6 && d[17] && (d[14] == 1 || d[15] == 1)) {
            event = "Water Leak";
            wet = 1;
        } else if (d[13] == 7) {
            event = "Post Alarm";
        }
    } else if (d[0] == 1) {
        event = "Pairing";
    } else if (d[0] == 2) {
        event = "Class 0x02";
    }
    Record r = goveeRecord("Govee-H5059", d);
    r.add("event", event).add("msg_class", fmt("0x%02x", d[0])).add("subtype", fmt("0x%02x", d[13]))
        .addIf(wet >= 0, "detect_wet", wet).addIf(wet == 1, "leak_top", d[14] == 1 ? 1 : 0)
        .addIf(wet == 1, "leak_bottom", d[15] == 1 ? 1 : 0).add("mic", "CRC");
    return one(sink, r);
}

struct Reading { double t1, t2, humidity; };

Reading reading(const uint8_t* p) {
    const uint32_t w = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    return {((w >> 11) & 0x7ff) / 10.0 - 40, (w & 0x7ff) / 10.0 - 40, (w >> 22) / 10.0};
}

int h5112(BitRows& rows, const RecordSink& sink) {
    Govee g;
    if (const int why = goveeFrame(rows, g)) return why;
    const Bytes& d = g.d;
    const bool report = d.size() == 57 && d[0] == 0x13;
    if (!report && !(d.size() == 28 && d[0] == 0x71)) return kRejectNotMine;
    const Reading now = reading(&d[6]);
    if (now.humidity > 100) return kRejectContent;
    Record r = goveeRecord("Govee-H5112", d);
    r.add("battery_ok", d[5] > 0 ? 1 : 0).add("battery_pct", d[5]).add("temperature_C", now.t1)
        .add("temperature_2_C", now.t2).add("humidity", now.humidity);
    if (report) {
        Value t1 = Value::array(), t2 = Value::array(), humidity = Value::array();
        for (unsigned i = 0; i < 10; i++) {
            const Reading h = reading(&d[17 + 4 * i]);
            t1.push(h.t1);
            t2.push(h.t2);
            humidity.push(h.humidity);
        }
        r.add("temperature_C_history", t1).add("temperature_2_C_history", t2).add("humidity_history", humidity);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int h5310(BitRows& rows, const RecordSink& sink) {
    Govee g;
    if (const int why = goveeFrame(rows, g)) return why;
    const Bytes& d = g.d;
    const char* event;
    unsigned battery = 5, temperature = 6;
    if (g.length == 0x10 && d[0] == 0x11) {
        event = "Temperature Update";
        battery = 6;
        temperature = 7;
    } else if (g.length == 0x3d && d[0] == 0x1b) {
        event = "Periodic Update";
    } else if (g.length == 0x1f && d[0] == 0x71 && d[8] == 0xcc && d[9] == 0xff) {
        event = "Status";
    } else {
        return kRejectNotMine;
    }
    const double t = ((int)(d[temperature] | d[temperature + 1] << 8) - 33168) / 10.0;
    if (t < -20 || t > 60) return kRejectContent;
    Record r = goveeRecord("Govee-H5310", d);
    r.add("event", event).add("battery_ok", d[battery] > 0 ? 1 : 0).add("battery_pct", d[battery]).add("temperature_C", t)
        .add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Auriol

int auriol4ld(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() != 52) continue;
        const Bytes b = rows[k].extract(0, 52);
        if (b[3] != 0xf0 || (b[1] & 0x40)) {
            why = kRejectContent;
            continue;
        }
        const uint32_t rain = (uint32_t)b[4] << 12 | b[5] << 4 | b[6] >> 4;
        Record r = rec("Auriol-4LD5661");
        r.add("id", fmt("%02x", b[0])).add("battery_ok", b[1] >> 7)
            .add("temperature_C", signed12((b[1] & 15) << 8 | b[2]) / 10.0).add("rain_mm", rain * 1.0).add("rain", rain);
        n += one(sink, r);
    }
    return n ? n : why;
}

int auriolAft(BitRows& rows, const RecordSink& sink) {
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() != 68) continue;
        if (row.byteAt(0) != 0xa5) return kRejectNotMine;
        const Bytes f = row.extract(4, 64);
        if ((sumBytes(f.data(), 6) & 0xff) != f[6] || lfsrDigest8(f.data(), 6, 0x83, 0xec) != f[7]) return kRejectIntegrity;
        auto nibble = [&](unsigned i) { return (unsigned)(row.byteAt(4 * i) >> 4); };
        const int t = (int)(nibble(8) * 100 + nibble(9) * 10 + nibble(10));
        Record r = rec("Auriol-AFT77B2");
        r.add("id", f[1]).add("temperature_C", (nibble(7) & 8 ? -t : t) / 10.0).add("mic", "CRC");
        return one(sink, r);
    }
    return kRejectLength;
}

int auriolAfw(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(12, 36);
    if (k < 0) return kRejectLength;
    const Bytes b = rows[(unsigned)k].extract(0, 40);
    if (b[3] >> 4 != 0xa) return kRejectNotMine;
    const unsigned humidity = (b[3] & 15) << 4 | b[4] >> 4;
    const int t = signed12((b[1] & 15) << 8 | b[2]);
    if (humidity > 100 || t < -511 || t > 767) return kRejectContent;
    Record r = rec("Auriol-AFW2A1");
    r.add("id", b[0]).add("channel", (b[1] >> 4 & 3) + 1).add("battery_ok", b[1] >> 7).add("button", b[1] >> 6 & 1)
        .add("temperature_C", t / 10.0).add("humidity", humidity);
    return one(sink, r);
}

int auriolAhfl(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(2, 42);
    if (k < 0 || rows[(unsigned)k].size() != 42) return kRejectLength;
    const Bytes b = rows[(unsigned)k].extract(0, 42);
    if (b[4] >> 4 != 4 || (b[3] & 1)) return kRejectNotMine;
    if (((sumNibbles(b.data(), 4) + (b[4] >> 4)) & 0x3f) != (unsigned)((b[4] & 15) << 2 | b[5] >> 6)) return kRejectIntegrity;
    Record r = rec("Auriol-AHFL");
    r.add("id", b[0]).add("channel", (b[1] >> 4 & 3) + 1).add("battery_ok", b[1] >> 7).add("button", b[1] >> 6 & 1)
        .add("temperature_C", signed12((b[1] & 15) << 8 | b[2]) / 10.0).add("humidity", b[3] >> 1).add("mic", "CHECKSUM");
    return one(sink, r);
}

int auriolHg02832(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 2 || rows[0].size() != 1 || rows[1].size() != 40) return kRejectLength;
    Row row = rows[1];
    row.invert();
    const Bytes b = row.extract(0, 40);
    const uint8_t x = (uint8_t)(b[0] ^ b[1] ^ b[2] ^ b[3]);
    if (crc8(&x, 1, 0x31, 0x53) != b[4]) return kRejectIntegrity;
    Record r = rec("Auriol-HG02832");
    r.add("id", b[0]).add("channel", (b[2] >> 4 & 3) + 1).add("battery_ok", b[2] & 0x80 ? 0 : 1)
        .add("temperature_C", signed12((b[2] & 15) << 8 | b[3]) / 10.0).add("humidity", b[1]).add("button", b[2] >> 6 & 1)
        .add("mic", "CRC");
    return one(sink, r);
}

int auriolHg04641a(BitRows& rows, const RecordSink& sink) {
    const int k = rows.findRepeated(2, 36);
    if (k < 0 || rows[(unsigned)k].size() != 36) return kRejectLength;
    const Bytes b = rows[(unsigned)k].extract(0, 36);
    if ((sumNibbles(b.data(), 4) & 15) != (unsigned)(b[4] >> 4)) return kRejectIntegrity;
    const unsigned flags = b[2] >> 4;
    if ((flags & 7) != 1) return kRejectContent;
    const int t = signed12((b[2] & 15) << 8 | b[3]);
    if (t < -400 || t > 600) return kRejectContent;
    Record r = rec("Auriol-HG04641A");
    r.add("id", fmt("%04x", (unsigned)(b[0] << 8 | b[1]))).add("battery_ok", flags & 8 ? 0 : 1).add("temperature_C", t / 10.0)
        .add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- Inkbird, inFactory

int inkbird(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 187) return kRejectLength;
    static const uint8_t sync[5] = {0xaa, 0xaa, 0xaa, 0x2d, 0xd4};
    const unsigned p = rows[0].find(sync, 40);
    if (p >= rows[0].size()) return kRejectNotMine;
    if (p + 40 + 145 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(p + 40, 152);
    if (crc16Lsb(b.data(), 16, 0xa001, 0x86f4) != (b[16] | b[17] << 8)) return kRejectIntegrity;
    auto word = [&](unsigned i) { return (int)(int16_t)(b[i] | b[i + 1] << 8); };
    Record r = rec("Inkbird-ITH20R");
    r.add("id", b[8] | b[9] << 8).add("battery_ok", b[7] / 100.0).add("sensor_num", b[4]).add("temperature_C", word(10) / 10.0)
        .add("temperature_2_C", word(12) / 10.0).add("humidity", (b[14] | b[15] << 8) / 10.0).add("mic", "CRC");
    return one(sink, r);
}

int infactory(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 40 || rows[0].size() > 42) return kRejectLength;
    const Bytes b = rows[0].extract(0, 40);
    const unsigned channel = b[4] & 3;
    if (!channel) return kRejectContent;
    const uint8_t m[4] = {b[0], (uint8_t)((b[4] & 15) << 4 | (b[1] & 15)), b[2], b[3]};
    if ((crc4(m, 4, 0x3, 0) ^ (b[4] >> 4)) != b[1] >> 4) return kRejectIntegrity;
    const int t = (b[2] << 4 | b[3] >> 4) - 900;
    const unsigned humidity = 10 * (b[3] & 15) + (b[4] >> 4);
    if (t < -400 || t > 1580 || humidity > 100) return kRejectContent;
    Record r = rec("inFactory-TH");
    r.add("id", b[0]).add("channel", channel).add("battery_ok", b[1] & 4 ? 0 : 1).add("button", b[1] >> 3 & 1)
        .add("temperature_F", t / 10.0).add("humidity", humidity).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch08() {
    return {{91, infactory}, {141, auriolHg02832}, {146, auriolAfw}, {183, auriolAhfl}, {184, auriolAft}, {194, inkbird},
            {200, auriol4ld}, {300, h5059}, {349, h5310}, {350, h5112}, {357, auriolHg04641a}};
}

}  // namespace dect2::subghz
