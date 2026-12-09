// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Acurite and LaCrosse sensors. Bytes are numbered from the first bit of a row, MSB first.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

// n bytes of a row, zeros past its end
Bytes head(const Row& r, unsigned n, unsigned from = 0) { return r.extract(from, 8 * n); }

bool allZero(const Bytes& b) {
    for (const uint8_t v : b) if (v) return false;
    return true;
}

std::string hexText(const Bytes& b) {
    static const char* digits = "0123456789abcdef";
    std::string s;
    for (const uint8_t v : b) { s += digits[v >> 4]; s += digits[v & 15]; }
    return s;
}

int signed12(int v) { return v & 0x800 ? v - 0x1000 : v; }
int v7(uint8_t b) { return b & 0x7f; }
bool within(double v, double lo, double hi) { return v >= lo && v <= hi; }

Record rec(const char* model) {
    Record r;
    r.add("model", model);
    return r;
}

int one(const RecordSink& sink, const Record& r) {
    sink(r);
    return 1;
}

// ---------------------------------------------------------------- Acurite

int acurite896(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 12 || rows[0].size() < 24) return kRejectLength;
    const Bytes b = head(rows[0], 5);
    if (!b[0] || !b[1] || !b[2] || b[3] || b[4]) return kRejectContent;
    Record r = rec("Acurite-Rain");
    r.add("id", b[0]).add("rain_mm", ((b[1] & 15) << 8 | b[2]) * 0.5);
    return one(sink, r);
}

int acurite609(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 40) continue;
        const Bytes b = head(rows[i], 5);
        const unsigned sum = sumBytes(b.data(), 4);
        if (!sum || (sum & 0xff) != b[4]) { why = kRejectIntegrity; continue; }
        if (b[3] > 100) { why = kRejectContent; continue; }
        Record r = rec("Acurite-609TXC");
        r.add("id", b[0]).add("battery_ok", b[1] & 0x80 ? 0 : 1).add("temperature_C", signed12((b[1] & 15) << 8 | b[2]) / 10.0)
            .add("humidity", b[3]).add("status", b[1] >> 4).add("mic", "CHECKSUM");
        n += one(sink, r);
    }
    return n ? n : why;
}

const double kWindDir[16] = {315, 247.5, 292.5, 270, 337.5, 225, 0, 202.5, 67.5, 135, 90, 112.5, 45, 157.5, 22.5, 180};

// one message of the TXR family; b is the whole message including its checksum
int txrMessage(const Bytes& b, const RecordSink& sink) {
    const unsigned len = (unsigned)b.size(), type = b[2] & 0x3f;
    unsigned want = 0;
    switch (type) {
    case 0x01: case 0x04: want = 7; break;
    case 0x08: case 0x09: want = 6; break;
    case 0x20: case 0x30: case 0x31: case 0x38: case 0x05: case 0x06: case 0x07: want = 8; break;
    case 0x2f: want = 9; break;
    case 0x3a: case 0x3b: case 0x25: case 0x26: case 0x27: want = 10; break;
    default: return kRejectNotMine;
    }
    if (len != want) return kRejectLength;
    if ((sumBytes(b.data(), len - 1) & 0xff) != b[len - 1]) return kRejectIntegrity;
    if (type != 0x20 && parityBytes(b.data() + 2, len - 3)) return kRejectIntegrity;
    static const char* const letters[4] = {"C", "E", "B", "A"};
    const unsigned chan = b[0] >> 6;
    if (chan == 1 && type != 0x20 && type != 0x30) return kRejectContent;
    const std::string channel = letters[chan];
    const int id = (b[0] & 0x3f) << 8 | b[1];
    const int battery = (b[2] >> 6) & 1;
    const int seq = (b[0] >> 4) & 3;

    if (type == 0x04) {
        const int hum = v7(b[3]), raw = v7(b[4]) << 7 | v7(b[5]);
        const double t = (raw - 1000) / 10.0;
        if (!within(t, -40, 70) || (hum > 100 && hum != 127)) return kRejectContent;
        Record r = rec("Acurite-Tower");
        r.add("id", id).add("channel", channel).add("battery_ok", battery).add("temperature_C", t).addIf(hum != 127, "humidity", hum).add("mic", "CHECKSUM");
        if (raw & 0x3800) r.add("exception", 1).add("raw_msg", hexText(b));
        return one(sink, r);
    }
    if (type == 0x01) {
        Record r = rec("Acurite-Leak");
        r.add("id", id).add("channel", channel).add("battery_ok", battery).add("leak_detected", (b[3] >> 4) & 1).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    if (type == 0x08 || type == 0x09) {
        const int raw = v7(b[3]) << 7 | v7(b[4]);
        const double t = (raw - 1480) / 10.0;
        if (!within(t, -40, 158)) return kRejectContent;
        Record r = rec("Acurite-515");
        r.add("id", id).add("channel", channel + (type == 0x08 ? "R" : "F")).add("battery_ok", battery).add("temperature_F", t).add("mic", "CHECKSUM");
        if (raw & 0x3000) r.add("exception", 1).add("raw_msg", hexText(b));
        return one(sink, r);
    }
    if (type == 0x20) {
        const int hum = v7(b[3]);
        const double t = (((b[4] & 0x1f) << 7 | v7(b[5])) - 1480) / 10.0;
        if (hum > 100 || !within(t, -40, 158)) return kRejectContent;
        Record r = rec("Acurite-3n1");
        r.add("message_type", type).add("id", id).add("channel", channel).add("sequence_num", seq).add("battery_ok", battery)
            .add("wind_avg_mi_h", (double)v7(b[6])).add("temperature_F", t).add("humidity", hum).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    if (type == 0x30) {
        Record r = rec("Acurite-Rain899");
        r.add("id", id).add("channel", chan).add("battery_ok", battery).add("rain_mm", (v7(b[5]) << 7 | v7(b[6])) * 0.254).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    if (type == 0x31 || type == 0x38) {
        const int wind = (b[3] & 0x1f) << 3 | ((b[4] >> 4) & 7);
        Record r = rec("Acurite-5n1");
        r.add("message_type", type).add("id", (b[0] & 15) << 8 | b[1]).add("channel", channel).add("sequence_num", seq).add("battery_ok", battery)
            .add("wind_avg_km_h", wind ? wind * 0.8278 + 1.0 : 0.0);
        if (type == 0x31) {
            r.add("wind_dir_deg", kWindDir[b[4] & 15]).add("rain_in", (v7(b[5]) << 7 | v7(b[6])) * 0.01);
        } else {
            const double t = (((b[4] & 15) << 7 | v7(b[5])) - 400) / 10.0;
            const int hum = v7(b[6]);
            if (!within(t, -40, 158) || hum > 100) return kRejectContent;
            r.add("temperature_F", t).add("humidity", hum);
        }
        r.add("mic", "CHECKSUM");
        return one(sink, r);
    }
    if (type == 0x2f) {
        const int hum = v7(b[3]), raw = (b[4] & 0x1f) << 7 | v7(b[5]);
        const double t = (raw - 1480) / 10.0;
        if (hum > 100 || !within(t, -40, 158)) return kRejectContent;
        const int exception = ((raw & 0x3000) ? 1 : 0) + ((b[4] & 0x20) ? 1 : 0);
        Record r = rec("Acurite-6045M");
        r.add("id", id).add("channel", channel).add("battery_ok", battery).add("temperature_F", t).add("humidity", hum)
            .add("strike_count", v7(b[6]) << 1 | ((b[7] >> 6) & 1)).add("storm_dist", b[7] & 0x1f).add("active", (b[4] >> 6) & 1)
            .add("rfi", (b[7] >> 5) & 1).add("exception", exception).add("raw_msg", hexText(b));
        return one(sink, r);
    }
    // the remaining types carry wind speed in the same place
    const int wind = v7(b[3]) << 1 | ((b[4] >> 6) & 1);
    if (wind > 200) return kRejectContent;
    const double tempF = (((b[4] & 15) << 7 | v7(b[5])) - 400) / 10.0;
    const int hum = v7(b[6]);
    const double rainIn = ((b[5] & 3) << 7 | v7(b[6])) * 0.01;
    if (type == 0x3a || type == 0x3b) {
        Record r = rec("Acurite-Optimus");
        r.add("id", (b[0] & 15) << 8 | b[1]).add("channel", channel).add("sequence_num", seq).add("battery_ok", battery)
            .add("wind_avg_mi_h", (double)wind).add("wind_avg_km_h", wind * 1.609344);
        if (type == 0x3b) {
            if (!within(tempF, -40, 158) || hum > 100) return kRejectContent;
            r.add("temperature_F", tempF).add("humidity", hum);
        } else {
            r.add("wind_dir_deg", kWindDir[b[4] & 15]).add("rain_in", rainIn);
        }
        r.add("raw_msg", hexText(b));
        return one(sink, r);
    }
    // Atlas, 0x05..0x07 and with lightning 0x25..0x27
    int exception = 0;
    Record r = rec("Acurite-Atlas");
    r.add("id", (b[0] & 3) << 8 | b[1]).add("channel", channel).add("sequence_num", (b[0] >> 2) & 3).add("battery_ok", battery)
        .add("message_type", type).add("wind_avg_mi_h", (double)wind);
    const unsigned kind = type & 0x0f;
    if (kind == 5) {
        if (!within(tempF, -40, 158) || hum > 100) return kRejectContent;
        r.add("temperature_F", tempF).add("humidity", hum);
        exception += ((b[4] & 0x30) ? 1 : 0) + (hum == 0 ? 1 : 0);
    } else if (kind == 6) {
        const int dir = (b[4] & 0x1f) << 5 | ((b[5] >> 2) & 0x1f);
        if (dir > 360) return kRejectContent;
        r.add("wind_dir_deg", (double)dir).add("rain_in", rainIn);
        exception += (b[4] & 0x30) ? 1 : 0;
    } else {
        const int light = v7(b[5]) << 7 | v7(b[6]);
        if (light > 12000) return kRejectContent;
        r.add("uvi", (double)(b[4] & 15)).add("lux", light * 10);
    }
    if (type >= 0x25) r.add("strike_count", v7(b[7]) << 2 | ((b[8] >> 5) & 3)).add("strike_distance", b[8] & 0x1f);
    r.add("exception", exception).add("raw_msg", hexText(b));
    return one(sink, r);
}

int acuriteTxr(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        const unsigned len = rows[i].size() / 8;
        if (len < 6 || len > 10) continue;
        const Bytes b = head(rows[i], len);
        if (!b[0] && !b[1] && !b[2] && !b[len - 1]) continue;
        const int got = txrMessage(b, sink);
        if (got > 0) n += got; else why = got;
    }
    return n ? n : why;
}

// 986 and 985, sent LSB first: temperature, id (2), status and CRC are the last five bytes
int acuriteFridge(BitRows& rows, const RecordSink& sink, bool is985) {
    const unsigned bytes = is985 ? 7 : 5, at = bytes - 5, lo = is985 ? 55 : 39;
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() < lo || rows[i].size() > lo + 4) continue;
        Bytes b = head(rows[i], bytes);
        if (is985) {
            if (allZero(Bytes(b.begin() + 2, b.end()))) continue;
        } else if ((b[0] == 0 && b[1] == 0 && b[2] == 0) || (b[0] == 0xff && b[1] == 0xff && b[2] == 0xff)) {
            continue;
        }
        reverseBuffer(b.data(), b.size());
        const uint8_t* m = b.data() + at;
        const uint8_t crc = crc8Reflected(m, 4, 0x07, 0);
        if (crc != m[4] && crc != (m[4] | 0x80)) { why = kRejectIntegrity; continue; }
        const int t = m[0] & 0x80 ? -(m[0] & 0x7f) : m[0];
        if (is985 && !within(t, -40, 104) && t != 127 && t != -127) { why = kRejectContent; continue; }
        const int second = m[3] & 1;
        const int low = is985 && second ? (m[3] >> 2) & 1 : (m[3] >> 1) & 1;
        Record r = rec(is985 ? "Acurite-985" : "Acurite-986");
        r.add("id", m[1] << 8 | m[2]).add("channel", second ? "2F" : "1R").add("battery_ok", low ? 0 : 1)
            .add("temperature_F", (double)t).add("status", is985 ? (int)m[3] : m[3] >> 1).add("mic", "CRC");
        n += one(sink, r);
    }
    return n ? n : why;
}

int acurite986(BitRows& rows, const RecordSink& sink) { return acuriteFridge(rows, sink, false); }
int acurite985(BitRows& rows, const RecordSink& sink) { return acuriteFridge(rows, sink, true); }

int acurite606(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(3, 32);
    if (i < 0 || rows[i].size() > 33) return kRejectLength;
    const Bytes b = head(rows[i], 4);
    if (allZero(b)) return kRejectContent;
    if (lfsrDigest8(b.data(), 3, 0x98, 0xf1) != b[3]) return kRejectIntegrity;
    Record r = rec("Acurite-606TX");
    r.add("id", b[0]).add("channel", ((b[1] >> 4) & 3) + 1).add("battery_ok", b[1] >> 7).add("button", (b[1] >> 6) & 1)
        .add("temperature_C", signed12((b[1] & 15) << 8 | b[2]) / 10.0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int acurite590(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(3, 25);
    if (i < 0 || rows[i].size() != 25) return kRejectLength;
    const Bytes b = head(rows[i], 4);
    if (b[3] || allZero(b)) return kRejectContent;
    if (!(parity8(b[0]) ^ parity8(b[1] & 0xc0))) return kRejectIntegrity;
    const int v = signed12((b[1] & 15) << 8 | b[2]);
    Record r = rec("Acurite-590TX");
    r.add("id", b[0] & 0xfe).add("channel", (b[1] >> 4) & 3).add("battery_ok", b[0] & 1);
    if (v >= 0 && v <= 100) r.add("humidity", v);
    else r.add("temperature_C", (v - 500) / 10.0);
    r.add("mic", "PARITY");
    return one(sink, r);
}

int acurite275(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    std::vector<Bytes> list;
    for (unsigned i = 0; i < rows.size(); i++) if (rows[i].size() == 88) list.push_back(head(rows[i], 11));
    if (list.empty()) return kRejectLength;
    if (list.size() >= 3) {
        Bytes vote(11);
        for (unsigned k = 0; k < 11; k++) vote[k] = (uint8_t)((list[0][k] & list[1][k]) | (list[0][k] & list[2][k]) | (list[1][k] & list[2][k]));
        list.push_back(vote);
    }
    for (const Bytes& b : list) {
        if (allZero(b) || crc16Lsb(b.data(), 11, 0x00b2, 0x00d0)) continue;
        const int probe = b[5] & 3;
        Record r = rec(b[2] & 1 ? "Acurite-00275rm" : "Acurite-00276rm");
        r.add("subtype", probe).add("id", b[0] << 16 | b[1] << 8 | b[3]).add("battery_ok", (b[2] >> 6) & 1)
            .add("temperature_C", ((b[4] << 4 | b[5] >> 4) - 1000) / 10.0).add("humidity", (b[6] & 0x1f) << 2 | b[7] >> 6);
        if (probe == 1) r.add("water", (b[7] & 15) == 15 ? 1 : 0);
        if (probe == 2 || probe == 3) r.add("temperature_1_C", (((b[7] & 15) << 8 | b[8]) - 1000) / 10.0);
        if (probe == 3) r.add("humidity_1", b[9] & 0x7f);
        r.add("mic", "CRC");
        return one(sink, r);
    }
    return kRejectIntegrity;
}

int acurite1185(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    int why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() < 56) continue;
        Bytes b = head(rows[i], 7);
        reverseBuffer(b.data(), b.size());
        const unsigned sum = sumBytes(b.data(), 6);
        if (!sum || (sum & 0xff) != b[6]) { why = kRejectIntegrity; continue; }
        const int t1 = b[2] << 8 | b[3], t2 = b[4] << 8 | b[5];
        Record r = rec("Acurite-01185M");
        r.add("id", b[0]).add("channel", b[1] & 15).add("battery_ok", b[1] & 0x80 ? 0 : 1)
            .addIf(t1 > 200 && t1 < 7000, "temperature_1_F", (t1 - 900) / 10.0)
            .addIf(t2 > 200 && t2 < 7000, "temperature_2_F", (t2 - 900) / 10.0).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return why;
}

// ---------------------------------------------------------------- LaCrosse

int lacrosseTx(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 44) continue;
        int d[11];
        for (unsigned k = 0; k < 11; k++) d[k] = rows[i].byteAt(4 * k) >> 4;
        if (d[0] != 0 || d[1] != 0xa) { why = kRejectNotMine; continue; }
        int sum = 0;
        for (int k = 0; k < 10; k++) sum += d[k];
        const int odd = parity8((uint8_t)d[5]) ^ parity8((uint8_t)d[6]) ^ parity8((uint8_t)d[7]) ^ (d[4] & 1);
        if ((sum & 15) != d[10] || odd || d[8] != d[5] || d[9] != d[6]) { why = kRejectIntegrity; continue; }
        const int type = d[2], id = d[3] << 3 | d[4] >> 1, bin = d[5] << 8 | d[6] << 4 | d[7];
        const double dec = d[5] * 10 + d[6] + d[7] / 10.0;
        if (type != 0x0 && type != 0xe && type != 0xa) { why = kRejectContent; continue; }
        Record r = rec(type == 0xa ? "LaCrosse-TX5U" : "LaCrosse-TX");
        r.add("id", id);
        if (type == 0x0) r.add("temperature_C", dec - 50);
        else if (type == 0xe) r.addIf(bin != 0x0ff, "humidity", dec);
        else r.add("rain_in", bin * 0.0105).add("rain_raw", bin);
        r.add("mic", "PARITY");
        n += one(sink, r);
    }
    return n ? n : why;
}

bool tx141Digest(const Row& row) {
    const Bytes b = head(row, 5);
    return lfsrDigest8Reflect(b.data(), 4, 0x31, 0xf4) == b[4];
}

int lacrosseTx141(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    int i = rows.findRepeated(rows.size() <= 5 ? 3 : 5, 32);
    if (i < 0) i = rows.findRepeated(2, 64);
    if (i < 0 && rows.size() <= 4)
        for (unsigned k = 0; k < rows.size() && i < 0; k++)
            if ((rows[k].size() == 40 || rows[k].size() == 41) && tx141Digest(rows[k])) i = (int)k;
    if (i < 0) return kRejectLength;
    const Row& row = rows[i];
    const unsigned len = row.size();

    if (len >= 64) {
        const Bytes b = head(row, 8);
        if (b[0] >> 3 != 1) return kRejectNotMine;
        if (crc8(b.data(), 8, 0x31, 0)) return kRejectIntegrity;
        const int type = b[3] & 15, v1 = b[4] << 4 | b[5] >> 4, v2 = (b[5] & 15) << 8 | b[6];
        if (type != 1 && type != 2) return kRejectContent;
        Record r = rec("LaCrosse-TX141W");
        r.add("id", (b[0] & 7) << 16 | b[1] << 8 | b[2]).add("channel", (b[3] >> 4) & 3).add("battery_ok", b[3] & 0x80 ? 0 : 1);
        if (type == 1) r.add("temperature_C", (v1 - 500) / 10.0).add("humidity", v2);
        else r.add("wind_avg_km_h", v1 / 10.0).add("wind_dir_deg", v2);
        r.add("test", (b[3] >> 6) & 1).add("mic", "CRC");
        return one(sink, r);
    }
    if (len > 41 || (len == 41 && rows.size() <= 12)) return kRejectLength;
    const bool th = len >= 40;
    const Bytes b = head(row, 5);
    if (th && !tx141Digest(row)) return kRejectIntegrity;
    const double t = (((b[1] & 15) << 8 | b[2]) - 500) / 10.0;
    if (!b[0] || !within(t, -40, 140) || (th && (b[3] < 1 || b[3] > 100))) return kRejectContent;
    const int flag = b[1] >> 7, channel = (b[1] >> 4) & 3;
    const char* test = b[1] & 0x40 ? "Yes" : "No";
    Record r = rec(th ? "LaCrosse-TX141THBv2" : len >= 37 ? "LaCrosse-TX141Bv2" : len >= 33 ? "LaCrosse-TX141Bv3" : "LaCrosse-TX141B");
    r.add("id", b[0]);
    if (th) r.add("channel", channel).add("battery_ok", flag ? 0 : 1).add("temperature_C", t).add("humidity", b[3]).add("test", test).add("mic", "CRC");
    else if (len >= 37) r.add("channel", channel).add("temperature_C", t).add("battery_ok", flag).add("test", test);
    else if (len >= 33) r.add("channel", channel).add("battery_ok", flag).add("temperature_C", t).add("test", test);
    else r.add("temperature_C", t).add("battery_ok", flag).add("test", test);
    return one(sink, r);
}

// LaCrosse View frames: n bytes after the sync in the first row
bool viewBytes(const BitRows& rows, unsigned n, Bytes& b) {
    static const uint8_t sync[4] = {0xd2, 0xaa, 0x2d, 0xd4};
    const unsigned at = rows[0].find(sync, 32);
    if (at >= rows[0].size()) return false;
    b = head(rows[0], n, at + 32);
    return true;
}

int lacrosseTh(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 156 || rows[0].size() > 290) return kRejectLength;
    Bytes b;
    if (!viewBytes(rows, 8, b)) return kRejectNotMine;
    if (allZero(b) || (crc8(b.data(), 8, 0x31, 0) && crc8(b.data(), 8, 0x31, 0xac) && crc8(b.data(), 8, 0x31, 0xb2))) return kRejectIntegrity;
    const double t = ((b[4] << 4 | b[5] >> 4) - 400) / 10.0;
    const int hum = (b[5] & 15) << 8 | b[6];
    if (!within(t, -50, 70) || hum > 100) return kRejectContent;
    const int flags = b[3] & 0x31;
    Record r = rec(rows[0].size() < 280 ? "LaCrosse-TH3" : "LaCrosse-TH2");
    r.add("id", b[0] << 16 | b[1] << 8 | b[2]).add("battery_ok", b[3] & 0x80 ? 0 : 1).addIf(b[3] & 0x40, "retransmit", 1)
        .add("seq", (b[3] >> 1) & 7).addIf(flags != 0, "flags", flags).add("temperature_C", t).add("humidity", hum).add("mic", "CRC");
    return one(sink, r);
}

int lacrosseIt(BitRows& rows, const RecordSink& sink, const char* model) {
    static const uint8_t pattern[3] = {0xa2, 0xdd, 0x49};
    int n = 0, why = kRejectNotMine;
    for (unsigned i = 0; i < rows.size(); i++) {
        const unsigned at = rows[i].find(pattern, 24);
        if (at >= rows[i].size()) continue;
        if (at + 60 > rows[i].size()) { why = kRejectLength; continue; }
        const Bytes b = head(rows[i], 5, at + 20);
        if (crc8(b.data(), 4, 0x31, 0) != b[4]) { why = kRejectIntegrity; continue; }
        const int hum = b[3] & 0x7f;
        int id = (b[0] & 15) << 2 | b[1] >> 6;
        if (hum == 0x7d) id += 0x40;
        Record r = rec(model);
        r.add("id", id).add("battery_ok", b[3] & 0x80 ? 0 : 1).add("newbattery", (b[1] >> 5) & 1)
            .add("temperature_C", (b[1] & 15) * 10 + (b[2] >> 4) + (b[2] & 15) / 10.0 - 40)
            .addIf(hum != 0x6a && hum != 0x7d, "humidity", hum).add("mic", "CRC");
        n += one(sink, r);
    }
    return n ? n : why;
}

int lacrosseTx35(BitRows& rows, const RecordSink& sink) { return lacrosseIt(rows, sink, "LaCrosse-TX35DTHIT"); }
int lacrosseTx29(BitRows& rows, const RecordSink& sink) { return lacrosseIt(rows, sink, "LaCrosse-TX29IT"); }

int lacrosseBreeze(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 264) return kRejectLength;
    Bytes b;
    if (!viewBytes(rows, 11, b)) return kRejectNotMine;
    if (allZero(b) || crc8(b.data(), 11, 0x31, 0)) return kRejectIntegrity;
    const double t = ((b[4] << 4 | b[5] >> 4) - 400) / 10.0;
    const int hum = (b[5] & 15) << 8 | b[6];
    const double speed = (b[7] << 4 | b[8] >> 4) / 10.0;
    const int dir = (b[8] & 15) << 8 | b[9];
    if (hum > 100 || !within(t, -40, 70) || dir > 360 || speed > 200) return kRejectContent;
    Record r = rec("LaCrosse-BreezePro");
    r.add("id", b[0] << 16 | b[1] << 8 | b[2]).add("seq", (b[3] >> 1) & 7).add("flags", b[3] & 0xf1).add("temperature_C", t)
        .add("humidity", hum).add("wind_avg_km_h", speed).add("wind_dir_deg", dir).add("mic", "CRC");
    return one(sink, r);
}

int lacrosseRain(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 170 || rows[0].size() > 272) return kRejectLength;
    Bytes b;
    if (!viewBytes(rows, 11, b)) return kRejectNotMine;
    const bool long11 = !crc8(b.data(), 11, 0x31, 0);
    const bool w1 = long11 && b[4] == 0xaa && b[5] == 0xaa && b[6] == 0xaa && (b[8] & 15) == 0xa && b[9] == 0xaa;
    const bool r3 = !w1 && long11 && b[10] != 0;
    const bool r1 = !w1 && !r3 && b[10] == 0 && !crc8(b.data(), 8, 0x31, 0);
    if (allZero(b) || (!w1 && !r3 && !r1)) return kRejectIntegrity;
    const int flags = b[3] & 0x31;
    Record r = rec(w1 ? "LaCrosse-W1" : r3 ? "LaCrosse-R3" : "LaCrosse-R1");
    r.add("id", b[0] << 16 | b[1] << 8 | b[2]).add("battery_ok", b[3] & 0x80 ? 0 : 1).addIf(b[3] & 0x40, "startup", 1)
        .add("seq", (b[3] >> 1) & 7).addIf(flags != 0, "flags", flags);
    if (w1) {
        r.add("wind_avg_km_h", (b[7] << 4 | b[8] >> 4) / 10.0);
    } else {
        r.add("rain_mm", ((b[5] ^ 0xaa) << 16 | b[4] << 8 | b[6]) * 0.25);
        if (r3) r.add("rain2_mm", ((b[8] ^ 0xaa) << 16 | b[7] << 8 | b[9]) * 0.25);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int lacrosseWs7000(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    static const uint8_t start[1] = {0x01};
    const unsigned at = rows[0].find(start, 8);
    if (at >= rows[0].size()) return kRejectNotMine;
    const Row data = unstuff4b1s(rows[0], at + 8);
    const unsigned n = data.size() / 4 < 14 ? data.size() / 4 : 14;
    if (n < 7) return kRejectLength;
    int d[14] = {0};
    for (unsigned k = 0; k < n; k++) d[k] = reverseNibbles((uint8_t)(data.byteAt(4 * k) >> 4));
    const int type = d[0];
    if (type > 5) return kRejectContent;
    static const unsigned need[6] = {3, 6, 3, 6, 10, 7};
    if (n < need[type]) return kRejectLength;
    int x = 0, sum = 5;
    for (unsigned k = 0; k + 1 < n; k++) { x ^= d[k]; sum += d[k]; }
    if (x || (sum & 15) != d[n - 1]) return kRejectIntegrity;

    static const char* const models[6] = {"LaCrosse-WS700027", "LaCrosse-WS700022", "LaCrosse-WS700016",
                                          "LaCrosse-WS700015", "LaCrosse-WS700020", "LaCrosse-WS250019"};
    const int address = d[1] & 7;
    const double t = (d[1] & 8 ? -1.0 : 1.0) * (d[4] * 10 + d[3] + d[2] / 10.0);
    const auto bcd = [](int a, int b, int c) { return a * 100 + b * 10 + c; };
    Record r = rec(models[type]);
    r.add("id", type << 4 | address).add("channel", address);
    switch (type) {
    case 0: r.add("temperature_C", t); break;
    case 1: r.add("temperature_C", t).add("humidity", d[7] * 10 + d[6]); break;
    case 2: r.add("rain_mm", (d[4] << 8 | d[3] << 4 | d[2]) * 0.3); break;
    case 3:
        r.add("wind_avg_km_h", d[4] * 10 + d[3] + d[2] / 10.0).add("wind_dir_deg", (double)((d[7] >> 2) * 100 + d[6] * 10 + d[5]))
            .add("wind_dev_deg", (d[7] & 3) * 22.5);
        break;
    case 4: r.add("temperature_C", t).add("humidity", d[7] * 10 + d[6]).add("pressure_hPa", bcd(d[10], d[9], d[8]) + 200); break;
    default: {
        long long scale = 1;
        for (int k = 0; k < d[5]; k++) scale *= 10;
        r.add("light_lux", (long long)bcd(d[4], d[3], d[2]) * scale).add("exposure_mins", bcd(d[8], d[7], d[6]));
    }
    }
    r.add("mic", "CHECKSUM");
    return one(sink, r);
}

int lacrosseWs2310(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        if (row.size() != 52) continue;
        const uint8_t first = row.byteAt(0);
        if (first != 0x09 && first != 0x06) { why = kRejectNotMine; continue; }
        int d[13];
        for (unsigned k = 0; k < 13; k++) d[k] = row.byteAt(4 * k) >> 4;
        int ones = row.bit(9), sum = 0;
        for (unsigned k = 27; k <= 39; k++) ones += row.bit(k);
        for (int k = 0; k < 12; k++) sum += d[k];
        if (d[10] != (~d[7] & 15) || d[11] != (~d[8] & 15) || !(ones & 1) || (sum & 15) != d[12]) { why = kRejectIntegrity; continue; }
        const bool ws3600 = first == 0x06;
        const int type = ((d[2] >> 3) & 1) * 4 + (d[2] & 3);
        Record r = rec(ws3600 ? "LaCrosse-WS3600" : "LaCrosse-WS2310");
        r.add("id", d[3] << 4 | d[4]);
        if (type == 0) r.add("temperature_C", (d[7] * 100 + d[8] * 10 + d[9] - (ws3600 ? 400 : 300)) / 10.0);
        else if (type == 1 && !(d[7] == 0xa && d[8] == 0xa)) r.add("humidity", d[7] * 10 + d[8]);
        else if (type == 2) r.add("rain_mm", (d[7] << 8 | d[8] << 4 | d[9]) * 0.518);
        else if ((type == 3 || type == 7) && !(d[7] == 0xf && d[8] == 0xe))
            r.add(type == 3 ? "wind_avg_m_s" : "wind_max_m_s", (d[7] * 16 + d[8]) / 10.0).add("wind_dir_deg", d[9] * 22.5);
        else { why = kRejectContent; continue; }
        n += one(sink, r);
    }
    return n ? n : why;
}

}  // namespace

std::vector<DecoderEntry> batch01() {
    return {{8, lacrosseTx},    {10, acurite896},      {11, acurite609},  {34, lacrosseWs2310}, {40, acuriteTxr},    {41, acurite986},
            {55, acurite606},   {73, lacrosseTx141},   {74, acurite275},  {75, lacrosseTx35},   {76, lacrosseTx29},  {124, lacrosseWs7000},
            {163, acurite590},  {166, lacrosseBreeze}, {171, lacrosseTh}, {175, lacrosseRain},  {197, acurite1185},  {326, acurite985}};
}

}  // namespace dect2::subghz
