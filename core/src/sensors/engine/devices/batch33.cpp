// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Heating thermostats and a spa remote. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <algorithm>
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

unsigned bitsAt(const Row& r, unsigned from, unsigned count) {
    unsigned v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (unsigned)r.bit(from + i);
    return v;
}

// one row holding the sync of `bits` bits; the position after it, or -1
int afterSync(const Row& row, const uint8_t* sync, unsigned bits) {
    const unsigned pos = row.find(sync, bits);
    return pos >= row.size() ? -1 : (int)(pos + bits);
}

int cm921(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 60) return kRejectLength;
    static const uint8_t sync[4] = {0x55, 0x5f, 0xf0, 0x04};
    const int at = afterSync(rows[0], sync, 30);
    if (at < 0) return kRejectNotMine;
    const Bytes in = uart8n1(rows[0], (unsigned)at);
    if (in.size() < 5 || in[0] != 0x33 || in[1] != 0x55 || in[2] != 0x53) return kRejectNotMine;
    size_t end = in.size();
    while (end > 3 && in[end - 1] == 0x55) end--;
    if (end == in.size() || end < 5 || in[end - 1] != 0x35) return kRejectNotMine;
    end--;
    Bytes m;
    unsigned v = 0, n = 0;
    for (size_t k = 3; k < end; k++)
        for (int s = 6; s >= 0; s -= 2) {
            const unsigned pair = (in[k] >> s) & 3;
            if (pair != 1 && pair != 2) return kRejectContent;
            v = v << 1 | (pair == 1 ? 1u : 0u);
            if (++n == 8) { m.push_back((uint8_t)v); v = n = 0; }
        }
    if (m.empty() || n) return kRejectContent;
    const unsigned h = m[0];
    const unsigned ids = h == 0x14 ? 1 : (h == 0x18 || h == 0x1c || h == 0x10 || h == 0x3c) ? 2 : (h >> 2) & 3;
    const size_t head = 1 + 3 * ids;
    if (m.size() < head + 4) return kRejectLength;
    if (sumBytes(m.data(), m.size()) & 0xff) return kRejectIntegrity;
    const unsigned command = (unsigned)m[head] << 8 | m[head + 1], len = m[head + 2];
    if (head + 3 + len + 1 > m.size()) return kRejectLength;
    const uint8_t* p = m.data() + head + 3;
    auto be = [&](unsigned i) { return (unsigned)p[i] << 8 | p[i + 1]; };
    std::string idText;
    for (unsigned i = 0; i < ids; i++) {
        if (i) idText += ' ';
        idText += fmt("%06x", (unsigned)m[1 + 3 * i] << 16 | m[2 + 3 * i] << 8 | m[3 + 3 * i]);
    }
    Record r = rec("Honeywell-CM921");
    r.add("ids", idText);
    if (command == 0x1030 && len == 16) {
        r.add("zone_idx", (int)p[0]);
        for (unsigned i = 1; i + 3 <= len; i += 3) {
            static const char* const names[4] = {"max_flow_temp", "pump_run_time", "actuator_run_time", "min_flow_temp"};
            if (p[i] >= 0xc8 && p[i] <= 0xcb) r.add(names[p[i] - 0xc8], (int)p[i + 2]);
        }
    } else if (command == 0x313f && len == 1) {
        r.add("time_request", (int)p[0]);
    } else if (command == 0x313f && len == 9) {
        char buf[48];
        snprintf(buf, sizeof buf, "%02u:%02u:%02u %02u-%02u-%04u", p[4] & 0x1fu, (unsigned)p[3], (unsigned)p[2], (unsigned)p[5], (unsigned)p[6], be(7));
        r.add("datetime", buf);
    } else if (command == 0x0008 && len == 2) {
        r.add("domain_id", (int)p[0]).add("demand", p[1] / 200.0);
    } else if (command == 0x3ef0 && len == 3) {
        r.add("status", p[1] / 200.0);
    } else if (command == 0x3ef0 && len == 6) {
        r.add("boiler_modulation_level", p[1] / 200.0).add("flame_status", (int)p[3]);
    } else if (command == 0x2309 && len == 3) {
        r.add("zone", (int)p[0]).add("setpoint", be(1) / 100.0);
    } else if (command == 0x1100 && (len == 5 || len == 8)) {
        r.add("domain_id", (int)p[0]).add("cycle_rate", p[1] / 4.0).add("minimum_on_time", p[2] / 4.0).add("minimum_off_time", p[3] / 4.0);
        if (len == 8) r.add("proportional_band_width", be(5) / 100.0);
    } else if (command == 0x0009 && len == 3) {
        r.add("device_number", (int)p[0]).add("failsafe_mode", p[1] == 0 ? "off" : p[1] == 1 ? "20-80" : "unknown");
    } else if (command == 0x3b00 && len == 2) {
        r.add("domain_id", (int)p[0]).add("state", p[1] / 200.0);
    } else if (command == 0x30c9) {
        for (unsigned i = 0; i + 3 <= len; i += 3)
            r.add(fmt("temperature (zone %u)", p[i]), (int16_t)be(i + 1) / 100.0);
    } else if (command == 0x1fd4 && len >= 3) {
        r.add("ticker", be(1));
    } else if (command == 0x3150 && len >= 2) {
        r.add("zone", (int)p[0]).add("heat_demand", (int)p[1]);
    } else {
        r.add("unknown", command);
    }
    r.add("mic", "CHECKSUM");
    return one(sink, r);
}

int danfossCfr(BitRows& rows, const RecordSink& sink) {
    unsigned k = 0;
    while (k < rows.size() && (rows[k].size() < 246 || rows[k].size() > 260)) k++;
    if (k == rows.size()) return kRejectLength;
    const Row& row = rows[k];
    static const uint8_t sync[2] = {0x36, 0x5c};
    const unsigned pos = row.find(sync, 16, 112);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 126 > row.size()) return kRejectLength;
    static const uint8_t symbols[16] = {0x25, 0x29, 0x32, 0x0e, 0x13, 0x2a, 0x1a, 0x26, 0x34, 0x19, 0x15, 0x31, 0x2c, 0x0b, 0x0d, 0x16};
    uint8_t b[10] = {};
    for (unsigned i = 0; i < 20; i++) {
        const unsigned s = bitsAt(row, pos + 6 + 6 * i, 6);
        unsigned n = 0;
        while (n < 16 && symbols[n] != s) n++;
        if (n == 16) return kRejectContent;
        b[i / 2] = (uint8_t)(b[i / 2] << 4 | n);
    }
    if (b[0] != 0x02) return kRejectNotMine;
    if (crc16(b, 8, 0x1021, 0) != (b[8] << 8 | b[9])) return kRejectIntegrity;
    const unsigned sw = b[3] & 15;
    Record r = rec("Danfoss-CFR");
    r.add("id", b[1] << 8 | b[2]).add("temperature_C", b[5] + b[4] / 256.0).add("setpoint_C", b[7] + b[6] / 256.0)
        .add("switch", sw == 2 ? "DAY" : sw == 4 ? "TIMER" : sw == 8 ? "NIGHT" : "ERROR").add("mic", "CRC");
    return one(sink, r);
}

int x3d(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 80) return kRejectLength;
    static const uint8_t sync[6] = {0xaa, 0xaa, 0x81, 0x69, 0x96, 0x7e};
    const int at = afterSync(rows[0], sync, 48);
    if (at < 0) return kRejectNotMine;
    Bytes b = rows[0].extract((unsigned)at, std::min(64u, (rows[0].size() - (unsigned)at) / 8) * 8);
    unsigned reg = 0x1ff;
    for (uint8_t& v : b) {
        v ^= reverse8((uint8_t)reg);
        for (int i = 0; i < 8; i++) reg = reg >> 1 | ((reg ^ (reg >> 5)) & 1) << 8;
    }
    if (b.empty()) return kRejectLength;
    const unsigned n = b[0];
    if (n < 2 || n > 64 || n > b.size()) return kRejectLength;
    if (crc16(b.data(), n - 2, 0x1021, 0) != (b[n - 2] << 8 | b[n - 1])) return kRejectIntegrity;
    const unsigned body = n - 2;
    if (body < 12) return kRejectLength;
    const unsigned type = b[3], flags = b[4] & 0xe0, ext = b[11];
    unsigned at2 = 12;
    const unsigned extLen = ext == 0x01 ? 1 : ext == 0x08 ? 3 : 0;
    if (at2 + extLen + 4 > body) return kRejectLength;
    auto le = [&](unsigned i) { return (unsigned)b[i] | (unsigned)b[i + 1] << 8; };
    Record r = rec("DeltaDore-X3D");
    static const char* const types[4] = {"Sensor", "Standard", "Pairing", "Beacon"};
    r.add("id", (unsigned)b[5] | (unsigned)b[6] << 8 | (unsigned)b[7] << 16).add("network", (int)b[8])
        .add("subtype", type < 4 ? types[type] : "Unknown").add("msg_id", le(at2 + extLen)).add("msg_no", (int)b[2]);
    if (ext == 0x08)
        r.add("temperature_C", (int16_t)le(13) / 100.0).add("temperature_type", b[12] == 0 ? "indoor" : b[12] == 1 ? "outdoor" : "");
    at2 += extLen + 4;
    if ((flags & 0x20) && (b[10] == 0x01 || b[10] == 0x41)) r.add("wnd_stat", b[10] == 0x01 ? "Closed" : "Opened");
    if (type == 1 && !(flags & 0x20)) {
        if (at2 + 12 > body) return kRejectLength;
        std::string raw;
        for (unsigned i = at2 + 12; i < body; i++) raw += fmt("%02x", b[i]);
        r.add("retry", (int)b[at2]).add("transfer", le(at2 + 1)).add("transfer_ack", le(at2 + 3)).add("target", le(at2 + 5))
            .add("target_ack", le(at2 + 10)).add("action", (int)b[at2 + 7]).add("register_high", (int)b[at2 + 8])
            .add("register_low", (int)b[at2 + 9]).add("raw_msg", raw);
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int eberle(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 80) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t sync[4] = {0x00, 0x0f, 0xe0, 0x30};
    int why = kRejectNotMine;
    for (unsigned pos = row.find(sync, 30); pos < row.size(); pos = row.find(sync, 30, pos + 1)) {
        Row bits;
        row.diffManchesterDecode(pos + 30, bits, 25);
        if (bits.size() < 25) { why = kRejectLength; continue; }
        unsigned sum = 0;
        for (unsigned g = 0; g < 6; g++)
            for (unsigned i = 0; i < 4; i++) sum += (unsigned)bits.bit(1 + 4 * g + i) << i;
        if ((sum & 15) != 0xb) { why = kRejectIntegrity; continue; }
        unsigned out = 0, x = 0;
        for (unsigned i = 0; i < 24; i++) {
            x ^= (unsigned)bits.bit(1 + i);
            out = out << 1 | (x ^ 1);
        }
        const unsigned id = out >> 12, action = (out >> 8) & 15;
        static const char* const names[4] = {"Learn", "Reset", "On", "Off"};
        static const unsigned odd[4] = {0x3, 0xb, 0xe, 0x5}, even[4] = {0xc, 0x4, 0x1, 0xa};
        const char* name = "Unknown";
        for (int i = 0; i < 4; i++)
            if (((id & 1) ? odd : even)[i] == action) name = names[i];
        Record r = rec("Eberle-Instat868r1");
        r.add("id", id).add("command", name).add("action_code", action).add("data", (out >> 4) & 15).add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return why;
}

int wfhtRf(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 54) return kRejectLength;
    Row row = rows[0];
    row.invert();
    if (bitsAt(row, 0, 8) != 0xa5) return kRejectNotMine;
    auto lsb = [&](unsigned from, unsigned count) {
        unsigned v = 0;
        for (unsigned i = 0; i < count; i++) v |= (unsigned)row.bit(from + i) << i;
        return v;
    };
    const unsigned id = lsb(8, 16), flags = lsb(24, 4), temp = lsb(28, 9), set = lsb(37, 9), sum = lsb(46, 8);
    if (!(id | flags | temp | set | sum)) return kRejectContent;
    if ((((id & 0xff) + (id >> 8) + flags + (temp & 0xff) + (temp >> 8) + (set & 0xff) + (set >> 8)) & 0xff) != sum) return kRejectIntegrity;
    Record r = rec("Watts-WFHTRF");
    r.add("id", id).add("pairing", flags & 1).add("temperature_C", temp / 10.0).add("setpoint_C", set / 10.0).add("flags", flags)
        .add("mic", "CHECKSUM");
    return one(sink, r);
}

int wattsVision(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t sync[5] = {0xaa, 0xd3, 0x91, 0xd3, 0x91};
    const int at = afterSync(rows[0], sync, 40);
    if (at < 0) return kRejectNotMine;
    const unsigned len = rows[0].byteAt((unsigned)at);
    if (len != 0x14 && len != 0x22) return kRejectNotMine;
    if ((unsigned)at + (len + 3) * 8 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract((unsigned)at, (len + 3) * 8);
    if (crc16Lsb(b.data() + 1, len - 2, 0xa001, 0xffff) != (b[len - 1] | b[len] << 8)) return kRejectIntegrity;
    if (crc16(b.data(), len + 1, 0x8005, 0xffff) != (b[len + 1] << 8 | b[len + 2])) return kRejectIntegrity;
    if (b[5] != 0xc6) return kRejectNotMine;
    auto word = [&](unsigned i) {
        return (unsigned)b[i] << 24 | (unsigned)b[i + 1] << 16 | (unsigned)b[i + 2] << 8 | b[i + 3];
    };
    Record r = rec("Watts-Vision");
    r.add("id", fmt("%08x", word(1))).add("dest", fmt("%08x", word(6))).add("msg_type", len == 0x14 ? "command" : "status");
    for (unsigned i = 10; i + 1 < len; ) {
        const unsigned tag = b[i], size = (tag >> 6) + 1;
        if (!tag || i + 1 + size > len - 1) break;
        const uint8_t* v = b.data() + i + 1;
        i += 1 + size;
        const unsigned w = size >= 2 ? (unsigned)v[0] << 8 | v[1] : v[0];
        auto temp = [&](const char* key) { if (w != 0x084c) r.add(key, w / 10.0); };
        switch (tag) {
            case 0x03: r.add("association_id", w); break;
            case 0xdf: r.add("state_raw", fmt("%08x", word((unsigned)(v - b.data())))); break;
            case 0x3b: r.add("flags_raw", w); break;
            case 0x8d: r.add("report_flags_0", (int)v[0]).add("report_flags_1", (int)v[1]).add("report_flags_2", (int)v[2]); break;
            case 0x8a: {
                temp("mode_setpoint_F");
                const char* mode = "unknown";
                switch (v[2]) {
                    case 0x00: mode = "Comfort"; break;
                    case 0x01: mode = "Off"; break;
                    case 0x02: mode = "Anti-freeze"; break;
                    case 0x03: mode = "Reduced/ECO"; break;
                    case 0x04: mode = "Boost/Timer"; break;
                    case 0x08: mode = "Auto (Comfort phase)"; break;
                    case 0x0b: mode = "Auto (Reduced phase)"; break;
                    case 0x10: mode = "Manual/Temporary"; break;
                }
                r.add("setpoint_mode", mode);
                break;
            }
            case 0x4b: temp("temperature_F"); break;
            case 0x5e: temp("temperature_2_F"); break;
            case 0xcc: {
                const unsigned second = (unsigned)v[2] << 8 | v[3];
                if (w) r.add("floor_limit_1_F", w / 10.0);
                if (second) r.add("floor_limit_2_F", second / 10.0);
                break;
            }
            case 0x8e: {
                static const char* const modes[4] = {"Amb", "FLR", "FLL", "Air"};
                r.add("setpoint_min_C", (int)v[0]).add("setpoint_max_C", (int)v[1]).add("sensor_mode", modes[v[2] & 3])
                    .add("sensor_flags_raw", (int)v[2]);
                break;
            }
            case 0x4c: r.add("diagnostic_code", (int)v[0]).add("diagnostic_flags", (int)v[1]); break;
        }
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int wfhtLcd(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 160) return kRejectLength;
    static const uint8_t sync[4] = {0xd3, 0x91, 0xd3, 0x91};
    const int at = afterSync(rows[0], sync, 32);
    if (at < 0) return kRejectNotMine;
    if ((unsigned)at + 128 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract((unsigned)at, 128);
    if (b[0] != 0x0d || b[1] != 0xff || b[2] != 0xff || b[3] != 0xfe || (b[4] & 0xfc)) return kRejectNotMine;
    if ((crc8(b.data(), 12, 0xe6, 0) ^ 0xbe ^ b[12]) != b[13]) return kRejectIntegrity;
    if (crc16(b.data(), 14, 0x8005, 0xffff) != (b[14] << 8 | b[15])) return kRejectIntegrity;
    if (!(b[5] | b[6] | b[7])) return kRejectContent;
    char id[16];
    snprintf(id, sizeof id, "%02X:%02X:%02X", b[5], b[6], b[7]);
    Record r = rec("Watts-WFHTLCDRF");
    r.add("id", id).add("mode", b[4] & 2 ? "heat" : "cool").add("pairing", b[4] & 1 ? "true" : "false")
        .add("temperature_C", (int16_t)(b[8] << 8 | b[9]) / 10.0).add("setpoint_C", (int16_t)(b[10] << 8 | b[11]) / 10.0)
        .add("call_for_heat", b[12] == 0x64 ? 100 : 0).add("mic", "CRC");
    return one(sink, r);
}

int vaillant(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 128) return kRejectLength;
    Row bits;
    unsigned ones = 0;
    for (unsigned i = 0; i < rows[0].size(); i++) {
        const int bit = rows[0].bit(i);
        if (!bit && ones == 5) { ones = 0; continue; }
        ones = bit ? ones + 1 : 0;
        bits.push(bit);
    }
    const bool normal = bits.size() >= 128 && bits.size() <= 131, detect = bits.size() >= 168 && bits.size() <= 171;
    if (!normal && !detect) return kRejectLength;
    Bytes b = bits.extract(0, normal ? 128 : 168);
    reverseBuffer(b.data(), b.size());
    if (b[0] || b[1] || b[2] != 0x7e) return kRejectNotMine;
    const unsigned check = normal ? 12 : 17;
    if ((sumBytes(b.data() + 3, check - 3) + (b[check] << 8 | b[check + 1])) & 0xffff) return kRejectIntegrity;
    Record r = rec("Vaillant-VRT340f");
    if (detect) {
        r.add("id", b[11] << 8 | b[12]);
        return one(sink, r);
    }
    r.add("id", b[3] << 8 | b[4]).add("heating", !b[10] ? "OFF" : b[10] & 0x80 ? "ON (2-point)" : "ON (analogue)")
        .add("heating_temp", b[10] & 0x7f).add("water", b[9] & 0x08 ? "off" : "ON").add("battery_ok", b[11] ? 0 : 1);
    return one(sink, r);
}

int rosstech(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 55 || rows[0].size() > 300) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t data[2] = {0xdd, 0x40}, bond[2] = {0xcd, 0x00};
    unsigned pos = row.find(data, 11);
    if (pos >= row.size()) pos = row.find(bond, 11);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 55 > row.size()) return kRejectLength;
    uint8_t b[5];
    for (unsigned i = 0; i < 5; i++) {
        const unsigned g = bitsAt(row, pos + 11 * i, 11);
        b[i] = (uint8_t)(g >> 2);
        if (!(g >> 10) || (g & 1) || (parity8(b[i]) ^ ((g >> 1) & 1))) return kRejectContent;
    }
    if ((0xff ^ xorBytes(b, 4)) != b[4]) return kRejectIntegrity;
    Record r = rec("Rosstech-Spa");
    r.add("id", b[1] << 8 | b[2]).add("msg_type", b[0] == 0xba ? "Data" : "Bond").add("temperature_F", (int)b[3]).add("mic", "CHECKSUM");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch33() {
    return {{26, danfossCfr}, {77, vaillant}, {185, cm921}, {253, wfhtRf}, {265, rosstech}, {269, x3d}, {348, wfhtLcd},
            {358, eberle}, {366, wattsVision}};
}

}  // namespace dect2::subghz
