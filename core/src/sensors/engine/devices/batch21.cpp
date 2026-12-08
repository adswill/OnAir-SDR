// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Fan, fireplace and light remotes, alarm sensors and two temperature sensors. Bit 0 is the first bit of a row.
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

unsigned bitsAt(const Row& r, unsigned from, unsigned count) {
    unsigned v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (unsigned)r.bit(from + i);
    return v;
}

// first row of exactly `len` bits seen at least `repeats` times
int exactRow(const BitRows& rows, unsigned len, unsigned repeats) {
    for (unsigned i = 0; i < rows.size(); i++)
        if (rows[i].size() == len && rows.countEqual(i) >= repeats) return (int)i;
    return -1;
}

int philipsAj(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 40) return kRejectLength;
    Row row = rows[0];
    row.invert();
    const Bytes b = row.extract(0, 40);
    if (b[0]) return kRejectNotMine;
    if (!(b[2] | b[3] | b[4])) return kRejectContent;
    if (xorBytes(b.data(), 5) && b[4] != xorBytes(b.data(), 3)) return kRejectIntegrity;
    const int channel = b[1] == 0x5a ? 1 : b[1] == 0x45 ? 2 : b[1] == 0x36 ? 3 : 0;
    Record r = rec("Philips-AJ7010");
    r.add("channel", channel).add("temperature_C", ((b[3] & 0x3f) << 8 | b[2]) / 353.0 - 9.2).add("mic", "CHECKSUM");
    return one(sink, r);
}

int regencyFan(BitRows& rows, const RecordSink& sink) {
    const int i = exactRow(rows, 21, 4);
    if (i < 0) return kRejectLength;
    Row row = rows[(unsigned)i];
    row.invert();
    uint8_t b[3];
    row.extract(1, 20, b);
    reverseBuffer(b, 3);
    if ((sumNibbles(b, 2) & 15) != b[2]) return kRejectIntegrity;
    const unsigned command = b[0] >> 4, value = b[1];
    const char* name = nullptr;
    std::string text;
    if (command == 1) { name = "fan_speed"; text = "stop"; }
    else if (command == 2 && value >= 1 && value <= 7) { name = "fan_speed"; text = fmt("speed %u", value); }
    else if (command == 4 && value <= 195) { name = "light_intensity"; text = fmt("%u %%", value); }
    else if (command == 5 && value <= 1) { name = "light_delay"; text = value ? "on" : "off"; }
    else if (command == 6 && (value == 0x07 || value == 0x83)) { name = "fan_direction"; text = value == 0x07 ? "clockwise" : "counter-clockwise"; }
    else return kRejectContent;
    Record r = rec("Regency-Remote");
    r.add("channel", ~b[0] & 15).add("command", name).add("value", text).add("mic", "CHECKSUM");
    return one(sink, r);
}

int martec(BitRows& rows, const RecordSink& sink) {
    const int i = exactRow(rows, 22, 2);
    if (i < 0) return kRejectLength;
    const Row& row = rows[(unsigned)i];
    if (bitsAt(row, 0, 4) != 0x8) return kRejectNotMine;
    const unsigned body = bitsAt(row, 1, 16);
    if (!body) return kRejectContent;
    if ((((body >> 12) + (body >> 8) + (body >> 4) + body) & 15) != bitsAt(row, 18, 4)) return kRejectIntegrity;
    const unsigned channel = reverse8((uint8_t)(~bitsAt(row, 4, 4) & 15)) >> 4;
    const unsigned dim = bitsAt(row, 8, 7);
    static const char* const speed[4] = {"off", "high", "medium", "low"};
    Record r = rec("Martec-MPLCD");
    r.add("id", channel).add("dimmer", dim ? 42 - (int)dim : 0).add("speed", speed[bitsAt(row, 15, 2)]).add("mic", "CHECKSUM");
    return one(sink, r);
}

int universalFan(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(3, 33);
    if (i < 0) return kRejectLength;
    const Row& row = rows[(unsigned)i];
    if (!row.bit(32)) return kRejectNotMine;
    const Bytes b = row.extract(0, 32);
    const unsigned x = xorBytes(b.data(), 4);
    if (((x >> 4) ^ (x & 15)) != 0xa) return kRejectIntegrity;
    const unsigned code = bitsAt(row, 20, 5);
    static const struct { unsigned code; const char* name; } names[] = {
        {0x19, "All Off"}, {0x17, "Light On/Off"}, {0x1b, "Forward"}, {0x0a, "Fan"}, {0x0e, "Reverse"}, {0x09, "Fan Off"},
        {0x0f, "Speed 1"}, {0x0d, "Speed 2"}, {0x03, "Speed 3"}, {0x15, "Speed 4"}, {0x10, "Speed 5"}, {0x13, "speed 6"},
        {0x1d, "1H"}, {0x16, "2H"}, {0x06, "3H"}};
    const char* name = "Unknown";
    for (const auto& n : names) if (n.code == code) name = n.name;
    Record r = rec("UniFan-24V");
    r.add("id", bitsAt(row, 0, 20)).add("button", name).add("button_code", code).add("counter", bitsAt(row, 25, 3)).add("mic", "CHECKSUM");
    return one(sink, r);
}

int proflame(BitRows& rows, const RecordSink& sink) {
    int why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() < 182) continue;
        uint8_t d[7];
        bool ok = true;
        for (unsigned w = 0; ok && w < 7; w++) {
            const unsigned at = 26 * w;
            ok = bitsAt(row, at, 4) == 0xe;
            unsigned v = 0;
            for (unsigned i = 0; ok && i < 11; i++) {
                const unsigned pair = bitsAt(row, at + 4 + 2 * i, 2);
                ok = pair == 1 || pair == 2;
                v = v << 1 | (pair == 2 ? 1u : 0u);
            }
            // v: 8 data bits, padding, parity, end guard
            ok = ok && (v & 1) && ((v >> 2) & 1) == (w == 0 ? 1u : 0u) && !(parity8((uint8_t)(v >> 3)) ^ (((v >> 2) ^ (v >> 1)) & 1));
            d[w] = (uint8_t)(v >> 3);
        }
        if (!ok) { why = kRejectContent; continue; }
        const unsigned c1 = d[3], c2 = d[4];
        Record r = rec("Proflame2-Remote");
        r.add("id", fmt("%06x", (unsigned)d[0] << 16 | d[1] << 8 | d[2])).add("cmd1", fmt("%02x", c1)).add("cmd2", fmt("%02x", c2))
            .add("err1", fmt("%02x", d[5])).add("err2", fmt("%02x", d[6])).add("pilot", c1 >> 7).add("light", (c1 >> 4) & 7)
            .add("thermostat", (c1 >> 1) & 1).add("power", c1 & 1).add("front", c2 >> 7).add("fan", (c2 >> 4) & 7)
            .add("aux", (c2 >> 3) & 1).add("flame", c2 & 7).add("mic", "PARITY");
        return one(sink, r);
    }
    return why;
}

int srSmith(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 120 || rows[0].size() > 144) return kRejectLength;
    static const uint8_t sync[5] = {0xaa, 0xd3, 0x91, 0xd3, 0x91};
    const unsigned pos = rows[0].find(sync, 40);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 120 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(pos + 40, 80);
    if (crc16(b.data(), 8, 0x8005, 0xffff) != (b[8] << 8 | b[9])) return kRejectIntegrity;
    const unsigned button = b[6];
    const char* name = button == 0x0d ? "On/Off Channel 1" : button == 0x1f ? "On/Off Channel 2" : button == 0x07 ? "Color Sync"
                       : button == 0x0b ? "ON/OFF Control - M" : "Unknown";
    Record r = rec("SRSmith-SRS2CTX");
    r.add("mic", "CRC").add("id", reverse8((uint8_t)~b[5])).add("button_press", fmt("%02x", button)).add("button_press_name", name)
        .add("unknown", fmt("%08x", (unsigned)b[1] << 24 | b[2] << 16 | b[3] << 8 | b[4]));
    return one(sink, r);
}

int colorEffects(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    int n = 0, why = kRejectNotMine;
    unsigned at = 0;
    while (at + 23 <= row.size()) {
        const unsigned head = bitsAt(row, at, 23);
        if (head != (0xccff00u >> 1) && head != (0xccfe00u >> 1)) { at++; continue; }
        // the sync's last zero may have been sliced away
        unsigned pos = at + (row.bit(at + 23) ? 23 : 24);
        at = pos;
        if (pos + 33 > row.size()) { why = kRejectLength; continue; }
        unsigned value = 0, count = 0;
        while (count < 18) {
            if (pos + 2 <= row.size() && bitsAt(row, pos, 2) == 2) { value <<= 1; pos += 2; }
            else if (pos + 4 <= row.size() && bitsAt(row, pos, 4) == 0xc) { value = value << 1 | 1; pos += 4; }
            else break;
            count++;
        }
        if (count != 17 || (value >> 15) || (value & 1)) { why = kRejectContent; continue; }
        const unsigned id = value >> 9, command = (value >> 1) & 0xff;
        const std::string text = command == 0x5a ? "change" : command == 0xaa ? "on" : command == 0x55 ? "off" : fmt("0x%x", command);
        Record r = rec("GE-ColorEffects");
        r.add("id", fmt("0x%x", id)).add("command", text);
        n += one(sink, r);
        at = pos;
    }
    return n ? n : why;
}

int olympia(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t sync[3] = {0xaa, 0x2d, 0xd4};
    const unsigned pos = rows[0].find(sync, 24);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 72 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(pos + 24, 48);
    if ((b[3] >> 4) != 8 || (b[3] & 7) != 6) return kRejectNotMine;
    if ((sumBytes(b.data(), 5) & 0xff) != b[5]) return kRejectIntegrity;
    const unsigned cls = (b[4] >> 4) & 7, type = (b[4] >> 1) & 7, state = b[4] & 1;
    Record r = rec("Olympia-9571");
    const std::string id = fmt("%06x", (unsigned)b[0] << 16 | b[1] << 8 | b[2]);
    if (cls == 0 && (type == 4 || type == 7)) {
        r.add("subtype", type == 4 ? "Contact" : "PIR-Motion").add("id", id)
            .add("state", type == 4 ? (state ? "open" : "closed") : (state ? "motion" : "idle"));
    } else if (cls == 1) {
        const char* cmd = type == 3 ? "Disarm" : type == 4 ? "Arm Home + Siren" : type == 5 ? "Arm Siren Only"
                          : type == 6 ? "Arm Home Only" : type == 7 ? "SOS" : "Unknown";
        r.add("subtype", "Keyfob").add("id", id).add("cmd", cmd).add("cmd_id", type);
    } else {
        return kRejectContent;
    }
    r.add("battery_ok", b[4] >> 7 ? 0 : 1).add("mic", "CHECKSUM");
    return one(sink, r);
}

int jasco(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 80 || rows[0].size() > 87) return kRejectLength;
    static const uint8_t sync[2] = {0xfc, 0x0c};
    const unsigned pos = rows[0].find(sync, 16);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 80 > rows[0].size()) return kRejectLength;
    Row bits;
    rows[0].manchesterDecode(pos + 16, bits, 32);
    if (bits.size() < 32) return kRejectContent;
    const Bytes b = bits.extract(0, 32);
    if (xorBytes(b.data(), 4)) return kRejectIntegrity;
    Record r = rec("Jasco-Security");
    r.add("id", b[0] << 8 | b[1]).add("status", (b[2] & 0xef) == 0xef ? 1 : 0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int wgpb12(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 48) return kRejectLength;
    const Bytes b = rows[0].extract(0, 48);
    if (b[0] != 0xff || (b[1] >> 4) != 3 || b[4] != 0xff) return kRejectNotMine;
    if (crc8(b.data() + 1, 4, 0x31, 0) != b[5]) return kRejectIntegrity;
    Record r = rec("WG-PB12V1");
    r.add("id", b[3] & 0x1f).add("temperature_C", (((b[1] & 15) << 8 | b[2]) - 400) / 10.0).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch21() {
    return {{39, wgpb12}, {98, colorEffects}, {135, philipsAj}, {204, jasco}, {207, proflame}, {211, regencyFan},
            {227, srSmith}, {286, universalFan}, {335, martec}, {386, olympia}};
}

}  // namespace dect2::subghz
