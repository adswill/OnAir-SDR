// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Security sensors: contacts, motion detectors, keyfobs and keypads. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string fmt(const char* f, unsigned v) {
    char buf[48];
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

int honeywell(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 120) return kRejectLength;
    static const uint8_t sync[3] = {0x55, 0x55, 0x56};
    const Row& row = rows[0];
    int why = kRejectNotMine;
    for (unsigned pos = row.find(sync, 24); pos < row.size(); pos = row.find(sync, 24, pos + 1)) {
        Row bits;
        row.manchesterDecode(pos + 24, bits, 96);
        if (bits.size() < 48) { why = kRejectLength; continue; }
        const Bytes b = bits.extract(0, 48);
        const unsigned channel = b[0] >> 4;
        const bool twoGig = channel == 2 || channel == 4 || channel == 9 || channel == 0xa || channel == 0xc;
        const unsigned id = (unsigned)(b[0] & 15) << 16 | b[1] << 8 | b[2];
        const unsigned crc = (unsigned)b[4] << 8 | b[5];
        if (crc16(b.data(), 4, twoGig ? 0x8050 : 0x8005, 0) != crc) { why = kRejectIntegrity; continue; }
        if (!id && !crc) { why = kRejectContent; continue; }
        const unsigned e = b[3];
        Record r = rec("Honeywell-Security");
        r.add("id", id).add("channel", channel).add("event", e).add("state", e & 0x80 ? "open" : "closed")
            .add("contact_open", (e >> 7) & 1).add("reed_open", (e >> 5) & 1).add("alarm", (e >> 4) & 1).add("tamper", (e >> 6) & 1)
            .add("battery_ok", e & 0x08 ? 0 : 1).add("heartbeat", (e >> 2) & 1).add("mic", "CRC");
        return one(sink, r);
    }
    return why;
}

// protocols 23 and 148 differ only in their timings
int dsc(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() < 48 || row.size() > 70) continue;
        if (!bitsAt(row, 0, 4) || !row.bit(12) || !row.bit(21) || !row.bit(30) || !row.bit(39)) { why = kRejectNotMine; continue; }
        const uint8_t d[5] = {(uint8_t)bitsAt(row, 4, 8), (uint8_t)bitsAt(row, 13, 8), (uint8_t)bitsAt(row, 22, 8),
                              (uint8_t)bitsAt(row, 31, 8), (uint8_t)bitsAt(row, 40, 8)};
        if ((d[0] & d[1] & d[2] & d[3]) == 0xff) { why = kRejectContent; continue; }
        if (crc8Reflected(d, 5, 0xf5, 0x3d)) { why = kRejectIntegrity; continue; }
        const unsigned s = d[0], esn = (unsigned)d[1] << 16 | d[2] << 8 | d[3];
        const int t1 = s & 0x01 ? 0 : 1, t2 = s & 0x10 ? 1 : 0;
        Record r = rec("DSC-Security");
        r.add("id", esn).add("closed", s & 0x02 ? 1 : 0).add("event", s & 0x40 ? 0 : 1).add("tamper", t1 | t2)
            .add("battery_ok", s & 0x08 ? 0 : 1).add("xactivity", s & 0x20 ? 1 : 0).add("xtamper1", t1).add("xtamper2", t2)
            .add("exception", !(s & 0x80) || (s & 0x04) ? 1 : 0).add("esn", fmt("%06x", esn)).add("status", s)
            .add("status_hex", fmt("%02x", s)).add("mic", "CRC");
        n += one(sink, r);
    }
    return n ? n : why;
}

int visonic(BitRows& rows, const RecordSink& sink) {
    const int i = exactRow(rows, 37, 2);
    if (i < 0) return kRejectLength;
    const Row& row = rows[(unsigned)i];
    if (!row.bit(0)) return kRejectNotMine;
    const unsigned id = bitsAt(row, 1, 24), flags = bitsAt(row, 25, 8), check = bitsAt(row, 33, 4);
    if (!id && !flags && !check) return kRejectContent;
    unsigned x = 0;
    for (unsigned k = 0; k < 8; k++) x ^= bitsAt(row, 1 + 4 * k, 4);
    if (x != check) return kRejectIntegrity;
    Record r = rec("Visonic-Powercode");
    r.add("id", fmt("%06x", id)).add("tamper", flags >> 7).add("alarm", (flags >> 6) & 1).add("battery_ok", flags & 0x20 ? 0 : 1)
        .add("else", (flags >> 4) & 1).add("restore", (flags >> 3) & 1).add("supervised", (flags >> 2) & 1)
        .add("spidernet", (flags >> 1) & 1).add("repeater", flags & 1).add("mic", "CHECKSUM");
    return one(sink, r);
}

int interlogix(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 57 || rows[0].size() > 64) return kRejectLength;
    static const uint8_t sync[1] = {0x01};
    const Row& row = rows[0];
    const unsigned pos = row.find(sync, 8);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 54 > row.size()) return kRejectLength;
    const Bytes m = row.extract(pos + 8, 46);
    unsigned ones[2] = {0, 0};
    for (unsigned i = 0; i < 42; i++) ones[i & 1] += (unsigned)row.bit(pos + 8 + i);
    if (!(ones[0] & 1) || !(ones[1] & 1)) return kRejectIntegrity;
    const unsigned head = (unsigned)m[0] << 16 | m[1] << 8 | m[2], tail = (unsigned)m[3] << 16 | m[4] << 8 | m[5];
    if (head == 0 || head == 0xffffff || tail == 0 || tail == 0xffffff) return kRejectContent;
    const unsigned r0 = reverse8(m[0]), r1 = reverse8(m[1]), r2 = reverse8(m[2]), type = r2 >> 4;
    const char* name = type == 0xa ? "contact" : type == 0xf ? "keyfob" : type == 0x4 ? "motion" : type == 0x6 ? "heat"
                       : type == 0x9 || type == 0xd ? "glass" : type == 0xe ? "freeze" : type == 0x2 ? "smoke"
                       : type == 0x3 ? "panic" : nullptr;
    if (!name) return kRejectContent;
    const bool fob = type == 0xf;
    const unsigned v = m[3] & 0x0e;
    const bool open[5] = {(m[3] & 0x04) != 0, (m[3] & 0x01) != 0, (m[4] & 0x40) != 0, (m[4] & 0x10) != 0, (m[4] & 0x04) != 0};
    static const unsigned button[5] = {0x04, 0x08, 0x0c, 0x02, 0x0a};
    static const char* const key[5] = {"switch1", "switch2", "switch3", "switch4", "switch5"};
    Record r = rec("Interlogix-Security");
    r.add("subtype", name).add("id", fmt("%06x", r2 << 16 | r1 << 8 | r0)).add("battery_ok", !fob && (m[3] & 0x10) ? 0 : 1);
    for (unsigned i = 0; i < 5; i++) r.add(key[i], (fob ? v != button[i] : open[i]) ? "OPEN" : "CLOSED");
    r.add("raw_message", fmt("%06x", tail));
    return one(sink, r);
}

int kerui(BitRows& rows, const RecordSink& sink) {
    const int i = exactRow(rows, 25, 9);
    if (i < 0) return kRejectLength;
    const Row& row = rows[(unsigned)i];
    if (!bitsAt(row, 0, 24)) return kRejectContent;
    const unsigned id = ~bitsAt(row, 0, 20) & 0xfffff, cmd = ~bitsAt(row, 20, 4) & 15;
    const char *state, *extra;
    int value = 1;
    switch (cmd) {
        case 0xa: state = "motion"; extra = "motion"; break;
        case 0xe: state = "open"; extra = "opened"; break;
        case 0x7: state = "close"; extra = "opened"; value = 0; break;
        case 0xb: state = "tamper"; extra = "tamper"; break;
        case 0x5: state = "water"; extra = "water"; break;
        case 0xf: state = "battery"; extra = "battery_ok"; value = 0; break;
        default: return kRejectContent;
    }
    Record r = rec("Kerui-Security");
    r.add("id", id).add("cmd", cmd).add(extra, value).add("state", state);
    return one(sink, r);
}

int simplisafe(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 90);
    if (i < 0) return kRejectLength;
    Row row = rows[(unsigned)i];
    if (bitsAt(row, 0, 16) != 0xcc5f) return kRejectNotMine;
    row.invert();
    uint8_t b[12];
    for (unsigned k = 0; k < 12; k++) b[k] = row.byteAt(8 * k);
    std::string id;
    for (unsigned k = 3; k < 8; k++) {
        const uint8_t c = reverse8(b[k]);
        id += c >= 32 && c <= 126 ? (char)c : '?';
    }
    if (b[2] == 0x88) {
        if (row.size() != 92) return kRejectLength;
        const unsigned seq = reverse8(b[8]), state = reverse8(b[9]);
        if (((seq + state) & 0xff) != reverse8(b[10])) return kRejectIntegrity;
        Record r = rec("SimpliSafe-Sensor");
        r.add("id", id).add("seq", seq).add("state", state)
            .add("extradata", state == 1 ? "Contact Open" : state == 2 ? "Contact Closed" : state == 3 ? "Alarm Off" : "");
        return one(sink, r);
    }
    std::string text;
    if (b[2] == 0x66) {
        const unsigned lo = reverse8(b[10]), hi = reverse8(b[11]);
        text = fmt("Disarm Pin: %04x", (lo & 15) << 12 | (lo >> 4) << 8 | (hi & 15) << 4 | hi >> 4);
    } else if (b[2] == 0x44) {
        text = b[10] == 0x6a ? "Arm System - Away" : b[10] == 0xca ? "Arm System - Home" : b[10] == 0x3a ? "Arm System - Canceled"
               : b[10] == 0x2a ? "Keypad Panic Button" : b[10] == 0x86 ? "Keypad Menu Button" : fmt("Unknown Keypad: %02x", b[10]);
    } else {
        return kRejectContent;
    }
    Record r = rec("SimpliSafe-Keypad");
    r.add("id", id).add("seq", b[9]).add("extradata", text);
    return one(sink, r);
}

int simplisafeGen3(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    static const uint8_t sync[4] = {0x93, 0x0b, 0x51, 0xde};
    const Row& row = rows[0];
    const unsigned pos = row.find(sync, 32);
    if (pos >= row.size()) return kRejectNotMine;
    const unsigned at = pos + 32;
    if (at + 192 > row.size()) return kRejectLength;
    const unsigned len = row.byteAt(at);
    if (len != 0x15 && len != 0x16 && len != 0x18) return kRejectContent;
    if (at + 8 * (len + 3) > row.size()) return kRejectLength;
    const Bytes b = row.extract(at, 8 * (len + 3));
    if (crc16(b.data(), len + 3, 0x8005, 0xffff)) return kRejectIntegrity;
    std::string encr;
    for (unsigned k = 13; k <= len; k++) encr += fmt("%02x", b[k]);
    Record r = rec("SimpliSafe-Gen3");
    r.add("id", (unsigned)b[2] << 24 | b[3] << 16 | b[4] << 8 | b[5]).add("msg_type", b[1])
        .add("ctr", (unsigned)b[8] << 16 | b[7] << 8 | b[6])
        .add("cmac", (unsigned)b[9] << 24 | b[10] << 16 | b[11] << 8 | b[12]).add("encr", encr).add("mic", "CRC");
    return one(sink, r);
}

int x10Security(BitRows& rows, const RecordSink& sink) {
    // The sync gap comes before any bit, so a received message is a single row; the form with a sync row ahead of it is taken too.
    if (rows.empty() || rows.size() > 2) return kRejectLength;
    const Row& msg = rows[rows.size() - 1];
    if (msg.size() < 41) return kRejectLength;
    const Bytes b = msg.extract(0, 40);
    if (b[1] != (b[0] ^ 0x0f) || b[3] != (b[2] ^ 0xff)) return kRejectNotMine;
    if (parityBytes(b.data(), 5) ^ msg.bit(40)) return kRejectIntegrity;
    const unsigned code = b[2], key = code & 0xfe;
    static const struct { unsigned code; const char* name; } names[] = {
        {0x06, "KEY-FOB ARM"}, {0x0c, "MOTION TRIPPED"}, {0x4c, "MOTION TRIPPED"}, {0x8c, "MOTION READY"}, {0xcc, "MOTION READY"},
        {0x26, "KR18 PANIC"}, {0x42, "KEY-FOB LIGHTS A ON"}, {0xc2, "KEY-FOB LIGHTS A OFF"}, {0x46, "KEY-FOB LIGHTS B ON"},
        {0xc6, "KEY-FOB LIGHTS B OFF"}, {0x82, "SH624 SEC-REMOTE DISARM"}, {0x86, "KEY-FOB DISARM"}, {0x88, "KR15 PANIC"},
        {0x98, "KR15 PANIC-3SECOND"}};
    const bool door = (key & 0x3b) == 0;      // 00 04 40 44 80 84 c0 c4
    const bool motion = (key & 0x3f) == 0x0c;
    const char* name = door ? (key & 0x80 ? "DOOR/WINDOW CLOSED" : "DOOR/WINDOW OPEN") : "UNKNOWN";
    for (const auto& n : names) if (n.code == key) name = n.name;
    Record r = rec("X10-Security");
    r.add("id", fmt("%04x", (unsigned)b[0] << 8 | b[4])).add("code", fmt("%02x", code)).add("event", name)
        .addIf(door && !(code & 0x04), "delay", 1).addIf(code & 0x01, "battery_ok", 0)
        .addIf((door || motion) && (code & 0x40), "tamper", 1).add("mic", "CRC");
    return one(sink, r);
}

int yaleHsa(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 6) return kRejectLength;
    int why = kRejectNotMine;
    unsigned i = 0;
    while (i + 6 <= rows.size()) {
        uint8_t d[6];
        bool ok = true;
        for (unsigned k = 0; ok && k < 6; k++) {
            const Row& row = rows[i + k];
            ok = row.size() == 13 && bitsAt(row, 0, 4) == 0x5 && row.bit(4) == (k == 5 ? 1 : 0);
            d[k] = (uint8_t)bitsAt(row, 5, 8);
        }
        if (ok && !(sumBytes(d, 6) & 0xff)) {
            Record r = rec("Yale-HSA");
            r.add("id", (unsigned)d[0] << 8 | d[1]).add("stype", d[2]).add("state", d[3])
                .add("event", d[4]).add("mic", "CHECKSUM");
            return one(sink, r);
        }
        if (ok) why = kRejectIntegrity;
        // on to the row after the next end flag
        while (i < rows.size() && !rows[i].bit(4)) i++;
        i++;
    }
    return why;
}

}  // namespace

std::vector<DecoderEntry> batch22() {
    return {{23, dsc}, {68, kerui}, {70, honeywell}, {99, x10Security}, {100, interlogix}, {102, simplisafe},
            {148, dsc}, {151, visonic}, {209, simplisafeGen3}, {210, yaleHsa}};
}

}  // namespace dect2::subghz
