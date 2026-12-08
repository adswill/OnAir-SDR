// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Remote controls, switches and doorbells. Bits are numbered from the first bit of a row, multi-bit values MSB first unless stated.
#include "../decoders.h"
#include <cstdio>

namespace dect2::subghz {
namespace {

uint32_t bitsAt(const Row& r, unsigned pos, unsigned count) {
    uint32_t v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (uint32_t)r.bit(pos + i);
    return v;
}

// least significant bit first
uint32_t lsbAt(const Row& r, unsigned pos, unsigned count) {
    uint32_t v = 0;
    for (unsigned i = 0; i < count; i++) v |= (uint32_t)r.bit(pos + i) << i;
    return v;
}

std::string format(const char* fmt, unsigned v) {
    char text[16];
    std::snprintf(text, sizeof text, fmt, v);
    return text;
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

// a row of exactly `bits` bits that occurs `repeats` times, -1 when there is none
int repeatedRow(const BitRows& rows, unsigned repeats, unsigned bits) {
    for (unsigned i = 0; i < rows.size(); i++)
        if (rows[i].size() == bits && rows.countEqual(i) >= repeats) return (int)i;
    return -1;
}

// ---------------------------------------------------------------- switches and remotes

int blyss(BitRows& rows, const RecordSink& sink) {
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 33 || !rows[i].bit(32)) continue;
        const uint32_t code = bitsAt(rows[i], 0, 32);
        if (code != 0xce8e2a6cu && code != 0xe7377a2cu) continue;
        Record r = rec("Blyss-DC5ukwh");
        r.add("id", format("%08x", code));
        return one(sink, r);
    }
    return kRejectNotMine;
}

int lightwaveRf(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 71) return kRejectLength;
    Row line;
    for (unsigned i = 0; i < 71; i++) {
        const int bit = !rows[0].bit(i);
        if (!bit) line.push(1);
        line.push(bit);
    }
    if (line.size() != 91 || !line.bit(0)) return kRejectContent;
    static const uint8_t symbols[16] = {0xf6, 0xee, 0xed, 0xeb, 0xde, 0xdd, 0xdb, 0xbe, 0xbd, 0xbb, 0xb7, 0x7e, 0x7d, 0x7b, 0x77, 0x6f};
    unsigned n[10];
    for (unsigned i = 0; i < 10; i++) {
        if (!line.bit(1 + 9 * i)) return kRejectContent;
        const uint8_t byte = line.byteAt(2 + 9 * i);
        unsigned v = 0;
        while (v < 16 && symbols[v] != byte) v++;
        if (v == 16) return kRejectContent;
        n[i] = v;
    }
    unsigned id = 0;
    for (unsigned i = 4; i < 10; i++) id = id << 4 | n[i];
    Record r = rec("Lightwave-RF");
    r.add("id", format("%06x", id)).add("subunit", n[2]).add("command", n[3]).add("parameter", n[0] << 4 | n[1]);
    return one(sink, r);
}

std::string base4(unsigned v, int digits) {
    std::string s;
    while (digits--) s += (char)('1' + ((v >> (2 * digits)) & 3));
    return s;
}

int fs20(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    Row row = rows[0];
    row.invert();
    static const uint8_t preamble[2] = {0x00, 0x10};   // eleven zeros and a one
    for (unsigned at = row.find(preamble, 12); at < row.size(); at = row.find(preamble, 12, at + 1)) {
        unsigned pos = at + 12;
        const auto group = [&](unsigned& out) {
            if (pos + 9 > row.size()) return false;
            out = bitsAt(row, pos, 8);
            unsigned p = out;
            p ^= p >> 4;
            p ^= p >> 2;
            p ^= p >> 1;
            const bool ok = (p & 1) == (unsigned)row.bit(pos + 8);
            pos += 9;
            return ok;
        };
        unsigned hc1 = 0, hc2 = 0, address = 0, command = 0, ext = 0, check = 0;
        if (!group(hc1) || !group(hc2) || !group(address) || !group(command)) continue;
        if ((command & 0x20) && !group(ext)) continue;
        if (!group(check)) continue;

        const unsigned t = (check - hc1 - hc2 - address - command - ext) & 0xff;
        const bool isFs20 = t >= 6 && t <= 8, isFht = t >= 12 && t <= 14;
        if (!isFs20 && !isFht) return kRejectIntegrity;
        const unsigned house = hc1 << 8 | hc2;
        if (isFht && !(command & 0x0f) && !(command & 0x20)) return kRejectContent;
        if (isFs20 && (command & 0x1f) >= 0x1c) return kRejectContent;
        if (!house && !address) return kRejectContent;

        static const char* const fsFlags[8] = {"(none)", "Extended", "BiDir", "Extended | BiDir", "Response", "Response | Extended",
                                               "Response | BiDir", "Response | Extended | BiDir"};
        static const char* const fhtFlags[8] = {"(none)", "Extended", "BS?", "Extended | BS?", "Repeat", "Repeat | Extended",
                                                "Repeat | BS?", "Repeat | Extended | BS?"};
        static const char* const fsCommands[28] = {
            "off", "on, 6.25%", "on, 12.5%", "on, 18.75%", "on, 25%", "on, 31.25%", "on, 37.5%", "on, 43.75%", "on, 50%", "on, 56.25%",
            "on, 62.5%", "on, 68.75%", "on, 75%", "on, 81.25%", "on, 87.5%", "on, 93.75%", "on, 100%", "on, last value", "toggle on/off",
            "dim up", "dim down", "dim up/down", "set timer", "status request", "off, timer", "on, timer", "last value, timer",
            "reset to default"};
        static const char* const fhtCommands[16] = {"end-of-sync", "valve open", "valve close", "? (0x3)", "? (0x4)", "? (0x5)",
                                                    "valve open <ext>%", "? (0x7)", "offset adjust", "? (0x9)", "valve de-scale",
                                                    "? (0x11)", "sync countdown", "? (0x13)", "beep", "pairing?"};
        Record r = rec(isFs20 ? "FS20" : "FHT");
        r.add("housecode", base4(house, 8)).add("address", base4(address, 4))
            .add("command", isFs20 ? fsCommands[command & 0x1f] : fhtCommands[command & 0x0f])
            .add("flags", isFs20 ? fsFlags[command >> 5] : fhtFlags[command >> 5]).add("ext", format("%x", ext)).add("mic", "PARITY");
        return one(sink, r);
    }
    return kRejectNotMine;
}

// ---------------------------------------------------------------- Insteon

constexpr unsigned kInsteonMinBits = 282;

int insteonPacket(const Row& row, unsigned at, const RecordSink& sink) {
    std::vector<uint8_t> b;
    unsigned start = at + 7, last = 32, limit = 13;
    while (b.size() < limit && start + 26 <= row.size()) {
        Row d;
        row.manchesterDecode(start, d, 13);
        if (d.size() != 13) break;
        const unsigned index = lsbAt(d, 0, 5);
        if (b.empty() ? (index != 31 || bitsAt(row, start + 26, 2) != 3) : index >= last) return kRejectContent;
        last = index;
        b.push_back((uint8_t)lsbAt(d, 5, 8));
        if (b.size() == 1 && (b[0] & 0x10)) limit = 32;
        start += 28;
    }
    if (b.empty()) return kRejectContent;
    const bool extended = (b[0] & 0x10) != 0;
    const unsigned crcAt = extended ? 22 : 9;
    if (b.size() <= crcAt) return kRejectLength;
    unsigned crc = 0;
    if (extended) {
        for (unsigned i = 7; i < crcAt; i++) crc += b[i];
        crc = (0u - crc) & 0xff;
    } else {
        for (unsigned i = 0; i < crcAt; i++) {
            crc ^= b[i];
            crc = (crc ^ (((crc ^ (crc << 1)) & 0x0f) << 4)) & 0xff;
        }
    }
    if (crc != b[crcAt]) return kRejectIntegrity;

    static const char* const types[8] = {"Direct Message", "ACK of Direct Message", "Group Cleanup Direct Message",
                                         "ACK of Group Cleanup Direct Message", "Broadcast Message", "NAK of Direct Message",
                                         "Group Broadcast Message", "NAK of Group Cleanup Direct Message"};
    const std::string to = format("%06X", (unsigned)(b[3] << 16 | b[2] << 8 | b[1]));
    const std::string from = format("%06X", (unsigned)(b[6] << 16 | b[5] << 8 | b[4]));
    std::string formatted = format("%02X", b[0]) + " : " + to + " : " + from + " : ", payload;
    Value data = Value::array();
    for (unsigned i = 7; i < crcAt; i++) {
        formatted += format("%02X", b[i]) + " ";
        data.push((int)b[i]);
    }
    formatted += " " + format("%02X", b[crcAt]);
    for (const uint8_t v : b) payload += format("%02X", v);
    Record r = rec("Insteon");
    r.add("from_id", from).add("to_id", to).add("msg_type", b[0] >> 5).add("msg_str", types[b[0] >> 5]).add("extended", extended ? 1 : 0)
        .add("hopsmax", b[0] & 3).add("hopsleft", (b[0] >> 2) & 3).add("formatted", formatted).add("payload", payload).add("cmd_dat", data)
        .add("mic", "CRC");
    return one(sink, r);
}

int insteon(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[2] = {0xce, 0xaa};
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        Row row = rows[i];
        row.invert();
        unsigned from = 0;
        while (from + kInsteonMinBits <= row.size()) {
            const unsigned at = row.find(sync, 16, from);
            if (at + kInsteonMinBits > row.size()) break;
            const int got = insteonPacket(row, at, sink);
            if (got > 0) {
                n += got;
                from = at + kInsteonMinBits;
            } else {
                why = got;
                from = at + 16;
            }
        }
    }
    return n ? n : why;
}

// ---------------------------------------------------------------- Funkbus

int funkbus(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        if (row.size() < 48) continue;
        if (lsbAt(row, 0, 4) != 4 || lsbAt(row, 4, 4) != 3) { why = kRejectNotMine; continue; }
        unsigned parity = 0, x = 0;
        for (unsigned k = 0; k < 43; k++) {
            parity ^= (unsigned)row.bit(k);
            x ^= (unsigned)row.bit(k) << (7 - (k & 7));
        }
        const unsigned nib = (x >> 4) ^ (x & 15);
        const unsigned check = (nib & 8 ? 0xc : 0) ^ (nib & 4 ? 0x2 : 0) ^ (nib & 2 ? 0x8 : 0) ^ (nib & 1 ? 0x3 : 0);
        if (parity != (unsigned)row.bit(43) || check != bitsAt(row, 44, 4)) { why = kRejectIntegrity; continue; }
        Record r = rec("Funkbus-Remote");
        r.add("id", lsbAt(row, 8, 20)).add("battery_ok", row.bit(30) ? 0 : 1).add("command", lsbAt(row, 33, 3)).add("group", lsbAt(row, 36, 2))
            .add("action", lsbAt(row, 39, 2)).add("repeat", row.bit(41)).add("longpress", row.bit(42)).add("mic", "CHECKSUM");
        n += one(sink, r);
    }
    return n ? n : why;
}

// ---------------------------------------------------------------- doorbells

int quhwa(BitRows& rows, const RecordSink& sink) {
    const int i = repeatedRow(rows, 5, 18);
    if (i < 0) return kRejectLength;
    const uint32_t raw = bitsAt(rows[i], 0, 18);
    if (!raw) return kRejectContent;
    const uint32_t v = ~raw & 0x3ffff;
    if ((v & 15) != 15) return kRejectContent;
    Record r = rec("Quhwa-Doorbell");
    r.add("id", v >> 2);
    return one(sink, r);
}

int elroDb286a(BitRows& rows, const RecordSink& sink) {
    const int i = repeatedRow(rows, 5, 33);
    if (i < 0) return kRejectLength;
    Record r = rec("Elro-DB286A");
    r.add("id", format("%08x", bitsAt(rows[i], 0, 32)));
    return one(sink, r);
}

int activLink(BitRows& rows, const RecordSink& sink) {
    const int i = repeatedRow(rows, 4, 48);
    if (i < 0) return kRejectLength;
    Row row = rows[i];
    row.invert();
    uint8_t b[6];
    row.extract(0, 48, b);
    unsigned ones = 0;
    for (unsigned k = 0; k < 48; k++) ones += (unsigned)row.bit(k);
    if (ones & 1) return kRejectIntegrity;
    if ((!b[0] && !b[2] && !b[4] && !b[5]) || (b[0] == 0xff && b[2] == 0xff && b[4] == 0xff && b[5] == 0xff)) return kRejectContent;
    const unsigned type = bitsAt(row, 25, 3);
    const char* subtype = type == 1 ? "PIR-Motion" : type == 2 ? "Doorbell" : type == 5 ? "Contact" : "Unknown";
    static const char* const alerts[4] = {"Normal", "High", "High", "Full"};
    const int closed = b[5] >> 6 & 1, opened = b[5] >> 5 & 1, knock = b[5] >> 4 & 1;
    Record r = rec("Honeywell-ActivLink");
    r.add("subtype", subtype).add("id", format("%x", bitsAt(row, 0, 20))).add("battery_ok", b[5] & 2 ? 0 : 1).add("alert", alerts[b[4] & 3])
        .add("secret_knock", type == 5 ? 0 : knock).add("open", opened == closed ? -1 : opened).add("tampered", type == 5 ? knock : 0)
        .add("relay", b[5] >> 3 & 1).add("mic", "PARITY");
    return one(sink, r);
}

int ht680(BitRows& rows, const RecordSink& sink) {
    int why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        const Row& row = rows[i];
        if (row.size() != 41) continue;
        if (bitsAt(row, 0, 5) != 0x15) { why = kRejectNotMine; continue; }
        const auto data = [&](unsigned pos, unsigned count) { return bitsAt(row, 5 + pos, count); };
        if (data(8, 4) != 10 || data(20, 2) != 2 || data(26, 2) != 2 || data(32, 4) != 10) { why = kRejectContent; continue; }
        const auto button = [&](unsigned pos) { return data(pos, 2) == 3 ? "PRESSED" : ""; };
        std::string tri;
        for (unsigned k = 0; k < 18; k++) tri += "0XZ1"[data(2 * k, 2)];
        Record r = rec("HT680-Remote");
        r.add("id", format("0x%06X", data(0, 20))).add("button1", button(30)).add("button2", button(28)).add("button3", button(24))
            .add("button4", button(22)).add("tristate", tri);
        return one(sink, r);
    }
    return why;
}

int tr502msv(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 21) return kRejectLength;
    const Row& row = rows[0];
    if (!row.bit(0) || row.bit(18)) return kRejectNotMine;
    const unsigned socket = bitsAt(row, 13, 3);
    const int s2 = row.bit(13), s1 = row.bit(14), s0 = row.bit(15), on = row.bit(16), type = row.bit(17);
    if (row.bit(19) != (type ^ s2 ^ s0) || row.bit(20) != (on ^ s1)) return kRejectIntegrity;
    const char* name = socket == 0 ? "1" : socket == 4 ? "2" : socket == 2 ? "3" : socket == 6 ? "4" : socket == 7 ? "ALL" : nullptr;
    if (!name) return kRejectContent;
    static const char* const commands[4] = {"OFF", "BRIGHT", "ON", "DIM"};
    Record r = rec("TR-502MSV");
    r.add("id", bitsAt(row, 1, 12)).add("socket_id", name).add("command", commands[on << 1 | type]).add("mic", "CHECKSUM");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch18() {
    return {{46, ht680}, {49, quhwa}, {58, blyss}, {61, lightwaveRf}, {62, elroDb286a}, {115, activLink}, {116, activLink}, {122, fs20},
            {159, insteon}, {202, funkbus}, {332, tr502msv}};
}

}  // namespace dect2::subghz
