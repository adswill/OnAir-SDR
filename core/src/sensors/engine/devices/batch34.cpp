// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ANT, car remotes, thermometers, beacons and generic radio framings. Bit 0 is the first bit of a row.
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

std::string hexText(const uint8_t* d, size_t n, const char* sep = "") {
    std::string s;
    for (size_t i = 0; i < n; i++) {
        if (i) s += sep;
        s += fmt("%02x", d[i]);
    }
    return s;
}

int ant(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 120 || rows[0].size() > 200) return kRejectLength;
    static const uint8_t sync[1] = {0xaa};
    const unsigned pos = rows[0].find(sync, 8);
    if (pos >= rows[0].size()) return kRejectNotMine;
    int why = kRejectLength;
    for (unsigned at = pos + 8; at <= pos + 9 && at + 136 <= rows[0].size(); at++) {
        const Bytes b = rows[0].extract(at, 136);
        if (crc16(b.data(), 17, 0x1021, 0xffff)) { why = kRejectIntegrity; continue; }
        const unsigned key = b[0] | b[1] << 8;
        Record r = rec("Garmin-ANT");
        r.add("network", key == 0xc5a6 ? "ANT+" : "ANT").add("channel", key).add("id", b[2] | b[3] << 8).add("device_type", (int)b[4])
            .add("tx_type", (int)b[5]).add("payload", hexText(b.data() + 7, 8, " ")).add("mic", "CRC");
        return one(sink, r);
    }
    return why;
}

int audiovox(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 25) return kRejectLength;
    const unsigned raw = bitsAt(rows[0], 16, 8);
    if ((raw & 0xaa) || raw == 0x55) return kRejectNotMine;
    const unsigned id = ~bitsAt(rows[0], 0, 16) & 0xffff, keys = ~raw & 0xff;
    if (id == 0 || id == 0xffff) return kRejectContent;
    static const struct { unsigned mask; const char* name; } buttons[4] = {{0x01, "Lock"}, {0x04, "Unlock"}, {0x10, "Option"}, {0x40, "Trunk"}};
    std::string text;
    for (const auto& k : buttons)
        if (keys & k.mask) {
            if (!text.empty()) text += "; ";
            text += k.name;
        }
    if (text.empty()) return kRejectContent;
    Record r = rec("Audiovox-PROOE3B");
    r.add("id", fmt("%04X", id)).add("button_str", text);
    return one(sink, r);
}

int baldr(BitRows& rows, const RecordSink& sink) {
    const int i = exactRow(rows, 179, 4);
    if (i < 0) return kRejectLength;
    Row bits;
    rows[(unsigned)i].manchesterDecode(0, bits, 176);
    if (bits.size() < 88) return kRejectContent;
    bits.invert();
    Bytes b = bits.extract(0, 88);
    reverseBuffer(b.data(), b.size());
    if (b[0] != 0xa5) return kRejectNotMine;
    if ((sumBytes(b.data() + 1, 9) & 0xff) != b[10]) return kRejectIntegrity;
    Record r = rec("Baldr-HCS528ARF");
    r.add("id", (unsigned)b[1] | (unsigned)b[2] << 8 | (unsigned)b[3] << 16 | (unsigned)b[4] << 24)
        .add("battery_ok", b[5] & 2 ? 0 : 1).add("temperature_F", ((b[8] & 15) << 8 | b[7]) * 0.1).add("mic", "CHECKSUM");
    return one(sink, r);
}

int ced7000(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 120);
    if (i < 0) return kRejectLength;
    Row row = rows[(unsigned)i];
    static const uint8_t sync[3] = {0xaa, 0x4d, 0x5e};
    const unsigned pos = row.find(sync, 24);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 24 >= row.size()) return kRejectLength;
    row.invert();
    Row bits;
    const unsigned stop = row.manchesterDecode(pos + 24, bits, 169);
    // decoding must end on an invalid pair whose end is raw position 202
    if (stop + 2 != 202 || stop + 1 >= row.size() || bits.size() < 64) return kRejectContent;
    Bytes b = bits.extract(0, 64);
    reverseNibbleBuffer(b.data(), b.size());
    auto hi = [&](unsigned n) { return b[n] >> 4; };
    auto lo = [&](unsigned n) { return b[n] & 15; };
    Record r = rec("CED7000");
    r.add("id", lo(1) * 1000 + hi(1) * 100 + lo(0) * 10 + hi(0)).add("count", lo(2) * 10 + hi(2))
        .add("final", hi(5) * 100 + lo(4) * 10 + hi(4) + lo(3) * 0.1 + hi(3) * 0.01)
        .add("split", lo(7) * 100 + hi(7) * 10 + lo(6) + hi(6) * 0.1 + lo(5) * 0.01);
    return one(sink, r);
}

int enocean(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    Row row = rows[0];
    row.invert();
    static const uint8_t sync[2] = {0x55, 0x20};
    unsigned pos = row.find(sync, 11);
    if (pos >= row.size()) return kRejectNotMine;
    pos += 11;
    Bytes b;
    while (pos + 12 <= row.size()) {
        const unsigned g = bitsAt(row, pos, 12);
        auto p = [&](unsigned n) { return (g >> (11 - n)) & 1; };
        if (p(3) == p(2) || p(7) == p(6)) return kRejectContent;
        b.push_back((uint8_t)((g >> 9) << 5 | ((g >> 5) & 7) << 2 | ((g >> 2) & 3)));
        pos += 12;
        if ((g & 3) != 1) break;
    }
    if (b.size() < 2) return kRejectLength;
    if (crc8(b.data(), b.size() - 1, 0x07, 0) != b.back()) return kRejectIntegrity;
    Record r = rec("EnOcean-ERP1");
    r.add("telegram", hexText(b.data(), b.size())).add("mic", "CRC");
    return one(sink, r);
}

int scoreboard(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[4] = {0xaa, 0xaa, 0xaa, 0xaa};
    int why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() < 700) continue;
        const unsigned pos = row.find(sync, 32);
        if (pos >= row.size()) { why = kRejectNotMine; continue; }
        why = kRejectContent;
        for (unsigned at = pos + 38; at + 72 <= row.size(); at += 72) {
            if (bitsAt(row, at, 3) != 7) continue;
            Row bits;
            row.manchesterDecode(at + 3, bits, 32);
            if (bits.size() < 32) continue;
            unsigned n[8];
            for (unsigned i = 0; i < 8; i++) n[i] = bitsAt(bits, 4 * i, 4);
            if (n[0] != 3 || n[2] != 2 || n[4] != 1 || n[6] != 0) continue;
            auto digit = [](unsigned d) { return d == 15 ? 0u : d; };
            Record r = rec("FSL-Scoreboard");
            r.add("id", n[1]).add("value", digit(n[3]) * 100 + digit(n[5]) * 10 + digit(n[7]));
            return one(sink, r);
        }
    }
    return why;
}

int ibis(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 232 || rows[0].size() > 250) return kRejectLength;
    static const uint8_t sync[1] = {0xab};
    const unsigned pos = rows[0].find(sync, 8);
    if (pos > 26 || pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 232 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(pos + 8, 224);
    if (crc16(b.data(), 26, 0x8005, 0) != (b[26] << 8 | b[27])) return kRejectIntegrity;
    if (!sumBytes(b.data(), 28)) return kRejectContent;
    Record r = rec("IBIS-Beacon");
    r.add("id", (b[5] & 15) << 12 | b[6] << 4 | b[7] >> 4)
        .add("counter", (unsigned)b[20] << 24 | (unsigned)b[21] << 16 | (unsigned)b[22] << 8 | b[23])
        .add("code", hexText(b.data(), 28)).add("mic", "CRC");
    return one(sink, r);
}

int opelMokka(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() != 268) continue;
        bool quiet = true;
        for (unsigned i = 0; quiet && i < 88; i++) quiet = !row.bit(i);
        if (!quiet) { why = kRejectNotMine; continue; }
        const unsigned id = bitsAt(row, 90, 11);
        if (!id || bitsAt(row, 187, 11) != id) { why = kRejectContent; continue; }
        const Bytes code = row.extract(107, 64);
        Record r = rec("Opel-Mokka");
        r.add("id", id).add("event", bitsAt(row, 101, 5)).add("code", hexText(code.data(), code.size()));
        n += one(sink, r);
    }
    return n ? n : why;
}

// RadioHead ASK framing: the whole frame (length byte to CRC), or a reject code
int radioHeadFrame(const BitRows& rows, Bytes& out) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t sync[5] = {0x55, 0x55, 0x55, 0x51, 0xcd};
    unsigned pos = row.find(sync, 40);
    if (pos >= row.size()) return kRejectNotMine;
    pos += 40;
    static const uint8_t symbols[16] = {0x0d, 0x0e, 0x13, 0x15, 0x16, 0x19, 0x1a, 0x1c, 0x23, 0x25, 0x26, 0x29, 0x2a, 0x2c, 0x32, 0x34};
    unsigned total = 1;
    for (unsigned i = 0; i < total; i++, pos += 12) {
        if (pos + 12 > row.size()) return kRejectLength;
        unsigned v = 0;
        for (unsigned h = 0; h < 2; h++) {
            const unsigned s = reverse8((uint8_t)bitsAt(row, pos + 6 * h, 6)) >> 2;
            unsigned n = 0;
            while (n < 16 && symbols[n] != s) n++;
            if (n == 16) return kRejectContent;
            v = v << 4 | n;
        }
        out.push_back((uint8_t)v);
        if (i == 0) {
            total = v;
            if (total < 2 || total > 60) return kRejectLength;
        }
    }
    const uint16_t crc = (uint16_t)~crc16Lsb(out.data(), total - 2, 0x8408, 0xffff);
    if (crc != (out[total - 2] | out[total - 1] << 8)) return kRejectIntegrity;
    return 0;
}

int radioHead(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    if (const int why = radioHeadFrame(rows, b)) return why;
    if (b.size() <= 7) return kRejectLength;
    Value payload = Value::array();
    for (size_t i = 5; i + 2 < b.size(); i++) payload.push((int)b[i]);
    Record r = rec("RadioHead-ASK");
    r.add("len", (int)b.size() - 7).add("to", (int)b[1]).add("from", (int)b[2]).add("id", (int)b[3]).add("flags", (int)b[4])
        .add("payload", payload).add("mic", "CRC");
    return one(sink, r);
}

int sensibleLiving(BitRows& rows, const RecordSink& sink) {
    Bytes b;
    if (const int why = radioHeadFrame(rows, b)) return why;
    if (b.size() < 13) return kRejectLength;
    Record r = rec("SensibleLiving-Moisture");
    r.add("house_id", (int)b[1]).add("module_id", b[2] << 8 | b[3]).add("sensor_type", (int)b[4]).add("sensor_count", (int)b[5])
        .add("alarms", (int)b[6]).add("sensor_value", b[7] << 8 | b[8]).add("battery_mV", (b[9] << 8 | b[10]) * 10).add("mic", "CRC");
    return one(sink, r);
}

int moteino(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t sync[1] = {0x2d};
    const unsigned pos = row.find(sync, 8);
    if (pos < 24 || pos > 28 || pos >= row.size()) return kRejectNotMine;
    const unsigned at = pos + 16, len = row.byteAt(at);
    if (len < 3 || len > 65 || at + (len + 3) * 8 > row.size()) return kRejectLength;
    const Bytes b = row.extract(at, (len + 3) * 8);
    if ((uint16_t)~crc16(b.data(), len + 1, 0x1021, 0x1d0f) != (b[len + 1] << 8 | b[len + 2])) return kRejectIntegrity;
    if (b[2] != 2) return kRejectNotMine;
    std::string msg;
    for (unsigned i = 4; i <= len && b[i] && msg.size() < 30; i++) msg += (char)b[i];
    Record r = rec("Moteino-RFM69");
    r.add("id", std::to_string(b[1])).add("gateway_id", std::to_string(b[2])).add("msg", msg).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch34() {
    return {{67, radioHead}, {80, ibis}, {103, sensibleLiving}, {198, enocean}, {216, ant}, {233, ced7000}, {305, audiovox},
            {318, moteino}, {333, opelMokka}, {345, scoreboard}, {360, baldr}};
}

}  // namespace dect2::subghz
