// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Security, smoke and soil sensors. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>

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

std::string hexBytes(const uint8_t* d, size_t n) {
    std::string s;
    for (size_t i = 0; i < n; i++) s += fmt("%02x", d[i]);
    return s;
}

uint32_t be32(const uint8_t* d) { return (uint32_t)d[0] << 24 | (uint32_t)d[1] << 16 | (uint32_t)d[2] << 8 | d[3]; }

unsigned grayToBinary(unsigned x) {
    for (unsigned s = x >> 1; s; s >>= 1) x ^= s;
    return x;
}

std::mutex seedLock;
std::map<std::string, uint16_t> vivintSeeds;

// Rabbit (RFC 4503) state, without an IV
struct Rabbit {
    uint32_t x[8] = {}, c[8] = {}, carry = 0;

    void next() {
        static const uint32_t a[3] = {0x4d34d34d, 0xd34d34d3, 0x34d34d34};
        uint32_t g[8];
        for (int j = 0; j < 8; j++) {
            const uint64_t t = (uint64_t)c[j] + a[j % 3] + carry;
            carry = (uint32_t)(t >> 32);
            c[j] = (uint32_t)t;
            const uint64_t u = (uint32_t)(x[j] + c[j]);
            const uint64_t q = u * u;
            g[j] = (uint32_t)q ^ (uint32_t)(q >> 32);
        }
        const auto rot = [](uint32_t v, int s) { return v << s | v >> (32 - s); };
        for (int j = 0; j < 8; j += 2) {
            x[j] = g[j] + rot(g[(j + 7) % 8], 16) + rot(g[(j + 6) % 8], 16);
            x[j + 1] = g[j + 1] + rot(g[j], 8) + g[(j + 7) % 8];
        }
    }

    void setKey(const uint16_t k[8]) {
        const auto join = [&](int hi, int lo) { return (uint32_t)k[hi % 8] << 16 | k[lo % 8]; };
        carry = 0;
        for (int j = 0; j < 8; j++) {
            x[j] = j & 1 ? join(j + 5, j + 4) : join(j + 1, j);
            c[j] = j & 1 ? join(j, j + 1) : join(j + 4, j + 5);
        }
        for (int i = 0; i < 4; i++) next();
        for (int j = 0; j < 8; j++) c[j] ^= x[(j + 4) % 8];
        next();
    }
};

// key byte of transmission `counter`, -1 when it has none
int vivintKey(uint16_t seed, unsigned counter) {
    if (counter == 0x17 || counter > 0xfff7) return -1;
    const unsigned b = seed ^ 0x0008u;
    uint16_t k[8] = {(uint16_t)b, (uint16_t)(b + 0x25), (uint16_t)(b - 0x04), (uint16_t)(b + 0x2c),
                     (uint16_t)(b - 0x09), (uint16_t)(b - 0x1d), (uint16_t)(b ^ 0x00f9), (uint16_t)(b ^ 0x0022)};
    Rabbit st;
    unsigned n = 0x17;
    do {
        n = n == 0xfff7 ? 0 : n + 1;
        if (n % 12 == 0) {
            const unsigned m = n % 7;
            k[m] = (uint16_t)(k[m] + n + m);
            k[7] = (uint16_t)(k[7] ^ m);
            st.setKey(k);
        } else if (n % 4 == 0) {
            st.next();
        }
    } while (n != counter);
    const unsigned j = 2 * (n % 4);
    return (int)((st.x[j] ^ (st.x[(j + 5) % 8] >> 16)) & 0xff);
}

int risco(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t sync[2] = {0x55, 0x5a};
    const unsigned pos = rows[0].find(sync, 16);
    if (pos >= rows[0].size()) return kRejectNotMine;
    Row bits;
    rows[0].diffManchesterDecode(pos + 16, bits, 128);
    if (bits.size() < 128) return kRejectLength;
    Bytes b = bits.extract(0, 128);
    if (crc16(b.data(), 16, 0x8005, 0x8181)) return kRejectIntegrity;
    if (b[0] != 0xff || b[1] != 0x60) return kRejectNotMine;
    const unsigned id = (unsigned)b[6] << 16 | b[7] << 8 | b[8];
    reverseBuffer(b.data(), b.size());
    const unsigned s = grayToBinary(b[12] & 15);
    Record r = rec("Risco-RWX95P");
    r.add("id", id).add("counter", grayToBinary((unsigned)b[5] << 8 | b[4])).addIf(s & 4, "tamper", 1).addIf(s & 2, "motion", 1)
        .add("battery_ok", grayToBinary(b[12] >> 4) & 8 ? 0 : 1).add("mic", "CRC");
    return one(sink, r);
}

int vivint(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    Row row = rows[0];
    row.invert();
    static const uint8_t sync[2] = {0xff, 0xe0};
    const unsigned pos = row.find(sync, 12);
    if (pos >= row.size()) return kRejectNotMine;
    if (pos + 92 > row.size()) return kRejectLength;
    const Bytes b = row.extract(pos + 12, 80);
    const uint32_t id = be32(&b[4]);
    if (!id || id == 0xffffffffu) return kRejectContent;
    if (b[0] == 0xd0) {
        if (crc16(b.data(), 8, 0x8050, 0) != (b[8] << 8 | b[9])) return kRejectIntegrity;
    } else {
        Bytes t(b.begin(), b.begin() + 9);
        t[8] &= 0xf0;
        if ((unsigned)(crc16(t.data(), 9, 0x8050, 0) >> 4) != ((unsigned)(b[8] & 15) << 8 | b[9])) return kRejectIntegrity;
    }
    char name[24];
    snprintf(name, sizeof name, "%04u-%07u", (unsigned)(id >> 20), (unsigned)(id & 0xfffff));
    const unsigned counter = (unsigned)b[1] << 8 | b[2];
    int key = -1;
    if (b[0] == 0x7a) {
        int seed = -1;
        {
            const std::lock_guard<std::mutex> guard(seedLock);
            const auto it = vivintSeeds.find(name);
            if (it != vivintSeeds.end()) seed = it->second;
        }
        if (seed >= 0) key = vivintKey((uint16_t)seed, counter);
    }
    Record r = rec("Vivint-Security");
    r.add("id", name).add("counter", fmt("%04x", counter)).add("flags", fmt("%02x", b[3])).add("event_type", fmt("%02x", b[0]));
    if (key >= 0) {
        const unsigned s = b[3] ^ (unsigned)key;
        r.add("state", s & 0x80 ? "open" : "closed").add("contact_open", (s >> 7) & 1).add("tamper", (s >> 6) & 1)
            .add("reed", (s >> 5) & 1).add("alarm", (s >> 4) & 1).add("battery_low", (s >> 3) & 1).add("heartbeat", (s >> 2) & 1);
    } else {
        r.add("data", hexBytes(b.data(), 10));
    }
    r.add("mic", "CRC");
    return one(sink, r);
}

int twoGig(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 96) return kRejectLength;
    static const uint8_t sync[3] = {0x55, 0x55, 0x56};
    const unsigned pos = rows[0].find(sync, 24);
    if (pos >= rows[0].size()) return kRejectNotMine;
    Row bits;
    rows[0].manchesterDecode(pos + 24, bits, 72);
    if (bits.size() < 72) return kRejectLength;
    const Bytes b = bits.extract(0, 72);
    if (b[4] != 0x25) return kRejectNotMine;
    if (crc16(b.data(), 7, 0x8005, 0x4c57) != (b[7] << 8 | b[8])) return kRejectIntegrity;
    Record r = rec("TwoGig-KEY2E345");
    r.add("encrypted_id", hexBytes(b.data(), 4)).add("encrypted_status", hexBytes(&b[5], 2)).add("mic", "CRC");
    return one(sink, r);
}

int chuango(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 25) return kRejectLength;
    if (!rows[0].bit(24)) return kRejectNotMine;
    const unsigned v = ~bitsAt(rows[0], 0, 24) & 0xffffff;
    if (!(v >> 4)) return kRejectContent;
    static const char* const names[16] = {"Test", "Disarm", "Alarm", "Tamper", "Home Mode", "On", "Home Mode Zone", "Normal Zone",
                                          "Arm", "?", "Single Delay Zone", "24H Zone", "Closing", "Low Battery", "?", "?"};
    Record r = rec("Chuango-Security");
    r.add("id", v >> 4).add("cmd", names[v & 15]).add("cmd_id", v & 15);
    return one(sink, r);
}

int genericMotion(BitRows& rows, const RecordSink& sink) {
    const int i = exactRow(rows, 20, 3);
    if (i < 0) return kRejectLength;
    const Row& row = rows[(unsigned)i];
    const unsigned low = bitsAt(row, 8, 12);
    if (low == 0 || low == 0xfff) return kRejectContent;
    Record r = rec("Generic-Motion");
    r.add("code", fmt("%05x", bitsAt(row, 0, 20)));
    return one(sink, r);
}

// one 40-bit half of a CWPIRC frame: 20 fixed bits and nine base-3 digits
bool cwpircHalf(const uint8_t* d, uint32_t& fixed, unsigned t[9]) {
    // indexed by the code; the complement mask is P0 P1 P2, high bit first
    static const int complement[11] = {6, 2, 1, -1, 7, 5, 3, -1, 4, 0, 5};
    static const char* const order[11] = {"021", "201", "012", nullptr, "120", "102", "210", nullptr, "120", "210", "012"};
    const uint64_t v = (uint64_t)d[0] << 32 | be32(d + 1);
    const unsigned o = (unsigned)(v >> 34) & 15, inv = (unsigned)(v >> 30) & 15;
    if (o > 10 || inv > 10 || !order[o] || complement[inv] < 0) return false;
    unsigned p[3] = {0, 0, 0};
    for (int i = 0; i < 30; i++) p[i % 3] = p[i % 3] << 1 | (unsigned)((v >> (29 - i)) & 1);
    for (int k = 0; k < 3; k++)
        if (complement[inv] & (4 >> k)) p[k] ^= 0x3ff;
    unsigned q[3];
    for (int k = 0; k < 3; k++) q[k] = p[order[o][k] - '0'];
    fixed = q[0] << 10 | q[1];
    const unsigned digits = (o << 4 | inv) << 10 | q[2];
    for (int i = 0; i < 9; i++) {
        t[i] = (digits >> (16 - 2 * i)) & 3;
        if (t[i] == 3) return false;
    }
    return true;
}

int cwpirc(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 136) return kRejectLength;
    static const uint8_t sync[3] = {0x55, 0x2d, 0xd4};
    const unsigned pos = rows[0].find(sync, 24);
    if (pos >= rows[0].size()) return kRejectNotMine;
    for (unsigned off = 0; off <= 4; off++) {
        const unsigned at = pos + 24 + off;
        if (at + 112 > rows[0].size()) break;
        const Bytes b = rows[0].extract(at, 112);
        if (b[0] != 0x00 || b[6] != 0x01 || crc16(b.data(), 14, 0x1021, 0)) continue;
        uint32_t f1 = 0, f2 = 0;
        unsigned a[9], c[9];
        if (!cwpircHalf(&b[1], f1, a) || !cwpircHalf(&b[7], f2, c)) return kRejectContent;
        const uint64_t fixed = (uint64_t)f1 << 20 | f2;
        const uint64_t id = fixed & ~(uint64_t)0x20;
        const unsigned digits[18] = {c[8], a[8], c[4], c[5], c[6], c[7], a[4], a[5], a[6], a[7],
                                     c[0], c[1], c[2], c[3], a[0], a[1], a[2], a[3]};
        uint32_t value = 0;
        for (unsigned d : digits) value = value * 3 + d;
        char text[16];
        snprintf(text, sizeof text, "%010llx", (unsigned long long)id);
        Record r = rec("Chamberlain-CWPIRC");
        r.add("id", text).add("battery_ok", fixed & 0x20 ? 0 : 1).add("rolling", reverse32(value) >> 4).add("mic", "CRC");
        return one(sink, r);
    }
    return kRejectIntegrity;
}

int smokeGs558(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 3) return kRejectLength;
    BitRows kept;
    unsigned learnRows = 0;
    for (unsigned i = 0; i < rows.size(); i++) {
        Row row = rows[i];
        row.invert();
        if (row.size() >= 24 && bitsAt(row, 0, 24) == 0x555555) { learnRows++; continue; }
        if ((row.size() == 26 || row.size() == 27) && !bitsAt(row, 24, row.size() - 24)) row.truncate(24);
        kept.append(row);
    }
    const int i = kept.findRepeated(3, 24);
    if (i < 0 || kept[(unsigned)i].size() > 32) return kRejectLength;
    uint8_t c[3];
    kept[(unsigned)i].extract(0, 24, c);
    reverseBuffer(c, 3);
    const unsigned id = (unsigned)(c[2] & 15) << 11 | c[1] << 3 | c[0] >> 5;
    if (!id || id == 0x7fff) return kRejectContent;
    Record r = rec("Smoke-GS558");
    r.add("id", id).add("unit", c[0] & 0x1f).add("learn", learnRows > 1 ? 1 : 0)
        .add("code", fmt("%06x", (unsigned)c[2] << 16 | c[1] << 8 | c[0]));
    return one(sink, r);
}

int kidde(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 50) return kRejectLength;
    const Row& row = rows[0];
    unsigned at = 0;
    while (at < row.size()) {
        Row bits;
        const unsigned end = row.diffManchesterDecode(at, bits);
        for (unsigned p = 9; bits.size() >= 25 && p + 16 <= bits.size(); p++) {
            if (bitsAt(bits, p, 8) != 0x7f || bits.bit(p - 9)) continue;
            const unsigned i = bitsAt(bits, p - 8, 8);
            if (bitsAt(bits, p + 8, 8) != (i ^ 0x80)) continue;
            Record r = rec("Kidde-Smoke");
            r.add("id", fmt("%02x", reverse8((uint8_t)i)));
            return one(sink, r);
        }
        at = end > at ? end : at + 1;
    }
    return kRejectNotMine;
}

int caviusAlarm(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    static const uint8_t sync[4] = {0x43, 0x61, 0x76, 0x69};
    const unsigned pos = rows[0].find(sync, 32);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (rows[0].size() - pos <= 176) return kRejectLength;
    Row bits;
    rows[0].manchesterDecode(pos + 32, bits, 88);
    if (bits.size() < 88) return kRejectLength;
    bits.invert();
    const Bytes b = bits.extract(0, 88);
    if (crc8Reflected(b.data(), 7, 0x31, 0)) return kRejectIntegrity;
    const unsigned message = b[4] & ~8u;
    const char* text = message == 0x20 ? "Fire alarm" : message == 0x04 ? "Alarm muted" : message == 0x80 ? "Pairing"
                       : message == 0x40 ? "Test alarm" : message == 0x10 ? "Warning/Water detected"
                       : b[4] & 8 ? "Battery low" : "Unknown";
    const uint32_t net = be32(&b[0]), id = be32(&b[7]);
    Record r = rec("Cavius-Security");
    r.add("id", id).add("battery_ok", b[4] & 8 ? 0 : 1).add("net_id", net).add("message", message).add("text", text).add("mic", "CRC");
    return one(sink, r);
}

int caviusDoor(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t sync[6] = {0xaa, 0xaa, 0xaa, 0xd3, 0x15, 0x27};
    const unsigned pos = rows[0].find(sync, 48);
    if (pos >= rows[0].size()) return kRejectNotMine;
    if (pos + 120 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(pos + 48, 72);
    if (crc8(b.data(), 8, 0x07, 0) != b[8]) return kRejectIntegrity;
    if (b[7] != 0x24 && b[7] != 0x25) return kRejectContent;
    Record r = rec("Cavius-Door");
    r.add("id", hexBytes(&b[1], 6)).add("state", b[7] == 0x25 ? "open" : "closed").add("counter", b[0]).add("mic", "CRC");
    return one(sink, r);
}

int homelead(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[2] = {0x55, 0xaa};
    int why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() < 65 || rows[k].size() > 73) continue;
        const unsigned pos = rows[k].find(sync, 16);
        if (pos + 65 > rows[k].size()) { why = kRejectNotMine; continue; }
        Row row = rows[k];
        row.invert();
        const Bytes b = row.extract(0, 64);
        if ((sumNibbles(b.data(), 7) & 15) != (unsigned)(b[7] >> 4)) { why = kRejectIntegrity; continue; }
        const int temp = b[5] & 0x80 ? -(int)(b[5] & 0x7f) : (int)(b[5] & 0x7f);
        const unsigned battery = (b[6] >> 4) & 3, light = b[6] & 15;
        static const int lux[9] = {60, 200, 400, 600, 1000, 1500, 2800, 4500, 10000};
        char t[16], m[16], l[16];
        snprintf(t, sizeof t, "%d C", temp);
        snprintf(m, sizeof m, "%d %%", b[4]);
        snprintf(l, sizeof l, "%d lux", light < 9 ? lux[light] : -1);
        Record r = rec("Homelead-HG9901");
        r.add("id", fmt("%04X", (unsigned)b[2] << 8 | b[3])).add("battery_ok", battery > 1 ? 1 : 0).add("battery_pct", 100 * battery / 3)
            .add("temperature_C", t).add("moisture", m).add("light_lvl", light).add("light_lux", l).add("sequence", b[6] >> 6)
            .add("mic", "CHECKSUM");
        return one(sink, r);
    }
    return why;
}

}  // namespace

void setVivintSeeds(const std::string& text) {
    const std::lock_guard<std::mutex> guard(seedLock);
    vivintSeeds.clear();
    size_t at = 0;
    while (at < text.size() && vivintSeeds.size() < 8) {
        size_t end = text.find(',', at);
        if (end == std::string::npos) end = text.size();
        const std::string item = text.substr(at, end - at);
        const size_t eq = item.find('=');
        if (eq != std::string::npos && eq + 1 < item.size()) {
            char* stop = nullptr;
            const unsigned long seed = std::strtoul(item.c_str() + eq + 1, &stop, 16);
            if (!*stop && seed <= 0xffff) vivintSeeds[item.substr(0, eq)] = (uint16_t)seed;
        }
        at = end + 1;
    }
}

std::vector<DecoderEntry> batch23() {
    return {{29, chuango}, {86, smokeGs558}, {87, genericMotion}, {179, caviusAlarm}, {258, cwpirc}, {266, risco},
            {280, homelead}, {342, vivint}, {361, kidde}, {368, caviusDoor}, {370, twoGig}};
}

}  // namespace dect2::subghz
