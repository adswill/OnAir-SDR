// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Utility meters. Bytes are numbered from the end of the sync word, MSB first.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <cstdio>
#include <initializer_list>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string hexText(const uint8_t* d, size_t n) {
    static const char* digits = "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; i++) { s += digits[d[i] >> 4]; s += digits[d[i] & 15]; }
    return s;
}

uint32_t le(const uint8_t* d, int n) {
    uint32_t v = 0;
    while (n--) v = v << 8 | d[n];
    return v;
}
uint32_t be(const uint8_t* d, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) v = v << 8 | d[i];
    return v;
}

// position just after the first occurrence of the pattern, or 0 when it is not there
unsigned after(const Row& r, std::initializer_list<uint8_t> pattern, unsigned bits) {
    const Bytes p(pattern);
    const unsigned pos = r.find(p.data(), bits);
    return pos < r.size() ? pos + bits : 0;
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

// ---------------------------------------------------------------- RfxMeter

int rfxMeter(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows.size() > 2) return kRejectLength;
    const Row& row = rows[rows.size() - 1];
    if (row.size() != 48) return kRejectLength;
    const Bytes b = row.extract(0, 48);
    if (b[1] != (b[0] ^ 0xf0)) return kRejectNotMine;
    if ((sumNibbles(b.data(), 6) & 15) != 15) return kRejectIntegrity;
    Record r = rec("RfxMeter");
    r.add("id", b[0]).add("msg_type", b[5] >> 4).add("msg_value", b[4] << 16 | b[2] << 8 | b[3]).add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- Badger

int sixToNibble(unsigned symbol) {
    static const uint8_t symbols[16] = {0x16, 0x0d, 0x0e, 0x0b, 0x1c, 0x19, 0x1a, 0x13, 0x2c, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29};
    for (int i = 0; i < 16; i++)
        if (symbols[i] == symbol) return i;
    return -1;
}

int badgerOrion(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 136 || rows[0].size() > 360) return kRejectLength;
    const Row& row = rows[0];
    const unsigned at = after(row, {0x54, 0x3d}, 16);
    if (!at) return kRejectNotMine;
    if (at + 120 > row.size()) return kRejectLength;
    uint8_t b[10];
    for (unsigned i = 0; i < 10; i++) {
        const int hi = sixToNibble(row.byteAt(at + 12 * i) >> 2), lo = sixToNibble(row.byteAt(at + 12 * i + 6) >> 2);
        if (hi < 0 || lo < 0) return kRejectContent;
        b[i] = (uint8_t)(hi << 4 | lo);
    }
    if ((uint16_t)(crc16(b, 8, 0x3d65, 0) ^ 0xffff) != be(b + 8, 2)) return kRejectIntegrity;
    Record r = rec("Badger-ORION");
    r.add("id", le(b, 3)).add("flags_1", b[3]).add("volume_gal", le(b + 4, 3)).add("flags_2", b[7]).add("mic", "CRC");
    return one(sink, r);
}

const char* endpointModel(uint32_t id) {
    struct Range { uint32_t lo, hi; const char* name; };
    static const Range ranges[] = {
        {30000000, 59999999, "ME or SE"},   {60000000, 69999999, "Mobile M"}, {70000000, 89999999, "Classic (CE)"},
        {110000000, 119999999, "LTE"},      {120000000, 129999999, "LTE-M or LTE-MS"},
        {130000000, 139999999, "C or CS"},  {140000000, 148999999, "HLA"},    {149000000, 149999999, "HLC"},
        {150000000, 159999999, "HLB"},      {160000000, 169999999, "HLD"},    {170000000, 179999999, "HLFX"},
        {180000000, 189999999, "HLG"}};
    for (const Range& r : ranges)
        if (id >= r.lo && id <= r.hi) return r.name;
    return "Unknown Model";
}

int orionEndpoint(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 232 || rows[0].size() > 290) return kRejectLength;
    const unsigned at = after(rows[0], {0xaa, 0xaa, 0xec, 0x62, 0xec, 0x62}, 48);
    if (!at) return kRejectNotMine;
    if (at + 184 > rows[0].size()) return kRejectLength;
    Bytes b = rows[0].extract(at, 184);
    whitenIbm(b.data(), b.size());
    if (crc16(b.data(), 21, 0x8005, 0xffff) != be(&b[21], 2)) return kRejectIntegrity;
    const uint32_t id = le(&b[5], 4), daily = le(&b[16], 4);
    Record r = rec("Orion-Endpoint");
    r.add("id", id).add("endpoint_model", endpointModel(id)).add("leaking", (b[10] >> 5) & 1).add("reading", le(&b[12], 4))
        .addIf(daily != 0, "daily_reading", daily).add("flags_1", hexText(&b[9], 3)).add("flags_2", hexText(&b[20], 1)).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Apator Metra

// Checks the frame behind its length byte and gives the payload with its nibbles substituted. 0 when good.
int apatorFrame(const BitRows& rows, unsigned payload, Bytes& p) {
    if (rows.size() != 1) return kRejectLength;
    const unsigned at = after(rows[0], {0xaa, 0xaa, 0x69, 0x9a}, 32);
    if (!at) return kRejectNotMine;
    const unsigned len = payload + 3;
    if (at + 8 * len > rows[0].size()) return kRejectLength;
    Bytes b = rows[0].extract(at, 8 * len);
    whitenIbm(b.data(), b.size());
    if (b[0] != payload) return kRejectNotMine;
    if (crc16(b.data(), len - 2, 0x8005, 0xffff) != be(&b[len - 2], 2)) return kRejectIntegrity;
    static const uint8_t plain[16] = {0x0, 0x7, 0xf, 0x9, 0xe, 0xd, 0x3, 0x4, 0x2, 0x6, 0xc, 0xb, 0x1, 0x8, 0xa, 0x5};
    p.assign(b.begin() + 1, b.begin() + 1 + payload);
    for (uint8_t& v : p) v = (uint8_t)(plain[v >> 4] << 4 | plain[v & 15]);
    return 0;
}

std::string apatorDate(const uint8_t* d) {
    const unsigned v = le(d, 2);
    char s[24];
    std::snprintf(s, sizeof s, "%04u-%02u-%02u", 2000 + (v >> 9), (v >> 5) & 15, v & 31);
    return s;
}

int apatorHeat(BitRows& rows, const RecordSink& sink) {
    Bytes p;
    if (const int why = apatorFrame(rows, 17, p)) return why;
    Record r = rec("ApatorMetra-EITN30");
    r.add("id", le(&p[0], 4) ^ 0x38000000u).add("len", 17).add("current_heating", le(&p[10], 2)).add("last_yr_heating", le(&p[4], 2))
        .add("date", apatorDate(&p[12])).add("mic", "CRC");
    return one(sink, r);
}

int apatorWater(BitRows& rows, const RecordSink& sink) {
    Bytes p;
    if (const int why = apatorFrame(rows, 19, p)) return why;
    Record r = rec("ApatorMetra-ERM30");
    r.add("id", le(&p[0], 4) ^ 0x30000000u).add("len", 19).add("volume_m3", ((le(&p[4], 4) & 0x0fffffffu) >> 3) / 1000.0)
        .add("date", apatorDate(&p[15])).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Flowis

int flowis(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    const unsigned at = after(row, {0xaa, 0xaa, 0xd3, 0x91, 0xd3, 0x91}, 48);
    if (!at) return kRejectNotMine;
    const unsigned len = row.byteAt(at);
    if (at + 8 * (len + 3) > row.size()) return kRejectLength;
    const Bytes b = row.extract(at, 8 * (len + 3));
    if (crc16(b.data(), len + 1, 0x8005, 0xffff) != be(&b[len + 1], 2)) return kRejectIntegrity;
    if (len < 15 || b[1] != 1) return kRejectNotMine;
    const uint32_t t = le(&b[7], 4);
    char when[48];
    std::snprintf(when, sizeof when, "%04u-%02u-%02uT%02u:%02u:%02u", 2000u + (t >> 26), (t >> 22) & 15u, (t >> 17) & 31u,
                  (t >> 12) & 31u, (t >> 6) & 63u, t & 63u);
    Record r = rec("Flowis");
    r.add("id", le(&b[2], 4)).add("msg_type", b[1]).add("volume_m3", le(&b[11], 3) / 1000.0).add("device_time", std::string(when))
        .add("alarm", b[15]).add("backflow", b[14]).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Landis+Gyr Gridstream

struct Network { uint16_t init; const char* location; const char* provider; };
const Network kNetworks[] = {
    {0xe623, "Kansas City MO", "Evergy-Missouri West"}, {0x5fd6, "Dallas TX", "Oncor"},
    {0xd553, "Austin TX", "Austin Energy"},             {0x45f8, "Dallas TX", "CoServ"},
    {0x62c1, "Quebec CAN", "Hydro-Quebec"},             {0x23d1, "Seattle WA", "Seattle City Light"},
    {0x2c22, "Santa Barbara CA", "Southern California Edison"},
    {0x142a, "Washington", "Puget Sound Energy"},       {0x47f7, "Pennsylvania", "PPL Electric"},
    {0x22c6, "Long Island NY", "PSEG Long Island"},     {0x8819, "Alameda CA", "Alameda Municipal Power"},
    {0x4e2d, "Milwaukee WI", "We Energies"},            {0x1d65, "Phoenix AZ", "APS"},
    {0xb9a9, "Mattoon IL", "Coles-Moultrie Electric Co-op"},
    {0xd1ff, "Newark NJ", "PSEG New Jersey"},           {0xba1f, "Burleson TX", "United Cooperative Services"}};

int gridstream(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    int version = 4;
    unsigned at = after(row, {0xaa, 0xaa, 0x00, 0x5f, 0xf0}, 36);
    if (!at) { version = 5; at = after(row, {0xaa, 0xaa, 0x00, 0x7f, 0xf8}, 37); }
    if (!at) return kRejectNotMine;
    Bytes b = uart8n1(row, at);
    if (b.size() > 256) b.resize(256);
    if (b.size() < 5) return kRejectLength;
    if (b[0] != 0x2a) return kRejectNotMine;
    const unsigned subtype = b[1];
    const bool shortLength = subtype == 0xd2;
    const unsigned start = shortLength ? 3 : 4;
    const unsigned n = shortLength ? b[2] : be(&b[2], 2);
    const unsigned ci = b[start];
    if (shortLength && ci == 0x52) {
        Record r = rec("LandisGyr-GS");
        r.add("subtype", subtype).add("protoversion", version).add("ci", ci).add("encrypted", 1);
        return one(sink, r);
    }
    if (n < 3 || start + n > b.size()) return kRejectLength;
    const unsigned stored = be(&b[start + n - 2], 2);
    const Network* net = nullptr;
    for (const Network& k : kNetworks)
        if (crc16(&b[start], n - 2, 0x1021, k.init) == stored) { net = &k; break; }
    if (!net) return kRejectIntegrity;

    const size_t end = start + n - 2;
    std::string id, wan, dest;
    uint32_t uptime = 0, stamp = 0;
    bool stamped = false;
    if (subtype == 0x55 && end >= 28) {
        dest = hexText(&b[5], 6);
        wan = hexText(&b[11], 6);
        uptime = be(&b[18], 4);
        id = hexText(&b[24], 4);
    } else if (subtype == 0xd5 && end >= 13) {
        dest = hexText(&b[5], 4);
        id = hexText(&b[9], 4);
        if (n == 0x47 && end >= 36) {
            stamp = be(&b[14], 4);
            stamped = true;
            uptime = be(&b[22], 4);
            wan = hexText(&b[30], 6);
        }
    }
    const uint8_t init[2] = {(uint8_t)(net->init >> 8), (uint8_t)net->init};
    Record r = rec("LandisGyr-GS");
    r.add("networkID", hexText(init, 2)).add("location", net->location).add("provider", net->provider).add("subtype", subtype)
        .add("protoversion", version).add("ci", ci).addIf(subtype != 0xd2, "id", id).addIf(!wan.empty(), "wanaddress", wan)
        .addIf(!dest.empty(), "destaddress", dest).addIf(stamped, "timestamp", stamp).addIf(uptime > 0, "uptime", uptime).add("mic", "CRC");
    return one(sink, r);
}

// ---------------------------------------------------------------- Arad / Master Meter Dialog3G

int aradDialog(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 144) return kRejectLength;
    Row row = rows[0];
    const unsigned at = after(row, {0xf5, 0x13, 0x85, 0x37}, 32);
    if (!at) return kRejectNotMine;
    if (at < 48 || at + 128 > row.size()) return kRejectLength;
    row.invert();
    const Bytes uid = row.extract(at - 48, 48);
    Bytes b = row.extract(at, 128);

    // one 40 bit key per payload bit, built from the last bit backwards
    uint64_t keys[88];
    uint64_t key = 0x3037889dd8ull;
    for (int i = 87; i >= 0; i--) {
        keys[i] = key;
        uint64_t next = (key << 1) & 0xffffffffffull;
        if (key >> 39 & 1) next ^= 0x00014013f8ull;
        if (key >> 31 & 1) next ^= 0x201080d890ull;
        if (key >> 23 & 1) next ^= 0x00018f36c8ull;
        key = next;
    }
    uint64_t diff = 0;
    for (int i = 11; i < 16; i++) diff = diff << 8 | b[i];
    for (int i = 0; i < 88; i++)
        if (b[i >> 3] >> (7 - (i & 7)) & 1) diff ^= keys[i];

    // up to three wrong payload bits are put right
    int flips[3] = {0, 0, 0};
    int count = 0;
    if (diff) {
        for (int i = 0; i < 88 && !count; i++)
            if (keys[i] == diff) { flips[0] = i; count = 1; }
        for (int i = 0; i < 88 && !count; i++)
            for (int j = i + 1; j < 88 && !count; j++)
                if ((keys[i] ^ keys[j]) == diff) { flips[0] = i; flips[1] = j; count = 2; }
        for (int i = 0; i < 88 && !count; i++)
            for (int j = i + 1; j < 88 && !count; j++)
                for (int k = j + 1; k < 88 && !count; k++)
                    if ((keys[i] ^ keys[j] ^ keys[k]) == diff) { flips[0] = i; flips[1] = j; flips[2] = k; count = 3; }
        if (!count) return kRejectIntegrity;
        for (int i = 0; i < count; i++) b[flips[i] >> 3] ^= (uint8_t)(0x80 >> (flips[i] & 7));
    }

    const unsigned suffix = b[4], flags1 = b[5];
    double gear = 0.1;
    const char* unit = "m3";
    if (suffix == 0 && (flags1 == 0 || flags1 == 0x40)) gear = 0.01;
    else if (suffix == 0x27 && flags1 == 0) unit = "gal";
    char id[24];
    std::snprintf(id, sizeof id, "%08u-%02x", (unsigned)le(&b[1], 3), suffix);
    Record r = rec("AradMsMeter-Dialog3G");
    r.add("id", std::string(id)).add("uid", hexText(uid.data(), 6)).add("leaking", (b[0] >> 5) & 1).add("flags1", hexText(&b[5], 1))
        .add("gear", gear).add("volume", le(&b[6], 3) * gear).add("unit", unit).add("flags2", hexText(&b[10], 1)).add("corrections", count)
        .add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- Silver Spring Networks mesh

uint32_t crc32Mpeg(const uint8_t* d, size_t n) {
    uint32_t c = 0xffffffffu;
    for (size_t i = 0; i < n; i++) {
        c ^= (uint32_t)d[i] << 24;
        for (int k = 0; k < 8; k++) c = c & 0x80000000u ? c << 1 ^ 0x04c11db7u : c << 1;
    }
    return c;
}

struct Tlv { bool m; unsigned type, len; };
Tlv tlvHeader(const uint8_t* d) {
    if (d[0] & 0x80) return {true, (unsigned)d[0] >> 3, (d[0] & 7u) << 8 | d[1]};
    return {false, d[0] * 2u + (d[1] >> 7), d[1] & 0x7fu};
}
std::string tlvName(const Tlv& t) { return std::string(t.m ? "M" : "D") + std::to_string(t.type) + "/" + std::to_string(t.len); }

void routeObjects(const uint8_t* d, size_t n, std::string& out) {
    while (n >= 36 && d[0] == 0x21) {
        const size_t size = 36 + 8u * d[28];
        if (size > n) break;
        if (!out.empty()) out += "; ";
        out += "hop<=" + std::to_string(d[1]) + " cost=" + std::to_string(be(d + 32, 2)) + "/" + std::to_string(be(d + 34, 2));
        out += " egress=" + hexText(d + 20, 8);
        for (unsigned i = 0; i < d[28]; i++) out += " next=" + hexText(d + 36 + 8 * i, 8);
        d += size;
        n -= size;
    }
}

std::string ipv6Address(const uint8_t* d) {
    std::string s = "[";
    for (int i = 0; i < 8; i++) {
        if (i) s += ":";
        s += hexText(d + 2 * i, 2);
    }
    return s + "]";
}

std::string ipv6Text(const uint8_t* d, size_t n) {
    if (n < 40) return "";
    const size_t payload = be(d + 4, 2);
    if (40 + payload > n) return "";
    std::string s = ipv6Address(d + 8) + " -> " + ipv6Address(d + 24);
    if (d[6] != 17 || payload < 8) return s;
    const uint8_t* u = d + 40;
    const unsigned len = be(u + 4, 2);
    if (len < 8 || len > payload) return s;
    uint32_t sum = len + 17;
    for (int i = 8; i < 40; i += 2) sum += be(d + i, 2);
    for (unsigned i = 0; i < len; i += 2) sum += (uint32_t)u[i] << 8 | (i + 1 < len ? u[i + 1] : 0u);
    while (sum >> 16) sum = (sum & 0xffff) + (sum >> 16);
    s += " " + std::to_string(be(u, 2)) + "->" + std::to_string(be(u + 2, 2)) + " len=" + std::to_string(len);
    s += sum == 0xffff ? " cksum=ok" : " cksum=bad";
    if (be(u + 2, 2) == 648 && len >= 14) s += " mgmt_len=" + std::to_string(be(u + 12, 2));
    return s;
}

int silverSpring(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    Row row = rows[0];
    unsigned at = after(row, {0xaa, 0xaa, 0x18, 0xbf}, 32);
    if (!at) {
        row.invert();
        at = after(row, {0xaa, 0xaa, 0x18, 0xbf}, 32);
    }
    if (!at) return kRejectNotMine;
    row.invert();   // the frame is the complement of the bits the sync was found in, from the sync's last bit
    const unsigned from = at - 1;
    unsigned have = (row.size() - from) / 8;
    if (have > 512) have = 512;
    if (have < 8) return kRejectLength;
    const Bytes f = row.extract(from, 8 * have);
    const unsigned len = (f[1] & 7u) << 8 | f[2];
    if ((f[1] & 0xf8) || !len) return kRejectNotMine;
    if (3 + len + 4 > have) return kRejectLength;

    Bytes p;
    unsigned seed = 1;
    for (; seed < 256; seed++) {
        p.assign(f.begin() + 3, f.begin() + 3 + len + 4);
        uint8_t reg = (uint8_t)seed;
        for (uint8_t& v : p)
            for (int k = 7; k >= 0; k--) {
                v = (uint8_t)(v ^ ((reg >> 7) << k));
                reg = (uint8_t)(reg << 1 | parity8((uint8_t)(reg & 0x8e)));
            }
        if (crc32Mpeg(p.data(), len) == be(&p[len], 4)) break;
    }
    if (seed == 256) return kRejectIntegrity;
    p.resize(len);

    const unsigned fctrl = p[0];
    size_t i = 1;
    std::string dst, src;
    if ((fctrl & 1) && i + 8 <= len) { dst = hexText(&p[i], 8); i += 8; }
    if ((fctrl & 2) && i + 8 <= len) { src = hexText(&p[i], 8); i += 8; }

    long fet = -1, d2 = -1, d4 = -1, sync = -1;
    int rssi = 0;
    bool haveRssi = false, d6 = false, anyM = false, checked = false;
    std::string tlvs, routes, ipv6;
    while (i < len) {
        if (d6 && len - i == 4) {
            tlvs += crc32Mpeg(p.data(), i) == be(&p[i], 4) ? ":ok" : ":bad";
            checked = true;
            break;
        }
        if (i + 2 > len) break;
        const Tlv t = tlvHeader(&p[i]);
        if (i + 2 + t.len > len) break;
        const uint8_t* v = p.data() + i + 2;
        i += 2 + t.len;
        if (!tlvs.empty()) tlvs += " ";
        tlvs += tlvName(t);
        if (t.m) {
            anyM = true;
            if (t.type == 17 && t.len >= 2) tlvs += "{" + tlvName(tlvHeader(v)) + "}";
            if (t.type == 16 && t.len >= 1) {
                if (v[0] == 0x21) routeObjects(v, t.len, routes);
                else if (t.len >= 4) {
                    const unsigned head = 4 + 8 * (v[3] & 0x3fu), proto = v[0] & 15;
                    if (head <= t.len && proto == 3) routeObjects(v + head, t.len - head, routes);
                    if (head <= t.len && proto == 6) ipv6 = ipv6Text(v + head, t.len - head);
                }
            }
            continue;
        }
        if (t.type == 1 && t.len == 2) fet = (long)be(v, 2);
        if (t.type == 2 && t.len == 3) d2 = (long)be(v, 3);
        if (t.type == 4 && t.len == 2) d4 = (long)be(v, 2);
        if (t.type == 8 && t.len == 5) sync = v[4];
        if (t.type == 9 && t.len == 1) { rssi = (int8_t)v[0]; haveRssi = true; }
        if (t.type == 6) d6 = true;
        if (t.type == 5) break;
    }
    if (!checked && i < len) tlvs += " +" + std::to_string(len - i) + "B";

    const char* link = nullptr;
    if (fctrl == 2) link = "broadcast";
    else if (fctrl == 3) link = "poll";
    else if (fctrl == 1) link = d4 >= 0 || anyM ? "data" : d2 >= 0 ? "poll_ack" : haveRssi ? "data_ack" : nullptr;

    const uint8_t seedByte = (uint8_t)seed;
    Record r = rec("SilverSpring-Mesh");
    r.addIf(!dst.empty(), "dst_id", dst).addIf(!src.empty(), "src_id", src).add("channel", f[0]).add("seed", hexText(&seedByte, 1)).add("len", len);
    if (link) r.add("link", link);
    if (d4 >= 0) r.add("seq_num", d4 & 0x3ff).add("frag_num", (d4 >> 10) & 15).add("frag_more", (d4 >> 14) & 1).add("retry", (d4 >> 15) & 1);
    r.addIf(fet >= 0, "fet", fet).addIf(haveRssi, "rssi", rssi);
    if (d2 >= 0) r.add("cli_tx_pri", (d2 >> 21) & 7).add("cli_tx_time", (d2 >> 12) & 0x1ff).add("cli_rx_pri", (d2 >> 9) & 7).add("cli_rx_time", d2 & 0x1ff);
    r.addIf(sync >= 0, "sync_channel", sync).addIf(!routes.empty(), "routes", routes).addIf(!ipv6.empty(), "ipv6", ipv6)
        .addIf(!tlvs.empty(), "tlvs", tlvs).add("data", hexText(p.data(), len)).add("mic", "CRC");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch15() {
    return {{223, badgerOrion},  {237, flowis},       {260, aradDialog},    {271, gridstream},    {272, gridstream},
            {273, gridstream},   {277, apatorWater},  {282, orionEndpoint}, {290, orionEndpoint}, {296, apatorHeat},
            {334, rfxMeter},     {383, silverSpring}};
}

}  // namespace dect2::subghz
