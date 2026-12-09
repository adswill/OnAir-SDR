// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch13 meters as code text, with the record each must give (empty: any record).
#pragma once
#include "dect2/sensors/subghz_check.h"
#include <algorithm>
#include <string>
#include <vector>

namespace dev13 {
using namespace dect2::subghz;
using B = std::vector<uint8_t>;

struct Frame { unsigned num; std::string code, json; };

inline void put(Row& r, const B& b) { for (const uint8_t v : b) r.pushBits(v, 8); }
inline std::string code(const B& b) { Row r; put(r, b); return r.code(); }
inline B join(B a, const B& b) { a.insert(a.end(), b.begin(), b.end()); return a; }
inline B be16(B b, unsigned v) { b.push_back((uint8_t)(v >> 8)); b.push_back((uint8_t)v); return b; }
inline void manchester(Row& r, const B& b) {
    for (const uint8_t v : b)
        for (int i = 7; i >= 0; i--) r.pushBits((v >> i) & 1 ? 1 : 2, 2);
}

inline std::string scm() {
    const B b = {0xf9, 0x53, 0x02, 0x9c, 0x01, 0x02, 0x03, 0x12, 0x34, 0x56};
    // the CRC covers bytes 2 to 11 and comes out zero
    return code(be16(b, crc16(b.data() + 2, 8, 0x6f63, 0)));
}
inline std::string scmPlus() {
    const B b = {0x16, 0xa3, 0x1e, 0x04, 0x01, 0x02, 0x03, 0x04, 0x00, 0x01, 0x86, 0xa0, 0x12, 0x34};
    return code(be16(b, crc16(b.data() + 2, 12, 0x1021, 0x0971)));
}
inline std::string idm() {
    B b = {0x16, 0xa3, 0x1c, 92, 0x55, 4, 7, 0x00, 0xac, 0x17, 0x1d, 246, 188, 1, 2, 3, 4, 5, 6};
    b.resize(88, 0);
    b[28] = 0x05; b[29] = 0x30; b[30] = 0x04;
    b[58] = 0x10; b[70] = 0x01;
    b[84] = 0x01; b[85] = 0xdc; b[86] = 0x12; b[87] = 0x34;
    return code(be16(b, crc16(b.data() + 2, 86, 0x1021, 0xd895)));
}
inline std::string currentCost(const B& msg, bool envir) {
    Row r;
    if (envir) {
        put(r, {0x55, 0x55, 0x55, 0x55, 0xa4, 0x57});
        r.truncate(47);
    } else {
        put(r, {0xcc, 0xcc, 0xcc, 0xce, 0x91, 0x5d});
        r.truncate(45);
    }
    manchester(r, msg);
    r.invert();
    return r.code();
}
inline std::string optical() {
    const B b = {0x01, 0x23, 0x45, 0x10, 0, 0, 0, 0, 0x14, 0x3c};
    return code(be16(b, crc16(b.data(), 10, 0x1021, 0)));
}
inline std::string neptune(const B& msg) {
    static const uint8_t chips[6] = {0x3, 0x5, 0x6, 0xc, 0xa, 0x9};
    Row bits;
    put(bits, msg);
    bits.resize(105);
    Row r;
    put(r, {0x55, 0x55, 0x55, 0xa9, 0x66, 0x69, 0x65});
    for (unsigned i = 0; i < 21; i++) {
        const unsigned v = bits.byteAt(5 * i) >> 3;
        r.pushBits(chips[v / 6], 4);
        r.pushBits(chips[v % 6], 4);
    }
    return r.code();
}
inline std::string ec3k() {
    uint8_t n[78] = {};
    const auto set = [&](unsigned from, unsigned count, uint64_t v) {
        for (unsigned i = 0; i < count; i++) n[from + count - 1 - i] = (uint8_t)((v >> (4 * i)) & 15);
    };
    const uint64_t energy = 2716264800ull;   // 754.518 kWh
    set(0, 1, 9);
    set(1, 4, 0xbb9b);
    set(5, 4, 64942080 & 0xffff);
    set(13, 4, 57501776 & 0xffff);
    set(24, 7, energy & 0xfffffff);
    set(31, 4, 902);
    set(35, 4, 1865);
    set(39, 6, 6696000);
    set(59, 3, 64942080 >> 16);
    set(67, 4, energy >> 28);
    set(71, 3, 57501776 >> 16);
    set(74, 2, 4);
    set(76, 1, 8);
    B b;
    for (unsigned i = 0; i < 39; i++) b.push_back((uint8_t)(n[2 * i] << 4 | n[2 * i + 1]));
    const unsigned crc = crc16Lsb(b.data(), 39, 0x8408, 0xffff) ^ 0xffff;
    b.push_back((uint8_t)crc);
    b.push_back((uint8_t)(crc >> 8));
    Row d;
    for (int i = 0; i < 3; i++) d.pushBits(0x7e, 8);   // an odd number: each flag toggles
    unsigned ones = 0;
    for (const uint8_t v : b)
        for (int i = 0; i < 8; i++) {
            const int bit = (v >> i) & 1;
            d.push(bit);
            ones = bit ? ones + 1 : 0;
            if (ones == 5) { d.push(0); ones = 0; }
        }
    d.pushBits(0x7e, 8);
    std::vector<int> s(17, 0);
    for (unsigned i = 0; i < d.size(); i++) {
        const size_t k = s.size();
        s.push_back(d.bit(i) ^ s[k - 17] ^ s[k - 12]);
    }
    Row raw;
    int level = 0;
    for (const int v : s) {
        if (!v) level ^= 1;
        raw.push(level);
    }
    return raw.code();
}

inline B crcBlock(const B& b) { return be16(b, (uint16_t)~crc16(b.data(), b.size(), 0x3d65, 0)); }
inline B formatA(const B& f) {
    B out = crcBlock(B(f.begin(), f.begin() + 10));
    for (size_t p = 10; p < f.size(); p += 16)
        out = join(out, crcBlock(B(f.begin() + p, f.begin() + std::min(p + 16, f.size()))));
    return out;
}
// a water meter, data link header followed by the given application layer
inline B meter(const B& app) {
    B f = join({0, 0x44, 0x2d, 0x2c, 0x78, 0x56, 0x34, 0x12, 0x1b, 0x07}, app);
    f[0] = (uint8_t)(f.size() - 1);
    return f;
}
// short header: volume, date, flow temperature, humidity and a version number
inline B plain() {
    return meter({0x7a, 0x2a, 0x00, 0x00, 0x00, 0x2f, 0x2f, 0x04, 0x13, 0x39, 0x30, 0x00, 0x00, 0x42, 0x6c, 0x9f, 0x2c,
                  0x02, 0x59, 0x34, 0x08, 0x02, 0xfb, 0x1a, 0xc2, 0x01, 0x01, 0xfd, 0x0f, 0x05});
}
inline std::string modeCA(const B& f) { return code(join({0x55, 0x54, 0x3d, 0x54, 0xcd}, formatA(f))); }
inline std::string modeCB(B f) {
    f[0] = (uint8_t)(f.size() + 1);
    return code(join({0x55, 0x54, 0x3d, 0x54, 0x3d}, crcBlock(f)));
}
inline std::string modeT(const B& f) {
    static const uint8_t six[16] = {0x16, 0x0d, 0x0e, 0x0b, 0x1c, 0x19, 0x1a, 0x13, 0x2c, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29};
    Row r;
    put(r, {0x55, 0x54, 0x3d});
    for (const uint8_t v : formatA(f)) { r.pushBits(six[v >> 4], 6); r.pushBits(six[v & 15], 6); }
    return r.code();
}
inline std::string modeS(const B& f) {
    Row r;
    put(r, {0x55, 0x54, 0x76, 0x96});
    manchester(r, formatA(f));
    return r.code();
}
inline std::string modeR(const B& f) { return code(join({0x55, 0x55, 0x54, 0x76, 0x96}, formatA(f))); }
inline std::string radian() {
    B f = {0, 0x11, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    const B wired = {0x08, 0x01, 0x7a, 0x01, 0x00, 0x00, 0x00, 0x04, 0x13, 0x10, 0x27, 0x00, 0x00};
    f = join(f, {0x68, (uint8_t)wired.size(), (uint8_t)wired.size(), 0x68});
    f = join(f, wired);
    f.push_back((uint8_t)sumBytes(wired.data(), wired.size()));
    f.push_back(0x16);
    f[0] = (uint8_t)(f.size() + 2);
    const unsigned crc = crc16Lsb(f.data(), f.size(), 0x8408, 0);
    f.push_back((uint8_t)crc);
    f.push_back((uint8_t)(crc >> 8));
    Row r;
    r.pushBits(0x0f, 8);
    r.pushBits(0xffffffffu, 32);
    r.pushBits(0xff, 8);
    for (const uint8_t v : f) {
        r.push(0);
        for (int i = 0; i < 8; i++) r.push((v >> i) & 1);
        r.pushBits(3, 2);
    }
    return r.code();
}

inline std::vector<Frame> frames() {
    const B bcd = {0x00, 0x12, 0x34, 0x56, 0x12, 0x25, 0x12, 0x34, 0x56, 0x05, 0xab, 0xcd, 0xef};
    return {
        {149, scm(), ""},
        {154, scmPlus(), ""},
        {160, idm(), ""},
        {161, idm(), ""},
        {44, currentCost({0x0a, 0xbc, 0x81, 0x2c, 0x00, 0x00, 0x80, 0x64}, false), ""},
        {44, currentCost({0x0a, 0xbc, 0x81, 0x2c, 0x00, 0x00, 0x80, 0x64}, true), ""},
        {44, currentCost({0x4a, 0xbc, 0x00, 0x03, 0x00, 0x01, 0x00, 0x02}, false), ""},
        {36, "{65}0cc055604a41030f8",
         "{\"model\":\"Efergy-e2CT\",\"id\":21952,\"battery_ok\":1,\"current\":4.641,\"interval\":18,\"learn\":\"NO\",\"mic\":\"CHECKSUM\"}"},
        {36, "{65}0cc055605c9408798", ""},
        {63, optical(), ""},
        {228, neptune(bcd), ""},
        {385, neptune(bcd), ""},
        {289, ec3k(),
         "{\"model\":\"Voltcraft-EC3k\",\"id\":48027,\"power\":90.200,\"energy\":754.518,\"energy2\":1.860,\"time_total\":64942080,"
         "\"time_on\":57501776,\"power_max\":186.500,\"reset_counter\":4,\"flags\":8,\"mic\":\"CRC\"}"},
        {104, modeCA(plain()), ""},
        {104, modeCB(plain()), ""},
        {104, modeT(plain()), ""},
        {238, modeT(plain()), ""},
        {105, modeS(plain()), ""},
        {106, modeR(plain()), ""},
        {104, modeCA(meter({0x8d, 0x20, 0x01, 0x00, 0x00, 0x00, 0x20, 0x11, 0x22, 0xaa, 0xbb})), ""},
        {104, modeCA(meter({0x7a, 0x01, 0x00, 0x00, 0x05, 0x11, 0x22, 0x33})), ""},
        {379, radian(), ""},
    };
}
}  // namespace dev13
