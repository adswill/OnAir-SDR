// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch14 monitors as code text, with the record each must give (empty: any record).
#pragma once
#include "dev13_frames.h"

namespace dev14 {
using namespace dev13;

inline std::string inverted(const B& b) {
    Row r;
    put(r, b);
    r.invert();
    return r.code();
}
inline std::string behind(const B& sync, const B& msg) { return code(join(sync, msg)); }
inline B sum(B b) { b.push_back((uint8_t)sumBytes(b.data(), b.size())); return b; }
inline std::string zx(B msg) {
    reverseBuffer(msg.data(), msg.size());
    return behind({0xaa, 0x2a}, msg);
}
// payload of a BlueLine message from a transmitter with id 0
inline std::string blueline(unsigned v) {
    const B p = {(uint8_t)v, (uint8_t)(v >> 8)};
    return inverted({0xfe, p[0], p[1], crc8(p.data(), 2, 0x07, 0)});
}
inline std::string emon() {
    B b = {0x2d, 0xd2, 0x0a, 0x1a, 0x64, 0x00, 0x9c, 0xff, 0x00, 0x00, 0x01, 0x00, 0xa0, 0x5b,
           0xd7, 0x00, 0xb8, 0x0b, 0xb8, 0x0b, 0xb8, 0x0b, 0xb8, 0x0b, 0xb8, 0x0b, 0x39, 0x30, 0x00, 0x00};
    const unsigned crc = crc16Lsb(b.data() + 1, 29, 0xa001, 0xffff);
    b.push_back((uint8_t)crc);
    b.push_back((uint8_t)(crc >> 8));
    b.push_back(0xaa);
    return behind({0xaa, 0xaa, 0xaa}, b);
}
inline std::string esa(B d) {
    const size_t n = d.size() + 2;
    B r(d.size());
    r[0] = d[0] ^ 0x89;
    for (size_t i = 1; i + 4 <= n; i++) r[i] = (uint8_t)(d[i] ^ (r[i - 1] + 0x24));
    r[n - 3] = (uint8_t)(d[n - 3] ^ 0xff);
    const unsigned check = d.size() == 18 ? 0xee11 : 0xf00f;
    return behind({0xaa, 0xaa}, be16(r, (sumBytes(r.data(), r.size()) + check) & 0xffff));
}
inline std::string emt() {
    B b = {0x12, 0x34, 0x56, 0x78, 0x41, 0x2c, 0x03, 0xe8, 0xc8, 0x01, 0x2c};
    b.push_back((uint8_t)(0u - sumBytes(b.data(), b.size())));
    return behind({0xaa, 0xaa, 0x2d, 0xd4}, b);
}
inline std::string elster(B b, uint8_t mask) {
    const unsigned crc = crc16Lsb(b.data(), b.size(), 0x8408, 0xffff) ^ 0xffff;
    b.push_back((uint8_t)crc);
    b.push_back((uint8_t)(crc >> 8));
    for (uint8_t& v : b) v ^= mask;
    return code(join({0x00, 0x00}, b));
}
inline std::string elsterHourly() {
    B b = {68, 0x00, 0x00, 0x12, 0xd6, 0x87, 0x00, 0x00, 0x00, 0x2a};
    b.resize(68, 0);
    b[16] = 0x33; b[18] = 0xce; b[19] = 7; b[23] = 13; b[25] = 12; b[26] = 3;
    b[28] = 0x7b; b[30] = 0xc8; b[32] = 0x05; b[62] = 0x30; b[63] = 0x39;
    return elster(b, 0x55);
}
inline std::string elsterNeighbours() {
    B b = {0x00, 50, 0x01, 0x00, 0x12, 0xd6, 0x87, 0x00, 0x00, 0x00, 0x2a, 0x09};
    b.resize(50, 0);
    b[16] = 0x57; b[28] = 1; b[30] = 0xde; b[31] = 0xad; b[32] = 0xbe; b[33] = 0xef;
    return elster(b, 0xaa);
}
inline std::string geo(B b) { return behind({0xaa, 0xaa, 0x7b, 0xb9}, be16(b, crc16(b.data(), b.size(), 0x8005, 0))); }
inline std::string geoDisplay() {
    B b = {0x01, 0xab, 0xcd, 0x2a};
    b.resize(46, 0);
    b[4] = 0x64; b[14] = 0xfa; b[15] = 0x40; b[30] = 0x10; b[31] = 0x1c; b[32] = 13; b[33] = 37;
    return geo(b);
}
inline std::string sparsnas() {
    const uint32_t id = 123456, k = id - 0x5d38e8cbu;
    const uint8_t key[5] = {(uint8_t)(k >> 24), (uint8_t)k, (uint8_t)(k >> 8), 0x47, (uint8_t)(k >> 16)};
    B b = {0x11, 0x40, 0x01, 0x07, 0x0e, 0x00, 0x01, 0xe2, 0x40, 0x00, 0x2a, 0x02, 0x00, 0x00, 0x00, 0x30, 0x39, 0x5f};
    for (unsigned i = 5; i < 18; i++) b[i] ^= key[(i - 5) % 5];
    return behind({0xaa, 0xaa, 0xd2, 0x01}, be16(b, crc16(b.data(), 18, 0x8005, 0xffff)));
}

inline std::vector<Frame> frames() {
    return {
        {239, inverted(join(sum({0x12, 0x34, 230, 0x00, 0x7b, 50, 0x01, 0x2c, 95, 0x04, 0xd2}), {0x00})), ""},
        {274, zx({0x0d, 0xd5, 0x07, 0x5a, 0xa8, 0x06, 0x5c, 0x28, 0x00, 0xea, 0x08, 0x21, 0x00, 0x88}),
         "{\"model\":\"Revolt-ZX7717\",\"id\":2005,\"version\":90,\"current_A\":0.040,\"voltage_V\":228.200,\"power_W\":3.300,\"mic\":\"CHECKSUM\"}"},
        {274, zx({0x0d, 0x7e, 0x05, 0x5a, 0x68, 0x06, 0x5c, 0x21, 0x00, 0xe1, 0x08, 0x07, 0x00, 0xc5}), ""},
        {274, zx(sum({0x0e, 0xd5, 0x07, 0x5a, 0xa8, 0x07, 0x39, 0x30, 0x00, 0x10, 0x00, 0x01, 0x00, 0x00})), ""},
        {176, blueline(0x0801), ""},
        {176, blueline(0x6402), ""},
        {176, blueline(0x1237), ""},
        {176, blueline(0x1230), ""},   // the id message last: it changes the id in use
        {351, behind({0xaa, 0xaa, 0x2d, 0xd4}, sum({0x01, 0x2c, 0x00, 0xc8})), ""},
        {45, emon(), ""},
        {117, esa({0x05, 0x12, 0x34, 0x01, 0x00, 0x00, 0x01, 0x86, 0xa0, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x03, 0xda}), ""},
        {117, esa({0x05, 0x12, 0x34, 0x00, 0x01, 0x00, 0x01, 0x2c, 0x01, 0x86, 0xa0, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x03, 0xda}), ""},
        {136, emt(), ""},
        {338, elsterHourly(), ""},
        {373, elsterNeighbours(), ""},
        {224, geo({0x01, 0xab, 0xcd, 0x05, 0x30, 0x2a, 0x00, 0x10, 0x00}), ""},
        {224, geoDisplay(), ""},
        {130, sparsnas(), ""},
    };
}
}  // namespace dev14
