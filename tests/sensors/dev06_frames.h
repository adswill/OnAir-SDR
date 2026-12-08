// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch06 and batch07 devices as code text, with the record each must give (empty: any record).
#pragma once
#include "dect2/sensors/subghz_check.h"
#include <string>
#include <vector>

namespace dev06 {
using namespace dect2::subghz;
using B = std::vector<uint8_t>;

struct Frame { unsigned num; std::string code, json; };

inline B inv(B b) { for (uint8_t& v : b) v = (uint8_t)~v; return b; }
// a row of `bits` bits (0: all of b), zeros past the end of b
inline std::string row(const B& b, unsigned bits = 0) {
    Row r;
    for (const uint8_t v : b) r.pushBits(v, 8);
    if (bits) r.resize(bits);
    return r.code();
}
inline std::string times(const std::string& s, int n) {
    std::string o = s;
    while (--n > 0) o += "/" + s;
    return o;
}
inline B cat(B a, const B& b) { a.insert(a.end(), b.begin(), b.end()); return a; }

inline std::string esperanzaRows() {
    std::string o = "{0}0/{0}0";
    for (int i = 2; i < 14; i++) o += i & 1 ? "/{0}0" : "/" + row({0x00, 0x53, 0xe5, 0x69, 0x02, 0x00}, 42);
    return o;
}
// second Manchester layer: 1 -> 01, 0 -> 10, after the 12 preamble bits
inline std::string layered(const B& b) {
    Row r;
    r.pushBits(0x555, 12);
    for (const uint8_t v : b)
        for (int k = 7; k >= 0; k--) r.pushBits((v >> k) & 1 ? 1 : 2, 2);
    return times(r.code(), 2);
}
inline std::string drop(B b) {
    b.push_back(lfsrDigest8Reflect(b.data(), 7, 0x31, 0xf4));
    return times(row(inv(b), 66), 2);
}
inline std::string marbella(B b) {
    b.push_back(lfsrDigest8Reflect(b.data() + 3, 7, 0x31, 0x31));
    return row(b);
}
// p holds everything between the length byte and the CRC
inline std::string idPlus(unsigned len, const B& p) {
    B m = cat({(uint8_t)len}, p);
    m.resize(len - 4, 0);
    uint32_t crc = 0xffffffffu;
    for (const uint8_t v : m) {
        crc ^= v;
        for (int k = 0; k < 8; k++) crc = crc & 1 ? (crc >> 1) ^ 0xedb88320u : crc >> 1;
    }
    crc = ~crc;
    for (int k = 0; k < 4; k++) m.push_back((uint8_t)(crc >> (8 * k)));
    return row(cat({0xaa, 0xaa, 0x4b, 0x2d, 0xd4, 0x2b}, m));
}
// sync, length, sensor type and id, sequence number, one reading, CRC; LSB first and scrambled
inline std::string wind() {
    B b = {0x4b, 0x2d, 0xd4, 0x2b, 18, 0x0b, 0x12, 0x34, 0x56, 0x78, 0x9a, 0x00, 0x00, 0x01, 0x42, 0x38, 0x51, 0x05};
    uint32_t crc = 0xe7720ae4u;
    for (size_t i = 4; i < b.size(); i++) {
        crc ^= (uint32_t)b[i] << 24;
        for (int k = 0; k < 8; k++) crc = crc & 0x80000000u ? (crc << 1) ^ 0x04c11db7u : crc << 1;
    }
    for (int k = 3; k >= 0; k--) b.push_back((uint8_t)(crc >> (8 * k)));
    Row r;
    for (const uint8_t v : cat({0x00, 0x00}, b))
        for (int k = 0; k < 8; k++) {
            const unsigned i = r.size();
            r.push(((v >> k) & 1) ^ (i >= 12 ? r.bit(i - 12) : 0) ^ (i >= 17 ? r.bit(i - 17) : 0));
        }
    return r.code();
}
inline std::string spike(B b) {
    b.push_back((uint8_t)(crc8(b.data(), 7, 0x07, 0) ^ 0xdb));
    b.push_back((uint8_t)~b.back());
    return row(cat({0xd2, 0x55, 0x2d, 0xd4}, b), 169);
}
inline std::string govee2021(B b) {
    const uint16_t c = crc16(b.data(), 4, 0x1021, 0x1d0f);
    b.push_back((uint8_t)(c >> 8));
    b.push_back((uint8_t)c);
    return times(row(inv(b)), 3);
}
inline std::string synced(const B& frame) { return row(cat({0xd2, 0x55, 0x2d, 0xd4}, frame)); }

inline std::vector<Frame> frames() {
    return {
        {31, times(row({0xe4, 0x4b, 0x70, 0x73, 0x00}, 36), 2),
         R"({"model":"TFA-TwinPlus","id":7,"channel":1,"battery_ok":1,"temperature_C":23.700,"humidity":50,"mic":"CHECKSUM"})"},
        {31, times(row({0xe4, 0x4c, 0x1f, 0x73, 0xf0}, 36), 2), ""},
        {35, esperanzaRows(),
         R"({"model":"Esperanza-EWS","id":1,"channel":1,"battery_ok":1,"temperature_F":53.900,"humidity":74,"mic":"CRC"})"},
        {56, times(row({0x3a, 0xb0, 0xeb, 0x60}, 28), 8),
         R"({"model":"TFA-Pool","id":171,"channel":1,"battery_ok":1,"temperature_C":23.500,"mic":"CHECKSUM"})"},
        {56, times(row({0xea, 0xbf, 0x9c, 0x60}, 28), 8), ""},
        {132, layered({0xa8, 0x21, 0xfa, 0x5b, 0x38, 0x54}), ""},
        {132, layered({0xa8, 0x22, 0x22, 0x5e, 0x90, 0x48}), ""},
        {147, drop({0x3a, 0xbc, 0xde, 0x05, 0x10, 0xaa, 0x00}),
         R"({"model":"TFA-Drop","id":"abcde","battery_ok":1,"rain_mm":6.604,"mic":"CHECKSUM"})"},
        {165, times(row(inv({0x09, 0x16, 0x10, 0x07, 0x49}), 41), 2), ""},
        {182, marbella({0xaa, 0x2d, 0xd4, 0x68, 0x3f, 0x16, 0x0a, 0x31, 0x9a, 0xaa}),
         R"({"model":"TFA-Marbella","id":"683f16","counter":5,"battery_ok":1,"temperature_C":39.300,"mic":"CRC"})"},
        {232, row({0xaa, 0xaa, 0x5c, 0x28, 0xa0, 0xff, 0xce, 0x69}),
         R"({"model":"TFA-141504v2","battery_ok":1,"probe_fail":0,"temperature_C":20.000,"mic":"CRC"})"},
        {232, row({0xaa, 0xaa, 0x5c, 0x29, 0x00, 0xff, 0x8c, 0x9d}), ""},
        {232, row({0xaa, 0xaa, 0x5c, 0x27, 0x00, 0xff, 0xb7, 0x91}), R"({"model":"TFA-141504v2","battery_ok":1,"probe_fail":1,"mic":"CRC"})"},
        {347, idPlus(30, {0xa0, 0x11, 0x22, 0x33, 0x00, 0x07, 0x00, 0xe7, 0x00, 0xc2, 0x01, 0, 0, 0xe6, 0x00, 0xc1, 0x01, 0, 0, 0xf6, 0x07, 0xc0, 0x01}), ""},
        {347, idPlus(30, {0xa6, 0x11, 0x22, 0x33, 0x0a, 0x07, 0x01, 0xe7, 0x00, 0xc2, 0x01}), ""},
        {347, idPlus(30, {0xa3, 0x11, 0x22, 0x33, 0x00, 0x07, 0x00, 0xe7, 0x00, 0xf6, 0x07}), ""},
        {347, idPlus(36, {0xa4, 0x11, 0x22, 0x33, 0x00, 0x07, 0x00, 0xe7, 0x00, 0xc2, 0x01, 0xf6, 0x0f}), ""},
        {347, idPlus(24, {0xa5, 0x11, 0x22, 0x33, 0x00, 0x07, 0x00, 0xe7, 0x00}), ""},
        {367, wind(), ""},

        {84, times(row({0xdb, 0x41, 0x57, 0xc2, 0x80}, 33), 2), R"({"model":"Thermopro-TP11","id":3508,"temperature_C":14.300,"mic":"CRC"})"},
        {97, times(row({0x38, 0x73, 0x21, 0xbb, 0x81, 0x80}, 41), 2),
         R"({"model":"Thermopro-TP12","id":56,"temperature_1_C":42.700,"temperature_2_C":24.300,"mic":"CRC"})"},
        {162, times(row({0x95, 0xa1, 0x0e, 0xb3, 0x70}, 36), 4),
         R"({"model":"Thermopro-TX2","subtype":9,"id":90,"channel":2,"battery_ok":1,"temperature_C":23.500,"humidity":55,"button":0})"},
        {192, times(row(inv({0x6f, 0x3a, 0xfa, 0xfa, 0xf8, 0xaf})), 3), ""},
        {192, times(row(inv({0x23, 0x03, 0xfc, 0x4d, 0xfc, 0xb7})), 3), ""},
        {231, govee2021({0x23, 0x03, 0x30, 0x00}), ""},
        {231, govee2021({0x23, 0x03, 0x31, 0x4d}), ""},
        {231, govee2021({0x23, 0x03, 0x32, 0x02}), ""},
        {245, times(row({0x95, 0x00, 0xff, 0xe0, 0xa0, 0x00}, 45), 4),
         R"({"model":"Thermopro-TX2C","id":80,"channel":1,"battery_ok":1,"temperature_C":-0.200,"button":0})"},
        {256, row({0xd2, 0xaa, 0x2d, 0xd4, 0x28, 0x02, 0x06, 0x26, 0x00, 0x00, 0x28, 0x02, 0x11, 0x07, 0x00, 0x00, 0xa2, 0x90, 0x6d, 0x70, 0xa7}, 240), ""},
        {259, synced({0x08, 0x2f, 0x2e, 0xfe, 0xdd, 0xed, 0xde, 0xdd, 0xe8}), ""},
        {267, synced({0x77, 0x2c, 0x2e, 0xce, 0xaa, 0x4f, 0x3e, 0xdd, 0xea, 0xa4, 0xd7, 0xb2}), ""},
        {278, synced({0xe8, 0x00, 0x29, 0x30, 0x17, 0xaa, 0x55, 0xaa, 0x83}), ""},
        {278, synced({0x25, 0x20, 0x2c, 0xa0, 0x0d, 0xaa, 0x55, 0xaa, 0xbb}), ""},
        {294, spike({0x5c, 0x50, 0x2e, 0xe3, 0x1f, 0x00, 0x2c}), ""},
        {294, spike({0x5c, 0x00, 0x2e, 0xe3, 0x1f, 0xc0, 0x02}), ""},
        {297, synced({0x01, 0x1e, 0xd6, 0x03, 0x6c, 0xaa, 0x14, 0xff}),
         R"({"model":"ThermoPro-TP211B","id":"011ed6","battery_ok":1,"temperature_C":37.600,"mic":"CHECKSUM"})"},
        {297, synced({0x01, 0x1e, 0xd6, 0x02, 0xfa, 0xaa, 0xc4, 0x1e}), ""},
    };
}

}  // namespace dev06
