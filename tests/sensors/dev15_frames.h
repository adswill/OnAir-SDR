// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch15 devices as code text, with pieces each record must hold.
#pragma once
#include "dect2/sensors/subghz_check.h"
#include <initializer_list>
#include <string>
#include <vector>

namespace dev15 {
using namespace dect2::subghz;
using B = std::vector<uint8_t>;

struct Frame { unsigned num; std::string code; std::vector<std::string> has; };

// a string of '0' and '1'
inline std::string bits(const B& b) {
    std::string s;
    for (const uint8_t v : b)
        for (int k = 7; k >= 0; k--) s += (v >> k) & 1 ? '1' : '0';
    return s;
}
inline std::string flip(std::string s) {
    for (char& c : s) c = c == '1' ? '0' : '1';
    return s;
}
inline std::string code(const std::string& s) {
    std::string o = "{" + std::to_string(s.size()) + "}";
    for (size_t i = 0; i < s.size(); i += 4) {
        unsigned v = 0;
        for (size_t k = 0; k < 4; k++) v = v << 1 | (i + k < s.size() && s[i + k] == '1' ? 1u : 0u);
        o += "0123456789abcdef"[v];
    }
    return o;
}
inline B join(B a, const B& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}
inline B crcBe(B b, uint16_t poly, uint16_t init, size_t from = 0) {
    const uint16_t c = crc16(b.data() + from, b.size() - from, poly, init);
    b.push_back((uint8_t)(c >> 8));
    b.push_back((uint8_t)c);
    return b;
}

inline std::string rfx(B b) {
    unsigned s = 0;
    for (const uint8_t v : b) s += (v >> 4) + (v & 15u);
    b.back() = (uint8_t)(b.back() | ((15u - s) & 15u));
    return code(bits(b));
}

inline std::string badger(const B& m) {
    static const unsigned symbols[16] = {0x16, 0x0d, 0x0e, 0x0b, 0x1c, 0x19, 0x1a, 0x13, 0x2c, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29};
    B b = m;
    const uint16_t c = (uint16_t)(crc16(b.data(), b.size(), 0x3d65, 0) ^ 0xffff);
    b.push_back((uint8_t)(c >> 8));
    b.push_back((uint8_t)c);
    std::string s = bits({0x55, 0x55, 0x54, 0x3d});
    for (const uint8_t v : b) {
        s += bits({(uint8_t)(symbols[v >> 4] << 2)}).substr(0, 6);
        s += bits({(uint8_t)(symbols[v & 15] << 2)}).substr(0, 6);
    }
    return code(s);
}

// whitens a frame given as it looks after de-whitening
inline std::string apatorSend(B frame) {
    whitenIbm(frame.data(), frame.size());
    return code(bits(join({0xaa, 0xaa, 0x69, 0x9a}, frame)));
}
// plain payload: its nibbles are replaced by their codes
inline std::string apator(const B& payload) {
    static const unsigned plain[16] = {0x0, 0x7, 0xf, 0x9, 0xe, 0xd, 0x3, 0x4, 0x2, 0x6, 0xc, 0xb, 0x1, 0x8, 0xa, 0x5};
    B f = {(uint8_t)payload.size()};
    for (const uint8_t v : payload) {
        unsigned hi = 0, lo = 0;
        for (unsigned i = 0; i < 16; i++) {
            if (plain[i] == (unsigned)(v >> 4)) hi = i;
            if (plain[i] == (v & 15u)) lo = i;
        }
        f.push_back((uint8_t)(hi << 4 | lo));
    }
    return apatorSend(crcBe(f, 0x8005, 0xffff));
}

inline std::string uart(const B& b) {
    std::string s = bits({0xaa, 0xaa, 0x00, 0x5f, 0xf0}).substr(0, 36);
    for (const uint8_t v : b) {
        s += '0';
        for (int k = 0; k < 8; k++) s += (v >> k) & 1 ? '1' : '0';
        s += '1';
    }
    return code(s);
}
// m: a Gridstream frame with a two byte length, without its CRC
inline std::string grid(const B& m, uint16_t init) { return uart(crcBe(m, 0x1021, init, 4)); }

inline B withCrc32(B b) {
    uint32_t c = 0xffffffffu;
    for (const uint8_t v : b) {
        c ^= (uint32_t)v << 24;
        for (int k = 0; k < 8; k++) c = c & 0x80000000u ? c << 1 ^ 0x04c11db7u : c << 1;
    }
    for (int k = 24; k >= 0; k -= 8) b.push_back((uint8_t)(c >> k));
    return b;
}
inline std::string spring(const B& payload, uint8_t seed) {
    B p = withCrc32(payload);
    uint8_t reg = seed;
    for (uint8_t& v : p)
        for (int k = 7; k >= 0; k--) {
            v = (uint8_t)(v ^ ((reg >> 7) << k));
            reg = (uint8_t)(reg << 1 | parity8((uint8_t)(reg & 0x8e)));
        }
    const B f = join({0x05, (uint8_t)(payload.size() >> 8), (uint8_t)payload.size()}, p);
    return code(bits({0xaa, 0xaa, 0x18, 0xbf}).substr(0, 31) + flip(bits(f)));
}

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    auto add = [&](unsigned num, std::string c, std::vector<std::string> has) { f.push_back({num, std::move(c), std::move(has)}); };

    add(334, rfx({0x12, 0xe2, 0x30, 0x39, 0x01, 0x00}), {"\"RfxMeter\"", "\"id\":18", "\"msg_value\":77881"});
    add(223, badger({0x40, 0xe2, 0x01, 0x05, 0x39, 0x30, 0x00, 0x02}), {"\"id\":123456", "\"volume_gal\":12345"});

    const B orion = {0xeb, 0xe1, 0x1d, 0x9a, 0xed, 0x6d, 0x4a, 0x4d, 0xe8, 0x71, 0x93, 0x3a, 0x78, 0x23, 0x57, 0x0a, 0xae, 0xce, 0x2d, 0xd8, 0x7d, 0x3f, 0x4e};
    for (const unsigned num : {282u, 290u})
        add(num, code(bits(join({0xaa, 0xaa, 0xec, 0x62, 0xec, 0x62}, orion))), {"\"id\":40466920", "\"ME or SE\""});

    add(296, apatorSend({0x11, 0x23, 0x43, 0x41, 0x63, 0x85, 0x0e, 0x31, 0x6e, 0xb0, 0x0d, 0x0f, 0x08, 0x6e, 0x67, 0xcb, 0xa3, 0xc0, 0xeb, 0x34}),
        {"\"id\":31976953", "\"current_heating\":517", "\"last_yr_heating\":2605", "\"date\":\"2026-01-26\""});
    // id 12345678, 1234.567 m3
    add(277, apator({0x4e, 0x61, 0xbc, 0x30, 0x38, 0xb4, 0x96, 0x00, 0, 0, 0, 0, 0, 0, 0, 0x3a, 0x34, 0, 0}),
        {"\"id\":12345678", "\"volume_m3\":1234.567", "\"date\":\"2026-01-26\""});

    // 2026-03-04T05:06:07
    const B flow = {0x15, 0x01, 0x40, 0xe2, 0x01, 0x00, 0x00, 0x87, 0x51, 0xc8, 0x68, 0x87, 0xd6, 0x12, 0x03, 0x02, 0, 0, 0, 0, 0, 0};
    add(237, code(bits(join({0xaa, 0xaa, 0xd3, 0x91, 0xd3, 0x91}, crcBe(flow, 0x8005, 0xffff)))),
        {"\"id\":123456", "\"volume_m3\":1234.567", "\"device_time\":\"2026-03-04T05:06:07\""});

    const B g55 = {0x2a, 0x55, 0x00, 0x1a, 0x30, 1, 2, 3, 4, 5, 6, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0, 0x00, 0x01, 0x51, 0x80, 0, 0, 0xde, 0xad, 0xbe, 0xef};
    for (const unsigned num : {271u, 272u, 273u})
        add(num, grid(g55, 0x5fd6), {"\"networkID\":\"5fd6\"", "\"provider\":\"Oncor\"", "\"id\":\"deadbeef\"", "\"uptime\":86400"});
    B gd5 = {0x2a, 0xd5, 0x00, 0x47, 0x31};
    for (int i = 5; i < 73; i++) gd5.push_back((uint8_t)i);
    add(271, grid(gd5, 0x142a), {"\"id\":\"090a0b0c\"", "\"destaddress\":\"05060708\""});
    add(271, uart({0x2a, 0xd2, 0x05, 0x52, 1, 2, 3, 4}), {"\"encrypted\":1"});

    // the described example: six uid bytes, payload, check
    const B arad = {0x3e, 0x69, 0x0a, 0xec, 0x7a, 0xc8, 0x4b, 0x47, 0xf7, 0x2e, 0x00, 0x40, 0x5f, 0x25, 0x00, 0x00, 0x0c, 0x9e, 0xc5, 0xcb, 0x55, 0x38, 0xf8};
    add(260, code(flip(bits(arad))), {"\"id\":\"03077959-00\"", "\"uid\":\"3e690aec7ac8\"", "\"volume\":95.670", "\"corrections\":0"});
    B bad = arad;
    bad[8] ^= 0x10;
    bad[12] ^= 0x01;
    add(260, code(flip(bits(bad))), {"\"volume\":95.670", "\"corrections\":2"});

    // data frame: destination, sequence, priorities, one route, a nested header, closing check
    const B head = {0x01, 0, 1, 2, 3, 4, 5, 6, 7, 0x02, 0x02, 0x84, 0x05, 0x01, 0x03, 0x20, 0x50, 0x07, 0x80, 0x2c};
    B route(44, 0);
    route[0] = 0x21;
    route[1] = 16;
    route[27] = 0x09;
    route[28] = 1;
    route[33] = 100;
    route[35] = 7;
    route[43] = 0x0a;
    const B mesh = join(join(head, route), {0x88, 0x02, 0x00, 0x80, 0x03, 0x00});
    add(383, spring(withCrc32(mesh), 0x5a),
        {"\"dst_id\":\"0001020304050607\"", "\"seed\":\"5a\"", "\"link\":\"data\"", "\"seq_num\":5", "hop<=16 cost=100/7", "D6/0:ok"});
    // IPv6 with UDP to port 648
    B ip = {0x06, 0, 0, 0, 0x60, 0, 0, 0, 0x00, 0x0e, 17, 64};
    for (int i = 0; i < 32; i++) ip.push_back((uint8_t)i);
    ip = join(ip, {0x04, 0x00, 0x02, 0x88, 0x00, 0x0e, 0x00, 0x00, 1, 2, 3, 4, 0x00, 0x2a});
    add(383, spring(join({0x02, 8, 7, 6, 5, 4, 3, 2, 1, 0x80, (uint8_t)ip.size()}, ip), 0x01),
        {"\"link\":\"broadcast\"", "1024->648 len=14 cksum=bad mgmt_len=42"});
    return f;
}

}  // namespace dev15
