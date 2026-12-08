// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch16 devices as code text, with pieces each record must hold.
#pragma once
#include "dev15_frames.h"

namespace dev16 {
using namespace dect2::subghz;
using dev15::B;
using dev15::Frame;
using dev15::bits;
using dev15::code;
using dev15::flip;
using dev15::join;

// Manchester: a one is 01, a zero is 10
inline std::string mc(const std::string& s) {
    std::string o;
    for (const char c : s) o += c == '1' ? "01" : "10";
    return o;
}
inline B crc31(B b) {
    b.push_back(crc8Reflected(b.data(), b.size(), 0x31, 0));
    return b;
}
inline std::string marlec(const B& payload) {
    const B f = dev15::crcBe(join({(uint8_t)payload.size()}, payload), 0x8005, 0xffff);
    return code(bits(join({0xaa, 0xaa, 0xd3, 0x91, 0xd3, 0x91}, f)));
}
inline std::string bm5(B b) {
    b.push_back((uint8_t)sumBytes(b.data(), b.size()));
    return code(flip(bits(b)));
}
inline std::string sonic(const B& b) {
    const std::string data = bits(b);
    return code("111000" + mc(data) + std::string(2, data.back()));
}
inline std::string plus(const std::string& id1, const std::string& id2, const std::string& id3, const std::string& tail) {
    return code("1111111111110" + id1 + "10" + id2 + "10" + id3 + "10" + tail + "10");
}
// data holds bytes 1 and up without the two check bytes, as values (sent LSB first)
inline std::string norgo(const B& data) {
    unsigned s = 1, c = 0;
    for (size_t i = data.size(); i-- > 0;)
        for (int k = 7; k >= 0; k--) {
            unsigned next = s >> 1;
            if (s & 1) next ^= 0x4880;
            if (s & 0x100) next ^= 0x2080;
            for (int j = 9; j <= 14; j++)
                if (s >> j & 1) next ^= 0x4000;
            s = next;
            if (data[i] >> k & 1) c ^= s;
        }
    B f = join({0x5f}, data);
    f.push_back(xorBytes(data.data(), data.size()));
    f.push_back((uint8_t)(c >> 8));
    std::string out;
    for (const uint8_t v : f)
        for (int k = 0; k < 8; k++) out += (v >> k) & 1 ? '1' : '0';
    out.pop_back();   // the last byte has seven bits
    return code(flip(out));
}

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    auto add = [&](unsigned num, std::string c, std::vector<std::string> has) { f.push_back({num, std::move(c), std::move(has)}); };

    // bytes 1 to 29 of the message
    B sun(29, 0);
    sun[2] = 0x22;
    sun[5] = 30;
    sun[7] = 1;
    sun[16] = 0x18;
    sun[17] = 0xfc;
    sun[18] = 0x39;
    sun[19] = 0x30;
    sun[24] = 0xca;
    sun[25] = 0xd2;
    sun[26] = 0x04;
    add(188, marlec(sun), {"\"boost_time\":30", "\"heating\":-1000", "\"import_val\":12345", "\"saved_today\":1234"});
    add(188, marlec({1, 2, 3, 4, 5}), {"\"raw\":\"0102030405\""});

    add(320, "{80}aaaaaad39178554c3358", {"\"id\":\"0x78554C33\"", "\"valid_motus\":1"});

    // 12.60 V, last start 11.00 V, -5 C
    add(285, bm5({0x12, 0x34, 0x56, 0xc8, 0xa0, 0x0b, 0xc0, 0x4e, 0x00, 0x45}),
        {"\"health_pct\":100", "\"charge_pct\":80", "\"temperature_C\":-5.000", "\"battery_V\":12.600", "\"starting_V\":11.040"});

    add(235, code(bits({0x55, 0x55, 0x58}) + mc(bits({0x55, 0x58, 0xbd, 0x01, 0x56, 0x42, 0x04, 0x97}))), {"\"id\":\"5558bd01\"", "\"depth_cm\":4"});

    const std::string std1 = code("01010101010111" + mc(bits({0xa1, 0xb2, 0x88, 0x40})) + "00");
    for (const unsigned num : {81u, 83u}) add(num, std1, {"\"id\":\"a1b2\"", "\"flags\":\"80\"", "\"alarm\":1", "\"depth_cm\":64"});

    add(43, sonic(crc31({0x00, 0x12, 0x34, 0x56, 0x80, 0x69, 0x2c})), {"\"id\":\"123456\"", "\"maybetemp\":26", "\"depth_cm\":300"});

    add(234, code(bits({0xaa, 0xaa, 0xaa, 0x2d, 0xd4, 0x0e, 0x04, 0x01, 0x00, 0x25, 0x9e, 0x80, 0x4f, 0xaa, 0x60, 0x28, 0x01, 0x05, 0x03, 0x00, 0x25, 0x3d, 0x00})),
        {"\"version\":\"1.5.3.0\"", "\"depth_cm\":40", "\"status\":\"80\""});
    add(234, code(bits({0xaa, 0xaa, 0xaa, 0x2d, 0xd4, 0x0e, 0x04, 0x01, 0x53, 0xb5, 0xcb, 0x90, 0x63, 0x89, 0x80, 0x67, 0x01, 0x07, 0x03, 0x00, 0x3b, 0x30, 0x80})),
        {"\"version\":\"1.7.3.0\"", "\"depth_cm\":103"});

    // level 5, battery good
    add(359, plus("10000000", "00000000", "00000001", "10100000"), {"\"id\":\"40000001\"", "\"level\":\"5\"", "\"battery_ok\":1"});

    add(255, "{136}ffffffffffd62002884cc2c092f1201f80", {"\"Mueller-HotRod\""});

    // id 0xa7, channel 3
    add(139, norgo({0x74, 0x5a, 0x34, 0x12}), {"\"id\":167", "\"channel\":3", "\"gap\":74565"});
    add(139, norgo({0x75, 0x5a, 0x34, 0x12, 0x00, 0x00}), {"\"id\":167", "\"impulses\":74565", "\"battery_ok\":1"});
    return f;
}

}  // namespace dev16
