// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch01 devices as code text, with the record each must give (empty: any record).
#pragma once
#include "dect2/sensors/subghz_check.h"
#include <initializer_list>
#include <string>
#include <vector>

namespace dev01 {
using namespace dect2::subghz;
using B = std::vector<uint8_t>;

struct Frame { unsigned num; std::string code, json; };

inline std::string row(const B& b, unsigned bits = 0, bool invert = false) {
    if (!bits) bits = (unsigned)b.size() * 8;
    std::string s = "{" + std::to_string(bits) + "}";
    for (unsigned i = 0; i < (bits + 3) / 4; i++) {
        unsigned v = i / 2 < b.size() ? b[i / 2] : 0;
        if (invert) v ^= 0xff;
        s += "0123456789abcdef"[(i & 1 ? v : v >> 4) & 15];
    }
    return s;
}
inline std::string times(const std::string& s, int n) {
    std::string o;
    while (n--) o += s;
    return o;
}
inline B sum(B b) { b.push_back((uint8_t)sumBytes(b.data(), b.size())); return b; }
inline B crc31(B b) { b.push_back(crc8(b.data(), b.size(), 0x31, 0)); return b; }
// TXR message: sets the parity bit (bit 7 of b2), appends the sum, sends inverted
inline std::string txr(B b) {
    if (parityBytes(b.data() + 2, b.size() - 2)) b[2] ^= 0x80;
    return row(sum(b), 0, true);
}
inline B lsbFirst(B b) { reverseBuffer(b.data(), b.size()); return b; }
inline B fridge(B m, B prefix = {}) {
    m.push_back(crc8Reflected(m.data(), 4, 0x07, 0));
    prefix.insert(prefix.end(), m.begin(), m.end());
    return lsbFirst(prefix);
}
inline std::string view(const B& msg, unsigned bits) {
    B b = {0xd2, 0xaa, 0x2d, 0xd4};
    b.insert(b.end(), msg.begin(), msg.end());
    b.resize(bits / 8 + 1, 0);
    return row(b, bits);
}
inline std::string nibbleText(const std::vector<int>& d) {
    std::string o = "{" + std::to_string(d.size() * 4) + "}";
    for (const int v : d) o += "0123456789abcdef"[v & 15];
    return o;
}
inline std::string ws7000(std::vector<int> d) {
    int x = 0, s = 5;
    for (const int v : d) { x ^= v; s += v; }
    d.push_back(x);
    d.push_back((s + x) & 15);
    Row out;
    out.pushBits(1, 11);
    for (const int v : d) {
        out.pushBits(reverseNibbles((uint8_t)v), 4);
        out.push(1);
    }
    return "{" + std::to_string(out.size()) + "}" + out.hex();
}
inline std::string ws2310(int first, std::initializer_list<int> rest) {   // rest: N2..N9
    std::vector<int> d = {0, first};
    d.insert(d.end(), rest.begin(), rest.end());
    d.push_back(~d[7] & 15);
    d.push_back(~d[8] & 15);
    int ones = (d[2] >> 2) & 1;   // bit 9
    for (int k = 27; k <= 39; k++) ones += (d[k / 4] >> (3 - k % 4)) & 1;
    if (!(ones & 1)) d[2] ^= 4;
    int s = 0;
    for (const int v : d) s += v;
    d.push_back(s & 15);
    return nibbleText(d);
}

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    auto add = [&](unsigned num, std::string code, std::string json = "") { f.push_back({num, std::move(code), std::move(json)}); };

    add(10, times(row({0x42, 0x01, 0x23, 0, 0}), 16), R"({"model":"Acurite-Rain","id":66,"rain_mm":145.500})");
    add(11, row(sum({0xc5, 0x2f, 0xf6, 55})), R"({"model":"Acurite-609TXC","id":197,"battery_ok":1,"temperature_C":-1.000,"humidity":55,"status":2,"mic":"CHECKSUM"})");

    add(40, txr({0xd2, 0x34, 0x44, 45, 9, 0x3f}), R"({"model":"Acurite-Tower","id":4660,"channel":"A","battery_ok":1,"temperature_C":21.500,"humidity":45,"mic":"CHECKSUM"})");
    add(40, txr({0xd2, 0x34, 0x41, 0x10, 0, 0}), R"({"model":"Acurite-Leak","id":4660,"channel":"A","battery_ok":1,"leak_detected":1,"mic":"CHECKSUM"})");
    add(40, txr({0x92, 0x34, 0x48, 13, 0x48}), R"({"model":"Acurite-515","id":4660,"channel":"BR","battery_ok":1,"temperature_F":25.600,"mic":"CHECKSUM"})");
    add(40, txr({0xc1, 0x23, 0x71, 5, 0x36, 1, 2}), R"({"model":"Acurite-5n1","message_type":49,"id":291,"channel":"A","sequence_num":0,"battery_ok":1,"wind_avg_km_h":36.598,"wind_dir_deg":0.000,"rain_in":1.300,"mic":"CHECKSUM"})");
    add(40, txr({0xc1, 0x23, 0x78, 0, 0x08, 0x4c, 60}), R"({"model":"Acurite-5n1","message_type":56,"id":291,"channel":"A","sequence_num":0,"battery_ok":1,"wind_avg_km_h":0.000,"temperature_F":70.000,"humidity":60,"mic":"CHECKSUM"})");
    add(40, txr({0x12, 0x34, 0x70, 0, 0, 0, 100}), R"({"model":"Acurite-Rain899","id":4660,"channel":0,"battery_ok":1,"rain_mm":25.400,"mic":"CHECKSUM"})");
    add(40, txr({0xc1, 0x23, 0x60, 50, 13, 0x48, 7}));                     // 3-n-1
    add(40, txr({0xc0, 0x77, 0x6f, 40, 0x4d, 0x48, 3, 0x4a}));             // lightning
    add(40, txr({0xc0, 0x77, 0x45, 5, 0x08, 0x4c, 60}));                   // Atlas
    add(40, txr({0xc0, 0x77, 0x46, 5, 0x05, 0x28, 22}));
    add(40, txr({0xc0, 0x77, 0x47, 5, 0x07, 3, 20}));
    add(40, txr({0xc0, 0x77, 0x65, 5, 0x08, 0x4c, 60, 2, 0x45}));
    add(40, txr({0xc1, 0x23, 0x7b, 6, 0x48, 0x4c, 60, 0, 0}));             // Optimus
    add(40, txr({0xc1, 0x23, 0x7a, 6, 0x45, 1, 22, 0, 0}));

    add(41, row(fridge({0x85, 0x12, 0x34, 0x01})), R"({"model":"Acurite-986","id":4660,"channel":"2F","battery_ok":1,"temperature_F":-5.000,"status":0,"mic":"CRC"})");
    add(326, row(fridge({38, 0x12, 0x34, 0x02}, {0xaa, 0x55})), R"({"model":"Acurite-985","id":4660,"channel":"1R","battery_ok":0,"temperature_F":38.000,"status":2,"mic":"CRC"})");
    {
        B b = {0x5a, 0x90, 0xd7};
        b.push_back(lfsrDigest8(b.data(), 3, 0x98, 0xf1));
        add(55, times(row(b), 6), R"({"model":"Acurite-606TX","id":90,"channel":2,"battery_ok":1,"button":0,"temperature_C":21.500,"mic":"CHECKSUM"})");
    }
    add(163, times(row({0x23, 0x12, 0xcb, 0}, 25), 5), R"({"model":"Acurite-590TX","id":34,"channel":1,"battery_ok":1,"temperature_C":21.500,"mic":"PARITY"})");
    {
        B b = {0x01, 0x02, 0x41, 0x03, 0x4c, 0x73, 0x0b, 0x44, 0xc9};
        const uint16_t c = crc16Lsb(b.data(), 9, 0x00b2, 0x00d0);   // appended low byte first the remainder becomes zero
        b.push_back((uint8_t)c);
        b.push_back((uint8_t)(c >> 8));
        add(74, times(row(b, 88, true), 3));
    }
    add(197, row(lsbFirst(sum({0x42, 0x03, 0x09, 0xc4, 0x1b, 0x58})), 56, true), R"({"model":"Acurite-01185M","id":66,"channel":3,"battery_ok":1,"temperature_1_F":160.000,"mic":"CHECKSUM"})");

    add(8, nibbleText({0, 0xa, 0, 6, 0xb, 7, 1, 5, 7, 1, 0xa + 6 + 0xb + 7 + 1 + 5 + 7 + 1}), R"({"model":"LaCrosse-TX","id":53,"temperature_C":21.500,"mic":"PARITY"})");
    {
        B b = {0x5a, 0x12, 0xcb, 45};
        b.push_back(lfsrDigest8Reflect(b.data(), 4, 0x31, 0xf4));
        add(73, times(row(b, 40, true), 12), R"({"model":"LaCrosse-TX141THBv2","id":90,"channel":1,"battery_ok":1,"temperature_C":21.500,"humidity":45,"test":"No","mic":"CRC"})");
    }
    add(73, times(row({0x5a, 0x92, 0xcb, 0}, 32, true), 12), R"({"model":"LaCrosse-TX141B","id":90,"temperature_C":21.500,"battery_ok":1,"test":"No"})");
    add(73, times(row({0x5a, 0x92, 0xcb, 0, 0}, 33, true), 12), R"({"model":"LaCrosse-TX141Bv3","id":90,"channel":1,"battery_ok":1,"temperature_C":21.500,"test":"No"})");
    add(73, times(row({0x5a, 0x92, 0xcb, 0, 0}, 37, true), 12), R"({"model":"LaCrosse-TX141Bv2","id":90,"channel":1,"temperature_C":21.500,"battery_ok":1,"test":"No"})");
    add(73, times(row(crc31({0x09, 0x23, 0x45, 0x12, 0x00, 0x70, 0xb4}), 65, true), 4), R"({"model":"LaCrosse-TX141W","id":74565,"channel":1,"battery_ok":1,"wind_avg_km_h":0.700,"wind_dir_deg":180,"test":0,"mic":"CRC"})");

    add(171, view(crc31({0x12, 0x34, 0x56, 0x06, 0x26, 0x70, 0x2d}), 200), R"({"model":"LaCrosse-TH3","id":1193046,"battery_ok":1,"seq":3,"temperature_C":21.500,"humidity":45,"mic":"CRC"})");
    const B it = {0xaa, 0x2d, 0xd4, 0x92, 0x84, 0x48, 0x6a, 0xec};
    add(76, row(it), R"({"model":"LaCrosse-TX29IT","id":10,"battery_ok":1,"newbattery":0,"temperature_C":4.800,"mic":"CRC"})");
    add(75, row(it), R"({"model":"LaCrosse-TX35DTHIT","id":10,"battery_ok":1,"newbattery":0,"temperature_C":4.800,"mic":"CRC"})");
    add(166, view(crc31({0x12, 0x34, 0x56, 0x02, 0x26, 0x70, 0x2d, 0x07, 0xf0, 0xb4}), 270), R"({"model":"LaCrosse-BreezePro","id":1193046,"seq":1,"flags":0,"temperature_C":21.500,"humidity":45,"wind_avg_km_h":12.700,"wind_dir_deg":180,"mic":"CRC"})");
    add(175, view({0x72, 0xb9, 0xf2, 0x06, 0x01, 0xaa, 0x25, 0x01, 0xaa, 0x25, 0x06}, 200), R"({"model":"LaCrosse-R3","id":7518706,"battery_ok":1,"seq":3,"rain_mm":73.250,"rain2_mm":73.250,"mic":"CRC"})");
    add(175, view({0x0f, 0xb2, 0x20, 0x0e, 0xaa, 0xaa, 0xaa, 0x07, 0xfa, 0xaa, 0xfe}, 200), R"({"model":"LaCrosse-W1","id":1028640,"battery_ok":1,"seq":7,"wind_avg_km_h":12.700,"mic":"CRC"})");
    add(175, view(crc31({0x72, 0xb9, 0xf2, 0x06, 0x01, 0xaa, 0x25}), 200), R"({"model":"LaCrosse-R1","id":7518706,"battery_ok":1,"seq":3,"rain_mm":73.250,"mic":"CRC"})");

    add(124, ws7000({1, 0xa, 5, 1, 2, 0, 5, 4}), R"({"model":"LaCrosse-WS700022","id":18,"channel":2,"temperature_C":-21.500,"humidity":45,"mic":"CHECKSUM"})");
    add(124, ws7000({3, 1, 7, 2, 1, 0, 8, 6}), R"({"model":"LaCrosse-WS700015","id":49,"channel":1,"wind_avg_km_h":12.700,"wind_dir_deg":180.000,"wind_dev_deg":45.000,"mic":"CHECKSUM"})");
    add(124, ws7000({4, 1, 5, 1, 2, 0, 5, 4, 3, 1, 8}));
    add(124, ws7000({5, 1, 3, 2, 1, 2, 5, 4, 0}));

    add(34, ws2310(9, {0, 3, 5, 0, 0, 5, 1, 5}), R"({"model":"LaCrosse-WS2310","id":53,"temperature_C":21.500})");
    add(34, ws2310(6, {3, 3, 5, 0, 0, 7, 0xf, 8}), R"({"model":"LaCrosse-WS3600","id":53,"wind_avg_m_s":12.700,"wind_dir_deg":180.000})");
    return f;
}

}  // namespace dev01
