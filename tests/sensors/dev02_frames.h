// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch02 devices as code text, with the record each must give (empty: any record).
#pragma once
#include "dev01_frames.h"

namespace dev02 {
using namespace dev01;

inline B cat(B a, const B& b) { a.insert(a.end(), b.begin(), b.end()); return a; }
inline std::string text(const Row& r) { return "{" + std::to_string(r.size()) + "}" + r.hex(); }

// nibble sum at nibble n, low half first
inline B summed(B b, unsigned n) {
    b.resize(24, 0);
    unsigned s = 0;
    for (unsigned i = 0; i < n; i++) s += i & 1 ? b[i / 2] & 15 : b[i / 2] >> 4;
    const auto put = [&](unsigned i, unsigned v) {
        b[i / 2] = (uint8_t)(i & 1 ? (b[i / 2] & 0xf0) | v : (b[i / 2] & 0x0f) | v << 4);
    };
    put(n, s & 15);
    put(n + 1, (s >> 4) & 15);
    return b;
}
inline std::string v2(B b, unsigned n, unsigned bits) {
    b = summed(b, n);
    reverseNibbleBuffer(b.data(), b.size());
    Row out;
    for (const int v : {0x55, 0x55, 0x55, 0x55, 0x99}) out.pushBits(v, 8);
    for (unsigned i = 0; i < bits; i++) out.pushBits((b[i / 8] >> (7 - i % 8)) & 1 ? 1 : 2, 2);
    return text(out);
}
inline std::string v3(B payload, const B& lead = {0x00, 0x00, 0x00, 0x05}) {
    reverseNibbleBuffer(payload.data(), payload.size());
    return row(cat(lead, payload));
}
inline B swapped(B b) {
    for (auto& v : b) v = (uint8_t)(v << 4 | v >> 4);
    return b;
}

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    const auto add = [&](unsigned num, const std::string& code, const std::string& json = "") { f.push_back({num, code, json}); };

    const B tx22 = {0xaa, 0xaa, 0x2d, 0xd4, 0xa2, 0xa5, 0x05, 0x72, 0x10, 0x58, 0x20, 0x00, 0x38, 0x00, 0x40, 0x00, 0xfc, 0x00};
    const std::string tx22Json =
        R"({"model":"LaCrosse-TX22UIT","id":162,"flags":165,"temperature_C":17.200,"humidity":58,"rain_mm":0.000,"wind_avg_km_h":0.000,"wind_gust_km_h":0.000,"wind_dir_deg":180,"mic":"CRC"})";
    add(323, row(tx22), tx22Json);
    add(324, row(tx22, 0, true), tx22Json);
    add(323, row({0xaa, 0xaa, 0x2d, 0xd4, 0xa2, 0x82, 0x04, 0x89, 0x20, 0x1c, 0x70, 0x00}));
    add(240, row(cat({0xaa, 0xaa, 0x2d, 0xd4}, crc31({0xa2, 0xe1, 0x06, 0x53}))),
        R"({"model":"LaCrosse-TX31UIT","id":11,"battery_ok":1,"temperature_C":25.300,"mic":"CRC"})");
    add(240, row(cat({0xaa, 0xaa, 0x2d, 0xd4}, crc31({0xa2, 0xc5, 0x06, 0x53, 0x10, 0x56, 0x20, 0x12, 0x38, 0x21, 0x40, 0x33}))));
    add(206, row(cat({0xaa, 0x2d, 0xd4}, crc31({0x51, 0x80, 0x00, 0x10}))));
    add(170, row(cat({0xd2, 0xaa, 0x2d, 0xd4}, crc31({0x12, 0x34, 0x56, 0x02, 0x01, 0x20, 0xb4, 0x00, 0x30, 0x04}))));
    add(374, row(cat({0xd2, 0xaa, 0x2d, 0xd4}, crc31({0x12, 0x34, 0x56, 0x12, 0x2d, 0x50, 0x37}))));
    add(375, row(cat({0xd2, 0xaa, 0x2d, 0xd4}, sum(crc31({0x12, 0x34, 0x56, 0x12, 1, 2, 3, 4, 5, 6})))));
    add(150, row(cat({0xb4, 0x2b}, lsbFirst(crc31({0x12, 0x34, 0x06, 0x34, 55, 0x00, 0x30, 0x56})))));

    add(12, v2({0x1d, 0x20, 0x1a, 0x40, 0x43, 0x20, 0x65}, 15, 76),
        R"({"model":"Oregon-THGR122N","id":74,"channel":1,"battery_ok":1,"temperature_C":23.400,"humidity":56,"mic":"CHECKSUM"})");
    struct T { int type; unsigned sum, bits; };
    for (const T t : {T{0x1d30, 15, 68}, T{0x3d00, 17, 94}, T{0x5d60, 19, 92}, T{0x5d50, 19, 84}, T{0x2d10, 16, 80}, T{0xec40, 12, 76},
                      T{0xec40, 12, 64}, T{0x1cc3, 15, 80}, T{0xdcc3, 15, 173}, T{0x8ce3, 21, 100}, T{0xcc43, 12, 68}, T{0x5d53, 19, 92},
                      T{0xcc23, 15, 173}})
        add(12, v2({(uint8_t)(t.type >> 8), (uint8_t)t.type, 0x1a, 0x40, 0x43, 0x20, 0x65, 0x21, 0x43, 0x42}, t.sum, t.bits));
    add(12, v2({0xec, 0x70, 0x1a, 0x40, 0x40}, 12, 148));

    add(12, v3({0x19, 0x84, 0x00, 0xe0, 0x00, 0xc0, 0x00, 0x00, 0x00, 0x3d, 0x70}),
        R"({"model":"Oregon-WGR800","id":224,"channel":0,"battery_ok":1,"wind_max_m_s":0.000,"wind_avg_m_s":0.000,"wind_dir_deg":0.000,"mic":"CHECKSUM"})");
    for (const T t : {T{0xf824, 15, 0}, T{0xc844, 12, 0}, T{0xd874, 13, 0}, T{0x2914, 18, 0}}) {
        B b = summed({(uint8_t)(t.type >> 8), (uint8_t)t.type, 0x1a, 0x40, 0x43, 0x20, 0x65, 0x21, 0x43}, t.sum);
        b.resize(11);
        add(12, v3(b));
    }
    // energy monitors: the checksum is taken with the top nibble of the first byte cleared
    B cm160 = summed({0x00, 0x03, 0x12, 0x34, 0x50, 0x12, 0x34, 0x00, 0x00, 0x00, 0x00}, 22);
    cm160[0] |= 0x20;
    cm160.resize(13);
    add(12, v3(cm160));
    B cm180 = summed(swapped({0x60, 0x40, 0x12, 0x20, 0x03, 0x00, 0x10, 0x01, 0, 0, 0}), 23);
    cm180[0] = 0x26;
    cm180.resize(13);
    add(12, v3(cm180, {0x00, 0x00, 0x00}));
    B cm180i = swapped({0x52, 0x40, 0x12, 0x20, 0x03, 0x30, 0x04, 0x50, 0x05, 0x00, 0x10, 0x01, 0, 0, 0, 0, 0, 0});
    cm180i[0] = 0x25;
    add(12, v3(cm180i, {0x00, 0x00, 0x00}));
    B cm130 = swapped({0x06, 0x00, 0x42, 0x10, 0x02, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00});
    cm130[0] = 0x60;
    const uint8_t crc = crc8(cm130.data() + 1, 10, 0x07, 0);
    cm130.push_back((uint8_t)(crc << 4 | crc >> 4));
    cm130.push_back(0);
    add(12, v3(cm130, {0x00, 0x00, 0x00, 0x00}));

    add(50, row(lsbFirst({0x45, 0x34, 0x02, 0x7b})), R"({"model":"Oregon-v1","id":5,"channel":2,"battery_ok":1,"temperature_C":23.400,"mic":"CHECKSUM"})");
    Row sl;
    sl.pushBits(2, 4);
    sl.pushBits(1, 2);
    sl.pushBits(0x550ea03c, 32);
    add(54, times(text(sl), 2),
        R"({"model":"Oregon-SL109H","id":60,"channel":1,"temperature_C":23.400,"humidity":55,"status":0,"mic":"CHECKSUM"})");
    B wmr(26, 0);
    wmr[0] = 25;
    wmr[8] = 0x12;
    wmr[9] = 0x34;
    wmr[14] = 199;
    wmr[16] = 158;
    const uint16_t c = crc16(wmr.data(), wmr.size(), 0x8005, 0x1a4c);
    wmr.push_back((uint8_t)(c >> 8));
    wmr.push_back((uint8_t)c);
    add(363, row(cat({0x55, 0x2c, 0x6e, 0x2c, 0x6e}, wmr), 0, true),
        R"({"model":"Oregon-WMR500","id":4660,"temperature_C":21.000,"humidity":50,"mic":"CRC"})");
    return f;
}

}  // namespace dev02
