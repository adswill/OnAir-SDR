// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch09 devices as code text, with the record each must give, and the line code helpers for building them.
#pragma once
#include "dect2/sensors/subghz_check.h"
#include <string>
#include <vector>

namespace dev09 {
using namespace dect2::subghz;
using B = std::vector<uint8_t>;

struct Frame { unsigned num; std::string code, json; };

inline void put(Row& r, const B& b, unsigned bits = 0) {
    if (!bits) bits = (unsigned)b.size() * 8;
    for (unsigned i = 0; i < bits; i++) r.push((b[i / 8] >> (7 - i % 8)) & 1);
}
// Manchester: 1 -> 01, 0 -> 10
inline void mc(Row& r, const B& b) {
    for (unsigned i = 0; i < b.size() * 8; i++) {
        const int v = (b[i / 8] >> (7 - i % 8)) & 1;
        r.push(!v);
        r.push(v);
    }
}
// differential Manchester, continuing from the last bit already in the row
inline void dmc(Row& r, const B& b) {
    for (unsigned i = 0; i < b.size() * 8; i++) {
        const int v = (b[i / 8] >> (7 - i % 8)) & 1;
        const int first = !r.bit(r.size() - 1);
        r.push(first);
        r.push(v ? first : !first);
    }
}
// pads to `bits` with ones (they end a Manchester run), optionally complements everything
inline std::string text(Row r, unsigned bits = 0, bool invert = false) {
    while (r.size() < bits) r.push(1);
    if (invert) r.invert();
    return r.code();
}
inline std::string hex(const B& m) {
    std::string s;
    for (const uint8_t v : m) { s += "0123456789abcdef"[v >> 4]; s += "0123456789abcdef"[v & 15]; }
    return s;
}
inline B invertBytes(B b) {
    for (uint8_t& v : b) v = (uint8_t)~v;
    return b;
}
inline B add8(B b, uint8_t v) { b.push_back(v); return b; }
inline B add16(B b, uint16_t v) { b.push_back((uint8_t)(v >> 8)); b.push_back((uint8_t)v); return b; }

// sync, then the Manchester coded message; complemented on air when invert is set
inline std::string framed(const B& sync, const B& msg, unsigned bits = 0, bool invert = true) {
    Row r;
    put(r, sync);
    mc(r, msg);
    return text(r, bits, invert);
}

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    auto add = [&](unsigned num, std::string code, std::string json) { f.push_back({num, std::move(code), std::move(json)}); };

    B tg = {0x12, 0x34, 0x56, 0x78, 0xa5, 100, 75, 3};
    tg = add8(tg, xorBytes(tg.data(), tg.size()));
    add(156, framed({0xaa, 0xaa, 0xa9}, tg, 180), R"({"model":"Abarth-124Spider","type":"TPMS","id":"12345678","flags":"a5","pressure_kPa":138.000,"temperature_C":25.000,"status":3,"mic":"CHECKSUM"})");
    B q = add8(tg, 0x40);
    const uint16_t qc = crc16(q.data(), q.size(), 0x1021, 0xffff);
    q.push_back((uint8_t)qc);
    q.push_back((uint8_t)(qc >> 8));
    add(156, framed({0xaa, 0xaa, 0xa9}, q, 230), R"({"model":"Shenzhen-EGQQ85","type":"TPMS","id":"12345678","flags":"a5","pressure_kPa":300.000,"temperature_C":20.000,"status":3,"mic":"CRC"})");

    // header nibble 5, then the ten bytes
    B ap = {0x12, 0x34, 0x56, 0x78, 0x21, 0x5e, 0xfb, 150};
    ap = add8(add8(ap, crc8(ap.data(), ap.size(), 0x2f, 0xaa)), 0);
    B shifted(11, 0);
    shifted[0] = 0x50;
    for (unsigned i = 0; i < ap.size(); i++) {
        shifted[i] |= ap[i] >> 4;
        shifted[i + 1] = (uint8_t)(ap[i] << 4);
    }
    add(295, framed({0xaa, 0xaa, 0xa9}, shifted), R"j({"model":"Airpuxem-TYH11EU6ZQ","type":"TPMS","id":"12345678","position":1,"flags":2,"pressure_kPa":-6.000,"temperature_C":-5.000,"battery_V":3.000,"code":")" + hex(shifted) + R"(","mic":"CRC"})j");

    B av = {0x12, 0x34, 0x56, 0x78, 100, 72, 0x71};
    av = add8(av, crc8(av.data(), av.size(), 0x31, 0xff));
    Row avr;
    put(avr, {0xcc, 0xcc, 0xcc, 0xcd});
    dmc(avr, av);
    add(208, text(avr), R"({"model":"AVE","type":"TPMS","id":"12345678","mode":1,"pressure_kPa":235.200,"temperature_C":22.000,"battery_ok":1,"battery_pct":75,"flags":1,"mic":"CRC"})");

    // the message bits are the complement of the pairwise decode
    const B g5m = {0x03, 0x23, 0xe1, 0x36, 0xa1, 0x4a, 0x3e, 0x01, 0x6b, 0x68};
    const B g5 = add8(g5m, crc8(g5m.data(), g5m.size(), 0x2f, 0xaa));
    add(252, framed({0xaa, 0x59}, invertBytes(g5), 0, false), R"j({"model":"BMW-GEN5","type":"TPMS","brand":3,"id":"23e136a1","pressure_kPa":181.300,"temperature_C":10.000,"flags1":1,"flags2":107,"flags3":104,"msg":")" + hex(g5) + R"(","mic":"CRC"})j");
    const B am = {0x00, 0x20, 0xc0, 0x74, 0x57, 0x36, 0x4c};
    const B audi = add8(am, crc8(am.data(), am.size(), 0x2f, 0xaa));
    add(252, framed({0xaa, 0x59}, invertBytes(audi), 0, false), R"j({"model":"Audi-PressureAlert","type":"TPMS","alert":"Alert Pressure increase/decrease !","brand":0,"id":"20c07457","pressure_kPa":132.300,"temperature_C":24.000,"msg":")" + hex(audi) + R"(","mic":"CRC"})j");

    auto gen23 = [](const B& m) {
        Row r;
        put(r, {0xcc, 0xcd});
        dmc(r, m);
        return text(r);
    };
    const B m3 = {0x1c, 0x50, 0xf1, 0x75, 0x85, 0x45, 0xf8, 0x02, 0x03};
    const B g3 = add16(m3, crc16(m3.data(), m3.size(), 0x1021, 0));
    add(257, gen23(g3), R"j({"model":"BMW-GEN3","type":"TPMS","id":475066741,"uid":"475066741","pressure_kPa":225.000,"temperature_C":29.000,"flags1":248,"flags2":2,"flags3":3,"msg":")" + hex(g3) + R"(","mic":"CRC"})j");
    const B m2 = {0x78, 0x34, 0xa9, 0x7e, 0x90, 0x3c, 0x80, 0x51};
    const B g2 = add16(m2, crc16(m2.data(), m2.size(), 0x1021, 0));
    add(257, gen23(g2), R"j({"model":"BMW-GEN2","type":"TPMS","id":2016717182,"uid":"2016717182","pressure_kPa":252.500,"temperature_C":20.000,"flags1":128,"flags2":81,"msg":")" + hex(g2) + R"(","mic":"CRC"})j");

    B ci = {0xd1, 0x12, 0x34, 0x56, 0x78, 0x12, 170, 72, 9};
    ci = add8(ci, xorBytes(ci.data() + 1, ci.size() - 1));
    add(82, framed({0xaa, 0xa9}, ci, 180), R"({"model":"Citroen","type":"TPMS","id":"12345678","state":"d1","flags":1,"repeat":2,"pressure_kPa":231.880,"temperature_C":22.000,"maybe_battery":9,"mic":"CHECKSUM"})");

    Row ez;
    put(ez, {0xff, 0xff, 0x8b, 0x0d, 0x17, 0x7e, 0x8f, 0x4a, 0x10, 0x00});
    add(241, text(ez, 0, true), R"({"model":"EezTire-E618","type":"TPMS","id":"0d177e","battery_ok":1,"pressure_kPa":357.500,"temperature_C":24.000,"flags":"1000","fast_leak":1,"inflate":0,"mic":"CHECKSUM"})");

    B el = {170, 72, 0x12, 0x34, 0x56, 0x78, 0x05};
    el = add8(el, crc8(el.data(), el.size(), 0x07, 0));
    add(140, framed({0x71, 0x55}, el, 0, false), R"({"model":"Elantra2012","type":"TPMS","id":"12345678","pressure_kPa":230.000,"temperature_C":22.000,"battery_ok":1,"triggered":1,"storage":1,"flags":"5","mic":"CRC"})");
    return f;
}

}  // namespace dev09
