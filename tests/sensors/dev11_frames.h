// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the tyre pressure devices of batches 11 and 12 as code text, with the record each must give (empty: any record).
#pragma once
#include "dect2/sensors/subghz_check.h"
#include <string>
#include <vector>

namespace dev11 {
using namespace dect2::subghz;
using B = std::vector<uint8_t>;

struct Frame { unsigned num; std::string code, json; };

// bit strings of '0' and '1'
inline std::string num(uint32_t v, int n) {
    std::string s;
    while (n--) s += (v >> n) & 1 ? '1' : '0';
    return s;
}
inline std::string bits(const B& b) {
    std::string s;
    for (const uint8_t v : b) s += num(v, 8);
    return s;
}
inline B pack(const std::string& s) {
    B b((s.size() + 7) / 8, 0);
    for (size_t i = 0; i < s.size(); i++) if (s[i] == '1') b[i / 8] |= (uint8_t)(0x80 >> (i & 7));
    return b;
}
inline std::string inv(std::string s) {
    for (char& c : s) c = c == '1' ? '0' : '1';
    return s;
}
inline std::string mc(const std::string& d) {
    std::string s;
    for (const char c : d) s += c == '1' ? "01" : "10";
    return s;
}
// head followed by d in differential Manchester, starting from the level of head's last bit
inline std::string dmc(const std::string& head, const std::string& d) {
    std::string s = head;
    char level = head.back();
    for (const char c : d) {
        level = level == '1' ? '0' : '1';
        s += level;
        if (c == '0') level = level == '1' ? '0' : '1';
        s += level;
    }
    return s;
}
inline std::string row(const std::string& s) {
    std::string o = "{" + std::to_string(s.size()) + "}";
    for (size_t i = 0; i < s.size(); i += 4) {
        int v = 0;
        for (size_t k = 0; k < 4; k++) v = v * 2 + (i + k < s.size() && s[i + k] == '1');
        o += "0123456789abcdef"[v];
    }
    return o;
}
inline B add8(B b, uint8_t poly, uint8_t init) { b.push_back(crc8(b.data(), b.size(), poly, init)); return b; }
inline B add16(B b, uint16_t init) {
    const uint16_t c = crc16(b.data(), b.size(), 0x1021, init);
    b.push_back((uint8_t)(c >> 8));
    b.push_back((uint8_t)c);
    return b;
}

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    auto add = [&](unsigned n, const std::string& code, const std::string& json) { f.push_back({n, code, json}); };

    // ---- batch 11
    add(362, row(bits({0x99, 0xaa, 0x5a, 0x6a, 0x9a}) + "1010" + mc(bits({0x35, 0x15, 0x70, 0x10, 0x20, 0x30, 0x9a, 0x35}))),
        R"({"model":"Jansite-TY588","type":"TPMS","pressure_kPa":280.000,"temperature_C":21.000,"code":"3515701020309a","mic":"CHECKSUM"})");

    B jeep = {0xd1, 0x12, 0x34, 0x56, 0x78, 0x21, 0x64, 0x48, 0x07};
    jeep.push_back(xorBytes(jeep.data() + 1, 8));
    add(380, row(inv(bits({0xaa, 0xa9}) + mc(bits(jeep))) + "00"),
        R"({"model":"Jeep","type":"TPMS","id":"12345678","state":"d1","flags":2,"repeat":1,"pressure_kPa":272.800,"temperature_C":22.000,"maybe_battery":7,"mic":"CHECKSUM"})");

    // the check byte must end in three zeros: the last eight bits of the eight bytes are varied until it does
    const std::string kiaHead = num(0xf, 4) + num(170, 8) + num(72, 8) + num(0x12345678, 32) + num(0x4, 4);
    B kiaB;
    for (unsigned v = 0; v < 256; v++) {
        kiaB = pack(kiaHead + num(v, 8));
        if (!(crc8(kiaB.data(), 8, 0x07, 0x76) & 7)) break;
    }
    add(226, row(bits({0xed, 0x71}) + mc(bits(kiaB) + num(crc8(kiaB.data(), 8, 0x07, 0x76) >> 3, 5))), "");

    B merc = add8({0x83, 0x12, 0x34, 0x56, 0x78, 0x6e, 0x48, 0x45, 0x02}, 0x2f, 0xaa);
    add(365, row("000000000010" + bits(merc)),
        R"({"model":"MercedesBenz-Sprinter","type":"TPMS","id":"12345678","pressure_PSI":40.000,"temperature_C":21.000,"counter":5,"flags1":2,"flags2":2,"mic":"CRC"})");

    std::string nis;
    for (unsigned v = 0; v < 4; v++) {
        nis = num(2, 3) + num(0xabcdef, 24) + num(140, 8) + num(v, 2);
        const B b = pack(nis);
        unsigned s = 0;
        for (int i = 0; i < 4; i++) s += (b[i] >> 7) + (b[i] >> 5) + (b[i] >> 3) + (b[i] >> 1) + ((2u * b[i]) & 0xff);
        s += (b[4] >> 7) + (b[4] >> 5) + (b[4] >> 3);
        if ((s & 3) == 3) break;
    }
    add(248, row(num(0xf, 4) + num(0x5555555e, 32) + mc(inv(nis)) + "000"), "");

    std::string pmv = num(0x1234567, 28) + "010010" + num(140, 8) + num(140 ^ 255, 8) + num(61, 8);
    const B pmvPad = pack("000000" + pmv);
    pmv += num(crc8(pmvPad.data(), 8, 0x13, 0), 8) + "0";
    add(110, row(dmc("111110", pmv)),
        R"({"model":"PMV-107J","type":"TPMS","id":"01234567","status":18,"battery_ok":1,"counter":2,"rapid_change":1,"failed":"OK","pressure_kPa":248.000,"temperature_C":21.000,"mic":"CRC"})");

    add(203, row(dmc(num(0x33332, 20), bits(add16({0x12, 0x34, 0x56, 0x78, 0x8d, 0x3d, 0x00, 0x05}, 0xffff)))),
        R"({"model":"Porsche","type":"TPMS","id":"12345678","pressure_kPa":252.000,"temperature_C":21.000,"flags":5,"mic":"CRC"})");

    add(90, row(inv(bits({0xaa, 0xa9}) + mc(bits(add8({0xd9, 0x40, 0x33, 0x56, 0x34, 0x12, 0xff, 0xff}, 0x07, 0))))),
        R"({"model":"Renault","type":"TPMS","id":"123456","flags":"36","pressure_kPa":240.000,"temperature_C":21.000,"mic":"CRC"})");

    B r35 = {0x12, 0x34, 0x56, 0xc0, 0xb4, 0x47, 0x0a, 0x00, 0x85};
    r35[7] = xorBytes(r35.data(), r35.size());
    add(212, row(inv(bits({0xaa, 0xa9}) + mc(bits(r35)))),
        R"({"model":"Renault-0435R","type":"TPMS","id":"123456","flags":"c0","pressure_kPa":240.000,"temperature_C":21.000,"centrifugal_acc":50.000,"mic":"CHECKSUM","has_tick":1,"tick":5})");

    // ---- batch 12
    add(321, row("0111111111111" + bits({0xfd, 0x42, 0x0b, 0x3d, 0xdc, 0x53, 0x52})), "");
    add(321, row("0111111111111" + bits({0xfd, 0x42, 0x0b, 0x3d, 0xe5, 0x54, 0x03})), "");

    const B sef = add16({0x11, 0x22, 0x33, 0x44, 0x9a, 0x00, 0x55}, 0);
    add(378, row(num(0x669996a6, 32) + mc(inv(bits(sef)))),
        R"({"model":"Sefis-M3","type":"TPMS","pressure_kPa":110.000,"temperature_C":17.000,"code":"112233449a0055","mic":"CRC"})");

    add(343, row(dmc(num(0x32b4, 16), bits({0x28, 0x3f, 0xff, 0xff, 0x00}) + num(0xfa >> 1, 7))),
        R"({"model":"SmarTire-AM","type":"TPMS","id":4194303,"pressure_kPa":0.000,"flags":0,"mic":"CRC"})");

    // status bit A, pressure, temperature, status bits B, complement of the pressure
    const B toy = add8(pack(num(0x12345678, 32) + "1" + num(156, 8) + num(61, 8) + num(3, 7) + num(156 ^ 255, 8)), 0x07, 0x80);
    add(88, row(dmc(num(0xa9e, 12).substr(0, 11), bits(toy)) + "0"),
        R"({"model":"Toyota","type":"TPMS","id":"12345678","status":131,"pressure_PSI":32.000,"temperature_C":21.000,"mic":"CRC"})");

    add(201, row(inv(bits({0xaa, 0xaa, 0xa9}) + mc("0000" + bits({0x05, 0x81, 0xb2, 0x81, 0x02, 0x30, 0x00, 0x1e, 0x9b})))),
        R"({"model":"Truck","type":"TPMS","id":"0581b281","wheel":2,"pressure_kPa":0.000,"temperature_C":30.000,"battery_ok":1,"flags":3,"mic":"CHECKSUM"})");

    // rows are at most 98 bits, so only the first two bits of the last nibble are sent
    const std::string trwBody = bits({0x5c, 0x3e, 0x52, 0x85, 0x2e, 0x61, 0x53, 0x4b, 0x0e, 0x52}) + "01";
    const std::string trwJson = R"({"model":"TRW","type":"TPMS","mode":92,"id":1045595438,"flags":6,"alert":"Pressure increase/decrease !","seq_num":1,"pressure_PSI":33.200,"temperature_C":25.000,"motion_flags":14,"motion_status":"Parked","oem_model":"OEM","mic":"CRC"})";
    add(298, row(num(0x0001, 16) + trwBody), trwJson);
    add(299, row(num(0x7fff, 16) + trwBody), trwJson);

    const B tg = add8(pack(num(0xfd5fd5f, 28) + num(0x1234567, 28) + num(0xf0, 8) + num(61, 8) + num(0x00, 8)), 0x31, 0xdd);
    add(225, row(bits(tg)),
        R"({"model":"TyreGuard400","type":"TPMS","id":"1234567","pressure_kPa":240.000,"temperature_C":21.000,"peering_request":0,"leaking":0,"ack_leaking":0,"mic":"CRC"})");

    add(60, row("1111" + bits({0xf6, 0x70, 0x3a, 0x38, 0xb2, 0x00, 0x49, 0x49})),
        R"({"model":"Schrader","type":"TPMS","flags":"67","id":"03A38B2","pressure_kPa":0.000,"temperature_C":23.000,"mic":"CRC"})");

    B eg = {0x01, 0x23, 0x45, 0x67, 0xab, 0xcd, 0xef, 0x60, 0x46};
    eg.push_back((uint8_t)sumBytes(eg.data(), eg.size()));
    add(95, row(std::string(40, '0') + bits(eg)),
        R"({"model":"Schrader-EG53MA4","type":"TPMS","flags":"01234567","id":"ABCDEF","pressure_kPa":240.000,"temperature_F":70.000,"mic":"CHECKSUM"})");

    std::string smd;
    for (unsigned c = 0; c < 4; c++) {
        smd = "1" + num(3, 3) + num(0xabcdef, 24) + num(160, 8) + num(c, 2);
        unsigned s = 0;
        for (size_t i = 0; i < 38; i += 2) s += (smd[i] == '1') * 2 + (smd[i + 1] == '1');
        if ((s & 3) == 1) break;
    }
    const std::string smdRow = row(num(0x555e, 16).substr(0, 14) + mc(inv(smd)) + std::string(6, '0'));
    add(168, smdRow, R"({"model":"Schrader-SMD3MA4","type":"TPMS","id":"ABCDEF","flags":3,"alarm":1,"pressure_PSI":32.000,"mic":"PARITY"})");
    add(352, smdRow, R"({"model":"Schrader-NIS315G3","type":"TPMS","id":"ABCDEF","flags":3,"alarm":1,"pressure_PSI":40.000,"mic":"PARITY"})");

    // the check bits are part of the span they check; the id is one for which a value fits
    for (uint32_t id = 0xabcdef; id < 0xabce00; id++) {
        const std::string head = num(2, 3) + num(id, 24) + num(240, 9);
        std::string found;
        for (unsigned c = 0; c < 4 && found.empty(); c++) {
            const std::string span = (head + num(c, 2)).substr(3, 35);
            unsigned n = 0, e = 0;
            for (size_t i = 0; i < span.size(); i++) if (span[i] == '1') { n++; if (!(i & 1)) e++; }
            if (((e + 2 * n + 3) & 3) == c) found = head + num(c, 2);
        }
        if (found.empty()) continue;
        add(328, row(num(0x7fff, 16) + found + num(71, 7)), "");
        break;
    }

    add(59, row(bits({0x00, 0x00, 0x7f, 0x3c, 0xf0, 0xd7, 0xad, 0x8e, 0xfa})),
        R"({"type":"TPMS","model":"Steelmate","id":"0xc3f0","pressure_kPa":62.500,"temperature_C":24,"battery_mV":2480,"mic":"CHECKSUM"})");
    return f;
}

}  // namespace dev11
