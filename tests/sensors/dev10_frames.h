// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch10 devices as code text, with the record each must give.
#pragma once
#include "dev09_frames.h"

namespace dev10 {
using namespace dev09;

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    auto add = [&](unsigned num, std::string code, std::string json) { f.push_back({num, std::move(code), std::move(json)}); };
    auto summed = [](const B& m) { return add8(m, (uint8_t)sumBytes(m.data(), m.size())); };

    add(89, framed({0xaa, 0xa9}, summed({0x12, 0x34, 0x56, 0x78, 0x8c, 78, 0x46}), 150), R"({"model":"Ford","type":"TPMS","id":"12345678","pressure_PSI":35.000,"temperature_C":22.000,"moving":1,"learn":0,"code":"8c4e46","unknown":"00","unknown_3":"2","mic":"CHECKSUM"})");
    add(89, framed({0xaa, 0xa9}, summed({0x12, 0x34, 0x56, 0x78, 0x04, 0x80, 0x28}), 150), R"({"model":"Ford","type":"TPMS","id":"12345678","pressure_PSI":65.000,"moving":0,"learn":1,"code":"048028","unknown":"00","unknown_3":"0","mic":"CHECKSUM"})");

    // whitened: R0 = P0 ^ 0x94, Rn = Pn ^ R(n-1)
    const B plain = {0x34, 0x21, 0xab, 0xcd, 0xef, 180, 0x22, 0x35, 0x00};
    B air = {0x25, 0x94};
    uint8_t prev = 0x94;
    for (const uint8_t p : plain) air.push_back(prev = (uint8_t)(p ^ prev));
    Row gh;
    put(gh, {0x00, 0x00});
    put(gh, air);
    add(322, text(gh), R"({"model":"Gear-Hive","type":"TPMS","id":"abcdef","counter":564,"pressure_kPa":225.000,"temperature_C":29.000,"mic":"CHECKSUM"})");

    Row gm;
    put(gm, {0, 0, 0, 0, 0, 0, 0x4c, 0x90, 0x00, 0x78, 0x49, 0x17, 0x66, 0x00, 0x53, 0x6d});
    gm.push(0);
    gm.push(0);
    add(275, gm.code(), R"({"model":"GM-Aftermarket","type":"TPMS","id":2018056038,"flags":19600,"learn_mode":1,"battery_ok":1,"pressure_kPa":0.000,"temperature_C":23.000,"mic":"CHECKSUM"})");

    B ho = {165, 72, 0x12, 0x34, 0x56, 0x78, 0xe1};
    ho = add8(ho, crc8(ho.data(), ho.size(), 0x07, 0));
    Row hr;
    put(hr, {0xda, 0xe3, 0x54}, 23);
    mc(hr, ho);
    add(381, text(hr), R"({"model":"Honda-TRW","type":"TPMS","id":"12345678","pressure_PSI":33.000,"temperature_C":22,"flags":225,"mic":"CRC"})");

    B vdo = {0x21, 0x12, 0x34, 0x56, 0x78, 0x12, 168, 72, 9};
    vdo = add8(vdo, crc8(vdo.data(), vdo.size(), 0x07, 0xaa));
    add(186, framed({0xaa, 0xaa, 0xaa, 0xa9}, vdo), R"({"model":"Hyundai-VDO","type":"TPMS","id":"12345678","state":33,"flags":1,"repeat":2,"pressure_kPa":231.000,"temperature_C":22.000,"maybe_battery":9,"mic":"CRC"})");

    // the message starts 32 bits into the preamble and is sent complemented; 160 bits at least
    auto t240 = [](const B& m) {
        Row r;
        put(r, {0xaa, 0xaa, 0xaa, 0xaa});
        mc(r, invertBytes(m));
        return text(r, 160);
    };
    add(354, t240({0x15, 0x25, 0x10, 0x20, 0x21, 0x30, 0x40, 0x15}), R"({"model":"iMars-T240","type":"TPMS","code":"15251020213040","mic":"CHECKSUM"})");
    add(355, t240({0x15, 0x25, 150, 0x80, 0x7b, 50, 90, 0x15}), R"({"model":"Jansite-TY468","type":"TPMS","temperature_C":24.000,"pressure_kPa":332.500,"code":"152596807b325a","mic":"CHECKSUM"})");

    add(123, framed({0xaa, 0xaa, 0xa9}, {0x12, 0x34, 0x56, 0x79, 130, 72, 0x5a}), R"({"model":"Jansite","type":"TPMS","id":"1234567","flags":9,"pressure_kPa":221.000,"temperature_C":22.000,"code":"1234567982485a"})");

    const B so = {0x12, 0x34, 0x56, 3, 77, 140, 0x00};
    const B sol = add16(so, crc16(so.data(), so.size(), 0x8005, 0));
    B msg = {0xdd, 0x33};
    msg.insert(msg.end(), sol.begin(), sol.end());
    add(180, framed({}, invertBytes(msg), 0, false), R"j({"model":"Jansite-Solar","type":"TPMS","id":"123456","flags":3,"pressure_kPa":224.000,"temperature_C":22.000,"code":")" + hex(sol) + R"(","mic":"CRC"})j");
    return f;
}

}  // namespace dev10
