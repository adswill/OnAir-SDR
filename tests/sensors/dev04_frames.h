// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch04 and batch05 devices as code text, each with a piece its record must contain.
#pragma once
#include "dev01_frames.h"

namespace dev04 {
using namespace dect2::subghz;
using dev01::B;
using dev01::row;
using dev01::times;
using dev01::sum;
using dev01::crc31;

struct Frame { unsigned num; std::string code, want; };

inline B hex(const std::string& s) {
    B b;
    for (size_t i = 0; i + 1 < s.size(); i += 2) b.push_back((uint8_t)std::stoi(s.substr(i, 2), nullptr, 16));
    return b;
}
inline B join(B a, const B& b) { a.insert(a.end(), b.begin(), b.end()); return a; }
// sync, message, then zeros up to `total` message bytes
inline std::string fsk(const std::string& sync, B m, size_t total = 0) {
    if (m.size() < total) m.resize(total, 0);
    return row(join(hex(sync), m));
}
inline B white(B b) { for (uint8_t& v : b) v ^= 0xaa; return b; }
inline B digest16(B body, uint16_t key, uint16_t mix) {
    const uint16_t d = lfsrDigest16(body.data(), body.size(), 0x8810, key) ^ mix;
    return join({(uint8_t)(d >> 8), (uint8_t)d}, body);
}
inline B garden(const std::string& head, const std::string& crc) { B b = hex(head); b.resize(31, 0); return join(b, hex(crc)); }

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    auto add = [&](unsigned num, const std::string& code, const std::string& want) { f.push_back({num, code, want}); };

    add(213, fsk("aa2dd4", hex("800a003b0000888a5938186d1c00ffffd8df")), "Fineoffset-WS80");
    add(244, fsk("aaaa2dd4", hex("9000342b0077a4826239003e00003fff2000ba0000260200ff9ff8000082924f")), "Fineoffset-WS90");
    add(287, fsk("aaaa2dd4", hex("850028eb87826f0083003fff00000000000b0000ffeffd00006bdd0f000000"), 32), "Fineoffset-WS85");
    {
        const B m = crc31({0x53, 0x5a, 0x02, 0x67, 0xff});
        add(127, row(join({0xff}, join(m, {0x00})), 60), "\"temperature_C\":21.500");
    }
    {
        B m = {0x45, 0x5a, 0x04, 0x63, 45};
        m.push_back((uint8_t)(lfsrDigest8(m.data(), 5, 0x98, 0x3e) ^ 0x64));
        add(20, row(join({0x01}, m)), "\"temperature_F\":72.300");
    }
    for (const char* p : {"30c381d55c2acf0835442c", "3035c22f3c0fa10752299f", "52274a2010200206550575", "4000cd6f10000155e2", "20002c87980013049e20",
                          "680000c500004b0fffff005a0000d0af"})
        add(113, fsk("aa2dd4", hex(p), 18), "\"mic\":\"CRC\"");
    {
        B m = {0x45, 0x25, 0xa2, 0x15};
        int a = 0, c = 0;
        for (const uint8_t v : m) { a += (v >> 4) + (v & 15); c += ((v >> 4) & 5) + (v & 5); }
        B all = m;
        for (const uint8_t v : m) all.push_back((uint8_t)~v);
        all.push_back((uint8_t)(((~a & 15) << 4) | (~c & 15)));
        B shifted(10, 0);   // two leading bits
        for (unsigned i = 0; i < 72; i++)
            if (all[i / 8] & (0x80 >> (i % 8))) shifted[(i + 2) / 8] |= (uint8_t)(0x80 >> ((i + 2) % 8));
        add(112, row(shifted, 74), "\"temperature_C\":21.500");
    }
    add(52, times(row(sum({0x5a, 0x16, 0x53, 45}), 40, true), 3), "\"temperature_F\":71.900");
    add(119, fsk("aaaaaa2dd4", hex("ee937ff7bffbef9efeaebfffff116c8008400410610151400000")), "Bresser-5in1");
    add(119, fsk("aaaaaa2dd4", hex("e3fd7f897e8aed68feaf9bfdff1c028076817512970150640200")), "\"wind_max_m_s\":37.400,\"wind_avg_m_s\":27.500");
    add(172, fsk("aaaa2dd4", hex("cc93188002c318ffffff3368030495fff067")), "\"temperature_C\":3.000,\"humidity\":95");
    add(172, fsk("aaaa2dd4", hex("1f40188002c318ff88ff3308ffffffff80e6")), "\"wind_max_m_s\":0.700,\"wind_avg_m_s\":0.700");

    add(173, fsk("aaaaaa2dd4", white(hex("701c7d2806730b073007300730" "0000000000000000" "43300000")), 25), "\"co2_ppm\":673");
    add(173, fsk("aaaaaa2dd4", white(digest16(hex("12341820b3500120015001234521580450012345056000"), 0xba95, 0x6df1))), "Bresser-7in1");
    add(384, fsk("aaf3e9105e51", garden("9c0d001fb50500470f09090e060008882f859402", "12c5")), "\"moisture\":47");
    add(384, fsk("aaf3e9105e51", garden("c20e00019c0d001f230a0906061708882f859402", "5ac0")), "\"soil_rssi\":23");
    add(384, fsk("aaf3e9105e51", garden("9c0d001fc20e0001238a0100", "39d0")), "Acknowledgement");
    add(384, fsk("aaf3e9105e51", garden("c20e00019c0d001f17040e060101adaee41921050000003c00", "d8e0")), "\"trigger\":\"21\"");
    add(247, fsk("aaaa2dd4", hex("c770359704085770"), 18), "\"channel\":7");
    add(247, fsk("aaaa2dd4", hex("a6fb8002528859b0"), 18), "\"alarm\":1");
    // type, channel, startup and the battery flag are read before the mask, so the clear bytes are chosen to give them
    add(249, fsk("aaaa2dd4", white(digest16({0x12, 0x34, 0x01, 0x20, 0x32, 17, 0x55, 0x66}, 0xabf9, 0x899e))), "\"storm_dist_km\":17");
    add(268, times(row({0x3e, 0x80, 0x58, 0xc6, 0xd0}, 38), 3), "\"temperature_C\":17.700,\"humidity\":70");

    add(19, times(row({0x5a, 0x80, 0xd7, 0xf2, 0xd0}, 36), 3), "\"humidity\":45");
    add(279, times(row({0x5a, 0xbf, 0x03, 0x52, 0x10}, 36), 3), "\"temperature_C\":85.000");
    add(3, times(row({0x95, 0xa8, 0x0d, 0x72, 0xd0}, 36), 4), "\"temperature_C\":21.500");
    {
        B m = {0x5a, 0x80, 0xd7, 0xf0, 0x00};
        for (unsigned c = 0; c < 256; c++) {
            m[3] = (uint8_t)(0xf0 | c >> 4);
            m[4] = (uint8_t)(c << 4);
            const uint8_t k[5] = {m[0], m[1], m[2], 0xf0, (uint8_t)c};
            if (!crc8(k, 5, 0x31, 0x6c)) break;
        }
        add(2, times(row(m, 36), 3), "\"temperature_C\":21.500");
    }
    {
        // clear bytes, bit reversed on air; the last two make both checks come out
        B p = {0x25, 0x0a, 0x11, 0x15, 0xc2};
        reverseBuffer(p.data(), p.size());
        p.push_back(xorBytes(p.data(), p.size()));
        p.push_back(crc8(p.data(), p.size(), 0x07, 0));
        Row r;
        r.pushBits(0x0d, 9);
        for (const uint8_t v : p) { r.pushBits((uint8_t)~v, 8); r.push(parity8(v) ^ 1); }
        add(42, r.code(), "\"temperature_C\":21.500");
    }
    {
        // id, flags, temperature and humidity bytes, then the check nibble
        B b = {0x5a, 0x00, 0x00, 0x00, 0x00};
        b[1] = (uint8_t)(reverse8(0x70) & 0x0f);
        b[2] = reverse8(0x0d);
        b[3] = reverse8(0x45);
        int s = 0;
        for (int i = 0; i < 4; i++) { const uint8_t v = reverse8(b[i]); s += (v >> 4) + (v & 15); }
        b[4] = (uint8_t)(reverse8((uint8_t)((15 - s) & 15)));
        add(16, times(row(b, 36), 7), "\"temperature_C\":21.500,\"humidity\":45");
    }
    return f;
}

}  // namespace dev04
