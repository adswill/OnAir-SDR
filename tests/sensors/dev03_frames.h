// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch03 devices as code text, with the record each must give (empty: any record).
#pragma once
#include "dev02_frames.h"

namespace dev03 {
using namespace dev02;

// `ones` one bits followed by the bytes
inline std::string shifted(int ones, const B& b) {
    Row out;
    for (int i = 0; i < ones; i++) out.push(1);
    for (const uint8_t v : b) out.pushBits(v, 8);
    return text(out);
}
// preamble, sync word, payload and `pad` zero bytes
inline std::string fsk(const B& payload, unsigned preamble = 4, unsigned pad = 1) {
    B b = cat(cat(B(preamble, 0xaa), {0x2d, 0xd4}), payload);
    b.resize(b.size() + pad, 0);
    return row(b);
}
inline B checked(B b) { return sum(crc31(b)); }

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    const auto add = [&](unsigned num, const std::string& code, const std::string& json = "") { f.push_back({num, code, json}); };

    const B th = crc31({0x4a, 0xb0, 0xea, 55});
    add(18, shifted(8, th), R"({"model":"Fineoffset-WH2","id":171,"temperature_C":23.400,"humidity":55,"mic":"CRC"})");
    add(18, shifted(7, cat(th, {0})));
    add(18, shifted(7, crc31({0x4a, 0xb2, 0x7a, 55})));
    add(18, shifted(9, th));
    add(18, shifted(7, sum(crc31({0x4a, 0xb2, 0x7a, 0xff}))));
    add(356, shifted(7, th));

    const B ws = {0x24, 0xbf, 0x0a, 0xe2, 0x06, 0x4e, 0x08, 0x02, 0x00, 0x4a, 0x00, 0x01, 0x00, 0x00, 0x00, 0x8f, 0x07};
    add(78, fsk(ws, 5, 0),
        R"({"model":"Fineoffset-WH24","id":191,"battery_ok":1,"temperature_C":11.800,"humidity":78,"wind_dir_deg":266,"wind_avg_m_s":1.120,"wind_max_m_s":2.240,"rain_mm":22.200,"uv":1,"uvi":0.000,"light_lux":0.000,"mic":"CRC"})");
    add(78, fsk(ws, 5, 2));
    add(78, fsk(cat(ws, checked({0x01, 0x8b, 0xcd, 0, 0, 0})), 5, 1));
    add(78, row({0x55, 0x55, 0x55, 0x55, 0x55, 0x51, 0x6e, 0xa2, 0x0c, 0xba, 0x02, 0xd0, 0x03, 0x25, 0x13, 0xc0}),
        R"({"model":"Fineoffset-WH0290","id":151,"battery_ok":0.800,"pm2_5_ug_m3":9,"estimated_pm10_0_ug_m3":10,"family":65,"unknown1":0,"mic":"CRC"})");
    const B baro = {0xe5, 0x02, 0x72, 0x28, 0x27, 0x21, 0xc9};
    add(78, fsk(cat(baro, {0}), 4, 8),
        R"({"model":"Fineoffset-WH32B","id":80,"battery_ok":1,"temperature_C":22.600,"humidity":40,"pressure_hPa":1001.700,"mic":"CRC"})");
    const uint8_t x = xorBytes(baro.data(), 6);
    add(78, fsk(cat(baro, {(uint8_t)(x << 4 | x >> 4)}), 4, 44));

    add(142, fsk(checked({0x51, 0x00, 0x6b, 0x58, 0x6f, 0x7f, 0x24, 0xf8, 0xd2, 0xff, 0xff, 0xff})));

    const B station = {0x38, 0xa2, 0x8f, 0x02, 0x00, 0xff, 0xe7, 0x51};
    add(79, shifted(7, station),
        R"({"model":"Fineoffset-WH0530","id":138,"battery_ok":1,"temperature_C":25.500,"rain_mm":0.600,"mic":"CRC"})");
    add(79, shifted(7, B(station.begin(), station.begin() + 7)));
    add(79, shifted(7, cat(station, {0, 0, 0})));
    add(79, shifted(7, checked({0x52, 0x59, 0x00, 0x00, 0x24, 0x03, 0x15, 0x12, 0x34, 0x56})));

    const B weather = {0x5f, 0x51, 0x93, 0x48, 0x00, 0x00, 0x12, 0x46, 0xaa};
    add(69, shifted(8, weather),
        R"({"model":"Fineoffset-WH1050","id":245,"msg_type":5,"battery_ok":1,"temperature_C":0.300,"humidity":72,"wind_avg_km_h":0.000,"wind_max_km_h":0.000,"rain_mm":1403.400,"mic":"CRC"})");
    add(69, shifted(7, weather));
    add(69, shifted(8, crc31({0x69, 0x0a, 0x96, 0x02, 0x41, 0x23, 0x43, 0x27})));
    add(246, fsk(weather, 4, 2));

    const B wx = crc31({0xa1, 0x22, 0x58, 55, 10, 20, 0x01, 0x23, 0x04});
    const B clock = crc31({0xb1, 0x2a, 0x16, 0x02, 0x41, 0x23, 0x03, 0x27, 0x00});
    const B light = crc31({0x71, 0x23, 0x55, 0x01, 0x23, 0x45});
    add(32, shifted(8, wx));
    add(32, shifted(7, wx));
    add(32, shifted(8, clock));
    add(32, shifted(8, light));
    add(32, shifted(7, light));
    add(155, fsk(wx));
    add(155, fsk(clock));

    add(190, fsk({0x57, 0x81, 0x05, 0xc8, 0x05, 0x81, 0x01, 0xdf, 0x0b}),
        R"({"model":"FineOffset-WH31L","id":67016,"battery_ok":1.000,"state":"strike","flags":"8058","storm_dist_km":1,"strike_count":1,"mic":"CRC"})");
    add(190, fsk({0x57, 0x01, 0x05, 0xc8, 0x05, 0xbf, 0x00, 0xdd, 0xc6}));
    add(190, fsk({0x57, 0x41, 0x05, 0xc8, 0x05, 0xbf, 0x01, 0x9a, 0xc4}));
    add(283, fsk(checked({0x43, 0x00, 0x36, 0x60, 0x40, 0x5a, 0x00, 0x64})));
    add(219, fsk({0x45, 0x00, 0x36, 0x60, 0x02, 0x7e, 0x36, 0x40, 0x23, 0x00, 0x29, 0x02, 0x29, 0x07, 0x4f}),
        R"({"model":"Fineoffset-WH45","id":"003660","battery_ok":0.800,"temperature_C":23.800,"humidity":54,"pm2_5_ug_m3":3.500,"pm10_ug_m3":4.100,"co2_ppm":553,"ext_power":0,"mic":"CRC"})");
    add(262, fsk({0x46, 0x00, 0x27, 0xf1, 0x02, 0xb5, 0x33, 0x40, 0x32, 0x40, 0x39, 0x03, 0x0b, 0x00, 0x2a, 0x00, 0x36, 0x01, 0x90, 0xe4, 0x16}));
    add(353, fsk(checked({0xa2, 0x00, 0x12, 0x34, 0x02, 0x71, 0x28, 0, 0x00, 0x12, 0x34, 0, 0, 0, 0, 0, 0, 0, 0, 0, 75, 0})));
    add(251, row({0xaa, 0xaa, 0xaa, 0x2d, 0xd4, 0x55, 0x30, 0xcf, 0x55, 0x04, 0x02, 0x89, 0xbe, 0xae, 0xa4, 0x20, 0x10}),
        R"({"model":"Fineoffset-WH55","id":"0CF55","channel":4,"battery_ok":0.800,"raw_value":649,"sensitivity":1,"alarm":0,"mic":"CRC"})");
    add(221, fsk({0x34, 0x00, 0x29, 0x65, 0x02, 0x85, 0x44, 0x66, 0xf3}));
    add(221, fsk({0x38, 0x00, 0x28, 0x85, 0x40, 0xf5, 0x41, 0x4c, 0xa7}));
    return f;
}

}  // namespace dev03
