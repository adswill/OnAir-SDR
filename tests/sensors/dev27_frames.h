// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch27 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev27 {

// zeros: the description rejects a message of zero bits
struct Frame { unsigned num; std::string code; std::vector<std::string> want; bool zeros; };

inline std::vector<Frame> frames() {
    return {
        {291, "{73}75ffd0cfae55aa554c8/{73}75ffd0cfae55aa554c8/{73}75ffd0cfae55aa554c8/{73}75ffd0cfae55aa554c8/{73}75ffd0cfae55aa554c8",
         {"\"id\":138", "\"channel\":1", "\"temperature_C\":25.500", "\"humidity\":81"}, true},
        {38, "{24}42bcac/{24}42bcac/{24}42bcac/{24}42bcac/{24}42bcac/{24}42bcac/{24}42bcac/{24}42bcac/{24}42bcac/{24}42bcac",
         {"\"id\":66", "\"battery_ok\":2", "\"temperature_C\":-21.300"}, true},
        {331, "{24}fed3d2/{24}fed3d2/{24}fed3d2/{24}fed3d2/{24}fed3d2/{24}fed3d2/{24}fed3d2/{24}fed3d2/{24}fed3d2/{24}fed3d2",
         {"\"temperature_F\":300.000", "\"overload\":0"}, true},
        {137, "{33}24aabcc80/{33}24aabcc80/{33}24aabcc80/{33}24aabcc80/{33}24aabcc80",
         {"\"id\":18809", "\"temperature_F\":507.000"}, true},
        {25, "{37}3400ed4760/{37}3400ed4760",
         {"\"id\":52", "\"channel\":1", "\"battery_ok\":1", "\"temperature_C\":23.700", "\"humidity\":35"}, true},
        {138, "{41}17cfbefa6a0/{41}17cfbefa6a0/{41}17cfbefa6a0",
         {"\"id\":232", "\"channel\":1", "\"temperature_C\":26.100", "\"humidity\":48", "\"button\":1"}, true},
        {134, "{218}aaaaaa98f3a5abcd0d7370640c42813480051200000000000000000",
         {"\"model\":\"AOK-5056\"", "\"id\":\"ABCD\"", "\"temperature_C\":21.500", "\"humidity\":55", "\"rain_mm\":100.000", "\"wind_dir_deg\":90", "\"uvi\":5.000", "\"light_lux\":1234", "\"counter\":5", "\"battery_ok\":1"}, true},
        {143, "{96}555a67c3ff28c8f9bf3bc6ff/{96}555a67c3ff28c8f9bf3bc6ff/{96}555a67c3ff28c8f9bf3bc6ff",
         {"\"id\":60", "\"temperature_C\":21.500", "\"humidity\":55", "\"rain_mm\":79.000", "\"wind_avg_km_h\":12.000", "\"wind_dir_deg\":90"}, true},
        {340, "{96}555a67c3ff28c8f9bf3bc6ff/{96}555a67c3ff28c8f9bf3bc6ff/{96}555a67c3ff28c8f9bf3bc6ff",
         {"\"id\":60", "\"temperature_C\":21.500", "\"humidity\":55", "\"rain_mm\":79.000", "\"wind_avg_km_h\":12.000", "\"wind_dir_deg\":90"}, true},
        {37, "{36}924eb0c50/{36}924eb0c50/{36}924eb0c50",
         {"\"id\":9", "\"temperature_C\":21.500", "\"rain\":1443"}, false},
        {57, "{0}0/{0}0/{0}0/{0}0/{0}0/{42}13a6559ccb8/{42}13a6559ccb8/{42}13a6559ccb8/{42}13a6559ccb8",
         {"\"id\":78", "\"channel\":2", "\"battery_ok\":1.000", "\"flags\":130", "\"temperature_F\":72.500", "\"humidity\":55"}, false},
    };
}

}  // namespace dev27
