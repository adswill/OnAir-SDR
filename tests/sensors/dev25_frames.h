// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch25 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev25 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {243, "{232}cccccccc55555555555a55a555aa5a55aaaa5555a5555555555a55a5f0",
         {"\"id\":\"1234\"", "\"heat\":1", "\"mic\":\"CRC\""}},
        {193, "{364}b000006000000000000c0600031b636d80000000000000c000018000000000003018000c6d8db60000000000000",
         {"\"current_1_A\":1.500", "\"current_2_A\":30.000", "\"current_3_A\":0.100"}},
        {126, "{14}4c88/{14}4c88/{14}4c88",
         {"\"temperature_C\":21.300", "\"mic\":\"PARITY\""}},
        {382, "{60}ab80d7000000123/{60}ab80d7000000123/{60}ab80d7000000123/{60}ab80d7000000123/{60}ab80d7000000123/{60}ab80d7000000123/{60}ab80d7000000123/{60}ab80d7000000123",
         {"\"id\":\"ab80\"", "\"temperature_C\":21.500", "\"rain_raw\":291"}},
        {153, "{124}014c6880000e80000846d20fffbfb39",
         {"\"id\":104", "\"battery_ok\":0", "\"mic\":\"CRC\""}},
        {369, "{75}02849682e5a15fffe50",
         {"\"id\":293", "\"battery_ok\":1", "\"wind_dir_deg\":266", "\"wind_avg_m_s\":2.300", "\"wind_max_m_s\":4.500"}},
        {120, "{148}5fabe640ecbe17eaf9903b2f85fabe640ecbe",
         {"\"id\":\"AB\"", "\"temperature_C\":21.500", "\"humidity\":55", "\"message_num\":3"}},
        {174, "{144}aaaaaa2dd48c74d4b93eb322384451550000",
         {"\"id\":\"8c74d4b9\"", "\"message_type\":\"3eb3\"", "\"power_W\":1519.000", "\"raw\":\"223844\""}},
        {152, "{48}dedcf28fbaf6/{48}dedcf28fbaf6",
         {"\"id\":291", "\"channel\":3", "\"temperature_C\":21.500", "\"humidity\":45"}},
    };
}

}  // namespace dev25
