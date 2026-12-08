// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch30 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev30 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {53, "{36}7a6fce600/{36}7a6fce600/{36}7a6fce600",
         {"\"id\":122", "\"channel\":3", "\"transmit\":\"MANUAL\"", "\"temperature_C\":-5", "\"moisture\":60"}},
        {205, "{304}14e123000c172b0b5a0934000000000003001b0390121b121b436e4c9223274928c8fffafa4b",
         {"\"temperature_F\":", "\"humidity\":76", "\"humidity_2\":35", "\"wind_dir_deg\":43"}},
        {254, "{9}0c0/{9}758/{9}7f8/{9}358/{9}1f0/{9}1f0/{9}4b8/{9}7f8/{9}258/{9}1e8/{9}3f8/{9}0f8/{9}0f8",
         {"\"id\":231,", "\"wind_dir_deg\":", "\"pairing\":0"}},
        {325, "{32}3c017f3c/{32}3c017f3c/{32}3c017f3c/{32}3c017f3c/{32}3c017f3c",
         {"\"id\":3", "\"channel\":3", "\"temperature_C\":38.3"}},
        {125, "{72}5f5488e0d45964008a",
         {"\"id\":42", "\"depth_cm\":123", "\"temperature_C\":21.8", "\"transmit_s\":30", "\"flags\":2"}},
        {111, "{54}0730800042053c/{54}0730800042053c",
         {"\"id\":194", "\"channel\":1", "\"temperature_C\":26.4"}},
        {377, "{224}aaaa57540a1b2c0008005c12c0127813dc134014d200720107006ac5",
         {"\"id\":662316", "\"in_base\":1", "\"battery_V\":3.7", "\"temperature_1_C\":47", "\"ambient_C\":21"}},
        {230, "{42}af0fa27c01c/{42}af0fa27c01c/{42}af0fa27c01c/{42}af0fa27c01c",
         {"\"id\":175", "\"channel\":1", "\"temperature_C\":-9.4", "\"humidity\":62"}},
        {263, "{264}aaaacaca54aa00f8f79d02e332010e03020b013802397a86e08700000000000000",
         {"\"id\":63735", "\"channel\":0", "\"battery_ok\":0", "\"temperature_C\":23.9", "\"humidity\":50", "\"wind_dir_deg\":266"}},
    };
}

}  // namespace dev30
