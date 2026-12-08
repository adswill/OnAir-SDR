// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch08 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev08 {

// zeros: the description rejects a message of zero bits
struct Frame { unsigned num; std::string code; std::vector<std::string> want; bool zeros; };

inline std::vector<Frame> frames() {
    return {
        {300, "{224}aaaa2c4c4a16075e2a61efde435930655a6a6763345236415143aab1",
         {"\"id\":\"9cb21234\"", "\"id_wire\":\"12349cb2\"", "\"event\":\"Water Leak\"", "\"msg_class\":\"0x11\"", "\"subtype\":\"0x06\"", "\"detect_wet\":1", "\"leak_top\":1", "\"leak_bottom\":0"}, true},
        {350, "{528}aaaa2c4c4a3c075c2a61efde1b87aa338a6a676332533641cc5b5becfb5475dada6e4192c62d4af7cc4f3ac6d74e67d9ae774cf5aa6d64ebc92b61fadf506096e34e",
         {"\"battery_pct\":88", "\"temperature_C\":32.300", "\"temperature_2_C\":33.400", "\"humidity\":83.300", "\"temperature_C_history\":[1.900,", "\"temperature_2_C_history\":[-24.400,"}, true},
        {349, "{176}aaaa2c4c4a10075e2a61efde4703a9e75a6a676369f8",
         {"\"event\":\"Temperature Update\"", "\"battery_pct\":90", "\"temperature_C\":26.500"}, true},
        {200, "{52}1a8088f000145",
         {"\"id\":\"1a\"", "\"temperature_C\":13.600", "\"rain_mm\":325.000", "\"rain\":325"}, true},
        {184, "{68}a5cf802017300cac9",
         {"\"id\":248", "\"temperature_C\":17.300"}, true},
        {146, "{36}9080baa3a/{36}9080baa3a/{36}9080baa3a/{36}9080baa3a/{36}9080baa3a/{36}9080baa3a/{36}9080baa3a/{36}9080baa3a/{36}9080baa3a/{36}9080baa3a/{36}9080baa3a/{36}9080baa3a",
         {"\"id\":144", "\"channel\":1", "\"temperature_C\":18.600", "\"humidity\":58"}, true},
        {183, "{42}f200ef7c414/{42}f200ef7c414",
         {"\"id\":242", "\"temperature_C\":23.900", "\"humidity\":62"}, true},
        {141, "{1}8/{40}a3c8ef2853",
         {"\"id\":92", "\"channel\":2", "\"temperature_C\":21.500", "\"humidity\":55"}, true},
        {357, "{36}be421f9c4/{36}be421f9c4",
         {"\"id\":\"be42\"", "\"battery_ok\":1", "\"temperature_C\":-10.000"}, true},
        {194, "{216}aaaaaaaaaaaa2dd400000000020000643412d700140526028f7100",
         {"\"id\":4660", "\"temperature_C\":21.500", "\"temperature_2_C\":130.000", "\"humidity\":55.000"}, true},
        {91, "{40}0f305ce761",
         {"\"id\":15", "\"channel\":1", "\"temperature_F\":58.600", "\"humidity\":76"}, true},
    };
}

}  // namespace dev08
