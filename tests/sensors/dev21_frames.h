// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch21 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev21 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {135, "{40}ffbaddd6b1",
         {"\"channel\":2", "\"temperature_C\":"}},
        {211, "{21}559f80/{21}559f80/{21}559f80/{21}559f80",
         {"\"channel\":5", "\"command\":\"fan_speed\"", "\"value\":\"speed 3\""}},
        {335, "{22}c31528/{22}c31528",
         {"\"id\":3", "\"dimmer\":32", "\"speed\":\"medium\""}},
        {286, "{33}123457d18/{33}123457d18/{33}123457d18",
         {"\"id\":74565", "\"button\":\"Speed 1\"", "\"button_code\":15", "\"counter\":5"}},
        {207, "{182}e5659ab96995ae66695ba6969ae99a66b959596e595958",
         {"\"id\":\"123456\"", "\"cmd1\":\"b3\"", "\"pilot\":1", "\"light\":3", "\"flame\":5", "\"fan\":2"}},
        {227, "{128}aaaad391d3910701fffff55a0da25e25",
         {"\"id\":165", "\"button_press\":\"0d\"", "\"unknown\":\"01fffff5\""}},
        {98, "{88}ccccff00acb2cb2cb2ca00",
         {"\"id\":\"0x2a\"", "\"command\":\"on\""}},
        {386, "{80}aaaa2dd4abcdef8609f6",
         {"\"subtype\":\"Contact\"", "\"id\":\"abcdef\"", "\"state\":\"open\"", "\"battery_ok\":1"}},
        {386, "{80}aaaa2dd4abcdef869683",
         {"\"subtype\":\"Keyfob\"", "\"cmd\":\"Disarm\"", "\"cmd_id\":3", "\"battery_ok\":0"}},
        {204, "{82}fc0ca9a6a59a555559690",
         {"\"id\":4660", "\"status\":1"}},
        {39, "{48}ff325d07ff26",
         {"\"id\":7", "\"temperature_C\":20.500"}},
    };
}

}  // namespace dev21
