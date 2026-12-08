// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch20 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev20 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

// the code texts to decode one after the other: protocol 178 sends its two halves as two packets
inline std::vector<std::string> packets(const Frame& f) {
    if (f.num != 178) return {f.code};
    const size_t cut = f.code.find('{', 1);
    return {f.code.substr(0, cut), f.code.substr(cut)};
}

inline std::vector<Frame> frames() {
    return {
        {199, "{144}904100824020820824020820904100900900",
         {"\"id\":48881", "\"raw\":9303946", "\"facility\":1", "\"button\":2"}},
        {344, "{37}e38e3aaaa8",
         {"\"dipswitch\":\"+-0+-0+-0+\"", "\"facswitch\":\"00000000\""}},
        {178, "{84}888888bbb99bb99b88b98{84}ee22ee226e262eeee2e26",
         {"\"id\":12345", "\"id1\":1", "\"switch_id\":2", "\"button_id\":\"right\"", "\"fixed\":\"333326\"", "\"rolling\":\"2830359264\""}},
        {164, "{110}aaaa956a9a6a9aa96a569956a668/{110}aaaa9566a665a5a9a96566aa6994",
         {"\"button_id\":18", "\"remote_id\":878082192", "\"fixed\":\"78187493520\"", "\"rolling\":\"1193046\""}},
        {131, "{12}fff{66}f7b3d591e6a2c4854",
         {"\"id\":\"1234567\"", "\"battery_ok\":1", "\"repeat\":1", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {218, "{12}fff{66}f7b3d591e6a2c4854",
         {"\"id\":\"1234567\"", "\"battery_ok\":1", "\"repeat\":1", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {306, "{12}fff{67}f7b3d591e6a2c4856",
         {"\"id\":\"01234567\"", "\"battery_ok\":0", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {307, "{12}fff{67}f7b3d591e6a2c4856",
         {"\"id\":\"01234567\"", "\"battery_ok\":0", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {308, "{12}fff{67}f7b3d591e6a2c4856",
         {"\"id\":\"01234567\"", "\"battery_ok\":0", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {309, "{12}fff{67}f7b3d591e6a2c4856",
         {"\"id\":\"01234567\"", "\"battery_ok\":0", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {310, "{12}aaa{67}f7b3d591e6a2c4856",
         {"\"id\":\"01234567\"", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {311, "{12}aaa{67}f7b3d591e6a2c4856",
         {"\"id\":\"01234567\"", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {329, "{12}fff{69}f7b3d591e6a2c48570",
         {"\"id\":\"1234567\"", "\"repeat\":1", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {330, "{24}aaaaaa{142}aa9aa696a999a595aa5a6656695965599a64",
         {"\"id\":\"1234567\"", "\"repeat\":2", "\"button\":5", "\"encrypted\":\"89ABCDEF\""}},
        {101, "{16}f6a8/{16}f6a8/{16}f6a8",
         {"\"button\":\"Dish Power\""}},
        {128, "{64}ffca55335a554a99",
         {"\"id\":123456", "\"button_id\":16", "\"button_name\":\"PWR\"", "\"event\":\"INITIAL\""}},
        {128, "{59}f94aaaab6d6cd92",
         {"\"id\":42", "\"button_name\":\"INFO\"", "\"event\":\"REPEAT\""}},
        {94, "{112}ffed4d3ff6fed4d3ff6fed4d3ff6",
         {"\"channel\":1", "\"battery_ok\":1", "\"temperature_C\":21.500"}},
    };
}

}  // namespace dev20
