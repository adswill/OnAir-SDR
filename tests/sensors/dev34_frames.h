// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch34 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev34 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {216, "{144}aaa6c5341278010801020304050607088d6a",
         {"\"network\":\"ANT+\"", "\"channel\":50598", "\"id\":4660", "\"payload\":\"01 02 03 04 05 06 07 08\""}},
        {305, "{25}edcbfa0",
         {"\"id\":\"1234\"", "\"button_str\":\"Lock; Unlock\""}},
        {360, "{179}9966965559666955995595569555a6a66555aaaa69aa8/{179}9966965559666955995595569555a6a66555aaaa69aa8/{179}9966965559666955995595569555a6a66555aaaa69aa8/{179}9966965559666955995595569555a6a66555aaaa69aa8",
         {"\"id\":", "\"temperature_F\":"}},
        {233, "{210}0000aa4d5e659559a565955555555555555555555555555555000/{210}0000aa4d5e659559a565955555555555555555555555555555000",
         {"\"id\":3412", "\"count\":12"}},
        {198, "{59}aad3cddd4c3c442",
         {"\"telegram\":\"62019cdb\""}},
        {345, "{758}aaaaaaaa03d2ccd354d4d3552a83d2ccd354d4d3552a83d2ccd354d4d3552a83d2ccd354d4d3552a83d2ccd354d4d3552a83d2ccd354d4d3552a83d2ccd354d4d3552a83d2ccd354d4d3552a83d2ccd354d4d3552a83d2ccd354d4d3552a80",
         {"\"id\":5", "\"value\":120"}},
        {80, "{232}ab01080f161d0abcd03940474e555c636a71787f8600000102a9b0d9c9",
         {"\"id\":43981", "\"counter\":258"}},
        {333, "{268}00000000000000000000001528c02468acf13579bde0000a9400000000000000000",
         {"\"id\":677", "\"event\":3", "\"code\":\"0123456789abcdef\""}},
        {67, "{148}55555551cdb29b1cb32b2ab1ab1971aa6aab2",
         {"\"len\":2", "\"to\":1", "\"flags\":4", "\"payload\":[10,20]"}},
        {103, "{196}55555551cdb0db0eb1cb32b2ab1ab2cb1c2dab1c69938ec66",
         {"\"house_id\":7", "\"module_id\":258", "\"sensor_value\":500", "\"battery_mV\":3300"}},
        {318, "{128}aaaaaa2d640801020068656c6c6fe65d",
         {"\"id\":\"1\"", "\"gateway_id\":\"2\"", "\"msg\":\"hello\""}},
    };
}

}  // namespace dev34
