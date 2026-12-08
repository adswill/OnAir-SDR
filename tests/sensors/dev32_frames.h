// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch32 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev32 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {303, "{49}b7d395e1fbd30",
         {"\"id\":\"12345678\"", "\"button_code\":2", "\"button_str\":\"Lock\""}},
        {317, "{60}0000ac2468acf12",
         {"\"button_code\":6", "\"button_str\":\"Lock\"", "\"id\":\""}},
        {316, "{132}f0f06123456780010000102aabbccdd1b",
         {"\"id\":\"12345678\"", "\"encrypted\":\"AABBCCDD\"", "\"sequence\":258", "\"button_str\":\"Lock\""}},
        {327, "{168}aaaaaaec0f6208010203042200010211223344da00",
         {"\"id\":16909060", "\"event\":\"Unlock\"", "\"counter\":258", "\"code\":287454020"}},
        {313, "{115}ffc4b8aaaef33740004084488ce54",
         {"\"id\":\"12AABBCCDD\"", "\"encrypted\":\"112233\"", "\"button_str\":\"Lock\"", "\"sequence\":258"}},
        {312, "{88}55541e6a2c48c040805a4a",
         {"\"encrypted\":\"12345678\"", "\"button_str\":\"Trunk\"", "\"sequence\":258"}},
        {304, "{136}aaaaaaaaaafffffff0fefd554433acedcb",
         {"\"id\":\"AABBCC\"", "\"security\":\"1234\"", "\"security_bits\":16", "\"sequence\":258", "\"button_str\":\"Lock\""}},
        {48, "{25}edcbad0",
         {"\"id\":74565", "\"data\":\"0x2 (Unlock)\""}},
        {301, "{52}0ff0123456784",
         {"\"id\":\"12345678\"", "\"button_code\":15", "\"button_str\":\"Lock; Unlock\""}},
        {302, "{5}f8/{36}1234ef906/{36}1234ef906",
         {"\"id\":\"1234\"", "\"button_code\":131", "\"button_str\":\"Lock; Unlock; Secondary Mode\""}},
        {93, "{1}8/{9}008/{1}8/{78}03e001e4e09052973960",
         {"\"id\":253953", "\"code\":151"}},
        {64, "{390}ff00000000000000000000000000000000000000000000000000000000000000000000000000ff00000000001234ab0000",
         {"\"id\":4660", "\"code\":\"unlock\""}},
        {315, "{76}5512345678e0e001020",
         {"\"id\":\"12345678\"", "\"button_str\":\"Lock\"", "\"sequence\":258"}},
        {314, "{117}0600178563412050102ddccbbaa0e0",
         {"\"id\":\"12345678\"", "\"encrypted\":\"AABBCCDD\"", "\"button_str\":\"Lock; Trunk\"", "\"sequence\":258"}},
    };
}

}  // namespace dev32
