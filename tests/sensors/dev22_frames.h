// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch22 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev22 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {70, "{144}5555555555566aa9a6a59a9966aaaa659a99",
         {"\"id\":\"12345\"", "\"channel\":8", "\"event\":\"a0\"", "\"state\":\"open\"", "\"reed_open\":1", "\"battery_ok\":1"}},
        {23, "{48}f82894d2ad77",
         {"\"id\":1193046", "\"closed\":1", "\"esn\":\"123456\"", "\"status_hex\":\"82\""}},
        {148, "{48}f82894d2ad77",
         {"\"id\":1193046", "\"esn\":\"123456\""}},
        {151, "{37}b7a3b84648/{37}b7a3b84648",
         {"\"id\":\"6f4770\"", "\"tamper\":1", "\"alarm\":0", "\"supervised\":1"}},
        {100, "{57}016a2c450440280",
         {"\"subtype\":\"contact\"", "\"id\":\"a23456\"", "\"switch1\":\"OPEN\"", "\"switch2\":\"CLOSED\"", "\"switch3\":\"OPEN\""}},
        {68, "{25}edcba50/{25}edcba50/{25}edcba50/{25}edcba50/{25}edcba50/{25}edcba50/{25}edcba50/{25}edcba50/{25}edcba50",
         {"\"id\":\"0x12345\"", "\"cmd\":\"0xa\"", "\"motion\":1", "\"state\":\"motion\""}},
        {102, "{92}cc5f777dbd733db31f7feff/{92}cc5f777dbd733db31f7feff",
         {"\"id\":\"AB1C2\"", "\"seq\":7", "\"state\":1", "\"extradata\":\"Contact Open\""}},
        {99, "{1}0/{41}5a5500ff3c0",
         {"\"id\":\"5a3c\"", "\"code\":\"00\"", "\"event\":\"DOOR/WINDOW OPEN\"", "\"delay\":1"}},
        {210, "{13}5090/{13}51a0/{13}5560/{13}5000/{13}5008/{13}5868",
         {"\"id\":\"1234\"", "\"stype\":\"ac\"", "\"event\":\"01\""}},
        {209, "{296}55555554985a8ef0b01004fa89af407800c32b888bff61098d3627bdd5d369ca1800000000",
         {"\"id\":\"009f5135\"", "\"msg_type\":\"02\"", "\"ctr\":\"000fe8\"", "\"cmac\":\"18657111\"", "\"encr\":\"7fec2131a6c4f7baba6d\""}},
    };
}

}  // namespace dev22
