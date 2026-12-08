// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch23 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev23 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {266, "{272}555accccb2aaaaab32ab2b352cb2aaab4cb53332ad2aaacab2aab2aaaaaab4aad332",
         {"\"id\":95486", "\"counter\":"}},
        {342, "{96}000185fedcaafec84125f48c",
         {"\"id\":\"0019-0507610\"", "\"counter\":\"0123\"", "\"data\":\""}},
        {370, "{168}55555666a965a65aa5599aa699a5a59a9a56aa5a6a",
         {"\"encrypted_id\":\"a1b2c3d4\"", "\"encrypted_status\":\"3344\""}},
        {29, "{25}edcba78",
         {"\"id\":74565", "\"cmd\":\"Arm\""}},
        {87, "{20}800a2/{20}800a2/{20}800a2",
         {"\"code\":\"800a2\""}},
        {258, "{140}552dd4000a45597105010a60860cf2abc20",
         {"\"id\":\"554f0aa80f\"", "\"rolling\":220131956"}},
        {86, "{24}5e9dbf/{24}5e9dbf/{24}5e9dbf",
         {"\"id\":4660", "\"unit\":5", "\"learn\":0"}},
        {361, "{58}ad34accccd34aa8",
         {"\"id\":\"5a\""}},
        {179, "{209}4361766955555555999aa5a65995a66a56a65555555556595a650",
         {"\"id\":4660", "\"net_id\":43981", "\"message\":32", "\"text\":\"Fire alarm\"", "\"battery_ok\":0"}},
        {368, "{120}aaaaaad3152707010203040506254f",
         {"\"id\":\"010203040506\"", "\"state\":\"open\"", "\"counter\":7"}},
        {280, "{65}55aaee8ddae84fcf0",
         {"\"id\":\"1172\"", "\"moisture\":\"37 %\"", "\"temperature_C\":\"23 C\"", "\"sequence\":2", "\"battery_pct\":100", "\"light_lux\":\"60 lux\""}},
    };
}

}  // namespace dev23
