// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch19 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev19 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {72, "{24}491a04/{24}491a04/{24}491a04",
         {"\"model\":\"RF-tech\"", "\"id\":73", "\"temperature_C\":26.400"}},
        {72, "{24}c516c5/{24}c516c5/{24}c516c5",
         {"\"battery_ok\":1", "\"temperature_C\":22.500", "\"button\":1"}},
        {376, "{64}aaaa1234454062b4",
         {"\"id\":\"1234\"", "\"button_left\":1", "\"button_right\":0", "\"counter\":5", "\"flags\":\"40\""}},
        {270, "{112}aaaaaaaaaaaaaaa423beef02d43c",
         {"\"id\":\"beef\"", "\"channel\":2"}},
        {372, "{303}55555555a723a723c9ccb115d108451e4f2af3e93e7935caaad85bb7299644cb69397dc66366",
         {"\"id\":\"ABCDEF\"", "\"channel\":\"11\"", "\"command\":\"Up\"", "\"counter\":7"}},
        {187, "{152}aaaaaaaad391d39108123456731a00426bb707",
         {"\"model\":\"RojaFlex-Remote\"", "\"id\":\"1234567\"", "\"channel\":3", "\"cmd_name\":\"Up\""}},
        {187, "{136}aaaaaaaad391d39108123456731a00426b",
         {"\"model\":\"RojaFlex-Bridge\"", "\"cmd_id\":\"1a\""}},
        {191, "{41}dbe9dbbff50",
         {"\"id\":\"1234\"", "\"control\":\"Down (1)\"", "\"channel\":2", "\"zone\":1"}},
        {167, "{137}f0f0ff334ab534b5353332ad2b4d2d4b4b0",
         {"\"id\":\"2A8265\"", "\"control\":\"Up (2)\"", "\"counter\":291", "\"retransmission\":0"}},
        {167, "{171}f0f0f0f0f0ff34cccb534b534b4ad55335553333000",
         {"\"control\":\"Stop (5)\"", "\"retransmission\":1"}},
        {189, "{286}55557fd9937c01004017e4b759caf005014340100401005a15dd7f38d5f7b5515ade51cc",
         {"\"id\":\"dacdea\"", "\"dst_id\":\"00003f\"", "\"msg_type\":\"00\"", "\"msg\":\"016100000000\"", "\"counter\":3037", "\"mac\":\"fd8ef56f15ad\""}},
        {169, "{52}e7a760b94372e/{0}0",
         {"\"button\":1", "\"serial\":\"53b9881\"", "\"code\":\"0473\"", "\"count\":6"}},
        {17, "{24}db4906",
         {"\"dipswitch\":\"+o-+o-+o-\"", "\"rbutton\":\"10R\""}},
    };
}

}  // namespace dev19
