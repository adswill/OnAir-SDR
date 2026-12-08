// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch28 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev28 {

// zeros: the description rejects a message of zero bits
struct Frame { unsigned num; std::string code; std::vector<std::string> want; bool zeros; };

inline std::vector<Frame> frames() {
    return {
        {114, "{48}6800010b90fc/{48}6800010b90fc/{48}6800010b90fc",
         {"\"id\":104", "\"temperature_1_C\":0.000", "\"temperature_2_C\":26.700"}, true},
        {71, "{104}55666aa66a65966aa669a9a95a",
         {"\"id\":4660", "\"status\":\"default\"", "\"temperature_1_C\":25.000", "\"temperature_2_C\":110.000"}, true},
        {220, "{104}aaaaaaaad391d391594e105df2",
         {"\"id\":17185", "\"status\":\"init\"", "\"temperature_1_C\":63.000", "\"temperature_2_C\":-4.000"}, true},
        {281, "{224}aad2aa2dd40806f00041a1f4f00091a410f0005aa1f4f000a506726a",
         {"\"id\":\"0806\"", "\"probe_1_flags\":\"f\"", "\"setpoint_high_1_C\":55.000", "\"setpoint_low_1_C\":0.000"}, true},
        {13, "{40}0000000000/{40}4580d73370/{40}4580d73370/{40}4580d73370/{40}4580d73370/{40}4580d73370/{40}4580d73370/{40}4580d73370/{40}4580d73370/{40}4580d73370/{40}4580d73370/{40}4580d73370/{40}4580d73370",
         {"\"id\":5", "\"channel\":1", "\"battery_ok\":1", "\"unknown2\":3", "\"temperature_C\":21.500", "\"humidity\":55"}, true},
        {157, "{0}0/{40}2a0406405f/{40}2a0406405f/{40}2a0406405f/{40}2a0406405f/{40}2a0406405f",
         {"\"id\":42", "\"rain_mm\":45.000", "\"wind_avg_km_h\":9.800"}, true},
        {121, "{48}ff552a41ffbf",
         {"\"channel\":1", "\"temperature_C\":25.000", "\"moisture\":42"}, true},
        {288, "{227}aaaaaaaaaaaa5555555555955a9955995695565555555665555599690",
         {"\"id\":92", "\"channel\":2", "\"temperature\":-18.500"}, true},
        {336, "{104}aaaae71206015a91027dade52a",
         {"\"model\":\"NetAtmo-TH\"", "\"id\":\"015a9102\"", "\"signal_dB\":-83"}, true},
        {336, "{256}aaaae71219015a91027dad570d0000000000000000350000000076000158693c",
         {"\"battery_mV\":6830", "\"signal_dB\":-83", "\"temperature_C\":11.800", "\"humidity\":88"}, true},
    };
}

}  // namespace dev28
