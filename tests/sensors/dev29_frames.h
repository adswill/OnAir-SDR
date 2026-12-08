// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch29 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev29 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {195, "{232}aaa9999a555aa6aa955656996555555596555955555656666654000000",
         {"\"id\":63235", "\"channel\":2", "\"temperature_C\":18", "\"moisture\":8"}},
        {276, "{163}996656555999a55559559569a55555555555a95a0/{163}996656555999a55559559569a55555555555a95a0/{163}996656555999a55559559569a55555555555a95a0/{163}996656555999a55559559569a55555555555a95a0",
         {"\"id\":67326984", "\"flags1\":24", "\"battery_ok\":1", "\"rain_mm\":0"}},
        {133, "{32}01507a25/{32}01507a25/{32}01507a25/{32}01507a25/{32}01507a25/{32}01507a25/{32}01507a25/{32}01507a25/{32}01507a25/{32}01507a25",
         {"\"id\":1,", "\"temperature_F\":122"}},
        {222, "{41}8e45b19f458/{41}8e45b19f458",
         {"\"channel\":8", "\"id\":110", "\"battery_ok\":"}},
        {47, "{42}010559b8a84/{42}010559b8a84/{42}010559b8a84/{42}010559b8a84",
         {"\"id\":4,", "\"channel\":2", "\"temperature_F\":73.7", "\"humidity\":46", "\"button\":1"}},
        {293, "{426}fc9531455125676acc9184175ed875753963d3963c2f1159f005ed0057900401004010045b004fd0050500595004010051f045d15c4",
         {"\"id\":\"abcd0c26bdd0\"", "\"battery_ok\":1", "\"temperature_C\":11.1", "\"humidity\":61", "\"wind_dir_deg\":65", "\"counter\":17640"}},
        {250, "{64}a1f88cf6ff350655/{64}a1f88cf6ff350655/{64}a1f88cf6ff350655",
         {"\"id\":41464", "\"temperature_F\":68.9", "\"rain_mm\":6552.6", "\"battery_ok\":0", "\"msg_counter\":6"}},
        {158, "{48}5abdff28c868/{48}5abdff28c868",
         {"\"id\":66", "\"temperature_C\":21.5", "\"humidity\":55", "\"battery_ok\":1"}},
        {319, "{72}684e2c7a914a757a39/{72}684e2c7a914a757a39",
         {"\"id\":1193046", "\"battery_ok\":0", "\"battery_pct\":15", "\"temperature_C\":23.5", "\"humidity\":48", "\"pairing\":1", "\"cycle\":5"}},
        {85, "{37}5c90d7fd10/{37}5c90d7fd10/{37}5c90d7fd10",
         {"\"id\":92", "\"channel\":2", "\"temperature_C\":21.5"}},
    };
}

}  // namespace dev29
