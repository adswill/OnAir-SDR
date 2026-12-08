// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch26 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev26 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {215, "{336}ffffaaaaaaaaaacaca54aaa16e95a6baa53baaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaad4",
         {"\"id\":\"6e9\"", "\"channel\":1", "\"temperature_F\":81.700", "\"humidity\":59", "\"pairing\":1"}},
        {215, "{344}ffffaaaaaaaaaacaca54aa045941061f4201010181011601010104050607080910111213141516179dad9e",
         {"\"model\":\"Emax-W6\"", "\"id\":\"594\"", "\"temperature_F\":66.700", "\"wind_dir_deg\":128", "\"rain_mm\":4.200", "\"light_lux\":0"}},
        {214, "{120}555a7c006aa560e73f36daff5d38ff/{120}555a7c006aa560e73f36daff5d38ff/{120}555a7c006aa560e73f36daff5d38ff",
         {"\"id\":255", "\"radio_clock\":\"2021-05-21T07:49:35\"", "\"temperature_C\":20.100", "\"humidity\":37", "\"wind_dir_deg\":225.000", "\"battery_ok\":0"}},
        {217, "{72}555a75cb13cfffffd6/{72}555a75cb13cfffffd6/{72}555a75cb13cfffffd6",
         {"\"id\":52", "\"battery_ok\":1", "\"rain_mm\":0.000"}},
        {346, "{398}fffe0002aaaaaaaaab2b2804080c113003201f401132aa6c0004080c1014181c2024282c3034383c4044484c5054585c1c1c",
         {"\"id\":66051", "\"temperature_1_F\":20.000", "\"temperature_3_F\":110.000", "\"sequence\":7"}},
        {341, "{40}c00c8fd631/{40}c00c8fd631",
         {"\"temperature_1_F\":200", "\"mic\":\"CHECKSUM\""}},
        {129, "{36}5a90370d7/{36}5a90370d7/{36}5a90370d7",
         {"\"id\":90", "\"battery_ok\":0", "\"temperature_C\":21.500", "\"humidity\":55", "\"button\":1"}},
        {339, "{30}490932a4/{30}490932a4/{30}490932a4",
         {"\"id\":\"4909\"", "\"temperature_F\":72.000"}},
        {92, "{138}2fcf247821c8bf3c91e08722fcf247821c8",
         {"\"temperature_C\":12.700"}},
        {236, "{32}f4040bfb",
         {"\"temperature_C\":-4", "\"unknown_1\":\"0bf\""}},
        {261, "{73}0bffd53fc655aa55ee8/{73}0bffd53fc655aa55ee8/{73}0bffd53fc655aa55ee8/{73}0bffd53fc655aa55ee8/{73}0bffd53fc655aa55ee8",
         {"\"id\":244", "\"channel\":1", "\"temperature_C\":18.400", "\"humidity\":57"}},
    };
}

}  // namespace dev26
