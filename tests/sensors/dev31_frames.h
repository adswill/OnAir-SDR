// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch31 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev31 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {229, "{40}ffffffffff/{40}ffffffffff/{42}f2906b59618/{42}f2906b59618/{40}ffffffffff/{40}ffffffffff",
         {"\"id\":242", "\"channel\":1", "\"temperature_F\":81.700", "\"humidity\":96"}},
        {145, "{113}0aedcbfeb796c8f5ebfffefdbac38/{113}0aedcbfeb796c8f5ebfffefdbac38/{113}0aedcbfeb796c8f5ebfffefdbac38",
         {"\"id\":4660", "\"battery_ok\":0", "\"temperature_C\":-10.500", "\"humidity\":55", "\"wind_dir_deg\":90.000", "\"wind_avg_km_h\":15.480", "\"rain\":258"}},
        {108, "{24}f9c95a/{24}f9c95a/{24}f9c95a/{24}f9c95a",
         {"\"id\":90", "\"channel\":2", "\"battery_ok\":1", "\"temperature_C\":-10.000", "\"button\":0"}},
        {109, "{49}0000000000000/{49}5eba9a9fe1348",
         {"\"id\":234", "\"channel\":1", "\"temperature_C\":26.600"}},
        {33, "{36}c13383b31",
         {"\"id\":1", "\"channel\":1", "\"battery_ok\":1", "\"humidity\":56", "\"temperature_C\":9.18", "\"seq\":0"}},
        {337, "{80}130cdf9c2d5027951e9c/{80}130cdf9c2d5027951e9c",
         {"\"id\":3", "\"channel\":1", "\"temperature_C\":20.500", "\"temperature_2_C\":-10.000", "\"humidity\":45.000", "\"pressure_hPa\":1013.300", "\"voltage_V\":3.300"}},
        {6, "{112}000060341e096522110082403500/{112}000060341e096522110082403500/{112}000060341e096522110082403500",
         {"\"id\":5", "\"seq\":7", "\"total\":4660", "\"current\":16", "\"peak\":32"}},
        {7, "{60}0031dd6290d4b7f",
         {"\"id\":3", "\"temperature_C\":-21.500", "\"humidity\":45.000"}},
        {364, "{344}aaaaaaaa0a00000000357400f72f5f0000000000000000000000000000000000000000000000000000b662",
         {"\"rolling\":\"35\"", "\"counter\":9", "\"data\":\""}},
        {371, "{40}bd2ab7c323",
         {"\"id\":66", "\"temperature_raw\":300", "\"humidity_raw\":2739"}},
        {292, "{56}edcbff2063573e",
         {"\"id\":4660", "\"channel\":2", "\"battery_ok\":0", "\"temperature_C\":-10.000", "\"test\":1"}},
    };
}

}  // namespace dev31
