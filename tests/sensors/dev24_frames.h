// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch24 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev24 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {181, "{96}a9655555995a55566555aaaa/{96}a9655555995a55566555aaaa/{96}a9655555995a55566555aaaa/{96}a9655555995a55566555aaaa",
         {"\"id\":228", "\"temperature_C\":14.000"}},
        {144, "{136}aaaad391d3910861cfd3f19ed94625919d",
         {"\"id\":\"12345678\"", "\"temperature_C\":15.900", "\"humidity\":55", "\"mic\":\"CRC\""}},
        {264, "{88}5555aafa15b2e90f6cffff",
         {"\"id\":\"004dea\"", "\"temperature_C\":18.720", "\"sensor_raw\":\"16f0\""}},
        {196, "{8}00/{71}aaeeaaaabbaabaaaec",
         {"\"id\":12", "\"temperature_C\":18.400"}},
        {242, "{36}75b000027/{36}75b000027/{36}75b000027",
         {"\"id\":\"75b\"", "\"flags\":\"0\"", "\"rain_in\":0.039"}},
        {284, "{64}60811bf2c0000800/{64}60811bf2c0000800/{64}60811bf2c0000800/{64}60811bf2c0000800/{64}60811bf2c0000800/{64}60811bf2c0000800/{64}60811bf2c0000800/{64}60811bf2c0000800",
         {"\"channel\":1", "\"temperature_C\":28.300", "\"humidity\":44", "\"battery_ok\":1", "\"startup\":1"}},
        {118, "{36}5a10d7030/{36}5a10d7030/{36}5a10d7030/{36}5a10d7030",
         {"\"id\":90", "\"channel\":2", "\"temperature_C\":21.500", "\"rain_rate_mm_h\":106.652", "\"transmit\":\"AUTO\""}},
        {177, "{80}e0ddff6fadbbebda1ae1",
         {"\"id\":31", "\"channel\":2", "\"timer\":\"90:52\"", "\"meat\":\"chicken\"", "\"taste\":\"well done\"", "\"setpoint_C\":80.000", "\"temperature_C\":24.100"}},
        {21, "{0}0/{21}288d48/{21}288d48",
         {"\"id\":4", "\"temperature_C\":21.300", "\"humidity\":45.000"}},
    };
}

}  // namespace dev24
