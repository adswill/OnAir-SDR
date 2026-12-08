// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch33 devices as code text, with text each record must contain.
#pragma once
#include <string>
#include <vector>

namespace dev33 {

struct Frame { unsigned num; std::string code; std::vector<std::string> want; };

inline std::vector<Frame> frames() {
    return {
        {185, "{360}555ff00599555954acad4accb52cb34ccd33354d2d5353555532d4b2ad2d2ad4b2accb2acad52cb354cad56555",
         {"\"ids\":\"123456 abcdef\"", "\"zone\":2", "\"setpoint\":21.000"}},
        {26, "{256}aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa365ca9a6936c4da6a96a6b294f1972b2",
         {"\"id\":4382", "\"switch\":\"TIMER\""}},
        {269, "{304}aaaa8169967edf78b058b2b0ee17525e4b9c3afbea5028bfb618b2b55bf6ee93e94e2381878e",
         {"\"subtype\":\"Standard\"", "\"raw_msg\":\"dead\""}},
        {269, "{192}aaaa8169967eed78b15992b0ee17525e0a9c3afbea505421",
         {"\"wnd_stat\":\"Opened\""}},
        {269, "{216}aaaa8169967eea78bf59b7b0ee17525e4b940e8fe26438beb41f13",
         {"\"id\":3351057", "\"subtype\":\"Sensor\"", "\"temperature_C\":21.500", "\"temperature_type\":\"indoor\"", "\"msg_id\":4660"}},
        {358, "{88}000fe032d4d352ab4acd00",
         {"\"id\":291", "\"command\":\"On\"", "\"action_code\":14", "\"data\":7"}},
        {253, "{54}5ab24971f79994",
         {"\"id\":28082", "\"pairing\":1", "\"temperature_C\":26.300", "\"setpoint_C\":30.400"}},
        {366, "{232}aaaad391d3911401020304c6050607084b02c1030900000000530b49ae",
         {"\"id\":\"01020304\"", "\"dest\":\"05060708\"", "\"msg_type\":\"command\"", "\"temperature_F\":70.500", "\"association_id\":9"}},
        {348, "{192}2aaaaaaad391d3910dfffffe02a1b2c300d700dc64d86798",
         {"\"id\":\"A1:B2:C3\"", "\"mode\":\"heat\"", "\"pairing\":\"false\"", "\"temperature_C\":21.500", "\"call_for_heat\":100"}},
        {77, "{128}00007eb66f00040000012d00bf92ff00",
         {"\"id\":28150", "\"heating\":\"ON (2-point)\"", "\"heating_temp\":52", "\"water\":\"ON\"", "\"battery_ok\":1"}},
        {265, "{55}dd512269598828",
         {"\"id\":4660", "\"msg_type\":\"Data\"", "\"temperature_F\":102"}},
    };
}

}  // namespace dev33
