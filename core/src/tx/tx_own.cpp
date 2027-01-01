// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "tx_own.h"
#include <cctype>

namespace dect2::txown {

const Mode* find(const std::string& id) {
    for (const Table& t : {textModes(), pictureModes(), dataModes(), sensorModes()})
        for (size_t i = 0; i < t.count; i++) if (id == t.modes[i].id) return &t.modes[i];
    return nullptr;
}

TxParamDef text(const char* key, const char* label, const char* help, TxPField f, const char* testText) {
    TxParamDef d;
    d.key = key; d.label = label; d.help = help; d.type = TxPType::Text; d.field = f; d.group = TxPGroup::Payload; d.level = TxPLevel::Simple; d.testText = testText;
    return d;
}
TxParamDef file(const char* key, const char* label, const char* help) {
    TxParamDef d = text(key, label, help, TxPField::File);
    d.type = TxPType::File;
    d.meta = "a file; sent and received back in tests/tx/test_tx_own.cpp";
    return d;
}
TxParamDef number(const char* key, const char* label, const char* help, const char* unit, double def, double lo, double hi, const char* fmt, double testValue) {
    TxParamDef d;
    d.key = key; d.label = label; d.help = help; d.unit = unit; d.def = def; d.lo = lo; d.hi = hi; d.fmt = fmt;
    if (std::string(fmt) == "%.0f") d.type = TxPType::Int;
    d.group = TxPGroup::Payload; d.level = TxPLevel::Simple;
    d.testValue = testValue; d.hasTestValue = true;
    return d;
}
TxParamDef choice(const char* key, const char* label, const char* help, double def, std::vector<const char*> names, std::vector<double> values, double testValue) {
    TxParamDef d = number(key, label, help, "", def, 0, (double)names.size() - 1, "", testValue);
    d.type = TxPType::Choice; d.choices = std::move(names); d.values = std::move(values);
    return d;
}
TxParamDef advanced(TxParamDef d, TxPGroup g) { d.level = TxPLevel::Advanced; d.group = g; return d; }

bool hexBytes(const std::string& s, std::vector<uint8_t>& out) {
    out.clear();
    int half = -1;
    for (size_t i = 0; i < s.size(); i++) {
        const unsigned char c = (unsigned char)s[i];
        if (std::isspace(c) || c == ',' || c == ':' || c == '-') { if (half >= 0) return false; continue; }
        if (c == '0' && half < 0 && i + 1 < s.size() && (s[i + 1] == 'x' || s[i + 1] == 'X')) { i++; continue; }
        if (!std::isxdigit(c)) return false;
        const int v = std::isdigit(c) ? c - '0' : std::tolower(c) - 'a' + 10;
        if (half < 0) half = v; else { out.push_back((uint8_t)(half * 16 + v)); half = -1; }
    }
    return half < 0;
}

} // namespace dect2::txown
