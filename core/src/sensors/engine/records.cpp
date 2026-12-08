// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sensors/subghz.h"
#include <cmath>
#include <cstdio>

namespace dect2::subghz {

namespace {
void quote(std::string& out, const std::string& s) {
    out += '"';
    for (const char c : s) {
        if (c == '"' || c == '\\') { out += '\\'; out += c; }
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if ((unsigned char)c < 0x20) {
            char buf[8];
            snprintf(buf, sizeof buf, "\\u%04x", (unsigned)(unsigned char)c);
            out += buf;
        } else out += c;
    }
    out += '"';
}

void write(std::string& out, const Value& v) {
    switch (v.kind) {
    case Value::Kind::Int: out += std::to_string(v.i); break;
    case Value::Kind::Real: {
        if (!std::isfinite(v.d)) { out += "null"; break; }
        char buf[352];
        snprintf(buf, sizeof buf, "%.3f", v.d);
        for (char* p = buf; *p; p++) if (*p == ',') *p = '.';   // whatever the locale's decimal mark is
        out += buf;
        break;
    }
    case Value::Kind::Text: quote(out, v.s); break;
    case Value::Kind::Object:
        out += '{';
        for (size_t i = 0; i < v.fields.size(); i++) {
            if (i) out += ',';
            quote(out, v.fields[i].key);
            out += ':';
            write(out, v.fields[i].value);
        }
        out += '}';
        break;
    case Value::Kind::Array:
        out += '[';
        for (size_t i = 0; i < v.items.size(); i++) {
            if (i) out += ',';
            write(out, v.items[i]);
        }
        out += ']';
        break;
    }
}
}

Value& Value::add(std::string key, Value v) {
    fields.push_back(Field{std::move(key), std::move(v)});
    return *this;
}

Value& Value::addIf(bool present, std::string key, Value v) {
    if (present) add(std::move(key), std::move(v));
    return *this;
}

Value& Value::push(Value v) {
    items.push_back(std::move(v));
    return *this;
}

const Value* Value::get(const std::string& key) const {
    for (const auto& f : fields) if (f.key == key) return &f.value;
    return nullptr;
}

std::string Value::json() const {
    std::string out;
    write(out, *this);
    return out;
}

}  // namespace dect2::subghz
