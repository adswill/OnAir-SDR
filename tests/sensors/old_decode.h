// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The previous decoder library behind a code-text entry, for the tests that compare its records with the engine's.
#pragma once
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

extern "C" {
#include "data.h"
#include "onair_rtl433.h"
#include "pulse_slicer.h"
#include "r_device.h"
}

namespace oldlib {

inline void quote(std::string& o, const char* s) {
    o += '"';
    for (; s && *s; s++) {
        const unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
        else if (c == '\n') o += "\\n";
        else if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); o += b; }
        else o += (char)c;
    }
    o += '"';
}

inline std::string real(double v) { char b[48]; std::snprintf(b, sizeof b, "%.3f", v); return b; }

inline void value(std::string& o, data_type_t type, data_value_t v);
inline void object(std::string& o, const data_t* d) {
    o += '{';
    for (bool first = true; d; d = d->next, first = false) {
        if (!first) o += ',';
        quote(o, d->key);
        o += ':';
        value(o, d->type, d->value);
    }
    o += '}';
}
inline void value(std::string& o, data_type_t type, data_value_t v) {
    switch (type) {
    case DATA_INT: o += std::to_string(v.v_int); break;
    case DATA_DOUBLE: o += real(v.v_dbl); break;
    case DATA_STRING: quote(o, (const char*)v.v_ptr); break;
    case DATA_DATA: object(o, (const data_t*)v.v_ptr); break;
    case DATA_ARRAY: {
        const data_array_t* a = (const data_array_t*)v.v_ptr;
        o += '[';
        for (int i = 0; a && i < a->num_values; i++) {
            if (i) o += ',';
            data_value_t e;
            if (a->type == DATA_INT) o += std::to_string(((const int*)a->values)[i]);
            else if (a->type == DATA_DOUBLE) o += real(((const double*)a->values)[i]);
            else if (a->type == DATA_STRING) quote(o, ((const char* const*)a->values)[i]);
            else { e.v_ptr = ((void* const*)a->values)[i]; value(o, a->type, e); }
        }
        o += ']';
        break;
    }
    default: o += "null"; break;
    }
}

class Receiver {
public:
    void setProtocolsOnly(const std::vector<unsigned>& nums) { nums_ = nums; }
    int decodeCode(const std::string& code, std::vector<std::string>* json) {
        const size_t before = json->size();
        for (const unsigned num : nums_) {
            const r_device* src = onair_rtl433_device(num - 1);
            if (!src || !src->decode_fn || src->create_fn) continue;
            r_device d = *src;
            d.protocol_num = num;
            d.verbose = 0;
            d.verbose_bits = 0;
            d.log_fn = nullptr;
            d.output_fn = out;
            d.output_ctx = json;
            pulse_slicer_string(code.c_str(), &d);
        }
        return (int)(json->size() - before);
    }

private:
    static void out(r_device* d, data_t* data) {
        std::string s;
        object(s, data);
        static_cast<std::vector<std::string>*>(d->output_ctx)->push_back(std::move(s));
        data_free(data);
    }
    std::vector<unsigned> nums_;
};

}  // namespace oldlib
