// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Walks the field tables of web_schema_gen.cpp: the panel JSON of a struct, its schema, and the JSON read back.
#include "web_fields.h"

namespace dect2::webfields {

void putFields(std::string& s, const StructTable& t, const void* record) {
    webschema::detail::J object(s);
    for (int i = 0; i < t.count; i++) {
        const Field& f = t.fields[i];
        object.key(f.name);
        f.ops->put(s, static_cast<const char*>(record) + f.offset);
    }
    if (t.image) {
        object.key("image");
        t.image->put(s, record);
    }
    object.end();
}

void readFields(const JN& j, const StructTable& t, void* record) {
    if (j.k != JN::Obj) return;
    for (int i = 0; i < t.count; i++) {
        const Field& f = t.fields[i];
        if (const JN* value = j.get(f.name)) f.ops->read(*value, static_cast<char*>(record) + f.offset);
    }
    if (t.image) {
        if (const JN* picture = j.get("image")) t.image->read(*picture, record);
    }
}

void putArray(std::string& s, const void* first, size_t n, size_t stride, void (*put)(std::string&, const void*), size_t cap, bool newest) {
    const size_t from = newest && n > cap ? n - cap : 0;
    const size_t to = n - from > cap ? from + cap : n;
    webschema::detail::Arr list(s);
    for (size_t i = from; i < to; i++) {
        list.next();
        put(s, static_cast<const char*>(first) + i * stride);
    }
    list.end();
}

static const char* kindName(Kind k) {
    switch (k) {
    case Kind::Num: return "num";
    case Kind::Bool: return "bool";
    case Kind::Text: return "text";
    case Kind::List: return "list";
    case Kind::Lines: return "lines";
    case Kind::Table: return "table";
    case Kind::Const: return "const";
    case Kind::Obj: return "obj";
    }
    return "text";
}

// The schema array of a struct; the rows and nested blocks carry their own schema in "f"
void putSchema(std::string& s, const StructTable& t) {
    webschema::detail::Arr list(s);
    for (int i = 0; i < t.count; i++) {
        const Field& f = t.fields[i];
        list.next();
        s += "{\"n\":\"";
        s += f.name;
        s += "\",\"l\":\"";
        s += f.label;
        if (*f.unit) {
            s += "\",\"u\":\"";
            s += f.unit;
        }
        s += "\",\"k\":\"";
        s += kindName(f.ops->kind);
        s += '"';
        if (f.ops->rows) {
            const StructTable& rows = f.ops->rows();
            s += ",\"s\":\"";
            s += rows.name;
            s += "\",\"f\":";
            putSchema(s, rows);
            if (f.ops->kind == Kind::Table && *rows.map) {
                s += ",\"map\":";
                s += rows.map;
            }
        }
        s += '}';
    }
    if (t.image) {
        list.next();
        s += "{\"n\":\"image\",\"k\":\"image\",\"l\":\"Picture\"}";
    }
    list.end();
}

}  // namespace dect2::webfields
