// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The tables behind the web panel of every mode: one Field per struct member (name, label, unit, place in the struct, and how a value of
// its C++ type is written and read). web_schema_gen.cpp, made by tools/gen_web_schema.py, holds the tables; web_fields.cpp walks them to
// write the JSON, to write the schema, and to read the JSON back. A type is written in one place, Value<T> below.
#pragma once
#include "dect2/results/web_import.h"
#include "dect2/results/web_schema.h"
#include <cstddef>
#include <type_traits>

namespace dect2 {
namespace webfields {

using webimport::JN;
struct StructTable;

enum class Kind : uint8_t { Num, Bool, Text, List, Lines, Table, Const, Obj };   // the "k" of the schema

struct ValueOps {
    void (*put)(std::string& s, const void* value);
    void (*read)(const JN& j, void* value);
    Kind kind;
    const StructTable& (*rows)();   // the struct of an Obj, or of the rows of a Table; nullptr: none
};

struct Field {
    const char* name;
    const char* label;   // label and unit are written as JSON text already
    const char* unit;    // "": none
    const ValueOps* ops;
    uint32_t offset;
};

struct ImageOps {   // a struct with a width, a height and a byte vector: shown as a picture
    void (*put)(std::string& s, const void* record);
    void (*read)(const JN& j, void* record);
};

struct StructTable {
    const char* name;
    const Field* fields;
    int count;
    const char* map;         // the columns that place a row on the map, as a JSON object; "": none
    const ImageOps* image;   // nullptr: no picture
};

void putFields(std::string& s, const StructTable& t, const void* record);
void readFields(const JN& j, const StructTable& t, void* record);
void putSchema(std::string& s, const StructTable& t);

// ---- how much of a value goes out
constexpr size_t kMaxText = 4096;     // bytes
constexpr size_t kMaxNumbers = 2048;  // a list of numbers or lines
constexpr size_t kMaxRows = 200;      // a list of anything bigger
constexpr size_t kMaxPoints = 512;    // I/Q points

// The structs with a table. The generated file names each one before it uses any.
template <class T> struct HasTable : std::false_type {};
template <class T> const StructTable& tableOf();

}  // namespace webfields

namespace webimport {
// a struct with a table (declared before OpsOf below, whose call would otherwise take the catch-all and read nothing),
// where the templates of web_import.h meet one (a member, a row of a list)
template <class T, std::enable_if_t<webfields::HasTable<T>::value, int> = 0>
inline void rd(const JN& j, T& v, int) { webfields::readFields(j, webfields::tableOf<T>(), &v); }
}  // namespace webimport

namespace webfields {

template <class T, class = void> struct Value;
template <class T, bool Newest = false> struct OpsOf;

// n values of one type, stride bytes apart: the first `cap`, or the newest `cap` of a list kept oldest first
void putArray(std::string& s, const void* first, size_t n, size_t stride, void (*put)(std::string&, const void*), size_t cap, bool newest);

// ---- one value of every C++ type a member can have
struct Plain {
    static constexpr const StructTable& (*rows)() = nullptr;
    static constexpr size_t listCap = kMaxNumbers;   // for a list of this type
    static constexpr Kind listKind = Kind::List;
};
struct Compound : Plain {
    static constexpr size_t listCap = kMaxRows;
};

template <class T> struct Value<T, std::enable_if_t<std::is_arithmetic<T>::value || std::is_enum<T>::value>> : Plain {
    static constexpr Kind kind = std::is_same<T, bool>::value ? Kind::Bool : Kind::Num;
    static void put(std::string& s, const T& v) {
        if constexpr (std::is_same<T, bool>::value) webschema::detail::vbool(s, v);
        else if constexpr (std::is_enum<T>::value) webschema::detail::vnum(s, (double)(int)v);
        else if constexpr (std::is_integral<T>::value && sizeof(T) == 8 && std::is_unsigned<T>::value) webschema::detail::vu64(s, v);
        else if constexpr (std::is_integral<T>::value && sizeof(T) == 8) webschema::detail::vi64(s, v);
        else webschema::detail::vnum(s, (double)v);
    }
};

template <> struct Value<std::string> : Plain {
    static constexpr Kind kind = Kind::Text;
    static constexpr Kind listKind = Kind::Lines;
    static void put(std::string& s, const std::string& v) { webschema::detail::vstr(s, v, kMaxText); }
};

template <> struct Value<std::complex<float>> : Plain {
    static constexpr Kind kind = Kind::Num;
    static void put(std::string& s, const std::complex<float>& v) { webschema::detail::vcplx(s, v.real(), v.imag()); }
};

template <class T> struct Value<T, std::enable_if_t<HasTable<T>::value>> : Compound {
    static constexpr Kind kind = Kind::Obj;
    static constexpr Kind listKind = Kind::Table;
    static constexpr const StructTable& (*rows)() = &tableOf<T>;
    static void put(std::string& s, const T& v) { putFields(s, tableOf<T>(), &v); }
};

template <class A, class B> struct Value<std::pair<A, B>> : Compound {
    static constexpr Kind kind = Kind::List;
    static void put(std::string& s, const std::pair<A, B>& v) {
        s += '[';
        Value<A>::put(s, v.first);
        s += ',';
        Value<B>::put(s, v.second);
        s += ']';
    }
};

// a pointer or an optional: what it holds, or null
template <class P, class T> struct Held : Compound {
    static constexpr Kind kind = Value<T>::kind;
    static constexpr const StructTable& (*rows)() = Value<T>::rows;
    static void put(std::string& s, const P& v) {
        if (v) Value<T>::put(s, *v);
        else s += "null";
    }
};
template <class T> struct Value<std::shared_ptr<T>> : Held<std::shared_ptr<T>, std::remove_const_t<T>> {};
template <class T> struct Value<std::unique_ptr<T>> : Held<std::unique_ptr<T>, std::remove_const_t<T>> {};
template <class T> struct Value<std::optional<T>> : Held<std::optional<T>, T> {};

// a map: an object when the key is text, else [[key,value],...]
template <class M> struct MapValue : Compound {
    static constexpr Kind kind = Kind::Obj;
    static void put(std::string& s, const M& v) {
        using Key = typename M::key_type;
        using Mapped = typename M::mapped_type;
        size_t left = kMaxRows;
        if constexpr (std::is_same<Key, std::string>::value) {
            webschema::detail::J object(s);
            for (const auto& kv : v) {
                if (left-- == 0) break;
                object.key(kv.first.c_str());
                Value<Mapped>::put(s, kv.second);
            }
            object.end();
        } else {
            webschema::detail::Arr list(s);
            for (const auto& kv : v) {
                if (left-- == 0) break;
                list.next();
                s += '[';
                Value<Key>::put(s, kv.first);
                s += ',';
                Value<Mapped>::put(s, kv.second);
                s += ']';
            }
            list.end();
        }
    }
};
template <class K, class V> struct Value<std::map<K, V>> : MapValue<std::map<K, V>> {};
template <class K, class V> struct Value<std::unordered_map<K, V>> : MapValue<std::unordered_map<K, V>> {};

// lists: E is the type of an element
template <class E> struct ListValue : Compound {
    static constexpr Kind kind = std::is_same<E, std::complex<float>>::value ? Kind::Const : Value<E>::listKind;
    static constexpr const StructTable& (*rows)() = kind == Kind::Table ? Value<E>::rows : nullptr;
    static void putMany(std::string& s, const E* first, size_t n, bool newest) {
        if constexpr (std::is_same<E, std::complex<float>>::value) webschema::detail::vconst(s, reinterpret_cast<const float*>(first), n, kMaxPoints);
        else putArray(s, first, n, sizeof(E), OpsOf<E>::ops.put, Value<E>::listCap, newest);
    }
};
template <class E> struct Value<std::vector<E>> : ListValue<E> {
    static void put(std::string& s, const std::vector<E>& v, bool newest = false) { ListValue<E>::putMany(s, v.data(), v.size(), newest); }
};
template <class E, size_t N> struct Value<std::array<E, N>> : ListValue<E> {
    static void put(std::string& s, const std::array<E, N>& v, bool newest = false) { ListValue<E>::putMany(s, v.data(), N, newest); }
};
template <class E, size_t N> struct Value<E[N]> : ListValue<E> {
    static void put(std::string& s, const E (&v)[N], bool newest = false) { ListValue<E>::putMany(s, v, N, newest); }
};
// lists whose elements are not side by side in memory
template <class C, class E> struct SpreadListValue : ListValue<E> {
    static void put(std::string& s, const C& v, bool newest = false) {
        const size_t cap = Value<E>::listCap;
        const size_t from = newest && v.size() > cap ? v.size() - cap : 0;
        webschema::detail::Arr list(s);
        for (size_t i = from; i < v.size() && i - from < cap; i++) {
            list.next();
            Value<E>::put(s, v[i]);
        }
        list.end();
    }
};
template <> struct Value<std::vector<bool>> : SpreadListValue<std::vector<bool>, bool> {};
template <class E> struct Value<std::deque<E>> : SpreadListValue<std::deque<E>, E> {};

// ---- the entry of a type in the tables (Newest: a list kept oldest first, of which the cap keeps the newest)
template <class T, bool Newest> struct OpsOf {
    using V = Value<std::remove_const_t<T>>;
    static void put(std::string& s, const void* value) {
        if constexpr (Newest) V::put(s, *static_cast<const T*>(value), true);
        else V::put(s, *static_cast<const T*>(value));
    }
    static void read(const JN& j, void* value) { webimport::rd(j, *static_cast<T*>(value), 0); }
    static constexpr ValueOps ops{&put, &read, V::kind, V::rows};
};

template <class T, auto Pixels, auto Width, auto Height> struct ImageOf {
    static void put(std::string& s, const void* record) {
        const T& v = *static_cast<const T*>(record);
        webschema::detail::vimage(s, (v.*Pixels).data(), (v.*Pixels).size(), (int)(v.*Width), (int)(v.*Height));
    }
    static void read(const JN& j, void* record) {
        T& v = *static_cast<T*>(record);
        webimport::rdImage(j, v.*Pixels, v.*Width, v.*Height);
    }
    static constexpr ImageOps ops{&put, &read};
};

}  // namespace webfields

}  // namespace dect2

// ---- the words of the generated file. WEB_TABLE opens the table of one struct, WEB_END closes it.
#define WEB_STRUCT(T) \
    template <> struct HasTable<T> : std::true_type {}; \
    template <> const StructTable& tableOf<T>();
#define WEB_TABLE(T) \
    template <> const StructTable& tableOf<T>() { \
        using Record = T; \
        static constexpr const char* recordName = #T; \
        static constexpr Field fields[] = {
#define WEB_TABLE_EMPTY(T)   /* a struct with no member that can be written */ \
    template <> const StructTable& tableOf<T>() { \
        static constexpr StructTable table{#T, nullptr, 0, "", nullptr}; \
        return table; \
    }
#define WEB_FIELD(member, label, unit) {#member, label, unit, &OpsOf<decltype(Record::member)>::ops, (uint32_t)offsetof(Record, member)},
#define WEB_FIELD_NEWEST(member, label, unit) {#member, label, unit, &OpsOf<decltype(Record::member), true>::ops, (uint32_t)offsetof(Record, member)},
#define WEB_IMAGE(pixels, width, height) &ImageOf<Record, &Record::pixels, &Record::width, &Record::height>::ops
#define WEB_END(map, image) \
        }; \
        static constexpr StructTable table{recordName, fields, (int)(sizeof fields / sizeof *fields), map, image}; \
        return table; \
    }
