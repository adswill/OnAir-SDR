// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The reader of the panel JSON that web_schema.h writes (5.4): the desktop app as a client of onair-server fills its own RxTelemetry, and
// so its own screens, from the server's results. A struct is read with the field table it is written with
// (core/src/results/web_fields.h); the templates here read numbers, text and every container. A member type no template
// reads (a const member, a function) is left as it is: rd(..., long) below.
#pragma once
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <limits>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace dect2 {
struct RxTelemetry;
namespace webimport {

// A parsed JSON value. Integers keep their exact value too (counters above 2^53).
struct JN {
    enum Kind { Null, Num, Str, Bool, Arr, Obj } k = Null;
    double num = 0;
    long long i = 0;
    unsigned long long u = 0;
    bool isInt = false, b = false;
    std::string str;
    std::vector<JN> a;
    std::vector<std::pair<std::string, JN>> o;
    const JN* get(const char* key) const;
};
bool parse(const std::string& text, JN& out);   // RFC 8259; nesting up to 64; false: not JSON

// The whole panel ({"standard","common","fields", "top"}) into rx (reset first). False: not a panel.
bool panelImport(const std::string& json, RxTelemetry& rx);

// A "data:image/png;base64,..." picture as the exporter writes it (8-bit grey or RGB, stored deflate blocks) back to its pixels
bool decodeImageUrl(const std::string& url, std::vector<uint8_t>& px, int& w, int& h);

// with the tables of web_schema_gen.cpp
void rdTop(const JN& j, RxTelemetry& rx);
bool rdMode(const JN& j, int standard, RxTelemetry& rx);

// ---- the readers. The last argument picks: int for these, long for the catch-all, so a reader that fits always wins.
template <class T> inline void rd(const JN&, T&, long) {}

template <class T, std::enable_if_t<(std::is_arithmetic<T>::value || std::is_enum<T>::value) && !std::is_const<T>::value, int> = 0>
inline void rd(const JN& j, T& out, int) {
    if (j.k == JN::Bool) { out = static_cast<T>(j.b ? 1 : 0); return; }
    if (j.k == JN::Null) { if constexpr (std::is_floating_point<T>::value) out = std::numeric_limits<T>::quiet_NaN(); return; }
    if (j.k != JN::Num) return;
    if constexpr (std::is_same<T, bool>::value) out = j.num != 0;
    else if constexpr (std::is_enum<T>::value) out = static_cast<T>(j.i);
    else if constexpr (std::is_integral<T>::value) {
        if (j.isInt) out = std::is_signed<T>::value ? static_cast<T>(j.i) : static_cast<T>(j.u);
        else if (std::isfinite(j.num) && std::fabs(j.num) < 9.2e18) out = static_cast<T>((long long)j.num);
    } else out = static_cast<T>(j.num);
}

inline void rd(const JN& j, std::string& out, int) { if (j.k == JN::Str) out = j.str; else if (j.k == JN::Null) out.clear(); }

template <class F> inline void rd(const JN& j, std::complex<F>& out, int) {
    if (j.k == JN::Arr && j.a.size() == 2) out = std::complex<F>((F)j.a[0].num, (F)j.a[1].num);
}

// I/Q points: the exporter writes a flat [i,q,i,q,...] array (vconst)
template <class C> inline void rdFlatIq(const JN& j, C* out, size_t cap, size_t& n) {
    n = 0;
    if (j.k != JN::Arr) return;
    for (size_t k = 0; k + 1 < j.a.size() && n < cap; k += 2) out[n++] = C((typename C::value_type)j.a[k].num, (typename C::value_type)j.a[k + 1].num);
}
template <class F, class A> inline void rd(const JN& j, std::vector<std::complex<F>, A>& out, int) {
    if (j.k != JN::Arr) { if (j.k == JN::Null) out.clear(); return; }
    if (!j.a.empty() && j.a[0].k == JN::Arr) { out.resize(j.a.size()); for (size_t k = 0; k < j.a.size(); k++) rd(j.a[k], out[k], 0); return; }
    out.resize(j.a.size() / 2);
    size_t n = 0;
    rdFlatIq(j, out.data(), out.size(), n);
    out.resize(n);
}
template <class F, size_t N> inline void rd(const JN& j, std::array<std::complex<F>, N>& out, int) { size_t n = 0; rdFlatIq(j, out.data(), N, n); }
template <class F, size_t N> inline void rd(const JN& j, std::complex<F> (&out)[N], int) { size_t n = 0; rdFlatIq(j, out, N, n); }

template <class A> inline void rd(const JN& j, std::vector<bool, A>& out, int) {
    if (j.k != JN::Arr) { if (j.k == JN::Null) out.clear(); return; }
    out.resize(j.a.size());
    for (size_t k = 0; k < j.a.size(); k++) out[k] = j.a[k].k == JN::Bool ? j.a[k].b : j.a[k].num != 0;
}
template <class T, class A> inline void rd(const JN& j, std::vector<T, A>& out, int) {
    if constexpr (std::is_default_constructible<T>::value && std::is_move_assignable<T>::value) {
        if (j.k != JN::Arr) { if (j.k == JN::Null) out.clear(); return; }
        out.resize(j.a.size());
        for (size_t k = 0; k < j.a.size(); k++) rd(j.a[k], out[k], 0);
    }
}
template <class T, class A> inline void rd(const JN& j, std::deque<T, A>& out, int) {
    if constexpr (std::is_default_constructible<T>::value) {
        if (j.k != JN::Arr) { if (j.k == JN::Null) out.clear(); return; }
        out.resize(j.a.size());
        for (size_t k = 0; k < j.a.size(); k++) rd(j.a[k], out[k], 0);
    }
}
template <class T, class A> inline void rd(const JN& j, std::list<T, A>& out, int) {
    if constexpr (std::is_default_constructible<T>::value) {
        if (j.k != JN::Arr) { if (j.k == JN::Null) out.clear(); return; }
        out.clear();
        for (const JN& e : j.a) { out.emplace_back(); rd(e, out.back(), 0); }
    }
}
template <class T, size_t N> inline void rd(const JN& j, std::array<T, N>& out, int) {
    if (j.k != JN::Arr) return;
    for (size_t k = 0; k < N && k < j.a.size(); k++) rd(j.a[k], out[k], 0);
}
template <class T, size_t N> inline void rd(const JN& j, T (&out)[N], int) {
    if (j.k != JN::Arr) return;
    for (size_t k = 0; k < N && k < j.a.size(); k++) rd(j.a[k], out[k], 0);
}
template <class S> inline void rdSet(const JN& j, S& out) {
    using T = typename S::value_type;
    if constexpr (std::is_default_constructible<T>::value) {
        if (j.k != JN::Arr) { if (j.k == JN::Null) out.clear(); return; }
        out.clear();
        for (const JN& e : j.a) { T t{}; rd(e, t, 0); out.insert(std::move(t)); }
    }
}
template <class T, class C, class A> inline void rd(const JN& j, std::set<T, C, A>& out, int) { rdSet(j, out); }
template <class T, class H, class E, class A> inline void rd(const JN& j, std::unordered_set<T, H, E, A>& out, int) { rdSet(j, out); }
template <class X, class Y> inline void rd(const JN& j, std::pair<X, Y>& out, int) {
    if (j.k == JN::Arr && j.a.size() == 2) { rd(j.a[0], out.first, 0); rd(j.a[1], out.second, 0); }
}
// maps: an object when the key is text, else [[key,value],...]
template <class M> inline void rdMap(const JN& j, M& out) {
    using K = typename M::key_type;
    using V = typename M::mapped_type;
    if constexpr (std::is_default_constructible<K>::value && std::is_default_constructible<V>::value) {
        if (j.k == JN::Null) { out.clear(); return; }
        if (j.k == JN::Obj) {
            if constexpr (std::is_same<K, std::string>::value) {
                out.clear();
                for (const auto& kv : j.o) { V v{}; rd(kv.second, v, 0); out.emplace(kv.first, std::move(v)); }
            }
        } else if (j.k == JN::Arr) {
            out.clear();
            for (const JN& e : j.a) {
                if (e.k != JN::Arr || e.a.size() != 2) continue;
                K key{}; V v{};
                rd(e.a[0], key, 0); rd(e.a[1], v, 0);
                out.emplace(std::move(key), std::move(v));
            }
        }
    }
}
template <class K, class V, class C, class A> inline void rd(const JN& j, std::map<K, V, C, A>& out, int) { rdMap(j, out); }
template <class K, class V, class H, class E, class A> inline void rd(const JN& j, std::unordered_map<K, V, H, E, A>& out, int) { rdMap(j, out); }
// (a shared_ptr<const T> is how a receiver hands out a list it no longer changes, a pager's pages for one: read into a new object)
template <class T> inline void rd(const JN& j, std::shared_ptr<T>& out, int) {
    if (j.k == JN::Null) { out.reset(); return; }
    using U = std::remove_const_t<T>;
    if constexpr (std::is_default_constructible<U>::value && !std::is_abstract<U>::value) {
        if constexpr (std::is_const<T>::value) {
            auto p = std::make_shared<U>();
            rd(j, *p, 0);
            out = std::move(p);
        } else {
            if (!out) out = std::make_shared<T>();
            rd(j, *out, 0);
        }
    }
}
template <class T, class D> inline void rd(const JN& j, std::unique_ptr<T, D>& out, int) {
    if (j.k == JN::Null) { out.reset(); return; }
    if constexpr (std::is_default_constructible<T>::value && !std::is_abstract<T>::value && !std::is_const<T>::value && std::is_same<D, std::default_delete<T>>::value) {
        if (!out) out = std::make_unique<T>();
        rd(j, *out, 0);
    }
}
template <class T> inline void rd(const JN& j, std::optional<T>& out, int) {
    if (j.k == JN::Null) { out.reset(); return; }
    if constexpr (std::is_default_constructible<T>::value) {
        if (!out) out.emplace();
        rd(j, *out, 0);
    }
}

// a picture member (is_image in the generator): the PNG back to the byte vector and its size
template <class P, class W, class H> inline void rdImage(const JN& j, P& px, W& w, H& h) {
    if (j.k != JN::Str) return;
    std::vector<uint8_t> v;
    int ww = 0, hh = 0;
    if (!decodeImageUrl(j.str, v, ww, hh)) return;
    px.assign(v.begin(), v.end());
    w = static_cast<W>(ww);
    h = static_cast<H>(hh);
}

}  // namespace webimport
}  // namespace dect2
