// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The reader of the web panel JSON (dect2/results/web_import.h): a small JSON parser, the PNG of the exporter's pictures, and the panel.
#include "dect2/results/web_import.h"
#include "dect2/common/endian.h"
#include "dect2/t2/t2rx.h"
#include <cstdlib>
#include <cstring>

namespace dect2 {
namespace webimport {

const JN* JN::get(const char* key) const {
    if (k != Obj) return nullptr;
    for (const auto& kv : o) if (kv.first == key) return &kv.second;
    return nullptr;
}

namespace {

struct Parser {
    const char* p;
    const char* e;
    int depth = 0;
    void ws() { while (p < e && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) p++; }
    bool lit(const char* w) { const size_t n = std::strlen(w); if ((size_t)(e - p) < n || std::memcmp(p, w, n) != 0) return false; p += n; return true; }
    static int hex(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }
    bool hex4(unsigned& v) {
        if (e - p < 4) return false;
        v = 0;
        for (int i = 0; i < 4; i++) { const int h = hex(p[i]); if (h < 0) return false; v = v << 4 | (unsigned)h; }
        p += 4;
        return true;
    }
    static void utf8(std::string& s, unsigned c) {
        if (c < 0x80) s += (char)c;
        else if (c < 0x800) { s += (char)(0xC0 | c >> 6); s += (char)(0x80 | (c & 63)); }
        else if (c < 0x10000) { s += (char)(0xE0 | c >> 12); s += (char)(0x80 | (c >> 6 & 63)); s += (char)(0x80 | (c & 63)); }
        else { s += (char)(0xF0 | c >> 18); s += (char)(0x80 | (c >> 12 & 63)); s += (char)(0x80 | (c >> 6 & 63)); s += (char)(0x80 | (c & 63)); }
    }
    bool string(std::string& s) {
        if (p >= e || *p != '"') return false;
        p++;
        while (p < e && *p != '"') {
            if ((unsigned char)*p < 0x20) return false;
            if (*p != '\\') { s += *p++; continue; }
            if (++p >= e) return false;
            const char c = *p++;
            switch (c) {
            case '"': s += '"'; break;
            case '\\': s += '\\'; break;
            case '/': s += '/'; break;
            case 'b': s += '\b'; break;
            case 'f': s += '\f'; break;
            case 'n': s += '\n'; break;
            case 'r': s += '\r'; break;
            case 't': s += '\t'; break;
            case 'u': {
                unsigned v = 0;
                if (!hex4(v)) return false;
                if (v >= 0xD800 && v < 0xDC00 && e - p >= 6 && p[0] == '\\' && p[1] == 'u') {   // a surrogate pair
                    const char* back = p;
                    p += 2;
                    unsigned lo = 0;
                    if (hex4(lo) && lo >= 0xDC00 && lo < 0xE000) v = 0x10000 + ((v - 0xD800) << 10) + (lo - 0xDC00);
                    else p = back;
                }
                utf8(s, v);
                break;
            }
            default: return false;
            }
        }
        if (p >= e) return false;
        p++;
        return true;
    }
    bool number(JN& n) {
        const char* s = p;
        bool frac = false;
        if (p < e && *p == '-') p++;
        if (p >= e || !(*p >= '0' && *p <= '9')) return false;
        while (p < e && ((*p >= '0' && *p <= '9') || *p == '.' || *p == 'e' || *p == 'E' || *p == '+' || *p == '-')) {
            if (*p == '.' || *p == 'e' || *p == 'E') frac = true;
            p++;
        }
        const std::string t(s, p);
        n.k = JN::Num;
        n.num = std::strtod(t.c_str(), nullptr);
        if (!frac) {
            n.isInt = true;
            if (t[0] == '-') { n.i = std::strtoll(t.c_str(), nullptr, 10); n.u = (unsigned long long)n.i; }
            else { n.u = std::strtoull(t.c_str(), nullptr, 10); n.i = (long long)n.u; }
        } else n.i = (long long)n.num;
        return true;
    }
    bool value(JN& v) {
        ws();
        if (p >= e) return false;
        switch (*p) {
        case '{': {
            if (++depth > 64) return false;
            p++;
            v.k = JN::Obj;
            ws();
            if (p < e && *p == '}') { p++; depth--; return true; }
            for (;;) {
                ws();
                std::string key;
                if (!string(key)) return false;
                ws();
                if (p >= e || *p != ':') return false;
                p++;
                v.o.emplace_back(std::move(key), JN());
                if (!value(v.o.back().second)) return false;
                ws();
                if (p < e && *p == ',') { p++; continue; }
                if (p < e && *p == '}') { p++; depth--; return true; }
                return false;
            }
        }
        case '[': {
            if (++depth > 64) return false;
            p++;
            v.k = JN::Arr;
            ws();
            if (p < e && *p == ']') { p++; depth--; return true; }
            for (;;) {
                v.a.emplace_back();
                if (!value(v.a.back())) return false;
                ws();
                if (p < e && *p == ',') { p++; continue; }
                if (p < e && *p == ']') { p++; depth--; return true; }
                return false;
            }
        }
        case '"': v.k = JN::Str; return string(v.str);
        case 't': if (!lit("true")) return false; v.k = JN::Bool; v.b = true; v.num = 1; v.i = 1; return true;
        case 'f': if (!lit("false")) return false; v.k = JN::Bool; v.b = false; return true;
        case 'n': if (!lit("null")) return false; v.k = JN::Null; return true;
        default: return number(v);
        }
    }
};

bool unbase64(const char* s, size_t n, std::vector<uint8_t>& out) {
    out.clear();
    out.reserve(n / 4 * 3);
    uint32_t acc = 0;
    int bits = 0;
    for (size_t i = 0; i < n; i++) {
        const char c = s[i];
        int v;
        if (c >= 'A' && c <= 'Z') v = c - 'A';
        else if (c >= 'a' && c <= 'z') v = c - 'a' + 26;
        else if (c >= '0' && c <= '9') v = c - '0' + 52;
        else if (c == '+') v = 62;
        else if (c == '/') v = 63;
        else if (c == '=') break;
        else return false;
        acc = acc << 6 | (uint32_t)v;
        bits += 6;
        if (bits >= 8) { bits -= 8; out.push_back((uint8_t)(acc >> bits & 0xFF)); }
    }
    return true;
}

}  // namespace

bool parse(const std::string& text, JN& out) {
    out = JN();
    Parser ps{text.data(), text.data() + text.size()};
    if (!ps.value(out)) { out = JN(); return false; }
    ps.ws();
    return ps.p == ps.e;
}

// The exporter's PNG (web_schema.cpp pngStored): 8-bit grey or RGB, one zlib stream of stored blocks, filter 0 on every row
bool decodeImageUrl(const std::string& url, std::vector<uint8_t>& px, int& w, int& h) {
    static const char kHead[] = "data:image/png;base64,";
    if (url.compare(0, sizeof kHead - 1, kHead) != 0) return false;
    std::vector<uint8_t> png;
    if (!unbase64(url.data() + sizeof kHead - 1, url.size() - (sizeof kHead - 1), png)) return false;
    static const uint8_t kSig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    if (png.size() < 8 + 25 || std::memcmp(png.data(), kSig, 8) != 0) return false;
    size_t at = 8;
    int ch = 0;
    w = h = 0;
    std::vector<uint8_t> z;
    while (at + 12 <= png.size()) {
        const uint32_t len = endian::loadBe32(&png[at]);
        if (len > png.size() - at - 12) return false;
        const uint8_t* type = &png[at + 4];
        const uint8_t* d = &png[at + 8];
        if (std::memcmp(type, "IHDR", 4) == 0) {
            if (len < 13 || d[8] != 8 || (d[9] != 0 && d[9] != 2) || d[12] != 0) return false;   // 8 bits, grey or RGB, not interlaced
            w = (int)endian::loadBe32(d); h = (int)endian::loadBe32(d + 4);
            ch = d[9] == 2 ? 3 : 1;
        } else if (std::memcmp(type, "IDAT", 4) == 0) z.insert(z.end(), d, d + len);
        else if (std::memcmp(type, "IEND", 4) == 0) break;
        at += 12 + len;
    }
    if (w <= 0 || h <= 0 || w > 16384 || h > 16384 || z.size() < 2) return false;
    std::vector<uint8_t> raw;
    size_t q = 2;   // past the zlib header
    for (;;) {   // stored blocks only: BFINAL/BTYPE, LEN, NLEN, the bytes
        if (q + 5 > z.size()) return false;
        const uint8_t hd = z[q];
        if ((hd >> 1 & 3) != 0) return false;   // compressed: not the exporter's
        const unsigned n = z[q + 1] | (unsigned)z[q + 2] << 8, nn = z[q + 3] | (unsigned)z[q + 4] << 8;
        if ((n ^ 0xFFFF) != nn || q + 5 + n > z.size()) return false;
        raw.insert(raw.end(), z.begin() + (long)q + 5, z.begin() + (long)(q + 5 + n));
        q += 5 + n;
        if (hd & 1) break;
    }
    const size_t row = (size_t)w * (size_t)ch;
    if (raw.size() < (row + 1) * (size_t)h) return false;
    px.resize(row * (size_t)h);
    for (int y = 0; y < h; y++) {
        if (raw[(row + 1) * (size_t)y] != 0) return false;   // filter 0 (none)
        std::memcpy(&px[row * (size_t)y], &raw[(row + 1) * (size_t)y + 1], row);
    }
    return true;
}

bool panelImport(const std::string& json, RxTelemetry& rx) {
    JN j;
    if (!parse(json, j) || j.k != JN::Obj) return false;
    const JN* sd = j.get("standard");
    if (!sd || sd->k != JN::Num) return false;
    rx = RxTelemetry();
    rx.standard = (int)sd->i;
    if (const JN* t = j.get("top")) rdTop(*t, rx);
    else if (const JN* c = j.get("common")) {   // a server without the top block: what the common block names as the members are
        const JN* x;
        if ((x = c->get("seq"))) rd(*x, rx.seq, 0);
        if ((x = c->get("state"))) rd(*x, rx.state, 0);
        if ((x = c->get("cfoHz"))) rd(*x, rx.cfoHz, 0);
        if ((x = c->get("blocksOk"))) rd(*x, rx.blocksOk, 0);
        if ((x = c->get("blocksBad"))) rd(*x, rx.blocksBad, 0);
    }
    rx.standard = (int)sd->i;
    if (const JN* f = j.get("fields")) rdMode(*f, rx.standard, rx);
    return true;
}

}  // namespace webimport
}  // namespace dect2
