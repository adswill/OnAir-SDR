// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdr/hdr_psd.h"
#include <cstring>

namespace dect2 { namespace hdr {

namespace {
void utf8(std::string& s, uint32_t c) {
    if (c < 0x80) s += (char)c;
    else if (c < 0x800) { s += (char)(0xC0 | (c >> 6)); s += (char)(0x80 | (c & 63)); }
    else if (c < 0x10000) { s += (char)(0xE0 | (c >> 12)); s += (char)(0x80 | ((c >> 6) & 63)); s += (char)(0x80 | (c & 63)); }
    else { s += (char)(0xF0 | (c >> 18)); s += (char)(0x80 | ((c >> 12) & 63)); s += (char)(0x80 | ((c >> 6) & 63)); s += (char)(0x80 | (c & 63)); }
}

// A string in the frame's encoding (0: ISO 8859-1, 1: UTF-16 with a byte order mark), up to its terminator or the end. Moves `at` past it.
std::string text(const uint8_t* p, size_t n, size_t& at, int encoding) {
    std::string s;
    if (encoding != 1) {
        while (at < n && p[at]) utf8(s, p[at++]);
        if (at < n) at++;
        return s;
    }
    bool big = false;
    if (at + 2 <= n && ((p[at] == 0xFF && p[at + 1] == 0xFE) || (p[at] == 0xFE && p[at + 1] == 0xFF))) { big = p[at] == 0xFE; at += 2; }
    auto unit = [&](size_t i) { return (uint32_t)(big ? (p[i] << 8) | p[i + 1] : (p[i + 1] << 8) | p[i]); };
    while (at + 2 <= n) {
        uint32_t c = unit(at);
        at += 2;
        if (!c) break;
        if (c >= 0xD800 && c < 0xDC00 && at + 2 <= n && unit(at) >= 0xDC00 && unit(at) < 0xE000) {
            c = 0x10000 + ((c - 0xD800) << 10) + (unit(at) - 0xDC00);
            at += 2;
        }
        utf8(s, c);
    }
    return s;
}

void textFrame(std::vector<uint8_t>& out, const char* id, const std::string& value) {
    if (value.empty()) return;
    const std::string v = value.substr(0, 127);
    out.insert(out.end(), id, id + 4);
    const uint32_t n = (uint32_t)v.size() + 1;
    for (int i = 3; i >= 0; i--) out.push_back((uint8_t)(n >> (8 * i)));
    out.insert(out.end(), {0, 0, 0});   // two flag bytes, then the encoding: ISO 8859-1
    out.insert(out.end(), v.begin(), v.end());
}
}

std::vector<uint8_t> id3Tag(const std::string& title, const std::string& artist, const std::string& album, const std::string& genre,
                            int xhdrLot, uint32_t xhdrMime) {
    std::vector<uint8_t> body;
    textFrame(body, "TIT2", title);
    textFrame(body, "TPE1", artist);
    textFrame(body, "TALB", album);
    textFrame(body, "TCON", genre);
    if (xhdrLot >= 0) {   // frame size 8, no flags; content type, action 0 (show), 2 parameter bytes: the file identifier
        body.insert(body.end(), {'X', 'H', 'D', 'R', 0, 0, 0, 8, 0, 0});
        for (int i = 0; i < 4; i++) body.push_back((uint8_t)(xhdrMime >> (8 * i)));
        body.insert(body.end(), {0, 2, (uint8_t)xhdrLot, (uint8_t)(xhdrLot >> 8)});
    }
    std::vector<uint8_t> tag = {'I', 'D', '3', 3, 0, 0};
    for (int i = 3; i >= 0; i--) tag.push_back((uint8_t)((body.size() >> (7 * i)) & 0x7F));
    tag.insert(tag.end(), body.begin(), body.end());
    return tag;
}

bool parseId3(const uint8_t* p, size_t n, PsdTag& out) {
    if (n < 10 || std::memcmp(p, "ID3", 3) != 0 || p[3] != 3 || p[5] != 0) return false;
    size_t size = 0;
    for (int i = 6; i < 10; i++) size = (size << 7) | (p[i] & 0x7F);
    if (size > n - 10) return false;
    const size_t end = size + 10;
    out = PsdTag();
    for (size_t at = 10; at + 10 <= end && p[at];) {
        const std::string id((const char*)p + at, 4);
        const size_t len = ((size_t)p[at + 4] << 24) | ((size_t)p[at + 5] << 16) | ((size_t)p[at + 6] << 8) | p[at + 7];
        at += 10;
        if (len > end - at) break;
        const uint8_t* f = p + at;
        at += len;
        if (len == 0) continue;
        size_t k = 1;
        const int enc = f[0];
        if (id == "XHDR") {                   // content type, action, parameter count, parameters
            if (len >= 4) out.xhdrMime = (uint32_t)f[0] | (uint32_t)f[1] << 8 | (uint32_t)f[2] << 16 | (uint32_t)f[3] << 24;
            if (len < 6 || len != 6u + f[5]) continue;
            if (f[4] == 0 && f[5] == 2) out.xhdrLot = f[6] | f[7] << 8;
            else if (f[4] == 1 && f[5] == 0) out.xhdrDrop = true;
        } else if (id == "TIT2") out.title = text(f, len, k, enc);
        else if (id == "TPE1") out.artist = text(f, len, k, enc);
        else if (id == "TALB") out.album = text(f, len, k, enc);
        else if (id == "TCON") out.genre = text(f, len, k, enc);
        else if (id == "COMM" && len > 4) {   // encoding, language, short description, text
            k = 4;
            const std::string desc = text(f, len, k, enc);
            out.comment = text(f, len, k, enc);
            if (out.comment.empty()) out.comment = desc;
        } else if (id == "UFID") {            // owner, then the identifier
            k = 0;
            const std::string owner = text(f, len, k, 0);
            out.ufid = owner;
            if (k < len) {
                out.ufid += ' ';
                for (; k < len; k++) utf8(out.ufid, f[k]);
            }
        } else if (id == "COMR") {            // price, valid until (8), contact URL, received as, seller, description
            out.comPrice = text(f, len, k, 0);
            if (len - k < 8) continue;
            out.comValid.assign((const char*)f + k, 8);
            k += 8;
            out.comUrl = text(f, len, k, 0);
            if (k >= len) continue;
            k++;
            out.comSeller = text(f, len, k, enc);
            out.comDesc = text(f, len, k, enc);
        }
    }
    return true;
}

}} // namespace dect2::hdr
