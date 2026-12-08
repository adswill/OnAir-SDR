// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch17 devices as code text, with the record each must give. A frame marked `sync` has one sync marker before its row,
// which code text cannot express.
#pragma once
#include "dect2/sensors/subghz.h"
#include <string>
#include <vector>

namespace dev17 {

struct Frame { unsigned num; std::string code, json; bool sync = false; };

// code text of a row given as '0' and '1' characters
inline std::string bits(const std::string& s) {
    std::string o = "{" + std::to_string(s.size()) + "}";
    for (size_t i = 0; i < s.size(); i += 4) {
        int v = 0;
        for (size_t k = 0; k < 4; k++) v = v << 1 | (i + k < s.size() && s[i + k] == '1');
        o += "0123456789abcdef"[v];
    }
    return o;
}
inline std::string num(unsigned v, int n) {
    std::string s;
    while (n--) s += (v >> n) & 1 ? '1' : '0';
    return s;
}
// every bit as a pair: 10 = 1, 01 = 0
inline std::string paired(const std::string& s) {
    std::string o;
    for (const char c : s) o += c == '1' ? "10" : "01";
    return o;
}
inline dect2::subghz::BitRows rowsOf(const Frame& f) {
    dect2::subghz::BitRows all, out;
    dect2::subghz::BitRows::parse(f.code, all);
    if (!f.sync) return all;
    out.addSync();
    for (unsigned i = 0; i < all[0].size(); i++) out.addBit(all[0].bit(i));
    return out;
}

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    // id 0x1234, command 0x56, sent complemented, then the trailing one
    f.push_back({30, bits(num(~0x123456u, 24) + "1"), R"({"model":"Generic-Remote","id":4660,"cmd":86,"tristate":"0Z0X01Z0ZZZX"})"});
    const std::string sw = num(1234567, 26) + "0" + "1" + num(5, 4);
    f.push_back({15, bits(paired(sw)), R"({"model":"KlikAanKlikUit-Switch","id":1234567,"unit":5,"group_call":"No","command":"On","dim":"No","dim_value":0})", true});
    std::string dim = paired(sw + num(9, 4));
    dim[54] = dim[55] = '1';
    f.push_back({15, bits(dim), R"({"model":"KlikAanKlikUit-Switch","id":1234567,"unit":5,"group_call":"No","command":"On","dim":"Yes","dim_value":9})", true});
    const std::string nx = num(1234567, 26) + "1" + "0" + "10" + "01";
    f.push_back({96, bits(paired(nx)), R"({"model":"Nexa-Security","id":1234567,"channel":1,"state":"OFF","unit":2,"group":1})", true});
    f.push_back({51, bits(paired(nx)), R"({"model":"Proove-Security","id":1234567,"channel":1,"state":"OFF","unit":2,"group":1})", true});
    f.push_back({14, "{8}00/{64}56123456780005e0", R"({"model":"Intertechno-Remote","id":"5612345678","slave":0,"master":14,"command":5})"});
    // house A, unit 1, on
    f.push_back({22, "{8}00/{32}609f00ff", R"({"model":"X10-RF","id":1,"channel":"A","state":"ON","data":"609f00ff","mic":"PARITY"})"});
    // n0 = 2, n1 = 9, n2 = 0xE; a value bit of 1 is sent as 10, 0 as 11
    std::string wm;
    for (const unsigned n : {2u, 9u, 14u})
        for (int k = 0; k < 4; k++) wm += (n >> k) & 1 ? "10" : "11";
    f.push_back({4, bits(wm + "0"), R"({"model":"Waveman-Switch","id":"C","channel":3,"button":2,"state":"ON"})"});
    f.push_back({1, "{8}00/{33}7c2603010", R"({"model":"Silvercrest-Remote","button":3})"});
    // system code 10101, key B, on
    std::string br;
    for (const char c : std::string("101010100010")) br += std::string("1") + c;
    f.push_back({24, bits(br + "1"), R"({"model":"Brennenstuhl-RCS2044","id":21,"key":"B","state":"ON"})"});
    return f;
}

}  // namespace dev17
