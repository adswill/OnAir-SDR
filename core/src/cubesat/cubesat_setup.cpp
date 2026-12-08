// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Automatic receiver settings from the transmitter table: see cubesat_setup.h.
#include "dect2/cubesat/cubesat_setup.h"
#include "dect2/cubesat/cubesat_more.h"
#include <cctype>
#include <cmath>
#include <cstdio>

namespace dect2 {
namespace cubesat {

namespace {

// upper case letters and digits only, so "AX.25", "AX25" and "ax-25" read the same
std::string squash(const std::string& s) {
    std::string out;
    for (char c : s)
        if (std::isalnum((unsigned char)c)) out += (char)std::toupper((unsigned char)c);
    return out;
}
bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }
std::string textOf(const TxEntry& t) { return squash(t.mode) + " " + squash(t.desc); }

} // namespace

std::vector<const TxEntry*> txFor(int norad) {
    std::vector<const TxEntry*> v;
    for (const TxEntry& t : txTable())
        if (t.norad == norad) v.push_back(&t);
    return v;
}

bool receiverDecodes(const TxEntry& t) {
    if (!decodable(t)) return false;
    if (t.mod == ModAfsk) return t.baud == 1200 || t.baud == 4800;
    return t.mod == ModFsk && t.baud >= 600 && t.baud <= 19200;
}

int statedFraming(const TxEntry& t) {
    const std::string s = textOf(t);
    const bool afsk1200 = t.mod == ModAfsk && t.baud == 1200;
    // USP carries AX.25 inside, so it is looked for first
    if (t.hint == HintUsp || has(s, "USP")) return Usp;
    if (has(s, "AX100MODE6")) return Ax100Mode6;
    if (t.hint == HintAx100M5 || has(s, "AX100")) return Ax100Mode5;
    if (has(s, "MOBITEX")) return Mobitex;
    if (has(s, "NGHAM")) return Ngham;
    if (has(s, "U482C")) return U482c;
    if (has(s, "CCSDS")) return has(s, "CONCAT") || has(s, "CONV") ? CcsdsConcat : CcsdsRs;
    if (t.hint == HintG3ruh || t.hint == HintAx25 || has(s, "G3RUH") || has(s, "AX25") || has(s, "APRS"))
        return afsk1200 ? Ax25Afsk1200 : Ax25G3ruh;
    return -1;
}

std::vector<int> txFramings(const TxEntry& t) {
    if (!receiverDecodes(t)) return {};
    if (t.mod == ModAfsk && t.baud == 1200) return {Ax25Afsk1200};   // Bell 202 tones: AX.25 only
    const int f = statedFraming(t);
    if (f >= 0) return {f};
    return {Ax25G3ruh, Ax100Mode5, Ax100Mode6, CcsdsRs, U482c, CcsdsConcat, Usp, Ngham, Mobitex};
}

bool maybeUnscrambledAx25(const TxEntry& t) {
    if (t.mod != ModFsk || !receiverDecodes(t)) return false;
    const int f = statedFraming(t);
    if (f < 0) return true;
    return f == Ax25G3ruh && t.hint != HintG3ruh && !has(textOf(t), "G3RUH");
}

int mobitexVariantFor(const TxEntry& t) {
    const std::string n = squash(t.name);
    if (n == "BEESAT" || n == "BEESAT1") return MobitexBeesat1;
    if (n == "BEESAT9") return MobitexBeesat9;
    return MobitexDefault;
}

std::string fieldDecoderFor(const TxEntry& t) {
    if (t.norad == 39430) return "GOMX-1";
    switch (statedFraming(t)) {
    case Ax25Afsk1200: case Ax25G3ruh: case Usp: return "AX.25 header";
    case Ax100Mode5: case Ax100Mode6: case U482c: return "CSP header";
    default: return "";
    }
}

const TxEntry* chooseTx(int norad, double dialHz) {
    const TxEntry* best = nullptr;
    for (const TxEntry* t : txFor(norad)) {
        if (!receiverDecodes(*t)) continue;
        if (!best || (dialHz > 0 && std::fabs(t->hz - dialHz) < std::fabs(best->hz - dialHz))) best = t;
    }
    return best;
}

std::string describeTx(const TxEntry& t) {
    static const char* const names[kNumFramings] = {"AX.25", "AX.25", "AX100 Mode 5", "AX100 Mode 6", "CCSDS", "U482C", "CCSDS concatenated", "USP", "NGHam", "Mobitex"};
    const int f = statedFraming(t);
    std::string mod = t.mode.substr(0, t.mode.find(' '));
    if (mod.empty() || mod == "user") mod = modName(t.mod);
    char b[96];
    snprintf(b, sizeof b, " %d baud, %.3f MHz", t.baud, t.hz / 1e6);
    std::string s = std::string(f >= 0 ? names[f] : "any framing") + ", " + mod + b;
    const std::string fd = fieldDecoderFor(t);
    if (!fd.empty()) s += " (field decoder: " + fd + ")";
    return s;
}

} // namespace cubesat
} // namespace dect2
