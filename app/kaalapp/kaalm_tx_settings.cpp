// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "kaalm_tx_settings.h"
#include "kaalm_tx.h"
#include "dect2/kaalm/profile.h"
#include <algorithm>
#include <cstdlib>
#include <sstream>

namespace kaalapp {

namespace {
std::string oneLine(std::string s) {
    for (char& c : s) if (c == '\n' || c == '\r') c = ' ';
    return s;
}
std::string cut(const std::string& s, size_t n) { return s.size() > n ? s.substr(0, n) : s; }
}  // namespace

std::string KaalmTxSettings::bioSent() const { return cut(bio, kKaalmBioCarried); }

void KaalmTxSettings::sanitize() {
    bool variant = false;   // a width-variant id of the profile table stays as it is; the old ids 0..10 keep their meaning
    for (int st = 1; st <= 2; st++)
        for (dect2::kaalm::ProfileId id : dect2::kaalm::profileList(st)) variant = variant || (int)id == profile;
    if (!variant) profile = std::max(0, std::min(10, profile));
    stations = std::max(1, std::min(kKaalmMaxUiStations, stations));
    { const auto& l = kaalmRateList(); if (std::find(l.begin(), l.end(), rateKbps) == l.end()) rateKbps = 24; }
    for (auto& s : slot) { s.name = cut(oneLine(s.name), 16); s.callsign = cut(oneLine(s.callsign), 12); s.file = oneLine(s.file); }
    nowPlaying = cut(oneLine(nowPlaying), 64);
    bio = cut(oneLine(bio), 1000);
    country = cut(oneLine(country), 2);
    language = cut(oneLine(language), 2);
    wavPath = oneLine(wavPath);
    wavSeconds = std::max(1, std::min(3600, wavSeconds));
    level = std::max(0.05f, std::min(1.f, level));
}

std::string KaalmTxSettings::text() const {
    std::ostringstream o;
    o << "profile=" << profile << "\n"
      << "rate=" << rateKbps << "\nstations=" << stations << "\n"
      << "slotB=" << (slotB ? 1 : 0) << "\n"
      << "titlesNow=" << (titlesAsNowPlaying ? 1 : 0) << "\n";
    for (int i = 0; i < 2; i++) {
        const char p = (char)('a' + i);
        o << "file_" << p << "=" << slot[i].file << "\nname_" << p << "=" << slot[i].name << "\ncall_" << p << "=" << slot[i].callsign << "\n";
    }
    o << "nowPlaying=" << nowPlaying << "\nbio=" << bio << "\ncountry=" << country << "\nlanguage=" << language << "\n"
      << "toWav=" << (toWav ? 1 : 0) << "\nwavPath=" << wavPath << "\nwavSeconds=" << wavSeconds << "\nlevel=" << level << "\n";
    return o.str();
}

KaalmTxSettings KaalmTxSettings::parse(const std::string& text) {
    KaalmTxSettings s;
    bool sawStations = false;
    std::istringstream in(text);
    std::string line;
    auto num = [](const std::string& v, double& out) { char* e = nullptr; const double d = strtod(v.c_str(), &e); if (e == v.c_str() || *e) return false; out = d; return true; };
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        double d = 0;
        if (k == "profile") { if (num(v, d)) s.profile = (int)d; }
        else if (k == "rate") { if (num(v, d)) s.rateKbps = (int)d; }
        else if (k == "stations") { if (num(v, d)) { s.stations = (int)d; sawStations = true; } }
        else if (k == "slotB") { if (num(v, d)) s.slotB = d != 0; }
        else if (k == "titlesNow") { if (num(v, d)) s.titlesAsNowPlaying = d != 0; }
        else if (k == "file_a") s.slot[0].file = v;
        else if (k == "file_b") s.slot[1].file = v;
        else if (k == "name_a") s.slot[0].name = v;
        else if (k == "name_b") s.slot[1].name = v;
        else if (k == "call_a") s.slot[0].callsign = v;
        else if (k == "call_b") s.slot[1].callsign = v;
        else if (k == "nowPlaying") s.nowPlaying = v;
        else if (k == "bio") s.bio = v;
        else if (k == "country") s.country = v;
        else if (k == "language") s.language = v;
        else if (k == "toWav") { if (num(v, d)) s.toWav = d != 0; }
        else if (k == "wavPath") s.wavPath = v;
        else if (k == "wavSeconds") { if (num(v, d)) s.wavSeconds = (int)d; }
        else if (k == "level") { if (num(v, d)) s.level = (float)d; }
    }
    if (!sawStations) kaalmMigrateProfile(std::max(0, std::min(10, s.profile)), s.slotB, s.rateKbps, s.stations);   // a file from before the rate list
    s.sanitize();
    return s;
}

}  // namespace kaalapp
