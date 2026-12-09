// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "settings.h"
#include "dect2/kaal/kaal_txgen.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>

namespace kaalapp {

namespace {
template <class T> T clampv(T v, T lo, T hi) { return std::max(lo, std::min(hi, v)); }
std::string cut(std::string s, size_t n) { if (s.size() > n) s.resize(n); return s; }
std::string flat(std::string s) { for (char& c : s) if (c == '\n' || c == '\r') c = ' '; return s; }
}  // namespace

std::string LinkConfig::problem() const {
    if (host.empty()) return "the SimTX address is empty";
    if (port < 1 || port > 65535) return "the port must be 1 to 65535";
    if (sampleRateHz < 48000) return "the sample rate must be at least 48000 Hz";
    if (sampleRateHz > 20e6) return "the sample rate must be 20 million Hz or less";
    return "";
}

dect2::TxNetConfig LinkConfig::net() const {
    dect2::TxNetConfig c;
    c.udp = false;
    c.toListener = true;
    c.host = host;
    c.port = port;
    c.modeId = "kaal";
    c.leadSec = 1.5;   // the socket holds 1.5 s of the signal: a stall of the link up to that long opens no hole in it
    return c;
}

void Settings::sanitize() {
    TxSettings& t = tx;
    t.callsign = cut(flat(t.callsign), 9);
    t.grid = cut(flat(t.grid), 6);
    t.text = cut(flat(t.text), 100);
    t.lat = clampv(std::isfinite(t.lat) ? t.lat : 0.0, -90.0, 90.0);
    t.lon = clampv(std::isfinite(t.lon) ? t.lon : 0.0, -180.0, 180.0);
    t.powerDbm = clampv(std::isfinite(t.powerDbm) ? t.powerDbm : 10.0, -40.0, 87.5);
    t.frame = t.frame == 3 ? 3 : 4;
    if (t.bitrate != 12 && t.bitrate != 16 && t.bitrate != 24 && t.bitrate != 32) t.bitrate = 16;
    t.v4Profile = clampv(t.v4Profile, 1, 4);
    t.v4Voice = clampv(t.v4Voice, 0, 4);
    t.sweepMode = clampv(t.sweepMode, 0, 2);
    t.audioSrc = clampv(t.audioSrc, 0, 3);
    t.toneHz = clampv(std::isfinite(t.toneHz) ? t.toneHz : 1000.0, 20.0, 8000.0);
    t.micGain = clampv(std::isfinite(t.micGain) ? t.micGain : 1.f, 0.f, 8.f);
    t.level = clampv(std::isfinite(t.level) ? t.level : 0.7f, 0.f, 1.f);
    if (link.host.empty()) link.host = "127.0.0.1";
    link.port = clampv(link.port, 1, 65535);
    link.sampleRateHz = clampv(std::isfinite(link.sampleRateHz) ? link.sampleRateHz : 48000.0, 48000.0, 20e6);
    uiScalePercent = clampv(uiScalePercent, 75, 200);
    for (SlotConfig& sc : slots) sc.sanitize();
    for (SlotConfig& sc : kaalmSlots) sc.sanitize();
    rx.directSampling = clampv(rx.directSampling, 0, 2);
    rx.upconverterMhz = clampv(std::isfinite(rx.upconverterMhz) ? rx.upconverterMhz : 0.0, 0.0, 1700.0);
}

void RxSettings::range(double& lo, double& hi) const {
    if (directSampling) { lo = 0.1; hi = 28.8; }
    else if (upconverterMhz > 0) { lo = 0.01; hi = std::max(lo, 1766.0 - upconverterMhz); }
    else { lo = 24.0; hi = 1766.0; }
}

std::string Settings::text() const {
    std::ostringstream o;
    o.precision(10);
    const TxSettings& t = tx;
    o << "callsign=" << flat(t.callsign) << "\ngrid=" << flat(t.grid) << "\ntext=" << flat(t.text) << "\nlat=" << t.lat << "\nlon=" << t.lon
      << "\npower=" << t.powerDbm << "\nbeacon=" << (int)t.beacon << "\nframe=" << t.frame << "\nbitrate=" << t.bitrate << "\nv4profile=" << t.v4Profile
      << "\nv4voice=" << t.v4Voice << "\nv4robust=" << (int)t.v4Robust << "\nsweepmode=" << t.sweepMode << "\naudiosrc=" << t.audioSrc << "\naudiodevice=" << flat(t.audioDevice)
      << "\naudiofile=" << flat(t.audioFile) << "\ntone=" << t.toneHz << "\nmicgain=" << t.micGain << "\nlevel=" << t.level
      << "\nhost=" << flat(link.host) << "\nport=" << link.port << "\nrate=" << link.sampleRateHz << "\nmatchrate=" << (int)link.matchSignal <<"\nuiscale=" << uiScalePercent
      << "\nrxds=" << rx.directSampling << "\nrxupconv=" << rx.upconverterMhz << "\n";
    for (int g = 0; g < 2; g++) for (int i = 0; i < (g ? kKaalmStationSlots : kSlotCount); i++) {
        const SlotConfig& sc = (g ? kaalmSlots : slots)[i];
        const std::string p = std::string(g ? "kaalm" : "slot") + (char)('a' + i) + ".";
        o << p << "name=" << flat(sc.serviceName) << "\n" << p << "usefile=" << (int)sc.useFileName << "\n" << p << "callsign=" << flat(sc.callsign) << "\n"
          << p << "shuffle=" << (int)sc.shuffle << "\n" << p << "repeat=" << (int)sc.repeat << "\n" << p << "seed=" << sc.seed << "\n"
          << p << "count=" << sc.tracks.size() << "\n";
        for (size_t k = 0; k < sc.tracks.size(); k++) o << p << "t" << k << "=" << flat(sc.tracks[k]) << "\n";
    }
    std::string out = o.str();
    return out;
}

Settings Settings::parse(const std::string& src) {
    std::map<std::string, std::string> kv;
    std::istringstream in(src);
    for (std::string line; std::getline(in, line);) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const size_t eq = line.find('=');
        if (eq == std::string::npos || eq == 0) continue;
        kv[line.substr(0, eq)] = line.substr(eq + 1);
    }
    Settings s;
    auto num = [&](const char* k, double& v) {
        const auto it = kv.find(k);
        if (it == kv.end()) return;
        char* e = nullptr;
        const double d = strtod(it->second.c_str(), &e);
        if (e != it->second.c_str() && *e == 0) v = d;
    };
    auto whole = [&](const char* k, int& v) { double d = v; num(k, d); v = (int)std::lround(d); };
    auto str = [&](const char* k, std::string& v) { const auto it = kv.find(k); if (it != kv.end()) v = it->second; };
    auto flag = [&](const char* k, bool& v) { double d = v; num(k, d); v = d != 0; };
    TxSettings& t = s.tx;
    str("callsign", t.callsign); str("grid", t.grid); str("text", t.text);
    num("lat", t.lat); num("lon", t.lon); num("power", t.powerDbm);
    flag("beacon", t.beacon); whole("frame", t.frame); whole("bitrate", t.bitrate); whole("v4profile", t.v4Profile); whole("v4voice", t.v4Voice);
    flag("v4robust", t.v4Robust); whole("sweepmode", t.sweepMode); whole("audiosrc", t.audioSrc); str("audiodevice", t.audioDevice); str("audiofile", t.audioFile);
    num("tone", t.toneHz);
    double d = t.micGain; num("micgain", d); t.micGain = (float)d;
    d = t.level; num("level", d); t.level = (float)d;
    str("host", s.link.host); whole("port", s.link.port); num("rate", s.link.sampleRateHz); whole("uiscale", s.uiScalePercent);
    s.link.matchSignal = kv.find("rate") == kv.end();   // a file that names a rate keeps it (SimTX is set to that number) until 'Match to signal' is ticked
    flag("matchrate", s.link.matchSignal);
    whole("rxds", s.rx.directSampling); num("rxupconv", s.rx.upconverterMhz);
    for (int g = 0; g < 2; g++) for (int i = 0; i < (g ? kKaalmStationSlots : kSlotCount); i++) {
        SlotConfig& sc = (g ? s.kaalmSlots : s.slots)[i];
        const std::string p = std::string(g ? "kaalm" : "slot") + (char)('a' + i) + ".";
        str((p + "name").c_str(), sc.serviceName); str((p + "callsign").c_str(), sc.callsign);
        flag((p + "usefile").c_str(), sc.useFileName); flag((p + "shuffle").c_str(), sc.shuffle);
        int rp = (int)sc.repeat; whole((p + "repeat").c_str(), rp); sc.repeat = rp >= 0 && rp <= 2 ? (RepeatMode)rp : RepeatMode::List;
        double sd = sc.seed; num((p + "seed").c_str(), sd); sc.seed = sd >= 0 && sd < 4294967295.0 ? (uint32_t)sd : 1u;
        int n = 0; whole((p + "count").c_str(), n);
        for (int k = 0; k < n && k < (int)kMaxTracks; k++) {   // an entry missing from the file is skipped
            const auto it = kv.find(p + "t" + std::to_string(k));
            if (it != kv.end() && !it->second.empty()) sc.tracks.push_back(it->second);
        }
    }
    s.sanitize();
    return s;
}

bool Settings::request(dect2::TxRequest& r, std::string& err) const {
    if (const std::string p = link.problem(); !p.empty()) { err = p; return false; }
    const TxSettings& t = tx;
    r = dect2::TxRequest();
    r.modeId = "kaal";
    r.callsign = t.callsign;
    r.grid = t.grid;
    r.text = t.text;
    r.lat = t.lat;
    r.lon = t.lon;
    r.audioSrc = t.audioSrc;
    r.audioDevice = t.audioDevice;
    r.file = t.audioFile;
    r.toneHz = t.toneHz;
    r.micGain = t.micGain;
    r.opt["kaal.powerDbm"] = t.powerDbm;
    r.opt["kaal.beacon"] = t.beacon ? 1 : 0;
    r.opt["kaal.bitrate"] = t.bitrate;
    r.opt["kaal.frame"] = t.frame;
    r.opt["kaal.v4profile"] = t.v4Profile;
    r.opt["kaal.v4voice"] = t.v4Voice;
    r.opt["kaal.v4robust"] = t.v4Robust ? 1 : 0;
    r.opt["kaal.sweepMode"] = t.sweepMode;
    std::string cs, gr, tx;
    double pw = 0;
    return dect2::kaalBeaconFromRequest(r, cs, gr, pw, tx, err);
}

std::string configDir() {
    if (const char* e = getenv("ONAIR_KAAL_CONFIG_DIR")) if (*e) return e;
#ifdef _WIN32
    if (const char* a = getenv("APPDATA")) if (*a) return std::string(a) + "\\onair-kaal";
    return ".\\onair-kaal";
#endif
#ifdef _WIN32
    if (const char* a = getenv("APPDATA")) if (*a) return std::string(a) + "\\onair-kaal";
    return ".\\onair-kaal";
#else
    const char* home = getenv("HOME");
#endif
#ifdef __APPLE__
    return std::string(home ? home : ".") + "/Library/Application Support/onair-kaal";
#else
    if (const char* x = getenv("XDG_CONFIG_HOME")) if (*x) return std::string(x) + "/onair-kaal";
    return std::string(home ? home : ".") + "/.config/onair-kaal";
#endif
}

}  // namespace kaalapp
