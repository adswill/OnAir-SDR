// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "skywave_internal.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <random>
#include "../general/general_panels.h"
#include "../panels/tx_api.h"
#include "../ui/view_switch.h"
#include "../platform/platform.h"
#include "dect2/common/incognito.h"
#include "dect2/general/general_rx.h"
#include "dect2/geo/maidenhead.h"
#include "dect2/net/netgate.h"
#include "dect2/skywave/skywave_source.h"
#include "dect2/skywave/skywave_tx.h"
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace skyui {

State& st() { static State s; return s; }

namespace {
constexpr size_t kKeptContacts = 200;
std::string contactsFile() { return plat::dataDir() + "/skywave-contacts.tsv"; }

// one contact per line, tab separated: time, frequency, call, mode, RST sent, RST received, grid
void loadContacts() {
    std::ifstream in(std::filesystem::u8path(contactsFile()));
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string f[7];
        for (auto& x : f) std::getline(ls, x, '\t');
        if (f[2].empty()) continue;
        KeptContact k;
        k.c.timeMs = std::strtoll(f[0].c_str(), nullptr, 10);
        k.c.freqHz = std::strtod(f[1].c_str(), nullptr);
        k.c.call = f[2]; k.c.mode = f[3]; k.c.rstSent = f[4]; k.c.rstRcvd = f[5]; k.c.grid = f[6];
        st().contacts.push_back(k);
        if (st().contacts.size() > kKeptContacts) st().contacts.erase(st().contacts.begin());
    }
}

void saveContacts() {
    if (dect2::netgate::active()) return;
    const auto clean = [](std::string v) { for (char& c : v) if ((unsigned char)c < 32) c = ' '; return v; };
    const auto path = std::filesystem::u8path(contactsFile());
    auto tmp = path;
    tmp += ".tmp";
    {
        dect2::SaveStream out(tmp, std::ios::trunc);
        for (const auto& k : st().contacts)
            if (k.keep) out << k.c.timeMs << '\t' << (long long)k.c.freqHz << '\t' << clean(k.c.call) << '\t' << clean(k.c.mode) << '\t'
                            << clean(k.c.rstSent) << '\t' << clean(k.c.rstRcvd) << '\t' << clean(k.c.grid) << '\n';
        if (!out) return;
    }
    std::error_code ec;
    dect2::saveRename(tmp, path, ec);
}

// the link forgets its contacts on every restart, so only the ones not yet here are added
void keepContacts() {
    State& s = st();
    bool added = false;
    for (const auto& c : s.snap.contacts) {
        if (std::any_of(s.contacts.begin(), s.contacts.end(), [&](const KeptContact& k) { return k.c.timeMs == c.timeMs && k.c.call == c.call && (long long)k.c.freqHz == (long long)c.freqHz; })) continue;
        s.contacts.push_back({c, !dect2::netgate::active()});
        if (s.contacts.size() > kKeptContacts) s.contacts.erase(s.contacts.begin());
        added = true;
    }
    if (added) saveContacts();
}
}  // namespace

void load() {
    State& s = st();
    if (s.loaded) return;
    s.loaded = true;
    auto& p = plat::prefs();
    s.setup.callsign = p.getS("sky.callsign", "");
    s.generated = p.getI("sky.generated", 0) != 0;
    s.setup.grid = p.getS("sky.grid", p.getS("ham.grid", ""));
    s.setup.antenna = p.getS("sky.antenna", "dipole");
    s.setup.noise = p.getS("sky.noise", "residential");
    s.setup.rxSite = p.getS("sky.site", "europe");
    s.setup.antennaHeightM = p.getD("sky.height", 10);
    s.setup.antennaAzimuthDeg = p.getD("sky.azimuth", 0);
    s.setup.powerW = p.getD("sky.power", 100);
    s.wpm = (int)p.getI("sky.wpm", 18);
    dect2::fromMaidenhead(s.setup.grid, s.setup.lat, s.setup.lon);
    const char* e = getenv("DECT2_SKYVIEW");
    s.demo = e && std::string(e) == "demo";
    sw::setStoredSetup(s.setup);
    if (!s.demo) loadContacts();
}

void save() {
    State& s = st();
    if (s.demo) return;
    sw::setStoredSetup(s.setup);
    auto& p = plat::prefs();
    p.setS("sky.callsign", s.setup.callsign); p.setS("sky.grid", s.setup.grid);
    p.setS("sky.antenna", s.setup.antenna); p.setS("sky.noise", s.setup.noise);
    p.setS("sky.site", s.setup.rxSite);
    p.setD("sky.height", s.setup.antennaHeightM); p.setD("sky.azimuth", s.setup.antennaAzimuthDeg);
    p.setD("sky.power", s.setup.powerW); p.setI("sky.wpm", s.wpm);
    p.setI("sky.generated", s.generated ? 1 : 0);
}

bool engineHere() { return st().demo || !sw::Client::enginePath().empty(); }

void addLog(const std::string& text) {
    State& s = st();
    char t[8];
    const std::time_t now = std::time(nullptr);
    std::strftime(t, sizeof t, "%H:%M", std::gmtime(&now));
    if (!s.log.empty() && s.log.back().text == text) return;
    s.log.push_back({t, text});
    if (s.log.size() > 60) s.log.erase(s.log.begin());
}

static int skywaveDevice(App& a) {
    for (int i = 0; i < (int)a.devices.size(); i++) if (a.devices[i].board == "skywave") return i;
    return -1;
}

void openInRx(App& a) {
    const int dev = skywaveDevice(a);
    if (dev >= 0 && (a.devIdx != dev || !a.engine.running())) {
        if (a.engine.running()) a.engine.stop();
        a.devIdx = dev;
        startReceiver(a);
    }
    setView(View::Rx);
}

bool validCall(const std::string& c) {
    if (c.size() < 3 || c.size() > 10) return false;
    bool letter = false;
    for (char x : c) {
        if (x >= 'A' && x <= 'Z') letter = true;
        else if (x < '0' || x > '9') return false;
    }
    return letter;
}

static std::string madeCall() {
    static std::mt19937 rng{std::random_device{}()};
    const char* set = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
    std::string c = "SW";
    for (int i = 0; i < 5; i++) c += set[rng() % 36];
    return c;
}

static bool onSkyDevice(const App& a) {
    return a.devIdx >= 0 && a.devIdx < (int)a.devices.size() && a.devices[a.devIdx].board == "skywave";
}
static bool onSkyRadio(const App& a) { return a.family == 55 && onSkyDevice(a); }

// the receiver on the Skywave radio, on the remembered dial and demodulator
static bool startRadio(App& a) {
    refreshDevices(a);
    const int dev = skywaveDevice(a);
    if (dev < 0) return false;
    auto& p = plat::prefs();
    const double hz = p.getD("sky.dial", 14.2e6);
    const int demod = (int)p.getI("sky.demod", dect2::GenUsb);
    if (a.engine.running()) a.engine.stop();
    const bool sky = skyViewFlag();
    skyViewFlag() = false;   // selectMode acts on the receiver, not on this view
    selectMode(a, 55, nullptr);
    skyViewFlag() = sky;
    a.devIdx = dev;
    a.freqMhz = hz / 1e6;
    generalRecallHz(a, hz);
    generalApiSetDemod(demod);
    generalApiSquelch(false, true, -60);
    startReceiver(a);
    return true;
}

bool goOnAir(App& a) {
    State& s = st();
    s.error.clear();
    save();
    if (!sw::Client::instance().start(s.setup, s.error)) return false;
    if (!startRadio(a)) { sw::Client::instance().stop(); s.error = N_("The Skywave radio is not available."); return false; }
    s.pickStation = plat::prefs().getD("sky.dial", 0) <= 0;
    s.online = true;
    addLog("On air as " + s.setup.callsign);
    return true;
}

void connectSky(App& a) {
    State& s = st();
    auto& p = plat::prefs();
    if (s.setup.callsign.empty()) {
        std::string ham = p.getS("ham.call", "");
        for (char& c : ham) c = (char)std::toupper((unsigned char)c);
        s.generated = !validCall(ham);
        s.setup.callsign = s.generated ? madeCall() : ham;
    }
    if (!dect2::fromMaidenhead(s.setup.grid, s.setup.lat, s.setup.lon)) {
        s.setup.grid = p.getS("ham.grid", "");
        if (!dect2::fromMaidenhead(s.setup.grid, s.setup.lat, s.setup.lon)) {
            s.setup.grid = dect2::toMaidenhead(52.22, 6.89, 6);   // the default receive site, "europe"
            dect2::fromMaidenhead(s.setup.grid, s.setup.lat, s.setup.lon);
        }
    }
    s.callTries = 0;
    s.retried = false;
    goOnAir(a);
}

void reconnect(App& a) {
    if (a.engine.running()) a.engine.stop();
    sw::Client::instance().stop();
    st().deadSince = 0;
    goOnAir(a);
}

void restoreRadio(App& a) {
    if (st().demo || (onSkyRadio(a) && a.engine.running())) return;
    startRadio(a);
}

void follow(App& a) {
    State& s = st();
    if (s.demo) return;
    keepContacts();
    const double now = ImGui::GetTime();
    if (s.snap.noticeSeq != s.noticeSeq) {
        s.noticeSeq = s.snap.noticeSeq;
        s.notice = s.snap.notice;
        s.noticeUntil = now + 10;
        if (!s.notice.empty()) addLog(s.notice);
    }
    if (s.generated && s.snap.reasonCode == "callsign-taken" && s.snap.callsign == s.setup.callsign && s.callTries < 3 && now - s.callTriedAt > 2) {
        s.callTries++;
        s.callTriedAt = now;
        s.setup.callsign = madeCall();
        save();
        sw::Client::instance().configure(s.setup);
    }
    const bool dead = s.snap.link == sw::LinkState::Failed || s.snap.link == sw::LinkState::Off;
    if (s.snap.link == sw::LinkState::Online) s.retried = false;
    if (!dead) s.deadSince = 0;
    else if (s.deadSince == 0) s.deadSince = now;
    else if (!s.retried && now - s.deadSince > 3) { s.retried = true; reconnect(a); return; }
    if (!onSkyRadio(a)) return;
    auto& p = plat::prefs();
    if (s.pickStation) {
        if (std::fabs(dialHz(a) - 14.2e6) > 1) s.pickStation = false;   // the user tuned first
        else {
            const sw::Station* best = nullptr;
            for (const auto& x : s.snap.stations)
                if (x.kind == "broadcast" && x.onAir && (!best || x.signalDbm > best->signalDbm)) best = &x;
            if (!best) return;
            s.pickStation = false;
            s.selected = best->id;
            tune(a, best->freqHz, best->mode);
            addLog("Tuned " + best->name);
        }
    }
    // the low orbit moves: keep the receiver on it until the user tunes elsewhere
    if (s.followHz > 0 && (s.split.id != "sat:leo" || std::fabs(dialHz(a) - s.followHz) > 50)) s.followHz = 0;
    if (s.followHz > 0)
        for (const auto& x : s.snap.stations)
            if (x.id == s.split.id && std::fabs(x.freqHz + x.dopplerHz - s.followHz) > 300) {
                tune(a, x.freqHz + x.dopplerHz, "");
                s.followHz = dialHz(a);
                break;
            }
    if (std::fabs(p.getD("sky.dial", 0) - dialHz(a)) > 1) p.setD("sky.dial", dialHz(a));
    if ((int)p.getI("sky.demod", -1) != generalApiDemod()) p.setI("sky.demod", generalApiDemod());
}

const sw::Site* site() {
    State& s = st();
    const std::string& id = s.snap.rxSite.empty() ? s.setup.rxSite : s.snap.rxSite;
    for (const auto& x : s.snap.sites) if (x.id == id) return &x;
    return nullptr;
}

void setSite(const std::string& id) {
    State& s = st();
    s.setup.rxSite = s.snap.rxSite = id;
    save();
    if (!s.demo) sw::Client::instance().configure(s.setup);
}

double dialHz(const App& a) { return a.freqMhz * 1e6; }

double txHz(const App& a) {
    const Split& p = st().split;
    if (p.id.empty()) return dialHz(a);
    return p.widthHz > 0 ? p.upHz + std::clamp(dialHz(a) - p.downHz, 0.0, p.widthHz) : p.upHz;
}

// A wide transmission that started while listening: the radio raised its rate, a retune makes the engine restart its receivers at it
static void followWideRate(App& a) {
    static double asked = 0;
    if (!onSkyDevice(a) || !a.engine.running()) { asked = 0; return; }
    double need = 0;
    for (const auto& w : sw::Client::instance().wideSignals()) need = std::max(need, dect2::skywave::wideRateNeeded(w, dialHz(a)));
    if (need > a.engine.sampleRate() && need != asked) {
        asked = need;
        a.engine.retune(a.tune);
    }
}

void splitCheck(App& a) {
    followWideRate(a);
    Split& p = st().split;
    if (p.id.empty()) return;
    const double off = dialHz(a) - p.downHz, slack = p.widthHz > 0 ? 1 : 20e3;
    if (off < -slack || off > p.widthHz + slack) p = {};
}

// The satellite TV picture: the main receiver on the DVB-S/S2 decoder, set up for what the uplink sends
static void watchSatelliteTv(App& a, double downHz) {
    if (st().demo) { a.freqMhz = downHz / 1e6; return; }
    refreshDevices(a);
    const int dev = skywaveDevice(a);
    if (dev < 0) return;
    if (a.engine.running()) a.engine.stop();
    dvbsHoldForSkywave(sw::satTvSymbolRate(sw::Client::instance().wideSignals(), downHz) / 1e6);
    selectMode(a, 6, nullptr);   // from the Skywave tab this also shows the receiver
    a.devIdx = dev;
    a.freqMhz = downHz / 1e6;
    startReceiver(a);
}

void sendSatelliteTv(App& a, const sw::Station& sat) {
    State& s = st();
    s.selected = sat.id;
    s.followHz = 0;
    stopTx();
    const double up = sat.uplinkHz + 4e6, down = sat.freqHz + 4e6;
    tune(a, down, "");
    s.split = {sat.id, sat.mode, down, up, 0};
    if (txapi::selectMode(a, "dvbs")) {
        txapi::setParam("dvbs.std", 0);
        txapi::setParam("dvbs.symrate", sw::kSatTvSymbolRate);
        txapi::setFrequencyMhz(up / 1e6);
        txOpenSkywave();
    }
    addLog("Satellite TV: up 2405.500 MHz, down 10495.000 MHz");
}

void workSatellite(App& a, const sw::Station& sat, double dialOffsetHz, const std::string& mode) {
    State& s = st();
    s.selected = sat.id;
    s.followHz = 0;
    if (sat.id == "sat:geotv") {   // 8 MHz wide: DVB-S2 in the middle
        stopTx();
        s.split = {sat.id, sat.mode, sat.freqHz + 4e6, sat.uplinkHz + 4e6, 0};
        watchSatelliteTv(a, s.split.downHz);
        addLog("Satellite TV: receiving 10495.000 MHz");
        return;
    }
    const double width = sat.mode == "linear" ? 500e3 : 0;
    const double doppler = sat.id == "sat:leo" ? sat.dopplerHz : 0;
    tune(a, sat.freqHz + (width > 0 ? dialOffsetHz : doppler), mode);
    s.split = {sat.id, sat.mode, sat.freqHz, sat.uplinkHz, width};
    if (sat.id == "sat:leo") s.followHz = dialHz(a);
    char b[120];
    snprintf(b, sizeof b, "Split: down %.3f MHz, up %.3f MHz", dialHz(a) / 1e6, txHz(a) / 1e6);
    addLog(b);
}

void tune(App& a, double hz, const std::string& mode) {
    int d = -1;
    if (mode == "am") d = dect2::GenAm;
    else if (mode == "cw") d = dect2::GenCw;
    else if (mode == "lsb") d = dect2::GenLsb;
    else if (mode == "fm") d = dect2::GenNfm;
    else if (!mode.empty()) d = dect2::GenUsb;   // voice upper sideband and every audio data mode
    if (d >= 0) generalApiSetDemod(d);
    if (st().demo) { a.freqMhz = hz / 1e6; return; }
    tuneFreq(a, hz / 1e6);
}

void fillDemo(App& a) {
    State& s = st();
    sw::Snapshot& n = s.snap;
    if (n.revision) return;
    s.online = s.asked = true;
    n.sites = {{"namerica", "Boulder, USA", 40.02, -105.27, 7370}, {"samerica", "Brasilia, Brazil", -15.79, -47.88, 7371}, {"europe", "Enschede, Netherlands", 52.22, 6.89, 7372},   // as engine-host/src/sites.rs
               {"africa", "Pretoria, South Africa", -25.75, 28.19, 7373}, {"mideast", "Doha, Qatar", 25.29, 51.53, 7374}, {"asia", "Nagoya, Japan", 35.18, 136.91, 7375},
               {"seasia", "Bangkok, Thailand", 13.76, 100.50, 7376}, {"australia", "Alice Springs, Australia", -23.70, 133.88, 7377}, {"russia", "Novosibirsk, Russia", 55.03, 82.92, 7378}};
    n.rxSite = "mideast";
    s.setup.callsign = "A65KA"; s.setup.grid = "LL75pe"; s.setup.lat = 25.2; s.setup.lon = 55.3;
    n.revision = 1; n.link = sw::LinkState::Online; n.signedIn = n.canTransmit = true; n.playersOnline = 14; n.smeterDbm = -71;
    n.sky.sfi = 148; n.sky.kIndex = 2; n.sky.aIndex = 7; n.sky.mufHz = 24.3e6; n.sky.xray = "B7.2";
    const char* names[] = {"160 m", "80 m", "60 m", "40 m", "30 m", "20 m", "17 m", "15 m", "12 m", "10 m"};
    const double lo[] = {1.81, 3.5, 5.35, 7.0, 10.1, 14.0, 18.068, 21.0, 24.89, 28.0};
    const int state[] = {0, 0, 1, 1, 2, 2, 2, 2, 1, 0};
    for (int i = 0; i < 10; i++) n.sky.bands.push_back({names[i], lo[i] * 1e6, lo[i] * 1e6 + 150e3, state[i]});
    struct D { const char* name; const char* kind; const char* mode; double mhz, lat, lon, dbm, km, brg; };
    const D d[] = {{"BBC World Service", "broadcast", "am", 15.31, 17.0, 54.1, -58, 920, 188},
                   {"Radio Romania Int.", "broadcast", "am", 11.975, 44.8, 25.1, -69, 3380, 318},
                   {"RWM Moscow", "time", "cw", 14.996, 55.7, 37.9, -76, 3680, 342},
                   {"Beacon 4S7B Sri Lanka", "beacon", "cw", 14.1, 6.9, 79.9, -81, 3290, 125},
                   {"Beacon 4X6TU Israel", "beacon", "cw", 14.1, 32.1, 34.8, -88, 2140, 297},
                   {"Shannon Volmet", "utility", "usb", 13.264, 52.7, -8.9, -93, 5900, 318},
                   {"CQ bot Nairobi", "bot", "cw", 14.025, -1.3, 36.8, -84, 3540, 215},
                   {"Net control Mumbai", "bot", "usb", 14.2, 19.1, 72.9, -72, 1930, 103},
                   {"WWV Fort Collins", "time", "am", 15.0, 40.7, -105.0, -109, 12900, 345},
                   {"BPM Xi'an", "time", "am", 10.0, 34.9, 109.5, -97, 5400, 66},
                   };
    for (const D& x : d) n.stations.push_back({x.name, x.name, x.kind, x.mode, x.mhz * 1e6, x.lat, x.lon, 1000, x.dbm, x.dbm + 112, x.km, x.brg, true});
    const double now = (double)std::time(nullptr);
    n.stations.push_back({"sat:geo", "Geostationary relay", "satellite", "linear", 10489.5e6, 0.0, 25.9, 10, -99, 13, 39000, 238, true, 2400.0e6, 52.4, 52.5, 0, 0});
    n.stations.push_back({"sat:leo", "Low-orbit FM repeater", "satellite", "fm", 437.8e6, 8.0, 12.0, 5, -200, -100, 4900, 270, false, 145.99e6, -18.2, -17.9, now + 23 * 60, now + 33 * 60});
    n.players = {{"LY2EN", "KO24", "usb", 14.215e6, 18, 54.7, 25.3, true}, {"VK6RZ", "OF88", "cw", 14.031e6, 7, -31.9, 115.9, false}};
    n.chat = {{"main", "LY2EN", "Good signal into Vilnius, 57", 0}, {"main", "VK6RZ", "QSY 14.031 CW in five minutes", 0}, {"main", "A65KA", "Copy, see you there", 0}};
    s.selected = "Radio Romania Int.";
    addLog("On air as A65KA");
    addLog("Tuned 14.200 MHz Net control Mumbai");
    addLog("Transmitted 8 s on 14.200 MHz");
    addLog("Tuned 11.975 MHz Radio Romania Int.");
    a.freqMhz = 11.975;
}

}  // namespace skyui
