// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde landing prediction 4.0 in the app (core: dect2/sonde/sonde_predict.h, docs/SONDE-PREDICT-4.0.md): one tracker per sonde fed
// with every frame, the prediction refreshed live (about once a second for the selected sonde, with its ensemble), the terrain tiles and
// the wind forecast. Since 5.4 it is the only predictor (SondeHub closed its public one) and it predicts the whole flight while the sonde
// still climbs: the burst at the assumed height, then the landing. Nothing goes on the network when "Download terrain and wind forecasts"
// is off (on by default) or Offline mode is on; terrain tiles already on disk (the propagation tool's folder) are used either way.
#include "dect2/common/incognito.h"
#include "app.h"
#include "sonde_prediction_state.h"
#include "../adsb/adsb_map.h"
#include "ui/theme.h"
#include "dect2/prop/prop_terrain.h"
#include "dect2/sonde/sonde_predict.h"
#include "dect2/sonde/sonde_extpred_net.h"
#include "dect2/sonde/sonde_wx_models.h"
#include "dect2/sonde/sonde_tel.h"
#include "dect2/sonde/sonde_wind_bank.h"
#include "dect2/sonde/sonde_calib.h"
#include "dect2/sonde/sonde_burst_prior.h"
#include "dect2/sonde/sonde_prelaunch.h"
#include "dect2/sonde/sonde_land_area.h"
#include "dect2/sonde/sonde_hearing.h"
#include "dect2/sonde/sonde_sites.h"
#include "dect2/sonde/sonde_launch_clock.h"
#include "dect2/sonde/sonde_map_overlay.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <thread>
#include "dect2/common/thread_name.h"
#include "dect2/common/exit_stop.h"

const dect2::SondePrediction* sondePredict40(const dect2::SondeInfo& s, bool selected);
bool sondePredict40On();
void sondePredict40Draw(ImDrawList* dl, const dect2::SondePrediction& p);
void sondePredict40Advanced();
void sondePredict40Network();
void sondePredict40Popup();
void sondePredict40Extras(App& a, ImDrawList* dl, const dect2::SondeInfo& s, bool selected);
void sondePredict40PreLaunch(ImDrawList* dl);
void sondePredict40CalibLine();
void sondePredict40Tick(const std::vector<dect2::SondeInfo>& sondes);
const std::vector<dect2::SondeSite>& sondeSitesAll();   // sonde_sites_ui.cpp

namespace {

struct Opts {
    bool loaded = false;
    bool on = true, net = true, terrain = true, ascent = true, fit = true, kalman = true, drawMembers = true;
    int source = 0;              // 0 Open-Meteo, 1 none
    float burstKm = 30.f, descent = 5.f;   // assumed while the sonde climbs
    int members = 200;
    float approachS = 60, windChange = 1.0f, corrLen = 600;
    int areaMode = 2;            // 5.5: landing area 0 shaded, 1 circles, 2 both
    bool showSpot = true, sharedWinds = true;
    bool hear = true, pre = true;   // 5.5: hearing help, before-launch flights
    std::string tawhiri;         // 5.5: the user's own Tawhiri server (empty = off)
    bool feed = false;           // 5.5: the network prediction feed (off by default)
};
Opts& O() {
    static Opts o;
    if (!o.loaded) {
        o.loaded = true;
        plat::Prefs& p = plat::prefs();
        o.on = p.getB("sondePred40", true); o.net = p.getB("sondePredNet", true); o.terrain = p.getB("sondePredTerrain", true);
        o.ascent = p.getB("sondePredAscent", true); o.fit = p.getB("sondePredFit", true); o.kalman = p.getB("sondePredKalman", true);
        o.showSpot = p.getB("sondePredSpot", true);
        o.sharedWinds = p.getB("sondePredShared", true);
        o.drawMembers = p.getB("sondePredDots", true);
        o.areaMode = std::max(0, std::min(2, (int)p.getI("sondePredArea", 2))); o.hear = p.getB("sondePredHear", true); o.pre = p.getB("sondePredPre", true);
        o.tawhiri = p.getS("sondePredTawhiri", ""); o.feed = p.getB("sondePredFeed", false);
        // 5.4: "sondePredWind" (0 Open-Meteo, 1 none); the older "sondePredSource" had the SondeHub prediction as 1 and none as 2
        o.source = p.getI("sondePredWind", -1) >= 0 ? std::min(1, (int)p.getI("sondePredWind", 0)) : (p.getI("sondePredSource", 0) == 2 ? 1 : 0);
        o.burstKm = (float)std::max(15.0, std::min(40.0, p.getD("sondePredBurstKm", 30.0)));
        o.descent = (float)std::max(2.0, std::min(12.0, p.getD("sondePredDescent", 5.0)));
        o.members = std::max(0, std::min(1000, (int)p.getI("sondePredMembers", 200)));
        o.approachS = (float)std::max(30.0, std::min(120.0, p.getD("sondePredApproachS", 60)));
        o.windChange = (float)std::max(0.0, std::min(5.0, p.getD("sondePredWindChange", 1.0)));
        o.corrLen = (float)std::max(100.0, std::min(5000.0, p.getD("sondePredCorrLen", 600)));
    }
    return o;
}
void save() {
    const Opts& o = O(); plat::Prefs& p = plat::prefs();
    p.setB("sondePredSpot", o.showSpot);
    p.setB("sondePredShared", o.sharedWinds);
    p.setB("sondePred40", o.on); p.setB("sondePredNet", o.net); p.setB("sondePredTerrain", o.terrain); p.setB("sondePredAscent", o.ascent);
    p.setB("sondePredFit", o.fit); p.setB("sondePredKalman", o.kalman); p.setB("sondePredDots", o.drawMembers); p.setI("sondePredWind", o.source);
    p.setI("sondePredArea", o.areaMode); p.setB("sondePredHear", o.hear); p.setB("sondePredPre", o.pre);
    p.setS("sondePredTawhiri", o.tawhiri); p.setB("sondePredFeed", o.feed);
    p.setD("sondePredBurstKm", o.burstKm); p.setD("sondePredDescent", o.descent);
    p.setI("sondePredMembers", o.members); p.setD("sondePredApproachS", o.approachS); p.setD("sondePredWindChange", o.windChange); p.setD("sondePredCorrLen", o.corrLen);
}
bool netAllowed() { return O().net && !plat::prefs().getB("offlineMode", false); }

// ---- terrain: SRTM tiles from the propagation tool's folder, downloaded on demand when allowed
namespace fs = std::filesystem;
fs::path P(const std::string& x) { return fs::path(reinterpret_cast<const char8_t*>(x.c_str())); }
struct TerrainCache {
    std::mutex mu;
    std::shared_ptr<const dect2::prop::Terrain> t;
    std::set<std::string> tried;      // tiles loaded, missing or failed (asked once per run)
    std::atomic<bool> busy{false};
    dect2::StaticThread th;
    std::string msg;
};
TerrainCache& T() { static TerrainCache* c = new TerrainCache(); return *c; }   // never destroyed: the thread may run at exit
void wantTerrain(double lat, double lon) {
    TerrainCache& c = T();
    if (c.busy.load()) return;
    std::vector<std::pair<int, int>> need;
    {
        std::lock_guard<std::mutex> l(c.mu);
        for (const auto& t : dect2::prop::demTilesFor(lat, lon, 20, NAN, NAN, 4)) {
            const std::string n = dect2::prop::demTileName(t.first, t.second) + (netAllowed() ? "+net" : "");
            if (c.tried.insert(n).second) need.push_back(t);
        }
    }
    if (need.empty()) return;
    if (c.th.joinable()) c.th.join();
    c.busy = true;
    const bool net = netAllowed();
    c.th = std::thread([need, net] {
        TerrainCache& c = T();
        const std::string dir = plat::dataDir() + "/terrain";
        std::error_code ec;
        fs::create_directories(P(dir), ec);
        dect2::prop::Terrain add;
        int got = 0, dl = 0;
        for (const auto& t : need) {
            const std::string name = dect2::prop::demTileName(t.first, t.second);
            std::string f = dir + "/" + name + ".hgt.gz";
            if (!(fs::exists(P(f), ec) && fs::file_size(P(f), ec) > 1000)) {
                const std::string plain = dir + "/" + name + ".hgt";
                if (fs::exists(P(plain), ec)) f = plain;
                else if (net) {
                    { std::lock_guard<std::mutex> l(c.mu); c.msg = "downloading terrain " + name + "..."; }
                    if (!plat::fetchUrl(dect2::prop::demTileUrl(t.first, t.second), f, "OnAir")) { dect2::saveRemove(P(f), ec); continue; }
                    dl++;
                } else continue;
            }
            std::string err;
            if (dect2::prop::loadElevationFile(f, add, err)) got++;
        }
        std::lock_guard<std::mutex> l(c.mu);
        if (got) {
            auto merged = std::make_shared<dect2::prop::Terrain>(c.t ? *c.t : dect2::prop::Terrain());
            for (auto& tile : add.tiles) merged->tiles.push_back(std::move(tile));
            c.t = merged;
        }
        char b[160];
        std::snprintf(b, sizeof b, "terrain: %d tile(s) in use%s", c.t ? (int)c.t->tiles.size() : 0, dl ? " (downloaded now)" : "");
        c.msg = (c.t && !c.t->empty()) ? b : (net ? "terrain: no tile here (open sea, or the download failed)" : "terrain: no tile on disk (turn on the download, or add SRTM files in the propagation tool)");
        c.busy = false;
    });
}

// ---- wind forecast
dect2::SondeWindFetcher& fetcher() {
    static dect2::SondeWindFetcher* f = [] { auto* x = new dect2::SondeWindFetcher(); x->cacheDir = plat::dataDir() + "/sonde-wind"; return x; }();
    return *f;
}

// 5.5: the optional sources, made on first use and never destroyed; their threads end through the exit stop below, before anything goes away.
dect2::sondepred::TawhiriClient* gTawhiriP = nullptr;
dect2::sondepred::PredictionFeedRunner* gFeedP = nullptr;
dect2::sondepred::TawhiriClient& tawhiri() { if (!gTawhiriP) gTawhiriP = new dect2::sondepred::TawhiriClient(); return *gTawhiriP; }
dect2::sondepred::PredictionFeedRunner& feedRunner() { if (!gFeedP) gFeedP = new dect2::sondepred::PredictionFeedRunner(); return *gFeedP; }
void stopSources() { if (gFeedP) gFeedP->stop(); if (gTawhiriP) gTawhiriP->stop(); }
const dect2::exitstop::AtExit gSourcesStop(stopSources);
// both need the predictor on, the download switch, and a wind source other than "none"
bool tawhiriOn() { return O().on && O().source != 1 && !O().tawhiri.empty() && dect2::sondepred::tawhiriBaseAllowed(O().tawhiri) && netAllowed(); }
bool feedOn() { return O().on && O().source != 1 && O().feed && netAllowed(); }
// A sonde that has just burst is not descending() yet (150 m below its top): it is falling when the last 20 s show a fall faster than 3 m/s,
// or its track has a top more than 100 m above the last fix.
bool fallingNow(const std::vector<dect2::sondepred::Fix>& f) {
    if (f.size() < 3) return false;
    const dect2::sondepred::Fix& L = f.back();
    double top = L.alt;
    for (const auto& x : f) top = std::max(top, x.alt);
    if (top - L.alt > 100) return true;
    size_t a = f.size() - 1;
    while (a > 0 && L.t - f[a - 1].t <= 20) a--;
    const double dt = L.t - f[a].t;
    return dt >= 3 && (L.alt - f[a].alt) / dt < -3.0;
}
// the clients' status lines in the user's language: the fixed sentences are looked up whole, a detail from the network or the system stays as it came
std::string sourceStatus(const std::string& s) {
    if (s.empty()) return s;
    const size_t c = s.find(": ");
    if (c == std::string::npos) return s;
    const std::string head = s.substr(0, c), d = s.substr(c + 2);
    std::string h = head == "your Tawhiri server" ? tr("your Tawhiri server") : head == "network prediction feed" ? tr("network prediction feed") : head;
    const char* t = nullptr;
    if (d == "this build has no HTTPS support") t = tr("this build has no HTTPS support");
    else if (d == "no answer") t = tr("no answer");
    else if (d == "path received") t = tr("path received");
    else if (d == "the path has no winds") t = tr("the path has no winds");
    else if (d == "connecting") t = tr("connecting");
    else if (d == "connected") t = tr("connected");
    else if (d == "connection lost") t = tr("connection lost");
    else if (d == "could not connect") t = tr("could not connect");
    else if (d == "connection closed") t = tr("connection closed");
    else if (d == "nothing received for 90 s") t = tr("nothing received for 90 s");
    else if (d == "no answer from the server") t = tr("no answer from the server");
    else if (d == "this build has no TLS") t = tr("this build has no TLS");
    else if (d == "no address from the discovery service") t = tr("no address from the discovery service");
    else if (d == "waiting for a sonde") t = tr("waiting for a sonde");
    else if (d == "no sonde received for 10 minutes") t = tr("no sonde received for 10 minutes");
    return h + ": " + (t ? std::string(t) : d);
}

// 5.5: one wind bank and one calibration for the app, kept in the wind cache folder. The files are read and written on worker threads: the UI
// thread only hands over copies of the data. SH() is null until the load has finished (the predictor and the calibration wait for it).
fs::path cacheFile(const char* name) { return P(plat::dataDir() + "/sonde-wind") / name; }
struct Shared {
    bool started = false;
    std::atomic<bool> ready{false}, loaded{false};
    std::mutex mu;                                    // the load's answer, until the UI thread takes it
    std::shared_ptr<dect2::sondepred::WindBank> lb;
    std::shared_ptr<dect2::SondeCalib> lc;
    dect2::StaticThread th;
    dect2::sondepred::WindBank bank;                  // UI thread only
    dect2::SondeCalib calib;                          // UI thread only
    double bankSavedAt = 0; bool bankDirty = false;
};
Shared* SH() {
    static Shared* s = new Shared();   // never destroyed: the thread may run at exit
    if (s->ready.load()) return s;
    if (!s->started) {
        s->started = true;
        s->th = std::thread([] {   // s is a static: used directly, not captured
            dect2::setThreadName("sonde-cache-load");
            auto slurp = [](const char* n) { std::ifstream f(cacheFile(n), std::ios::binary); std::stringstream ss; ss << f.rdbuf(); return ss.str(); };
            auto b = std::make_shared<dect2::sondepred::WindBank>();
            auto c = std::make_shared<dect2::SondeCalib>();
            b->load(slurp("sonde_wind_bank.txt"));
            c->load(slurp("sonde_calib.txt"));
            { std::lock_guard<std::mutex> l(s->mu); s->lb = b; s->lc = c; }
            s->loaded = true;
        });
    }
    if (!s->loaded.load()) return nullptr;
    { std::lock_guard<std::mutex> l(s->mu); s->bank = std::move(*s->lb); s->calib = std::move(*s->lc); s->lb.reset(); s->lc.reset(); }
    s->ready = true;
    return s;
}
void writeCache(const char* name, const std::string& text) {
    std::error_code ec;
    fs::create_directories(P(plat::dataDir() + "/sonde-wind"), ec);
    dect2::SaveStream o(cacheFile(name), std::ios::binary | std::ios::trunc);
    o << text;
}
// The newest copy of each file waits here; one worker formats and writes whatever is waiting (the UI thread never formats or writes).
struct Writer {
    std::mutex mu;
    std::shared_ptr<dect2::sondepred::WindBank> bankJob;
    std::shared_ptr<dect2::SondeCalib> calibJob;
    bool running = false;
    dect2::StaticThread th;
};
Writer& W() { static Writer* w = new Writer(); return *w; }
void persist(std::shared_ptr<dect2::sondepred::WindBank> bank, std::shared_ptr<dect2::SondeCalib> calib) {
    Writer& w = W();
    {
        std::lock_guard<std::mutex> l(w.mu);
        if (bank) w.bankJob = std::move(bank);
        if (calib) w.calibJob = std::move(calib);
        if (w.running) return;
        w.running = true;
    }
    if (w.th.joinable()) w.th.join();   // the previous worker has cleared `running`, it is leaving
    w.th = std::thread([] {
        dect2::setThreadName("sonde-cache-save");
        Writer& w = W();
        for (;;) {
            std::shared_ptr<dect2::sondepred::WindBank> b;
            std::shared_ptr<dect2::SondeCalib> c;
            {
                std::lock_guard<std::mutex> l(w.mu);
                b = std::move(w.bankJob); c = std::move(w.calibJob);
                if (!b && !c) { w.running = false; return; }
            }
            if (b) writeCache("sonde_wind_bank.txt", b->save());
            if (c) writeCache("sonde_calib.txt", c->save());
        }
    });
}

struct Entry {
    dect2::SondeLandTracker tr;
    bool seenDesc = false, calibDone = false;   // seen descending after its burst (calibration only counts those)
    double lastMoveT = 0, lastMoveLat = 0, lastMoveLon = 0, lastMoveAlt = 0, bankAt = -1e9;
    sondemap::FrameClock clock;
    double predAt = -1e9;
    size_t predFixes = 0;
    dect2::SondePrediction pred;
    std::vector<std::pair<double, double>> fcPts;   // the forecast points asked for this flight (kept so the cache key stays)
    double fcT = 0;
    bool altEll = false;
    dect2::sondepred::ForecastWinds fc, fcX;   // fcX: fc with the Tawhiri server's path as one more model
    bool fcOk = false;
    unsigned twStamp = 0; double twFcT = -1e9;   // the Tawhiri answer fcX was built from; when fcX was built from fc
    double fdStamp = -1;                         // the network prediction fcX was built from (its receive time)
};
std::map<std::string, Entry>& E() { static std::map<std::string, Entry>* m = new std::map<std::string, Entry>(); return *m; }

double wallSeconds() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void invalidateHearing();
void invalidatePredictions(bool newForecast = false) {
    for (auto& kv : E()) {
        Entry& e = kv.second;
        e.predAt = -1e9;
        e.predFixes = (size_t)-1;
        if (newForecast) { e.fcOk = false; e.fcPts.clear(); }
    }
    invalidateHearing();
}

double distKm(double a, double b, double c, double d) {
    const double k = 3.14159265358979323846 / 180;
    return std::hypot((d - b) * k * 6371.0 * std::cos(a * k), (c - a) * k * 6371.0);
}
}  // namespace

bool sondePredict40On() { return O().on; }

const dect2::SondePrediction* sondePredict40(const dect2::SondeInfo& s, bool selected) {
    const Opts& o = O();
    if (!s.hasPos || s.serial.empty()) return nullptr;
    auto& m = E();
    if (m.size() > 40 && !m.count(s.serial)) m.erase(m.begin());
    Entry& e = m[s.serial];
    const double previous = e.clock.lastUnix;
    const double tNow = e.clock.update(s, wallSeconds());
    if (e.tr.size() == 0 && s.trackIncluded && !s.track.empty() && (s.track.front().unixT != 0) == s.hasTime) e.tr.seed(s.track);
    // A good frame can carry only sensor data and leave the previous position in the report.
    const auto& fixes = e.tr.fixes();
    if (tNow > previous && (s.hasTime || fixes.empty() || fixes.back().lat != s.lat || fixes.back().lon != s.lon || fixes.back().alt != s.altM))
        e.tr.addFix(tNow, s.lat, s.lon, s.altM, s.hasTemp ? s.tempC : -999);
    const double now = ImGui::GetTime();
    Shared* shp = SH();
    if (!shp) return nullptr;   // the saved winds and calibration are still loading (a few milliseconds)
    Shared& sh = *shp;
    // calibration counts a sonde seen descending (after its burst) only: an ascending one near the ground would score against the launch point
    // (the landing itself is scored by sondePredict40Tick, which sees every sonde every frame, also after it stopped falling)
    if (e.tr.descending()) e.seenDesc = true;
    const bool fresh = e.tr.size() != e.predFixes;   // a new frame since the last prediction
    if (!fresh || now - e.predAt < (selected ? 1.0 : 3.0)) return e.pred.valid ? &e.pred : nullptr;
    // the environment
    dect2::SondePredictEnv env;
    std::shared_ptr<const dect2::prop::Terrain> terr;
    if (o.terrain) {
        const double la = e.pred.valid ? e.pred.lat : s.lat, lo = e.pred.valid ? e.pred.lon : s.lon;
        wantTerrain(la, lo);
        { std::lock_guard<std::mutex> l(T().mu); terr = T().t; }
        if (terr && !terr->empty()) env.ground = [terr](double la2, double lo2, double& h) { return terr->heightAt(la2, lo2, h); };
    }
    if (o.source == 0 && netAllowed()) {
        const double la = e.pred.valid ? e.pred.lat : s.lat, lo = e.pred.valid ? e.pred.lon : s.lon;
        if (e.fcPts.empty() || distKm(e.fcPts.back().first, e.fcPts.back().second, la, lo) > 40 || std::fabs(tNow - e.fcT) > 3 * 3600) {
            e.fcPts = dect2::sondepred::forecastPoints(s.lat, s.lon, la, lo); e.fcT = tNow; e.fcOk = false;
        }
        if (!e.fcOk) { fetcher().request(e.fcPts, e.fcT, now); e.fcOk = fetcher().get(e.fcPts, e.fcT, e.fc); }
        if (e.fcOk) env.forecast = &e.fc;
    }
    // 5.5: the user's own Tawhiri server (asked at most every 120 s) and the network's prediction of this sonde: each path is one more wind
    // model next to the forecast models, for the selected sonde
    if (selected && (tawhiriOn() || feedOn())) {
        dect2::sondepred::ForecastWinds tw; unsigned stamp = 0;
        bool haveTw = false;
        if (tawhiriOn()) {
            const bool desc = e.tr.descending() || fallingNow(e.tr.fixes());
            const double alt = s.altM, vUp = s.hasVel && s.vSpeed > 0.5 ? s.vSpeed : 5.0;
            const double q = 4.0;   // 0.25 degrees: the sonde's position is rounded before it is sent
            tawhiri().request(s.serial, o.tawhiri, std::round(s.lat * q) / q, std::round(s.lon * q) / q, alt, tNow, vUp,
                              desc ? alt + 1.0 : std::max(o.burstKm * 1000.0, alt + 1000.0), o.descent, now);
            haveTw = tawhiri().get(s.serial, o.tawhiri, tw, stamp);
        }
        std::vector<dect2::sondepred::PathPoint> fpath; double fStamp = -1;
        if (feedOn()) for (auto& fp : feedRunner().snapshot()) if (fp.serial == s.serial && fp.path.size() >= 2) { fpath = std::move(fp.path); fStamp = fp.receivedS; break; }
        if (haveTw || fStamp >= 0) {
            const double fcT0 = e.fcOk ? e.fc.fetchedUnix : 0;
            if ((haveTw ? stamp : 0u) != e.twStamp || fStamp != e.fdStamp || e.twFcT != fcT0 || e.fcX.empty()) {
                std::vector<dect2::sondepred::ForecastWinds> models; dect2::sondepred::ForecastWinds ng;
                const bool parts = e.fcOk && fetcher().getParts(e.fcPts, e.fcT, models, ng);
                if (!parts) { models.clear(); ng = dect2::sondepred::ForecastWinds(); if (e.fcOk) models.push_back(e.fc); }   // from NOAA: no parts
                if (haveTw) models.push_back(tw);
                if (fStamp >= 0) models.push_back(dect2::sondepred::windsFromPath(fpath, "network prediction"));
                e.fcX = dect2::sondepred::combineModels(models, ng.empty() ? nullptr : &ng);
                e.twStamp = haveTw ? stamp : 0u; e.fdStamp = fStamp; e.twFcT = fcT0;
            }
            if (!e.fcX.empty()) env.forecast = &e.fcX;
        }
    }
    // burst height and fall rate priors: the settings, then the launch site's earlier sondes, then the burst timer
    dect2::sondepred::BurstPrior bprior;
    {
        const auto& fx = e.tr.fixes();
        const dect2::SondeSite* site = nullptr;
        double best = 15;
        if (!fx.empty()) for (const auto& st : sondeSitesAll()) { const double d = distKm(st.lat, st.lon, fx.front().lat, fx.front().lon); if (d < best) { best = d; site = &st; } }
        bprior = dect2::sondepred::burstPrior(s.burstKillS, tNow, s.altM, s.hasVel && s.vSpeed > 0 ? s.vSpeed : 0, site, o.burstKm * 1000.0, o.descent);
    }
    env.burst = &bprior; env.bank = o.sharedWinds ? &sh.bank : nullptr; env.serial = s.serial;
    dect2::SondePredictOpts po;
    po.spreadScale = [&sh](double agl) { return sh.calib.spreadFactor(agl); };
    po.useAscent = o.ascent; po.useFit = o.fit; po.useKalman = o.kalman; po.useTerrain = o.terrain;
    po.approachWindowS = o.approachS; po.windChangeMsPerH = o.windChange; po.driftCorrLenM = o.corrLen;
    po.rateWindowS = std::min(60.0, std::max(0.0, plat::prefs().getD("sondeAvgS", 10.0)));   // the "landing average" slider also sets the rate window
    po.members = selected ? o.members : 0;
    po.burstM = o.burstKm * 1000.0; po.defaultSeaLevelDescentMs = o.descent;
    // RS41, RS92, M10 and MRZ (ECEF) send heights above the WGS 84 ellipsoid, the terrain is above the geoid; DFM and iMet send mean sea level
    po.altEllipsoid = s.type == "RS41" || s.type == "RS92" || s.type == "M10" || (s.type == "MRZ" && s.subtype.find("lat/lon") == std::string::npos);
    e.altEll = po.altEllipsoid;
    e.pred = e.tr.predict(po, env);
    e.predAt = now; e.predFixes = e.tr.size();
    if (e.pred.valid) {
        // winds this sonde measured go in the shared bank (not every refresh: the layer fit is the costly part), the spread is kept for the calibration
        if (now - e.bankAt > 15) { e.bankAt = now; sh.bank.put(s.serial, e.tr.ascentWinds(200), e.tr.descentWinds(200)); sh.bankDirty = true; }
        if (e.seenDesc && e.pred.hasSpread) {
            const double geoid = po.altEllipsoid ? dect2::sondepred::geoidUndulationM(s.lat, s.lon) : 0;
            // the calibration wants the radii before the spread factor: divide by the factor that scaled this prediction (the one of its band)
            const double aglNow = s.altM - geoid - e.pred.groundM;
            const double used = sh.calib.spreadFactor(aglNow);
            dect2::SondePrediction raw = e.pred;
            if (used > 0) { raw.r50M /= used; raw.r95M /= used; }
            sh.calib.note(s.serial, aglNow, raw);
        }
        if (sh.bankDirty && now - sh.bankSavedAt > 60) { sh.bankSavedAt = now; sh.bankDirty = false; persist(std::make_shared<dect2::sondepred::WindBank>(sh.bank), nullptr); }
    }
    return e.pred.valid ? &e.pred : nullptr;
}

// Every frame, outside the predictor and receiver gates: the feed connection follows the switches (Offline, predictor off, source none) at once.
void sondePredict40FeedFollow() {
    static bool feedStarted = false;   // the runner is made only once the switch has been on
    if (feedOn()) feedStarted = true;
    if (feedStarted) feedRunner().enable(feedOn());
}

// 5.5 calibration, every frame over every sonde that has a tracker: a landed sonde is no longer falling (vSpeed about 0) and may be nobody's
// selection, so this is not driven by sondePredict40(). It follows when each sonde last moved and scores the flight once it has been still for
// 60 s, close to the ground (or silent that long after coming down low: the last heard position is the landing).
void sondePredict40Tick(const std::vector<dect2::SondeInfo>& sondes) {
    if (feedOn()) for (const dect2::SondeInfo& s : sondes) if (!s.serial.empty() && s.lastHeardS < 10) feedRunner().heard(s.serial);
    if (E().empty()) return;
    Shared* sh = SH();
    if (!sh) return;
    const double wall = wallSeconds();
    for (const dect2::SondeInfo& s : sondes) {
        if (!s.hasPos || s.serial.empty()) continue;
        auto it = E().find(s.serial);
        if (it == E().end()) continue;
        Entry& e = it->second;
        const double frameT = s.hasTime ? s.unixTime : wall - s.lastHeardS;   // when the newest frame was sent
        if (e.lastMoveT == 0 || std::fabs(s.altM - e.lastMoveAlt) > 5 || distKm(e.lastMoveLat, e.lastMoveLon, s.lat, s.lon) > 0.005) {
            e.lastMoveT = frameT; e.lastMoveLat = s.lat; e.lastMoveLon = s.lon; e.lastMoveAlt = s.altM;
        }
        if (!e.seenDesc || e.calibDone || !e.pred.valid) continue;
        const double geoid = e.altEll ? dect2::sondepred::geoidUndulationM(s.lat, s.lon) : 0;
        const double agl = s.altM - geoid - e.pred.groundM;
        double vz = s.hasVel ? s.vSpeed : 0;
        if (!s.hasVel) { const dect2::sondepred::Rates r = e.tr.smoothedRates(10); if (r.ok) vz = r.vz; }
        const double stillS = agl < 150 ? (frameT + s.lastHeardS) - e.lastMoveT : 0;
        if (sh->calib.landed(s.serial, s.lat, s.lon, agl, vz, stillS)) {
            e.calibDone = true;
            persist(nullptr, std::make_shared<dect2::SondeCalib>(sh->calib));
        }
    }
}

namespace {
ImU32 palCol(ImVec4 c, float a) { c.w = a; return ImGui::ColorConvertFloat4ToU32(c); }
}

void sondePredict40Draw(ImDrawList* dl, const dect2::SondePrediction& p) {
    if (!p.valid) return;
    const int am = O().areaMode;
    if (am != 1) {   // 5.5: the probability areas as filled shapes, the 95 % one first so the 50 % one is on top and strongest
        static const float alpha[3] = {0.40f, 0.24f, 0.12f};
        for (int i = (int)p.areas.size() - 1; i >= 0; i--) {
            const dect2::sondepred::LandArea& ar = p.areas[i];
            const int k = ar.level <= 0.6 ? 0 : (ar.level <= 0.85 ? 1 : 2);
            const ImU32 fill = palCol(pal::warnAmber(), alpha[k]), edge = palCol(pal::warnAmber(), std::min(1.f, alpha[k] + 0.35f));
            for (const auto& ring : ar.rings) {
                if (ring.size() < 4) continue;
                std::vector<ImVec2> pts;
                for (size_t j = 0; j + 1 < ring.size(); j++) pts.push_back(adsbmap::project(ring[j].first, ring[j].second));
                dl->AddConcavePolyFilled(pts.data(), (int)pts.size(), fill);
                dl->AddPolyline(pts.data(), (int)pts.size(), edge, ImDrawFlags_Closed, 1.f * gUi);
            }
        }
    }
    const double k = 3.14159265358979323846 / 180, R = 6371000.0;
    auto at = [&](double de, double dn) { return adsbmap::project(p.lat + dn / R / k, p.lon + de / (R * std::cos(p.lat * k)) / k); };
    const ImU32 cDots = IM_COL32(255, 120, 90, 70), c50 = IM_COL32(255, 210, 90, 230), c95 = IM_COL32(255, 150, 70, 200), cEl = IM_COL32(120, 200, 255, 220);
    if (O().drawMembers) for (const auto& m : p.members) dl->AddCircleFilled(adsbmap::project(m.first, m.second), 1.5f * gUi, cDots, 6);
    if (!p.path.empty()) {   // the nominal ground track: a thin line
        ImVec2 prev = adsbmap::project(p.path.front().first, p.path.front().second);
        for (size_t i = 1; i < p.path.size(); i++) { const ImVec2 q = adsbmap::project(p.path[i].first, p.path[i].second); dl->AddLine(prev, q, IM_COL32(255, 120, 90, 120), 1.f * gUi); prev = q; }
    }
    if (p.hasSpread && (am != 0 || p.areas.empty())) {
        ImVec2 pts[73];
        auto circle = [&](double r, ImU32 col, float w) {
            for (int i = 0; i <= 72; i++) { const double a = i * 5 * k; pts[i] = at(r * std::sin(a), r * std::cos(a)); }
            dl->AddPolyline(pts, 73, col, 0, w * gUi);
        };
        circle(p.r50M, c50, 1.6f); circle(p.r95M, c95, 1.2f);
        const double ang = p.ellAngleDeg * k, s95 = 2.4477;   // the 95 % ellipse of a 2-D normal
        for (int i = 0; i <= 72; i++) {
            const double a = i * 5 * k, al = s95 * p.ellMajorM * std::cos(a), cr = s95 * p.ellMinorM * std::sin(a);
            pts[i] = at(al * std::sin(ang) + cr * std::cos(ang), al * std::cos(ang) - cr * std::sin(ang));
        }
        dl->AddPolyline(pts, 73, cEl, 0, 1.4f * gUi);
    }
    if (p.climbing && p.hasBurst) {   // where the balloon is expected to burst, at the assumed height
        const ImVec2 b = adsbmap::project(p.burstLat, p.burstLon);
        const ImU32 amber = ImGui::ColorConvertFloat4ToU32(pal::warnAmber());
        dl->AddCircle(b, 6 * gUi, amber, 16, 1.8f * gUi);
        struct tm bl; const time_t bt = (time_t)p.burstUnix; bl = *localtime(&bt);
        char bb[96]; std::snprintf(bb, sizeof bb, "burst %02d:%02d at %.1f km (assumed)", bl.tm_hour, bl.tm_min, p.burstAltM / 1000.0);
        adsbmap::mapLabel(dl, ImVec2(b.x + 8 * gUi, b.y - 7 * gUi), amber, bb);
    }
    const ImVec2 e = at(0, 0);
    const float r = 6 * gUi;
    dl->AddLine(ImVec2(e.x - r, e.y - r), ImVec2(e.x + r, e.y + r), IM_COL32(255, 80, 70, 255), 2.f * gUi);
    dl->AddLine(ImVec2(e.x - r, e.y + r), ImVec2(e.x + r, e.y - r), IM_COL32(255, 80, 70, 255), 2.f * gUi);
    ImGuiTextBuffer landingLabel;
    const int s = (int)std::max(0.0, p.secondsLeft);
    if (p.hasSpread) landingLabel.appendf("lands in %d:%02d, 50 %% within %.0f m, 95 %% within %.0f m", s / 60, s % 60, p.r50M, p.r95M);
    else landingLabel.appendf(tr("lands in %d:%02d"), s / 60, s % 60);
    adsbmap::mapLabel(dl, ImVec2(e.x + 9 * gUi, e.y + 4 * gUi), IM_COL32(255, 215, 120, 240), landingLabel.c_str());
}

void sondePredict40Network() {
    Opts& o = O();
    if (ImGui::Checkbox(tr("Download terrain and wind forecasts for the landing prediction##sondepnet"), &o.net)) save();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", tr("On by default. The landing prediction may fetch:\n- elevation tiles (1 x 1 degree SRTM, s3.amazonaws.com/elevation-tiles-prod, 10 to 25 MB each, kept in the terrain folder),\n- winds of three models (GFS, ECMWF, ICON) and near-ground winds for a small box of rounded points around the sonde (api.open-meteo.com; it receives those points, rounded to 0.25 degrees, and the hour), at most every 2 minutes, kept in the sonde-wind folder,\n- GFS winds from NOAA NOMADS when Open-Meteo fails.\nNothing else is sent. Offline mode (Settings) turns all of it off."));
    if (o.net && plat::prefs().getB("offlineMode", false)) ImGui::TextDisabled("%s", tr("Offline mode is on: nothing is downloaded."));
    // 5.5, optional extra sources (both off by default, both need the download switch above)
    {
        // typed into a buffer of its own and applied on Enter or when the field loses focus: a half-typed address must not go live
        static char buf[256];
        static bool typing = false;
        if (!typing) std::snprintf(buf, sizeof buf, "%s", o.tawhiri.c_str());
        ImGui::SetNextItemWidth(std::min(260 * gUi, ImGui::GetContentRegionAvail().x));
        ImGui::InputText(tr("Your own Tawhiri server##sondeptw"), buf, sizeof buf);
        typing = ImGui::IsItemActive();
        if (ImGui::IsItemDeactivatedAfterEdit()) { o.tawhiri = buf; save(); }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", tr("Optional. The address of a Tawhiri prediction server you run yourself, e.g. http://192.168.1.10:8000. Empty: off.\nFor the selected sonde, at most every 2 minutes, it receives the sonde's position (rounded to 0.25 degrees), height and time, and its path is used as one more wind model. The public prediction service is never used."));
        if (!o.tawhiri.empty() && !dect2::sondepred::tawhiriBaseAllowed(o.tawhiri)) ImGui::TextColored(pal::warnAmber(), "%s", tr("this server cannot be used; enter a server you run"));
        else if (tawhiriOn()) { const std::string st = sourceStatus(tawhiri().status()); if (!st.empty()) ImGui::TextDisabled("%s", st.c_str()); }
        if (ImGui::Checkbox(tr("Network prediction feed##sondepfeed"), &o.feed)) save();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", tr("Off by default. Listens to the radiosonde network's own landing predictions of the sondes you are receiving, over one MQTT-over-WebSockets connection (api.v2.sondehub.org gives the address). It sends the serial numbers of the sondes you are receiving now (up to 8) and nothing else. The prediction is drawn as a separate thin line."));
        if (feedOn()) { const std::string st = sourceStatus(feedRunner().status()); if (!st.empty()) ImGui::TextDisabled("%s", st.c_str()); }
    }
}

void sondePredict40Advanced() {
    Opts& o = O();
    bool ch = false;
    ch |= ImGui::Checkbox(tr("landing prediction 4.0##sp40"), &o.on);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The wind the sonde measured on the way up, the fall rate fitted to the descent, a Kalman filter on the drift near the ground,\nthe terrain and (opt-in) a wind forecast, with an uncertainty ellipse. Off: the 3.9 estimate (constant drift, sea-level ground)."));
    if (!o.on) { if (ch) { invalidateHearing(); save(); } return; }
    ImGui::Indent();
    ch |= ImGui::Checkbox(tr("ascent winds##sp40a"), &o.ascent); ImGui::SameLine();
    ch |= ImGui::Checkbox(tr("fitted fall rate##sp40f"), &o.fit); ImGui::SameLine();
    ch |= ImGui::Checkbox(tr("drift filter##sp40k"), &o.kalman);
    ch |= ImGui::Checkbox(tr("terrain##sp40t"), &o.terrain); ImGui::SameLine();
    ch |= ImGui::Checkbox(tr("ensemble dots##sp40d"), &o.drawMembers);
    {
        const char* am[] = {tr("shaded"), tr("circles"), tr("both")};
        ImGui::SetNextItemWidth(std::min(120 * gUi, ImGui::GetContentRegionAvail().x));
        ch |= ImGui::Combo(tr("landing area##sp40area"), &o.areaMode, am, 3);
    }
    ch |= ImGui::Checkbox(tr("hearing help##sp40hear"), &o.hear); ImGui::SameLine();
    ch |= ImGui::Checkbox(tr("before launch##sp40pre"), &o.pre);
    const char* src[] = {"Open-Meteo", "none"};
    ImGui::SetNextItemWidth(std::min(190 * gUi, ImGui::GetContentRegionAvail().x));
    if (ImGui::Combo(tr("wind forecast##sp40s"), &o.source, src, 2)) ch = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("For the layers the ascent did not measure (above the highest point heard, or all of them when the ascent was missed).\nOpen-Meteo needs the download switch in \"me / prediction\"."));
    ImGui::SetNextItemWidth(std::min(120 * gUi, ImGui::GetContentRegionAvail().x));
    ch |= ImGui::SliderFloat(tr("final approach window##sp40w"), &o.approachS, 30, 120, "%.0f s");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Seconds of the newest GPS fixes that give the wind the sonde is drifting in now, used in the last 2 km above ground. Shorter follows changes faster but is noisier; longer is steadier. Typical 60 s."));
    ImGui::SetNextItemWidth(std::min(120 * gUi, ImGui::GetContentRegionAvail().x));
    ch |= ImGui::SliderFloat(tr("drift reach below##sp40c"), &o.corrLen, 100, 3000, "%.0f m");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How far below the sonde the wind it is drifting in now is still trusted before the wind measured on the way up takes over again. Metres. Typical 600 m."));
    ImGui::SetNextItemWidth(std::min(120 * gUi, ImGui::GetContentRegionAvail().x));
    ch |= ImGui::SliderFloat(tr("wind change since ascent##sp40g"), &o.windChange, 0, 5, "%.1f m/s/h");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How much the wind you measured on the way up is assumed to have changed per hour. It does not move the landing point: it widens the uncertainty circles. m/s per hour, typical 1."));
    ImGui::SetNextItemWidth(std::min(120 * gUi, ImGui::GetContentRegionAvail().x));
    ch |= ImGui::SliderInt(tr("ensemble members##sp40m"), &o.members, 0, 1000);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How many random variations of fall rate, wind and start position are flown to draw the 50 and 95 percent circles. More is smoother but slower; 0 draws no circles. Typical 200."));
    {
        std::lock_guard<std::mutex> l(T().mu);
        if (!T().msg.empty()) ImGui::TextDisabled("%s", T().msg.c_str());
    }
    const std::string st = fetcher().status();
    if (!st.empty()) ImGui::TextDisabled("%s", tr(st.c_str()));
    if (ImGui::TreeNode(trw("How the prediction works##sp40help"))) {
        ImGui::PushTextWrapPos(std::min(430 * gUi, ImGui::GetContentRegionAvail().x));
        ImGui::TextWrapped("%s", tr("While the sonde climbs, its own track is cut into 200 m layers and the wind of each layer is measured from how far it drifted. After the burst, the fall rate is fitted to the measured descent (a parachute falls faster in thin air), and the wind it drifts in now, from the newest fixes, replaces the ascent wind in the layers just below it, fading with depth. Climb rate, fall rate and drift are averaged over the \"landing average\" window (default 10 s), not taken from two neighbouring fixes. If the ascent was missed, an optional forecast fills the gaps. The path is then flown down to the ground, which is read from the terrain tiles if downloaded, else from the ground height you set. The circles come from flying a few hundred varied copies: half of them land inside the 50 percent circle, 95 percent inside the larger one."));
        ImGui::PopTextWrapPos();
        ImGui::TreePop();
    }
    ImGui::Unindent();
    if (ch) { invalidatePredictions(); save(); }
}

// "me / prediction": predict now, the burst and fall rate assumed while the sonde climbs, and the download switch
void sondePredict40Popup() {
    Opts& o = O();
    if (ImGui::Button(tr("Predict now##sondepnow"))) {
        invalidatePredictions(true);
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Works the prediction out again at once and asks for a fresh wind forecast. It also updates by itself about once a second for the selected sonde."));
    ImGui::SetNextItemWidth(120 * gUi);
    if (ImGui::SliderFloat(tr("burst altitude (km)##sondepb"), &o.burstKm, 15, 40, "%.1f")) save();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Height the balloon is assumed to burst at while the sonde still climbs. Kilometres. Typical 25 to 35 (a 350 g balloon: about 30)."));
    ImGui::SetNextItemWidth(120 * gUi);
    if (ImGui::SliderFloat(tr("descent at sea level (m/s)##sondepd"), &o.descent, 2, 12, "%.1f")) save();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How fast the parachute falls near the ground, assumed before the burst. Metres per second. Typical 5 (RS41 about 5, DFM about 6)."));
    ImGui::TextDisabled("%s", tr("Used while the sonde climbs; once it falls, the measured fall rate is used."));
    if (o.on) {
        bool changed = ImGui::Checkbox(tr("ascent winds##sondepasc"), &o.ascent);
        changed |= ImGui::Checkbox(tr("fitted fall rate##sondepfit"), &o.fit);
        changed |= ImGui::Checkbox(tr("use shared winds for tracked sondes##sondepshared"), &o.sharedWinds);
        if (changed) { invalidatePredictions(); save(); }
        ImGui::BeginDisabled(!o.hear || !o.terrain);
        if (ImGui::Checkbox(tr("show best listening spot##sondepspot"), &o.showSpot)) { invalidateHearing(); save(); }
        ImGui::EndDisabled();
    }
    if (ImGui::Button(tr("forget shared winds##sondepforget"))) {
        if (Shared* sh = SH()) { invalidatePredictions(); sh->bank.forget(); sh->bankDirty = false; persist(std::make_shared<dect2::sondepred::WindBank>(sh->bank), nullptr); }
    }
    sondePredict40Network();
}

void sondePredict40CalibLine() {
    Shared* sh = SH();
    if (!sh) return;
    const dect2::SondeCalib::BandStat st = sh->calib.stat(1);   // band 1 is 5 km above ground
    if (st.n >= 5) ImGui::TextDisabled(tr("your median error from 5 km: %.0f m (%d flights)"), st.medianErrM, st.n);
}

namespace {
struct Hear {
    std::mutex mu;
    dect2::StaticThread th;
    std::atomic<bool> busy{false};
    sondemap::HearingRequest request;
    std::string forSerial;
    bool have = false;
    dect2::sondepred::HearResult r;
    dect2::sondepred::SpotResult spot;
};
Hear& H() { static Hear* h = new Hear(); return *h; }   // never destroyed: the thread may run at exit

void invalidateHearing() {
    Hear& h = H();
    std::lock_guard<std::mutex> l(h.mu);
    h.request.cancelled = true;
    h.have = false;
}

double aglOf(const Entry& e, const dect2::SondeInfo& s) {
    const double geoid = e.altEll ? dect2::sondepred::geoidUndulationM(s.lat, s.lon) : 0;
    return s.altM - geoid - e.pred.groundM;
}

void hearingHelp(App&, ImDrawList* dl, const dect2::SondeInfo& s, Entry& e) {
    Hear& h = H();
    const double now = ImGui::GetTime();
    if (!h.busy.load() && h.th.joinable()) h.th.join();
    if (h.busy.load() && h.request.serial != s.serial) invalidateHearing();
    // my position: the chase GPS while it has a fix, else the location set in Decode > Map (not tied to the "show my station" switch)
    double meLat = 0, meLon = 0, meAlt = 0;
    const bool haveMe = sondeChasePosition(meLat, meLon, meAlt) || (receiverLocationSet() && (receiverLocation(meLat, meLon), true));
    std::shared_ptr<const dect2::prop::Terrain> terr;
    { std::lock_guard<std::mutex> l(T().mu); terr = T().t; }
    if (e.predAt < 0 || !e.pred.valid || e.pred.pathFull.empty()) return;   // wait for the updated path after settings change
    if (haveMe && terr && !terr->empty() && !h.th.joinable() && h.request.due(s.serial, O().showSpot, now)) {
        h.request.start(s.serial, O().showSpot, now);
        h.busy = true;
        const std::vector<dect2::sondepred::PathPoint> path = e.pred.pathFull;
        const double la = meLat, lo = meLon, mhz = s.freqHz > 0 ? s.freqHz / 1e6 : 403.0;
        const std::string serial = s.serial;
        h.th = std::thread([terr, path, la, lo, mhz, serial, findSpot = h.request.findSpot] {
            Hear& hh = H();
            const dect2::sondepred::HearResult r = dect2::sondepred::lowestHeard(*terr, la, lo, 2.0, path, mhz);
            dect2::sondepred::SpotResult sp{};
            if (findSpot) sp = dect2::sondepred::bestSpot(*terr, path, la, lo, mhz, 10, 300, [&hh] { return hh.request.cancelled.load(); });
            std::lock_guard<std::mutex> l(hh.mu);
            if (!hh.request.cancelled.load()) { hh.r = r; hh.spot = sp; hh.forSerial = serial; hh.have = true; }
            hh.busy = false;
        });
    }
    const ImVec2 e0 = adsbmap::project(e.pred.lat, e.pred.lon);
    ImVec2 at(e0.x + 9 * gUi, e0.y + 20 * gUi);
    const ImU32 col = palCol(pal::okGreen(), 0.95f);
    if (!haveMe) { adsbmap::mapLabel(dl, at, col, tr("set your position for hearing help")); return; }
    std::lock_guard<std::mutex> l(h.mu);
    if (!h.have || h.forSerial != s.serial || !h.r.ok) return;
    char b[128];
    std::snprintf(b, sizeof b, tr("you should hear it down to about %.0f m above ground"), h.r.lowestAglM);
    adsbmap::mapLabel(dl, at, col, b);
    if (O().showSpot && h.spot.ok) {
        const ImVec2 q = adsbmap::project(h.spot.lat, h.spot.lon);
        dl->AddCircle(q, 7 * gUi, col, 18, 1.8f * gUi);
        dl->AddCircleFilled(q, 2 * gUi, col, 8);
        std::snprintf(b, sizeof b, tr("best spot to listen: %.1f km from you"), h.spot.distFromRxKm);
        adsbmap::mapLabel(dl, ImVec2(q.x + 10 * gUi, q.y - 7 * gUi), col, b);
    }
}
}  // namespace

// 5.5, per sonde on the map: the lost-signal marker (the sonde was falling above ground and has not been heard for 20 s) and, for the
// selected sonde, the hearing help. The search runs on a background thread; this only draws its answer.
void sondePredict40Extras(App& a, ImDrawList* dl, const dect2::SondeInfo& s, bool selected) {
    if (selected && feedOn()) {   // the network's prediction: a thin separate line and its landing, labelled
        for (const auto& fp : feedRunner().snapshot()) {
            if (fp.serial != s.serial || fp.path.size() < 2) continue;
            const ImU32 col = palCol(pal::accent(), 0.8f);
            ImVec2 prev = adsbmap::project(fp.path.front().lat, fp.path.front().lon);
            for (size_t i = 1; i < fp.path.size(); i++) { const ImVec2 q = adsbmap::project(fp.path[i].lat, fp.path[i].lon); dl->AddLine(prev, q, col, 1.f * gUi); prev = q; }
            const dect2::sondepred::PathPoint& L = fp.path.back();
            const ImVec2 e = adsbmap::project(L.lat, L.lon);
            const float rr = 5 * gUi;
            dl->AddLine(ImVec2(e.x - rr, e.y), ImVec2(e.x + rr, e.y), col, 1.8f * gUi);
            dl->AddLine(ImVec2(e.x, e.y - rr), ImVec2(e.x, e.y + rr), col, 1.8f * gUi);
            adsbmap::mapLabel(dl, ImVec2(e.x + 9 * gUi, e.y - 14 * gUi), col, tr("network prediction"));
            break;
        }
    }
    auto it = E().find(s.serial);
    if (it == E().end()) return;
    Entry& e = it->second;
    if (!e.pred.valid || e.pred.pathFull.empty()) return;
    if (e.seenDesc && s.lastHeardS > 20 && aglOf(e, s) > 150) {
        const double unixNow = e.clock.lastUnix + s.lastHeardS;   // the sonde's own clock (or the wall clock when it sends none) at the last frame, plus the silence
        const dect2::sondepred::NowEstimate est = dect2::sondepred::estimateNow(e.pred.pathFull, unixNow);
        if (est.ok) {
            const ImVec2 q = adsbmap::project(est.lat, est.lon);
            const ImU32 col = palCol(pal::warnAmber(), 0.95f);
            dl->AddCircle(q, 7 * gUi, col, 20, 1.8f * gUi);
            ImGuiTextBuffer estimateLabel;
            if (!est.landed) {
                const int sl = (int)std::max(0.0, est.secondsToLanding);
                estimateLabel.appendf(tr("estimated altitude %.0f m, lands in %d:%02d"), est.altM, sl / 60, sl % 60);
            } else {
                const time_t t = (time_t)e.pred.pathFull.back().unixT; struct tm lt;   // UTC, like the launch times
#ifdef _WIN32
                gmtime_s(&lt, &t);
#else
                gmtime_r(&t, &lt);
#endif
                estimateLabel.appendf(tr("landed about %02d:%02d UTC (%d min ago)"), lt.tm_hour, lt.tm_min, (int)std::max(0.0, -est.secondsToLanding / 60));
            }
            adsbmap::mapLabel(dl, ImVec2(q.x + 10 * gUi, q.y + 4 * gUi), col, estimateLabel.c_str());
        }
    }
    if (selected && O().hear && O().terrain) hearingHelp(a, dl, s, e);
}

namespace {
struct PreRes { dect2::SondePrediction pred; };
struct PreState {
    std::mutex mu;
    dect2::StaticThread th;
    std::atomic<bool> busy{false};
    std::map<int, PreRes> res;                    // by site id, written by the worker
    std::map<int, double> retryAt;                // UI thread: the earliest ImGui time each site may start (or ask for its forecast) again
    std::map<int, double> waitSince;              // UI thread: when a site began waiting for its forecast
    struct Launch { double at = -1e9; dect2::LaunchPrediction lp; };
    std::map<int, Launch> launch;                 // UI thread: predictNextLaunch per site, refreshed once a minute
    std::map<int, std::vector<std::pair<double, double>>> pts;
    std::map<int, dect2::sondepred::ForecastWinds> fc;
    std::map<int, bool> fcOk;
};
PreState& PS() { static PreState* p = new PreState(); return *p; }
}  // namespace

// 5.5, before launch: for each known site whose launch clock says a launch within 3 hours, the flight from the site is predicted once per
// 10 minutes (background thread) and drawn faint with the launch time. Every site has its own retry time, so a site that waits for its
// forecast or fails never holds up the others; the terrain tile of the site is asked for, and a flight waits until it is there.
void sondePredict40PreLaunch(ImDrawList* dl) {
    const Opts& o = O();
    if (!o.pre || !o.on) return;
    PreState& ps = PS();
    const double now = ImGui::GetTime();
    const int64_t wall = (int64_t)std::time(nullptr);
    if (!ps.busy.load() && ps.th.joinable()) ps.th.join();
    Shared* sh = SH();
    bool started = false;
    for (const dect2::SondeSite& site : sondeSitesAll()) {
        PreState::Launch& lc = ps.launch[site.id];
        if (now - lc.at > 60) { lc.at = now; lc.lp = dect2::predictNextLaunch(site.launchTimes, wall); }
        const dect2::LaunchPrediction& lp = lc.lp;
        if (!lp.valid || lp.nextUtc - wall > 3 * 3600) continue;
        const ImVec2 sp = adsbmap::project(site.lat, site.lon);
        {   // drawn faint: the flight, its landing, the launch time
            std::lock_guard<std::mutex> l(ps.mu);
            auto r = ps.res.find(site.id);
            if (r != ps.res.end() && r->second.pred.valid) {
                const dect2::SondePrediction& p = r->second.pred;
                ImVec2 prev = sp;
                for (const auto& q : p.path) { const ImVec2 c = adsbmap::project(q.first, q.second); dl->AddLine(prev, c, palCol(pal::accent(), 0.35f), 1.f * gUi); prev = c; }
                const ImVec2 e = adsbmap::project(p.lat, p.lon);
                const float rr = 5 * gUi;
                dl->AddLine(ImVec2(e.x - rr, e.y - rr), ImVec2(e.x + rr, e.y + rr), palCol(pal::accent(), 0.5f), 1.5f * gUi);
                dl->AddLine(ImVec2(e.x - rr, e.y + rr), ImVec2(e.x + rr, e.y - rr), palCol(pal::accent(), 0.5f), 1.5f * gUi);
            }
        }
        const int sod = (int)(lp.nextUtc % 86400);
        char b[64];
        std::snprintf(b, sizeof b, tr("next launch %02d:%02d UTC"), sod / 3600, sod / 60 % 60);
        adsbmap::mapLabel(dl, ImVec2(sp.x + 9 * gUi, sp.y + 6 * gUi), palCol(pal::accent(), 0.7f), b);
        if (started || ps.busy.load() || !sh || now < ps.retryAt[site.id]) continue;
        // the ground at the site: its terrain tile (asked for here, the live sonde's tile is not enough); the flight waits until it is loaded
        std::shared_ptr<const dect2::prop::Terrain> terr;
        double h0 = 0;
        if (o.terrain) {
            wantTerrain(site.lat, site.lon);
            { std::lock_guard<std::mutex> l(T().mu); terr = T().t; }
            if (!terr || terr->empty() || !terr->heightAt(site.lat, site.lon, h0)) continue;
        }
        // the wind forecast for the launch hour (the same fetch path and switch as the live prediction)
        const dect2::sondepred::WindBank& bank = sh->bank;
        bool fcOk = ps.fcOk[site.id];
        if (o.source == 0 && netAllowed() && !fcOk) {
            double mla = site.lat, mlo = site.lon;
            if (!site.landings.empty()) { mla = mlo = 0; for (const auto& l : site.landings) { mla += l.first; mlo += l.second; } mla /= site.landings.size(); mlo /= site.landings.size(); }
            ps.pts[site.id] = dect2::sondepred::forecastPoints(site.lat, site.lon, mla, mlo);
            fetcher().request(ps.pts[site.id], (double)lp.nextUtc, now);
            fcOk = ps.fcOk[site.id] = fetcher().get(ps.pts[site.id], (double)lp.nextUtc, ps.fc[site.id]);
            if (!fcOk) {   // not here yet: this site asks again soon (a failure: in 10 minutes) and the next site gets its turn
                if (!ps.waitSince.count(site.id)) ps.waitSince[site.id] = now;
                if (now - ps.waitSince[site.id] > 300) { ps.waitSince.erase(site.id); ps.retryAt[site.id] = now + 600; }
                else ps.retryAt[site.id] = now + (fetcher().busy() ? 15 : 130);   // 130 s: past the fetcher's minimum gap
                continue;
            }
            ps.waitSince.erase(site.id);
        }
        if (!fcOk && bank.serials() == 0) { ps.retryAt[site.id] = now + 60; continue; }   // neither a forecast nor shared winds: the predictor would answer invalid
        started = true;
        ps.retryAt[site.id] = now + 600; ps.fcOk[site.id] = false;
        ps.busy = true;
        if (ps.th.joinable()) ps.th.join();
        const dect2::SondeSite sc = site;
        const dect2::sondepred::ForecastWinds fcc = fcOk ? ps.fc[site.id] : dect2::sondepred::ForecastWinds();
        const dect2::sondepred::WindBank bankCopy = bank;   // the UI thread keeps changing the live one
        const double burstKm = o.burstKm, descent = o.descent;
        const int members = std::min(o.members, 100);
        const bool useFc = fcOk;
        ps.th = std::thread([sc, fcc, bankCopy, terr, h0, burstKm, descent, members, useFc, launch = lp.nextUtc] {
            PreState& p = PS();
            dect2::SondePredictEnv env;
            if (useFc) env.forecast = &fcc;
            env.bank = &bankCopy;
            if (terr && !terr->empty()) env.ground = [terr](double la, double lo, double& h) { return terr->heightAt(la, lo, h); };   // h0: that terrain's datum
            const dect2::sondepred::BurstPrior prior = dect2::sondepred::burstPrior(-1, (double)launch, h0, 0, &sc, burstKm * 1000.0, descent);
            dect2::SondePredictOpts po;
            po.members = members; po.useTerrain = terr && !terr->empty(); po.burstM = burstKm * 1000.0; po.defaultSeaLevelDescentMs = descent;
            const dect2::SondePrediction r = dect2::predictFromSite(sc.lat, sc.lon, h0, (double)launch, prior, po, env);
            std::lock_guard<std::mutex> l(p.mu);
            p.res[sc.id].pred = r;
            p.busy = false;
        });
    }
}
