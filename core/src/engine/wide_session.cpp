// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wide multi-signal decode: see wide_session.h.
#include "dect2/engine/wide_session.h"
#include "dect2/common/diag.h"
#include "dect2/common/timecompat.h"
#include "dect2/acars/acars_rx.h"
#include "dect2/adsb/adsb_rx.h"
#include "dect2/ais/ais_rx.h"
#include "dect2/autodet/autodet.h"
#include "dect2/channels/freq_db.h"
#include "dect2/channels/tvchan.h"
#include "dect2/dab/dab_census.h"
#include "dect2/dsp/carrierfind.h"
#include "dect2/engine/channelizer.h"
#include "dect2/engine/multitv.h"
#include "dect2/fm/fm_census.h"
#include "dect2/general/am_census.h"
#include "dect2/sonde/sonde_rx.h"
#include "dect2/t2/t2rx.h"
#include "dect2/airports/airports.h"
#include "dect2/geo/maplayers.h"
#include "dect2/tetra/tetra_rx.h"
#include "dect2/tetra/tetra_tel.h"
#include "dect2/inmsat/inmsat_rx.h"
#include "dect2/inmsat/inmsat_tel.h"
#include "dect2/vdl2/vdl2_rx.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <thread>

namespace dect2 {

const char* wsKindName(WsKind k) {
    static const char* const n[] = {"unknown", "DMR", "P25", "NXDN", "dPMR", "D-STAR", "Fusion", "M17", "Pager", "APRS", "AM", "NFM", "DVB-T", "DVB-T2", "TETRA", "Inmarsat", "no decoder", "FM radio", "DAB", "AM radio", "AIS", "ADS-B", "ACARS", "VDL2", "Radiosonde"};
    return (int)k >= 0 && (int)k < (int)WsKind::Count ? n[(int)k] : "unknown";
}
int wsKindStdMode(WsKind k) {
    switch (k) {
    case WsKind::Dmr: return 10;
    case WsKind::P25: return 51;
    case WsKind::Nxdn: return 39;
    case WsKind::Dpmr: return 46;
    case WsKind::Dstar: return 34;
    case WsKind::Fusion: return 129;
    case WsKind::M17: return 32;
    case WsKind::Pager: return 24;
    case WsKind::Packet: return 25;
    default: return 0;
    }
}
const char* wsStateName(WsState s) {
    static const char* const n[] = {"identifying", "running", "off", "dropped (CPU)", "no decoder", "unidentified"};
    return (int)s >= 0 && (int)s <= 5 ? n[(int)s] : "";
}

namespace {

constexpr double kIdRate = 96000.0;
constexpr double kTickSec = 0.25;
constexpr int kTvIdBase = 1000000;
constexpr int kRadioIdBase = 2000000, kRadioIdStep = 2000000;   // + radioIdx() * the step + the frequency in kHz: a station keeps its id over a retune
constexpr int kRadioKinds = 8;
constexpr int kMaxIdentifying = 6;
constexpr double kTvZoneMarginHz = 500000.0;   // narrow carriers are not searched this close to a TV slot
constexpr double kKnownTolHz = 7000.0;

bool bankKind(WsKind k) { return wsKindStdMode(k) != 0; }
bool vfoKind(WsKind k) { return k == WsKind::Am || k == WsKind::Nfm; }
bool spanKind(WsKind k) { return k == WsKind::Tetra || k == WsKind::Inmarsat; }
int spanIdx(WsKind k) { return k == WsKind::Tetra ? 0 : 1; }
int radioIdx(WsKind k) { return (int)k - (int)WsKind::FmRadio; }   // FM, DAB, AM, then the services

constexpr double kFmLo = 76e6, kFmFull = 87.5e6, kFmHi = 108e6;   // Japan starts at 76 MHz; from 87.5 MHz nothing but FM radio is sent
// the medium-wave and short-wave broadcast bands (kHz): between them an AM signal is somebody else's
bool amBroadcast(double khz) {
    static const double b[][2] = {{148, 284}, {520, 1710}, {2300, 2495}, {3200, 3400}, {3900, 4000}, {4750, 5060}, {5800, 6325}, {7200, 7600}, {9300, 9995},
                                  {11550, 12160}, {13500, 13900}, {15000, 15830}, {17450, 17950}, {18900, 19020}, {21400, 21900}, {25600, 26100}};
    for (const auto& r : b) if (khz >= r[0] && khz <= r[1]) return true;
    return false;
}
std::string trimmed(const std::string& s) {
    const size_t a = s.find_first_not_of(' ');
    return a == std::string::npos ? std::string() : s.substr(a, s.find_last_not_of(' ') - a + 1);
}

WsKind kindOfDbMode(const std::string& m) {
    if (m == "dmr") return WsKind::Dmr;
    if (m == "p25") return WsKind::P25;
    if (m == "nxdn") return WsKind::Nxdn;
    if (m == "dpmr") return WsKind::Dpmr;
    if (m == "dstar") return WsKind::Dstar;
    if (m == "m17") return WsKind::M17;
    if (m == "fusion" || m == "ysf") return WsKind::Fusion;
    if (m == "pocsag" || m == "flex") return WsKind::Pager;
    if (m == "packet") return WsKind::Packet;
    return WsKind::Unknown;
}

struct DbCh { double hz; WsKind kind; std::string mode; };
const std::vector<DbCh>& dbChannels() {
    static const std::vector<DbCh> v = [] {
        std::vector<DbCh> r;
        for (const FreqEntry& e : builtinFrequencies()) { const WsKind k = kindOfDbMode(e.mode); if (k != WsKind::Unknown) r.push_back({(double)e.hz, k, e.mode}); }
        std::sort(r.begin(), r.end(), [](const DbCh& a, const DbCh& b) { return a.hz < b.hz; });
        return r;
    }();
    return v;
}

WsKind kindOfVoice(int sys) {
    switch (sys) {
    case autodet::VoiceDmr: return WsKind::Dmr;
    case autodet::VoiceP25: case autodet::VoiceP25p2: return WsKind::P25;
    case autodet::VoiceNxdn48: case autodet::VoiceNxdn96: return WsKind::Nxdn;
    case autodet::VoiceDstar: return WsKind::Dstar;
    case autodet::VoiceDpmr: return WsKind::Dpmr;
    case autodet::VoiceYsf: return WsKind::Fusion;
    case autodet::VoiceM17: return WsKind::M17;
    default: return WsKind::Unknown;
    }
}

// Low-pass with a steep Blackman-windowed sinc (cut in Hz), in place
void sharpen(std::vector<cf32>& x, double rate, double cutHz) {
    const int taps = 241;
    std::vector<float> h((size_t)taps);
    const double fc = std::min(0.499, cutHz / rate);
    double sum = 0;
    for (int i = 0; i < taps; i++) {
        const double k = i - (taps - 1) / 2.0;
        const double sc = k == 0 ? 2 * fc : std::sin(2 * M_PI * fc * k) / (M_PI * k);
        const double w = 0.42 - 0.5 * std::cos(2 * M_PI * i / (taps - 1)) + 0.08 * std::cos(4 * M_PI * i / (taps - 1));
        h[(size_t)i] = (float)(sc * w); sum += sc * w;
    }
    for (float& v : h) v = (float)(v / sum);
    std::vector<cf32> y(x.size());
    const size_t n = x.size();
    for (size_t i = (size_t)taps; i < n; i++) {
        float re = 0, im = 0;
        const cf32* p = &x[i - (size_t)taps + 1];
        for (int k = 0; k < taps; k++) { re += h[(size_t)(taps - 1 - k)] * p[k].real(); im += h[(size_t)(taps - 1 - k)] * p[k].imag(); }
        y[i] = cf32(re, im);
    }
    x.assign(y.begin() + taps, y.end());
}

// What one service heard on one channel
struct ServiceRow { double hz = 0, widthHz = 0; double levelDb = -200, snrDb = 0; bool heard = false, locked = false; uint64_t items = 0; std::string identity, info; };
std::vector<MapMarker> placesOf(const AisTelemetry& t) { return markersFromAis(t); }
std::vector<MapMarker> placesOf(const AdsbTelemetry& t) { return markersFromAdsb(t); }
std::vector<MapMarker> placesOf(const SondeTelemetry& t) { return markersFromSonde(t); }
template <class T> std::vector<MapMarker> placesOf(const T&) { return {}; }

struct Service {
    WsKind kind; double idleHz;      // where its entry stands before anything was heard
    bool on = true;
    double cpu0 = 0;
    Service(WsKind k, double hz) : kind(k), idleHz(hz) {}
    virtual ~Service() = default;
    virtual void feed(const cf32* x, size_t n) = 0;
    virtual std::vector<ServiceRow> rows() = 0;
    virtual bool places(std::vector<MapMarker>& v) const = 0;   // false: nothing new since the rows() before the last
    virtual void flush() {}
    virtual double threadCpu() { return 0; }   // seconds on a thread of its own
};
template <class Rx, class Tel> struct ServiceOf : Service {
    using Rows = std::function<std::vector<ServiceRow>(const Tel&)>;
    Rx rx; Tel tel; uint64_t seq = 0; Rows make; bool fresh = false;
    ServiceOf(WsKind k, double hz, Rows m) : Service(k, hz), make(std::move(m)) {}
    void feed(const cf32* x, size_t n) override { rx.feed(x, n); }
    std::vector<ServiceRow> rows() override { Tel t; fresh = rx.telemetry(t, seq); if (fresh) { tel = std::move(t); seq = tel.seq; } return make(tel); }
    bool places(std::vector<MapMarker>& v) const override { if (fresh) v = placesOf(tel); return fresh; }
    void flush() override { if constexpr (requires { rx.flush(); }) rx.flush(); }
    double threadCpu() override { if constexpr (requires { rx.cpuSeconds(); }) return rx.cpuSeconds(); else return 0; }
};
constexpr double kServiceHeardSec = 30;

std::string joined(const std::string& a, const std::string& b) { return a.empty() ? b : b.empty() ? a : a + ", " + b; }

std::vector<ServiceRow> aisRows(const AisTelemetry& t) {
    std::vector<ServiceRow> v;
    for (int c = 0; c < 4; c++) {
        if (!(t.channelMask & (1 << c))) continue;
        ServiceRow r; r.hz = aisChannelHz(c); r.widthHz = 25e3; r.levelDb = t.levelDbfs[c]; r.snrDb = std::max(0.f, t.levelDbfs[c] - t.noiseDbfs[c]);
        r.heard = r.locked = t.burstsPerMin[c] > 0; r.identity = aisChannelName(c); r.items = t.blocksOk;
        if (t.vesselCount) {
            const AisVessel& s = t.vessels.front();
            r.info = std::to_string(t.vesselCount) + " stations, last " + (s.name.empty() ? std::to_string(s.mmsi) : s.name);
        }
        v.push_back(r);
    }
    return v;
}
std::vector<ServiceRow> adsbRows(const AdsbTelemetry& t) {
    ServiceRow r; r.hz = 1090e6; r.widthHz = 2e6; r.levelDb = t.levelDbfs; r.snrDb = t.snrDb; r.heard = r.locked = t.state == 2; r.items = t.blocksOk; r.identity = "ADS-B";
    if (t.aircraftCount) {
        r.info = std::to_string(t.aircraftCount) + " aircraft";
        if (!t.frames.empty()) r.info += ", " + t.frames.back().what;
    }
    return {r};
}
std::vector<ServiceRow> acarsRows(const AcarsTelemetry& t) {
    std::vector<ServiceRow> v;
    for (const AcarsChannelInfo& c : t.channels) {
        if (!c.messages) continue;
        ServiceRow r; r.hz = c.freqHz; r.widthHz = 10e3; r.levelDb = c.levelDb; r.snrDb = c.snrDb; r.heard = r.locked = t.nowSec - c.lastHeardSec < kServiceHeardSec; r.items = c.messages;
        r.identity = "ACARS";
        for (const AcarsMessage& m : t.messages) if (std::fabs(m.freqHz - c.freqHz) < 1000) { r.info = joined(joined(m.reg, m.flightId), !m.decoded.empty() ? m.decoded : !m.text.empty() ? m.text : m.labelText); break; }
        v.push_back(r);
    }
    return v;
}
std::vector<ServiceRow> vdl2Rows(const Vdl2Telemetry& t) {
    std::vector<ServiceRow> v;
    for (const Vdl2ChannelInfo& c : t.channels) {
        if (!c.inBand || !c.good) continue;
        ServiceRow r; r.hz = c.freqHz; r.widthHz = 25e3; r.levelDb = c.levelDb; r.snrDb = c.snrDb; r.heard = r.locked = t.nowSec - c.lastHeardSec < kServiceHeardSec; r.items = c.frames;
        r.identity = "VDL mode 2";
        for (const Vdl2Message& m : t.messages) if (std::fabs(m.freqHz - c.freqHz) < 1000) { r.info = joined(joined(m.reg, m.flight), m.summary.empty() ? m.frameName : m.summary); break; }
        v.push_back(r);
    }
    return v;
}
std::vector<ServiceRow> sondeRows(const SondeTelemetry& t) {
    std::vector<ServiceRow> v;
    for (const SondeInfo& s : t.sondes) {
        if (!s.framesOk || (!s.active && s.lastHeardS > 300)) continue;
        ServiceRow r; r.hz = s.freqHz > 0 ? s.freqHz : t.centerHz + s.offsetHz; r.widthHz = 12e3; r.snrDb = s.snrDb; r.heard = r.locked = s.active; r.items = s.framesOk;
        // the carrier drifts; sondes are sent on a 10 kHz grid: on it the row keeps its id
        r.hz = std::round(r.hz / 1e4) * 1e4;
        r.identity = (s.subtype.empty() ? s.type : s.subtype) + (s.serial.empty() ? "" : " " + s.serial);
        if (s.hasPos) { char b[96]; snprintf(b, sizeof b, "%.0f m, %+.1f m/s, %.4f %.4f", s.altM, s.hasVel ? s.vSpeed : 0.0, s.lat, s.lon); r.info = b; }
        v.push_back(r);
    }
    return v;
}

struct Job {
    int id = 0;
    bool tv = false;
    std::vector<cf32> iq;
    double rate = 0, rfHz = 0;
    double cutHz = 0;   // TV: low-pass the slot before looking (an adjacent channel leaks into the edge of the slot's filter)
};
struct JobResult {
    int id = 0;
    bool tv = false;
    autodet::VoiceSignal voice;
    autodet::TvResult tvr;
};

} // namespace

struct WideSession::Impl {
    // ---- the analysis thread's own state (configure / feed / reset)
    WsConfig cfg;
    double center = 0, clock = 0, nextTick = 0;
    CarrierFinder finder;
    WideModes wm;
    VfoBank vfo;
    SpanScanner scan;
    std::unique_ptr<MultiTv> mtv[2];   // [0] DVB-T2, [1] DVB-T
    bool wmConfigured[200] = {};
    bool vfoReady = false;
    bool tvPossible = false;
    std::set<int> modesFollowed;
    std::map<int, std::vector<double>> followNow;
    std::vector<VfoConfig> vfoNow;
    std::vector<int> allowedNow[2];
    bool allowedSet[2] = {false, false};

    struct N {
        WsEntry e;
        int fid = 0;
        Channelizer idCh;
        bool idOk = false;
        std::vector<cf32> idBuf;
        int attempts = 0;
        double nextTry = 0;
        bool pending = false;
        double vfoOff = 1e18;
        bool hidden = false;   // a second finder carrier of the same wide signal (a 25 kHz TETRA carrier shows as two): kept so the finder does not find it again, not listed
    };
    std::vector<std::unique_ptr<N>> nar;
    struct T {
        int index = 0;
        WsEntry e;
        ChannelFilter cf;
        bool cfOk = false;
        std::vector<cf32> buf;
        int attempts = 0;
        double nextTry = 0;
        bool pending = false;
        double lastSeen = 0;
        bool occ = false;
    };
    std::vector<std::unique_ptr<T>> tvs;
    double tvWidthMhz = 0, tvGrid = 0;
    std::vector<ChannelSlotPos> tvSlots;
    double tvEmptySince = -1;

    // span decoders (TETRA, Inmarsat): fed the whole capture while an entry of that kind runs
    TetraReceiver tetra;
    InmsatReceiver inm;
    bool spanConf[2] = {false, false}, spanOk[2] = {true, true}, spanFeed[2] = {false, false};
    double winSpan[2] = {0, 0}, spanLoad[2] = {0, 0};
    uint64_t tetraSeq = 0, inmSeq = 0;
    std::string spanInfo[2];
    bool spanLocked[2] = {false, false};
    uint64_t spanItems[2] = {0, 0};

    // broadcast radio: one finder per band, fed the whole capture; a station that is off or paused is only watched, not decoded
    struct Radio { WsEntry e; double seen = 0; bool idle = false; };   // idle: a service that heard nothing yet
    std::map<int, Radio> radio;
    std::unique_ptr<FmCensus> fmc;
    std::unique_ptr<DabCensus> dabc;
    std::unique_ptr<AmCensus> amc;
    std::vector<double> radioSkip[2];   // MHz, as last given to the finder
    double winRadio[kRadioKinds] = {}, radioLoad[kRadioKinds] = {}, radioClock = 0, nextService = 0;
    std::vector<std::unique_ptr<Service>> services;   // AIS, ADS-B, ACARS, VDL2, radiosondes: those whose band is in the capture

    // signals marked by the user
    struct Add { int id; double off, bw; WsKind kind; };
    std::vector<Add> adds;
    std::vector<int> removes;
    int nextManual = 500000;

    std::set<int> dropped;
    double lastChange = -100;
    uint64_t dropEvents = 0;
    std::atomic<int> listen{0};
    std::atomic<int> hunterFocusMode{-1}, hunterFocusEntry{0};
    int hunterAppliedMode = -1, hunterAppliedCarrier = -1;

    // load measurement: a window of data time
    double winWork = 0, winData = 0, loadAnalysis = 0;
    double winBank[200] = {};
    double bankLoad[200] = {};
    double winVfo = 0, vfoLoad = 0;
    double tvLoad = 0;
    double loadMeasured = 0;
    uint64_t rowSeq[200] = {};
    std::map<int, std::vector<WideCarrier>> bankRows;
    std::set<int> tvNames;

    // ---- shared with other threads
    mutable std::mutex ctlMu;
    struct Ctl { bool enabled = true, pinned = false; int priority = 0; WsKind forced = WsKind::Unknown; };
    std::map<int, Ctl> ctl;
    double budget = 0.8, loadOverride = -1;
    std::vector<WsKnown> known;
    std::atomic<bool> onlyManual{false};
    bool useDb = true;
    mutable std::mutex snapMu;
    std::vector<WsEntry> snap;
    WsStatus snapSt;
    uint64_t snapshotSerial = 0;
    // places(): made once a second, per source (a bank's mode, 1000 + the kind of a service, TETRA and the airports), with the time it reported
    struct Placed { std::vector<MapMarker> v; double at = 0; };
    std::map<int, Placed> placesNow;   // analysis thread
    void placed(int source, std::vector<MapMarker> v) { placesNow[source] = {std::move(v), clock}; }
    double nextPlaces = 0;
    std::vector<MapMarker> placeSnap;                   // snapMu
    struct Airchan { int khz; std::string name; MapMarker at; };
    std::shared_ptr<const std::vector<Airchan>> airchans, airNow;   // the airports around the receiver, nearest first (ctlMu; the analysis thread's)
    double locLat = 0, locLon = 0;
    bool locKnown = false;
    const Airchan* airportOn(double absHz) const {
        if (airNow) for (const Airchan& c : *airNow) if (std::fabs(c.khz * 1e3 - absHz) < 3500) return &c;
        return nullptr;
    }
    void airportNames() {   // the voice channels of the air band: whose frequency it is
        { std::lock_guard<std::mutex> lk(ctlMu); airNow = airchans; }
        std::vector<MapMarker> v;
        for (auto& n : nar) {
            if (n->e.kind != WsKind::Am || !airBand(n->e.absHz)) continue;
            const Airchan* c = airportOn(n->e.absHz);
            if (!c) continue;
            n->e.identity = c->name;
            if (n->e.active) v.push_back(c->at);
        }
        placed(1000 + (int)WsKind::Am, std::move(v));
    }
    std::atomic<int> identStarted{0};

    // ---- the identifier's thread
    std::mutex jobMu;
    std::condition_variable jobCv, idleCv;
    std::vector<Job> jobs;
    std::vector<JobResult> results;
    bool busy = false, quit = false;
    std::thread worker;

    Impl() {
        worker = std::thread([this] { run(); });
        WideTuning t;
        t.cpuBudget = 0;   // the session has one guard for everything
        t.maxCarriers = 128;   // and one limit: with the 8 of a mode on its own, the ninth DMR channel never started
        wm.setTuning(t);
    }
    ~Impl() {
        { std::lock_guard<std::mutex> lk(jobMu); quit = true; }
        jobCv.notify_all();
        if (worker.joinable()) worker.join();
    }

    void run() {
        for (;;) {
            Job j;
            {
                std::unique_lock<std::mutex> lk(jobMu);
                jobCv.wait(lk, [&] { return quit || !jobs.empty(); });
                if (quit) return;
                j = std::move(jobs.front()); jobs.erase(jobs.begin());
                busy = true;
            }
            JobResult r; r.id = j.id; r.tv = j.tv;
            if (j.tv && j.cutHz > 0) sharpen(j.iq, j.rate, j.cutHz);
            if (j.tv) { autodet::TvOptions o; o.rfHz = j.rfHz; r.tvr = autodet::detectTv(j.iq.data(), j.iq.size(), j.rate, o); }
            else r.voice = autodet::classifyVoice(j.iq.data(), j.iq.size(), j.rate);
            {
                std::lock_guard<std::mutex> lk(jobMu);
                results.push_back(std::move(r));
                busy = false;
            }
            idleCv.notify_all();
        }
    }
    void post(Job&& j) {
        { std::lock_guard<std::mutex> lk(jobMu); jobs.push_back(std::move(j)); }
        jobCv.notify_one();
        identStarted++;
    }
    bool jobsIdle() {
        std::lock_guard<std::mutex> lk(jobMu);
        return jobs.empty() && !busy;
    }

    Ctl ctlOf(int id) const { std::lock_guard<std::mutex> lk(ctlMu); auto it = ctl.find(id); return it == ctl.end() ? Ctl() : it->second; }

    // ------------------------------------------------------------------------------------------------ setup
    void configure(const WsConfig& c) {
        cfg = c; center = c.centerHz;
        { std::lock_guard<std::mutex> lk(ctlMu); budget = c.cpuBudget; }
        clearState();
        if (c.spanRate <= 0) return;
        CarrierCfg fc;
        fc.stepHz = 12500; fc.maxCarriers = std::max(1, c.maxNarrow); fc.rejectTones = !(c.airband && c.centerHz > 0 && c.centerHz + c.spanRate / 2 >= 118e6 && c.centerHz - c.spanRate / 2 <= 137e6);   // an air-band carrier with nobody talking is a line, and it is the squelch break fc.holdSec = 20; fc.debounceSec = 0.3;
        finder.configure(c.spanRate, fc);
        vfo.configure(c.spanRate);
        vfo.setSink([this](const float* s, size_t n) { std::lock_guard<std::mutex> lk(sinkMu); if (sink) sink(s, n); });
        wm.setCenterHz(center);
        tvPossible = c.tv && c.spanRate >= 9e6;
        scan.configure(c.spanRate);
        scan.reset();
        if (c.centerHz <= 0) return;
        const double lo = c.centerHz - c.spanRate / 2, hi = c.centerHz + c.spanRate / 2;
        if (c.services) {
            const auto add = [&](auto s) {
                s->rx.configure(c.spanRate);
                if constexpr (requires { s->rx.setCenterHz(0.0); }) s->rx.setCenterHz(c.centerHz);
                if constexpr (requires { s->rx.setCenterMhz(0.0); }) s->rx.setCenterMhz(c.centerHz / 1e6);
                if (s->rx.ready()) services.push_back(std::move(s));
            };
            const auto sees = [&](double a, double b) { return hi > a && lo < b; };   // some of the band
            if ((lo < 161.965e6 && hi > 162.035e6) || (lo < 156.765e6 && hi > 156.835e6)) add(std::make_unique<ServiceOf<AisReceiver, AisTelemetry>>(WsKind::Ais, 162e6, aisRows));
            if (lo < 1089.1e6 && hi > 1090.9e6) add(std::make_unique<ServiceOf<AdsbReceiver, AdsbTelemetry>>(WsKind::Adsb, 1090e6, adsbRows));
            if (sees(129.1e6, 131.95e6)) add(std::make_unique<ServiceOf<AcarsReceiver, AcarsTelemetry>>(WsKind::Acars, 131.525e6, acarsRows));
            if (sees(136.65e6, 136.98e6)) add(std::make_unique<ServiceOf<Vdl2Receiver, Vdl2Telemetry>>(WsKind::Vdl2, 136.975e6, vdl2Rows));
            if (sees(400.1e6, 406e6)) add(std::make_unique<ServiceOf<SondeReceiver, SondeTelemetry>>(WsKind::Sonde, 403e6, sondeRows));
        }
        if (!c.broadcast) return;
        if (c.spanRate >= 1e6 && hi > kFmLo && lo < kFmHi) { fmc.reset(new FmCensus()); if (!fmc->configure(c.spanRate, c.centerHz)) fmc.reset(); }
        if (c.spanRate >= 3e6 && hi > 174e6 && lo < 240e6) { dabc.reset(new DabCensus()); if (!dabc->configure(c.spanRate, c.centerHz)) dabc.reset(); }
        if (c.spanRate >= 500e3 && lo < 26.1e6) { amc.reset(new AmCensus()); if (!amc->configure(c.spanRate, c.centerHz)) amc.reset(); }
    }
    std::mutex sinkMu;
    VfoBank::Sink sink;

    void clearState() {
        nar.clear(); tvs.clear(); spanConf[0] = spanConf[1] = false; spanOk[0] = spanOk[1] = true; spanFeed[0] = spanFeed[1] = false; spanLoad[0] = spanLoad[1] = winSpan[0] = winSpan[1] = 0; tetraSeq = inmSeq = 0; spanInfo[0].clear(); spanInfo[1].clear(); spanLocked[0] = spanLocked[1] = false; spanItems[0] = spanItems[1] = 0; tetra.reset(); inm.reset();
        radio.clear(); fmc.reset(); dabc.reset(); amc.reset(); services.clear(); radioClock = nextService = 0;
        for (auto& s : radioSkip) s.clear();
        for (int i = 0; i < kRadioKinds; i++) winRadio[i] = radioLoad[i] = 0;
        { std::lock_guard<std::mutex> lk(ctlMu); adds.clear(); removes.clear(); }
 tvSlots.clear(); tvWidthMhz = 0; tvGrid = 0; tvEmptySince = -1;
        dropped.clear(); followNow.clear(); vfoNow.clear();
        for (int i = 0; i < 2; i++) { mtv[i].reset(); allowedNow[i].clear(); allowedSet[i] = false; }
        for (auto& m : followNow) (void)m;
        for (int m : modesFollowed) wm.setFollowOnlyFor(m, true, {});
        modesFollowed.clear();
        vfo.setChannels({});
        listen = 0; vfo.setAudioSolo(0);   // the ids start again
        clock = 0; nextTick = kTickSec; winWork = winData = winVfo = 0; loadAnalysis = vfoLoad = tvLoad = loadMeasured = 0;
        for (int i = 0; i < 200; i++) { winBank[i] = bankLoad[i] = 0; rowSeq[i] = 0; wmConfigured[i] = false; }
        bankRows.clear(); lastChange = -100;
        placesNow.clear(); nextPlaces = 0;
        std::lock_guard<std::mutex> lk(snapMu); snap.clear(); snapSt = WsStatus(); placeSnap.clear();
    }

    // ------------------------------------------------------------------------------------------------ identification
    WsKind knownKind(double absHz, std::string& why) const {
        std::vector<WsKnown> k;
        bool db;
        { std::lock_guard<std::mutex> lk(ctlMu); k = known; db = useDb; }
        double best = kKnownTolHz + 1; WsKind bk = WsKind::Unknown;
        for (const WsKnown& w : k) { const double d = std::fabs(w.absHz - absHz); if (d < best) { best = d; bk = w.kind; why = "known channel"; } }
        if (bk != WsKind::Unknown) return bk;
        if (db && center > 0) {
            const auto& v = dbChannels();
            auto it = std::lower_bound(v.begin(), v.end(), absHz - kKnownTolHz, [](const DbCh& a, double h) { return a.hz < h; });
            for (; it != v.end() && it->hz <= absHz + kKnownTolHz; ++it) {
                const double d = std::fabs(it->hz - absHz);
                if (d < best) { best = d; bk = it->kind; why = "known channel: " + it->mode; }
            }
        }
        return bk;
    }
    static bool airBand(double absHz) { return absHz >= 118e6 && absHz <= 137e6; }

    void applyVoice(N& n, const autodet::VoiceSignal& v) {
        const double abs = center + n.e.offsetHz;
        WsKind k = kindOfVoice(v.sys);
        const bool sure = v.verdict >= autodet::VerdictLikely;
        if (k != WsKind::Unknown && sure) { n.e.kind = k; n.e.identity = std::string(autodet::voiceSysName(v.sys)) + " (" + autodet::verdictName(v.verdict) + ")"; return; }
        if (v.sys == autodet::VoiceTetra && sure) { n.e.kind = WsKind::Tetra; n.e.identity = std::string("TETRA (") + autodet::verdictName(v.verdict) + ")"; return; }
        std::string why;
        const WsKind kn = knownKind(abs, why);
        if (kn != WsKind::Unknown) { n.e.kind = kn; n.e.identity = why; return; }
        if (center > 0 && abs >= 1525e6 && abs <= 1559e6) { n.e.kind = WsKind::Inmarsat; n.e.identity = "Inmarsat downlink band (L band)"; return; }
        if (v.sys == autodet::VoiceAnalogFm) {
            n.e.kind = cfg.airband && center > 0 && airBand(abs) ? WsKind::Am : WsKind::Nfm;
            n.e.identity = n.e.kind == WsKind::Am ? "analogue voice, air band (AM)" : "analogue FM";
            return;
        }
        if (k != WsKind::Unknown) { n.e.kind = k; n.e.identity = std::string(autodet::voiceSysName(v.sys)) + " (" + autodet::verdictName(v.verdict) + ")"; return; }
        if (cfg.airband && center > 0 && airBand(abs)) { n.e.kind = WsKind::Am; n.e.identity = "air band (AM)"; return; }
        if (++n.attempts >= cfg.identAttempts) { n.e.state = WsState::Unidentified; n.e.why = "could not be identified; give it a kind by hand"; DIAG_DEBUG(914591, "A carrier at the offset %.0f Hz in the wide capture could not be identified as a voice or data mode, so it is left unidentified.", n.e.offsetHz); }
        else n.nextTry = clock + 2.0;
    }
    void applyTv(T& t, const autodet::TvResult& r) {
        if (r.std == autodet::TvDvbt2) { t.e.kind = WsKind::DvbT2; t.e.identity = r.headline; }
        else if (r.std == autodet::TvDvbt) { t.e.kind = WsKind::DvbT; t.e.identity = r.headline; }
        else if (r.signal && r.std != autodet::TvUnknown) {
            t.e.kind = WsKind::NoDecoder; t.e.identity = r.headline;
            t.e.why = std::string(autodet::tvStdName(r.std)) + " is identified; the multi-channel TV decodes DVB-T and DVB-T2 only";
        } else if (++t.attempts >= cfg.identAttempts) { DIAG_DEBUG(430819, "A TV channel at the offset %.0f Hz in the wide capture could not be identified as DVB-T or DVB-T2, so it is left unidentified.", t.e.offsetHz); t.e.state = WsState::Unidentified; t.e.identity = r.headline; t.e.why = "the TV standard could not be identified" + (r.headline.empty() ? std::string() : ": " + r.headline); }
        else t.nextTry = clock + 1.0;
    }
    void takeResults() {
        std::vector<JobResult> rs;
        { std::lock_guard<std::mutex> lk(jobMu); rs.swap(results); }
        for (JobResult& r : rs) {
            if (r.tv) { for (auto& t : tvs) if (t->e.id == r.id) { t->pending = false; t->buf.clear(); applyTv(*t, r.tvr); } }
            else for (auto& n : nar) if (n->e.id == r.id) { n->pending = false; n->idBuf.clear(); applyVoice(*n, r.voice); }
        }
    }

    // ------------------------------------------------------------------------------------------------ the entries
    double rankOf(const WsEntry& e) const {
        double b = 30;
        if (wsIsTv(e.kind)) b = 60; else if (spanKind(e.kind)) b = 45; else if (bankKind(e.kind) && e.kind != WsKind::Pager && e.kind != WsKind::Packet) b = 50; else if (e.kind == WsKind::Pager || e.kind == WsKind::Packet) b = 40;
        b += (e.locked ? 20 : 0) + (e.active ? 10 : 0) + std::max(0.0, std::min(30.0, e.snrDb)) / 3.0 + 10.0 * e.priority;
        if (e.pinned || e.id == listen) b += 1000;
        return b;
    }
    void applyCtl(WsEntry& e, bool& forced, WsKind& fk) {
        const Ctl c = ctlOf(e.id);
        e.enabled = c.enabled; e.pinned = c.pinned; e.priority = c.priority;
        forced = c.forced != WsKind::Unknown; fk = c.forced;
    }
    // the state an entry should have given its kind, switches and the CPU guard
    void settleState(WsEntry& e) {
        if (onlyManual && e.id < kFirstManualId) { e.state = WsState::Off; e.why = "not one of the signals you placed"; return; }
        if (e.state == WsState::Unidentified && e.kind == WsKind::Unknown) return;
        if (e.kind == WsKind::Unknown) { e.state = WsState::Identifying; return; }
        if (e.kind == WsKind::NoDecoder) { e.state = WsState::NoDecoder; return; }
        if (spanKind(e.kind) && !spanOk[spanIdx(e.kind)]) { e.state = WsState::NoDecoder; e.why = "the capture rate is too low for this decoder"; return; }
        if (!e.enabled) { e.state = WsState::Off; e.why = "switched off"; return; }
        if (dropped.count(e.id)) { e.state = WsState::Dropped; e.why = "dropped: the CPU budget was exceeded and this had the lowest rank"; return; }
        e.state = WsState::Running; e.why.clear();
    }

    // the entry listened to is gone: the other sounds come back
    void unlisten(int id) { if (id && listen == id) { listen = 0; vfo.setAudioSolo(0); } }

    void syncNarrow(const std::vector<std::pair<double, double>>& zones) {
        for (int id : finder.takeRemoved()) {
            for (size_t i = 0; i < nar.size(); i++) if (nar[i]->fid == id) { unlisten(nar[i]->e.id); dropped.erase(nar[i]->e.id); nar.erase(nar.begin() + (long)i); break; }
        }
        for (const Carrier& c : finder.carriers()) {
            bool inZone = false;
            for (const auto& z : zones) if (c.hz >= z.first && c.hz <= z.second) inZone = true;
            N* n = nullptr;
            for (auto& q : nar) if (q->fid == c.id) n = q.get();
            if (inZone) { if (n) { for (size_t i = 0; i < nar.size(); i++) if (nar[i].get() == n) { unlisten(n->e.id); dropped.erase(n->e.id); nar.erase(nar.begin() + (long)i); break; } } continue; }
            if (!n) {
                nar.emplace_back(new N());
                n = nar.back().get();
                n->fid = c.id; n->e.id = c.id; n->nextTry = clock;
            }
            n->e.offsetHz = c.hz; n->e.absHz = center + c.hz; n->e.bandwidthHz = c.widthHz; n->e.levelDb = c.levelDb; n->e.snrDb = c.snrDb; n->e.active = c.active;
            if (n->idOk) n->idCh.setShift(c.hz);
        }
    }

    void mergeSpanDups() {
        for (auto& n : nar) n->hidden = false;
        for (auto& a : nar) {
            if (a->e.kind != WsKind::Tetra || a->hidden) continue;
            for (auto& b : nar) {
                if (b.get() == a.get() || b->hidden || b->e.kind != WsKind::Tetra) continue;
                if (std::fabs(a->e.offsetHz - b->e.offsetHz) > 30000) continue;
                N* lose = (a->e.levelDb >= b->e.levelDb) ? b.get() : a.get();
                lose->hidden = true;
                if (lose == a.get()) break;
            }
        }
    }
    void syncKinds() {
        mergeSpanDups();
        for (auto& n : nar) {
            bool forced; WsKind fk;
            applyCtl(n->e, forced, fk);
            if (forced) { n->e.kind = fk; n->e.identity = std::string("set by hand: ") + wsKindName(fk); n->e.state = WsState::Identifying; }
            else if (n->e.identity.rfind("set by hand", 0) == 0) { n->e.kind = WsKind::Unknown; n->e.identity.clear(); n->attempts = 0; n->nextTry = clock; }
            if (n->e.state == WsState::Unidentified && !forced && n->e.kind == WsKind::Unknown) {}
            else settleState(n->e);
            n->e.rank = rankOf(n->e);
        }
        for (auto& t : tvs) {
            bool forced; WsKind fk;
            applyCtl(t->e, forced, fk);
            settleState(t->e);
            t->e.rank = rankOf(t->e);
        }
        for (auto& [id, r] : radio) {
            bool forced; WsKind fk;
            applyCtl(r.e, forced, fk);
            if (onlyManual) { r.e.state = WsState::Off; r.e.why = "not one of the signals you placed"; }
            else settleState(r.e);
            r.e.rank = rankOf(r.e);
        }
    }

    // ------------------------------------------------------------------------------------------------ broadcast radio
    Radio& radioAt(WsKind k, double mhz, double widthHz) {
        const int id = kRadioIdBase + radioIdx(k) * kRadioIdStep + (int)std::lround(mhz * 1e3);
        Radio& r = radio[id];
        r.e.id = id; r.e.kind = k; r.e.absHz = mhz * 1e6; r.e.offsetHz = r.e.absHz - center; r.e.bandwidthHz = widthHz; r.seen = clock;
        return r;
    }
    void radioTick() {
        if (fmc) for (const FmCensusRow& w : fmc->rows()) {
            if (!w.active || w.mhz * 1e6 < kFmLo || w.mhz * 1e6 > kFmHi) continue;
            WsEntry& e = radioAt(WsKind::FmRadio, w.mhz, 200e3).e;
            e.levelDb = w.levelDb; e.snrDb = w.aboveDb; e.active = true; e.locked = w.rds;
            const std::string name = trimmed(w.ps);
            char pi[16]; snprintf(pi, sizeof pi, "PI %04X", (unsigned)w.pi);
            e.identity = !name.empty() ? name : w.pi ? pi : "";
            e.info = trimmed(w.rt);
            if (e.info.empty()) e.info = trimmed(w.pty);
        }
        if (dabc) for (const DabCensusRow& w : dabc->rows()) {
            if (!w.locked) continue;
            WsEntry& e = radioAt(WsKind::DabRadio, w.mhz, 1.536e6).e;
            e.levelDb = w.levelDb; e.snrDb = w.snrDb; e.active = w.aboveDb >= 6; e.locked = true;
            e.identity = w.channel + (trimmed(w.ensemble).empty() ? "" : " " + trimmed(w.ensemble));
            e.info.clear();
            for (const auto& s : w.services) if (!trimmed(s.label).empty()) e.info += (e.info.empty() ? "" : ", ") + trimmed(s.label);
            e.items = (uint64_t)w.services.size();
        }
        if (amc) for (const AmCensusRow& w : amc->rows()) {
            if (radioClock - w.lastSec > 3 || !amBroadcast(w.khz) || (w.kind != AmKind::Am && w.kind != AmKind::Carrier)) continue;
            // a bare carrier is a pause of a station already listed, never a new one
            if (w.kind == AmKind::Carrier && !radio.count(kRadioIdBase + 2 * kRadioIdStep + (int)std::lround(w.khz))) continue;
            WsEntry& e = radioAt(WsKind::AmRadio, w.khz / 1e3, 9e3).e;
            e.levelDb = w.carrierDb; e.snrDb = w.snrDb; e.active = true; e.locked = w.kind == AmKind::Am;
        }
        if (clock >= nextService) {   // once a second: a report carries every ship and aircraft
            nextService = clock + 1;
            for (auto& s : services) {
                const std::vector<ServiceRow> rows = s->rows();
                if (std::vector<MapMarker> at; s->places(at)) placed(1000 + (int)s->kind, std::move(at));
                const int idle = kRadioIdBase + radioIdx(s->kind) * kRadioIdStep;
                if (rows.empty()) {
                    Radio& r = radio[idle];
                    r.e.id = idle; r.e.kind = s->kind; r.e.absHz = s->idleHz; r.e.offsetHz = s->idleHz - center; r.e.info = "nothing heard yet"; r.seen = clock; r.idle = true;
                } else if (radio.erase(idle)) dropped.erase(idle);
                for (const ServiceRow& w : rows) {
                    if (std::fabs(w.hz - center) > cfg.spanRate / 2) continue;
                    WsEntry& e = radioAt(s->kind, w.hz / 1e6, w.widthHz).e;
                    e.levelDb = w.levelDb; e.snrDb = w.snrDb; e.active = w.heard; e.locked = w.locked; e.items = w.items; e.identity = w.identity; e.info = w.info;
                }
            }
        }
        for (auto it = radio.begin(); it != radio.end();) {
            if (clock - it->second.seen > 2.5) it->second.e.active = false;
            if (clock - it->second.seen > 12.0) { unlisten(it->first); dropped.erase(it->first); it = radio.erase(it); } else ++it;
        }
    }
    void radioPlace() {
        int running[kRadioKinds] = {}, listed[kRadioKinds] = {};
        std::vector<double> skip[2];
        for (const auto& [id, r] : radio) {
            const int b = radioIdx(r.e.kind);
            listed[b]++;
            if (r.e.state == WsState::Running) running[b]++; else if (b < 2) skip[b].push_back(r.e.absHz / 1e6);
        }
        if (dabc) for (const auto& t : tvs) if (wsIsTv(t->e.kind))   // a DVB-T channel covers four DAB ones: looking for DAB in it is work for nothing
            for (const DabChannelPlan& p : dabBandIII()) if (std::fabs(p.mhz * 1e6 - t->e.absHz) < t->e.bandwidthHz / 2) skip[1].push_back(p.mhz);
        for (auto& s : services) { const int b = radioIdx(s->kind); s->on = running[b] > 0 || !listed[b]; }   // all of its channels off: it rests
        if (fmc && skip[0] != radioSkip[0]) { fmc->setSkipped(skip[0]); radioSkip[0] = skip[0]; }
        if (dabc && skip[1] != radioSkip[1]) { dabc->setSkipped(skip[1]); radioSkip[1] = skip[1]; }
        for (auto& [id, r] : radio) {
            const int b = radioIdx(r.e.kind);
            r.e.cost = r.e.state == WsState::Running && running[b] ? radioLoad[b] / running[b] : 0;
        }
    }
    void radioFeed(const cf32* x, size_t n) {
        radioClock += (double)n / cfg.spanRate;
        const auto timed = [&](int b, auto& c) { if (!c) return; const double b0 = steadyNowSec(); c->feed(x, n); winRadio[b] += steadyNowSec() - b0; };
        timed(0, fmc); timed(1, dabc); timed(2, amc);
        for (auto& s : services) if (s->on) timed(radioIdx(s->kind), s);
    }
    // a DAB ensemble lifts the TV slot it lies in: that is not a TV channel
    bool isDabSlot(const WsEntry& t) const {
        if (t.kind == WsKind::DvbT || t.kind == WsKind::DvbT2) return false;
        for (const auto& [id, r] : radio) if (r.e.kind == WsKind::DabRadio && std::fabs(r.e.offsetHz - t.offsetHz) < t.bandwidthHz / 2) return true;
        return false;
    }

    // ------------------------------------------------------------------------------------------------ the TV side
    std::vector<std::pair<double, double>> zones() const {
        std::vector<std::pair<double, double>> z;
        for (auto& t : tvs) if (t->occ) z.push_back({t->e.offsetHz - tvWidthMhz * 0.5e6 - kTvZoneMarginHz, t->e.offsetHz + tvWidthMhz * 0.5e6 + kTvZoneMarginHz});   // the margin: a channel off the slot grid (a real one often is) sticks out of its slot
        if (fmc) z.push_back({kFmFull - center, kFmHi - center});   // the lines inside an FM station are not carriers of their own
        for (const auto& [id, r] : radio) if (!r.idle) z.push_back({r.e.offsetHz - r.e.bandwidthHz * 0.6, r.e.offsetHz + r.e.bandwidthHz * 0.6});
        return z;
    }
    void tvScanTick() {
        if (!tvPossible || scan.frames() < 12) return;
        if (tvSlots.empty()) {
            double best = 0, bw = 0, bg = 0;
            for (double w : cfg.tvWidthsMhz) for (double off : {0.0, 0.5 * w * 1e6}) {
                const auto sl = spanSlots(cfg.spanRate, w * 1e6, off);
                if (sl.empty()) continue;
                const auto m = scan.measure(sl, w * 1e6, 6.0);
                double score = 0;
                for (const auto& p : m) if (p.occupied) score += 1000.0 + std::min(p.aboveDb, 60.0);
                if (score > best) { best = score; bw = w; bg = off; }
            }
            if (best <= 0) return;
            tvWidthMhz = bw; tvGrid = bg; tvSlots = spanSlots(cfg.spanRate, bw * 1e6, bg);
        }
        const auto m = scan.measure(tvSlots, tvWidthMhz * 1e6, 6.0);
        bool any = false;
        for (const auto& p : m) {
            T* t = nullptr;
            for (auto& q : tvs) if (q->index == p.pos.index) t = q.get();
            if (p.occupied) {
                any = true;
                if (!t) {
                    tvs.emplace_back(new T());
                    t = tvs.back().get();
                    t->index = p.pos.index; t->e.id = kTvIdBase + 1000 + p.pos.index; t->nextTry = clock;
                }
                t->lastSeen = clock; t->occ = true;
            } else if (t) t->occ = clock - t->lastSeen < 12.0;
            if (t) { t->e.offsetHz = p.pos.offsetHz; t->e.absHz = center + p.pos.offsetHz; t->e.bandwidthHz = tvWidthMhz * 1e6; t->e.levelDb = p.levelDb; t->e.snrDb = p.aboveDb; t->e.active = p.occupied; }
        }
        for (size_t i = 0; i < tvs.size();) {
            if (!tvs[i]->occ) { dropped.erase(tvs[i]->e.id); tvs.erase(tvs.begin() + (long)i); } else i++;
        }
        if (any) tvEmptySince = -1;
        else {
            if (tvEmptySince < 0) tvEmptySince = clock;
            if (clock - tvEmptySince > 30) { tvSlots.clear(); tvWidthMhz = 0; for (int i = 0; i < 2; i++) { mtv[i].reset(); allowedSet[i] = false; allowedNow[i].clear(); } }
        }
    }
    void tvPlace() {
        for (int g = 0; g < 2; g++) {
            const WsKind want = g == 0 ? WsKind::DvbT2 : WsKind::DvbT;
            std::vector<int> allow;
            bool have = false;
            for (auto& t : tvs) if (t->e.kind == want) { have = true; if (t->e.state == WsState::Running) allow.push_back(t->index); }
            if (!have) continue;
            if (!mtv[g]) {
                mtv[g].reset(new MultiTv());
                MultiTvOptions o; o.dvbt = g == 1; o.spanRate = cfg.spanRate; o.widthMhz = tvWidthMhz; o.gridOffsetHz = tvGrid; o.autoGrid = false;
                o.maxChannels = 32; o.blocking = cfg.blockingTv;
                if (!mtv[g]->configure(o)) { mtv[g].reset(); continue; }
                mtv[g]->setAllowedSlots({});
                allowedSet[g] = true; allowedNow[g].clear();
            }
            std::sort(allow.begin(), allow.end());
            if (!allowedSet[g] || allow != allowedNow[g]) { mtv[g]->setAllowedSlots(allow); allowedNow[g] = allow; allowedSet[g] = true; if (allow.empty()) mtv[g]->reset(); }   // nothing allowed: no feed reaches it, so it is stopped here
        }
    }
    void tvRows() {
        tvLoad = 0;
        for (int g = 0; g < 2; g++) {
            if (!mtv[g]) continue;
            const WsKind want = g == 0 ? WsKind::DvbT2 : WsKind::DvbT;
            std::vector<TvChannelRow> rows = mtv[g]->channels();
            RxTelemetry dump; mtv[g]->poll(dump);
            for (auto& t : tvs) {
                if (t->e.kind != want) continue;
                for (const TvChannelRow& r : rows) if (r.slot == t->index) {
                    t->e.locked = r.locked; t->e.items = (uint64_t)r.services;
                    t->e.cost = r.cpuPct / 100.0;
                    if (r.running) tvLoad += r.cpuPct / 100.0;
                    char b[96]; snprintf(b, sizeof b, "%d services%s%s", r.services, r.network.empty() ? "" : ", ", r.network.c_str());
                    t->e.info = r.running ? b : "not running";
                }
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ the decoders of the narrow kinds
    void bankPlace() {
        std::map<int, std::vector<double>> want;
        std::vector<VfoConfig> vc;
        for (auto& n : nar) {
            if (n->e.state != WsState::Running) continue;
            const int m = wsKindStdMode(n->e.kind);
            if (m) want[m].push_back(std::round(n->e.absHz * 0.1) * 10.0);
            else if (vfoKind(n->e.kind)) {
                if (std::fabs(n->e.offsetHz - n->vfoOff) > 1500) n->vfoOff = n->e.offsetHz;
                VfoConfig c; c.id = n->e.id; c.offsetHz = n->vfoOff; c.mode = n->e.kind == WsKind::Am ? VfoMode::Am : VfoMode::Nfm;
                c.squelchDb = n->e.levelDb - 8;
                vc.push_back(c);
            }
        }
        // a radio station is decoded for its name only: its sound runs for the one listened to
        const auto lr = radio.find(listen);
        if (lr != radio.end() && lr->second.e.state == WsState::Running && wsCanListen(lr->second.e.kind)) {
            VfoConfig c; c.id = lr->first; c.offsetHz = lr->second.e.offsetHz; c.squelchDb = -200;
            c.mode = lr->second.e.kind == WsKind::FmRadio ? VfoMode::Wfm : VfoMode::Am;
            if (c.mode == VfoMode::Am) c.bandwidthHz = 9000;
            vc.push_back(c);
        }
        for (auto& [m, v] : want) {
            std::sort(v.begin(), v.end());
            if (!wmConfigured[m]) { wm.configure(m, cfg.spanRate, 0); wmConfigured[m] = true; hunterAppliedMode = -999; }
            auto it = followNow.find(m);
            if (it == followNow.end() || it->second != v) { wm.setFollowOnlyFor(m, true, v); followNow[m] = v; }
            modesFollowed.insert(m);
        }
        for (auto it = followNow.begin(); it != followNow.end();) {
            if (!want.count(it->first)) { wm.setFollowOnlyFor(it->first, true, {}); it = followNow.erase(it); }
            else ++it;
        }
        std::sort(vc.begin(), vc.end(), [](const VfoConfig& a, const VfoConfig& b) { return a.id < b.id; });
        bool same = vc.size() == vfoNow.size();
        for (size_t i = 0; same && i < vc.size(); i++) same = vc[i].id == vfoNow[i].id && vc[i].offsetHz == vfoNow[i].offsetHz && vc[i].squelchDb == vfoNow[i].squelchDb && vc[i].mode == vfoNow[i].mode;
        if (!same) { vfo.setChannels(vc); vfoNow = vc; }
    }
    void bankRowsMerge() {
        for (auto& [m, v] : followNow) {
            if (v.empty()) continue;
            RxTelemetry t; uint64_t seq = rowSeq[m];
            if (wm.telemetry(m, t, seq)) {
                rowSeq[m] = seq; bankRows[m] = t.wide;
                if (m == 10) placed(m, markersFromDmr(t.dmr)); else if (m == 25) placed(m, markersFromAprs(t.packet));
            }
        }
        // Resolve the GUI's entry ID to the independent WideBank carrier ID.
        // Selecting by mode alone would allow every decoder bank to play at once.
        int desiredMode = hunterFocusMode.load(std::memory_order_relaxed);
        int desiredEntry = hunterFocusEntry.load(std::memory_order_relaxed);
        if (const int l = listen) {   // Listen: only that entry's digital voice (an analogue one mutes them all)
            desiredEntry = l; desiredMode = 0;
            for (const auto& n : nar) if (n->e.id == l) desiredMode = wsKindStdMode(n->e.kind);
        }
        int selectedMode = 0, selectedCarrier = 0;
        if (desiredMode && desiredEntry) for (const auto& n : nar) {
            if (n->e.id != desiredEntry || wsKindStdMode(n->e.kind) != desiredMode) continue;
            auto bi = bankRows.find(desiredMode);
            if (bi != bankRows.end()) {
                const WideCarrier* nearest = nullptr; double distance = 1e30;
                for (const auto& r : bi->second) {
                    const double d = std::fabs(r.hz - n->e.offsetHz);
                    if (d < distance) { distance = d; nearest = &r; }
                }
                if (nearest && distance < 15000) { selectedMode = desiredMode; selectedCarrier = nearest->id; }
            }
            break;
        }
        if (desiredMode < 0) selectedMode = -1;
        // A change of focused carrier or a newly configured decoder bank needs
        // one atomic audio switch. Avoid toggling decoder audio every 250 ms:
        // repeated mute/unmute would clip otherwise continuous speech.
        if (hunterAppliedMode != selectedMode || hunterAppliedCarrier != selectedCarrier) {
            wm.setAudioFocus(selectedMode, selectedCarrier);
            hunterAppliedMode = selectedMode;
            hunterAppliedCarrier = selectedCarrier;
        }
        const auto vst = vfo.status();
        for (auto& n : nar) {
            const int m = wsKindStdMode(n->e.kind);
            n->e.locked = false;
            if (m && n->e.state == WsState::Running) {
                const auto it = bankRows.find(m);
                if (it != bankRows.end()) {
                    const WideCarrier* best = nullptr; double bd = 1e18;
                    for (const WideCarrier& r : it->second) { const double d = std::fabs(r.hz - n->e.offsetHz); if (d < bd) { bd = d; best = &r; } }
                    if (best && bd < 15000) { n->e.locked = best->state >= 2; n->e.info = best->info.empty() ? (best->state >= 2 ? "locked" : "searching") : best->info; }
                    else n->e.info = "starting";
                }
                const int cnt = (int)followNow[m].size();
                n->e.cost = cnt ? bankLoad[m] / cnt : 0;
            } else if (vfoKind(n->e.kind) && n->e.state == WsState::Running) {
                for (const VfoStatus& s : vst) if (s.id == n->e.id) { n->e.locked = s.open; n->e.info = s.open ? "open" : "squelched"; }
                n->e.cost = vfoNow.empty() ? 0 : vfoLoad / (double)vfoNow.size();
            } else if (n->e.state == WsState::Off || n->e.state == WsState::Dropped) n->e.info.clear();
        }
    }

    // ------------------------------------------------------------------------------------------------ the CPU guard
    double loadNow() const {
        double ov;
        { std::lock_guard<std::mutex> lk(ctlMu); ov = loadOverride; }
        return ov >= 0 ? ov : loadMeasured;
    }
    void guard() {
        double b;
        { std::lock_guard<std::mutex> lk(ctlMu); b = budget; }
        if (b <= 0) { dropped.clear(); return; }
        const double load = loadNow();
        std::vector<WsEntry*> all;
        for (auto& n : nar) if (!n->hidden) all.push_back(&n->e);
        for (auto& t : tvs) all.push_back(&t->e);
        for (auto& [id, r] : radio) if (r.e.kind != WsKind::AmRadio) all.push_back(&r.e);   // pausing an AM station saves nothing: nothing runs for it
        // a pinned or listened-to entry is never left dropped (it can have been dropped before the user chose it)
        for (WsEntry* e : all) if ((e->pinned || e->id == listen) && dropped.count(e->id)) { dropped.erase(e->id); lastChange = clock; }
        if (load > b && clock - lastChange >= 1.5) {
            std::vector<WsEntry*> run;
            for (WsEntry* e : all) if (e->state == WsState::Running && !e->pinned && e->id != listen) run.push_back(e);
            std::sort(run.begin(), run.end(), [](const WsEntry* x, const WsEntry* y) { return x->rank < y->rank; });
            // one at a time, more when a hundred of them are too much: until what was dropped makes up for the excess
            const size_t most = 1 + run.size() / 16;
            double saved = 0;
            for (size_t i = 0; i < run.size() && i < most && (i == 0 || saved < load - b); i++) {
                saved += run[i]->cost;
                dropped.insert(run[i]->id); run[i]->state = WsState::Dropped; lastChange = clock; dropEvents++;
            }
        } else if (load < 0.5 * b && !dropped.empty() && clock - lastChange >= 5.0) {
            WsEntry* best = nullptr;
            for (WsEntry* e : all) if (dropped.count(e->id) && e->enabled && (!best || e->rank > best->rank)) best = e;
            if (best && load + best->cost < 0.8 * b) { dropped.erase(best->id); lastChange = clock; }
            else if (!best) dropped.clear();
        }
    }

    // ------------------------------------------------------------------------------------------------ feeding
    void feedIdent(const cf32* x, size_t n) {
        int identifying = 0;
        for (auto& q : nar) {
            N& a = *q;
            if (onlyManual && a.e.id < kFirstManualId) continue;   // no CPU on identifying what the user did not ask for
            if (a.e.kind != WsKind::Unknown || a.e.state == WsState::Unidentified || a.pending) continue;
            if (!a.e.active || clock < a.nextTry) continue;
            if (identifying >= kMaxIdentifying) break;
            identifying++;
            if (!a.idOk) { a.idOk = a.idCh.configure(cfg.spanRate, kIdRate, a.e.offsetHz, 22000); if (!a.idOk) { DIAG_DEBUG_EVERY(198941, 10.0, "The capture rate %.0f Hz is too low to identify a carrier at the offset %.0f Hz, so it stays unidentified.", cfg.spanRate, a.e.offsetHz); a.e.state = WsState::Unidentified; a.e.why = "the capture rate is too low to identify"; continue; } }
            std::vector<cf32> tmp;
            a.idCh.process(x, n, tmp);
            a.idBuf.insert(a.idBuf.end(), tmp.begin(), tmp.end());
            if (a.idBuf.size() >= (size_t)(cfg.identSec * kIdRate)) {
                Job j; j.id = a.e.id; j.iq = std::move(a.idBuf); a.idBuf.clear(); j.rate = kIdRate; j.rfHz = center + a.e.offsetHz;
                a.pending = true;
                post(std::move(j));
            }
        }
        for (auto& q : tvs) {
            T& t = *q;
            if (onlyManual && t.e.id < kFirstManualId) continue;
            if (t.e.kind != WsKind::Unknown || t.e.state == WsState::Unidentified || t.pending || clock < t.nextTry || !t.occ) continue;
            if (!t.cfOk) { t.cfOk = t.cf.configure(cfg.spanRate, t.e.offsetHz, tvChannelRate(tvWidthMhz, cfg.spanRate)); if (!t.cfOk) continue; }
            std::vector<cf32> tmp;
            t.cf.process(x, n, tmp);
            t.buf.insert(t.buf.end(), tmp.begin(), tmp.end());
            const double r = t.cf.outRate();
            if (t.buf.size() >= (size_t)(autodet::tvCaptureSec() * (t.attempts ? 2.0 : 1.15) * r)) {   // a retry looks twice as long
                Job j; j.id = t.e.id; j.tv = true; j.iq = std::move(t.buf); t.buf.clear(); j.rate = r; j.cutHz = std::max(0.5e6, tvWidthMhz * 0.5e6 - 0.05e6); j.rfHz = center + t.e.offsetHz;
                t.pending = true;
                post(std::move(j));
            }
        }
    }

    void takeAdds() {
        std::vector<Add> a; std::vector<int> r;
        { std::lock_guard<std::mutex> lk(ctlMu); a.swap(adds); r.swap(removes); }
        for (int id : r) for (size_t i = 0; i < nar.size(); i++) if (nar[i]->e.id == id && nar[i]->fid < 0) { dropped.erase(id); nar.erase(nar.begin() + (long)i); break; }
        for (const Add& d : a) {
            nar.emplace_back(new N());
            N* n = nar.back().get();
            n->fid = -1; n->e.id = d.id; n->nextTry = clock;
            n->e.offsetHz = d.off; n->e.absHz = center + d.off; n->e.bandwidthHz = d.bw; n->e.active = true; n->e.info = "marked by hand";
            if (d.kind != WsKind::Unknown) { std::lock_guard<std::mutex> lk(ctlMu); ctl[d.id].forced = d.kind; }
        }
    }

    // the span decoders: configured when the first entry of the kind runs, fed the whole capture while one does
    void spanPlace() {
        int cnt[2] = {0, 0};
        for (auto& n : nar) if (!n->hidden && spanKind(n->e.kind) && n->e.state == WsState::Running) cnt[spanIdx(n->e.kind)]++;
        for (int g = 0; g < 2; g++) {
            if (!spanConf[g] && cnt[g] > 0 && cfg.spanRate > 0) {
                if (g == 0) { tetra.configure(cfg.spanRate); tetra.setCenterHz(center); spanOk[0] = tetra.ready(); }
                else { inm.configure(cfg.spanRate); inm.setCenterFrequency(center); spanOk[1] = inm.ready(); }
                spanConf[g] = true;
            }
            spanFeed[g] = cnt[g] > 0 && spanOk[g];
        }
    }
    void spanRows() {
        TetraTelemetry tt; InmsatTelemetry it;
        if (spanFeed[0] && tetra.telemetry(tt, tetraSeq)) {
            placed(1000 + (int)WsKind::Tetra, markersFromTetra(tt));
            tetraSeq = tt.seq;
            char b[120]; snprintf(b, sizeof b, "%zu cells, %llu blocks ok", tt.cells.size(), (unsigned long long)tt.blocksOk);
            spanInfo[0] = b; spanLocked[0] = tt.state == 2; spanItems[0] = tt.blocksOk;
        }
        if (spanFeed[1] && inm.telemetry(it, inmSeq)) {
            inmSeq = it.seq;
            int dec = 0; for (const auto& c : it.carriers) dec += c.state >= 2;
            char b[120]; snprintf(b, sizeof b, "%zu carriers, %d decoding, %llu messages", it.carriers.size(), dec, (unsigned long long)it.messagesTotal);
            spanInfo[1] = b; spanLocked[1] = dec > 0; spanItems[1] = it.messagesTotal;
        }
        int cnt[2] = {0, 0};
        for (auto& n : nar) if (!n->hidden && spanKind(n->e.kind) && n->e.state == WsState::Running) cnt[spanIdx(n->e.kind)]++;
        for (auto& n : nar) {
            if (!spanKind(n->e.kind)) continue;
            const int g = spanIdx(n->e.kind);
            if (n->e.state == WsState::Running) { n->e.info = spanInfo[g].empty() ? "searching" : spanInfo[g]; n->e.locked = spanLocked[g]; n->e.items = spanItems[g]; n->e.cost = cnt[g] ? spanLoad[g] / cnt[g] : 0; }
            else if (n->e.state == WsState::Off || n->e.state == WsState::Dropped) n->e.info.clear();
        }
    }

    void tick() {
        takeAdds();
        takeResults();
        if (tvPossible) tvScanTick();
        radioTick();
        const auto z = zones();
        finder.setExclusions(z);
        if (cfg.narrow) syncNarrow(z);
        syncKinds();
        if (clock >= 1.0) guard();   // wait for the first measurement window
        syncKinds();
        bankPlace();
        spanPlace();
        tvPlace();
        radioPlace();
        bankRowsMerge();
        spanRows();
        tvRows();
        syncKinds();
        publish();
    }

    void publish() {
        airportNames();
        std::vector<WsEntry> v;
        for (auto& n : nar) if (!n->hidden) v.push_back(n->e);
        for (auto& t : tvs) if (!isDabSlot(t->e)) v.push_back(t->e);
        for (auto& [id, r] : radio) v.push_back(r.e);
        std::sort(v.begin(), v.end(), [](const WsEntry& a, const WsEntry& b) { return a.rank > b.rank; });
        WsStatus st;
        st.load = loadNow(); { std::lock_guard<std::mutex> lk(ctlMu); st.budget = budget; }
        st.droppedForCpu = (int)dropped.size(); st.tooSlow = !dropped.empty(); st.dropEvents = dropEvents;
        for (const WsEntry& e : v) st.running += e.state == WsState::Running;
        st.noiseDb = finder.noiseDb(); st.tvPresent = !tvs.empty(); st.tvWidthMhz = tvWidthMhz;
        std::vector<MapMarker> at;
        const bool fresh = clock >= nextPlaces;
        if (fresh) { nextPlaces = clock + 1; for (const auto& [k, p] : placesNow) for (MapMarker m : p.v) { m.ageSec += clock - p.at; at.push_back(std::move(m)); } }
        std::lock_guard<std::mutex> lk(snapMu);
        if (fresh) placeSnap = std::move(at);
        st.snapshotSerial = ++snapshotSerial;
        snap = std::move(v); snapSt = st;
    }

    void feed(const cf32* x, size_t n) {
        if (!n || cfg.spanRate <= 0) return;
        const double t0 = steadyNowSec();
        const double dt = (double)n / cfg.spanRate;
        clock += dt;
        if (tvPossible) scan.feed(x, n);
        if (cfg.narrow) finder.feed(x, n);
        feedIdent(x, n);
        if (!onlyManual) radioFeed(x, n);
        for (auto& [m, v] : followNow) if (!v.empty()) {
            const double b0 = steadyNowSec();
            wm.feed(m, x, n);
            winBank[m] += steadyNowSec() - b0;
        }
        if (!vfoNow.empty()) { const double b0 = steadyNowSec(); vfo.feed(x, n); winVfo += steadyNowSec() - b0; }
        if (spanFeed[0]) { const double b0 = steadyNowSec(); tetra.feed(x, n); winSpan[0] += steadyNowSec() - b0; }
        if (spanFeed[1]) { const double b0 = steadyNowSec(); inm.feed(x, n); winSpan[1] += steadyNowSec() - b0; }
        for (int g = 0; g < 2; g++) if (mtv[g] && !allowedNow[g].empty()) mtv[g]->feed(x, n);
        winWork += steadyNowSec() - t0; winData += dt;
        if (winData >= 1.0) {
            loadAnalysis = winWork / winData; vfoLoad = winVfo / winData;
            for (int i = 0; i < 200; i++) { bankLoad[i] = winBank[i] / winData; winBank[i] = 0; }
            loadMeasured = loadAnalysis + tvLoad;
            for (int i = 0; i < kRadioKinds; i++) { radioLoad[i] = winRadio[i] / winData; winRadio[i] = 0; }
            for (auto& s : services) {
                const double c = s->threadCpu(), l = (c - s->cpu0) / winData;
                s->cpu0 = c; radioLoad[radioIdx(s->kind)] += l; loadMeasured += l;
            }
            for (int g = 0; g < 2; g++) { spanLoad[g] = winSpan[g] / winData; winSpan[g] = 0; }
            winWork = winData = winVfo = 0;
        }
        if (clock >= nextTick) { nextTick = clock + kTickSec; tick(); }
    }
};

WideSession::WideSession() : p_(new Impl) {}
WideSession::~WideSession() = default;

void WideSession::configure(const WsConfig& c) { p_->configure(c); }
void WideSession::reset() { WsConfig c = p_->cfg; p_->finder.reset(); p_->wm.reset(); p_->vfo.reset(); p_->clearState(); if (c.spanRate > 0) p_->configure(c); }
void WideSession::setCenterHz(double hz) { p_->center = hz; p_->cfg.centerHz = hz; p_->wm.setCenterHz(hz); }
void WideSession::feed(const cf32* x, size_t n) { p_->feed(x, n); }
void WideSession::wait() {
    for (int i = 0; i < 4000 && !p_->jobsIdle(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    for (int g = 0; g < 2; g++) if (p_->mtv[g]) p_->mtv[g]->wait();
    for (auto& s : p_->services) s->flush();
    for (int i = 0; i < 4000 && p_->tetra.busy(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(5));
}
std::vector<WsEntry> WideSession::entries() const { std::lock_guard<std::mutex> lk(p_->snapMu); return p_->snap; }
std::vector<MapMarker> WideSession::places() const { std::lock_guard<std::mutex> lk(p_->snapMu); return p_->placeSnap; }
void WideSession::setLocation(bool known, double lat, double lon) {
    {
        std::lock_guard<std::mutex> lk(p_->ctlMu);
        if (known == p_->locKnown && (!known || (lat == p_->locLat && lon == p_->locLon))) return;
        p_->locKnown = known; p_->locLat = lat; p_->locLon = lon;
    }
    auto v = std::make_shared<std::vector<Impl::Airchan>>();
    if (known) {
        const AirportDb& db = AirportDb::builtin();
        for (const AirportHit& h : db.nearby(lat, lon, 150)) {   // farther away the same channel belongs to somebody else as well
            const Airport& a = db.all()[h.index];
            for (const AirportFreq& f : a.freqs) {
                if (!f.airband()) continue;
                Impl::Airchan c;
                c.khz = f.khz;
                c.name = a.icao + " " + airportTypeName(f.type) + ", " + a.name + " (by frequency)";
                c.at.layer = LayerStation; c.at.lookedUp = true; c.at.id = a.icao; c.at.label = a.icao + " " + airportTypeName(f.type);
                c.at.lat = a.latDeg; c.at.lon = a.lonDeg; c.at.detail = a.name;
                v->push_back(std::move(c));
            }
        }
    }
    std::lock_guard<std::mutex> lk(p_->ctlMu);
    p_->airchans = std::move(v);
}
WsStatus WideSession::status() const { std::lock_guard<std::mutex> lk(p_->snapMu); return p_->snapSt; }

void WideSession::setEnabled(int id, bool on) { if (!on) p_->unlisten(id); std::lock_guard<std::mutex> lk(p_->ctlMu); p_->ctl[id].enabled = on; }
void WideSession::setPinned(int id, bool on) { std::lock_guard<std::mutex> lk(p_->ctlMu); p_->ctl[id].pinned = on; }
void WideSession::setPriority(int id, int adj) { std::lock_guard<std::mutex> lk(p_->ctlMu); p_->ctl[id].priority = adj; }
int WideSession::addManual(double offsetHz, double bandwidthHz, WsKind k) {
    std::lock_guard<std::mutex> lk(p_->ctlMu);
    const int id = p_->nextManual++;
    p_->adds.push_back({id, offsetHz, bandwidthHz, k});
    return id;
}
void WideSession::remove(int id) {
    p_->unlisten(id);
    std::lock_guard<std::mutex> lk(p_->ctlMu);
    if (id >= kFirstManualId && id < 1000000) p_->removes.push_back(id); else p_->ctl[id].enabled = false;
}
void WideSession::setKind(int id, WsKind k) { std::lock_guard<std::mutex> lk(p_->ctlMu); p_->ctl[id].forced = k; }
void WideSession::setListen(int id) { p_->listen = id; p_->vfo.setAudioSolo(id); }   // a channel's id is its entry's id
int WideSession::listening() const { return p_->listen; }
void WideSession::setBudget(double frac) { std::lock_guard<std::mutex> lk(p_->ctlMu); p_->budget = std::max(0.0, frac); }
void WideSession::setLoadOverride(double v) { std::lock_guard<std::mutex> lk(p_->ctlMu); p_->loadOverride = v; }
void WideSession::setOnlyManual(bool on) { p_->onlyManual = on; }
void WideSession::setKnownChannels(const std::vector<WsKnown>& k) { std::lock_guard<std::mutex> lk(p_->ctlMu); p_->known = k; }
void WideSession::useFrequencyDatabase(bool on) { std::lock_guard<std::mutex> lk(p_->ctlMu); p_->useDb = on; }

WideModes& WideSession::modes() { return p_->wm; }
MultiTv* WideSession::tv(bool dvbt) { return p_->mtv[dvbt ? 1 : 0].get(); }
void WideSession::setAudioSolo(int id) { p_->vfo.setAudioSolo(id); }
void WideSession::setVoiceAudioFocus(int mode, int entryId) {
    p_->hunterFocusMode.store(mode, std::memory_order_relaxed);
    p_->hunterFocusEntry.store(entryId, std::memory_order_relaxed);
}
void WideSession::setAudioSink(VfoBank::Sink s) { std::lock_guard<std::mutex> lk(p_->sinkMu); p_->sink = std::move(s); }
int WideSession::identCount() const { return p_->identStarted.load(); }

} // namespace dect2
