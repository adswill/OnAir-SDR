// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "../audio/ham_listen.h"
#include "marine_bank.h"
#include "dect2/automation/engine.h"
#include "dect2/marine/marine_rx.h"
#include "dect2/marine/marine_dsc.h"
#include "dect2/marine/marine_dsp.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/marine/marine_bands.h"
#include "dect2/marine/marine_navtex.h"
#include "dect2/marine/marine_incident.h"
#include "dect2/net/feeds.h"
#include "dect2/common/diag.h"
#include "dect2/results/results_io.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include "dect2/common/timecompat.h"

namespace dect2 {

using namespace marine;

namespace {
bool nearBy(double f, double target, double tol) { return std::fabs(f - target) <= tol; }

struct Enabled { bool navtex = false, dscHf = false, dscVhf = false, fax = false; };

Enabled chooseServices(int service, double f) {
    Enabled e;
    const bool vhf = f > 30e6;
    if (service == 1) { e.navtex = true; return e; }
    if (service == 2) { if (f <= 0) { e.dscHf = e.dscVhf = true; } else if (vhf) e.dscVhf = true; else e.dscHf = true; return e; }
    if (service == 3) { e.fax = true; return e; }
    if (f <= 0) { e.navtex = e.dscHf = e.dscVhf = e.fax = true; return e; }       // auto, frequency unknown: everything
    if (nearBy(f, 490e3, 1500) || nearBy(f, 518e3, 1500) || nearBy(f, 4209.5e3, 1000)) { e.navtex = true; return e; }
    static const double dscHf[] = {2187.5e3, 4207.5e3, 6312e3, 8414.5e3, 12577e3, 16804.5e3};
    for (double d : dscHf) if (nearBy(f, d, 1000)) { e.dscHf = true; return e; }
    if (nearBy(f, 156.525e6, 10e3)) { e.dscVhf = true; return e; }
    e.fax = true;
    return e;
}

} // namespace

namespace {
// Two decodes of the same transmission, one of them through the edge of a neighbouring channel: nearly all the symbols both have agree.
// Two that both pass their check must agree in every one: stations with near numbers send calls that differ in two symbols.
bool sameCall(const DscCall& a, const DscCall& b) {
    const size_t n = std::min(a.symbols.size(), b.symbols.size());
    int known = 0, differ = 0;
    for (size_t i = 0; i < n; i++) if (a.symbols[i] >= 0 && b.symbols[i] >= 0) { known++; differ += a.symbols[i] != b.symbols[i]; }
    return known >= 4 && (a.eccOk && b.eccOk ? differ == 0 : differ * 5 <= known);
}
constexpr double kLeakHz = 1500.0;        // neighbouring channels: nearer than this, one transmission can be heard on both
constexpr double kHoldSec = 1.0;          // a call waits this long for its other decodes before it is listed
} // namespace

struct MarineReceiver::Impl {
    std::mutex mu;                 // the processing chain (feed, configure, reset)
    mutable std::mutex telMu;      // the report
    double rate = 0, offsetHz = 0;
    bool audioIn = false;          // setAudioInput(): real, already demodulated audio (sound card / WAV), VHF DSC only
    bool okRate = false, audioOk = false, iqOk = false;   // the input rate suits a chain (audioOk: the audio-as-FM chain, iqOk: the IQ chain)
    ExactResampler ars;            // audio -> kBaseRate
    std::vector<cf32> arsIn;
    std::atomic<int> service{0};
    std::atomic<double> freqHz{0};
    std::atomic<int> faxLpm{0}, faxIoc{0};     // 0 = detect from the start tone and the phasing
    std::atomic<double> faxSlant{0};
    std::atomic<bool> faxAuto{true};
    std::atomic<bool> faxDirty{true};
    std::atomic<bool> faxClearReq{false};     // clearFax(): the receiver thread zeroes its fax bookkeeping
    std::function<void(const std::string&)> log;

    Front front;
    Spectrum spec;
    FskSlicer fsk;
    VhfSlicer vhf;
    FaxAudio faxAudio;
    hfdig::Listen listen;          // "Listen": the fax / NAVTEX / DSC tones on the sound card (off by default)
    FaxDecoder fax;
    NavtexDecoder nav[2] = {NavtexDecoder(false), NavtexDecoder(true)};
    DscDecoder dsc[2] = {DscDecoder(false, false), DscDecoder(true, false)};
    DscDecoder dscv[2] = {DscDecoder(false, true), DscDecoder(true, true)};
    std::vector<cf32> base;
    std::vector<float> audio;

    uint64_t inSamples = 0;
    double sinceReport = 0;
    Spectrum::Fsk fskInfo;
    double lastNavSec = -1e9, lastDscSec = -1e9, lastFaxSec = -1e9;
    uint64_t faxLinesSeen = 0, faxDone = 0;
    int prevFaxState = 0;
    bool dscVhfSeen = false;
    DscBank bank;                  // the other chosen DSC channels inside the capture
    std::vector<double> parWant;
    bool parDirty = false;
    double mainSearchHz = 600;     // narrowed while the bank has a channel next to the dial
    struct Held { DscCall c; float level = 0; bool listed = false; double due = 0; };
    std::vector<Held> held, recent;                 // calls waiting for their other decodes; those just listed
    std::vector<std::pair<double, uint32_t>> chanCalls;   // calls listed per carrier (guarded by telMu)
    MarineTelemetry tel;           // the report in progress (guarded by telMu)
    double lastNow = 0;            // signal time of the last report (telMu): the kept messages move back by it when the clock starts again
    double fskNoise = 0;

    Impl() {
        nav[0].setCallback([this](const NavtexMessage& m) { onNavtex(m); });
        nav[1].setCallback([this](const NavtexMessage& m) { onNavtex(m); });
        for (auto& d : dsc) d.setCallback([this](const DscCall& c) { onDsc(c, false); });
        for (auto& d : dscv) d.setCallback([this](const DscCall& c) { onDsc(c, true); });
    }

    double secs() const { return rate > 0 ? (double)inSamples / rate : 0.0; }
    void say(const std::string& s) { if (log) log(s); }

    void trimText() {
        // keep the full text of the newest messages; older ones shrink to a preview so that the report stays small
        size_t budget = 60000;
        for (size_t i = tel.navtex.size(); i-- > 0;) {
            auto& m = tel.navtex[i];
            if (m.text.size() <= budget) { budget -= m.text.size(); continue; }
            const size_t keep = std::min<size_t>(m.text.size(), 160);
            m.text.resize(keep); m.textCut = true;
            budget = budget > keep ? budget - keep : 0;
        }
    }

    void onNavtex(const NavtexMessage& m0) {
        NavtexMessage m = m0;
        m.rxSec = secs(); m.rxTime = unixNow();
        std::lock_guard<std::mutex> lk(telMu);
        for (auto& e : tel.navtex) {
            if (e.header == m.header && e.text == m.text && !e.textCut && e.complete == m.complete) { e.repeats++; e.rxSec = m.rxSec; e.rxTime = m.rxTime; return; }
        }
        if (automation::wants(automation::FMsg)) {   // "Save decoded messages", Integrations, automations
            automation::Event ex;
            ex.str("header", m.header).str("subject", m.subjectName).num("number", m.number).flag("complete", m.complete).num("errors", m.errors).num("chars", m.chars);
            std::string st(1, m.station);
            automation::emitMessage("navtex", "NAVTEX", freqHz.load(), st, m.text, std::nan(""), std::move(ex));
        }
        if (m.errors > 0) DIAG_DEBUG_EVERY(159185, 10.0, "NAVTEX message %s has %u unreadable characters out of %u, so they show as asterisks in the text.", m.header.c_str(), (unsigned)m.errors, (unsigned)m.chars);
        tel.navtex.push_back(m);
        if (tel.navtex.size() > 100) tel.navtex.erase(tel.navtex.begin());
        trimText();
        tel.navtexCount++;
        if (m.complete && m.errors == 0) tel.blocksOk++; else tel.blocksBad++;
        tel.dataValid = true;
        lastNavSec = m.rxSec;
        char b[160];
        snprintf(b, sizeof b, "NAVTEX %s%s: %s%s, %u characters, %u unreadable", m.header.c_str(), m.complete ? "" : " (cut short)", m.subjectName.c_str(), "", m.chars, m.errors);
        say(b);
        if (m.complete) IncidentBoard::global().onNavtex(m, (double)m.rxTime);   // sea distress incidents (marine_incident.h)
        incidentFlush([this](const std::string& t) { say(t); });
    }

    void onDsc(const DscCall& c0, bool vhfPath, double carrierHz = -1, float level = 0) {
        // a call that failed its check and names no sender says nothing: noise that happened to pass for a call (a fading fax signal
        // gave one on the VHF path, "Unknown format from ? to ?", and switched the active service away from the fax)
        if (!c0.eccOk && c0.fromMmsi.empty()) { DIAG_DEBUG_EVERY(441282, 10.0, "A DSC call failed its check and names no sender, so it is dropped as noise."); return; }
        if (!c0.eccOk) DIAG_EVERY(625192, 10.0, "A DSC call from MMSI %s failed its error check, so it is listed marked as check failed.", c0.fromMmsi.c_str());
        DscCall c = c0;
        c.vhf = vhfPath;
        c.freqHz = carrierHz >= 0 ? carrierHz : (vhfPath ? 156.525e6 : freqHz.load());
        c.rxSec = secs(); c.rxTime = unixNow();
        if (vhfPath || bank.empty()) list(c);
        else hold(c, carrierHz >= 0 ? level : (float)fskInfo.levelDb, chosen(c.freqHz));
    }

    bool chosen(double hz) const { for (double f : parWant) if (std::fabs(f - hz) < 500.0) return true; return false; }

    // Keeps one decode of a transmission heard on neighbouring channels: a good check first, then a chosen channel, then the stronger tones
    void hold(const DscCall& c, float level, bool listed) {
        for (const Held& r : recent) if (std::fabs(r.c.freqHz - c.freqHz) > 1.0 && std::fabs(r.c.freqHz - c.freqHz) <= kLeakHz && c.rxSec - r.c.rxSec < 2.0 && sameCall(r.c, c)) return;
        for (Held& h : held) {
            if (std::fabs(h.c.freqHz - c.freqHz) <= 1.0 || std::fabs(h.c.freqHz - c.freqHz) > kLeakHz || !sameCall(h.c, c)) continue;
            const bool better = c.eccOk != h.c.eccOk ? c.eccOk : listed != h.listed ? listed : level > h.level;
            if (better) { h.c = c; h.level = level; h.listed = listed; }
            return;
        }
        held.push_back({c, level, listed, c.rxSec + kHoldSec});
    }

    void flushHeld(bool all) {
        const double now = secs();
        for (size_t i = 0; i < held.size();) {
            if (!all && now < held[i].due) { i++; continue; }
            list(held[i].c);
            recent.push_back(held[i]);
            if (recent.size() > 32) recent.erase(recent.begin());
            held.erase(held.begin() + (long)i);
        }
    }

    void list(const DscCall& c) {
        const bool vhfPath = c.vhf;
        if (Feeds::get().wantDsc()) Feeds::get().dsc(c);   // the data feed out (feeds.h), off unless the user turned it on
        if (automation::wants(automation::FDsc)) {   // the automations (automation/engine.h)
            automation::Event ev("dsc.call");
            ev.at(automation::wallNow(), "Marine", c.freqHz);
            std::string sum = c.formatName + (c.categoryName.empty() ? "" : ", " + c.categoryName) + (c.distress ? ", " + c.natureName : "");
            ev.str("category", c.distress ? "distress" : c.categoryName).str("from_mmsi", c.fromMmsi).str("to_mmsi", c.to).str("summary", sum);
            ev.str("kind", c.kind).str("nature", c.nature >= 0 ? c.natureName : "").str("distress_mmsi", c.distressMmsi).str("from_country", c.fromCountry);
            ev.str("text", c.text);
            if (c.hasPos) ev.num("lat", c.lat).num("lon", c.lon);
            automation::emit(std::move(ev));
        }
        std::lock_guard<std::mutex> lk(telMu);
        if (!vhfPath) {
            auto it = std::find_if(chanCalls.begin(), chanCalls.end(), [&](const auto& e) { return std::fabs(e.first - c.freqHz) < 1.0; });
            if (it == chanCalls.end()) chanCalls.push_back({c.freqHz, 1}); else it->second++;
        }
        tel.dsc.push_back(c);
        if (tel.dsc.size() > 100) {   // full: the oldest call that failed its check goes first, so noise does not push out good calls
            auto old = std::find_if(tel.dsc.begin(), tel.dsc.end() - 1, [](const DscCall& x) { return !x.eccOk; });
            tel.dsc.erase(old == tel.dsc.end() - 1 ? tel.dsc.begin() : old);
        }
        tel.dscCount++;
        if (c.eccOk) tel.blocksOk++; else tel.blocksBad++;
        tel.dataValid = true;
        if (c.eccOk) { lastDscSec = c.rxSec; dscVhfSeen = vhfPath; }   // only a checked call says which service is on the air
        say("DSC " + c.text);
        IncidentBoard::global().onDsc(c, (double)c.rxTime);   // opens or joins a sea distress incident (marine_incident.h)
        incidentFlush([this](const std::string& t) { say(t); });
    }

    // telMu held: the sample count starts again, the kept messages stay in the past of the new clock
    void shiftTimes(double dt) {
        for (auto& m : tel.navtex) m.rxSec += dt;
        for (auto& c : tel.dsc) c.rxSec += dt;
    }

    void configureChain() {
        // the audio-as-FM chain (VHF DSC only, picked per feed) and the IQ chain every other decoder uses (an IF from a sound card too) are both kept ready
        audioOk = audioIn && rate >= 7999 && ars.configure(rate, kBaseRate, 8);
        iqOk = rate >= marineTuning().minSampleRate - 1;
        if (iqOk) { front.configure(rate); front.setOffsetHz(offsetHz); }
        okRate = iqOk || audioOk;
        fax.configure(12000.0);
        parDirty = true;
        resetAll();
    }

    void resetAll() {
        flushHeld(true);
        recent.clear();
        { std::lock_guard<std::mutex> lk(telMu); shiftTimes(-lastNow); lastNow = 0; }
        ars.reset(); front.reset(); spec.reset(); fsk.reset(); vhf.reset(); faxAudio.reset(); fax.reset(); listen.reset();
        for (auto& n : nav) n.reset();
        for (auto& d : dsc) d.reset();
        for (auto& d : dscv) d.reset();
        base.clear(); audio.clear(); parDirty = true; bank.clear();
        inSamples = 0; sinceReport = 0; fskInfo = Spectrum::Fsk();
        lastNavSec = lastDscSec = lastFaxSec = -1e9;
        faxLinesSeen = 0; prevFaxState = 0; faxDirty = true;
    }

    // the frequency at 0 Hz of the input: offsetHz is where the dial sits in it
    double captureCentre() const { return freqHz.load() - offsetHz; }
    bool inCapture(double f) const { return std::fabs(f - captureCentre()) <= rate * 0.5 - 8000.0; }

    // the channels of parWant that lie inside the capture, built again after a change of the list, the rate or the dial frequency
    void rebuildPar() {
        parDirty = false;
        flushHeld(true);
        bank.clear();
        mainSearchHz = 600;
        const double dial = freqHz.load();
        if (rate < marineTuning().minSampleRate - 1 || dial <= 0 || dial > 30e6) return;
        std::vector<double> in;
        for (double f : parWant) if (f < 30e6 && inCapture(f) && std::fabs(f - dial) >= 500.0) in.push_back(f);     // the dial is the main channel
        if (in.empty()) return;
        bank.configure(rate, captureCentre(), in, dial, [this](const DscBank::Channel& ch, const DscCall& call) { onDsc(call, false, ch.hz, ch.peakDb); });
        for (double f : in) mainSearchHz = std::min(mainSearchHz, std::max(150.0, std::fabs(f - dial) * 0.5));
    }

    void applyFaxSettings() {
        if (faxClearReq.exchange(false)) { faxLinesSeen = 0; prevFaxState = 0; }
        if (!faxDirty.exchange(false)) return;
        fax.setLpm(faxLpm.load());
        fax.setIoc(faxIoc.load());
        fax.setSlantPpm(faxSlant.load());
        fax.setAutoSlant(faxAuto.load());
    }

    void publish();
};

void MarineReceiver::Impl::publish() {
    const double now = secs();
    const FaxStatus fs = fax.status();
    const Enabled en = chooseServices(service.load(), freqHz.load());
    std::lock_guard<std::mutex> lk(telMu);
    lastNow = now;
    tel.seq++;
    tel.serviceSetting = service.load();
    const bool navLock = nav[0].locked() || nav[1].locked();
    const bool dscLock = dsc[0].locked() || dsc[1].locked();
    const bool dscvLock = dscv[0].locked() || dscv[1].locked();
    tel.navtexLocked = navLock; tel.dscLocked = dscLock || dscvLock;
    {   // the message in progress: of the two decoders (normal and inverted sense), the one that has the most of it
        const NavtexDecoder* d = nullptr;
        for (const auto& n : nav) if (n.inMessage() && (!d || n.liveBody().size() > d->liveBody().size())) d = &n;
        tel.navtexLive = d != nullptr;
        if (d) {
            const std::string& body = d->liveBody();
            const size_t lead = std::min(body.find_first_not_of("\n "), body.size());   // blank lines at the start, which the finished message drops too
            const std::string b = body.substr(lead);
            tel.navtexLiveHeader = d->liveHeader();
            tel.navtexLiveSubject = d->liveHeader().size() >= 2 ? navtexSubjectName(d->liveHeader()[1]) : "";
            tel.navtexLiveText = b.size() > 20000 ? b.substr(b.size() - 20000) : b;   // a runaway body stays a small report
        } else { tel.navtexLiveHeader.clear(); tel.navtexLiveSubject.clear(); tel.navtexLiveText.clear(); }
    }
    auto callsOn = [&](double hz) { for (const auto& e : chanCalls) if (std::fabs(e.first - hz) < 1.0) return e.second; return 0u; };
    tel.parallel.clear();
    for (const auto& pc : bank.channels()) {
        MarineTelemetry::ParInfo pi; pi.hz = pc->hz; pi.fsk = pc->info.found; pi.locked = pc->locked(); pi.calls = callsOn(pc->hz);
        tel.parallel.push_back(pi);
        if (pi.locked) tel.dscLocked = true;
    }
    tel.dscChannels.clear();
    const double dial = freqHz.load();
    for (double f : parWant) {
        MarineTelemetry::DscChan d;
        d.hz = f;
        d.inSpan = iqOk && dial > 0 && inCapture(f);
        if (std::fabs(f - dial) < 500.0) { d.inSpan = iqOk; d.fsk = fskInfo.found; d.locked = dsc[0].locked() || dsc[1].locked(); d.levelDb = (float)fskInfo.levelDb; d.calls = callsOn(dial); }
        else {
            d.calls = callsOn(f);
            for (const auto& pc : bank.channels()) if (pc->hz == f) { d.fsk = pc->info.found; d.locked = pc->locked(); d.levelDb = (float)pc->info.levelDb; }
        }
        tel.dscChannels.push_back(d);
    }
    if (fs.state == 2 && fs.lines > faxLinesSeen) { lastFaxSec = now; }
    if (fs.state >= 1 && fs.state <= 2) lastFaxSec = now;
    if (fs.state == 3 && prevFaxState != 3 && fs.lines > 0) {
        faxDone++; tel.blocksOk++;
        // a chart received: rules, integrations and the learned broadcast schedules (insight/schedule_watch.h) see it
        automation::emitMessage("wefax", "WEFAX", freqHz.load(), "", std::to_string(fs.lines) + " lines", std::nan(""));
    }
    prevFaxState = fs.state;
    faxLinesSeen = (uint64_t)std::max(0, fs.lines);
    if (fs.lines > 0) tel.dataValid = true;
    // which service is the one heard
    int active = 0;
    if (navLock) active = 1; else if (dscLock) active = 2; else if (dscvLock) active = 4;
    else if (fs.state == 1 || fs.state == 2) active = 3;
    else {
        double best = 120; // seconds
        if (now - lastNavSec < best) { best = now - lastNavSec; active = 1; }
        if (now - lastDscSec < best) { best = now - lastDscSec; active = dscVhfSeen ? 4 : 2; }
        if (now - lastFaxSec < best) { best = now - lastFaxSec; active = 3; }
        if (active == 0 && fskInfo.found && (en.navtex || en.dscHf)) active = en.navtex ? 1 : 2;
    }
    tel.serviceActive = active;
    tel.dscVhfActive = active == 4;
    const bool fskOk = fskInfo.found && (en.navtex || en.dscHf);
    tel.state = (navLock || dscLock || dscvLock || fs.state == 1 || fs.state == 2) ? 2 : (fskOk || fs.state == 3 || (active != 0)) ? 1 : 0;
    const bool faxOn = active == 3;
    tel.cfoHz = fskOk ? fskInfo.centreHz : faxOn && fs.state >= 1 ? fs.blackHz - 1500.0 : 0.0;     // fax: the black level against its nominal place
    tel.snrDb = (float)(active == 4 ? 0.0 : fskOk ? fskInfo.snrDb : fs.snrDb);                 // not measured on VHF
    tel.toneHighHz = fskOk ? fskInfo.highHz : 0; tel.toneLowHz = fskOk ? fskInfo.lowHz : 0;
    tel.shiftHz = fskOk ? fskInfo.highHz - fskInfo.lowHz : 0;
    tel.baudEst = fskOk ? fsk.baud() : 0;
    tel.fskLevelDb = fskInfo.levelDb;
    spec.audioDb(tel.spectrumDb, tel.specLoHz, tel.specHiHz, 342);
    tel.fax.state = fs.state; tel.fax.ioc = fs.ioc; tel.fax.lpm = fs.lpm; tel.fax.lines = fs.lines;
    tel.fax.slantPpm = fs.slantPpm; tel.fax.toneHz = fs.toneHz; tel.fax.snrDb = fs.snrDb;
    tel.fax.blackHz = fs.blackHz; tel.fax.phasingLines = fs.phasingLines;
    tel.fax.width = (int)std::floor(fs.ioc * 3.14159265358979 + 1e-9);
    tel.fax.thumbRows = (fs.lines * 256 + tel.fax.width / 2) / std::max(1, tel.fax.width);
    // the decoder's change counter: new rows, and also a slant change or a roll of the rows already received (the line count was
    // used before, so a picture straightened by the slider, or after it had stopped, never reached the viewer)
    tel.fax.imageSeq = fs.imageSeq;
}

MarineReceiver::MarineReceiver() : p_(std::make_unique<Impl>()) {}
MarineReceiver::~MarineReceiver() = default;

void MarineReceiver::configure(double inputRateHz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->rate = inputRateHz;
    p_->configureChain();
}

void MarineReceiver::setAudioInput(bool on) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->audioIn == on) return;
    p_->audioIn = on;
    if (p_->rate > 0) p_->configureChain();
}

void MarineReceiver::setSignalOffset(double hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->offsetHz = hz;
    p_->front.setOffsetHz(hz);
    p_->parDirty = true;
}

bool MarineReceiver::ready() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->okRate;
}

void MarineReceiver::reset() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->resetAll();
    std::lock_guard<std::mutex> lt(p_->telMu);
    MarineTelemetry t;                   // the report number never restarts; the messages stay (clearResults)
    t.seq = p_->tel.seq + 1; t.serviceSetting = p_->tel.serviceSetting;
    t.navtex = std::move(p_->tel.navtex); t.dsc = std::move(p_->tel.dsc);
    t.navtexCount = p_->tel.navtexCount; t.dscCount = p_->tel.dscCount;
    p_->tel = std::move(t);
}

void MarineReceiver::feed(const cf32* x, size_t n) {
    Impl& s = *p_;
    std::lock_guard<std::mutex> lk(s.mu);
    if (!s.okRate) return;
    const Enabled en0 = chooseServices(s.service.load(), s.freqHz.load());
    // a sound card whose audio is already FM-demodulated: only when VHF DSC is the one decoder; NAVTEX, fax and the rest keep treating the samples as IQ (an IF)
    if (s.audioOk && en0.dscVhf && !en0.navtex && !en0.dscHf && !en0.fax) {
        s.arsIn.resize(n);
        for (size_t i = 0; i < n; i++) s.arsIn[i] = cf32(x[i].real(), 0.f);
        s.base.clear();
        s.ars.process(s.arsIn.data(), n, s.base);
        s.inSamples += n;
        if (!s.base.empty()) {
            s.spec.push(s.base.data(), s.base.size());
            s.vhf.processAudio(s.base.data(), s.base.size(), [&](float v) { s.dscv[0].pushBit(v); s.dscv[1].pushBit(v); });   // 1300 Hz = Y = 1
        }
        s.sinceReport += (double)n;
        const double per = 0.25 * s.rate;
        while (s.sinceReport >= per) { s.sinceReport -= per; s.publish(); }
        return;
    }
    if (!s.iqOk) return;
    s.applyFaxSettings();
    if (s.parDirty) s.rebuildPar();
    const Enabled en = chooseServices(s.service.load(), s.freqHz.load());
    s.base.clear();
    s.front.process(x, n, s.base);
    s.inSamples += n;
    const cf32* b = s.base.data();
    const size_t nb = s.base.size();
    if (nb) {
        if (s.spec.push(b, nb)) {
            s.fskInfo = s.spec.findFsk(170.0, s.mainSearchHz);
            if (s.fskInfo.found) s.fsk.setCentreHz(s.fskInfo.centreHz);
        }
        if (en.navtex || en.dscHf) {
            s.fsk.process(b, nb, [&](float v) {
                if (en.navtex) { s.nav[0].pushBit(v); s.nav[1].pushBit(v); }          // B = 1 = the higher tone
                if (en.dscHf) { s.dsc[0].pushBit(-v); s.dsc[1].pushBit(-v); }         // M.493: the higher tone is B = 0
            });
        }
        if (en.dscVhf) {
            s.vhf.process(b, nb, [&](float v) { s.dscv[0].pushBit(v); s.dscv[1].pushBit(v); });   // 1300 Hz = Y = 1
        }
        if (en.fax) {
            s.audio.clear();
            s.faxAudio.setHold(s.prevFaxState == 2);
            s.faxAudio.process(b, nb, s.audio);
            if (!s.audio.empty()) s.fax.push(s.audio.data(), s.audio.size());
        }
        if (s.listen.on.load()) s.listen.playBase(b, nb);   // fax tones, or the NAVTEX / DSC FSK tones
    }
    if (!s.bank.empty()) s.bank.feed(x, n);
    s.flushHeld(false);
    s.sinceReport += (double)n;
    const double per = 0.25 * s.rate;
    while (s.sinceReport >= per) {
        s.sinceReport -= per;
        s.publish();
    }
}

bool MarineReceiver::telemetry(MarineTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->telMu);
    if (p_->tel.seq <= lastSeq) return false;
    out = p_->tel;
    return true;
}

void MarineReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }
void MarineReceiver::setVhfNarrowChannel(bool on) { p_->vhf.setNarrowChannel(on); }
void MarineReceiver::setService(int s) { p_->service = s < 0 || s > 3 ? 0 : s; }
void MarineReceiver::setFrequencyHz(double hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->freqHz.load() != hz) p_->parDirty = true;
    p_->freqHz = hz;
}
void MarineReceiver::setParallelDsc(const std::vector<double>& hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (hz == p_->parWant) return;
    p_->parWant = hz;
    p_->parDirty = true;
}
void MarineReceiver::setFaxLpm(int v) { p_->faxLpm = v; p_->faxDirty = true; }
void MarineReceiver::setFaxIoc(int v) { p_->faxIoc = v; p_->faxDirty = true; }
void MarineReceiver::setFaxSlantPpm(double v) { p_->faxSlant = v; p_->faxDirty = true; }
void MarineReceiver::setFaxAutoSlant(bool on) { p_->faxAuto = on; p_->faxDirty = true; }
void MarineReceiver::clearMessages() {
    std::lock_guard<std::mutex> lk(p_->telMu);
    p_->tel.navtex.clear(); p_->tel.dsc.clear();
    p_->chanCalls.clear();
    p_->tel.seq++;
}
void MarineReceiver::clearFax() {
    p_->fax.reset();                 // takes the decoder's own lock, so it is safe while the receiver thread pushes audio
    p_->faxClearReq = true;
}
void MarineReceiver::faxStartNow() { p_->fax.startNow(); }
void MarineReceiver::faxStopNow() { p_->fax.stopNow(); }
void MarineReceiver::clearResults() { clearMessages(); clearFax(); }
std::string MarineReceiver::saveResults() const {
    std::lock_guard<std::mutex> lk(p_->telMu);
    return results::pack(p_->lastNow, p_->tel.navtex, p_->tel.dsc, p_->tel.navtexCount, p_->tel.dscCount);
}
bool MarineReceiver::loadResults(const std::string& blob) {
    double t0 = 0;
    std::vector<NavtexMessage> nav;
    std::vector<DscCall> dsc;
    uint64_t nn = 0, nd = 0;
    if (!results::unpack(blob, t0, nav, dsc, nn, nd)) {
        DIAG(738674, "The saved marine results of %zu bytes could not be read, so the earlier NAVTEX messages and DSC calls are not restored.", blob.size());
        return false;
    }
    std::lock_guard<std::mutex> lk(p_->telMu);
    p_->tel.navtex = std::move(nav); p_->tel.dsc = std::move(dsc);
    p_->tel.navtexCount = nn; p_->tel.dscCount = nd;
    p_->shiftTimes(p_->lastNow - t0);
    p_->tel.seq++;
    return true;
}
bool MarineReceiver::latestImage(FaxImage& out, uint64_t& seq) const { return p_->fax.latestImage(out, seq); }
FaxStatus MarineReceiver::faxStatus() const { return p_->fax.status(); }
double MarineReceiver::faxShiftHz() const { return p_->faxAudio.shiftHz(); }

ModeTuning marineTuning() {
    ModeTuning t;
    t.stdMode = 17; t.id = "marine"; t.name = "Marine";
    t.minMhz = 0.1; t.maxMhz = 174; t.defMhz = 0.518;
    t.sampleRate = 2000000;
    t.basebandHz = 1750000;
    t.bandwidthMhz = 0.01;
    t.minSampleRate = 250000;
    t.tuneOffsetHz = 20000;
    return t;
}

void MarineReceiver::setListen(bool on) { p_->listen.on = on; }
void MarineReceiver::setVolume(float v) { p_->listen.volume = std::max(0.f, std::min(1.f, v)); }
void MarineReceiver::setMuted(bool m) { p_->listen.muted = m; }
void MarineReceiver::setSilent(bool s) { p_->listen.silent = s; }

} // namespace dect2
