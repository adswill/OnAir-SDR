// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/engine/signal_log.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/general/general_rx.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace dect2 {
namespace {

// Two carriers closer than this are the same signal: a third of the width, and at least what an oscillator drifts
double nearHz(double bw) { return std::max(1500.0, bw / 3); }
constexpr double kLongestStep = 5;   // seconds between updates that still count as time on the air (longer: the computer slept)

std::string clean(const std::string& s) {
    std::string o;
    for (char c : s) o += (unsigned char)c < 32 ? ' ' : c;
    return o.substr(0, 400);
}
std::string lower(std::string s) {
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}
bool number(const std::string& s, double& v) {
    char* end = nullptr;
    v = std::strtod(s.c_str(), &end);
    return end != s.c_str() && *end == 0 && std::isfinite(v);
}

} // namespace

int SignalLog::find(double absHz, double bandwidthHz) const {
    const double tol = nearHz(bandwidthHz);
    int best = -1;
    double bd = 0;
    for (auto it = byHz_.lower_bound(absHz - tol); it != byHz_.end() && it->first <= absHz + tol; ++it) {
        const double d = std::fabs(it->first - absHz);
        if (d <= std::min(tol, nearHz(rec_[(size_t)it->second].bandwidthHz)) && (best < 0 || d < bd)) { best = it->second; bd = d; }
    }
    return best;
}

void SignalLog::makeRoom() {
    if (rec_.size() < max_) return;
    // a tenth at once, so a full log does not sort itself for every new signal
    std::vector<size_t> ix;
    for (size_t i = 0; i < rec_.size(); i++) if (!rec_[i].active) ix.push_back(i);
    const size_t n = std::min(ix.size(), std::max<size_t>(1, max_ / 10));
    if (!n) return;   // all of them are on the air now: the log grows
    std::partial_sort(ix.begin(), ix.begin() + (std::ptrdiff_t)n, ix.end(), [&](size_t a, size_t b) { return rec_[a].last < rec_[b].last; });
    std::vector<char> gone(rec_.size(), 0);
    for (size_t i = 0; i < n; i++) gone[ix[i]] = 1;
    std::vector<int> moved(rec_.size(), -1);
    std::vector<SignalRecord> keep;
    for (size_t i = 0; i < rec_.size(); i++) if (!gone[i]) { moved[i] = (int)keep.size(); keep.push_back(std::move(rec_[i])); }
    rec_ = std::move(keep);
    dropped_ += n;
    byHz_.clear();
    for (size_t i = 0; i < rec_.size(); i++) byHz_.emplace(rec_[i].absHz, (int)i);
    for (auto it = ofEntry_.begin(); it != ofEntry_.end();) {
        it->second = moved[(size_t)it->second];
        if (it->second < 0) it = ofEntry_.erase(it); else ++it;
    }
}

bool SignalLog::update(const std::vector<WsEntry>& es, double now) {
    const double step = lastUpdate_ > 0 ? now - lastUpdate_ : 0;
    const double dt = step > 0 && step <= kLongestStep ? step : 0;
    lastUpdate_ = now;
    pass_++;
    bool changed = false;
    for (const WsEntry& e : es) {
        if (e.absHz <= 0 || e.absHz == e.offsetHz) continue;   // the frequency of the capture is not known
        // a signal marked by hand is always "active" for the session: only its decoder can say that something is there
        const bool air = e.id >= kFirstManualId && e.id < 1000000 ? e.locked : e.active;
        int i = -1;
        const auto known = ofEntry_.find(e.id);
        if (known != ofEntry_.end() && std::fabs(rec_[(size_t)known->second].absHz - e.absHz) <= nearHz(e.bandwidthHz)) i = known->second;
        if (i < 0) i = find(e.absHz, e.bandwidthHz);
        if (i < 0) {
            if (!air) continue;
            makeRoom();
            SignalRecord r;
            r.absHz = e.absHz; r.first = now;
            i = (int)rec_.size();
            rec_.push_back(r);
            byHz_.emplace(r.absHz, i);
        }
        ofEntry_[e.id] = i;
        SignalRecord& r = rec_[(size_t)i];
        // a station that comes back has no name yet: the one it had stays
        if (e.kind != WsKind::Unknown && (r.kind != e.kind || (!e.identity.empty() && r.identity != e.identity))) { r.kind = e.kind; r.identity = clean(e.identity); changed = true; }
        if (!air) continue;
        if (!r.active) { r.times++; r.active = true; }
        else if (r.pass != pass_) r.onAirSec += dt;   // two entries on one signal count once
        r.pass = pass_;
        r.last = now;
        r.bandwidthHz = std::max(r.bandwidthHz, e.bandwidthHz);
        r.bestSnrDb = std::max(r.bestSnrDb, e.snrDb);
        if (e.locked && !e.info.empty()) r.lastText = clean(e.info);
        changed = true;
    }
    for (SignalRecord& r : rec_) if (r.active && r.pass != pass_) { r.active = false; changed = true; }
    return changed;
}

void SignalLog::silence() {
    for (SignalRecord& r : rec_) r.active = false;
    ofEntry_.clear();
    lastUpdate_ = 0;
}

void SignalLog::clear() {
    rec_.clear(); byHz_.clear(); ofEntry_.clear();
    lastUpdate_ = 0;
}

std::string SignalLog::toText() const {
    std::string o = "# OnAir signal log 1: Hz, width Hz, kind, first, last, seconds on air, times, best dB, what, last text\n";
    char b[256];
    for (const SignalRecord& r : rec_) {
        snprintf(b, sizeof b, "%.0f\t%.0f\t%d\t%.0f\t%.0f\t%.1f\t%llu\t%.1f\t", r.absHz, r.bandwidthHz, (int)r.kind, r.first, r.last, r.onAirSec, (unsigned long long)r.times, r.bestSnrDb);
        o += b;
        o += r.identity + "\t" + r.lastText + "\n";
    }
    return o;
}

size_t SignalLog::fromText(const std::string& s) {
    size_t n = 0;
    std::istringstream in(s);
    for (std::string line; std::getline(in, line);) {
        if (line.empty() || line[0] == '#') continue;
        std::vector<std::string> f;
        size_t at = 0;
        for (size_t t; f.size() < 9 && (t = line.find('\t', at)) != std::string::npos; at = t + 1) f.push_back(line.substr(at, t - at));
        f.push_back(line.substr(at));
        double v[8];
        bool ok = f.size() == 10;
        for (int i = 0; ok && i < 8; i++) ok = number(f[(size_t)i], v[i]) && v[i] >= 0;
        if (!ok || v[0] <= 0 || v[2] >= (int)WsKind::Count || v[4] < v[3] || v[6] > 1e15) continue;
        makeRoom();
        SignalRecord r;
        r.absHz = v[0]; r.bandwidthHz = v[1]; r.kind = (WsKind)(int)v[2]; r.first = v[3]; r.last = v[4]; r.onAirSec = v[5]; r.times = (uint64_t)v[6]; r.bestSnrDb = v[7];
        r.identity = clean(f[8]); r.lastText = clean(f[9]);
        byHz_.emplace(r.absHz, (int)rec_.size());
        rec_.push_back(std::move(r));
        n++;
    }
    return n;
}

static bool textMatches(double absHz, WsKind kind, const std::string& what, const std::string& text, const std::string& filter) {
    if (filter.empty()) return true;
    char mhz[48];
    snprintf(mhz, sizeof mhz, "%.4f", absHz / 1e6);
    const std::string hay = lower(std::string(mhz) + " " + wsKindName(kind) + " " + what + " " + text);
    std::istringstream in(lower(filter));
    for (std::string w; in >> w;) if (hay.find(w) == std::string::npos) return false;
    return true;
}
bool signalMatches(const SignalRecord& r, const std::string& filter) { return textMatches(r.absHz, r.kind, r.identity, r.lastText, filter); }
bool signalMatches(const WsEntry& e, const std::string& filter) { return textMatches(e.absHz, e.kind, e.identity, e.info, filter); }

SignalGroup signalGroupOf(WsKind k) {
    switch (k) {
    case WsKind::Dmr: case WsKind::P25: case WsKind::Nxdn: case WsKind::Dpmr: case WsKind::Dstar: case WsKind::Fusion: case WsKind::M17:
    case WsKind::Am: case WsKind::Nfm: case WsKind::Tetra: return SignalGroup::Voice;
    case WsKind::DvbT: case WsKind::DvbT2: case WsKind::FmRadio: case WsKind::DabRadio: case WsKind::AmRadio: return SignalGroup::Broadcast;
    case WsKind::Ais: case WsKind::Adsb: case WsKind::Acars: case WsKind::Vdl2: return SignalGroup::ShipsAircraft;
    case WsKind::Pager: case WsKind::Packet: case WsKind::Inmarsat: case WsKind::Sonde: return SignalGroup::Data;
    case WsKind::Unknown: case WsKind::NoDecoder: case WsKind::Count: break;
    }
    return SignalGroup::Unknown;
}

bool signalMemory(WsKind k, double absHz, double bandwidthHz, const std::string& text, Memory& out) {
    out = Memory();
    if (absHz <= 0) return false;
    out.freqHz = (uint64_t)std::llround(absHz);
    int std = 0;   // the engine standard whose mode-list id is used
    switch (k) {
    case WsKind::Dmr: case WsKind::P25: case WsKind::Nxdn: case WsKind::Dpmr: case WsKind::Dstar: case WsKind::Fusion: case WsKind::M17:
    case WsKind::Packet: std = wsKindStdMode(k) + 1; break;
    case WsKind::Pager: out.mode = lower(text).find("flex") != std::string::npos ? "flex" : "pocsag"; break;
    case WsKind::Am: case WsKind::AmRadio: std = 57; out.options["genDemod"] = std::to_string((int)GenAm); break;
    case WsKind::Nfm: std = 57; out.options["genDemod"] = std::to_string((int)GenNfm); break;
    case WsKind::DvbT: case WsKind::DvbT2:
        out.mode = "dvb";
        out.options["dvbBw"] = bandwidthHz > 7.2e6 ? "0" : bandwidthHz > 6.2e6 ? "1" : bandwidthHz > 5.2e6 ? "2" : bandwidthHz > 3.0e6 ? "3" : bandwidthHz > 0 ? "4" : "auto";
        break;
    case WsKind::FmRadio: out.mode = "fm"; break;
    case WsKind::DabRadio: out.mode = "dab"; break;
    case WsKind::Tetra: std = 48; break;
    case WsKind::Inmarsat: std = 210; break;
    case WsKind::Ais: std = 16; break;
    case WsKind::Adsb: std = 13; break;
    case WsKind::Acars: std = 18; break;
    case WsKind::Vdl2: std = 29; break;
    case WsKind::Sonde: std = 15; break;
    case WsKind::Unknown: case WsKind::NoDecoder: case WsKind::Count: return false;
    }
    if (std) { const ModeTuning* t = modeTuning(std); if (!t) return false; out.mode = t->id; }
    return true;
}

} // namespace dect2
