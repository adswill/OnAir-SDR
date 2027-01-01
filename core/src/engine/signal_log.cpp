// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/engine/signal_log.h"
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

bool signalMatches(const SignalRecord& r, const std::string& filter) {
    char mhz[48];
    snprintf(mhz, sizeof mhz, "%.4f", r.absHz / 1e6);
    const std::string hay = lower(std::string(mhz) + " " + wsKindName(r.kind) + " " + r.identity + " " + r.lastText);
    std::istringstream in(lower(filter));
    for (std::string w; in >> w;) if (hay.find(w) == std::string::npos) return false;
    return true;
}

} // namespace dect2
