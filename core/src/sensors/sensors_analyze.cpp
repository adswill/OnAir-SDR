// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal analyser, see sensors_analyze.h.
#include "sensors_analyze.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace dect2 { namespace sensors {

namespace {

struct Cluster { double mean = 0, lo = 0, hi = 0; int count = 0; };

// widths that are close together (within a quarter of the cluster mean plus a small slack) form a cluster
std::vector<Cluster> cluster(std::vector<double> v) {
    std::vector<Cluster> out;
    std::sort(v.begin(), v.end());
    for (double x : v) {
        if (!out.empty() && x <= out.back().mean * 1.28 + 12.0) {
            Cluster& c = out.back();
            c.mean = (c.mean * c.count + x) / (c.count + 1);
            c.hi = x; c.count++;
        } else {
            Cluster c; c.mean = c.lo = c.hi = x; c.count = 1;
            out.push_back(c);
        }
    }
    return out;
}

// a few stray widths (noise, a damaged edge) are not a symbol
std::vector<Cluster> significant(const std::vector<Cluster>& c, size_t total) {
    std::vector<Cluster> o;
    const int minCount = std::max(2, (int)(total / 30));
    for (const auto& x : c) if (x.count >= minCount) o.push_back(x);
    return o;
}

struct Capture {
    std::vector<std::string> rows;
    int longest = 0, atLongest = 0;
};

void captureRows(Capture& c, const subghz::BitRows& b) {
    for (unsigned r = 0; r < b.size(); r++) {
        const int n = (int)b[r].size();
        if (n < 8) continue;
        std::string s;
        const int cap = std::min(n, 400);
        s.reserve(cap);
        for (int i = 0; i < cap; i++) s += b[r].bit((unsigned)i) ? '1' : '0';
        c.rows.push_back(s);
        if (n > c.longest) { c.longest = n; c.atLongest = 1; }
        else if (n == c.longest) c.atLongest++;
    }
}

struct Cand {
    std::string mod;          // flex name, e.g. OOK_PWM
    std::string label;        // for people
    subghz::Coding coding = subghz::Coding::OokPcm;
    double s = 0, l = 0, g = 0, r = 0, t = 0;
    Capture cap;
    double score = 0;
};

void tryCand(const subghz::Package& p, Cand& c) {
    subghz::Timing t;
    t.shortUs = (float)c.s; t.longUs = (float)c.l;
    t.gapUs = (float)c.g; t.resetUs = (float)c.r;
    t.toleranceUs = (float)c.t;
    subghz::slice(p, c.coding, t, [&](subghz::BitRows& rows) { captureRows(c.cap, rows); });
    c.score = c.cap.longest >= 12 ? c.cap.longest + 0.3 * c.cap.atLongest : 0;
    if (c.cap.longest > 700) c.score = 0;   // one endless row: the slicer did not find a clock
}

std::string fmtUs(double v) { char b[32]; std::snprintf(b, sizeof b, "%.0f", v); return b; }

} // namespace

void analyse(const subghz::Package& p, SensorUnknown& out) {
    using subghz::Coding;
    const bool fsk = p.fsk;
    const unsigned n = (unsigned)p.pulse.size();
    const double us = 1e6 / (double)p.rate;
    std::vector<double> P, G;
    for (unsigned i = 0; i < n; i++) {
        P.push_back(p.pulse[i] * us);
        if (i + 1 < n) G.push_back(p.gap[i] * us);   // the last gap is only the end of the package
    }
    out.pulses = (int)n;
    double total = 0;
    for (unsigned i = 0; i < n; i++) total += (p.pulse[i] + p.gap[i]) * us;
    out.durationMs = total / 1000.0;
    for (unsigned i = 0; i < n && i < 80; i++) { out.pulseUs.push_back((float)(p.pulse[i] * us)); out.gapUs.push_back((float)(p.gap[i] * us)); }
    {
        std::string w;
        for (unsigned i = 0; i < n && i < 60; i++) {
            char b[48];
            std::snprintf(b, sizeof b, "%s%u/%u", i ? "  " : "", (unsigned)std::lround(p.pulse[i] * us), (unsigned)std::lround(p.gap[i] * us));
            w += b;
        }
        if (n > 60) w += "  ...";
        out.widths = w;
    }
    const auto pc = significant(cluster(P), P.size());
    const auto gc = significant(cluster(G), G.size());
    char gs[256];
    std::snprintf(gs, sizeof gs, "%s: %zu pulse width%s, %zu gap width%s", fsk ? "FSK" : "OOK", pc.size(), pc.size() == 1 ? "" : "s", gc.size(), gc.size() == 1 ? "" : "s");
    out.guess = gs;
    if (pc.empty() || gc.empty()) { out.guess += " (too irregular to analyse)"; return; }

    // the shortest clearly repeated width is the clock candidate
    double T = 1e9;
    for (const auto& c : pc) T = std::min(T, c.mean);
    for (const auto& c : gc) T = std::min(T, c.mean);
    T = std::max(T, 20.0);
    double maxIn = 0;   // the longest width inside a row
    for (const auto& c : pc) maxIn = std::max(maxIn, c.mean);
    for (const auto& c : gc) maxIn = std::max(maxIn, c.mean);

    std::vector<Cand> cands;
    const Coding oPWM = fsk ? Coding::FskPwm : Coding::OokPwm;
    const Coding oPCM = fsk ? Coding::FskPcm : Coding::OokPcm;
    const Coding oMC = fsk ? Coding::FskMcZerobit : Coding::OokMcZerobit;
    const std::string pre = fsk ? "FSK_" : "OOK_";
    // gap limit between the symbols' gaps and the row separators
    auto gapLimit = [&](size_t symbols) {
        if (gc.size() > symbols) return (gc[symbols - 1].hi + gc[symbols].lo) / 2.0;
        return gc[symbols - 1].hi * 1.5 + 10;
    };
    if (pc.size() >= 2) {
        Cand c; c.mod = pre + "PWM"; c.label = "Pulse width modulation"; c.coding = oPWM;
        c.s = pc[0].mean; c.l = pc[1].mean;
        c.g = gapLimit(1); c.r = std::max(c.g * 2, c.g + 1000);
        c.t = std::max(8.0, (pc[1].mean - pc[0].mean) * 0.35);
        // a PWM with a gap that also carries information is a PPM: the gap limit must stay above the widest gap of the row
        if (gc.size() >= 2 && gc.back().mean < 4 * pc.back().mean) { c.g = gc.back().hi * 1.5 + 10; c.r = c.g * 2; }
        cands.push_back(c);
    }
    if (!fsk && gc.size() >= 2) {
        Cand c; c.mod = "OOK_PPM"; c.label = "Pulse position modulation"; c.coding = Coding::OokPpm;
        c.s = gc[0].mean; c.l = gc[1].mean;
        c.g = gapLimit(2); c.r = std::max(c.g * 2, c.g + 1000);
        c.t = std::max(8.0, (gc[1].mean - gc[0].mean) * 0.35);
        cands.push_back(c);
    }
    {
        Cand c; c.mod = pre + "PCM"; c.label = "Pulse code (NRZ)"; c.coding = oPCM;
        c.s = c.l = T; c.g = 0; c.r = maxIn * 2.5; c.t = T * 0.3;
        cands.push_back(c);
    }
    {
        Cand c; c.mod = pre + "MC_ZEROBIT"; c.label = "Manchester"; c.coding = oMC;
        c.s = T; c.l = 0; c.g = 0; c.r = maxIn * 2.5; c.t = T * 0.3;
        cands.push_back(c);
    }
    if (!fsk) {
        Cand c; c.mod = "OOK_DMC"; c.label = "Differential Manchester"; c.coding = Coding::OokDmc;
        c.s = T; c.l = 0; c.g = 0; c.r = maxIn * 2.5; c.t = T * 0.3;
        cands.push_back(c);
    }
    Cand* best = nullptr;
    for (auto& c : cands) {
        tryCand(p, c);
        // PWM / PPM with two clean clusters explain the signal best; a clock-based slicer finds some pattern in anything
        const bool lengthCode = c.coding == oPWM || c.coding == Coding::OokPpm;
        if (lengthCode && c.score > 0) c.score *= 4;
        if (c.score > 0 && (!best || c.score > best->score)) best = &c;
    }
    if (!best) {
        out.guess += "; no consistent bit pattern found";
        return;
    }
    out.modName = best->label;
    out.shortUs = best->s; out.longUs = best->l; out.gapLimitUs = best->g; out.resetUs = best->r;
    char buf[320];
    if (best->coding == oPWM || best->coding == Coding::OokPpm)
        std::snprintf(buf, sizeof buf, "%s, short %s us, long %s us", best->label.c_str(), fmtUs(best->s).c_str(), fmtUs(best->l).c_str());
    else
        std::snprintf(buf, sizeof buf, "%s, clock %s us", best->label.c_str(), fmtUs(best->s).c_str());
    out.guess += std::string("; probably ") + buf;
    // rows: the distinct ones first
    std::vector<std::string> rows;
    for (const auto& r : best->cap.rows) {
        if (std::find(rows.begin(), rows.end(), r) == rows.end()) rows.push_back(r);
        if (rows.size() >= 6) break;
    }
    for (const auto& r : rows) {
        out.bits += r + "\n";
        std::string h;
        for (size_t i = 0; i < r.size(); i += 4) {
            int v = 0;
            for (size_t k = 0; k < 4; k++) v = v * 2 + (i + k < r.size() && r[i + k] == '1' ? 1 : 0);
            h += "0123456789abcdef"[v];
        }
        out.hex += h + "\n";
    }
    if (!out.bits.empty()) { out.bits.pop_back(); out.hex.pop_back(); }
    char spec[240];
    std::snprintf(spec, sizeof spec, "n=unknown,m=%s,s=%s,l=%s,r=%s,g=%s,t=%s,bits>=%d", best->mod.c_str(), fmtUs(best->s).c_str(),
                  fmtUs(best->l).c_str(), fmtUs(best->r).c_str(), fmtUs(best->g).c_str(), fmtUs(best->t).c_str(), std::max(8, best->cap.longest - 2));
    out.flexSpec = spec;
}

} } // namespace dect2::sensors
