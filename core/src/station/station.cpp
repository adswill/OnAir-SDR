// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The radio for a mode: see station.h.
#include "dect2/station/station.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace dect2::station {

namespace {

constexpr double kUsable = 0.8;           // share of the span that is usable (the edges roll off)

struct Eval {
    std::vector<Missing> missing;
    double score = 0;
    bool preferred = false;
    bool ok() const { return missing.empty(); }
};

Eval eval(const Radio& r, const ModeNeed& n) {
    Eval e;
    e.preferred = r.preferred;
    const double hwHz = r.converter.rfToIf(n.freqHz + r.tuneOffsetHz);
    if (n.freqHz > 0 && (hwHz <= 0 || hwHz < r.minHz || (r.maxHz > 0 && hwHz > r.maxHz))) e.missing.push_back(Missing::RadioRange);
    if (n.minRateHz > 0 && r.maxRateHz > 0 && r.maxRateHz + 1 < n.minRateHz) e.missing.push_back(Missing::RadioRate);
    // a radio much wider than the mode needs is left free for the modes that need it
    if (n.minRateHz > 0 && r.maxRateHz > 0) e.score -= 5.0 * std::log2(std::max(1.0, r.maxRateHz / n.minRateHz));
    e.score -= 10.0 * (double)e.missing.size();
    return e;
}

bool better(const Eval& a, const Eval& b) {
    if (a.ok() != b.ok()) return a.ok();
    if (a.ok() && a.preferred != b.preferred) return a.preferred;
    return a.score > b.score;
}

bool isBusy(const std::vector<bool>& busy, size_t i) { return i < busy.size() && busy[i]; }

}  // namespace

Verdict assess(const std::vector<Radio>& radios, const ModeNeed& n, const std::vector<bool>& busy) {
    Verdict v;
    if (radios.empty()) return v;
    Eval best, fallback;
    bool haveFallback = false;
    for (size_t i = 0; i < radios.size(); i++) {
        const Eval e = eval(radios[i], n);
        if (!haveFallback || better(e, fallback)) { fallback = e; haveFallback = true; }
        if (isBusy(busy, i) || !radios[i].autoPick) continue;
        if (v.radio < 0 || better(e, best)) { best = e; v.radio = (int)i; }
    }
    v.missing = v.radio >= 0 ? best.missing : fallback.missing;
    if (v.radio < 0) v.missing.insert(v.missing.begin(), Missing::NoRadioFree);
    v.ok = v.missing.empty();
    return v;
}

int pickRadio(const std::vector<Radio>& radios, const ModeNeed& n, int current, const std::vector<bool>& busy) {
    if (current < 0 || current >= (int)radios.size()) return current;
    const Verdict best = assess(radios, n, busy);
    if (best.radio < 0 || best.radio == current) return current;
    if (isBusy(busy, (size_t)current)) return best.radio;
    // #1050: if the user set a preferred/primary SDR and it is free and capable of this frequency/rate, switch back to it
    if (best.ok && radios[(size_t)best.radio].preferred && !radios[(size_t)current].preferred) return best.radio;
    return best.ok && !eval(radios[(size_t)current], n).ok() ? best.radio : current;   // only a clearly better radio: otherwise the user's choice stays
}

CapturePlan planCapture(const std::vector<CaptureChannel>& ch, double maxRateHz, double minRateHz) {
    CapturePlan p;
    if (ch.empty()) return p;
    // the channels sorted by frequency; the best window is the contiguous run with the most channels that fits
    std::vector<int> order(ch.size());
    for (size_t i = 0; i < ch.size(); i++) order[i] = (int)i;
    std::sort(order.begin(), order.end(), [&](int a, int b) { return ch[(size_t)a].freqHz < ch[(size_t)b].freqHz; });
    auto lo = [&](int i) { return ch[(size_t)order[(size_t)i]].freqHz - ch[(size_t)order[(size_t)i]].widthHz / 2; };
    auto hi = [&](int i) { return ch[(size_t)order[(size_t)i]].freqHz + ch[(size_t)order[(size_t)i]].widthHz / 2; };
    const int n = (int)order.size();
    const double maxSpan = maxRateHz > 0 ? maxRateHz * kUsable : std::numeric_limits<double>::infinity();
    int bestI = -1, bestJ = -1;
    long bestPri = -1;
    double bestSpan = 0;
    for (int i = 0; i < n; i++) {
        double top = hi(i);
        for (int j = i; j < n; j++) {
            top = std::max(top, hi(j));
            const double span = top - lo(i);
            if (span > maxSpan) break;
            // more channels first, then the earlier channels of the caller's list, then the narrower window
            long pri = (long)(j - i + 1) * 1000000L;
            for (int k = i; k <= j; k++) pri += std::max(0, 1000 - order[(size_t)k]);
            if (pri > bestPri || (pri == bestPri && span < bestSpan)) { bestPri = pri; bestI = i; bestJ = j; bestSpan = span; }
        }
    }
    if (bestI < 0) {   // not even one channel fits
        for (size_t i = 0; i < ch.size(); i++) p.outside.push_back((int)i);
        return p;
    }
    double top = hi(bestI);
    for (int k = bestI; k <= bestJ; k++) top = std::max(top, hi(k));
    const double bottom = lo(bestI);
    p.rateHz = std::max(minRateHz, (top - bottom) / kUsable);
    if (maxRateHz > 0) p.rateHz = std::min(p.rateHz, maxRateHz);
    p.centerHz = (top + bottom) / 2;
    // keep the radio's DC spike out of a channel when the span has room to move
    const double halfUsable = p.rateHz * kUsable / 2;
    const double slack = halfUsable - (top - bottom) / 2;
    auto onChannel = [&](double c) {
        for (int k = bestI; k <= bestJ; k++) if (c >= lo(k) && c <= hi(k)) return true;
        return false;
    };
    if (onChannel(p.centerHz) && slack > 0) {
        double bestC = p.centerHz, bestMove = std::numeric_limits<double>::infinity();
        for (int k = bestI; k <= bestJ; k++)
            for (double c : {lo(k) - 1000.0, hi(k) + 1000.0}) {
                const double move = std::fabs(c - p.centerHz);
                if (move <= slack && move < bestMove && !onChannel(c)) { bestMove = move; bestC = c; }
            }
        p.centerHz = bestC;
    }
    for (size_t i = 0; i < ch.size(); i++) {
        bool in = false;
        for (int k = bestI; k <= bestJ; k++) if (order[(size_t)k] == (int)i) in = true;
        if (!in) p.outside.push_back((int)i);
    }
    p.fits = p.outside.empty();
    return p;
}

} // namespace dect2::station
