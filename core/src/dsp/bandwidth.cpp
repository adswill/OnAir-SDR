// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/bandwidth.h"
#include <algorithm>
#include <cmath>
#include <vector>

namespace dect2 {

double snapBandwidth(double occ) {
    // the occupied width of an OFDM signal is about 95% of the channel (1.54 / 4.76 / 5.71 / 6.66 / 7.61 MHz)
    if (occ < 3.2) return 1.7;
    if (occ < 5.3) return 5;
    if (occ < 6.2) return 6;
    if (occ < 7.2) return 7;
    return 8;
}

void BandwidthDetector::add(const std::vector<float>& dbfs, double fsMhz) {
    if (dbfs.empty() || fsMhz <= 0) return;
    if (sum_.size() != dbfs.size() || fsMhz != fsMhz_) { sum_.assign(dbfs.size(), 0.0); frames_ = 0; fsMhz_ = fsMhz; }
    for (size_t i = 0; i < dbfs.size(); i++) sum_[i] += std::pow(10.0, dbfs[i] / 10.0);
    frames_++;
}

namespace {

// The occupied widths an OFDM channel can have (normal and extended carriers of DVB-T/T2) and the channel each belongs to
struct Shape { double occ, bw; };
constexpr Shape kShapes[] = {{7.61, 8}, {7.77, 8}, {6.66, 7}, {6.80, 7}, {5.71, 6}, {5.83, 6}, {4.76, 5}, {4.86, 5}, {1.54, 1.7}, {1.57, 1.7}};
constexpr double kMaxOffset = 1.2;     // MHz: how far off the channel's centre the radio may be tuned
constexpr double kMinStep = 6.0;       // dB: an edge is at least this high

} // namespace

// Every channel has two sharp edges a known distance apart, with nothing just outside them. The dips an echo makes inside the band have an
// edge too, but the level comes back a little further on, and two of them are rarely a channel's width apart. So the known widths are tried at
// every place, and the one whose lower edge step is the highest wins. (Walking outwards until the level drops took the dips for the edges.)
BandwidthEstimate BandwidthDetector::estimate() const {
    BandwidthEstimate e;
    const size_t n = sum_.size();
    if (frames_ < 4 || n < 256) return e;
    const double nyq = fsMhz_ * 0.5;
    std::vector<double> pre(n + 1, 0.0);
    for (size_t i = 0; i < n; i++) pre[i + 1] = pre[i] + sum_[i];
    // the mean power over [f0, f1) MHz, in dB; NAN when less than half of it is inside the capture
    auto level = [&](double f0, double f1) {
        const double want = f1 - f0;
        f0 = std::max(f0, -nyq); f1 = std::min(f1, nyq);
        if (f1 - f0 < 0.5 * want) return (double)NAN;
        const size_t a = (size_t)std::max(0.0, std::floor((f0 / fsMhz_ + 0.5) * n)), b = std::min(n, std::max(a + 1, (size_t)std::ceil((f1 / fsMhz_ + 0.5) * n)));
        return 10.0 * std::log10(std::max(1e-14, (pre[b] - pre[a]) / (double)(b - a) / frames_));
    };

    // is there any shape at all: the high end of the middle against the quietest part (other channels may fill the rest)
    constexpr double kSlice = 0.1;
    std::vector<double> centre, all;
    for (double f = -nyq; f + kSlice <= nyq; f += kSlice) {
        const double v = level(f, f + kSlice), m = std::fabs(f + kSlice / 2);
        all.push_back(v);
        if (m < std::min(0.3 * nyq, 2.0) && m > 0.15) centre.push_back(v);
    }
    if (centre.size() < 4 || all.size() < 10) return e;
    std::sort(centre.begin(), centre.end());
    std::sort(all.begin(), all.end());
    const double top = centre[(size_t)(centre.size() * 0.85)];
    e.snrDb = top - all[all.size() / 20];
    if (e.snrDb < 8.0) { e.noFloor = true; return e; }

    // one edge at f, the band on the side dir: the step from the highest level just outside it to the level just inside
    auto step = [&](double f, double dir) {
        auto strip = [&](double a, double b) { return dir > 0 ? level(f + a, f + b) : level(f - b, f - a); };
        const double in = strip(0.03, 0.15);
        double out = -1e9;
        for (double a : {0.04, 0.12, 0.20, 0.28}) {   // outside: it must stay down, or this is a dip
            const double v = strip(-a - 0.08, -a);
            if (std::isfinite(v)) out = std::max(out, v);
        }
        return !std::isfinite(in) || out < -1e8 ? -1e9 : in - out;
    };
    double best = kMinStep;
    for (const Shape& s : kShapes) {
        for (double off = -kMaxOffset; off <= kMaxOffset + 1e-9; off += 0.02) {
            const double lo = off - s.occ / 2, hi = off + s.occ / 2;
            if (lo < -nyq || hi > nyq) continue;
            const double w = std::min(step(lo, +1), step(hi, -1));
            if (w <= best) continue;
            // the band between the edges is filled: only narrow parts of it may be down at the level outside
            const double outside = std::max(level(lo - 0.12, lo - 0.04), level(hi + 0.04, hi + 0.12));
            int up = 0, cnt = 0;
            for (double f = lo; f + kSlice <= hi; f += kSlice) { cnt++; up += level(f, f + kSlice) > (std::isfinite(outside) ? outside : -1e9) + 3.0; }
            if (up * 10 < cnt * 7) continue;
            best = w;
            e.valid = true; e.occupiedMhz = s.occ; e.bwMhz = s.bw;
        }
    }
    return e;
}

} // namespace dect2
