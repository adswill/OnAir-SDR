// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Even motion for the main waterfall and the spectrum trace, drawn 60 times a second from spectra that arrive about 30 times a second at
// uneven moments. No ImGui, no App (tests/app/test_wf_scroll.cpp).
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace wfscroll {

// The sub-row position measured from the newest row alone (rows further apart than kSlowDt): 0 when it comes, 1 when the next one is due.
inline double sinceRow(double now, double pushT, double rowDt) { return pushT > 0 ? std::min(1.0, std::max(0.0, (now - pushT) / rowDt)) : 0; }

// How far the picture has slid, counted in rows. `line` follows the rows that came (a phase and a rate correction, both small); the picture
// runs `lag` rows behind it: half a row, or as much more as the late rows need, so that it does not have to wait for one.
struct Clock {
    static constexpr double kSlowDt = 0.2, kGap = 0.25;   // seconds: rows slower than this keep sinceRow(); a longer gap starts again
    static constexpr double kMinLag = 0.5, kMaxLag = 2.5; // rows
    double pos = 0, line = 0, trim = 0, lag = kMinLag;
    double lastT = 0, rowT = 0, dt = 0;
    long long rows = 0;
    int filled = 0;
    bool on = false;

    void reset() { on = false; }

    // The part of a row the picture has slid past the newest one: at most 1 (the place of the next row); negative: the newest row is still
    // coming in at the top. Called for every frame drawn. newRows / newFilled: rows written since the start and kept (Waterfall).
    // batch: rows that come together (fast rows), the measure for the lag and the corrections; most: the longest lag allowed (rows).
    double frac(double now, long long newRows, int newFilled, double rowDt, double pushT, double batch = 1, double most = kMaxLag) {
        if (!(rowDt > 0) || rowDt > kSlowDt) { on = false; return sinceRow(now, pushT, rowDt > 0 ? rowDt : 1.0); }
        const long long came = newRows - rows;
        if (!on || came < 0 || (double)came > 8 * batch || newFilled < filled || now < lastT || now - lastT > kGap || rowDt > 1.5 * dt || dt > 1.5 * rowDt) {
            trim = 0; lag = std::min(most, kMinLag * batch);
            line = (double)newRows; pos = line - lag; rowT = now; on = true;
        } else {
            const double d = now - lastT, rate = (1 + trim) / rowDt;
            pos += d * rate * (1 + std::max(-0.08, std::min(0.08, 0.1 * (line - lag - pos) / batch)));   // both as they were in the last frame
            line += d * rate;
            pos = std::min(pos, (double)newRows + 1);
            if (came > 0) {
                if (now - rowT > std::max(kGap, 4 * rowDt * batch)) {   // the rows had stopped: straight to the new one
                    line = (double)newRows; pos = std::max(pos, line - lag);
                } else {
                    const double late = line - d * rate - (double)(rows + 1), err = (double)newRows - line;   // late: in the last frame without it
                    lag = std::min(most, std::max({kMinLag * batch, late + 0.2 * batch, lag - 0.0002 * (lag - kMinLag * batch)}));
                    line += 0.04 * err;
                    trim = std::max(-0.08, std::min(0.08, trim + 0.0008 * err / batch));
                }
                rowT = now;
            }
        }
        lastT = now; rows = newRows; filled = newFilled; dt = rowDt;
        return pos - (double)rows;
    }
};

// The trace between the last two spectra: the drawn line (a point per pixel column, so the cost does not grow with the FFT) moves from
// where it was to the new spectrum in the time spectra are apart. Only for the picture: readouts and markers use x and to.
struct TraceBlend {
    using Key = std::array<double, 11>;   // everything the points depend on besides the spectrum: a change (retune, zoom, size) snaps
    Key key{};
    uint64_t seq = 0;
    std::vector<double> x, to;            // the newest spectrum's points
    double t0 = -1, every = 1.0 / 30;

    bool holds(const Key& k, uint64_t s) const { return !to.empty() && s == seq && k == key; }
    void clear() { to.clear(); from.clear(); }
    void take(const std::vector<double>& nx, const std::vector<double>& ny, const Key& k, uint64_t s, double now) {
        const double gap = now - t0;
        if (!to.empty() && k == key && ny.size() == to.size() && gap >= 0 && gap < 0.25) {
            from = shown(now);
            every += 0.1 * (std::max(1.0 / 120, std::min(0.1, gap)) - every);
        } else from.clear();
        x = nx; to = ny; key = k; seq = s; t0 = now;
    }
    const std::vector<double>& shown(double now) {
        const double p = (now - t0) / every;
        if (from.size() != to.size() || p >= 1) return to;
        const double w = std::max(0.0, p);
        out.resize(to.size());
        for (size_t i = 0; i < to.size(); i++) out[i] = std::isfinite(from[i]) ? from[i] + (to[i] - from[i]) * w : to[i];
        return out;
    }

private:
    std::vector<double> from, out;
};

}   // namespace wfscroll
