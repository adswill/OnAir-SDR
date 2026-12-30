// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where the FFT window of an OFDM receiver belongs when the signal arrives over several paths (ISDB-T, DVB-SH; the DVB-T receiver places its
// window the same way). The peak of the cyclic-prefix correlation is the wrong place under strong echoes: with two equal paths it stands on
// either of them or anywhere between, and an echo that arrives before the strongest path is not seen at all; the window then takes in a part
// of the neighbouring symbol. The impulse response of the scattered pilots shows every path, but only modulo a third of the symbol (a pilot on
// every third carrier). The shape of the cyclic-prefix correlation, which is the impulse response smeared by a triangle of the guard interval,
// tells which of the possible orders is the real one. The window then goes where the least power falls outside the guard interval.
#pragma once
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2::ofdm {

class EchoWindow {
public:
    void reset(int N, int G) { N_ = N; G_ = G; foldN_ = 0; looks_ = 0; fold_.clear(); pdp_.clear(); anchored_ = false; }
    // Samples were lost or the symbol clock jumped: what was averaged belongs to another timing
    void restart() { foldN_ = 0; looks_ = 0; }
    bool anchored() const { return anchored_; }

    // x: the symbol's samples from its start (guard interval first), N + G + N of them; s: its absolute sample number
    void foldPrefix(const cf32* x, int64_t s) {
        const int P = N_ + G_;
        if ((int)fold_.size() != P || foldN_ == 0) { fold_.assign((size_t)P, cf32(0, 0)); foldN_ = 0; }
        foldN_++;
        const float a = 1.f / (float)std::min(foldN_, 64);
        int64_t ph = s % P; if (ph < 0) ph += P;
        for (int i = 0; i < P; i++) {
            const float ar = x[i].real(), ai = x[i].imag(), br = x[i + N_].real(), bi = x[i + N_].imag();
            cf32& f = fold_[(size_t)(ph + i >= P ? ph + i - P : ph + i)];
            f += a * (cf32(ar * br + ai * bi, ai * br - ar * bi) - f);
        }
    }

    // grid: the channel at every third carrier (M points)
    void addGrid(const cf32* grid, int M) {
        const int L = N_ / 2;   // over pilots three carriers apart: bins of 2/3 sample
        if (len_ != L) { fft_ = std::make_unique<Fft>(L); len_ = L; }
        if (M > L) return;
        buf_.assign((size_t)L, cf32(0, 0));
        double w2 = 0;
        for (int n = 0; n < M; n++) { const float w = 0.5f - 0.5f * (float)std::cos(2 * M_PI * (n + 0.5) / M); buf_[(size_t)n] = grid[n] * w; w2 += w * w; }
        fft_->inverse(buf_.data());
        if ((int)pdp_.size() != L || looks_ == 0) { pdp_.assign((size_t)L, 0.0); looks_ = 0; }
        const double a = std::max(0.25, 1.0 / (looks_ + 1)), sc = 1.0 / (w2 * L);
        for (int i = 0; i < L; i++) pdp_[(size_t)i] += a * (std::norm(buf_[(size_t)i]) * sc - pdp_[(size_t)i]);
        looks_++;
        std::vector<double> t(pdp_);
        std::nth_element(t.begin(), t.begin() + L / 4, t.end());
        noise_ = t[(size_t)L / 4] / (looks_ < 2 ? 0.288 : 0.6);   // the quartile of exponential / averaged taps -> their mean
    }

    // now: the absolute start of the symbol the window now follows; offs: a path that starts `d` samples after `now` has the delay d + offs in
    // the grid. On success: move = samples the window should move, lo .. hi = the delays of the paths in the grid.
    bool place(int64_t now, double offs, int& move, double& lo, double& hi) {
        move = 0;
        if (looks_ == 0 || foldN_ < 4) return false;
        const int L = len_, P = N_ + G_; const double bin = N_ / 3.0 / L, U = N_ / 3.0;
        int pk = 0; for (int i = 1; i < L; i++) if (pdp_[(size_t)i] > pdp_[(size_t)pk]) pk = i;
        const double peak = pdp_[(size_t)pk], thr = std::max(4 * noise_, peak * 1e-3);
        if (peak < 12 * noise_) return false;
        std::vector<int> on; for (int i = 0; i < L; i++) if (pdp_[(size_t)i] > thr) on.push_back(i);
        if (on.empty() || on.size() > 2500) return false;
        const double turns = U * std::round((offs - pk * bin) / U), rel = offs - turns;   // the grid's delays repeat every U samples
        // where the circle of delays can be cut: before a path that follows a gap
        std::vector<std::pair<int, int>> cuts;
        for (size_t i = 0; i < on.size(); i++) { const int prev = i ? on[i - 1] : on.back() - L; if ((on[i] - prev) * bin > std::min(48.0, U / 16)) cuts.push_back({on[i] - prev, (int)i}); }
        if (cuts.empty()) return false;
        std::sort(cuts.rbegin(), cuts.rend()); if (cuts.size() > 10) cuts.resize(10);
        const int64_t off = ((now % P) + P) % P;
        std::vector<double> fr((size_t)P), fi((size_t)P), cr, ci;
        for (int i = 0; i < P; i++) { fr[(size_t)i] = fold_[(size_t)i].real(); fi[(size_t)i] = fold_[(size_t)i].imag(); }
        boxSum(fr, cr, G_); boxSum(fi, ci, G_);
        int cm = 0; double cb = 0;
        for (int i = 0; i < P; i++) { const double v = cr[(size_t)i] * cr[(size_t)i] + ci[(size_t)i] * ci[(size_t)i]; if (v > cb) { cb = v; cm = i; } }
        if (cb <= 0) return false;
        const double ur = cr[(size_t)cm] / std::sqrt(cb), ui = ci[(size_t)cm] / std::sqrt(cb);
        for (int i = 0; i < P; i++) cr[(size_t)i] = cr[(size_t)i] * ur + ci[(size_t)i] * ui;
        struct Arr { double score, a; int first, m; };
        std::vector<Arr> arr; std::vector<double> imp((size_t)P), b1, tri;
        // the correlation an arrangement of the paths predicts, up to a shift: triangles of half-width G
        auto smear = [&](int first, double shift, double gain, std::vector<double>& out) {
            std::fill(imp.begin(), imp.end(), 0.0);
            for (int i : on) { int64_t x = ((int64_t)std::lround((i < first ? i + L : i) * bin + shift) + off + (G_ - 1)) % P; if (x < 0) x += P; imp[(size_t)x] += pdp_[(size_t)i] * gain; }
            boxSum(imp, b1, G_); boxSum(b1, out, G_);
        };
        for (const auto& c : cuts) for (int m = -2; m <= 2; m++) {
            const int first = on[(size_t)c.second];
            smear(first, m * U - rel, 1, tri);
            double mp = 0, pp = 0; for (int x = 0; x < P; x++) { mp += cr[(size_t)x] * tri[(size_t)x]; pp += tri[(size_t)x] * tri[(size_t)x]; }
            arr.push_back({mp > 0 ? mp * mp / pp : 0, mp > 0 ? mp / pp : 0, first, m});
        }
        const Arr top = *std::max_element(arr.begin(), arr.end(), [](const Arr& a, const Arr& b) { return a.score < b.score; });
        if (top.score <= 0) return false;
        // Where the correlation cannot tell two arrangements apart (a weak path beside the cut), the one that fits the guard interval better is taken
        auto spill = [&](const Arr& q) {
            double b = 1e300; std::vector<std::pair<double, double>> p;
            for (int i : on) p.push_back({(i < q.first ? i + L : i) * bin, pdp_[(size_t)i]});
            std::sort(p.begin(), p.end());
            for (int k = 0; k <= 100; k++) { const double w = p.front().first - G_ + (p.back().first - p.front().first + G_) * k / 100; double c = 0; for (auto& t : p) { const double z = t.first - w; c += z < 0 ? -t.second * z : z > G_ ? t.second * (z - G_) : 0; } b = std::min(b, c); }
            return b;
        };
        Arr best = top;
        double etot = 0; for (double v : cr) etot += v * v;
        std::vector<double> t0, t1; smear(top.first, top.m * U - rel, top.a, t0);
        const double res = std::max(0.0, etot - top.score) / P; double least = spill(top); const double same = least;
        if (least > 0) for (const Arr& q : arr) if (q.score > 0.98 * top.score && (q.first != top.first || q.m != top.m)) {
            smear(q.first, q.m * U - rel, q.a, t1);
            double dd = 0; for (int x = 0; x < P; x++) dd += (t1[(size_t)x] - t0[(size_t)x]) * (t1[(size_t)x] - t0[(size_t)x]);
            if (top.score - q.score > 6 * std::sqrt(res * G_ * dd) + 2e-5 * etot) continue;
            const double c = spill(q); if (c < 0.7 * least && c < 0.7 * same) { least = c; best = q; }
        }
        // the paths (delay in the grid, power) and the window with the least power outside the guard interval
        std::vector<std::pair<double, double>> paths; double tot = 0;
        for (int i : on) { paths.push_back({(i < best.first ? i + L : i) * bin + best.m * U + turns, std::max(0.0, pdp_[(size_t)i] - noise_)}); tot += paths.back().second; }
        std::sort(paths.begin(), paths.end());
        lo = paths.front().first; hi = paths.back().first;
        auto cost = [&](double q) { double c = 0; for (auto& t : paths) { const double r = t.first - q; if (r < 0) c -= t.second * r; else if (r > G_) c += t.second * (r - G_); } return c; };
        const double a0 = lo - G_ - 8, a1 = hi + 8; constexpr int Q = 400;
        double least2 = 1e300, at = a0; for (int i = 0; i <= Q; i++) { const double q = a0 + i * (a1 - a0) / Q, c = cost(q); if (c < least2) { least2 = c; at = q; } }
        const double tol = least2 + tot * 0.3; double wl = at, wh = at;
        while (wl > a0 && cost(wl - 1) <= tol) wl -= 1;
        while (wh < a1 && cost(wh + 1) <= tol) wh += 1;
        const double target = wh - std::min(0.5 * (wh - wl), std::max(12.0, G_ / 8.0));   // the grid delay a path at the start of the guard interval has
        const int delta = (int)std::lround(target - offs); const double cur = cost(offs);
        const bool go = !anchored_ ? std::abs(delta) >= 2 : ((cur > least2 + tot * 0.5 && std::abs(delta) >= 2) || std::abs(delta) > std::max(64, G_ / 4));
        anchored_ = true;
        if (go) move = delta;
        return true;
    }

private:
    static void boxSum(const std::vector<double>& in, std::vector<double>& out, int g) {   // out[x] = sum in[x .. x + g - 1], circular
        const int P = (int)in.size(); out.resize((size_t)P); double a = 0;
        for (int i = 0; i < g; i++) a += in[(size_t)i];
        for (int x = 0; x < P; x++) { out[(size_t)x] = a; a += in[(size_t)((x + g) % P)] - in[(size_t)x]; }
    }
    int N_ = 0, G_ = 0, foldN_ = 0, looks_ = 0, len_ = 0;
    bool anchored_ = false;
    double noise_ = 0;
    std::vector<cf32> fold_, buf_;
    std::vector<double> pdp_;
    std::unique_ptr<Fft> fft_;
};

}  // namespace dect2::ofdm
