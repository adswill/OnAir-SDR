// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The loops of the DVB-T receiver's channel estimate (core/src/dvbt/dvbt_simd.h) against plain code in double precision, on random and on extreme
// input, at every length around the vector widths; and the pilot filters, of which only one half is solved, against a direct solution of all.
#include "../../core/src/dvbt/dvbt_simd.h"
#include "dect2/common/stable_random.h"
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>
using namespace dect2::dvbt;
using cd = std::complex<double>;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 20) { printf("FAIL: " __VA_ARGS__); printf("\n"); } } } while (0)

static std::mt19937 rng(11);
static dect2::normal_distribution<float> nd(0, 1);
static const int kSizes[] = {1, 7, 8, 9, 15, 16, 17, 31, 33, 45, 143, 177, 568, 2273};
// kind 0: noise of power 1; 1: levels from 1e-12 to 1e12, one value to the next; 2: mostly zeros
static std::vector<float> values(int n, int kind) {
    std::vector<float> v((size_t)n);
    for (float& x : v) { x = nd(rng); if (kind == 1) x *= std::pow(10.f, (float)(rng() % 25) - 12.f); if (kind == 2 && rng() % 8) x = 0; }
    return v;
}
// what single precision may lose in a sum of terms of this total size
static bool same(double got, double want, double size, int terms) { return std::fabs(got - want) <= 1.2e-7 * (terms + 4) * size + 1e-37; }

static void filters() {
    for (int kind = 0; kind < 3; kind++) for (int n : kSizes) for (int taps : {1, 3, 12, 32}) {
        const std::vector<float> xr = values(n + taps, kind), xi = values(n + taps, kind), w = values(2 * taps, kind == 1 ? 0 : kind);
        std::vector<float> yr((size_t)n + 1, 77.f), yi((size_t)n + 1, 77.f);
        firRow(xr.data(), xi.data(), w.data(), taps, yr.data(), yi.data(), n);
        for (int m = 0; m < n; m++) {
            cd s = 0; double size = 0;
            for (int i = 0; i < taps; i++) { const cd a(xr[(size_t)(m + i)], xi[(size_t)(m + i)]), b(w[(size_t)(2 * i)], w[(size_t)(2 * i + 1)]); s += a * b; size += (std::fabs(a.real()) + std::fabs(a.imag())) * (std::fabs(b.real()) + std::fabs(b.imag())); }
            CHECK(same(yr[(size_t)m], s.real(), size, 2 * taps) && same(yi[(size_t)m], s.imag(), size, 2 * taps), "firRow kind %d n %d taps %d at %d: %g %g, not %g %g", kind, n, taps, m, yr[(size_t)m], yi[(size_t)m], s.real(), s.imag());
        }
        CHECK(yr[(size_t)n] == 77.f && yi[(size_t)n] == 77.f, "firRow n %d writes past its end", n);
        // the same taps over rows
        std::vector<std::vector<float>> rr, ri; std::vector<const float*> pr, pi;
        for (int i = 0; i < taps; i++) { rr.push_back(values(n, kind)); ri.push_back(values(n, kind)); }
        for (int i = 0; i < taps; i++) { pr.push_back(rr[(size_t)i].data()); pi.push_back(ri[(size_t)i].data()); }
        rowSum(pr.data(), pi.data(), w.data(), taps, yr.data(), yi.data(), n);
        for (int m = 0; m < n; m++) {
            cd s = 0; double size = 0;
            for (int i = 0; i < taps; i++) { const cd a(pr[(size_t)i][m], pi[(size_t)i][m]), b(w[(size_t)(2 * i)], w[(size_t)(2 * i + 1)]); s += a * b; size += (std::fabs(a.real()) + std::fabs(a.imag())) * (std::fabs(b.real()) + std::fabs(b.imag())); }
            CHECK(same(yr[(size_t)m], s.real(), size, 2 * taps) && same(yi[(size_t)m], s.imag(), size, 2 * taps), "rowSum kind %d n %d rows %d at %d: %g %g, not %g %g", kind, n, taps, m, yr[(size_t)m], yi[(size_t)m], s.real(), s.imag());
        }
        CHECK(yr[(size_t)n] == 77.f && yi[(size_t)n] == 77.f, "rowSum n %d writes past its end", n);
    }
}

static void sums() {
    for (int kind = 0; kind < 3; kind++) for (int n : kSizes) {
        const std::vector<float> x = values(2 * n, kind), y = values(2 * n, kind == 1 ? 0 : kind);
        cd s = 0; double size = 0, t = 0, ts = 0; float o[2];
        for (int i = 0; i < n; i++) { const cd a(x[(size_t)i], x[(size_t)(n + i)]), b(y[(size_t)i], y[(size_t)(n + i)]); s += a * std::conj(b); size += (std::fabs(a.real()) + std::fabs(a.imag())) * (std::fabs(b.real()) + std::fabs(b.imag())); }
        rowCorr(x.data(), y.data(), n, o);
        CHECK(same(o[0], s.real(), size, 2 * n) && same(o[1], s.imag(), size, 2 * n), "rowCorr kind %d n %d: %g %g, not %g %g", kind, n, o[0], o[1], s.real(), s.imag());
        const std::vector<double> a(x.begin(), x.end()), b(y.begin(), y.end());
        for (int i = 0; i < 2 * n; i++) { t += a[(size_t)i] * b[(size_t)i]; ts += std::fabs(a[(size_t)i] * b[(size_t)i]); }
        CHECK(std::fabs(dotRow(a.data(), b.data(), 2 * n) - t) <= 1e-12 * ts, "dotRow kind %d n %d", kind, 2 * n);
    }
}

// 60 symbols with changing data carriers, a deep notch, an interferer and values that are not numbers
static void cells(bool watch, int n) {
    struct Slow { double p = 0, q = 0; int n = 0; };
    std::vector<Slow> ref((size_t)n); std::vector<float> pp((size_t)n, 0.f), pq = pp, cnt = pp, eq((size_t)(2 * n)), n0 = pp; int raised = 0;
    for (int l = 0; l < 60; l++) {
        std::vector<float> h = values(2 * n, 0), y = values(2 * n, 0), he = values(n, 0), data((size_t)n);
        const float s2 = 0.01f;
        for (int k = 0; k < n; k++) {
            const size_t i = (size_t)k;
            he[i] = 0.001f * std::fabs(he[i]); data[i] = (k + 3 * l) % 12 ? 1.f : 0.f;
            if (k % 40 == 5) h[2 * i] = h[2 * i + 1] = 0;
            const cd s = cd(h[2 * i], h[2 * i + 1]) * cd(rng() & 1 ? 0.7 : -0.7, rng() & 1 ? 0.7 : -0.7);
            y[2 * i] = (float)s.real() + 0.07f * y[2 * i]; y[2 * i + 1] = (float)s.imag() + 0.07f * y[2 * i + 1];
            if (k % 40 == 11) y[2 * i] += 3.f;
            if (k % 40 == 17 && l == 30) y[2 * i] = 1e15f;
        }
        equaliseRow({y.data(), h.data(), he.data(), data.data(), pp.data(), pq.data(), cnt.data(), eq.data(), n0.data()}, s2, watch, n);
        for (int k = 0; k < n; k++) {
            const size_t i = (size_t)k; if (data[i] == 0) continue;   // the cells of the other carriers are not used
            const cd H(h[2 * i], h[2 * i + 1]), Y(y[2 * i], y[2 * i + 1]); const double h2 = std::max(1e-9, std::norm(H)); const cd e = Y * std::conj(H) / h2;
            double v = (0.5 * s2 + 0.5 * he[i]) / h2;
            if (watch) {
                Slow& r = ref[i]; const double q = std::norm(H) + s2 + he[i], a = std::max(1.0 / 32, 1.0 / ++r.n);
                r.p += a * (std::min(std::norm(Y), 40 * q) - r.p); r.q += a * (q - r.q);
                if (std::fabs(r.p / r.q - 1.6) < 1e-4) continue;   // (on the edge: either is right)
                if (r.n >= 24 && r.p > 1.6 * r.q) { v += 0.5 * (r.p - r.q) / h2; raised++; }
                CHECK(cnt[i] == (float)r.n, "carrier %d counts %g symbols, not %d", k, cnt[i], r.n);
            }
            CHECK(std::abs(cd(eq[2 * i], eq[2 * i + 1]) - e) <= 2e-6 * std::abs(Y) * std::abs(H) / h2 + 1e-30, "cell %d of symbol %d: %g %g, not %g %g", k, l, eq[2 * i], eq[2 * i + 1], e.real(), e.imag());
            CHECK(std::fabs(n0[i] - v) <= 2e-5 * v, "noise of cell %d of symbol %d: %g, not %g (watch %d)", k, l, n0[i], v, watch);
        }
    }
    CHECK(!watch || n < 45 || raised > 30, "the interferer raised the noise %d times", raised);
    // not a number received: neither the averages nor the noise may keep it
    if (watch) {
        std::vector<float> h((size_t)(2 * n), 1.f), y((size_t)(2 * n), std::numeric_limits<float>::quiet_NaN()), he((size_t)n, 0.f), data((size_t)n, 1.f);
        equaliseRow({y.data(), h.data(), he.data(), data.data(), pp.data(), pq.data(), cnt.data(), eq.data(), n0.data()}, 0.01f, true, n);
        for (int k = 0; k < n; k++) CHECK(std::isfinite(pp[(size_t)k]) && std::isfinite(pq[(size_t)k]) && std::isfinite(n0[(size_t)k]), "carrier %d keeps a value that is not a number", k);
    }
}

// Every position's filter by elimination with pivoting of the whole matrix
static void pilotFilters() {
    constexpr int T = 32, P = 3 * T - 2;
    const struct { const char* name; double d1, d2, a2, ridge; } kinds[] = {{"one path", 40, 0, 0, 0.01}, {"0 dB echo at 0.98 of the guard", 0, 2007, 1, 0.003}, {"0 dB echo past the guard, little noise", -30, 2200, 1, 1e-4}, {"noise as strong as the signal", 300, 900, 0.3, 1}};
    PilotFilters<T> f; std::vector<std::complex<float>> w; std::vector<float> err;
    for (const auto& c : kinds) {
        std::vector<cd> r((size_t)(3 * T));
        for (int m = 0; m < 3 * T; m++) { const double a = 0.01 * m; r[(size_t)m] = std::polar(1.0, -2 * M_PI * m * c.d1 / 8192) + c.a2 * std::polar(1.0, -2 * M_PI * m * c.d2 / 8192) + 1e-3 * (m ? std::sin(a) / a : 1.0); }
        auto R = [&](int m) { return m >= 0 ? r[(size_t)m] : std::conj(r[(size_t)-m]); };
        f.build(r.data(), c.ridge, w, err);
        CHECK((int)w.size() == P * T && (int)err.size() == P, "%s: sizes", c.name);
        std::vector<std::vector<cd>> A(T, std::vector<cd>((size_t)(T + P)));
        for (int i = 0; i < T; i++) { for (int j = 0; j < T; j++) A[(size_t)i][(size_t)j] = R(3 * (i - j)) + (i == j ? c.ridge : 0.0); for (int p = 0; p < P; p++) A[(size_t)i][(size_t)(T + p)] = R(3 * i - p); }
        for (int j = 0; j < T; j++) {
            int b = j; for (int i = j + 1; i < T; i++) if (std::abs(A[(size_t)i][(size_t)j]) > std::abs(A[(size_t)b][(size_t)j])) b = i;
            std::swap(A[(size_t)j], A[(size_t)b]);
            for (int i = 0; i < T; i++) if (i != j) { const cd q = A[(size_t)i][(size_t)j] / A[(size_t)j][(size_t)j]; for (int k = j; k < T + P; k++) A[(size_t)i][(size_t)k] -= q * A[(size_t)j][(size_t)k]; }
        }
        double worst = 0, worstE = 0;
        for (int p = 0; p < P; p++) {
            double e = r[0].real();
            for (int i = 0; i < T; i++) {
                const cd x = A[(size_t)i][(size_t)(T + p)] / A[(size_t)i][(size_t)i]; e -= (std::conj(R(3 * i - p)) * x).real();
                const std::complex<float> g = w[(size_t)(p * T + i)]; worst = std::max(worst, std::abs(cd(g.real(), g.imag()) - std::conj(x)));
            }
            worstE = std::max(worstE, std::fabs(err[(size_t)p] - e));
        }
        printf("%-40s filters within %.1e, error variance within %.1e\n", c.name, worst, worstE);
        CHECK(worst < 1e-6 && worstE < 1e-6, "%s: filters off by %.1e, error variance by %.1e", c.name, worst, worstE);
    }
}

int main() {
    filters();
    sums();
    for (int n : kSizes) { cells(false, n); cells(true, n); }
    pilotFilters();
    printf(fails ? "DVB-T kernel tests FAILED (%d)\n" : "DVB-T kernel tests passed\n", fails);
    return fails ? 1 : 0;
}
