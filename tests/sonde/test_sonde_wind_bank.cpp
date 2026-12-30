// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Landing predictor 5.5: the wind bank (winds shared between sondes) and the prediction hooks that came with it: the nominal path with
// heights and times, the probability areas and the spread scale. Generated flights, fixed seeds; no network.
#include "dect2/sonde/sonde_land_area.h"
#include "dect2/sonde/sonde_predict.h"
#include "dect2/sonde/sonde_wind_bank.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include "../common/test_util.h"
using namespace dect2;
using namespace dect2::sondepred;

namespace {
const double kD = 3.14159265358979323846 / 180, kR = 6371000.0, kLat0 = 47.0, kLon0 = 8.0, kT0 = 1.7e9;
void ll(double e, double n, double& la, double& lo) { la = kLat0 + n / kR / kD; lo = kLon0 + e / (kR * std::cos(kLat0 * kD)) / kD; }
double dist(double la, double lo, double la2, double lo2) { return std::hypot((lo - lo2) * kD * kR * std::cos(la2 * kD), (la - la2) * kD * kR); }

// one layer of 200 m (firstLayer 25: 5000..5200 m, centre 5100 m)
LayerWinds one(double ve, double vn, double sigma, double tMid, double lat, double lon, int firstLayer = 25) {
    LayerWinds w; w.layerM = 200; w.firstLayer = firstLayer;
    WindLayer l; l.ok = true; l.ve = ve; l.vn = vn; l.sigma = sigma; l.tMid = tMid; l.latMid = lat; l.lonMid = lon; l.n = 10;
    w.layers.push_back(l);
    return w;
}

// truth: 10 m/s east above 4 km, 10 m/s west below
double truthE(double h) { return h > 4000 ? 10.0 : -10.0; }

struct Flight { SondeLandTracker tr; double landLat = 0, landLon = 0; };
// first heard at 8 km on the way down, last heard at 5 km; the truth goes on to the ground (0 m)
Flight descentOnly(unsigned seed) {
    Flight F; std::mt19937 g(seed); std::normal_distribution<double> N(0, 1);
    double e = 0, n = 0, h = 8000, t = kT0;
    const double K = 5.0, dt = 1.0;
    while (h > 0) {
        if (h >= 5000) { double la, lo; ll(e + 2 * N(g), n + 2 * N(g), la, lo); F.tr.addFix(t, la, lo, h + 3 * N(g)); }
        const double v = K * std::sqrt(isaDensity(0) / isaDensity(h));
        e += truthE(h) * dt; h -= v * dt; t += dt;
    }
    ll(e, n, F.landLat, F.landLon);
    return F;
}
LayerWinds truthLayers(double tMid, double lat, double lon) {
    LayerWinds w; w.layerM = 200; w.firstLayer = 0;
    for (int i = 0; i < 200; i++) {
        WindLayer l; l.ok = true; l.ve = truthE((i + 0.5) * 200); l.vn = 0; l.sigma = 0.5; l.tMid = tMid; l.latMid = lat; l.lonMid = lon; l.n = 10;
        w.layers.push_back(l);
    }
    return w;
}
}  // namespace

int main() {
    const double T = 1.75e9, lat = 47.0, lon = 8.0;
    double ve, vn, sg;
    // ---- put + at: two serials with equal errors are averaged
    {
        WindBank b;
        b.put("A", one(4, 1, 1, T, lat, lon), LayerWinds());
        b.put("B", LayerWinds(), one(2, -1, 1, T, lat, lon));
        CHECK(b.serials() == 2, "two serials");
        CHECK(b.at(5100, T + 3600, lat, lon, "", 1.0, 2.0, ve, vn, sg), "blend found");
        CHECK(std::fabs(ve - 3) < 1e-6 && std::fabs(vn) < 1e-6, "blend %.4f %.4f", ve, vn);
        CHECK(std::fabs(sg - 1.0) < 1e-6, "blend sigma %.4f (sqrt((1 + 1) / 2) = 1)", sg);
        // a sharper layer pulls the blend: sigma 0.5 against 1 gives weights 4 : 1
        b.put("A", one(4, 1, 0.5, T, lat, lon), LayerWinds());
        CHECK(b.at(5100, T, lat, lon, "", 0, 0, ve, vn, sg) && std::fabs(ve - (4 * 4 + 2) / 5.0) < 1e-6, "weighted %.4f", ve);
        CHECK(b.at(5100 + 140, T, lat, lon, "", 0, 0, ve, vn, sg), "inside 150 m");
        CHECK(!b.at(5100 + 160, T, lat, lon, "", 0, 0, ve, vn, sg), "outside 150 m");
        // distance: 100 km away at 2 m/s per 100 km adds 2 m/s to the error
        double la2, lo2; ll(100000, 0, la2, lo2);
        WindBank d; d.put("A", one(4, 1, 1, T, lat, lon), LayerWinds());
        CHECK(d.at(5100, T, la2, lo2, "", 0, 2.0, ve, vn, sg) && std::fabs(sg - std::sqrt(1 + 4.0)) < 0.02, "distance sigma %.3f", sg);
    }
    // ---- age: 11 h counts, 13 h does not (before or after)
    {
        WindBank b; b.put("A", one(4, 1, 1, T, lat, lon), LayerWinds());
        CHECK(b.at(5100, T + 11 * 3600, lat, lon, "", 1, 2, ve, vn, sg), "11 h old");
        CHECK(!b.at(5100, T + 13 * 3600, lat, lon, "", 1, 2, ve, vn, sg), "13 h old");
        CHECK(!b.at(5100, T - 13 * 3600, lat, lon, "", 1, 2, ve, vn, sg), "13 h ahead");
    }
    // ---- the serial being predicted is left out
    {
        WindBank b; b.put("A", one(4, 1, 1, T, lat, lon), LayerWinds());
        CHECK(!b.at(5100, T, lat, lon, "A", 1, 2, ve, vn, sg), "except serial");
        b.put("B", one(2, 1, 1, T, lat, lon), LayerWinds());
        CHECK(b.at(5100, T, lat, lon, "A", 0, 0, ve, vn, sg) && std::fabs(ve - 2) < 1e-6, "only B: %.3f", ve);
    }
    // ---- 51 serials: the one whose newest layer is oldest goes
    {
        WindBank b;
        for (int i = 0; i < 51; i++) b.put("SN" + std::to_string(i), one(1, 1, 1, T + i * 60.0, lat, lon), LayerWinds());
        CHECK(b.serials() == 50, "50 kept: %zu", b.serials());
        const std::string s = b.save();
        CHECK(s.find("S SN0 ") == std::string::npos, "oldest dropped");
        CHECK(s.find("S SN50 ") != std::string::npos && s.find("S SN1 ") != std::string::npos, "others kept");
        // an existing serial put again is replaced, not added
        b.put("SN7", one(9, 9, 1, T + 7 * 60.0, lat, lon), LayerWinds());
        CHECK(b.serials() == 50, "replace keeps 50");
    }
    // ---- save / load
    {
        WindBank b;
        b.put("A", one(4.25, 1.5, 0.7, T, lat, lon), one(3, 2, 0.4, T + 900, lat + 0.1, lon + 0.2, 10));
        b.put("B", one(-2, 6, 1.1, T + 100, lat - 0.1, lon), LayerWinds());
        WindBank c;
        CHECK(c.load(b.save()), "load");
        CHECK(c.serials() == 2, "loaded %zu", c.serials());
        double ve2, vn2, sg2;
        const double hs[] = {5100.0, 2100.0};
        for (double h : hs) {
            const bool a = b.at(h, T + 1000, lat, lon, "", 1, 2, ve, vn, sg), a2 = c.at(h, T + 1000, lat, lon, "", 1, 2, ve2, vn2, sg2);
            CHECK(a == a2, "same answer at %.0f", h);
            if (a && a2) CHECK(std::fabs(ve - ve2) < 1e-3 && std::fabs(vn - vn2) < 1e-3 && std::fabs(sg - sg2) < 1e-3, "round trip at %.0f", h);
        }
        CHECK(!c.load("not a bank"), "garbage refused");
        CHECK(c.serials() == 0, "garbage leaves it empty");
        CHECK(!c.load(""), "empty text");
        b.forget();
        CHECK(b.serials() == 0 && !b.at(5100, T, lat, lon, "", 1, 2, ve, vn, sg), "forget");
    }
    // ---- a saved bank with bad lines: only the bad line is lost
    {
        WindBank b;
        b.put("A", one(4.25, 1.5, 0.7, T, lat, lon), LayerWinds());
        b.put("B", one(-2, 6, 1.1, T + 100, lat - 0.1, lon), LayerWinds());
        std::string s = b.save();
        // a second layer for A with a nan latitude, then a layer for C that is cut off mid-line at the end of the file
        s += "S C 2\n5100.0 3.0000 3.0000 0.5000 1700000100.000 47.000000 8.000000\n5300.0 1.0 2.0 0.5";
        const size_t at = s.find("S B ");
        s.insert(at, "S Z 1\n5100.0 9.0 9.0 1e-9 1700000100.0 nan 8.0\n");
        WindBank c;
        double ve2, vn2, sg2;
        CHECK(c.load(s), "load with bad lines");
        CHECK(c.serials() == 3, "the good serials load (A, B, C), got %zu", c.serials());
        CHECK(b.at(5100, T, lat, lon, "", 1, 2, ve, vn, sg) && c.at(5100, T, lat, lon, "", 1, 2, ve2, vn2, sg2) && std::fabs(ve - ve2) < 1e-3 && std::fabs(vn - vn2) < 1e-3,
              "the bad Z record does not change the answer (C is too old to count)");
        // put() refuses a layer with NaN or huge values; at() ignores a NaN time
        WindBank d;
        d.put("N", one(std::nan(""), 1, 1, T, lat, lon), LayerWinds());
        d.put("H", one(1e9, 1, 1, T, lat, lon), LayerWinds());
        d.put("S", one(1, 1, -1, T, lat, lon), LayerWinds());
        d.put("L", one(1, 1, 1, T, 1e30, lon), LayerWinds());
        CHECK(d.serials() == 0, "NaN, huge, negative sigma and 1e30 latitude are not stored (%zu)", d.serials());
        d.put("G", one(4, 1, 1, T, lat, lon), LayerWinds());
        CHECK(!d.at(5100, std::nan(""), lat, lon, "", 0, 0, ve, vn, sg), "NaN time gives no answer");
        CHECK(d.at(5100, T, lat, lon, "", 0, 0, ve, vn, sg) && std::fabs(ve - 4) < 1e-9, "the good layer is unaffected");
        // a nan in the middle of a saved bank must not let that layer dominate
        WindBank e;
        std::string t2 = "ONAIR-WINDBANK 1\nS G 1\n5100.0 4.0 1.0 1.0 1750000000.0 47.0 8.0\nS X 1\n5100.0 nan nan 0.0 1750000000.0 47.0 8.0\n";   // at T: inside the 12 h window
        CHECK(e.load(t2) && e.serials() == 1 && e.at(5100, T, lat, lon, "", 0, 0, ve, vn, sg) && std::fabs(ve - 4) < 1e-9, "a nan layer does not dominate");
    }
    // ---- layers with no time are not stored (a replayed sonde with no clock); the layers with one are
    {
        WindBank b;
        b.put("A", one(4, 1, 1, 0, lat, lon), LayerWinds());
        CHECK(b.serials() == 0, "tMid 0 not stored");
        b.put("B", one(4, 1, 1, T, lat, lon), one(5, 1, 1, 0, lat, lon, 30));
        CHECK(b.serials() == 1 && b.at(5100, T, lat, lon, "", 0, 0, ve, vn, sg), "the timed layer is kept");
        CHECK(!b.at(6100, 0, lat, lon, "", 0, 0, ve, vn, sg), "no layer at 6100");
        b.put("B", one(4, 1, 1, 0, lat, lon), LayerWinds());
        CHECK(b.serials() == 0, "a serial left with nothing is dropped");
        // times days old (a replayed recording): ages are against the asked time, not now
        WindBank r; r.put("A", one(4, 1, 1, 1.2e9, lat, lon), LayerWinds());
        CHECK(r.at(5100, 1.2e9 + 3600, lat, lon, "", 1, 2, ve, vn, sg), "old recording");
    }
    // ---- near the antimeridian the distance does not jump to 40000 km
    {
        WindBank b; b.put("A", one(4, 1, 1, T, 10, 179.99), LayerWinds());
        CHECK(b.at(5100, T, 10, -179.99, "", 0, 2.0, ve, vn, sg) && sg < 1.1, "across 180: sigma %.3f", sg);
    }

    // ---- speed and agreement with a plain scan: 50 serials x 200 layers
    {
        std::mt19937 g(99);
        std::uniform_real_distribution<double> U(0, 1);
        struct L { double h, ve, vn, sg, t, la, lo; };
        std::vector<L> all; WindBank big;
        for (int k = 0; k < 50; k++) {
            LayerWinds w; w.layerM = 200; w.firstLayer = 0;
            for (int i = 0; i < 200; i++) {
                WindLayer l; l.ok = true; l.ve = 20 * U(g) - 10; l.vn = 20 * U(g) - 10; l.sigma = 0.3 + U(g); l.tMid = T + 3600 * 20 * U(g) - 36000;
                l.latMid = lat + 0.5 * U(g); l.lonMid = lon + 0.5 * U(g); l.n = 10;
                w.layers.push_back(l);
                all.push_back({(i + 0.5) * 200, l.ve, l.vn, l.sigma, l.tMid, l.latMid, l.lonMid});
            }
            big.put("B" + std::to_string(k), w, LayerWinds());
        }
        CHECK(big.serials() == 50, "50 serials");
        int agree = 0, tried = 0;
        for (int q = 0; q < 30; q++) {
            const double h = 40000 * U(g), la = lat + 0.5 * U(g), lo = lon + 0.5 * U(g);
            double sw = 0, se = 0, sn = 0;
            for (const L& l : all) {
                if (std::fabs(l.h - h) > 150 || std::fabs(T - l.t) > WindBank::kMaxAgeS) continue;
                const double dkm = std::hypot((lo - l.lo) * kD * kR * std::cos(0.5 * (la + l.la) * kD), (la - l.la) * kD * kR) / 1000.0;
                const double s2 = l.sg * l.sg + std::pow(1.0 * std::fabs(T - l.t) / 3600.0, 2) + std::pow(2.0 * dkm / 100.0, 2);
                sw += 1 / s2; se += l.ve / s2; sn += l.vn / s2;
            }
            const bool got = big.at(h, T, la, lo, "", 1.0, 2.0, ve, vn, sg);
            tried++;
            if (got == (sw > 0) && (!got || (std::fabs(ve - se / sw) < 1e-9 && std::fabs(vn - sn / sw) < 1e-9 && std::fabs(sg - std::sqrt(1 / sw)) < 1e-9))) agree++;
        }
        CHECK(agree == tried, "plain scan agrees on %d of %d queries", agree, tried);
        double acc = 0, sec = 1e9;
        for (int part = 0; part < 10; part++) {      // the best of ten parts: the other tests on the machine take their share
        const auto t0 = std::chrono::steady_clock::now();
        for (int q = 0; q < 10000; q++) if (big.at(40000 * U(g), T, lat + 0.2, lon + 0.2, "B3", 1.0, 2.0, ve, vn, sg)) acc += ve;
        sec = std::min(sec, 10 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        }
        printf("100000 lookups in %.3f s (%.1f)\n", sec, acc);
        CHECK(sec < 2.0, "100000 lookups took %.2f s", sec);
    }
    // ---- the landing with and without another sonde's winds
    {
        const Flight F = descentOnly(7);
        SondePredictOpts o; o.members = 200;
        double la1, lo1; ll(20000, 0, la1, lo1);   // 20 km away, an hour earlier, with the true winds
        WindBank bank; bank.put("OTHER", truthLayers(kT0 - 3600, la1, lo1), LayerWinds());
        SondePredictEnv e0, e1;
        e1.bank = &bank; e1.serial = "MINE";
        const SondePrediction P0 = F.tr.predict(o, e0), P1 = F.tr.predict(o, e1);
        CHECK(P0.valid && P1.valid, "valid");
        CHECK(!P0.usedBank && P1.usedBank, "usedBank flags");
        CHECK(P1.text.find("shared winds") != std::string::npos && P0.text.find("shared winds") == std::string::npos, "panel text: %s", P1.text.c_str());
        const double err0 = dist(P0.lat, P0.lon, F.landLat, F.landLon), err1 = dist(P1.lat, P1.lon, F.landLat, F.landLon);
        printf("shared winds: error %.0f m without, %.0f m with\n", err0, err1);
        CHECK(err0 > 2000, "without the bank the east wind is held: error %.0f m", err0);
        CHECK(err1 < 0.5 * err0, "with the bank %.0f m against %.0f m", err1, err0);
        // the predicted sonde's own serial in the bank is left out: same as no bank
        SondePredictEnv e2; e2.bank = &bank; e2.serial = "OTHER";
        const SondePrediction P2 = F.tr.predict(o, e2);
        CHECK(!P2.usedBank && P2.lat == P0.lat && P2.lon == P0.lon, "own serial excluded");
        // a bank of winds 13 h old is not used
        WindBank old; old.put("OTHER", truthLayers(kT0 - 13 * 3600, la1, lo1), LayerWinds());
        SondePredictEnv e3; e3.bank = &old; e3.serial = "MINE";
        const SondePrediction P3 = F.tr.predict(o, e3);
        CHECK(!P3.usedBank && P3.lat == P0.lat, "old bank unused");

        // ---- pathFull: times increase, heights fall, same points as path
        CHECK(P1.pathFull.size() == P1.path.size() && P1.pathFull.size() > 10, "pathFull %zu vs path %zu", P1.pathFull.size(), P1.path.size());
        bool up = true, falling = true, same = true;
        for (size_t i = 0; i < P1.pathFull.size(); i++) {
            if (i && P1.pathFull[i].unixT <= P1.pathFull[i - 1].unixT) up = false;
            if (i && P1.pathFull[i].altM >= P1.pathFull[i - 1].altM) falling = false;
            if (P1.pathFull[i].lat != P1.path[i].first || P1.pathFull[i].lon != P1.path[i].second) same = false;
        }
        CHECK(up, "times increase");
        CHECK(falling, "heights fall");
        CHECK(same, "same points as path");
        CHECK(std::fabs(P1.pathFull.front().altM - F.tr.fixes().back().alt) < 1e-6 && std::fabs(P1.pathFull.front().unixT - F.tr.lastT()) < 1e-6, "starts at the newest fix");
        CHECK(std::fabs(P1.pathFull.back().unixT - P1.landUnix) < 1e-6 && std::fabs(P1.pathFull.back().lat - P1.lat) < 1e-9, "ends at the landing");

        // ---- areas: 200 members give the three levels, 20 members none
        CHECK(P1.members.size() == 200 && P1.areas.size() == 3, "areas %zu", P1.areas.size());
        if (P1.areas.size() == 3) CHECK(P1.areas[0].level == 0.5 && P1.areas[1].level == 0.8 && P1.areas[2].level == 0.95 && !P1.areas[2].rings.empty(), "area levels");
        SondePredictOpts few = o; few.members = 20;
        CHECK(F.tr.predict(few, e1).areas.empty(), "20 members: no areas");
        few.members = 0;
        CHECK(F.tr.predict(few, e1).areas.empty(), "no ensemble: no areas");

        // ---- spread scale: 2 doubles the radii; the scale is given the height above ground now
        SondePredictOpts sc = o; double seen = -1;
        sc.spreadScale = [&](double agl) { seen = agl; return 2.0; };
        const SondePrediction S = F.tr.predict(sc, e1);
        CHECK(std::fabs(seen - F.tr.fixes().back().alt) < 1.0, "agl passed: %.1f vs %.1f", seen, F.tr.fixes().back().alt);
        CHECK(P1.r50M > 20 && S.r50M > 1.8 * P1.r50M && S.r50M < 2.2 * P1.r50M, "r50 %.0f -> %.0f", P1.r50M, S.r50M);
        CHECK(S.r95M > 1.8 * P1.r95M && S.r95M < 2.2 * P1.r95M, "r95 %.0f -> %.0f", P1.r95M, S.r95M);
        CHECK(S.lat == P1.lat && S.lon == P1.lon, "nominal point unchanged");
        CHECK(S.areas.size() == 3, "areas from the scaled members");
        // the areas follow the members: the 95 % ring of the scaled run is larger
        if (S.areas.size() == 3 && P1.areas.size() == 3) {
            double a = 0, b = 0;
            for (const auto& r : P1.areas[2].rings) for (const auto& p : r) a = std::max(a, dist(p.first, p.second, P1.lat, P1.lon));
            for (const auto& r : S.areas[2].rings) for (const auto& p : r) b = std::max(b, dist(p.first, p.second, S.lat, S.lon));
            CHECK(b > 1.5 * a, "area grew %.0f -> %.0f", a, b);
        }
        // no hooks: the same prediction as before (bank off, no scale)
        const SondePrediction Q = F.tr.predict(o, e0);
        CHECK(Q.lat == P0.lat && Q.lon == P0.lon && Q.r50M == P0.r50M && Q.members == P0.members, "repeatable");
    }
    return testSummary("sonde_wind_bank");
}
