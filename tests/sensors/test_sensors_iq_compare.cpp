// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The previous and the engine's receive path on the same IQ. The signals are the pulse trains of real recordings (tests/sensors/families.txt)
// rebuilt as IQ with carrier offset, clock error, noise and low level: simulated signals, not an over-the-air test.
// Per family, the engine must decode at least as many of them as the previous path.
#include "dect2/sensors/sensors_rx.h"
#include "dect2/sensors/sensors_tel.h"
#include "dect2/common/mathconst.h"
#include "dect2/sensors/subghz_pulse.h"
#include "old_rx.h"
#include <cstring>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
using namespace dect2;
#include "../common/test_util.h"

struct Entry { std::string fam, model, type; double f1 = 0, f2 = 0; std::vector<int> p; };

static std::vector<Entry> load() {
    std::vector<Entry> v;
    std::ifstream in(std::string(DECT2_SOURCE_DIR) + "/tests/sensors/families.txt");
    std::string l;
    while (std::getline(in, l)) {
        std::vector<std::string> f;
        std::stringstream ss(l);
        std::string t;
        while (std::getline(ss, t, '|')) f.push_back(t);
        if (f.size() < 7) continue;
        Entry e;
        e.fam = f[0]; e.model = f[1]; e.type = f[3]; e.f1 = atof(f[4].c_str()); e.f2 = atof(f[5].c_str());
        std::stringstream ps(f[6]);
        while (std::getline(ps, t, ',')) e.p.push_back(atoi(t.c_str()));
        v.push_back(std::move(e));
    }
    return v;
}

// the recording as IQ: widths scaled by `scale` (a clock error), the carrier (OOK) or the two tones (FSK) moved by offsetHz, complex noise of power noisePow
static std::vector<cf32> synth(const Entry& e, double rate, double scale, double offsetHz, double noisePow, unsigned seed, float amp) {
    std::vector<cf32> x(size_t(0.05 * rate), cf32(0, 0));
    const double sps = rate / 1e6;
    double ph = 0;
    for (size_t i = 0; i + 1 < e.p.size(); i += 2) {
        for (int k = 0; k < 2; k++) {
            const size_t n = (size_t)std::lround(e.p[i + k] * sps * scale);
            const bool high = k == 0;
            const double hz = (e.type == "fsk" ? (high ? e.f1 : e.f2) : 0) + offsetHz;
            for (size_t j = 0; j < n; j++) {
                ph += 2 * math::kPi * hz / rate;
                const float a = e.type == "fsk" || high ? amp : 0.f;
                x.push_back(cf32(a * (float)std::cos(ph), a * (float)std::sin(ph)));
            }
        }
    }
    x.insert(x.end(), size_t(0.08 * rate), cf32(0, 0));
    if (noisePow > 0) {
        std::mt19937 g(seed); std::normal_distribution<float> nd(0.f, 1.f); const float s = (float)std::sqrt(noisePow / 2);
        for (auto& v : x) v += cf32(s * nd(g), s * nd(g));
    }
    return x;
}

static bool engineDecodes(const std::vector<cf32>& x, double rate, const std::string& model) {
    SensorsReceiver rx;
    rx.setAutoLevel(true);
    rx.configure(rate);
    const size_t blk = 8192;
    for (size_t o = 0; o < x.size(); o += blk) rx.feed(x.data() + o, std::min(blk, x.size() - o));
    rx.flush();
    SensorsTelemetry t;
    rx.telemetry(t, 0);
    for (const auto& d : t.devices) if (d.model == model) return true;
    return false;
}

// what both detectors cut out of one signal (printed for the cases where the engine decodes less)
static void diagnose(const Entry& e, const std::vector<cf32>& x, double rate) {
    std::vector<std::string> d;
    oldlib::receive(x, (uint32_t)rate, &d);
    for (const auto& l : d) printf("    %s\n", l.c_str());
    subghz::Frontend fe;
    fe.setLevels(0, -12.1442f, 9);
    fe.setFskMode(subghz::FskMode::Classic);
    auto sink = [&](const subghz::Package& p) {
        std::string t = std::string(p.fsk ? "new FSK" : "new OOK") + " package: " + std::to_string(p.pulse.size()) + " pulses, tones " + std::to_string(p.tone1) + "/" + std::to_string(p.tone2) + ":";
        for (size_t i = 0; i < p.pulse.size() && i < 8; i++) t += " " + std::to_string(p.pulse[i]) + "/" + std::to_string(p.gap[i]);
        printf("    %s\n", t.c_str());
    };
    std::vector<uint8_t> u8;
    for (const auto& v : x) {
        u8.push_back((uint8_t)std::min(255.f, std::max(0.f, std::floor(v.real() * 127.5f + 128.f))));
        u8.push_back((uint8_t)std::min(255.f, std::max(0.f, std::floor(v.imag() * 127.5f + 128.f))));
    }
    for (size_t o = 0; o < u8.size() / 2; o += 32768) fe.process(u8.data() + 2 * o, std::min<size_t>(32768, u8.size() / 2 - o), (uint32_t)rate, sink);
    fe.flush(sink);
    (void)e;
}

struct Cond { const char* name; double offsetHz, scale, cnDb; float amp; };   // cnDb: carrier to noise in the sample bandwidth, 99 = none

int main() {
    const auto es = load();
    CHECK(es.size() >= 20, "families.txt: %zu entries", es.size());
    static const Cond conds[] = {
        {"clean", 0, 1.0, 99, 0.5f},        {"off+18k", 18000, 1.0, 30, 0.5f},   {"off-27k", -27000, 1.0, 30, 0.5f},  {"off+60k", 60000, 1.0, 30, 0.5f},
        {"off-90k", -90000, 1.0, 30, 0.5f}, {"clock+4%", 0, 1.04, 30, 0.5f},     {"clock-4%", 0, 0.96, 30, 0.5f},     {"cn20", 0, 1.0, 20, 0.5f},
        {"cn14", 0, 1.0, 14, 0.5f},         {"cn10", 0, 1.0, 10, 0.5f},          {"cn7", 0, 1.0, 7, 0.5f},            {"cn4", 0, 1.0, 4, 0.5f},
        {"weak.3", 0, 1.0, 30, 0.3f},       {"weak.2", 0, 1.0, 25, 0.2f},        {"weak.12", 0, 1.0, 20, 0.12f},      {"weak+off", 40000, 1.02, 14, 0.2f},
    };
    std::map<std::string, int> famOld, famNew, famRuns;
    std::map<std::string, std::pair<int, int>> byCond;
    unsigned seed = 1;
    for (const auto& e : es) {
        int minW = 1 << 30;
        for (int w : e.p) if (w > 0) minW = std::min(minW, w);
        const double rate = minW < 80 ? 1e6 : 250e3;
        for (const auto& c : conds)
            for (int s = 0; s < (c.cnDb < 99 ? 8 : 1); s++) {
                Entry ee = e;
                double off = c.offsetHz;
                if (e.type == "fsk") { ee.f1 += off * 0.4; ee.f2 += off * 0.4; off = 0; }   // an FSK recording carries its own tone offsets
                const double np = c.cnDb < 99 ? c.amp * c.amp / std::pow(10.0, c.cnDb / 10.0) : 0.0;
                const auto x = synth(ee, rate, c.scale, off, np, seed++, c.amp);
                const bool o = oldlib::receive(x, (uint32_t)rate).count(e.model) > 0;
                const bool n = engineDecodes(x, rate, e.model);
                famRuns[e.fam]++; famOld[e.fam] += o; famNew[e.fam] += n;
                byCond[c.name].first += o; byCond[c.name].second += n;
                if (o && !n) {
                    printf("  SHORT %s (%s) %s seed %d\n", e.model.c_str(), e.type.c_str(), c.name, s);
                    if (!std::strcmp(c.name, "cn7") || !std::strcmp(c.name, "cn4")) diagnose(e, x, rate);
                }
            }
    }
    int to = 0, tn = 0, tr = 0;
    printf("decoded (previous / engine / runs)\n");
    for (const auto& f : famRuns) {
        printf("  %-24s %4d %4d %4d\n", f.first.c_str(), famOld[f.first], famNew[f.first], f.second);
        to += famOld[f.first]; tn += famNew[f.first]; tr += f.second;
        CHECK(famNew[f.first] >= famOld[f.first], "%s: previous %d, engine %d", f.first.c_str(), famOld[f.first], famNew[f.first]);
    }
    for (const auto& c : byCond) printf("  cond %-12s %4d %4d\n", c.first.c_str(), c.second.first, c.second.second);
    printf("  TOTAL %d %d of %d\n", to, tn, tr);
    CHECK(to > tr / 3, "the previous path decoded only %d of %d: the comparison says nothing", to, tr);
    return testSummary("sensors iq compare");
}
