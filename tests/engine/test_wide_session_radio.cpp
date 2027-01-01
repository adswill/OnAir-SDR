// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Broadcast radio in the whole-band list (wide_session.h): FM stations with their RDS name and text, DAB ensembles with their services, and AM stations on
// short wave are listed from one wide capture, a station is heard when it is listened to, switched off when asked, and nothing is listed twice.
#include "dect2/dab/dab_gen.h"
#include "dect2/engine/modes.h"
#include "dect2/engine/signal_log.h"
#include "dect2/engine/wide_session.h"
#include "dect2/fm/fm_gen.h"
#include <cmath>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static std::mt19937 rng(5);

struct Run {
    WideSession ws;
    SignalLog log;
    std::vector<float> snd;
    double rate, t = 0;
    Run(double fs, double centre) : rate(fs) {
        WsConfig c; c.spanRate = fs; c.centerHz = centre; c.cpuBudget = 0; c.blockingTv = true;
        ws.configure(c);
        ws.setAudioSink([this](const float* s, size_t n) { snd.insert(snd.end(), s, s + 2 * n); });
    }
    void feed(const std::vector<cf32>& x, double from, double to) {
        const size_t blk = (size_t)(rate * 0.05), a = (size_t)(from * rate), b = std::min(x.size(), (size_t)(to * rate));
        for (size_t i = a; i < b; i += blk) {
            ws.feed(x.data() + i, std::min(blk, b - i));
            ws.wait();
            t += 0.05;
            log.update(ws.entries(), 1000 + t);
        }
    }
    const WsEntry* at(double mhz, std::vector<WsEntry>& es) {
        es = ws.entries();
        for (const WsEntry& e : es) if (std::fabs(e.absHz - mhz * 1e6) < 2e3) return &e;
        return nullptr;
    }
    void print() {
        for (const WsEntry& e : ws.entries()) printf("  %d %-9s %-12s %.4f MHz %5.1f dB cost %.3f %d/%d '%s' '%s'\n", e.id, wsKindName(e.kind), wsStateName(e.state), e.absHz / 1e6, e.snrDb, e.cost, e.active, e.locked, e.identity.c_str(), e.info.c_str());
    }
    double level() const { double s = 0; for (float v : snd) s += v * v; return snd.empty() ? 0 : std::sqrt(s / (double)snd.size()); }
};

static void noise(std::vector<cf32>& x, double db) {
    std::normal_distribution<float> g(0, (float)std::pow(10.0, db / 20) * 0.7071f);
    for (auto& v : x) v += cf32(g(rng), g(rng));
}

static void fm() {
    const double rate = 3.2e6, centre = 99.65e6;
    struct { double mhz, db; int pi; const char *ps, *rt; } tx[] = {{98.3, -10, 0x5001, "ALPHA   ", "News at ten"}, {99.2, -26, 0x5002, "BRAVO   ", "Only jazz"}, {100.9, -16, 0x5003, "CHARLIE ", "Now: a song"}};
    std::vector<cf32> x((size_t)(rate * 14), cf32(0, 0)), y;
    for (const auto& t : tx) {
        FmGenConfig c; c.rate = rate; c.cnrDb = 200; c.cfoHz = t.mhz * 1e6 - centre; c.pi = t.pi; c.ps = t.ps; c.rt = t.rt;
        FmGenerator g(c);
        y.clear(); g.generate(x.size(), y);   // it appends
        const float a = (float)std::pow(10.0, t.db / 20);
        for (size_t i = 0; i < x.size(); i++) x[i] += y[i] * a;
    }
    noise(x, -60);
    Run r(rate, centre);
    r.feed(x, 0, 9);
    printf("FM:\n"); r.print();
    std::vector<WsEntry> es;
    for (const auto& t : tx) {
        const WsEntry* e = r.at(t.mhz, es);
        CHECK(e && e->kind == WsKind::FmRadio && e->state == WsState::Running && e->locked, "%.1f MHz is not listed as an FM station with RDS", t.mhz);
        std::string name = t.ps; name.resize(name.find(' '));
        if (e) CHECK(e->identity == name && e->info == t.rt, "%.1f MHz: '%s' '%s'", t.mhz, e->identity.c_str(), e->info.c_str());
    }
    CHECK(r.ws.entries().size() == 3, "%zu entries for three stations", r.ws.entries().size());
    CHECK(r.snd.empty(), "the stations play without being listened to");
    const WsEntry* b = r.at(99.2, es);
    if (!b) return;
    const int id = b->id;
    r.ws.setListen(id);
    r.feed(x, 9, 11);
    printf("  listening: %zu samples, level %.4f\n", r.snd.size(), r.level());
    CHECK(r.snd.size() > 48000 && r.level() > 1e-3, "no sound from the station listened to (%zu samples, level %.5f)", r.snd.size(), r.level());
    r.ws.setEnabled(id, false);
    r.feed(x, 11, 12);
    r.snd.clear();
    r.feed(x, 12, 13);
    b = r.at(99.2, es);
    CHECK(b && b->state == WsState::Off && b->cost == 0 && b->identity == "BRAVO", "switched off: it stays in the list with its name, and is not decoded");
    CHECK(r.level() == 0, "a station switched off still plays");
    r.ws.setEnabled(id, true);
    r.feed(x, 13, 14);
    b = r.at(99.2, es);
    CHECK(b && b->state == WsState::Running, "the station comes back");
    CHECK(r.log.records().size() == 3, "%zu records in the log", r.log.records().size());
    for (const SignalRecord& q : r.log.records()) CHECK(q.kind == WsKind::FmRadio && !q.identity.empty() && !q.lastText.empty() && q.times == 1, "the log: %.1f MHz '%s' '%s' %llu times", q.absHz / 1e6, q.identity.c_str(), q.lastText.c_str(), (unsigned long long)q.times);
}

static void dab() {
    const double rate = 8192000, centre = 226.5e6;
    std::vector<cf32> x((size_t)(rate * 9), cf32(0, 0)), y(x.size());
    struct { double mhz; const char* name; const char* svc; unsigned seed; } tx[] = {{225.648, "Beta", "Jazz", 1}, {229.072, "Gamma", "Rock", 2}};
    for (const auto& t : tx) {
        dabgen::TxConfig c; c.ensembleLabel = t.name; c.eid = (uint16_t)(0xC0 + t.seed); c.seed = t.seed;
        dabgen::TxService v; v.sid = (uint16_t)(0x4000 + t.seed); v.label = t.svc; v.subId = 1; c.services.push_back(v);
        SynthConfig sc; sc.snrDb = 200;
        makeDabSynth(c, sc, rate)->generate(y.data(), y.size());
        const double w = 2 * M_PI * (t.mhz * 1e6 - centre) / rate;
        for (size_t i = 0; i < x.size(); i++) x[i] += y[i] * cf32((float)std::cos(w * (double)i), (float)std::sin(w * (double)i));
    }
    double p = 0; for (const cf32& v : x) p += std::norm(v);
    noise(x, 10 * std::log10(p / (double)x.size()) - 20);
    Run r(rate, centre);
    r.feed(x, 0, 9);
    printf("DAB:\n"); r.print();
    std::vector<WsEntry> es;
    for (const auto& t : tx) {
        const WsEntry* e = r.at(t.mhz, es);
        CHECK(e && e->kind == WsKind::DabRadio && e->locked && e->identity.find(t.name) != std::string::npos && e->info == t.svc, "%.3f MHz: the ensemble %s is not listed", t.mhz, t.name);
    }
    CHECK(r.ws.entries().size() == 2, "%zu entries for two ensembles", r.ws.entries().size());
}

static void am() {
    const double rate = 2.4e6, centre = 7.4e6;
    std::vector<cf32> x((size_t)(rate * 9), cf32(0, 0));
    const double khz[] = {7205, 7350}, tone[] = {440, 700};
    for (int k = 0; k < 2; k++) {
        const double w = 2 * M_PI * (khz[k] * 1e3 - centre) / rate, a = 2 * M_PI * tone[k] / rate;
        for (size_t i = 0; i < x.size(); i++) { const double m = 1 + 0.5 * std::sin(a * (double)i) + 0.3 * std::sin(3.7 * a * (double)i); x[i] += cf32((float)(0.05 * m * std::cos(w * (double)i)), (float)(0.05 * m * std::sin(w * (double)i))); }
    }
    noise(x, -50);
    Run r(rate, centre);
    r.feed(x, 0, 6);
    printf("AM:\n"); r.print();
    std::vector<WsEntry> es;
    for (double f : khz) {
        const WsEntry* e = r.at(f / 1e3, es);
        CHECK(e && e->kind == WsKind::AmRadio && e->state == WsState::Running, "%.0f kHz is not listed as AM radio", f);
    }
    CHECK(r.ws.entries().size() == 2, "%zu entries for two stations", r.ws.entries().size());
    if (const WsEntry* e = r.at(7.205, es)) {
        r.ws.setListen(e->id);
        r.feed(x, 6, 9);
        printf("  listening: %zu samples, level %.4f\n", r.snd.size(), r.level());
        CHECK(r.snd.size() > 96000 && r.level() > 1e-3, "no sound from the AM station (%zu samples, level %.5f)", r.snd.size(), r.level());
    }
}

int main() {
    fm(); dab(); am();
    return testSummary("wide_session_radio");
}
