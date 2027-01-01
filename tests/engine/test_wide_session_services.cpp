// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Services at known frequencies in the whole-band list (wide_session.h): AIS, ADS-B, ACARS, VDL2 and radiosondes start by themselves when their band is in
// the capture, show what they heard and where, rest when they are switched off, and a silent band shows one waiting row that is not logged.
#include "dect2/acars/acars_gen.h"
#include "dect2/adsb/adsb_gen.h"
#include "dect2/ais/ais_gen.h"
#include "dect2/engine/signal_log.h"
#include "dect2/engine/wide_session.h"
#include "dect2/sonde/sonde_gen.h"
#include "dect2/vdl2/vdl2_gen.h"
#include <cmath>
#include <functional>
#include <memory>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

struct Case {
    WsKind kind;
    double rate, centre, secs;
    std::function<std::unique_ptr<ModeSynth>(const SynthConfig&, double)> make;
};

static void one(const Case& c) {
    const char* name = wsKindName(c.kind);
    SynthConfig sc; sc.snrDb = 30;
    auto syn = c.make(sc, c.rate);
    CHECK(syn != nullptr, "%s: no test signal", name);
    if (!syn) return;
    WideSession ws;
    WsConfig cfg; cfg.spanRate = c.rate; cfg.centerHz = c.centre; cfg.cpuBudget = 0; cfg.tv = false;
    ws.configure(cfg);
    SignalLog log;
    std::vector<cf32> x((size_t)(c.rate * 0.05));
    double t = 0;
    const auto run = [&](double secs) {
        for (const double end = t + secs; t < end; t += 0.05) { syn->generate(x.data(), x.size()); ws.feed(x.data(), x.size()); ws.wait(); log.update(ws.entries(), 1000 + t); }
    };
    run(c.secs);
    int heard = 0;
    printf("%s:\n", name);
    for (const WsEntry& e : ws.entries()) {
        printf("  %-10s %-12s %.4f MHz %5.1f dB cost %.3f %d/%d items %llu '%s' '%s'\n", wsKindName(e.kind), wsStateName(e.state), e.absHz / 1e6, e.snrDb, e.cost, e.active, e.locked, (unsigned long long)e.items, e.identity.c_str(), e.info.c_str());
        if (e.kind == c.kind && e.active && e.locked && e.items && !e.identity.empty() && !e.info.empty()) heard++;
    }
    CHECK(heard > 0, "%s: nothing heard in the list", name);
    int logged = 0;
    for (const SignalRecord& r : log.records()) logged += r.kind == c.kind && !r.lastText.empty();
    CHECK(logged >= heard, "%s: %d in the log, %d heard", name, logged, heard);
    // switched off: the receiver rests, the rows stay
    std::vector<int> ids;
    for (const WsEntry& e : ws.entries()) if (e.kind == c.kind) { ids.push_back(e.id); ws.setEnabled(e.id, false); }
    run(1.5);
    uint64_t before = 0, after = 0; size_t rows = 0;
    for (const WsEntry& e : ws.entries()) if (e.kind == c.kind) before += e.items;
    run(4);
    for (const WsEntry& e : ws.entries()) if (e.kind == c.kind) { after += e.items; rows++; CHECK(e.state == WsState::Off && e.cost == 0, "%s: %.4f MHz still runs (%s)", name, e.absHz / 1e6, wsStateName(e.state)); }
    CHECK(rows == ids.size() && after == before, "%s off: %zu rows of %zu, %llu messages after %llu", name, rows, ids.size(), (unsigned long long)after, (unsigned long long)before);
}

// an empty band: one row that waits, nothing in the log
static void silent() {
    WideSession ws;
    WsConfig cfg; cfg.spanRate = 2.4e6; cfg.centerHz = 403e6; cfg.cpuBudget = 0; cfg.tv = false;
    ws.configure(cfg);
    SignalLog log;
    std::mt19937 r(1); std::normal_distribution<float> g(0, 0.001f);
    std::vector<cf32> x(120000);
    for (int i = 0; i < 80; i++) { for (cf32& v : x) v = cf32(g(r), g(r)); ws.feed(x.data(), x.size()); ws.wait(); log.update(ws.entries(), 1000 + i * 0.05); }
    const auto es = ws.entries();
    CHECK(es.size() == 1 && es[0].kind == WsKind::Sonde && es[0].state == WsState::Running && !es[0].active, "a silent sonde band: %zu rows", es.size());
    CHECK(log.records().empty(), "%zu signals logged from noise", log.records().size());
}

int main() {
    one({WsKind::Ais, 2.4e6, 162.0e6, 12, makeAisSynth});
    one({WsKind::Adsb, 2.4e6, 1090e6, 5, makeAdsbSynth});
    one({WsKind::Acars, 2.4e6, 131.5e6, 16, makeAcarsSynth});
    one({WsKind::Vdl2, 2.4e6, 136.85e6, 12, makeVdl2Synth});
    one({WsKind::Sonde, 2.4e6, 403e6, 12, makeSondeSynth});
    silent();
    return testSummary("wide_session_services");
}
