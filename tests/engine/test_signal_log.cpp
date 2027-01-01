// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The log of the whole-band list (core/include/dect2/engine/signal_log.h): signals stay in it after they went silent, one line each.
#include "dect2/engine/signal_log.h"
#include <cmath>
#include <cstdio>
using namespace dect2;
#include "../common/test_util.h"

static WsEntry entry(int id, double absHz, bool active, WsKind k = WsKind::Unknown, const char* what = "") {
    WsEntry e;
    e.id = id; e.absHz = absHz; e.offsetHz = absHz - 100e6; e.bandwidthHz = 12500; e.active = active; e.snrDb = 20; e.kind = k; e.identity = what;
    return e;
}

static void testOpen() {
    const struct { WsKind k; const char* mode; } want[] = {
        {WsKind::Dmr, "dmr"}, {WsKind::P25, "p25"}, {WsKind::Nxdn, "nxdn"}, {WsKind::Dpmr, "dpmr"}, {WsKind::Dstar, "dstar"}, {WsKind::M17, "m17"},
        {WsKind::Tetra, "tetra"}, {WsKind::Ais, "ais"}, {WsKind::Adsb, "adsb"}, {WsKind::Acars, "acars"}, {WsKind::Vdl2, "vdl2"}, {WsKind::Sonde, "sonde"},
        {WsKind::FmRadio, "fm"}, {WsKind::DabRadio, "dab"}, {WsKind::DvbT2, "dvb"}, {WsKind::Pager, "pocsag"}, {WsKind::Nfm, "general"}, {WsKind::AmRadio, "general"}};
    Memory m;
    for (const auto& w : want) CHECK(signalMemory(w.k, 100e6, 12500, "", m) && m.mode == w.mode, "%s opens \"%s\", not \"%s\"", wsKindName(w.k), m.mode.c_str(), w.mode);
    for (int k = 1; k < (int)WsKind::Count; k++) if ((WsKind)k != WsKind::NoDecoder) CHECK(signalMemory((WsKind)k, 100e6, 0, "", m) && !m.mode.empty() && m.freqHz == 100000000, "%s opens nothing", wsKindName((WsKind)k));
    CHECK(signalMemory(WsKind::Pager, 1e8, 0, "FLEX 1600", m) && m.mode == "flex", "a FLEX pager opens %s", m.mode.c_str());
    CHECK(!signalMemory(WsKind::Unknown, 1e8, 0, "", m) && !signalMemory(WsKind::NoDecoder, 1e8, 0, "", m) && !signalMemory(WsKind::Dmr, 0, 0, "", m), "an unknown signal opens something");
    CHECK(signalInGroup(WsKind::Dmr, SignalGroup::All) && signalInGroup(WsKind::Dmr, SignalGroup::Voice) && !signalInGroup(WsKind::Dmr, SignalGroup::Data) && signalInGroup(WsKind::Ais, SignalGroup::ShipsAircraft), "groups");
    const WsEntry e = entry(1, 145.5e6, true, WsKind::Dmr, "City Fire");
    CHECK(signalMatches(e, "") && signalMatches(e, "fire 145.5") && signalMatches(e, "dmr") && !signalMatches(e, "police"), "the search over live signals");
}

static void testOnAir() {
    SignalLog l;
    double t = 1000;
    for (int i = 0; i < 10; i++, t += 0.5) l.update({entry(1, 100.5e6, true)}, t);          // 4.5 s
    for (int i = 0; i < 10; i++, t += 0.5) l.update({entry(1, 100.5e6, false)}, t);
    CHECK(l.records().size() == 1 && !l.records()[0].active, "a silent signal stays in the log");
    for (int i = 0; i < 5; i++, t += 0.5) l.update({entry(1, 100.5002e6, true, WsKind::Dmr, "DMR (sure)")}, t);   // 2 s, 200 Hz off
    const SignalRecord& r = l.records()[0];
    CHECK(l.records().size() == 1 && r.times == 2 && std::fabs(r.onAirSec - 6.5) < 0.01, "two transmissions, 6.5 s on the air");
    CHECK(r.kind == WsKind::Dmr && r.identity == "DMR (sure)" && r.first == 1000 && r.last == t - 0.5, "what it is, first and last heard");
    l.update({entry(1, 100.5e6, true)}, t + 3600);
    CHECK(std::fabs(l.records()[0].onAirSec - 6.5) < 0.01, "an hour asleep is not time on the air");
    l.update({}, t + 3601);
    CHECK(!l.records()[0].active && l.records()[0].kind == WsKind::Dmr, "gone from the list: silent, and what it was is kept");
}

static void testSameSignal() {
    SignalLog l;
    l.update({entry(1, 100.5e6, true), entry(2, 100.5125e6, true)}, 10);
    CHECK(l.records().size() == 2, "neighbours on a 12.5 kHz raster are two signals");
    l.silence();                                                     // retuned: the session starts its ids again
    l.update({entry(1, 101.0e6, true), entry(2, 100.5e6, true)}, 20);
    CHECK(l.records().size() == 3 && l.records()[0].last == 20 && l.records()[1].last == 10, "an id that is used again does not mix two signals");
    l.update({entry(1, 102.0e6, true)}, 21);                         // the same without being told
    CHECK(l.records().size() == 4 && l.records()[2].last == 20, "an id that jumped is another signal");
    SignalLog d;
    d.update({entry(1, 100.5e6, true), entry(2, 100.5e6, true)}, 10);
    d.update({entry(1, 100.5e6, true), entry(2, 100.5e6, true)}, 11);
    CHECK(d.records().size() == 1 && d.records()[0].times == 1 && d.records()[0].onAirSec == 1, "two entries on one signal count once");
}

static void testLeftOut() {
    SignalLog l;
    WsEntry e = entry(1, 20000, true);
    e.offsetHz = 20000;
    CHECK(!l.update({e}, 1) && l.records().empty(), "no frequency known: not logged");
    e = entry(kFirstManualId, 100.5e6, true);
    l.update({e}, 2);
    CHECK(l.records().empty(), "marked by hand and nothing there: not logged");
    e.locked = true; e.info = "line\none\ttwo";
    l.update({e}, 3);
    CHECK(l.records().size() == 1 && l.records()[0].lastText == "line one two", "its decoder locks: logged");
}

static void testText() {
    SignalLog l;
    WsEntry e = entry(1, 460.0125e6, true, WsKind::Pager, "known channel: pocsag");
    e.locked = true; e.info = "1234567: HELLO";
    l.update({e, entry(2, 100.5e6, true)}, 1000);
    l.update({e, entry(2, 100.5e6, true)}, 1001);
    SignalLog r;
    CHECK(r.fromText(l.toText()) == 2 && r.toText() == l.toText(), "written and read back the same");
    CHECK(!r.records()[0].active, "nothing is on the air after a start");
    r.update({entry(7, 460.0125e6, true)}, 5000);
    CHECK(r.records().size() == 2 && r.records()[0].times == 2 && r.records()[0].first == 1000 && r.records()[0].kind == WsKind::Pager, "heard again after a restart: the same line");
    SignalLog bad;
    CHECK(bad.fromText("junk\n1\t2\t3\n-5\t1\t0\t1\t2\t0\t1\t0\t\t\n1e6\t1\t999\t1\t2\t0\t1\t0\t\t\nnan\t1\t0\t1\t2\t0\t1\t0\t\t\n1e6\t1\t0\t9\t2\t0\t1\t0\t\t\n") == 0, "lines that make no sense are skipped");
    const SignalRecord& p = l.records()[0];
    CHECK(signalMatches(p, "") && signalMatches(p, "460.01") && signalMatches(p, "hello POCSAG") && !signalMatches(p, "hello dmr"), "the filter");
}

static void testFull() {
    SignalLog l(100);
    for (int i = 0; i < 250; i++) l.update({entry(1, 100e6 + 25000.0 * (i + 1), true), entry(2, 90e6, true)}, 1000 + i);
    CHECK(l.records().size() <= 100 && l.records().size() + l.dropped() == 251, "a full log gives up the longest silent ones and counts them");
    bool steady = false, newest = false;
    for (const SignalRecord& r : l.records()) { steady |= r.absHz == 90e6 && r.times == 1 && r.onAirSec == 249; newest |= r.absHz == 100e6 + 25000.0 * 250; }
    CHECK(steady && newest, "what is on the air is never given up, its time goes on");
}

int main() {
    testOpen();
    testOnAir();
    testSameSignal();
    testLeftOut();
    testText();
    testFull();
    return testSummary("signal_log");
}
