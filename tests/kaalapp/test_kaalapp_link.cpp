// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal SimTX link config: what is refused, and the network sink config it makes (TCP, connect to SimTX's "GNU Radio IQ" listener). Pure logic.
#include "settings.h"
#include <cstdio>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

int main() {
    using namespace kaalapp;
    LinkConfig l;
    CHECK(l.problem().empty());
    const dect2::TxNetConfig n = l.net();
    CHECK(n.toListener && !n.udp && n.host == "127.0.0.1" && n.port == 7355 && n.modeId == "kaal");
    l.host.clear();
    CHECK(!l.problem().empty());
    l.host = "simtx.local"; l.port = 0;
    CHECK(l.problem().find("port") != std::string::npos);
    l.port = 65536;
    CHECK(!l.problem().empty());
    l.port = 7355; l.sampleRateHz = 44100;
    CHECK(l.problem().find("48000") != std::string::npos);
    l.sampleRateHz = 2e6;
    CHECK(l.problem().empty() && l.net().host == "simtx.local");
    // the sample rate SimTX has to be told: the one chosen, else the first usual rate that holds the signal
    CHECK(dect2::txListenerRate(96000, 20000) == 96000);
    CHECK(dect2::txListenerRate(0, 20000) == 48000);
    CHECK(dect2::txListenerRate(0, 60000) == 96000);
    // 'Match to signal': on for new settings; a file that names a rate keeps that rate until the box is ticked; the choice round-trips
    CHECK(Settings().link.matchSignal && Settings::parse("").link.matchSignal);
    CHECK(!Settings::parse("rate=100000\n").link.matchSignal && Settings::parse("rate=100000\n").link.sampleRateHz == 100000);
    CHECK(Settings::parse("rate=100000\nmatchrate=1\n").link.matchSignal);
    Settings ms; ms.link.matchSignal = false; ms.link.sampleRateHz = 96000;
    CHECK(!Settings::parse(ms.text()).link.matchSignal);
    ms.link.matchSignal = true;
    CHECK(Settings::parse(ms.text()).link.matchSignal && Settings::parse(ms.text()).link.sampleRateHz == 96000);
    if (!fails) puts("test_kaalapp_link: ok");
    return fails ? 1 : 0;
}
