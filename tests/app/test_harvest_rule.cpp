// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What a scan may change in a remembered channel: a stopped or weak scan never takes a name or a service count away.
#include "../../app/state/harvest_rule.h"
#include <cstdio>

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

static plat::Channel ch(const char* name, int services, const char* mode, float snr = 20) {
    plat::Channel c; c.freqMhz = 522; c.bwMhz = 8; c.name = name; c.nServices = services; c.mode = mode; c.snrDb = snr;
    return c;
}

int main() {
    plat::Channel k = ch("News One", 7, "8K");
    CHECK(!harvestInto(k, ch("", 0, "8K")) && k.name == "News One" && k.nServices == 7, "a scan without names changes nothing");
    CHECK(harvestInto(k, ch("", 0, "32K", 12)) && k.name == "News One" && k.nServices == 7 && k.mode == "32K" && k.snrDb == 12, "a new mode is taken, the name and the count stay");
    CHECK(!harvestInto(k, ch("service 101", 1, "32K")) && k.name == "News One" && k.nServices == 7, "a number is no name, and a list cut short lowers no count");
    CHECK(harvestInto(k, ch("service 101", 9, "32K")) && k.name == "News One" && k.nServices == 9, "but more services are taken");
    CHECK(harvestInto(k, ch("Sport", 6, "32K")) && k.name == "Sport" && k.nServices == 6, "a real name and count replace the old ones");
    CHECK(!harvestInto(k, ch("Sport", 6, "32K")), "the same again is no change");
    CHECK(harvestInto(k, ch("Network A", 0, "32K")) && k.nServices == 6, "a network's name without services keeps the count");
    k = ch("", 0, "8K");
    CHECK(harvestInto(k, ch("service 101", 2, "8K")) && k.name == "service 101", "a number is better than nothing");
    CHECK(harvestInto(k, ch("News One", 2, "8K")) && k.name == "News One", "and the name replaces it");
    k = ch("my station", 3, "8K"); k.favourite = true;
    CHECK(harvestInto(k, ch("News One", 4, "8K")) && k.name == "my station" && k.favourite && k.nServices == 4, "a favourite keeps the user's name");
    CHECK(!harvestInto(k, ch("", 0, "8K")) && k.favourite && k.nServices == 4, "and its count");
    CHECK(!harvestPlaceholder("service ") && !harvestPlaceholder("service 24/7") && !harvestPlaceholder("Service 101") && harvestPlaceholder("service 7"), "which names are stand-ins");
    printf(fails ? "harvest rule: FAILED\n" : "harvest rule: ok\n");
    return fails ? 1 : 0;
}
