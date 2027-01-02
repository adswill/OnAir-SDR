// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The Passes window (#983): only the ticked satellites, more than one followed satellite, IQ recording of armed passes (app/panels/passes_pick_logic.h).
#include "../../app/panels/passes_pick_logic.h"
#include <cstdio>
#include <string>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

int main() {
    using namespace passpick;
    const std::vector<int> ticked = {25544, 57166};
    CHECK(listedSat(true, ticked, 25544) && listedSat(true, ticked, 57166), "a ticked satellite is listed");
    CHECK(!listedSat(true, ticked, 33591), "an unticked satellite is not listed (and so not taken by itself)");
    CHECK(listedSat(false, ticked, 33591), "with the switch off every satellite is listed");
    CHECK(listedSat(true, {}, 33591), "nothing ticked: every satellite is listed, not none");

    std::vector<int> f;
    CHECK(toggle(f, 25544) && toggle(f, 57166) && f.size() == 2, "two satellites followed at once");
    CHECK(contains(f, 25544) && contains(f, 57166) && !contains(f, 1), "both are followed");
    CHECK(!toggle(f, 25544) && f.size() == 1 && f[0] == 57166, "a second click stops following only that one");
    CHECK(!toggle(f, 0) && f.size() == 1, "no satellite chosen: nothing changes");

    CHECK(encode({25544, 57166}) == "25544,57166", "settings text");
    const std::vector<int> d = decode("25544,x,57166,,25544,-3,57166 ");
    CHECK(d.size() == 2 && d[0] == 25544 && d[1] == 57166, "bad entries and repeats are dropped (got %zu)", d.size());
    CHECK(decode(encode({40069, 28654})) == std::vector<int>({40069, 28654}), "round trip");

    CHECK(!recordIq(false, true, false), "an armed pass with 'save the IQ recording' off writes no IQ file");
    CHECK(recordIq(false, false, true), "an armed pass records by default");
    CHECK(recordIq(true, true, false) && !recordIq(true, false, true), "a followed pass keeps its own switch");

    const auto nameOf = [](int n) { return n == 25544 ? std::string("ISS") : n == 57166 ? std::string("METEOR-M2 3") : std::string(); };
    CHECK(names({25544, 57166}, nameOf) == "ISS, METEOR-M2 3", "followed satellites by name, not by number");
    CHECK(names({99999}, nameOf) == "#99999", "an unknown satellite shows its number");

    // #1136: persistent per-satellite downlink selection
    struct FakeLink { double hz; int family; };
    const std::vector<FakeLink> issLinks = {{145.800e6, 100025}, {145.825e6, 20}, {437.550e6, 100026}, {137.626e6, 30}};
    std::vector<SavedLink> saved;
    setSavedLink(saved, 25544, 437.550e6, 100026);
    setSavedLink(saved, 25544, 437.550e6, 100026);  // overwrite, do not duplicate
    setSavedLink(saved, 57166, 137.900e6, 12);
    CHECK(saved.size() == 2, "expected 2 saved links, got %zu", saved.size());
    const std::string encLinks = encodeLinks(saved);
    const std::vector<SavedLink> decLinks = decodeLinks(encLinks + ";bad;0|100|1;-5|200|1;25544|inf|100026;25544|nan|100026;25544|437550000|100026|;4294992840|437550000|100026;25544|437550000|100026|extra");
    CHECK(decLinks.size() == 2, "bad entries dropped from passLinks (got %zu)", decLinks.size());
    CHECK(decodeLinks("4294992840|437550000|100026").empty(), "wrapped int NORAD rejected");
    CHECK(decodeLinks("25544|437550000|100026|").empty(), "trailing delimiter rejected");
    CHECK(findSavedLinkIndex(decLinks, 25544, issLinks) == 2, "ISS restores 437.550 MHz link");
    CHECK(findSavedLinkIndex(decLinks, 99999, issLinks) == -1, "unsaved satellite returns -1");
    // Fallback to frequency match if family changed
    const std::vector<FakeLink> movedLinks = {{145.800e6, 99}, {437.5504e6, 88}};
    CHECK(findSavedLinkIndex(decLinks, 25544, movedLinks) == 1, "fallback matches frequency within 1 kHz");
    // Overwriting switches selection cleanly
    setSavedLink(saved, 25544, 145.825e6, 20);
    CHECK(findSavedLinkIndex(saved, 25544, issLinks) == 1, "updating saved link overrides previous choice");

    std::printf(failures ? "%d failures\n" : "passes_pick: all ok\n", failures);
    return failures ? 1 : 0;
}
