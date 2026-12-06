// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// COSPAS-SARSAT country codes (audit G3-11, G3-12): 675 is Uganda, every MID of the ITU list that the ship MMSI table knows has a country here too,
// and a MID that is in no table never fails a decode: it shows as "MID nnn". Second generation: vessel identity and rotating field 0 in idText.
#include "dect2/marine/marine_mmsi.h"
#include "dect2/sarsat/sarsat_gen.h"
#include "dect2/sarsat/sarsat_proto.h"
#include "dect2/sarsat/sgb_proto.h"
#include <cstring>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::sarsat;
#include "../common/test_util.h"

int main() {
    CHECK(countryOfMid(675) == "Uganda", "675 is %s", countryOfMid(675).c_str());
    CHECK(countryOfMid(674) == "Tanzania" && countryOfMid(677) == "Tanzania", "Tanzania");
    // every MID of the ship table has a real country name here (no "MID nnn")
    int known = 0;
    for (int mid = 201; mid <= 775; mid++) {
        const char* c = marine::midCountry(mid);
        if (!c || !*c) continue;
        known++;
        const std::string s = countryOfMid(mid);
        CHECK(!s.empty() && s.compare(0, 4, "MID ") != 0, "MID %d has no country: '%s'", mid, s.c_str());
    }
    CHECK(known > 200, "only %d MIDs in the ship table", known);
    for (int mid : {355, 356, 357, 374, 359, 501, 607, 608, 618, 635}) CHECK(!countryOfMid(mid).empty() && countryOfMid(mid).compare(0, 4, "MID ") != 0, "MID %d", mid);
    // an unallocated MID is shown by number, never as an empty name
    CHECK(countryOfMid(299) == "MID 299", "299 is '%s'", countryOfMid(299).c_str());
    CHECK(countryOfMid(1).empty() && countryOfMid(800).empty(), "no MID outside 201-775");
    CHECK(midInItuRange(201) && midInItuRange(775) && !midInItuRange(200) && !midInItuRange(776) && !midInItuRange(0), "ITU range");

    // a beacon of a MID that was missing decodes, with its country
    for (int mid : {675, 355, 501, 607, 299}) {
        Spec sp;
        sp.mid = mid;
        std::vector<uint8_t> b = encode(sp);
        Beacon o;
        CHECK(decode(b, o) && o.valid && o.mid == mid && !o.country.empty(), "beacon of MID %d: '%s'", mid, o.country.c_str());
        if (mid == 675) CHECK(o.country == "Uganda", "Uganda beacon shows %s", o.country.c_str());
        if (mid == 299) CHECK(o.country == "MID 299", "unknown MID shows %s", o.country.c_str());
    }

    // second generation: MMSI and rotating field 0
    SgbSpec sg;
    sg.vesselType = 1;
    sg.vesselId = (123456789ull << 14);
    sg.rotId = 0;
    sg.rotData = (5ull << 38) | (30ull << 27) | (100ull << 17) | (5ull << 4);   // 5 h, 30 min, altitude code 100, battery 5, GNSS 0
    std::vector<uint8_t> b = sgbEncode(sg);
    Beacon o;
    CHECK(sgbDecode(b, o), "sgb decode");
    CHECK(o.idText.find("vessel MMSI 123456789") != std::string::npos, "vessel id: %s", o.idText.c_str());
    CHECK(o.idText.find("rotating field 0: 5 h since activation, last position 30 min old, altitude 1200 m, battery code 5") != std::string::npos, "rotating: %s", o.idText.c_str());
    sg.vesselType = 0; sg.rotId = 15;
    b = sgbEncode(sg);
    CHECK(sgbDecode(b, o) && o.idText.find("no vessel identity") != std::string::npos && o.idText.find("rotating field 15") != std::string::npos, "other rotating: %s", o.idText.c_str());
    return testSummary("sarsat_mid");
}
