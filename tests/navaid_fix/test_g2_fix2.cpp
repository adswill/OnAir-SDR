// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Regression tests for the G2a / G2b audit rows fixed in feat52-g2fix2.
#include "dect2/acars/acars_datis.h"
#include "dect2/avroad/avroad_proto.h"
#include "dect2/uat/uat_proto.h"
#include "dect2/uat/uat_tel.h"
#include "dect2/uat/uat_track.h"
#include <cstdio>
#include <string>

using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

int main() {
    {   // G2a-14: without the cap and the age limit the D-ATIS book keeps one row per airport forever (1200 rows here)
        DatisBook b;
        for (int i = 0; i < 1200; i++) {
            char t[160]; snprintf(t, sizeof t, "%c%c%c%c ARR ATIS INFO A 0620Z\nWIND 270 AT 10", 'A' + i % 26, 'A' + i / 26 % 26, 'A' + i / 676, 'A');
            b.addText(t, 1000 + i, "ACARS");
        }
        CHECK(b.rows().size() <= 500, "D-ATIS rows capped: %zu", b.rows().size());
        b.addText("ZZZZ ARR ATIS INFO A 0620Z\nWIND 270 AT 10", 1000 + 10 * 3600, "ACARS");   // 10 h later: every older reply is stale
        CHECK(b.rows().size() == 1, "stale D-ATIS rows expire: %zu", b.rows().size());
    }
    {   // G2a-15: the UAT table had no hard cap, so 12000 distinct addresses inside the expiry time all stayed
        UatTracker t;
        t.setExpiry(3600);
        for (uint32_t i = 1; i <= 12000; i++) {
            UatDecoded d; d.kind = UatDecoded::Kind::Adsb; d.ac.icao = i;
            t.apply(d, -20.f, 100.0 + i * 0.001);
        }
        UatTelemetry out; t.snapshot(out, 120.0);
        CHECK(out.aircraftCount <= 10000, "UAT aircraft capped: %u", out.aircraftCount);
    }
    {   // G2b-19: a FANET service frame with no sensor flag (only the gateway bit) lost its position because the code asked for (h & 0x7E) != 0
        const uint8_t f[] = {0x04, 0x01, 0x34, 0x12, 0x80, 0x00, 0x10, 0x00, 0x00, 0x20, 0x00};
        const avroad::FanetFrame r = avroad::fanetParse(f, sizeof f);
        CHECK(r.valid && r.type == 4 && r.hasPos, "FANET service position with only the gateway bit");
    }
    return fails ? 1 : 0;
}
