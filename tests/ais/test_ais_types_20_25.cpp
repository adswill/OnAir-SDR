// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// AIS messages 20, 22, 23 and 25 decode their fields (ITU-R M.1371-5, audit G3-7), and 971 / 973 are not device MMSIs (audit G3-25).
#include "dect2/ais/ais_proto.h"
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
using namespace dect2::ais;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

struct W {
    Bits b;
    explicit W(size_t n, int type, uint32_t mmsi) : b(n, 0) { put(0, 6, (uint64_t)type); put(8, 30, mmsi); }
    void put(size_t pos, int len, uint64_t v) { for (int i = 0; i < len; i++) b[pos + (size_t)i] = (uint8_t)((v >> (len - 1 - i)) & 1u); }
    void sput(size_t pos, int len, int64_t v) { put(pos, len, (uint64_t)v & ((1ull << len) - 1)); }
};
static bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

int main() {
    {   // 20: two reservations
        W w(160, 20, 2190000);
        w.put(40, 12, 100); w.put(52, 4, 3); w.put(56, 3, 5); w.put(59, 11, 750);
        w.put(70, 12, 200); w.put(82, 4, 2); w.put(86, 3, 1); w.put(89, 11, 375);
        AisMsg m;
        CHECK(decodeMessage(w.b, m) && m.valid, "type 20 decode");
        CHECK(has(m.text, "[offset 100 number 3 timeout 5 min increment 750]") && has(m.text, "[offset 200 number 2 timeout 1 min increment 375]"), "type 20 text '%s'", m.text.c_str());
    }
    {   // 22: area
        W w(168, 22, 3660000);
        w.put(40, 12, 2087); w.put(52, 12, 2088); w.put(64, 4, 1); w.put(68, 1, 1);
        w.sput(69, 18, -70 * 600); w.sput(87, 17, 42 * 600); w.sput(104, 18, -71 * 600); w.sput(122, 17, 41 * 600);
        w.put(142, 3, 2);
        AisMsg m;
        CHECK(decodeMessage(w.b, m) && m.valid, "type 22 decode");
        CHECK(has(m.text, "channel A 2087 B 2088") && has(m.text, "low power") && has(m.text, "NE 42.000,-70.000 SW 41.000,-71.000") && has(m.text, "zone size 3 nm"), "type 22 text '%s'", m.text.c_str());
    }
    {   // 23
        W w(160, 23, 3660000);
        w.sput(40, 18, 10 * 600); w.sput(58, 17, 55 * 600); w.sput(75, 18, 9 * 600); w.sput(93, 17, 54 * 600);
        w.put(110, 4, 6); w.put(114, 8, 70); w.put(146, 4, 4); w.put(150, 4, 7);
        AisMsg m;
        CHECK(decodeMessage(w.b, m) && m.valid, "type 23 decode");
        CHECK(has(m.text, "NE 55.000,10.000 SW 54.000,9.000") && has(m.text, "report interval 1 min") && has(m.text, "quiet time 7 min"), "type 23 text '%s'", m.text.c_str());
    }
    {   // 25: addressed, structured
        W w(168, 25, 3660000);
        w.put(38, 1, 1); w.put(39, 1, 0); w.put(40, 30, 227123456); w.put(70, 10, 1); w.put(80, 6, 31);
        AisMsg m;
        CHECK(decodeMessage(w.b, m) && m.valid, "type 25 decode");
        CHECK(m.destMmsi == 227123456 && m.dac == 1 && m.fi == 31, "type 25 fields %u %d %d", m.destMmsi, m.dac, m.fi);
    }
    CHECK(mmsiPlausible(970123456) && mmsiPlausible(972123456) && mmsiPlausible(974123456), "970 972 974");
    CHECK(!mmsiPlausible(971123456) && !mmsiPlausible(973123456), "971 and 973 are unassigned");
    std::printf("%s: %d failure(s)\n", fails ? "test_ais_types_20_25 FAILED" : "test_ais_types_20_25 OK", fails);
    return fails ? 1 : 0;
}
