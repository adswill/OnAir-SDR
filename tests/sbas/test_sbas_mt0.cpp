// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SBAS message type 0 means "do not use this satellite" (audit G3-21): its values must not enter the table of fast corrections that the receiver may
// use, while the same data in a type 2 message does.
#include "dect2/sbas/sbas_msg.h"
#include "dect2/gnss/gnss_msg.h"
#include <cstdio>
#include <cstring>
#include <string>

using namespace dect2;
using namespace dect2::sbas;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

int main() {
    uint8_t d[212] = {}, m[250];
    putBits(d, 0, 2, 1); putBits(d, 2, 2, 1);          // IODF, IODP (message bits 14-17)
    putBits(d, 4, 12, 40);                              // PRC of slot 1: 5 m
    {
        Network net;
        sbasBuildMessage(0, 0, d, m);
        const std::string t = net.add(131, m, 0);
        const auto& g = net.geos().at(131);
        CHECK(!g.fast[0].valid, "MT0 value entered the correction table");
        CHECK(g.fastMessages == 0, "MT0 counted as a fast correction message (%d)", (int)g.fastMessages);
        CHECK(t.find("MT0") != std::string::npos, "text '%s'", t.c_str());
    }
    {
        Network net;
        sbasBuildMessage(0, 2, d, m);
        net.add(131, m, 0);
        const auto& g = net.geos().at(131);
        CHECK(g.fast[0].valid && g.fastMessages == 1, "a type 2 message should fill slot 1");
    }
    std::printf("%s: %d failure(s)\n", fails ? "test_sbas_mt0 FAILED" : "test_sbas_mt0 OK", fails);
    return fails ? 1 : 0;
}
