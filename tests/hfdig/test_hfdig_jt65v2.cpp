// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// JT65v2 prefix / suffix messages (tables from WSJT-X lib/packjt.f90, lib/pfx.f90) and unpack77 with reserved i3 / n3 values.
#include "../../core/src/hfdig/hfdig_ftx_int.h"
#include "../../core/src/hfdig/hfdig_wsjt_int.h"
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
using namespace dect2::wsjt;
#include "../common/test_util.h"

static void setNc1(uint8_t* s, long nc1) {
    s[0] = (uint8_t)((nc1 >> 22) & 63); s[1] = (uint8_t)((nc1 >> 16) & 63); s[2] = (uint8_t)((nc1 >> 10) & 63); s[3] = (uint8_t)((nc1 >> 4) & 63);
    s[4] = (uint8_t)(4 * (nc1 & 15) + (s[4] & 3));
}
static long nch(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'Z' ? c - 'A' + 10 : 36; }
static long base37(const char* t, int n) { long k = 0; for (int i = 0; i < n; i++) k = 37 * k + nch(t[i]); return k; }

int main() {
    uint8_t s[12];
    CHECK(packJt72("K1ABC K1ABC FN42", s), "pack");
    struct C { long base; const char* psfx; int len; const char* want; };
    const C cs[] = {{262178563, "PJ4 ", 4, "CQ PJ4/K1ABC FN42"}, {264002072, "VP8 ", 4, "QRZ VP8/K1ABC FN42"}, {265825581, "KH6 ", 4, "DE KH6/K1ABC FN42"},
                    {267649090, "QRP", 3, "CQ K1ABC/QRP FN42"}, {267698375, "ABC", 3, "QRZ K1ABC/ABC FN42"}, {267747660, "123", 3, "DE K1ABC/123 FN42"}};
    for (const C& c : cs) {
        uint8_t t[12];
        memcpy(t, s, 12);
        setNc1(t, c.base + base37(c.psfx, c.len));
        const std::string m = unpackJt72(t);
        CHECK(m == c.want, "\"%s\" expected \"%s\"", m.c_str(), c.want);
    }
    {   // an add-on prefix of the WSJT table rides in the grid field: "VP8/W1XYZ K1ABC" (k <= 450) and "W1XYZ VP8/K1ABC" (k > 450)
        int ng = 0;
        for (int pass = 0; pass < 2; pass++) {
            const int k = 300 + (pass ? 450 : 0);   // "VP8" is the 300th of the 339 prefixes
            const int q = (k - 1) / 5;
            char g[5] = {(char)('A' + q / 10), 'R', (char)('0' + q % 10), (char)('5' + (k - 1) % 5), 0};
            CHECK(packGrid15(g, ng), "grid");
            uint8_t a[12], b[12];
            packJt72("W1XYZ K1ABC FN42", a);
            packJt72("W1XYZ K1ABC FN42", b);
            const long nc1 = ((long)a[0] << 22) + ((long)a[1] << 16) + ((long)a[2] << 10) + ((long)a[3] << 4) + ((a[4] >> 2) & 15);
            (void)nc1;
            a[9] = (uint8_t)((a[9] & 0x30) | ((ng >> 12) & 15)); a[10] = (uint8_t)((ng >> 6) & 63); a[11] = (uint8_t)(ng & 63);
            const std::string m = unpackJt72(a);
            CHECK(m == (pass ? "W1XYZ VP8/K1ABC" : "VP8/W1XYZ K1ABC"), "k %d: \"%s\"", k, m.c_str());
        }
    }
    {   // unpack77 with reserved i3 / n3 and random bits: reserved types give nothing, nothing crashes
        std::mt19937 rng(3);
        dect2::ftx::CallHash hash;
        for (int i = 0; i < 20000; i++) {
            uint8_t b[77];
            for (auto& v : b) v = (uint8_t)(rng() & 1);
            const int i3 = rng() % 8, n3 = rng() % 8;
            for (int k = 0; k < 3; k++) { b[74 + k] = (uint8_t)((i3 >> (2 - k)) & 1); b[71 + k] = (uint8_t)((n3 >> (2 - k)) & 1); }
            const std::string u = dect2::ftx::unpack77(b, &hash);
            if (i3 == 6 || i3 == 7 || (i3 == 0 && (n3 == 2 || n3 == 6 || n3 == 7))) CHECK(u.empty(), "i3 %d n3 %d gave \"%s\"", i3, n3, u.c_str());
            CHECK(u.size() < 80, "length");
        }
    }
    printf(fails ? "jt65v2: %d FAILED\n" : "jt65v2: all passed\n", fails);
    return fails ? 1 : 0;
}
