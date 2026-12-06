// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// platform.h fecWorkerCap: LDPC worker pools on big.LITTLE phones are held to the big cores and at most three (issue #758);
// uniform machines and "no workers" (decode inline) are left alone.
#include "dect2/common/platform.h"
#include <cstdio>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

int main() {
    using dect2::fecWorkerCap;
    CHECK(fecWorkerCap(4, 8, false) == 4);   // desktop: unchanged
    CHECK(fecWorkerCap(6, 4, false) == 6);
    CHECK(fecWorkerCap(0, 4, true) == 0);    // inline decoding stays inline
    CHECK(fecWorkerCap(4, 4, true) == 3);    // phone with four big cores: three, not four
    CHECK(fecWorkerCap(6, 8, true) == 3);
    CHECK(fecWorkerCap(4, 2, true) == 2);    // two big cores: two workers
    CHECK(fecWorkerCap(4, 1, true) == 1);
    CHECK(fecWorkerCap(4, 0, true) == 1);    // never zero when workers were asked for
    CHECK(fecWorkerCap(1, 4, true) == 1);    // never raised above the request
    const int n = dect2::fecWorkers(4);
    CHECK(n >= 1 && n <= 4);
    std::printf(fails ? "FAILED\n" : "ok\n");
    return fails ? 1 : 0;
}
