// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The side MESSAGES list hides what the table hides (app/pager/pager_hide.h).
#include "../../app/pager/pager_hide.h"
#include <cstdio>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main() {
    using namespace pagerhide;
    CHECK(byAddress(false, true, false, false) == Why::Shown);
    CHECK(byAddress(false, false, false, false) == Why::Protocol);
    CHECK(byAddress(false, true, true, false) == Why::Ignored);
    CHECK(byAddress(false, true, true, true) == Why::Shown);
    CHECK(byAddress(true, false, true, false) == Why::Shown);   // five-tone calls: exempt
    CHECK(!byContent(false, false, false, false, true));
    CHECK(byContent(false, true, false, false, false));
    CHECK(byContent(false, false, true, true, true));
    CHECK(!byContent(true, false, true, true, true));
    if (fails) { printf("test_pager_hide: %d failure(s)\n", fails); return 1; }
    printf("test_pager_hide: all checks passed\n");
    return 0;
}
