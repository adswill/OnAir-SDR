// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tests for natural string and numeric table sorting helpers (app/ui/table_sort.h, #1156).
#include "../../app/ui/table_sort.h"
#include <algorithm>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

static int failures = 0;
#define CHECK(c) do { if (!(c)) { failures++; std::cerr << "FAIL line " << __LINE__ << ": " << #c << '\n'; } } while (0)

int main() {
    using namespace tablesort;

    // Natural numeric ordering: 1, 2, 3, 10, 11, 12 rather than 1, 10, 11, 12, 2, 3.
    std::vector<std::string> nums = {"10", "2", "12", "1", "11", "3"};
    std::sort(nums.begin(), nums.end(), [](const std::string& a, const std::string& b) {
        return ordered(naturalCompare(a, b), true);
    });
    const std::vector<std::string> wantNums = {"1", "2", "3", "10", "11", "12"};
    CHECK(nums == wantNums);

    std::vector<std::string> chans = {"Ch 10", "ch 2", "Ch 1", "CH 11", "Ch 2a", "Ch 10b"};
    std::sort(chans.begin(), chans.end(), [](const std::string& a, const std::string& b) {
        return ordered(naturalCompare(a, b), true);
    });
    const std::vector<std::string> wantChans = {"Ch 1", "ch 2", "Ch 2a", "Ch 10", "Ch 10b", "CH 11"};
    CHECK(chans == wantChans);

    // Very large numbers do not overflow.
    CHECK(naturalCompare("9999999999999999999999", "10000000000000000000000") < 0);
    CHECK(naturalCompare("0002", "2") > 0);
    CHECK(naturalCompare("2", "2") == 0);
    CHECK(naturalCompare("", "a") < 0);
    CHECK(naturalCompare("a", "") > 0);
    CHECK(naturalCompare("", "") == 0);
    CHECK(naturalCompare("BBC", "bbc") == 0);

    // Numeric comparison including negative dBFS and NaN.
    CHECK(compareNum(-65.5, -42.0) < 0);
    CHECK(compareNum(88.1, 108.0) < 0);
    CHECK(compareNum(12.0, 12.0) == 0);
    CHECK(ordered(compareNum(25.0, 12.0), false));
    CHECK(ordered(compareNum(12.0, 25.0), false) == false);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(compareNum(nan, nan) == 0);
    CHECK(compareNum(nan, 1.0) > 0);
    CHECK(compareNum(1.0, nan) < 0);

    CHECK(compareBool(false, true) < 0);
    CHECK(compareBool(true, false) > 0);
    CHECK(compareBool(true, true) == 0);

    if (failures) {
        std::cerr << failures << " failure(s)\n";
        return 1;
    }
    std::cout << "table_sort: all passed\n";
    return 0;
}
