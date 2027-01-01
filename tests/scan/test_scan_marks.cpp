// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The memory scan's Lockout and Priority marks are written into the memory and read back (app/scan/scan_marks.h).
#include "../../app/scan/scan_marks.h"
#include <cstdio>

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

int main() {
    dect2::MemoryBank b;
    dect2::Memory a; a.freqHz = 145500000; a.mode = "fm";
    dect2::Memory c = a; c.freqHz = 446006250;
    const uint64_t ida = b.add(a).id, idc = b.add(c).id;
    bool lk = true, pr = true;
    CHECK(scanmarks::write(b, ida, true, true));
    scanmarks::read(*b.find(ida), lk, pr);
    CHECK(lk && pr);
    CHECK(scanmarks::write(b, idc, false, true));   // the priority moves, the other lockout stays
    scanmarks::read(*b.find(ida), lk, pr);
    CHECK(lk && !pr);
    scanmarks::read(*b.find(idc), lk, pr);
    CHECK(!lk && pr);
    CHECK(!scanmarks::write(b, idc, false, true));   // nothing new: no save
    CHECK(scanmarks::write(b, ida, false, false));
    scanmarks::read(*b.find(ida), lk, pr);
    CHECK(!lk && !pr);
    scanmarks::read(*b.find(idc), lk, pr);
    CHECK(pr);   // clearing a tick leaves the others
    CHECK(!scanmarks::write(b, 999999, true, true));
    std::printf(failures ? "%d failures\n" : "scan_marks: all ok\n", failures);
    return failures ? 1 : 0;
}
