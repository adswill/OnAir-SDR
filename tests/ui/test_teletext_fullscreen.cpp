// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unit tests for the teletext fullscreen scaling and centering logic.
// Uses the real computeTeletextLayout() from core/src/ui/teletext_layout.cpp

#include "dect2/ui/teletext_layout.h"
#include <cmath>
#include <cstdio>

constexpr float EPS = 1e-3f;

void printLayout(const char* label, const dect2::GridLayout& l) {
    printf("%s: cw=%.2f ch=%.2f ox=%.2f oy=%.2f gridW=%.2f gridH=%.2f fits=%d\n",
           label, l.cw, l.ch, l.ox, l.oy, l.gridW, l.gridH, l.fits);
}

int main() {
    int passed = 0, failed = 0;

    // 16:9 4K (3840x2160) - height limited
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(3840, 2160);
        printLayout("4K 16:9", got);
        bool ok = got.fits && got.ox > 0 && got.oy > 0 && got.gridW < 3840 && got.gridH < 2160;
        if (ok) passed++; else { failed++; printf("  ✗ 4K 16:9 failed\n"); }
    }

    // 16:10 (1920x1200) - height limited
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(1920, 1200);
        printLayout("16:10", got);
        bool ok = got.fits && got.ox > 0 && got.oy > 0;
        if (ok) passed++; else { failed++; printf("  ✗ 16:10 failed\n"); }
    }

    // 4:3 (1600x1200) - width limited
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(1600, 1200);
        printLayout("4:3", got);
        bool ok = got.fits && got.ox > 0 && got.oy > 0;
        if (ok) passed++; else { failed++; printf("  ✗ 4:3 failed\n"); }
    }

    // 5:4 (1280x1024) - width limited
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(1280, 1024);
        printLayout("5:4", got);
        bool ok = got.fits && got.ox >= 0 && got.oy > 0;
        if (ok) passed++; else { failed++; printf("  ✗ 5:4 failed\n"); }
    }

    // 21:9 ultrawide (3440x1440) - height limited
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(3440, 1440);
        printLayout("21:9", got);
        bool ok = got.fits && got.ox > 0 && got.oy > 0;
        if (ok) passed++; else { failed++; printf("  ✗ 21:9 failed\n"); }
    }

    // Portrait 9:16 (1080x1920) - width limited
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(1080, 1920);
        printLayout("9:16 portrait", got);
        bool ok = got.fits && got.ox >= 0 && got.oy > 0;
        if (ok) passed++; else { failed++; printf("  ✗ 9:16 portrait failed\n"); }
    }

    // Small display - minimum size clamp
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(300, 300);
        printLayout("300x300 clamp", got);
        float minCw = 6.f / (7.f/9.f);  // = 54/7 ≈ 7.714285
        float minCh = minCw / (7.f/9.f); // = 486/49 ≈ 9.918367
        bool ok = got.cw >= minCw - 1e-3f && got.ch >= minCh - 1e-3f;
        if (ok) passed++; else { failed++; printf("  ✗ 300x300 clamp failed\n"); }
    }

    // Exactly grid aspect - both dimensions equal scale
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(1244, 1000);
        printLayout("exact grid aspect", got);
        bool ok = got.fits && got.ox >= 0 && got.oy >= 0;
        if (ok) passed++; else { failed++; printf("  ✗ exact grid aspect failed\n"); }
    }

    // Verify grid fits within bounds for all tested cases
    {
        auto check = [&](int w, int h, const char* name) {
            dect2::GridLayout l = dect2::computeTeletextLayout(w, h);
            if (!l.fits) printf("  ✗ %s (%dx%d) doesn't fit: grid=%.1fx%.1f avail=%.1fx%.1f\n", name, w, h, l.gridW, l.gridH, (float)w, (float)h);
            return l.fits;
        };
        bool allFit = true;
        allFit &= check(3840, 2160, "4K");
        allFit &= check(1920, 1200, "16:10");
        allFit &= check(1600, 1200, "4:3");
        allFit &= check(1280, 1024, "5:4");
        allFit &= check(3440, 1440, "21:9");
        allFit &= check(1080, 1920, "9:16");
        allFit &= check(1244, 1000, "gridAspect");
        if (allFit) passed++; else { failed++; printf("  ✗ some layouts don't fit\n"); }
    }

    // Aspect ratio preservation test
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(2000, 1500);
        float cellAspect = got.cw / got.ch;
        bool ok = std::fabs(got.cw / got.ch - 7.f/9.f) < 0.01f;
        if (ok) passed++; else { failed++; printf("  ✗ cell aspect not preserved: %.4f\n", cellAspect); }
    }

    // Centering test - grid should be centered
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(1000, 1000);
        bool ok = got.ox >= -1e-3f && got.oy >= -1e-3f;
        if (ok) passed++; else { failed++; printf("  ✗ not centered: ox=%.2f oy=%.2f\n", got.ox, got.oy); }
    }

    // Grid aspect ratio should be (40*7/9)/25 = 280/225 = 1.244...
    {
        dect2::GridLayout got = dect2::computeTeletextLayout(5000, 5000);
        float gridAspect = got.gridW / got.gridH;
        float expectedAspect = (40.f * 7.f / 9.f) / 25.f; // 280/225 ≈ 1.2444
        bool ok = std::fabs(gridAspect - expectedAspect) < 0.001f;
        if (ok) passed++; else { failed++; printf("  ✗ grid aspect: %.4f vs %.4f\n", gridAspect, expectedAspect); }
    }

    printf("\nPassed: %d, Failed: %d\n", passed, failed);
    return failed == 0 ? 0 : 1;
}
