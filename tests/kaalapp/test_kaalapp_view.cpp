// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The pure helpers of the onair-kaal receive view: channel width of the profile, rounding a click to the step, snapping to the strongest carrier.
#include "settings.h"
#include "../../app/ui/freq_digits.h"
#include <cmath>
#include <cstdio>
#include <vector>

namespace rxview {
double channelBandwidthHz(const kaalapp::Settings& s);
double snapToPeak(const std::vector<float>& spec, double centreHz, double spanHz, double hz, double halfRangeHz);
double roundToStep(double hz, double stepHz);
double captureBoxHz(double signalBwHz);
double signalPosHz(double centreHz, double cfoHz);
bool signalInBox(double centreHz, double cfoHz, double boxHz, double signalBwHz);
struct Box { double lo, hi, centre; };
Box ghostBox(double hz, double stepHz, double boxHz);
}

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main() {
    kaalapp::Settings s;
    s.tx.frame = 3; s.tx.bitrate = 16;
    CHECK(rxview::channelBandwidthHz(s) == 10e3);
    s.tx.bitrate = 24;
    CHECK(rxview::channelBandwidthHz(s) == 20e3);
    s.tx.frame = 4;
    CHECK(rxview::channelBandwidthHz(s) == 20e3);
    CHECK(std::fabs(rxview::roundToStep(144.80731e6, 12500) - 144.8125e6) < 1);
    std::vector<float> sp(1001, -90.f);   // 1 MHz span, 1 kHz per bin, centre 100 MHz
    sp[600] = -40.f;                       // 100.1 MHz
    CHECK(std::fabs(rxview::snapToPeak(sp, 100e6, 1e6, 100.09e6, 30e3) - 100.1e6) < 1);
    // the capture box is 1.5 times the signal; the signal may sit anywhere inside it
    CHECK(rxview::captureBoxHz(20e3) == 30e3);
    CHECK(rxview::captureBoxHz(10e3) == 15e3);
    CHECK(rxview::signalPosHz(144.8e6, -3200) == 144.8e6 - 3200);
    CHECK(rxview::signalInBox(144.8e6, 0, 30e3, 20e3));
    CHECK(rxview::signalInBox(144.8e6, 5e3, 30e3, 20e3));      // 5 + 10 = 15 kHz: touches the edge
    CHECK(!rxview::signalInBox(144.8e6, 5.1e3, 30e3, 20e3));
    CHECK(rxview::signalInBox(144.8e6, -2.5e3, 15e3, 10e3));
    CHECK(!rxview::signalInBox(144.8e6, 2.6e3, 15e3, 10e3));
    {   // the ghost box: centred on the cursor frequency rounded to the step, same width as the tuned box
        const rxview::Box g = rxview::ghostBox(144.8073e6, 12500, 30e3);
        CHECK(std::fabs(g.centre - 144.8125e6) < 1);
        CHECK(std::fabs((g.hi - g.lo) - 30e3) < 1e-6);
        CHECK(std::fabs((g.lo + g.hi) / 2 - g.centre) < 1e-6);
    }
    {   // typing over the hovered digit of the readout (digits 3..10 = 10^9 .. 10^2 Hz, so the first '1' of 144.0000 MHz is index 4)
        const int first = 3, last = 10;
        fdigits::TypeResult t = fdigits::typeOver(144000000LL, 4, 4, first, last);
        CHECK(t.hz == 444000000LL && t.next == 5);
        t = fdigits::typeOver(t.hz, t.next, 2, first, last);
        CHECK(t.hz == 424000000LL && t.next == 6);
        t = fdigits::typeOver(t.hz, t.next, 3, first, last);
        CHECK(t.hz == 423000000LL && t.next == 7);
        t = fdigits::typeOver(t.hz, last, 7, first, last);   // the last digit: replaced, the cursor stays
        CHECK(t.hz == 423000700LL && t.next == last);
        t = fdigits::typeOver(144000000LL, first, 9, first, last);   // the top digit may go to 9 (9 * 1000 MHz)
        CHECK(t.hz == 9144000000LL);
        CHECK(fdigits::moveCursor(first, -1, first, last) == first);
        CHECK(fdigits::moveCursor(last, 1, first, last) == last);
        CHECK(fdigits::moveCursor(5, -1, first, last) == 4 && fdigits::moveCursor(5, 1, first, last) == 6);
    }
    return fails ? 1 : 0;
}
