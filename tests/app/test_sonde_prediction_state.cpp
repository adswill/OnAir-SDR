// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 OnAir contributors

#include "../../app/sonde/sonde_prediction_state.h"
#include "../common/test_util.h"
#include <cmath>

int main() {
    sondemap::FrameClock clock;
    dect2::SondeInfo s;
    auto receive = [&](double wall, double age, double elapsed) {
        ++s.framesOk;
        s.firstHeardS = elapsed + age;
        s.lastHeardS = age;
        return clock.update(s, wall);
    };
    const double first = receive(1000.95, 0.05, 0);
    const double second = receive(1002.05, 0.15, 1);
    const double third = receive(1002.95, 0.05, 2);
    CHECK(std::fabs(first - 1000.9) < 1e-6, "first frame keeps its fractional time");
    CHECK(std::fabs(second - first - 1) < 1e-6 && std::fabs(third - second - 1) < 1e-6, "one-second frames across uneven redraws");
    s.lastHeardS += 23;
    s.firstHeardS += 23;
    CHECK(clock.update(s, 1025.95) == third, "no extra fix while silent");
    CHECK(std::fabs(clock.lastUnix + s.lastHeardS - 1025.95) < 1e-6, "silence counted once");
    CHECK(std::fabs(receive(1030.8, 0.2, 29) - first - 29) < 1e-6, "timing follows the receiver on reacquisition");
    s.hasTime = true;
    s.unixTime = 1040.5;
    CHECK(clock.update(s, 1050) == 1040.5, "a transmitted timestamp takes priority");

    sondemap::HearingRequest r;
    CHECK(r.due("A", true, 0), "initial search");
    r.start("A", true, 0);
    CHECK(!r.due("A", true, 1) && r.due("A", true, 31), "normal refresh interval");
    CHECK(r.due("A", false, 1) && r.due("B", true, 1), "spot setting or sonde changed");
    r.cancelled = true;
    CHECK(r.due("A", true, 2), "returning to a cancelled search requires a new result");
    r.start("A", false, 3);
    CHECK(!r.due("A", false, 4) && r.due("A", true, 4), "turning the spot back on starts a search");
    r.cancelled = true;
    CHECK(r.due("A", false, 4), "a changed prediction invalidates even a recent hearing calculation");
    return testSummary("sonde_prediction_state");
}
