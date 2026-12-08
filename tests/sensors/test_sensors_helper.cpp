// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Sub-GHz sensors and the decoder program: it is missing, it ends while the receiver runs, a bad flex definition, numbers in full precision.
#include "dect2/sensors/sensors_rx.h"
#include "dect2/sensors/sensors_tel.h"
#include "dect2/sensors/sensors_gen.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
using namespace dect2;
#include "../common/test_util.h"

static void setHelper(const char* path) {   // null: the program next to this one
#ifdef _WIN32
    _putenv_s("ONAIR_RTL433", path ? path : "");
#else
    if (path) setenv("ONAIR_RTL433", path, 1);
    else unsetenv("ONAIR_RTL433");
#endif
}

static void feedAll(SensorsReceiver& rx, const std::vector<cf32>& x) {
    for (size_t o = 0; o < x.size(); o += 8192) rx.feed(x.data() + o, std::min<size_t>(8192, x.size() - o));
}

static void pause(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

int main() {
    const std::vector<cf32> x = sensorsOokSignal(sensorsNexusPulses(0x6a, 1, true, 21.4, 47, 12), 250e3, 0.5, 20000, 60000);

    // not there: the receiver says so and feed() carries on
    {
        setHelper("no-such-folder/onair-rtl433");
        SensorsReceiver rx;
        rx.configure(250e3);
        SensorsTelemetry t;
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 100 && t.problem.empty(); i++) { feedAll(rx, x); pause(20); rx.telemetry(t, 0); }
        for (int i = 0; i < 50; i++) feedAll(rx, x);   // more than the queue holds
        const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        CHECK(!t.problem.empty() && t.devices.empty(), "a missing program is reported");
        CHECK(sec < 20, "feed does not wait for a missing program (%.1f s)", sec);
        CHECK(!SensorsReceiver::checkFlexSpec("n=a,m=OOK_PWM,s=300,l=600,r=2000").empty(), "no flex check without the program");
        setHelper(nullptr);
    }

    // it ends and is started again
    {
        SensorsReceiver rx;
        std::string json;
        rx.setJsonCallback([&](const std::string& j) { json = j; });
        rx.configure(250e3);
        SensorsTelemetry t;
        feedAll(rx, x);
        rx.flush();
        rx.telemetry(t, 0);
        CHECK(t.devices.size() == 1 && t.problem.empty(), "decodes: %zu sensors, '%s'", t.devices.size(), t.problem.c_str());
        // shown with three decimals, kept in full
        CHECK(json.find("\"temperature_C\":21.400,") != std::string::npos, "message text: %s", json.c_str());
        if (!t.devices.empty()) {
            const double r = t.devices[0].rssiDb * 1000.0, s = t.devices[0].snrDb * 1000.0;
            CHECK(std::fabs(r - std::round(r)) > 0.01 || std::fabs(s - std::round(s)) > 0.01, "levels in full: %.9f %.9f", r / 1000, s / 1000);
        }
        rx.killDecoderProgram();
        pause(500);
        rx.clearResults();
        feedAll(rx, x);
        rx.flush();
        rx.telemetry(t, 0);
        CHECK(t.devices.size() == 1 && t.problem.empty(), "decodes again: %zu sensors, '%s'", t.devices.size(), t.problem.c_str());
    }

    // flex definitions are tried before they are used
    {
        CHECK(SensorsReceiver::checkFlexSpec("n=a,m=OOK_PWM,s=300,l=600,r=2000").empty(), "a good definition");
        CHECK(!SensorsReceiver::checkFlexSpec("n=a,m=NO_SUCH,s=300,l=600,r=2000").empty(), "a bad modulation");
        CHECK(!SensorsReceiver::checkFlexSpec("nonsense").empty(), "nonsense");
        SensorsReceiver rx;
        CHECK(rx.setCustomDecoders({"nonsense", "n=a,m=OOK_PWM,s=300,l=600,r=2000"}) == 1, "only the good one is taken");
    }
    return testSummary("sensors helper");
}
