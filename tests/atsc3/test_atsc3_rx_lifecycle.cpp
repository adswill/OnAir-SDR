// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Issue #650: Atsc3Rx::selectService (user interface thread) dereferenced the receiver that stop()/start() (a restart, a rate change) delete on
// another thread. Part 1 holds selectService inside its use of the receiver and calls stop(): stop must wait for it and may not free the
// receiver under it. Part 2 switches services and the PLP mode in a tight loop while another thread restarts the receiver.
#include "dect2/atsc3/atsc3_rx.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

using namespace dect2;

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

int main() {
    const double rate = 6.144e6;
    {
        Atsc3Rx rx;
        rx.configure(rate);
        std::atomic<bool> inHook{false}, hookDone{false};
        rx.setUseHookForTest([&] {
            inHook = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(200));   // the user interface thread is inside the receiver for this long
            hookDone = true;
        });
        std::thread ui([&] { rx.selectService(1001); });
        while (!inHook) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        rx.stop();   // from the radio thread, while the selection is in progress
        CHECK(hookDone, "stop() waited for the service selection in progress before it freed the receiver");
        ui.join();
        rx.setUseHookForTest(nullptr);
        rx.selectService(1002);   // after the stop: no receiver, nothing to do
        rx.selectService(-1);
        rx.setDecodeAllPlps(true);
    }
    {
        Atsc3Rx rx;
        rx.configure(rate);
        std::atomic<bool> run{true};
        std::atomic<long> calls{0};
        std::thread ui([&] {
            int i = 0;
            while (run) {
                rx.selectService(i % 3 == 0 ? -1 : 1001 + (i & 1));
                rx.setDecodeAllPlps(i & 1);
                calls++; i++;
            }
        });
        for (int i = 0; i < 150; i++) {
            if (i % 3 == 0) rx.configure(rate + (i % 2) * 1000);
            else if (i % 3 == 1) rx.reset();
            else { rx.stop(); rx.configure(rate); }
        }
        run = false;
        ui.join();
        printf("  %ld interface calls over 150 restarts\n", calls.load());
        CHECK(calls > 0, "the interface thread ran");
        rx.stop();
    }
    printf(fails ? "FAILED\n" : "atsc3_rx_lifecycle OK\n");
    return fails ? 1 : 0;
}
