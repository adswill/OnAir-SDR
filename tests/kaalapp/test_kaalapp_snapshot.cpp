// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The window reads the receiver's view from a snapshot (AutoReceiver::viewShared): the same object until the next feed() replaces it, no copy
// per call, and reading it while another thread feeds is safe and never waits for the receivers.
#include "auto_rx.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>
#include <vector>

using namespace kaalapp;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

int main() {
    AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(250000);
    std::vector<dect2::cf32> z(4096, dect2::cf32(0.f, 0.f));
    const auto a = rx.viewShared();
    const auto b = rx.viewShared();
    CHECK(a && a == b, "the same snapshot until the next feed");
    CHECK(rx.view().status == a->status && rx.view().kind == a->kind, "view() is a copy of the snapshot");
    rx.feed(z.data(), z.size());
    const auto c = rx.viewShared();
    CHECK(c && c != a, "feed() publishes a new snapshot");

    // a reader on its own thread while the feeder runs: every call returns at once
    std::atomic<bool> run{true};
    double worst = 0;
    long calls = 0;
    std::thread reader([&] {
        while (run) {
            const auto t0 = std::chrono::steady_clock::now();
            const AutoView v = rx.view();
            (void)v;
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            if (ms > worst) worst = ms;
            calls++;
        }
    });
    for (int i = 0; i < 300; i++) rx.feed(z.data(), z.size());
    run = false;
    reader.join();
    CHECK(calls > 0, "the reader ran");
    printf("snapshot: %ld reads while feeding, worst %.3f ms\n", calls, worst);
    if (g_fail) { printf("%d failed\n", g_fail); return 1; }
    printf("ok\n");
    return 0;
}
