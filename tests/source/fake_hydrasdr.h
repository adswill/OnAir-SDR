// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the fake libhydrasdr records, read by test_hydrasdr.
#pragma once
#include <atomic>
#include <cstdint>
#ifdef _WIN32
#define FAKE_API extern "C" __declspec(dllexport)
#else
#define FAKE_API extern "C" __attribute__((visibility("default")))
#endif
struct FakeHydra {
    std::atomic<int> opens{0}, closes{0}, rate{0}, linearity{-1}, sensitivity{-1}, lna{-1}, mixer{-1}, vga{-1};
    std::atomic<int> bias{-1}, port{-1}, biasCalls{0}, portCalls{0}, biasAtClose{-1};
    std::atomic<uint64_t> freq{0};
    std::atomic<bool> unplugged{false};
};
FAKE_API FakeHydra* fake_hydra();
