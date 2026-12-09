// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL_LOCK_DEBUG=1 prints one line per step of the lock sequence (wall milliseconds since the first line and the stream time in seconds), so a
// slow start can be located: first IQ, signal found, first good superframe, first audio.
#pragma once
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>

namespace kaalapp {

inline bool lockDebug() {
    static const bool on = [] { const char* e = std::getenv("KAAL_LOCK_DEBUG"); return e && *e && *e != '0'; }();
    return on;
}

inline void lockLog(const char* who, double streamSec, const char* fmt, ...) {
    if (!lockDebug()) return;
    static const auto t0 = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    char b[256];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    std::fprintf(stderr, "[lock %9.1f ms | stream %7.3f s] %s: %s\n", ms, streamSec, who, b);
}

}  // namespace kaalapp
