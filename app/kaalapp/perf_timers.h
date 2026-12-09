// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Developer timers for the window thread of onair-kaal. KAAL_PERF=1 in the environment turns them on (off: one cached flag test per scope, nothing
// else). Every 5 s perf::report() prints, per section, the calls, the average and the largest time in milliseconds. Window thread only.
#pragma once
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace kaalapp::perf {

struct Stat { const char* name = ""; double sum = 0, max = 0; long n = 0; };

inline bool on() { static const bool v = std::getenv("KAAL_PERF") && std::getenv("KAAL_PERF")[0] == '1'; return v; }
inline std::vector<Stat*>& all() { static std::vector<Stat*> v; return v; }
inline Stat* stat(const char* name) {
    if (!on()) return nullptr;
    Stat* s = new Stat;
    s->name = name;
    all().push_back(s);
    return s;
}
inline double nowMs() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
inline void add(Stat* s, double ms) { if (!s) return; s->sum += ms; s->n++; if (ms > s->max) s->max = ms; }

struct Scope {
    Stat* s; double t0;
    explicit Scope(Stat* st) : s(st), t0(st ? nowMs() : 0) {}
    ~Scope() { if (s) add(s, nowMs() - t0); }
};

// True once per 5 s: prints and clears the sums (extra: appended to the header line, e.g. draw call counts).
inline double& lastReport() { static double last = nowMs(); return last; }
inline bool due() { return on() && nowMs() - lastReport() >= 5000; }
inline void report(const char* extra = "") {
    double& last = lastReport();
    const double t = nowMs();
    fprintf(stderr, "[kaal-perf] %.1f s %s\n", (t - last) / 1000, extra);
    for (Stat* s : all()) {
        if (s->n) fprintf(stderr, "[kaal-perf]   %-24s n=%-5ld avg %7.3f ms  max %7.3f ms\n", s->name, s->n, s->sum / (double)s->n, s->max);
        s->sum = 0; s->max = 0; s->n = 0;
    }
    last = t;
}

}  // namespace kaalapp::perf

#define KAAL_PERF_CAT2(a, b) a##b
#define KAAL_PERF_CAT(a, b) KAAL_PERF_CAT2(a, b)
// KAAL_PERF("name") times the rest of the enclosing block
#define KAAL_PERF(name) static ::kaalapp::perf::Stat* KAAL_PERF_CAT(kperfS, __LINE__) = ::kaalapp::perf::stat(name); ::kaalapp::perf::Scope KAAL_PERF_CAT(kperfC, __LINE__)(KAAL_PERF_CAT(kperfS, __LINE__))
