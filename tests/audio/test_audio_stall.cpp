// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// AudioStallWatch: a sound output that stops asking for sound is opened again, a healthy one never.
#include "dect2/audio/audio_stall.h"
#include <cstdio>

using dect2::AudioStallWatch;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

// writes every 100 ms for `ms`; returns when the watch first asks for a reopen, -1 never
static int64_t run(AudioStallWatch& w, int64_t from, int64_t ms, bool callbacksMove, bool silent) {
    for (int64_t t = from; t <= from + ms; t += 100)
        if (w.check(callbacksMove ? (uint64_t)(t / 20) : 7u, silent, t)) return t - from;
    return -1;
}

int main() {
    { AudioStallWatch w; CHECK(run(w, 1000, 60000, true, false) == -1); }
    { AudioStallWatch w; CHECK(run(w, 1000, 60000, false, false) == AudioStallWatch::kStallMs); }
    { AudioStallWatch w; CHECK(run(w, 1000, 60000, true, true) == AudioStallWatch::kSilentMs); }
    {   // nothing was written for a while: no verdict from the first call after the gap
        AudioStallWatch w;
        CHECK(!w.check(7, false, 1000));
        CHECK(!w.check(7, false, 9000));
        CHECK(run(w, 9100, 60000, false, false) == AudioStallWatch::kStallMs - 100);
    }
    {   // after a reopen the count starts over
        AudioStallWatch w;
        CHECK(run(w, 1000, 60000, false, false) >= 0);
        CHECK(run(w, 3100, 60000, false, false) == AudioStallWatch::kStallMs);
    }
    printf(fails ? "FAILED\n" : "OK\n");
    return fails ? 1 : 0;
}
