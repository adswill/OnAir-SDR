// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Pure rules of the level bar (kit::levelBar): how the bar follows its value, the held peak, the clip lamp, the zones and the pixels the bar
// fills. No ImGui, so tests/app/test_level_logic.cpp covers them.
#pragma once
#include <algorithm>
#include <cmath>

namespace level {

inline float clamp01(float v) { return std::isfinite(v) ? std::min(1.f, std::max(0.f, v)) : 0.f; }

// The bar jumps up quickly and comes down slower, as a programme meter does, so a short burst is seen; the peak marker stays where the
// value was highest for kHold seconds, then sinks. A clip lights the end of the bar for kClipHold seconds.
struct Follow {
    static constexpr float kAttack = 0.03f, kRelease = 0.16f;     // time constants, seconds
    static constexpr float kHold = 1.2f, kFall = 0.5f;            // the peak marker: hold, then parts of the scale per second
    static constexpr float kClipHold = 2.0f;
    static constexpr float kEps = 0.002f;
    float v = 0, peak = 0, age = 0, clip = 0;   // clip: seconds the lamp still burns
    bool primed = false;

    // peakIn: the measured peak on the same scale, below 0 when there is none (the marker then follows the bar). move false: at once.
    // dt: the seconds since the last step
    void step(float target, float peakIn, bool clipped, float dt, bool move) {
        target = clamp01(target);
        const float top = std::max(target, peakIn < 0.f ? 0.f : clamp01(peakIn));
        dt = dt > 0.f ? dt : 0.f;
        clip = clipped ? kClipHold : std::max(0.f, clip - dt);   // by the clock, also over the time the bar was not drawn
        dt = std::min(dt, 0.25f);
        if (!primed || !move) { v = target; peak = top; age = 0; primed = true; }
        else {
            const float n = v + (target - v) * (1.f - std::exp(-dt / (target > v ? kAttack : kRelease)));
            v = std::fabs(target - n) <= kEps ? target : n;
            if (top >= peak) { peak = top; age = 0; }
            else { age += dt; if (age > kHold) peak = std::max(std::max(top, v), peak - kFall * dt); }
        }
    }
};

// the filled part of a bar `width` pixels wide: whole pixels, and how much of the next one is covered (0 .. 1), so that a slow level glides
struct Fill { float whole = 0, part = 0; };
inline Fill fill(float width, float frac) {
    const float x = std::max(0.f, width) * clamp01(frac);
    Fill f; f.whole = std::floor(x); f.part = x - f.whole;
    return f;
}

// 0 normal, 1 warn, 2 error: the zone a value is in; an edge at full scale (1) is no zone
inline int zone(float v, float warnAt, float errorAt) { return errorAt < 1.f && v >= errorAt ? 2 : warnAt < 1.f && v >= warnAt ? 1 : 0; }

// where a zone starts on a bar `width` pixels wide: a whole pixel, and a zone that exists keeps at least `least` pixels
inline float edge(float width, float at, float least) { return at < 1.f ? std::max(0.f, std::min(std::floor(width * clamp01(at)), width - least)) : width; }

}   // namespace level
