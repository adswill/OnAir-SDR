// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sound buffer while a radio delivers unevenly (SimTX): start and restart levels, the catch-up limit, and the delivery meter. AudioOut's
// render() is called directly, no sound card is opened.
#include "../../core/src/audio/audioout_impl.h"
#include "dect2/audio/bursty_input.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static std::unique_ptr<AudioOut::Impl> card(bool receive, int threshold) {
    auto p = std::make_unique<AudioOut::Impl>();
    p->frames = 1 << 17;
    p->ring.assign(p->frames * 2, 0.1f);
    p->receive = receive;
    p->startThreshold = threshold;
    return p;
}
// a delivery gap of `gapMs` at the end of every second (then the missing sound at once), 10 ms steps; returns the number of times the sound stopped
static int dropouts(AudioOut::Impl& p, int gapMs, int seconds) {
    std::vector<float> out(2 * 480);
    int owed = 0;
    for (int step = 0; step < seconds * 100; step++) {
        owed += 480;
        if (step % 100 < 100 - gapMs / 10) { p.w.fetch_add((uint64_t)owed); owed = 0; }
        p.render(out.data(), 480);
    }
    return p.underruns.load();
}

int main() {
    std::vector<float> out(2 * 480);
    CHECK(!BurstyInput::active(), "no such radio yet");
    {   // as before without such a radio
        auto p = card(true, 4800);
        p->w = 4800; p->render(out.data(), 480);
        CHECK(p->playing.load(), "starts at the mode's own level");
        CHECK(p->startThreshold.load() == 38400, "restart level %d, want 38400", p->startThreshold.load());
    }
    {   // loud sound with a pause (#1048): the level found before the pause holds after it
        auto p = card(true, 4800);
        std::fill(p->ring.begin(), p->ring.end(), 0.9f);
        p->w = 48000;
        for (int i = 0; i < 100; i++) p->render(out.data(), 480);
        const float settled = p->leveler.gain();   // not the sound itself: test runs are muted (DECT2_MUTE)
        CHECK(settled < 0.5f, "loud sound is turned down, gain %.3f", settled);
        p->render(out.data(), 480);   // runs dry
        CHECK(!p->playing.load(), "a pause");
        p->w = p->r.load() + 38400;
        p->render(out.data(), 480);
        CHECK(p->playing.load() && p->leveler.gain() < 1.2f * settled, "gain after a pause %.3f, before %.3f", p->leveler.gain(), settled);
    }
    const int before = [] { auto p = card(true, 4800); return dropouts(*p, 300, 3); }();
    CHECK(before > 0, "the small buffer should run dry on a 300 ms gap (%d)", before);
    {
        BurstyInput b;
        CHECK(BurstyInput::active(), "active while held");
        auto p = card(true, 4800);
        p->w = 19199; p->render(out.data(), 480);
        CHECK(!p->playing.load(), "must wait for 400 ms");
        p->w = 19200; p->render(out.data(), 480);
        CHECK(p->playing.load(), "plays at 400 ms");
        p->w = p->r.load(); p->render(out.data(), 480);   // runs dry
        CHECK(!p->playing.load(), "stopped");
        p->w = p->r.load() + 19200; p->render(out.data(), 480);
        CHECK(p->playing.load(), "starts again at 400 ms");
        auto tone = card(false, 2400);
        tone->w = 2400; tone->render(out.data(), 480);
        CHECK(tone->playing.load(), "a tone keeps its short delay");
        auto q = card(true, 4800);
        const int n = dropouts(*q, 300, 30);
        CHECK(n <= 1, "%d dropouts in 30 s of 300 ms gaps", n);   // at most the first, before the queue is full
        AudioOut rx, other;
        rx.setReceiveRole(true);
        CHECK(rx.bursty() && rx.catchUpFrames(24000) == 72000, "catch-up limit %d, want 72000", rx.catchUpFrames(24000));
        CHECK(rx.catchUpFrames(96000) == 96000, "a larger limit stays");
        CHECK(!other.bursty() && other.catchUpFrames(24000) == 24000, "other outputs are unchanged");
        { BurstyInput second; }
        CHECK(BurstyInput::active(), "one of two closed");
    }
    CHECK(!BurstyInput::active(), "released");
    {   // the meter: 40 ms blocks on time, then a 300 ms gap made up by one large block
        BurstMeter m;
        double t = 0;
        for (int i = 0; i < 100; i++, t += 0.04) m.add(t, 1920, 48000);
        CHECK(std::fabs(m.longestGapMs() - 40) < 0.5 && std::fabs(m.needMs() - 40) < 0.5, "even: gap %.1f need %.1f, want 40 40", m.longestGapMs(), m.needMs());
        t += 0.26; m.add(t, 14400, 48000);
        CHECK(std::fabs(m.longestGapMs() - 300) < 0.5 && std::fabs(m.needMs() - 300) < 0.5, "gap %.1f need %.1f, want 300 300", m.longestGapMs(), m.needMs());
        CHECK(m.smallest() == 1920 && m.largest() == 14400, "sizes %zu %zu", m.smallest(), m.largest());
        m.reset();
        CHECK(m.blocks() == 0 && m.needMs() == 0, "reset");
    }
    printf(fails ? "bursty_input: %d FAILED\n" : "bursty_input: all passed\n", fails);
    return fails ? 1 : 0;
}
