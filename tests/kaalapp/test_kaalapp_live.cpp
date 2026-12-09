// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal live input: ring buffer, resampler continuity, limiter, meter maths, gain, underrun counting, settings. A fake device push()es
// frames; no microphone is opened and no sound is played.
#include "live_audio_source.h"
#include <cmath>
#include <cstdio>
#include <vector>

using namespace kaalapp;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static std::vector<float> sine(double hz, int rate, size_t from, size_t n, float amp) {
    std::vector<float> v(n * 2);
    for (size_t i = 0; i < n; i++) v[i * 2] = v[i * 2 + 1] = amp * (float)std::sin(2 * M_PI * hz * (double)(from + i) / rate);
    return v;
}

int main() {
    // ring: order, wrap, full
    {
        StereoRing r(16);
        float in[2 * 40], out[2 * 40];
        for (int i = 0; i < 80; i++) in[i] = (float)i;
        CHECK(r.capacity() == 16);
        CHECK(r.push(in, 40) == 16);          // only what fits
        CHECK(r.size() == 16);
        CHECK(r.pop(out, 10) == 10 && out[0] == 0 && out[19] == 19);
        CHECK(r.push(in + 32, 10) == 10);     // wraps
        CHECK(r.pop(out, 40) == 16);
        CHECK(out[0] == 20 && out[6 * 2] == 32 && out[15 * 2 + 1] == 51);
        CHECK(r.pop(out, 1) == 0);
    }
    // limiter: transparent below the knee, bounded and monotonic above, symmetric
    {
        CHECK(softLimit(0.5f) == 0.5f && softLimit(-0.3f) == -0.3f);
        float last = 0;
        for (float x = 0; x < 20.f; x += 0.01f) { const float y = softLimit(x); CHECK(y <= 1.f && y >= last - 1e-6f); last = y; }
        CHECK(softLimit(-5.f) == -softLimit(5.f));
        CHECK(softLimit(100.f) > 0.99f);
    }
    // meter maths
    {
        CHECK(std::fabs(linToDb(1.f)) < 1e-4f && std::fabs(linToDb(0.5f) + 6.0206f) < 1e-3f && linToDb(0) == -120.f);
        CHECK(std::fabs(dbToGain(20.f) - 10.f) < 1e-4f && std::fabs(dbToGain(-20.f) - 0.1f) < 1e-6f);
    }
    // resampler continuity across blocks: 44.1 kHz -> 48 kHz equals one-shot, and a sine stays smooth
    {
        const int inRate = 44100;
        const std::vector<float> in = sine(440, inRate, 0, 20000, 0.5f);
        auto run = [&](size_t block) {
            StereoRing r(1 << 16);
            r.push(in.data(), 20000);
            StreamResampler rs;
            rs.setRatio(inRate, 48000);
            auto pop = [&](float f[2]) { return r.pop(f, 1) == 1; };
            std::vector<float> out;
            float o[2];
            for (;;) { size_t g = 0; for (; g < block; g++) { if (!rs.next(pop, o)) break; out.push_back(o[0]); } if (g < block) break; }
            return out;
        };
        const auto a = run(64), b = run(100000);
        CHECK(a.size() == b.size() && a.size() > 21000);
        bool same = a.size() == b.size();
        for (size_t i = 0; i < a.size() && same; i++) same = a[i] == b[i];
        CHECK(same);
        float maxStep = 0;
        for (size_t i = 1; i < a.size(); i++) maxStep = std::max(maxStep, std::fabs(a[i] - a[i - 1]));
        CHECK(maxStep < 0.5f * 2 * M_PI * 440 / 48000 * 1.05f);   // no jump at block edges
    }
    // the source: gain, pass-through at 48 kHz, no underrun while fed, silence and a count when starved
    {
        LiveAudioSource s;
        const auto in = sine(1000, 48000, 0, 9600, 0.1f);
        s.push(in.data(), 9600);
        std::vector<float> o(2 * 1024);
        s.setGainDb(20.f);
        CHECK(s.read(o.data(), 1024) == 1024);
        float pk = 0;
        for (size_t i = 0; i < o.size(); i++) pk = std::max(pk, std::fabs(o[i]));
        CHECK(pk > 0.95f * softLimit(1.0f) * 0.9f && pk < 1.f);       // 0.1 * 10 = 1.0 -> limited below full scale
        CHECK(s.level().clip);                                         // the input after gain reached full scale
        CHECK(s.level().peakDb > -3.f && s.level().peakDb < 0.f);
        CHECK(s.underruns() == 0);
        s.setGainDb(-20.f);
        s.read(o.data(), 1024);
        pk = 0;
        for (size_t i = 0; i < o.size(); i++) pk = std::max(pk, std::fabs(o[i]));
        CHECK(std::fabs(pk - 0.01f) < 0.002f);
        // drain: the rest is 9600 - 2048 frames; ask for more than there is
        std::vector<float> big(2 * 20000);
        s.read(big.data(), 20000);
        CHECK(s.underruns() == 1);
        CHECK(s.silenceFrames() > 10000);
        CHECK(big[2 * 19999] == 0.f && big[2 * 19999 + 1] == 0.f);
        s.read(o.data(), 1024);                                        // not primed again: silence, but not counted as a new underrun
        CHECK(s.underruns() == 1);
        s.push(in.data(), 9600);
        s.read(o.data(), 1024);
        CHECK(s.underruns() == 1 && s.level().rmsDb > -80.f);
    }
    // mono mix and overrun count
    {
        LiveAudioSource s;
        std::vector<float> in(2 * 9600);
        for (size_t i = 0; i < 9600; i++) { in[i * 2] = 0.4f; in[i * 2 + 1] = 0.0f; }
        s.push(in.data(), 9600);
        s.setStereo(false);
        float o[2 * 16];
        s.read(o, 16);
        CHECK(std::fabs(o[0] - 0.2f) < 1e-6f && std::fabs(o[1] - 0.2f) < 1e-6f);
        std::vector<float> huge(2 * 200000, 0.f);
        const size_t acc = s.push(huge.data(), 200000);
        CHECK(acc < 200000 && s.overruns() == 200000 - acc);
        CHECK(s.liveDelaySeconds() > 28.8);                            // the 12-superframe chain alone is 28.8 s
    }
    // a different input rate keeps its length: 44.1 kHz in -> about 48/44.1 frames out per frame in
    {
        LiveAudioSource s;
        s.setInputRate(44100);
        const auto in = sine(300, 44100, 0, 22050, 0.3f);
        s.push(in.data(), 22050);
        std::vector<float> o(2 * 24000);
        s.read(o.data(), 11000);
        s.read(o.data() + 2 * 11000, 11000);
        CHECK(s.underruns() == 0);
        CHECK(s.bufferSeconds() < 0.5 - 22000.0 / 48000.0 + 0.01);
    }
    // noise gate: quiet input is muted, loud passes
    {
        LiveAudioSource s;
        s.setGate(true, -40.f);
        const auto q = sine(500, 48000, 0, 48000, 0.001f);   // -60 dBFS
        s.push(q.data(), 48000);
        std::vector<float> o(2 * 24000);
        s.read(o.data(), 24000);
        float pk = 0;
        for (size_t i = 24000; i < o.size(); i++) pk = std::max(pk, std::fabs(o[i]));
        CHECK(pk < 0.0003f);
    }
    // settings round trip and clamping
    {
        LiveSettings a;
        a.device = "abc"; a.gainDb = 7.5f; a.stereo = false; a.monitor = true; a.gate = true; a.gateDb = -42;
        const LiveSettings b = LiveSettings::parse(a.text());
        CHECK(b.device == "abc" && b.gainDb == 7.5f && !b.stereo && b.monitor && b.gate && b.gateDb == -42);
        const LiveSettings c = LiveSettings::parse("gainDb=99\ngateDb=5\nstereo=x\n");
        CHECK(c.gainDb == 20.f && c.gateDb == -10.f && c.stereo && !c.monitor && !c.gate);
    }
    if (fails) { fprintf(stderr, "%d failures\n", fails); return 1; }
    printf("test_kaalapp_live OK\n");
    return 0;
}
