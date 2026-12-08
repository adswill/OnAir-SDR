// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Round trip: the MUSE test signal through the receiver. Picture quality against the pattern, and the two tones of the sound.
#include "dect2/muse/muse_gen.h"
#include "dect2/muse/muse_rx.h"
#include <algorithm>
#include <cmath>
#include <vector>
#include "../common/test_util.h"
constexpr double kPi = 3.14159265358979323846;
using namespace dect2;

struct Result {
    MuseTelemetry t;
    std::shared_ptr<const AtvFrame> picture;
    std::vector<float> sound;
    double lockMs = -1;
};

static Result receive(ModeSynth& synth, double rxRate, double offsetHz, double seconds, size_t block) {
    MuseReceiver rx;
    Result r;
    rx.setSilent(true);
    rx.setAudioTap([&](const float* s, size_t n) { r.sound.insert(r.sound.end(), s, s + 2 * n); });
    rx.configure(rxRate);
    rx.setSignalOffset(offsetHz);
    std::vector<cf32> buf(block);
    uint64_t seq = 0;
    const size_t total = (size_t)(seconds * synth.sampleRate());
    for (size_t done = 0; done < total; done += block) {
        synth.generate(buf.data(), block);
        rx.feed(buf.data(), block);
        if (rx.telemetry(r.t, seq)) {
            seq = r.t.seq;
            if (r.lockMs < 0 && r.t.state > 0) r.lockMs = 1000.0 * (double)(done + block) / synth.sampleRate();
        }
    }
    uint64_t last = 0;
    r.picture = rx.frame(last);
    return r;
}

static double lumaPsnr(const AtvFrame& f) {
    double sum = 0;
    size_t n = 0;
    for (int y = 24; y < f.height - 24; y++)
        for (int x = 24; x < f.width - 24; x++) {
            float c[3];
            museTestColour(x, y, c);
            const uint8_t* p = &f.rgba[4 * ((size_t)y * f.width + x)];
            const double d = 0.212 * (p[0] - 255 * c[0]) + 0.701 * (p[1] - 255 * c[1]) + 0.087 * (p[2] - 255 * c[2]);
            sum += d * d;
            n++;
        }
    return 10 * std::log10(255.0 * 255.0 / (sum / (double)n + 1e-9));
}

// SNR of one channel against a tone of the expected frequency (any amplitude and phase), over the last 100 ms
static double toneSnr(const std::vector<float>& stereo, int ch, double hz, double& amplitude) {
    const size_t n = 4800, frames = stereo.size() / 2;
    amplitude = 0;
    if (frames < n) return -99;
    double s = 0, c = 0;
    for (size_t i = 0; i < n; i++) {
        const double v = stereo[2 * (frames - n + i) + ch], a = 2 * kPi * hz * (double)i / 48000;
        s += v * std::sin(a);
        c += v * std::cos(a);
    }
    s *= 2.0 / n;
    c *= 2.0 / n;
    amplitude = std::sqrt(s * s + c * c);
    double err = 0;
    for (size_t i = 0; i < n; i++) {
        const double a = 2 * kPi * hz * (double)i / 48000;
        const double d = stereo[2 * (frames - n + i) + ch] - s * std::sin(a) - c * std::cos(a);
        err += d * d;
    }
    return 10 * std::log10(amplitude * amplitude / 2 / (err / n + 1e-15));
}

static void check(const char* what, double rate, double rxRate, double snr, double cfo, double offset, double minPsnr, bool sound) {
    SynthConfig cfg;
    cfg.snrDb = snr;
    cfg.cfoHz = cfo;
    auto synth = makeMuseSynth(cfg, rate);
    CHECK(synth != nullptr, "%s: no test signal", what);
    if (!synth) return;
    const Result r = receive(*synth, rxRate, offset, 0.4, 65521);
    const MuseTelemetry& t = r.t;
    const double psnr = r.picture ? lumaPsnr(*r.picture) : 0;
    printf("%s: %s, lock %.1f ms, PSNR %.1f dB\n", what, museSummary(t).c_str(), r.lockMs, psnr);
    CHECK(t.state == 2 && t.frames >= 8 && t.syncQuality > 0.98f && t.reanchors == 0, "%s: state %d, %llu frames, sync %.3f", what, t.state, (unsigned long long)t.frames, t.syncQuality);
    CHECK(t.levelsOk && t.pulseOk && t.fieldMotion == 0, "%s: levels %d, pulse %d, motion %d", what, t.levelsOk, t.pulseOk, t.fieldMotion);
    CHECK(r.picture && r.picture->width == 1122 && r.picture->height == 1032 && r.picture->colour, "%s: no picture", what);
    CHECK(psnr >= minPsnr, "%s: PSNR %.1f dB", what, psnr);
    if (!sound) return;
    CHECK(t.audioMode == 2 && t.audioRate == 48000 && t.audioChannels == 2, "%s: sound mode %d", what, t.audioMode);
    double al, ar;
    const double l = toneSnr(r.sound, 0, kMuseToneLeftHz, al), rr = toneSnr(r.sound, 1, kMuseToneRightHz, ar);
    const double want = kMuseToneAmplitude / 32768.0;
    printf("  sound: left %.1f dB, right %.1f dB, %llu errors\n", l, rr, (unsigned long long)t.audioErrors);
    CHECK(l > 30 && rr > 30, "%s: tone SNR %.1f / %.1f dB", what, l, rr);
    CHECK(std::fabs(al - want) < 0.03 && std::fabs(ar - want) < 0.03, "%s: tone level %.3f / %.3f", what, al, ar);
}

int main() {
    CHECK(!makeMuseSynth(SynthConfig(), 19e6), "a test signal below 20 Msps");
    check("clean", 32e6, 32e6, 40, 0, 0, 28, true);
    check("off centre", 40e6, 40e6, 40, 2e6, 2e6, 28, true);
    check("mistuned 300 kHz", 32e6, 32e6, 40, 300e3, 0, 26, true);
    check("noisy", 32e6, 32e6, 30, 0, 0, 22, true);
    check("clock +50 ppm", 32e6, 32e6 * (1 - 50e-6), 40, 0, 0, 26, false);
    check("clock -50 ppm", 32e6, 32e6 * (1 + 50e-6), 40, 0, 0, 26, false);
    check("20 Msps", 20e6, 20e6, 40, 0, 0, 22, false);

    // time-base wobble, and a block size of one sample
    const std::vector<cf32> loop = museModulate(museTestLoop(), 32e6, true);
    struct Replay : ModeSynth {
        const std::vector<cf32>* v;
        size_t pos = 0;
        double sampleRate() const override { return 32e6; }
        void generate(cf32* out, size_t n) override {
            for (size_t i = 0; i < n; i++) { out[i] = 0.5f * (*v)[pos]; pos = (pos + 1) % v->size(); }
        }
    } replay;
    replay.v = &loop;
    const Result w = receive(replay, 32e6, 0, 0.3, 4093);
    const double psnr = w.picture ? lumaPsnr(*w.picture) : 0;
    printf("wobble: %s, PSNR %.1f dB\n", museSummary(w.t).c_str(), psnr);
    CHECK(w.t.state == 2 && psnr >= 22, "wobble: state %d, PSNR %.1f dB", w.t.state, psnr);
    CHECK(w.lockMs >= 0 && w.lockMs < 5, "lock after %.1f ms", w.lockMs);

    // nothing but noise must not look like a signal
    MuseReceiver rx;
    rx.setSilent(true);
    rx.configure(32e6);
    std::vector<cf32> noise(1 << 20);
    uint32_t s = 1;
    for (cf32& v : noise) {
        s = s * 1664525u + 1013904223u;
        const float a = (float)(s >> 8) / 16777216.0f - 0.5f;
        s = s * 1664525u + 1013904223u;
        v = cf32(a, (float)(s >> 8) / 16777216.0f - 0.5f);
    }
    for (int i = 0; i < 4; i++) rx.feed(noise.data(), noise.size());
    MuseTelemetry t;
    CHECK(rx.telemetry(t, 0) && t.state == 0 && t.frames == 0, "noise: state %d", t.state);
    return testSummary("muse picture and sound");
}
