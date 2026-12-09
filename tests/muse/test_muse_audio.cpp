// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE digital sound, both modes: encoder to frames, noise and hits, decoder.
#include "dect2/muse/muse_audio.h"
#include <algorithm>
#include <cmath>
#include <random>
#include "../common/test_util.h"
constexpr double kPi = 3.14159265358979323846;
using namespace dect2::muse;

// SNR of `out` against `in` (a loop) at the best delay
static double snrDb(const std::vector<int16_t>& in, const std::vector<int16_t>& out) {
    if (out.size() < 6000) return -99;
    const size_t skip = 1000, n = std::min<size_t>(out.size() - skip, 6000);
    double best = -99;
    for (size_t delay = 0; delay < in.size(); delay++) {
        double s = 0, e = 0;
        for (size_t i = 0; i < n; i++) {
            const double a = in[(skip + i + delay) % in.size()], d = out[skip + i] - a;
            s += a * a;
            e += d * d;
            if (i == 200 && e > s) break;
        }
        best = std::max(best, 10 * std::log10(s / (e + 1)));
    }
    return best;
}

static void run(int mode, int hits, bool blank, double minSnr) {
    const int channels = mode == 1 ? 4 : 2, rate = mode == 1 ? 32000 : 48000;
    std::vector<std::vector<int16_t>> pcm(channels, std::vector<int16_t>(rate / 10));
    for (int ch = 0; ch < channels; ch++)
        for (size_t i = 0; i < pcm[ch].size(); i++) {
            const double t = (double)i / rate;
            const double phase = ch & 1 ? 2 * kPi * (300 * t + 0.5 * 20000 * t * t) : 2 * kPi * 1000 * t;   // chirp, tone
            pcm[ch][i] = (int16_t)std::lround(8000 * std::sin(phase));
        }
    const std::vector<uint8_t> bits = encodeSound(mode, pcm);
    std::mt19937 rng(11);
    std::normal_distribution<float> noise(0, hits ? 6.0f : 8.0f);
    SoundDecoder dec;
    std::array<std::vector<int16_t>, 4> out;
    std::vector<float> frame(kFrameSamples, 128.0f);
    uint64_t before = 0;
    for (int f = 0; f < 14; f++) {
        writeSound(bits.data() + (size_t)(f % 3) * kSoundBitsPerFrame, frame.data());
        std::vector<float> rx = frame;
        for (float& v : rx) v += noise(rng);
        for (int h = 0; h < hits; h++) {
            const int row = (rng() & 1 ? 2 : 564) + (int)(rng() % 40), col = 12 + (int)(rng() % 460);
            rx[row * kCols + col] += rng() & 1 ? 90.0f : -90.0f;
        }
        if (blank && f == 8) { before = dec.errors(); std::fill(rx.begin(), rx.end(), 128.0f); }
        dec.frame(rx.data(), out);
    }
    CHECK(dec.mode() == mode, "mode %d found as %d", mode, dec.mode());
    if (blank) {
        CHECK(dec.errors() > before + 100, "losses counted: %llu", (unsigned long long)(dec.errors() - before));
        return;
    }
    for (int ch = 0; ch < 2; ch++) {
        const double s = snrDb(pcm[ch], out[ch]);
        printf("  mode %d, %d hits, channel %d: %.1f dB, %zu samples, %llu errors\n", mode, hits, ch + 1, s, out[ch].size(), (unsigned long long)dec.errors());
        CHECK(s >= minSnr, "mode %d channel %d: %.1f dB", mode, ch + 1, s);
    }
}

int main() {
    for (int mode = 1; mode <= 2; mode++) {
        run(mode, 0, false, 30);
        run(mode, 40, false, mode == 1 ? 12 : 30);
        run(mode, 0, true, 0);
    }
    return testSummary("muse audio");
}
