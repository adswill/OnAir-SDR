// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HamDRM against audio made by QSSTV 9.5.8's own transmitter (tests/hfdig/data/hamdrm, produced by tools/hamdrm-ref): modes A, B, E,
// 2.3 and 2.5 kHz, 4 / 16 / 64-QAM, both protections, short and long interleaver and a Reed-Solomon file. Each file comes out byte for
// byte with its name and callsign, as made, with white noise added and with a tuning error.
#include "dect2/hfdig/hfdig_hamdrm.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static std::vector<float> loadWav(const std::string& path) {
    std::vector<float> x;
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return x;
    unsigned char h[44];
    if (std::fread(h, 1, 44, f) == 44 && !std::memcmp(h, "RIFF", 4) && !std::memcmp(h + 36, "data", 4))
        for (int c; (c = std::fgetc(f)) != EOF;) x.push_back((float)(c - 128) / 256.f);
    std::fclose(f);
    return x;
}

// real audio moved by hz: Hilbert transformer (255 taps), then the real part of the shifted analytic signal
static std::vector<float> shifted(const std::vector<float>& x, double hz) {
    constexpr int D = 127;
    const double pi = 3.141592653589793;
    std::vector<float> out(x.size(), 0.f);
    for (int64_t n = 0; n < (int64_t)x.size(); n++) {
        double q = 0;
        for (int k = 1; k <= D; k += 2) {
            const double w = 0.54 + 0.46 * std::cos(pi * k / (D + 1));
            const float a = n - k >= 0 ? x[(size_t)(n - k)] : 0.f, b = n + k < (int64_t)x.size() ? x[(size_t)(n + k)] : 0.f;
            q += w * 2.0 / (pi * k) * (a - b);
        }
        const double ph = 2 * pi * hz * (double)n / 8000.0;
        out[(size_t)n] = (float)(x[(size_t)n] * std::cos(ph) - q * std::sin(ph));
    }
    return out;
}

// white noise at snrDb in 3 kHz against the signal's own power
static void addNoise(std::vector<float>& x, size_t signalLen, double snrDb) {
    double p = 0;
    for (size_t i = 0; i < signalLen; i++) p += (double)x[i] * x[i];
    const double sigma = std::sqrt(p / (double)signalLen / std::pow(10.0, snrDb / 10.0) * 4000.0 / 3000.0);
    uint64_t s = 777;
    auto u = [&] { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return ((s >> 11) + 0.5) / 9007199254740992.0; };
    for (float& v : x) { const double a = u(), b = u(); v += (float)(sigma * std::sqrt(-2 * std::log(a)) * std::cos(6.283185307179586 * b)); }
}

struct Vec { const char* name; int mode, occ, qam, prot, bytes; double snrDb; };

int main() {
    // the lengths are those of tools/hamdrm-ref/run.sh
    const Vec vecs[] = {{"a23q4n_s", 0, 0, 0, 1, 400, 14},   {"a25q64h_s", 0, 1, 2, 0, 700, 26}, {"b23q16h_l", 1, 0, 1, 0, 400, 18},
                        {"b25q64n_s", 1, 1, 2, 1, 700, 28},  {"e23q4h_l", 2, 0, 0, 0, 150, 12},  {"e25q16n_s", 2, 1, 1, 1, 250, 20},
                        {"b25q16n_rs", 1, 1, 1, 1, 600, 20}};
    for (const Vec& v : vecs) {
        const std::vector<float> wav = loadWav(std::string(DECT2_SOURCE_DIR) + "/tests/hfdig/data/hamdrm/" + v.name + ".wav");
        CHECK(!wav.empty(), "%s: cannot read the vector", v.name);
        if (wav.empty()) continue;
        std::vector<uint8_t> want;
        uint32_t s = 1;
        for (int i = 0; i < v.bytes; i++) { s = s * 1103515245u + 12345u; want.push_back((uint8_t)((s >> 16) & 255)); }
        struct Cond { const char* what; bool noise; double offsetHz; };
        for (const Cond& c : {Cond{"clean", false, 0}, Cond{"noisy", true, 0}, Cond{"+13 Hz", false, 13}, Cond{"-17 Hz", false, -17}}) {
            std::vector<float> x = c.offsetHz != 0 ? shifted(wav, c.offsetHz) : wav;
            const size_t n = x.size();
            x.resize(n + 16000, 0.f);   // the receiver reads a few symbols past a frame before it decodes it
            if (c.noise) addNoise(x, n, v.snrDb);
            auto dec = makeHamdrmDecoder();
            for (size_t a = 0; a < x.size(); a += 800) dec->feedAudio(&x[a], std::min<size_t>(800, x.size() - a));
            HfdigHamdrmTelemetry t;
            dec->telemetry(t);
            printf("%-11s %-6s: %s, mode %d occ %d qam %d prot %d, SNR %.1f dB, offset %+.1f Hz, frames %llu ok %llu bad, segments %d / %d, '%s' '%s'\n",
                   v.name, c.what, t.filesDone ? "done" : "NOT done", t.mode, t.occ, t.qam, t.prot, t.snrDb, t.offsetHz,
                   (unsigned long long)t.framesOk, (unsigned long long)t.framesBad, t.segHave, t.segTotal, t.name.c_str(), t.callsign.c_str());
            CHECK(t.filesDone == 1 && !t.history.empty(), "%s %s: no file", v.name, c.what);
            if (t.history.empty()) continue;
            const HamdrmFile& f = *t.history[0];
            CHECK(f.data == want, "%s %s: %zu bytes, want %zu", v.name, c.what, f.data.size(), want.size());
            CHECK(f.name == std::string(v.name) + ".bin" && f.callsign == "N0CALL", "%s %s: name '%s' callsign '%s'", v.name, c.what,
                  f.name.c_str(), f.callsign.c_str());
            CHECK(t.mode == v.mode && t.occ == v.occ && t.qam == v.qam && t.prot == v.prot, "%s %s: mode %d occ %d qam %d prot %d", v.name,
                  c.what, t.mode, t.occ, t.qam, t.prot);
            CHECK(std::abs(t.offsetHz - c.offsetHz) < 3, "%s %s: offset %.1f Hz", v.name, c.what, t.offsetHz);
        }
    }
    return testSummary("test_hfdig_hamdrm_ref");
}
