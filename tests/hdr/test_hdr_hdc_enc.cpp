// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio sound on transmit, with a stand-in for the user's HDC encoder (fake_hdc_enc.c) and for the decoder (fake_faad_hdc.c): in every
// waveform the packets of every programme come out of the receiver whole, in order and with the sound that went in, and the analog host carries
// the same sound. The decoder's stand-in gives L = first byte * 100 and R = packet length * 10.
#include "dect2/hdr/hdr_gen.h"
#include "dect2/hdr/hdr_hdc.h"
#include "dect2/hdr/hdr_hdc_enc.h"
#include "dect2/hdr/hdr_rx.h"
#include "dect2/engine/mode_synth.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static void setEnv(const char* k, const char* v) {
#ifdef _WIN32
    _putenv_s(k, v);
#else
    setenv(k, v, 1);
#endif
}

static constexpr double kRate = 2e6;

static std::unique_ptr<ModeSynth> station(int wave, int split, double toneHz) {
    SynthConfig sc;
    sc.mode = 23; sc.modeOpt[0] = wave; sc.snrDb = 30;
    HdrTestContent c = hdrTestContent();
    c.soundSplit = split;
    c.pull48k = [toneHz, n = 0L](float* st, int k) mutable {
        for (int i = 0; i < k; i++, n++) st[2 * i] = st[2 * i + 1] = 0.5f * (float)std::sin(2 * M_PI * toneHz * (double)n / 48000);
    };
    return makeHdrSynth(sc, kRate, c);
}

static double median(std::vector<float>& v) {
    if (v.empty()) return 0;
    std::nth_element(v.begin(), v.begin() + (long)v.size() / 2, v.end());
    return v[v.size() / 2] * 32768.0;
}

// The share of a tone in x (0..1 of its power)
static double toneShare(const std::vector<double>& x, double f, double rate) {
    double mean = 0, re = 0, im = 0, p = 0;
    for (double v : x) mean += v;
    mean /= (double)x.size();
    for (size_t i = 0; i < x.size(); i++) {
        const double v = x[i] - mean;
        re += v * std::cos(2 * M_PI * f * (double)i / rate); im += v * std::sin(2 * M_PI * f * (double)i / rate); p += v * v;
    }
    return 2 * (re * re + im * im) / ((double)x.size() * p);
}

int main() {
    // a library that cannot be used is refused with a reason
    std::string path, problem;
    setEnv("DECT2_HDC_ENC_PATH", FAKE_HDC_ENC_PLAIN);
    CHECK(!hdr::hdcEncoderRescan(), "a plain fdk-aac was accepted");
    hdr::hdcEncoderAvailable(&path, &problem);
    CHECK(problem.find("plain fdk-aac") != std::string::npos, "reason '%s'", problem.c_str());
    setEnv("DECT2_HDC_ENC_PATH", FAKE_HDC_ENC_GOOD);
    CHECK(hdr::hdcEncoderRescan(), "the encoder was refused");
    setEnv("DECT2_FAAD_HDC_PATH", FAKE_HDC_GOOD);
    CHECK(hdr::hdcRescan(), "the decoder was refused");

    // HDC sends the right channel first (the stand-in: 30 is sound in the first channel only, 35 in the second only)
    for (int side : {0, 1}) {
        hdr::HdcFeed feed(48000, 2);
        std::vector<float> st(2 * 2048 * 6, 0.f);
        for (size_t i = (size_t)side; i < st.size(); i += 2) st[i] = 0.5f;
        feed.push(st.data(), st.size() / 2);
        std::vector<uint8_t> p;
        for (int i = 0; i < 6; i++) p = feed.take();
        CHECK(!p.empty() && p[0] == (side ? 30 : 35), "sound on the %s went out as %d", side ? "right" : "left", p.empty() ? -1 : p[0]);
    }

    const struct { const char* name; int wave, split, programs; int rate[4]; } cases[] = {
        {"MP1", 0, 0, 2, {48000, 32000}}, {"MP1", 0, 1, 2, {64000, 16000}}, {"MP11", 4, 0, 4, {48000, 32000, 20000, 20000}},
        {"MA1", 1, 0, 2, {16000, 14000}}, {"MA3", 3, 0, 2, {16000, 18000}}};
    for (const auto& c : cases) {
        auto syn = station(c.wave, c.split, 440);
        HdrReceiver rx;
        rx.configure(kRate);
        rx.setSilent(true);
        std::mutex mu;
        std::vector<float> l, r;
        size_t quiet = 0;
        rx.setAudioTap([&](const float* x, size_t n) {
            std::lock_guard<std::mutex> lk(mu);
            for (size_t i = 0; i < n; i++) if (std::fabs(x[2 * i]) > 0.005f) { l.push_back(x[2 * i]); r.push_back(x[2 * i + 1]); } else quiet++;
        });
        HdrTelemetry t;
        uint64_t seq = 0;
        std::vector<cf32> buf(20000);
        auto go = [&](double seconds, uint64_t decoded) {
            for (double s = 0; s < seconds; s += (double)buf.size() / kRate) {
                syn->generate(buf.data(), buf.size());
                rx.feed(buf.data(), buf.size());
                if (rx.telemetry(t, seq)) { seq = t.seq; if (t.hdcDecoded >= decoded) return; }
            }
        };
        for (int p = 0; p < c.programs; p++) {
            rx.setProgram(p);
            go(p ? 2.0 : 45, p ? ~0ull : 200);           // lock, then past the silence the encoders start with
            { std::lock_guard<std::mutex> lk(mu); l.clear(); r.clear(); quiet = 0; }
            const uint64_t lost = t.hdcLost, errors = t.hdcErrors;
            go(3, ~0ull);
            std::lock_guard<std::mutex> lk(mu);
            const double gaps = (double)quiet / (double)std::max<size_t>(1, quiet + l.size());
            CHECK(gaps < 0.1, "%s HD%d: %.0f %% of the sound is silence", c.name, p + 1, gaps * 100);
            const double left = median(l), right = median(r), want = std::floor(c.rate[p] * 2048 / 44100 / 8) * 10;
            printf("  %s split %d HD%d: L %.0f, R %.0f (want %.0f), decoded %llu, lost %llu\n", c.name, c.split, p + 1, left, right, want,
                   (unsigned long long)t.hdcDecoded, (unsigned long long)(t.hdcLost - lost));
            CHECK(t.modeName == c.name, "%s received as %s", c.name, t.modeName.c_str());
            CHECK(std::fabs(left - 4000) < 40, "%s HD%d: the sound is not in the packets (L %.0f)", c.name, p + 1, left);
            CHECK(std::fabs(right - want) < 15, "%s HD%d: packet length %.0f, want %.0f", c.name, p + 1, right, want);
            CHECK(t.hdcErrors == errors && t.hdcLost - lost <= 1, "%s HD%d: errors %llu lost %llu", c.name, p + 1,
                  (unsigned long long)(t.hdcErrors - errors), (unsigned long long)(t.hdcLost - lost));
        }
    }

    // the analog host
    for (int wave : {0, 1}) {
        auto syn = station(wave, 0, 440);
        std::vector<cf32> x(1000000);
        syn->generate(x.data(), x.size());
        syn->generate(x.data(), x.size());
        std::vector<double> a;
        constexpr size_t kDec = 100;
        for (size_t i = 1; i + kDec < x.size(); i += kDec) {
            double s = 0;
            if (wave == 0) for (size_t k = i; k < i + kDec; k++) s += std::arg(x[k] * std::conj(x[k - 1]));
            else {   // as an AM receiver does: the channel filter first (a triangle, nulls at 10 kHz, where the digital carriers are), then the envelope
                const size_t half = (size_t)(kRate / 10000);
                if (i < half || i + half >= x.size()) continue;
                std::complex<double> v = 0;
                for (size_t k = 0; k < 2 * half; k++) v += std::complex<double>(x[i - half + k]) * (double)(k < half ? k : 2 * half - k);
                s = std::abs(v);
            }
            a.push_back(s);
        }
        const double share = toneShare(a, 440, kRate / kDec);
        printf("  %s analog host: %.2f of the sound is the 440 Hz tone\n", wave ? "AM" : "FM", share);
        CHECK(share > 0.8, "%s host: the tone has only %.2f of the power", wave ? "AM" : "FM", share);
    }
    return testSummary("hdr_hdc_enc");
}
