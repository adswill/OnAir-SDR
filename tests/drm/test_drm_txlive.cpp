// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM transmit with live sound: 48 kHz stereo (what the transmit panel's microphone or file gives) goes through our own AAC-LC encoder, the
// transmitter and the whole receiver. The sound that comes out must be the tone that went in (24 and 12 kHz audio), and a slide show next to it
// must be announced as one. A source that gives no sound sends silence, not noise.
#include "../data/drm/testkit.h"
#include "dect2/drm/drm_gen.h"
#include <cmath>
#include <cstdio>
using namespace drmtest;
using namespace dect2;
#include "../common/test_util.h"

// power of the bin at hz against the whole power of x (Goertzel), 0..1
static double toneShare(const std::vector<float>& x, size_t from, size_t n, double hz) {
    if (from + n > x.size() || n == 0) return 0;
    const double w = 2 * M_PI * hz / 48000.0, c = 2 * std::cos(w);
    double s1 = 0, s2 = 0, all = 0;
    for (size_t i = 0; i < n; i++) { const double v = x[from + i]; const double s = v + c * s1 - s2; s2 = s1; s1 = s; all += v * v; }
    const double p = s1 * s1 + s2 * s2 - c * s1 * s2;
    return all > 0 ? 2 * p / ((double)n * all) : 0;
}

static Result send(DrmTxConfig tc, double toneHz, double amp, double secs) {
    double ph = 0;
    auto pull = [&ph, toneHz, amp](float* st, int n) {
        if (amp <= 0) return 0;   // no sound at all: the source fills silence
        for (int i = 0; i < n; i++) { const float v = (float)(amp * std::sin(ph)); st[2 * i] = st[2 * i + 1] = v; ph += 2 * M_PI * toneHz / 48000.0; }
        ph = std::fmod(ph, 2 * M_PI);
        return n;
    };
    auto audio = makeDrmAacPullSource(tc, pull);
    CHECK(audio != nullptr, "a live source for %d Hz AAC", tc.audioRateHz);
    SynthConfig sc; sc.snrDb = 200;
    std::shared_ptr<ModeSynth> syn = makeDrmSynth(tc, sc, 96000, std::move(audio));
    Gen g = [syn](cf32* out, size_t n) { syn->generate(out, n); };
    RunOpt o; o.secs = secs; o.audio = true; o.text = tc.textMessage;
    return runRx(g, 96000, o);
}

int main() {
    for (int rate : {24000, 12000}) {
        DrmTxConfig tc; tc.audioRateHz = rate; tc.label = "LIVE TEST";
        const double hz = rate == 24000 ? 1000 : 700;
        const Result r = send(tc, hz, 0.4, 25);
        const size_t n = r.pcm.size();
        const double share = n > 96000 ? toneShare(r.pcm, n - 96000, 96000, hz) : 0;
        double rms = 0;
        if (n > 96000) { for (size_t i = n - 96000; i < n; i++) rms += r.pcm[i] * r.pcm[i]; rms = std::sqrt(rms / 96000); }
        printf("%d Hz AAC: audio state %d, %zu samples, %.0f Hz share %.3f, rms %.3f, label '%s'\n", rate, r.tel.audioState, n, hz, share, rms,
               r.tel.services.empty() ? "" : r.tel.services[0].label.c_str());
        CHECK(r.tel.audioState == 2, "%d Hz: the receiver decodes the live sound", rate);
        CHECK(share > 0.8, "%d Hz: the sound out is the %.0f Hz tone that went in (share %.3f)", rate, hz, share);
        CHECK(rms > 0.05, "%d Hz: the tone is not lost in the encoder (rms %.3f)", rate, rms);
        CHECK(!r.tel.services.empty() && r.tel.services[0].label == "LIVE TEST", "%d Hz: the label is sent", rate);
    }
    {   // no sound from the input: silence on the air
        DrmTxConfig tc;
        const Result r = send(tc, 1000, 0, 20);
        double rms = 0;
        const size_t n = r.pcm.size();
        if (n > 48000) { for (size_t i = n - 48000; i < n; i++) rms += r.pcm[i] * r.pcm[i]; rms = std::sqrt(rms / 48000); }
        printf("silent input: audio state %d, rms %.4f\n", r.tel.audioState, rms);
        CHECK(r.tel.audioState == 2 && rms < 0.01, "a silent input sends silence (rms %.4f)", rms);
    }
    {   // live sound and a slide show beside it (4 x 45 bytes per frame)
        DrmTxConfig tc; tc.mode = dect2::drm::kModeA; tc.occupancy = 3;
        DrmMotObject obj; obj.name = "slide.png"; obj.contentType = 2; obj.subtype = 3; obj.body = drmGenPng(64, 48, 7);
        tc.dataApp = 0x002; tc.dataPackets = 4; tc.dataSource = makeDrmMotSource({obj}, 1024, false);
        CHECK(DrmTransmitter(tc, nullptr).ok(), "mode A 10 kHz has room for sound and the slide show");
        const Result r = send(tc, 1000, 0.4, 25);
        bool slides = false;
        for (const auto& s : r.tel.services) if (s.appName == "MOT slide show") slides = true;
        printf("with slide show: audio state %d, %zu services, slide show %d\n", r.tel.audioState, r.tel.services.size(), slides);
        CHECK(r.tel.audioState == 2, "the sound plays next to the slide show");
        CHECK(slides, "the slide show is announced");
    }
    {   // only mono AAC at 12 or 24 kHz
        DrmTxConfig tc; tc.audioRateHz = 48000;
        CHECK(makeDrmAacPullSource(tc, nullptr) == nullptr, "48 kHz is not an AAC rate of our encoder");
        tc.audioRateHz = 24000; tc.audioCoding = 3;
        CHECK(makeDrmAacPullSource(tc, nullptr) == nullptr, "xHE-AAC is not made by our encoder");
    }
    return testSummary("drm_txlive");
}
