// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// General receiver with DMR beside narrow FM (setDmr, the Simplex FM entry): a handset's DMR is logged, holds the squelch (also past a tone gate),
// plays voice only when the user's codec is there and keeps no voiceless recording; an FM station is heard as before.
#include "dect2/dmr/dmr_ambe.h"
#include "dect2/dmr/dmr_gen.h"
#include "dect2/general/general_rx.h"
#include "dect2/general/general_tel.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    const double rate = 2.4e6;
    const bool codec = dmrAmbeAvailable();
    for (int tone = 0; tone < 2; tone++) {
        GeneralReceiver r;
        r.setSilent(true);
        r.configure(rate);
        r.setDemod(GenNfm);
        r.setWidthHz(12500);
        r.setSquelch(true, true, -60);
        if (tone) r.setToneGate(8, -1);
        r.setDmr(true);
        int calls = 0;
        r.setLogCallback([&](const std::string& s) { if (s.rfind("DMR call:", 0) == 0) calls++; });
        double energy = 0;
        r.setAudioTap([&](const float* x, size_t n) { for (size_t i = 0; i < n; i++) energy += (double)x[i] * x[i]; });
        const auto dir = std::filesystem::temp_directory_path() / ("onair_general_dmr_" + std::to_string(tone));
        std::filesystem::remove_all(dir);
        std::filesystem::create_directories(dir);
        r.setTransmissionRecording(true, dir.string(), "t");
        DmrGenConfig g;
        g.rate = rate; g.direct = true; g.textMessages = false; g.snrDb = 30;
        DmrSignal sig(g);
        std::vector<cf32> x(48000);
        GeneralTelemetry t;
        uint64_t seq = 0;
        bool opened = false, heard = false;
        for (int i = 0; i < 50 * 12; i++) {
            sig.generate(x.data(), x.size());
            r.feed(x.data(), x.size());
            if (r.telemetry(t, seq)) { seq = t.seq; if (t.dmrNow && t.squelchOpen) opened = true; if (t.dmrHeard) { heard = true; CHECK(t.dmrCodec == codec, "codec state"); } }
        }
        r.setTransmissionRecording(false, "", "");
        CHECK(heard && calls > 0, "tone %d: heard %d, calls %d", tone, heard, calls);
        CHECK(opened, "tone %d: squelch never open on DMR", tone);
        if (codec) CHECK(energy > 0.1, "tone %d: no voice (%.3f)", tone, energy);
        else CHECK(r.transmissionFiles() == 0, "tone %d: %d voiceless files kept", tone, r.transmissionFiles());
        std::filesystem::remove_all(dir);
    }
    // plain FM: the same audio with DMR on and off
    std::vector<float> got[2];
    for (int on = 0; on < 2; on++) {
        GeneralReceiver r;
        r.setSilent(true);
        r.configure(rate);
        r.setDemod(GenNfm);
        r.setSquelch(false, true, -60);
        r.setDmr(on != 0);
        r.setAudioTap([&](const float* x, size_t n) { got[on].insert(got[on].end(), x, x + n); });
        std::vector<cf32> x(48000);
        double ph = 0;
        size_t k = 0;
        for (int i = 0; i < 100; i++) {
            for (cf32& v : x) {
                ph += 2 * 3.14159265358979323846 * 3000.0 * std::sin(2 * 3.14159265358979323846 * 1000.0 * (double)k++ / rate) / rate;
                v = cf32((float)(0.3 * std::cos(ph)), (float)(0.3 * std::sin(ph)));
            }
            r.feed(x.data(), x.size());
        }
    }
    CHECK(!got[0].empty() && got[0] == got[1], "FM audio differs with DMR on (%zu / %zu)", got[0].size(), got[1].size());
    printf(fails ? "general dmr: %d FAILED\n" : "general dmr: all passed\n", fails);
    return fails ? 1 : 0;
}
