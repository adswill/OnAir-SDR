// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KaalmDecoder (KaalDecoder interface) end to end: generator baseband -> feed() in odd blocks, at 48 kHz and at 96 kHz (resampled input)
// -> status, slot table, slot selection, station name / callsign / now-playing, picture, audio tap.
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/kaalm_decoder.h"
#include <cmath>
#include <cstdio>

using namespace dect2;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static kaalm::SlotInput tone(double seconds, int ch, double f0, const char* name, const char* call) {
    kaalm::SlotInput s;
    s.channels = ch; s.name = name; s.callsign = call;
    const size_t n = (size_t)(seconds * 48000);
    s.pcm.resize(n * ch);
    for (size_t i = 0; i < n; i++)
        for (int c = 0; c < ch; c++) s.pcm[i * ch + c] = (float)(0.25 * std::sin(2 * M_PI * f0 * i / 48000.0));
    return s;
}

int main() {
    const int SF = 6;
    kaalm::Generator g;
    g.setProfile(kaalm::ProfileId::Layered2x24);
    g.setSlot(0, tone(2.4 * SF, 2, 330, "Radio One", "ABC123"));
    g.setSlot(1, tone(2.4 * SF, 1, 523, "Radio Two", "XYZ789"));
    kaalm::StationMetadata md;
    md.stationName = "Test Group"; md.callsign = "ABC123"; md.nowPlaying = "Test tone";
    g.setMetadata(md);
    kaalm::Picture pic; pic.id = 3; pic.title = "Cover";
    for (int i = 0; i < 600; i++) pic.data.push_back((uint8_t)(i * 7 + 1));
    g.setPictures({pic});
    std::vector<kaalm::cf> bb = g.renderBaseband();
    bb.insert(bb.end(), 115200, kaalm::cf(0, 0));

    for (int pass = 0; pass < 2; pass++) {
        const double rate = pass == 0 ? 48000 : 96000;
        std::vector<cf32> in;
        if (pass == 0) in.assign(bb.begin(), bb.end());
        else {   // 2x linear interpolation of the 48 kHz baseband (the signal is band limited well below 24 kHz)
            for (size_t i = 0; i + 1 < bb.size(); i++) { in.push_back(bb[i]); in.push_back(0.5f * (bb[i] + bb[i + 1])); }
        }
        KaalmDecoder d;
        CHECK(d.slotCount() == 2, "slot count %d", d.slotCount());
        d.configure(rate);
        d.setPlaySlot(0);
        size_t tapped = 0;
        d.setAudioTap([&](const int16_t*, size_t n) { tapped += n; });
        KaalDecoderStatus st0;
        CHECK(d.status(st0) && st0.state == 0, "state before input");
        size_t pos = 0;
        while (pos < in.size()) {
            const size_t n = std::min<size_t>(7001, in.size() - pos);
            d.feed(in.data() + pos, n);
            pos += n;
        }
        KaalDecoderStatus st;
        const bool fresh = d.status(st);
        CHECK(fresh && st.state == 2, "%.0f Hz: locked (state %d)", rate, st.state);
        CHECK(!d.status(st0), "no new status without input");
        CHECK(st.framesOk >= (uint64_t)SF - 2, "%.0f Hz: frames ok %llu", rate, (unsigned long long)st.framesOk);
        CHECK(st.callsign == "ABC123", "callsign '%s'", st.callsign.c_str());
        CHECK(st.text == "Test tone", "text '%s'", st.text.c_str());
        CHECK(d.stationName() == "Test Group" && d.nowPlaying() == "Test tone", "names '%s' '%s'", d.stationName().c_str(), d.nowPlaying().c_str());
        const auto sl = d.slots();
        CHECK(sl.size() == 2 && sl[0].playing && !sl[1].playing && sl[0].talker == "Radio One" && sl[1].talker == "Radio Two", "slot table");
        CHECK(d.pictures().size() == 1 && d.pictures()[0].data == pic.data, "picture (%zu)", d.pictures().size());
        const std::vector<float> a = d.takeAudio();
        CHECK(a.size() >= (size_t)(SF - 2) * 115200 * 2 && d.audioChannels() == 2, "audio %zu samples, %d ch", a.size(), d.audioChannels());
        CHECK(tapped >= (size_t)(SF - 2) * 115200 / 3, "tap got %zu samples", tapped);
        printf("%.0f Hz input: frames ok %llu, audio %zu, tap %zu, summary: %s\n", rate, (unsigned long long)st.framesOk, a.size(), tapped, st.summary.c_str());
        d.setPlaySlot(1);
        CHECK(d.slots()[1].playing, "slot selection");
    }
    if (g_fail) { printf("FAILED (%d)\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
