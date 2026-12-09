// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M transmit chain through the OFDM modem and the Watterson test channel, 2x24 profile.
//  1. Base level (level 0) of slot 0 at its measured threshold + 2 dB: AWGN 5 + 2 = 7 dB, moderate fading 11 + 2 = 13 dB (band SNR),
//     random carrier offset and frame position: every codeword must decode.
//  2. All levels of slot 0 and slot 1 over a clean channel (30 dB) with cancellation of lower levels: payload bytes equal the generator's.
// KAALM_FRAMES=n sets the superframes per point of test 1 (default 3).
#include "dect2/kaalm/generator.h"
#include "hf_channel.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static std::vector<float> testAudio(double seconds, int ch, double f0) {
    const size_t n = (size_t)(seconds * 48000);
    std::vector<float> x(n * ch);
    for (size_t i = 0; i < n; i++) {
        const double t = i / 48000.0;
        const double v = 0.25 * std::sin(2 * M_PI * f0 * t) + 0.15 * std::sin(2 * M_PI * 3.1 * f0 * t) * (0.5 + 0.5 * std::sin(2 * M_PI * 3 * t));
        for (int c = 0; c < ch; c++) x[i * ch + c] = (float)(v * (c ? 0.8 : 1.0));
    }
    return x;
}

struct Rx { bool found = false; OfdmFrame frame; };

static Rx receive(const OfdmConfig& oc, const std::vector<float>& y, int lead) {
    OfdmReceiver rx(oc);
    auto z = analyticSignal(y.data(), y.size());
    OfdmAcq a = rx.acquire(z);
    Rx r;
    if (a.found && std::abs(a.frameStart - lead) < 100) { r.found = true; r.frame = rx.demodulateFrame(z, a.frameStart, a.cfoHz); }
    return r;
}

int main() {
    const int frames = std::getenv("KAALM_FRAMES") ? std::atoi(std::getenv("KAALM_FRAMES")) : 3;
    Generator g;
    g.setProfile(ProfileId::Layered2x24);
    SlotInput a, b;
    a.pcm = testAudio(2.4 * frames, 2, 330); a.name = "Radio One"; a.callsign = "ABC123";
    b.pcm = testAudio(2.4 * frames, 1, 523); b.channels = 1; b.name = "Radio Two"; b.callsign = "XYZ789";
    g.setSlot(0, a); g.setSlot(1, b);
    StationMetadata md; md.stationName = "Test Group"; md.nowPlaying = "Test tone";
    g.setMetadata(md);
    Picture pic; pic.id = 1; pic.title = "t"; pic.data.assign(600, 0x5A);
    g.setPictures({pic});
    const BroadcastProfile& p = g.profile();
    const OfdmConfig oc = ofdmConfigFor(p);
    const std::vector<float> tx = g.render();
    const size_t fs = (size_t)OfdmLayout(oc).frameSamples();
    CHECK(g.stats().superframes == frames && tx.size() == fs * frames, "render length %zu", tx.size());
    MultilevelMapper map0(p, 0), map1(p, 1);
    kaalmtest::Rng rng(2026);

    // 1. base level of slot 0 (rate 18/24 so that control + the whole base audio layer fit level 0) at threshold + 2 dB
    const struct { const char* name; bool fading; double snr; } pts[] = {{"AWGN 16 dB", false, 16.0}, {"moderate 27 dB", true, 27.0}};
    for (const auto& pt : pts) {
        int cwOk = 0, cwTot = 0, matched = 0;
        for (int f = 0; f < frames; f++) {
            const std::vector<float> fr(tx.begin() + fs * f, tx.begin() + fs * (f + 1));
            const int lead = 300 + (int)(rng.next() % 2000);
            std::vector<float> ch(lead, 0.f);
            ch.insert(ch.end(), fr.begin(), fr.end());
            ch.insert(ch.end(), fr.begin(), fr.end());
            kaalmtest::Watterson w;
            w.fading = pt.fading;
            w.cfoHz = (rng.uni() * 2 - 1) * 150.0;
            const auto y = kaalmtest::applyChannel(ch, w, pt.snr, OfdmLayout(oc).bandwidthHz(), rng, (double)oc.outRms * oc.outRms);
            const Rx r = receive(oc, y, lead);
            cwTot += map0.levels()[0].codewords;
            if (!r.found) continue;
            const auto d = map0.decodeLevel(0, map0.levelLlrFromFrame(0, r.frame.llr));
            cwOk += d.codewordsOk;
            matched += d.infoBytes == g.slotLevelBytes(0, f)[0];
        }
        printf("  %-16s level 0: %d / %d codewords, %d / %d superframes exact\n", pt.name, cwOk, cwTot, matched, frames);
        CHECK(cwOk == cwTot && matched == frames, "%s: base level lost codewords (%d / %d)", pt.name, cwOk, cwTot);
    }

    // 2. both slots, all levels, near clean channel, with cancellation
    {
        const std::vector<float> fr(tx.begin(), tx.begin() + fs);
        const int lead = 700;
        std::vector<float> ch(lead, 0.f);
        ch.insert(ch.end(), fr.begin(), fr.end());
        ch.insert(ch.end(), fr.begin(), fr.end());
        kaalmtest::Watterson w;
        w.cfoHz = 60;
        const auto y = kaalmtest::applyChannel(ch, w, 30.0, OfdmLayout(oc).bandwidthHz(), rng, (double)oc.outRms * oc.outRms);
        const Rx r = receive(oc, y, lead);
        CHECK(r.found, "clean frame found");
        if (r.found) {
            const float nv = std::pow(10.f, -r.frame.snrDb / 10.f);
            for (int s = 0; s < 2; s++) {
                const MultilevelMapper& m = s ? map1 : map0;
                const auto want = g.slotLevelBytes(s, 0);
                std::vector<std::vector<uint8_t>> lower;
                std::vector<uint8_t> payload;
                for (size_t l = 0; l < m.levels().size(); l++) {
                    const auto d = m.decodeLevel((int)l, m.demapLevelSic((int)l, r.frame.eqCells, nv, lower));
                    CHECK(d.allOk() && d.infoBytes == want[l], "slot %d level %zu at 30 dB (%d/%d)", s, l, d.codewordsOk, d.codewords);
                    lower.push_back(d.hardBits);
                    payload.insert(payload.end(), d.infoBytes.begin(), d.infoBytes.end());
                }
                ControlBlock cb;
                CHECK(ControlBlock::unpack(payload.data(), cb) && cb.slot == s && cb.slotName == (s ? "Radio Two" : "Radio One") &&
                          cb.audioChannels == (s ? 1 : 2), "slot %d control block", s);
            }
        }
    }
    printf(g_fail ? "FAILED (%d)\n" : "ok\n", g_fail);
    return g_fail ? 1 : 0;
}
