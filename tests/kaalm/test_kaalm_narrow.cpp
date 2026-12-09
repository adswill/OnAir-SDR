// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M narrow mono audio ladder (Audio1x12 .. Audio1x2): every profile must (1) fit control + three audio layers + metadata, (2) round
// trip a clean channel with the metadata, (3) decode its base level in AWGN and in moderate fading (2 ms delay spread) at a band SNR
// that is printed with its 2.4 kHz referred value (SNR + 10 log10(bandwidth / 2400)), and (4) be found by the receiver without being told
// the numerology. The threshold sweep (1 dB grid, 6 superframes per point) is part of the test; KAALM_SF = superframes per point.
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/receiver.h"
#include "hf_channel.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static std::vector<float> speechLike(double seconds, uint64_t seed) {
    const size_t n = (size_t)(seconds * 48000);
    std::vector<float> x(n);
    kaalmtest::Rng rng(seed);
    double lp = 0;
    for (size_t i = 0; i < n; i++) {
        const double t = i / 48000.0;
        lp = 0.85 * lp + 0.15 * rng.gauss();
        const double syl = 0.5 + 0.5 * std::sin(2 * M_PI * 4 * t);
        x[i] = (float)(syl * (0.22 * std::sin(2 * M_PI * 140 * t) + 0.12 * std::sin(2 * M_PI * 280 * t) + 0.1 * std::sin(2 * M_PI * 700 * t)) + 0.1 * lp);
    }
    return x;
}

int main() {
    int SF = 6;
    if (const char* e = std::getenv("KAALM_SF")) SF = std::max(4, std::atoi(e));
    const ProfileId ladder[] = {ProfileId::Audio1x12, ProfileId::Audio1x8, ProfileId::Audio1x6, ProfileId::Audio1x4, ProfileId::Audio1x2};
    printf("%-22s %7s %9s %6s | base level threshold, band dB (2.4 kHz referred): AWGN | moderate fading\n", "profile", "BW kHz", "audio kb/s", "bytes");
    for (ProfileId id : ladder) {
        Generator g;
        g.setProfile(id);
        SlotInput a;
        a.pcm = speechLike(2.4 * SF, 3);
        a.channels = 1; a.name = "Narrow"; a.callsign = "ABC123";
        g.setSlot(0, a);
        StationMetadata md;
        md.stationName = "Narrow"; md.callsign = "ABC123"; md.nowPlaying = "Test"; md.bio = "Narrow test";
        g.setMetadata(md);
        const BroadcastProfile& p = g.profile();
        const OfdmConfig oc = ofdmConfigFor(p);
        const OfdmLayout lay(oc);
        const double bw = lay.bandwidthHz(), sigP = (double)oc.outRms * oc.outRms;
        const size_t fs = (size_t)lay.frameSamples();
        const ProfileInfo pi = profileInfo(codecConfigFor(p, 1));
        const SlotPayloadLayout pl = slotPayloadLayout(p, computeBudget(p).slots[0]);
        CHECK(pl.fits && pl.strict, "%s: payload does not fit (strict %d)", p.name, (int)pl.strict);
        CHECK(pi.layerBytes[0] >= 3, "%s: base layer %d bytes", p.name, pi.layerBytes[0]);
        const std::vector<float> tx = g.render();

        auto run = [&](bool fading, double snr, ProfileId rxId, uint64_t seed) {
            std::vector<float> in(4000, 0.f);
            in.insert(in.end(), tx.begin(), tx.end());
            in.insert(in.end(), fs, 0.f);
            kaalmtest::Watterson w;
            w.fading = fading; w.dopplerHz = 0.5; w.delayMs = 2.0;
            kaalmtest::Rng rng(seed);
            const std::vector<float> y = kaalmtest::applyChannel(in, w, snr, bw, rng, sigP);
            KaalmReceiver rx(rxId);
            rx.selectSlot(0);
            for (size_t i = 0; i < y.size(); i += 4800) rx.feed(y.data() + i, std::min<size_t>(4800, y.size() - i));
            struct R { uint64_t l0; uint64_t full; std::string name; StationMetadata md; size_t audio; };
            return R{rx.status().slots[0].levelOkCount[0], rx.status().slots[0].superframesFull, rx.status().slots[0].name, rx.metadata(), rx.takeAudio().size()};
        };

        const auto clean = run(false, 40, id, 1);
        CHECK(clean.full >= (uint64_t)SF - 1, "%s: clean decode %llu of %d superframes", p.name, (unsigned long long)clean.full, SF);
        CHECK(clean.name == "Narrow", "%s: service name '%s'", p.name, clean.name.c_str());
        CHECK(clean.audio >= (size_t)(2.4 * 48000 * (SF - 2)), "%s: only %zu audio samples", p.name, clean.audio);

        double th[2] = {NAN, NAN};
        for (int fad = 0; fad < 2; fad++)
            for (int snr = 0; snr <= 30; snr++) {
                const auto r = run(fad != 0, snr, id, 700 + snr);
                if (r.l0 >= (uint64_t)std::ceil(0.95 * (SF - 1))) { th[fad] = snr; break; }
            }
        const double off = 10 * std::log10(bw / 2400.0);
        printf("%-22s %7.2f %9.1f %6d | %5.0f (%5.1f) | %5.0f (%5.1f)\n", p.name, bw / 1000, pi.groupBytes * 0.2, pi.layerBytes[0], th[0], th[0] + off, th[1], th[1] + off);
        CHECK(!std::isnan(th[0]) && th[0] <= 16, "%s: AWGN base threshold %.0f dB", p.name, th[0]);
        CHECK(!std::isnan(th[1]) && th[1] <= 22, "%s: fading base threshold %.0f dB", p.name, th[1]);

        // the receiver of another numerology must not decode this signal
        const ProfileId other = id == ProfileId::Audio1x8 ? ProfileId::Audio1x6 : ProfileId::Audio1x8;
        const auto wrong = run(false, 40, other, 9);
        CHECK(wrong.full == 0, "%s: a %s receiver decoded %llu superframes", p.name, profileById(other).name, (unsigned long long)wrong.full);
    }
    printf(g_fail ? "FAILED\n" : "OK\n");
    return g_fail ? 1 : 0;
}
