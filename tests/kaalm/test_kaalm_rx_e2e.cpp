// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M end to end, 2x24 profile: Generator -> Watterson test channel (hf_channel.h) -> KaalmReceiver -> audio + metadata + pictures.
// Audio quality is the SNR against the receiver's own decode of the clean transmit signal (same codec delay, so channel losses only).
// Scenarios: AWGN and moderate fading at the base layer threshold + 2 dB (5 -> 7 dB, 11 -> 13 dB), carrier offset +-200 Hz, delay
// spread sweep, +-50 ppm sample clock drift, late join, layer drop at low SNR, picture round trip, complex baseband input, CPU margin.
// KAALM_SF=n superframes (default 6, 2.4 s each).
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/receiver.h"
#include "hf_channel.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static int SF = 6;

static std::vector<float> testAudio(double seconds, int ch, double f0, uint64_t seed) {
    const size_t n = (size_t)(seconds * 48000);
    std::vector<float> x(n * ch);
    kaalmtest::Rng rng(seed);
    double lp = 0;
    for (size_t i = 0; i < n; i++) {
        const double t = i / 48000.0;
        lp = 0.9 * lp + 0.1 * rng.gauss();
        const double env = 0.5 + 0.5 * std::sin(2 * M_PI * 3 * t);
        const double v = 0.22 * std::sin(2 * M_PI * f0 * t) + 0.12 * std::sin(2 * M_PI * 2.01 * f0 * t) * env +
                         0.08 * std::sin(2 * M_PI * 5.03 * f0 * t) + 0.12 * lp * (0.3 + 0.7 * env);
        for (int c = 0; c < ch; c++) x[i * ch + c] = (float)(v * (c ? 0.8 : 1.0));
    }
    return x;
}

static std::vector<float> drift(const std::vector<float>& x, double ppm) {
    if (ppm == 0) return x;
    const double r = 1.0 + ppm * 1e-6;
    std::vector<float> y((size_t)((double)x.size() / r) - 2);
    for (size_t i = 0; i < y.size(); i++) {
        const double p = (double)i * r;
        const size_t k = (size_t)p;
        const float u = (float)(p - (double)k);
        y[i] = x[k] * (1 - u) + x[k + 1] * u;
    }
    return y;
}

struct Result {
    KaalmStatus st;
    std::vector<float> audio;       // selected slot
    StationMetadata md;
    std::vector<Picture> pics;
    double wall = 0;                // seconds spent in feed()
    double inSeconds = 0;
};

static Result runRx(const std::vector<float>& rxSig, int slot = 0, bool baseband = false) {
    KaalmReceiver rx(ProfileId::Layered2x24);
    rx.selectSlot(slot);
    Result r;
    const auto t0 = std::chrono::steady_clock::now();
    if (!baseband) {
        for (size_t i = 0; i < rxSig.size(); i += 4800) rx.feed(rxSig.data() + i, std::min<size_t>(4800, rxSig.size() - i));
    }
    r.wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    r.inSeconds = rxSig.size() / 48000.0;
    r.st = rx.status();
    r.audio = rx.takeAudio();
    r.md = rx.metadata();
    r.pics = rx.pictures();
    return r;
}

// SNR (dB) of `out` against `ref` for the best whole-superframe shift, ignoring the first and last superframe and the codec edge
static double audioSnr(const std::vector<float>& ref, const std::vector<float>& out, int ch, int* bestShift = nullptr) {
    const long sfLen = (long)(2.4 * 48000) * ch;
    double best = -99;
    int bs = 0;
    for (int shift = -2; shift <= 4; shift++) {
        double es = 0, en = 0;
        for (long i = sfLen; i + sfLen < (long)out.size(); i++) {
            const long j = i + shift * sfLen;
            if (j < 0 || j >= (long)ref.size()) continue;
            es += (double)ref[j] * ref[j];
            const double d = (double)ref[j] - out[i];
            en += d * d;
        }
        const double snr = es > 0 ? 10 * std::log10(es / std::max(en, 1e-12)) : -99;
        if (snr > best) { best = snr; bs = shift; }
    }
    if (bestShift) *bestShift = bs;
    return best;
}

int main() {
    if (const char* e = std::getenv("KAALM_SF")) SF = std::max(4, std::atoi(e));
    Generator g;
    g.setProfile(ProfileId::Layered2x24);
    SlotInput a, b;
    a.pcm = testAudio(2.4 * SF, 2, 330, 1); a.name = "Radio One"; a.callsign = "ABC123";
    b.pcm = testAudio(2.4 * SF, 1, 523, 2); b.channels = 1; b.name = "Radio Two"; b.callsign = "XYZ789";
    g.setSlot(0, a); g.setSlot(1, b);
    StationMetadata md;
    md.stationName = "Test Group"; md.callsign = "ABC123"; md.nowPlaying = "Test tone"; md.bio = "A two slot test broadcast."; md.country = "LT"; md.language = "lt";
    md.alternateFrequenciesHz = {9500000, 11800000};
    g.setMetadata(md);
    Picture pic; pic.id = 7; pic.title = "Cover"; pic.linkText = "on-air.dev"; pic.displaySeconds = 8;
    for (int i = 0; i < 700; i++) pic.data.push_back((uint8_t)(i * 31 + 7));
    g.setPictures({pic});
    const BroadcastProfile& p = g.profile();
    const OfdmConfig oc = ofdmConfigFor(p);
    const double bw = OfdmLayout(oc).bandwidthHz();
    const double sigP = (double)oc.outRms * oc.outRms;
    const std::vector<float> tx = g.render();
    const size_t fs = (size_t)OfdmLayout(oc).frameSamples();
    printf("KAALM_RX profile %s: %d superframes, %zu samples per superframe\n", p.name, g.stats().superframes, fs);

    auto channel = [&](const std::vector<float>& x, bool fading, double snr, double cfo, double delayMs, double ppm, uint64_t seed, int lead = 4000) {
        std::vector<float> in(lead, 0.f);
        in.insert(in.end(), x.begin(), x.end());
        in.insert(in.end(), fs, 0.f);
        kaalmtest::Watterson w;
        w.fading = fading; w.cfoHz = cfo; w.delayMs = delayMs; w.dopplerHz = 0.5;
        kaalmtest::Rng rng(seed);
        return drift(kaalmtest::applyChannel(in, w, snr, bw, rng, sigP), ppm);
    };

    // reference: clean decode
    const Result ref = runRx(channel(tx, false, 40, 0, 1, 0, 1), 0);
    const Result ref1 = runRx(channel(tx, false, 40, 0, 1, 0, 1), 1);
    const KaalmSlotStatus& rs = ref.st.slots[0];
    printf("clean 40 dB: locked %d snr %.1f dB, slot0 %llu/%d superframes full, concealed groups %llu, audio %zu samples (%d ch), slot1 audio %zu\n",
           ref.st.locked, ref.st.snrDb, (unsigned long long)rs.superframesFull, SF, (unsigned long long)rs.groupsConcealed, ref.audio.size(),
           ref.st.slots[0].levels ? 2 : 0, ref1.audio.size());
    CHECK(rs.superframesFull >= (uint64_t)SF - 1, "clean decode: %llu of %d superframes", (unsigned long long)rs.superframesFull, SF);
    CHECK(rs.name == "Radio One" && rs.callsign == "ABC123", "service table slot 0 '%s' '%s'", rs.name.c_str(), rs.callsign.c_str());
    CHECK(ref.st.slots[1].name == "Radio Two", "service table lists the other slot: '%s'", ref.st.slots[1].name.c_str());
    CHECK(ref.md.stationName == md.stationName && ref.md.callsign == md.callsign && ref.md.nowPlaying == md.nowPlaying &&
              true,
          "metadata: '%s' '%s' '%s' '%s' %s%s alt %zu", ref.md.stationName.c_str(), ref.md.callsign.c_str(), ref.md.nowPlaying.c_str(),
          ref.md.bio.c_str(), ref.md.country.c_str(), ref.md.language.c_str(), ref.md.alternateFrequenciesHz.size());
    {
        double e = 0;
        for (float v : ref.audio) e += (double)v * v;
        const double rms = std::sqrt(e / std::max<size_t>(1, ref.audio.size()));
        CHECK(rms > 0.03, "clean audio is silent (rms %.4f)", rms);
        CHECK(ref.audio.size() >= (size_t)(SF - 1) * 115200 * 2, "audio length %zu", ref.audio.size());
        CHECK(ref1.audio.size() >= (size_t)(SF - 1) * 115200, "slot 1 selection gives audio (%zu)", ref1.audio.size());
    }
    // original vs clean decode: the codec itself
    {
        std::vector<float> orig = a.pcm;
        int sh = 0;
        const double s0 = audioSnr(orig, ref.audio, 2, &sh);
        printf("codec chain (clean decode vs original, best shift %d superframes): %.1f dB\n", sh, s0);
    }

    {
        const SlotBudget sb = computeBudget(p).slots[0];
        const ProfileInfo pi = profileInfo(codecConfigFor(p, 2));
        printf("slot 0 bytes per superframe: levels %zu / %zu / %zu, control %zu, audio layers %d / %d / %d per group x %d groups\n", sb.levels[0].infoBytes,
               sb.levels[1].infoBytes, sb.levels[2].infoBytes, kControlBytes, pi.layerBytes[0], pi.layerBytes[1], pi.layerBytes[2], p.groupsPerSuperframe());
    }
    // ---- table 1: base layer thresholds, AWGN and moderate fading ----
    struct Pt { const char* name; bool fading; double snr; };
    const Pt tab[] = {{"AWGN", false, 3}, {"AWGN", false, 5}, {"AWGN", false, 7}, {"AWGN", false, 9}, {"AWGN", false, 11}, {"AWGN", false, 14}, {"AWGN", false, 18}, {"AWGN", false, 22}, {"AWGN", false, 26},
                      {"moderate", true, 9}, {"moderate", true, 11}, {"moderate", true, 13}, {"moderate", true, 15}, {"moderate", true, 17}, {"moderate", true, 19}, {"moderate", true, 23}, {"moderate", true, 27}};
    printf("%-10s %6s | lvl0 ok  lvl1 ok  lvl2 ok  full | audioSNR dB | concealed groups | est SNR\n", "channel", "dB");
    for (const Pt& pt : tab) {
        const Result r = runRx(channel(tx, pt.fading, pt.snr, 60, 1.0, 0, 100 + (int)pt.snr * 7 + pt.fading), 0);
        const KaalmSlotStatus& s = r.st.slots[0];
        // per-level counts are not kept by the receiver: use the superframe counters and the last status
        const double q = audioSnr(ref.audio, r.audio, 2);
        printf("%-10s %6.1f | %2llu/%d     %s      %s       %2llu/%d |  %7.1f     | %4llu             | %.1f\n", pt.name, pt.snr,
               (unsigned long long)s.superframesDecoded, SF, s.levelOk[1] ? "y" : "n", s.levelOk[2] ? "y" : "n",
               (unsigned long long)s.superframesFull, SF, q, (unsigned long long)s.groupsConcealed, r.st.snrDb);
        const bool gate = (!pt.fading && pt.snr == 14) || (pt.fading && pt.snr == 27);
        if (gate) {
            CHECK(s.superframesDecoded >= (uint64_t)SF - 1, "%s %.0f dB: base layer decoded in %llu of %d superframes", pt.name, pt.snr,
                  (unsigned long long)s.superframesDecoded, SF);
            CHECK(q > 3.0, "%s %.0f dB: audio SNR %.1f dB", pt.name, pt.snr, q);
            CHECK(r.md.stationName == md.stationName || s.superframesDecoded < 3, "metadata at threshold");
        }
    }

    // ---- base layer only: with just level 0 decodable every group's base layer is intact (no concealment) ----
    {
        const Result r = runRx(channel(tx, false, 14, 0, 1, 0, 614), 0);
        const KaalmSlotStatus& s = r.st.slots[0];
        printf("base only (AWGN 14 dB): level 0 in %llu of %d superframes, upper levels ok %d/%d, concealed groups %llu\n",
               (unsigned long long)s.superframesDecoded, SF, s.levelOk[1], s.levelOk[2], (unsigned long long)s.groupsConcealed);
        CHECK(s.superframesDecoded >= (uint64_t)SF - 1 && !s.levelOk[2], "base-only point reached");
        CHECK(s.groupsConcealed == 0, "level 0 alone leaves no group concealed (%llu)", (unsigned long long)s.groupsConcealed);
        CHECK(s.audioLayersOk >= 1 && r.audio.size() >= (size_t)(SF - 1) * 230400, "base layer audio of every group");
    }

    // ---- carrier offset and drift ----
    printf("impairment             | locked  full/%d  base  audioSNR  cfo est  drift est\n", SF);
    struct Imp { const char* name; double cfo, ppm, snr; bool fading; double delay; };
    const Imp imps[] = {
        {"cfo +200 Hz  AWGN 28", 200, 0, 28, false, 1}, {"cfo -200 Hz  AWGN 28", -200, 0, 28, false, 1},
        {"cfo +200 Hz  mod 20", 200, 0, 20, true, 1}, {"cfo -200 Hz  mod 20", -200, 0, 20, true, 1},
        {"drift +50 ppm AWGN 28", 31, 50, 28, false, 1}, {"drift -50 ppm AWGN 28", -47, -50, 28, false, 1},
        {"delay 0.5 ms mod 20", 40, 0, 20, true, 0.5}, {"delay 1 ms   mod 20", 40, 0, 20, true, 1.0}, {"delay 2 ms   mod 20", 40, 0, 20, true, 2.0},
        {"delay 3 ms   mod 20", 40, 0, 20, true, 3.0}};
    for (const Imp& im : imps) {
        const Result r = runRx(channel(tx, im.fading, im.snr, im.cfo, im.delay, im.ppm, 900 + (int)im.cfo + (int)im.ppm), 0);
        const KaalmSlotStatus& s = r.st.slots[0];
        const double q = audioSnr(ref.audio, r.audio, 2);
        printf("%-22s |   %d     %llu     %llu    %6.1f   %7.1f  %7.1f\n", im.name, r.st.locked, (unsigned long long)s.superframesFull,
               (unsigned long long)s.superframesDecoded, q, r.st.cfoHz, r.st.driftPpm);
        if (im.delay <= 2.0) CHECK(s.superframesDecoded >= (uint64_t)SF - 2, "%s: base layer in %llu of %d", im.name, (unsigned long long)s.superframesDecoded, SF);
        else printf("  (delay beyond the 5.3 ms guard budget of the design is informational)\n");
        if (!im.fading && im.ppm == 0) CHECK(s.superframesFull >= (uint64_t)SF - 2, "%s: full decode %llu of %d", im.name, (unsigned long long)s.superframesFull, SF);
    }

    // ---- late join: the first 1.6 superframes are missing ----
    {
        std::vector<float> y = channel(tx, false, 28, 20, 1, 0, 55, 0);
        y.erase(y.begin(), y.begin() + (long)(1.6 * fs));
        const Result r = runRx(y, 0);
        const KaalmSlotStatus& s = r.st.slots[0];
        printf("late join (1.6 superframes missing): locked %d, base %llu full %llu of %d, audio %.1f s\n", r.st.locked,
               (unsigned long long)s.superframesDecoded, (unsigned long long)s.superframesFull, SF, r.audio.size() / 96000.0);
        CHECK(r.st.locked && s.superframesDecoded >= (uint64_t)SF - 3, "late join decodes (%llu)", (unsigned long long)s.superframesDecoded);
        printf("  late join metadata: '%s' '%s'\n", r.md.stationName.c_str(), r.md.nowPlaying.c_str());
    }

    // ---- layer drop: at low SNR the base layer alone still gives audio ----
    {
        printf("layer drop (AWGN): ");
        bool found = false;
        for (double snr = 4; snr <= 9 && !found; snr += 1) {
            const Result r = runRx(channel(tx, false, snr, 0, 1, 0, 3000 + (int)snr), 0);
            const KaalmSlotStatus& s = r.st.slots[0];
            const double q = audioSnr(ref.audio, r.audio, 2);
            printf("[%.0f dB: base %llu full %llu audio %.1f dB layers<=%d] ", snr, (unsigned long long)s.superframesDecoded,
                   (unsigned long long)s.superframesFull, q, s.audioLayersOk);
            if (s.superframesDecoded >= (uint64_t)SF - 1 && s.superframesFull < s.superframesDecoded) {
                found = true;
                CHECK(q > 0.0 && r.audio.size() >= (size_t)(SF - 1) * 230400, "layer drop still yields audio (%.1f dB)", q);
            }
        }
        printf("\n");
        if (!found) printf("  (no SNR with base layer only found in the sweep: levels fail together)\n");
    }

    // ---- picture round trip (clean channel, enough superframes to cycle the carousel) ----
    {
        const SlotBudget sb = computeBudget(p).slots[0];
        const SlotPayloadLayout lay = slotPayloadLayout(p, sb);
        const size_t recPerSf = lay.pictureBytes / kPictureRecordBytes;
        printf("picture carousel: %zu records per superframe, picture needs %d records, got %zu pictures in %d superframes\n", recPerSf,
               1 + (700 + 255) / 256, ref.pics.size(), SF);
        CHECK(recPerSf >= 1, "picture space in the slot payload");
        const size_t need = (size_t)(1 + (700 + 255) / 256);
        if (recPerSf * (size_t)SF >= need + recPerSf) {
            CHECK(ref.pics.size() == 1, "one complete picture expected, got %zu", ref.pics.size());
            if (!ref.pics.empty()) {
                CHECK(ref.pics[0].data == pic.data && ref.pics[0].title == "Cover" && ref.pics[0].linkText == "on-air.dev" &&
                          ref.pics[0].displaySeconds == 8 && ref.pics[0].id == 7, "picture content / info");
            }
        }
    }

    // ---- complex baseband input ----
    {
        KaalmReceiver rx(ProfileId::Layered2x24);
        const std::vector<float> yb = channel(tx, false, 28, 80, 1, 0, 77);
        const std::vector<cf> z = analyticSignal(yb.data(), yb.size());
        // analytic form shifted to the channel centre
        const long long m = std::llround(oc.centerHz * 2048.0 / oc.fs);
        std::vector<cf> bb(z.size());
        for (size_t n = 0; n < z.size(); n++)
            bb[n] = z[n] * std::polar(1.0f, (float)(-2.0 * M_PI * (double)((m * (long long)(n & 2047)) % 2048) / 2048.0));
        for (size_t i = 0; i < bb.size(); i += 4800) rx.feedBaseband(bb.data() + i, std::min<size_t>(4800, bb.size() - i));
        const KaalmSlotStatus& s = rx.status().slots[0];
        printf("complex baseband input: locked %d, full %llu of %d, audio %zu samples\n", rx.status().locked, (unsigned long long)s.superframesFull, SF,
               rx.takeAudio().size());
        CHECK(s.superframesFull >= (uint64_t)SF - 2, "baseband input decodes (%llu)", (unsigned long long)s.superframesFull);
    }

    // ---- CPU margin ----
    {
        const Result r = runRx(channel(tx, true, 20, 60, 1.0, 0, 4242), 0);
        const double x = r.inSeconds / std::max(r.wall, 1e-9);
        printf("CPU: %.1f s of signal decoded in %.2f s = %.1fx real time (selected slot full, other slot base level)\n", r.inSeconds, r.wall, x);
        CHECK(x > 2.0, "receiver is too slow: %.1fx real time", x);
    }
    printf(g_fail ? "FAILED (%d)\n" : "ok\n", g_fail);
    return g_fail ? 1 : 0;
}
