// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// xHE-AAC transmit through a user-installed exhale (drm_xhe_enc.h):
//   * an exhale-style AudioSpecificConfig (AudioPreRoll element first, then the SCE with eSBR) becomes the DRM static config, and the receiver's
//     xheAscFromSdc turns that back into the same audio element; a DRM config survives the round trip unchanged;
//   * the AudioPreRoll element is cut out of an access unit bit-exactly;
//   * a real-time source with access units below the channel rate is paced and padded: the receiver finds the xHE-AAC service;
//   * with exhale built (CI sets DECT2_EXHALE_LIB for this test): a 1 kHz tone, coded live, comes out of the receiver as that tone.
#include "../data/drm/testkit.h"
#include "dect2/drm/drm_audio.h"
#include "dect2/drm/drm_gen.h"
#include "dect2/drm/drm_xhe_enc.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
using namespace drmtest;
using namespace dect2;
#include "../common/test_util.h"

namespace {
struct W {
    std::vector<uint8_t> b; int n = 0;
    void put(uint32_t v, int k) { for (int i = k - 1; i >= 0; i--) { if (n % 8 == 0) b.push_back(0); if ((v >> i) & 1) b.back() |= (uint8_t)(0x80 >> (n % 8)); n++; } }
};
void sbrBits(W& w) { w.put(0, 3); w.put(5, 4); w.put(9, 4); w.put(0, 1); w.put(0, 1); }   // harmonic, interTes, pvc; start 5, stop 9; no extra headers

double toneShare(const std::vector<float>& x, size_t from, size_t n, double hz) {
    if (from + n > x.size() || n == 0) return 0;
    const double w = 2 * M_PI * hz / 48000.0, c = 2 * std::cos(w);
    double s1 = 0, s2 = 0, all = 0;
    for (size_t i = 0; i < n; i++) { const double v = x[from + i]; const double s = v + c * s1 - s2; s2 = s1; s1 = s; all += v * v; }
    const double p = s1 * s1 + s2 * s2 - c * s1 * s2;
    return all > 0 ? 2 * p / ((double)n * all) : 0;
}

class PacedPattern : public DrmAudioSource {   // 60-byte access units, every 8th independent: about 11 kbit/s, below every channel here
public:
    void nextSuperFrame(int, int, std::vector<std::vector<uint8_t>>&, std::vector<uint8_t>&) override {}
    double accessUnitSeconds() const override { return 2048 / 48000.0; }
    bool nextAccessUnit(std::vector<uint8_t>& au) override { au.assign(60, (uint8_t)(n_ & 0x7F)); if (n_ % 8 == 0) au[0] |= 0x80; n_++; return true; }
    uint64_t n_ = 0;
};
} // namespace

int main() {
    // 1. exhale's ASC: AOT 42, 48 kHz mono, UsacConfig with coreSbrFrameLengthIndex 3, elements: AudioPreRoll ext, SCE (noise filling, eSBR)
    {
        W a;
        a.put(31, 5); a.put(42 - 32, 6); a.put(3, 4); a.put(1, 4);
        a.put(3, 5); a.put(3, 3); a.put(1, 5);
        a.put(1, 4);                                       // numElements - 1 = 1
        a.put(3, 2); a.put(3, 4); a.put(0, 4); a.put(0, 1); a.put(0, 1);   // ID_USAC_EXT, AUDIOPREROLL, config length 0, no default length, no frag
        a.put(0, 2); a.put(0, 1); a.put(1, 1); sbrBits(a);                  // SCE, tw_mdct 0, noiseFilling 1, SBR config
        a.put(0, 1);                                       // usacConfigExtensionPresent
        std::vector<uint8_t> cfg; int rate = 0, ch = 0; std::string why; bool pre = false;
        const bool ok = drmXheConfigFromAsc(a.b, cfg, rate, ch, why, &pre);
        CHECK(ok, "exhale's config converts (%s)", why.c_str());
        CHECK(pre, "the pre-roll element is reported");
        CHECK(rate == 48000 && ch == 1, "48 kHz mono (%d, %d)", rate, ch);
        W e; e.put(2, 2); e.put(1, 1); sbrBits(e); e.put(0, 2);           // coreIdx - 1, noiseFilling, SBR config, no extensions
        CHECK(cfg == e.b, "the DRM config is the audio element alone (%zu bytes, want %zu)", cfg.size(), e.b.size());
        CHECK(!drmXheConfigFromAsc(a.b, cfg, rate, ch, why), "without preRollFirst the element before the audio is refused");
        // back through the receiver's conversion and forward again: the same config
        drm::SdcAudio sa; sa.coding = 3; sa.mode = 0; sa.rateCode = 7; sa.config = e.b;
        const std::vector<uint8_t> asc2 = drm::xheAscFromSdc(sa);
        std::vector<uint8_t> cfg2;
        CHECK(!asc2.empty() && drmXheConfigFromAsc(asc2, cfg2, rate, ch, why) && cfg2 == e.b, "DRM config -> ASC -> DRM config is unchanged (%s)", why.c_str());
        // stereo with an extension element after the CPE survives the round trip
        W s; s.put(2, 2); s.put(1, 1); sbrBits(s); s.put(0, 2); s.put(1, 2); s.put(7, 4); s.put(2, 4); s.put(0, 1); s.put(0, 1); s.put(0xAB, 8); s.put(0xCD, 8);
        drm::SdcAudio ss; ss.coding = 3; ss.mode = 2; ss.rateCode = 5; ss.config = s.b;
        const std::vector<uint8_t> asc3 = drm::xheAscFromSdc(ss);
        CHECK(!asc3.empty() && drmXheConfigFromAsc(asc3, cfg2, rate, ch, why) && cfg2 == s.b && rate == 32000 && ch == 2, "stereo 32 kHz with an extension: unchanged (%s)", why.c_str());
        printf("config conversion: exhale %zu-byte ASC -> %zu-byte DRM config; round trips ok\n", a.b.size(), cfg.size());
    }
    // 2. cutting the pre-roll out of an access unit
    {
        W a; a.put(1, 1); a.put(1, 1); a.put(0, 1); a.put(2, 8); a.put(0x1234, 16); a.put(0xABCDE, 20);   // indep, present, variable length 2, payload, 20 audio bits
        std::vector<uint8_t> out;
        CHECK(xheStripPreRoll(a.b, out), "an independent frame with its pre-roll");
        W e; e.put(1, 1); e.put(0xABCDE, 20);
        // exhale's byte alignment after the audio element stays as zero bits: compare the leading 21 bits and that the rest is zero
        bool same = out.size() >= e.b.size();
        for (size_t i = 0; same && i < out.size(); i++) same = out[i] == (i < e.b.size() ? e.b[i] : 0);
        CHECK(same, "independent frame: flag + audio bits remain (%zu bytes)", out.size());
        W b; b.put(0, 1); b.put(0, 1); b.put(0x5A5A5, 22);   // not independent: present = 0
        CHECK(xheStripPreRoll(b.b, out) && out.size() >= 3 && out[0] == (uint8_t)(0x00 | (0x5A5A5 >> 15)), "a frame without pre-roll loses just the present bit");
    }
    // 3. pacing and padding: the receiver finds the xHE-AAC service and the stream keeps its timing
    {
        DrmTxConfig tc; tc.audioCoding = 3; tc.audioRateHz = 48000; tc.audioMode = 0;
        W e; e.put(2, 2); e.put(1, 1); sbrBits(e); e.put(0, 2); tc.audioXheConfig = e.b;
        printf("xHE capacity of mode B 10 kHz 64-QAM: %.1f kbit/s; preset mono %d, stereo %d\n", drmXheCapacityKbps(tc), xhePresetFor(drmXheCapacityKbps(tc), 1), xhePresetFor(drmXheCapacityKbps(tc), 2));
        CHECK(xhePresetFor(drmXheCapacityKbps(tc), 1) >= 0, "a 10 kHz 64-QAM channel carries mono xHE-AAC");
        // the multiplexer runs ahead of the air by the interleaver depth, so the rate is the slope between two run lengths
        auto run = [&](double secs, uint64_t& n, Result& res) {
            auto src = std::make_unique<PacedPattern>();
            PacedPattern* p = src.get();
            SynthConfig sc; sc.snrDb = 200;
            std::shared_ptr<ModeSynth> syn = makeDrmSynth(tc, sc, 96000, std::move(src));
            Gen g = [syn](cf32* out, size_t k) { syn->generate(out, k); };
            RunOpt o; o.secs = secs; o.text = tc.textMessage;
            res = runRx(g, 96000, o);
            n = p->n_;
        };
        uint64_t n1 = 0, n2 = 0; Result r, r2;
        run(12, n1, r);
        run(24, n2, r2);
        const int coding = r.tel.services.empty() ? -1 : r.tel.services[0].audioCoding;
        const double auPerSec = (double)(n2 - n1) / (r2.sigSecs - r.sigSecs);
        printf("paced pattern: coding %d, %llu access units in %.1f s, %llu in %.1f s (%.2f / s, real time 23.44)\n", coding,
               (unsigned long long)n1, r.sigSecs, (unsigned long long)n2, r2.sigSecs, auPerSec);
        CHECK(coding == 3, "the receiver sees xHE-AAC");
        CHECK(std::fabs(auPerSec - 48000.0 / 2048) < 2.5, "access units are taken in real time (%.2f / s)", auPerSec);
    }
    // 4. live exhale, when it was built for this run
    const XheEncoderStatus st = xheEncoderStatus();
    printf("exhale: library '%s', program '%s'\n", st.lib.c_str(), st.exe.c_str());
    for (const auto& f : st.failed) printf("  not loaded: %s\n", f.c_str());
    if (std::getenv("DECT2_EXHALE_LIB") && *std::getenv("DECT2_EXHALE_LIB")) {
        CHECK(st.live(), "the exhale library named by DECT2_EXHALE_LIB loads");
        DrmTxConfig tc; tc.label = "XHE TEST";
        double ph = 0;
        auto pull = [&ph](float* stp, int n) { for (int i = 0; i < n; i++) { stp[2 * i] = stp[2 * i + 1] = (float)(0.4 * std::sin(ph)); ph += 2 * M_PI * 1000.0 / 48000.0; } ph = std::fmod(ph, 2 * M_PI); return n; };
        std::string err;
        const int preset = xhePresetFor(drmXheCapacityKbps(tc), 1);
        auto audio = makeDrmXheLiveSource(tc, pull, preset, 1, err);
        CHECK(audio != nullptr, "live xHE-AAC source (%s)", err.c_str());
        if (audio) {
            CHECK(DrmTransmitter(tc, nullptr).ok(), "the transmitter takes exhale's config");
            SynthConfig sc; sc.snrDb = 200;
            std::shared_ptr<ModeSynth> syn = makeDrmSynth(tc, sc, 96000, std::move(audio));
            Gen g = [syn](cf32* out, size_t n) { syn->generate(out, n); };
            RunOpt o; o.secs = 25; o.audio = true; o.text = tc.textMessage;
            const Result r = runRx(g, 96000, o);
            const size_t n = r.pcm.size();
            const double share = n > 96000 ? toneShare(r.pcm, n - 96000, 96000, 1000) : 0;
            printf("live exhale preset %c: audio state %d, %zu samples, 1 kHz share %.3f, codec '%s'\n", 'a' + preset, r.tel.audioState, n, share,
                   r.tel.services.empty() ? "" : r.tel.services[0].codecText.c_str());
            CHECK(!r.tel.services.empty() && r.tel.services[0].audioCoding == 3, "the receiver sees xHE-AAC from exhale");
            if (r.tel.audioState == 2) CHECK(share > 0.7, "the tone comes out (share %.3f)", share);
            else printf("SKIP sound check: no xHE-AAC decoder on this machine (audio state %d)\n", r.tel.audioState);
        }
        // the program: a file coded once (a WAV of the tone)
        if (!st.exe.empty()) printf("exhale program present: %s\n", st.exe.c_str());
    } else printf("SKIP live exhale: DECT2_EXHALE_LIB not set\n");
    return testSummary("drm_xhe_enc");
}
