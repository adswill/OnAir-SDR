// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M wide OFDM sample rate classes (profile.h: variantSampleRate): 48 / 96 / 192 / 384 / 768 / 1536 kHz keep the subcarrier spacing
// (23.4375 Hz), the 48 ms symbols and the 2.4 s superframe, the FFT size and the cyclic prefix scale with the rate.
// 1. The numerology of every class, up to 1.536 MHz.
// 2. The two classes no table row needs yet (768 kHz and 1.536 MHz): an OFDM frame stream through the transmitter and the continuous receiver,
//    noiseless and in AWGN, with the time one superframe takes to generate and to decode.
// 3. KaalmDecoder on a 384 kHz class row, fed at the profile rate and at twice the rate (resampled input).
// 4. The widest table row (8 x 32 kbit/s weak signal): generation and decoding time per superframe through the whole chain.
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/kaalm_decoder.h"
#include "dect2/kaalm/ofdm_stream.h"
#include "dect2/kaalm/receiver.h"
#include "hf_channel.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static double msSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

static void numerology() {
    const int rates[] = {48000, 96000, 192000, 384000, 768000, 1536000};
    for (int fs : rates) {
        // the widest channel the class holds: upper edge just under 0.48 fs (48 kHz class: 20 kHz, 96 kHz class: 46 kHz)
        const double edgeMax = fs == 48000 ? 20000.0 : fs == 96000 ? 46000.0 : 0.48 * fs;
        const int K = (int)std::floor(edgeMax / 23.4375) - 14;
        CHECK(variantSampleRate(K) == fs, "K %d -> %d, want %d", K, variantSampleRate(K), fs);
        BroadcastProfile p = profileById(widthProfileId(1, 3, SignalVariant::Weak));
        p.sampleRate = fs; p.numCarriers = K;
        const OfdmConfig oc = ofdmConfigFor(p);
        const OfdmLayout lay(oc);
        CHECK(oc.fftSize == 2048 * (fs / 48000) && oc.cpLen == 256 * (fs / 48000) && (oc.fftSize & (oc.fftSize - 1)) == 0, "%d: N %d cp %d", fs, oc.fftSize, oc.cpLen);
        CHECK(std::fabs(lay.spacingHz() - 23.4375) < 1e-9, "%d: spacing %.4f", fs, lay.spacingHz());
        CHECK(std::fabs((double)lay.frameSamples() / fs - 2.4) < 1e-9, "%d: superframe %.6f s", fs, (double)lay.frameSamples() / fs);
        CHECK(std::fabs(lay.symbolLen() / (double)fs - 0.048) < 1e-9, "%d: symbol %.6f s", fs, lay.symbolLen() / (double)fs);
        CHECK(lay.firstBin() + K < oc.fftSize / 2 && oc.centerHz + 0.5 * K * lay.spacingHz() < fs / 2.0, "%d: band edge inside fs/2", fs);
        printf("class %7d Hz: N %6d, cp %5d, widest channel K %6d = %.1f kHz (upper edge %.1f kHz), %.1f cells per superframe (k)\n", fs, oc.fftSize, oc.cpLen, K, K * 23.4375 / 1000, edgeMax / 1000,
               (double)lay.dataCellsPerFrame() / 1000);
    }
    CHECK(variantSampleRate(1) == 48000 && variantSampleRate(31500) == 3072000, "classes continue by doubling");
}

// One class through the OFDM transmitter and the continuous receiver (QPSK, one superframe of data symbols per frame).
static void ofdmClass(int fs, int K, double bandSnrDb) {
    BroadcastProfile p = profileById(widthProfileId(1, 3, SignalVariant::Weak));
    p.sampleRate = fs; p.numCarriers = K; p.numLevels = 1; p.levels[0] = {1, 12}; p.slots = 1;
    CHECK(variantSampleRate(K) == fs, "K %d is in the %d Hz class", K, fs);
    const OfdmConfig oc = ofdmConfigFor(p);
    const OfdmModulator mod(oc);
    const int NF = 4;
    kaalmtest::Rng rng(900 + (uint64_t)fs);
    std::vector<std::vector<uint8_t>> sent;
    std::vector<float> tx((size_t)(0.1 * fs), 0.f);
    double genMs = 0;
    for (int f = 0; f < NF; f++) {
        std::vector<uint8_t> bits(mod.layout().bitsPerFrame());
        for (auto& b : bits) b = rng.next() & 1;
        const auto t0 = std::chrono::steady_clock::now();
        const std::vector<float> fr = mod.modulateFrame(bits);
        genMs += msSince(t0);
        sent.push_back(std::move(bits));
        tx.insert(tx.end(), fr.begin(), fr.end());
    }
    tx.insert(tx.end(), (size_t)mod.layout().frameSamples(), 0.f);
    kaalmtest::Watterson w;
    w.fs = fs; w.fading = false;
    kaalmtest::Rng nrng(31);
    const std::vector<float> y = bandSnrDb > 90 ? tx : kaalmtest::applyChannel(tx, w, bandSnrDb, mod.layout().bandwidthHz(), nrng, (double)oc.outRms * oc.outRms);
    OfdmStream rx(oc);
    const auto t0 = std::chrono::steady_clock::now();
    const size_t chunk = (size_t)fs / 10;
    for (size_t i = 0; i < y.size(); i += chunk) rx.feed(y.data() + i, std::min(chunk, y.size() - i));
    const double rxMs = msSince(t0);
    OfdmStreamFrame of;
    int good = 0, got = 0;
    size_t errs = 0, nb = 0;
    while (rx.pop(of)) {
        got++;
        if (!of.good) continue;
        // the frames come in order; the first good frame is frame number (NF - number of frames after it) ... match by best fit
        size_t bestErr = SIZE_MAX;
        for (const auto& s : sent) {
            size_t e = 0;
            for (size_t i = 0; i < s.size(); i++) e += ((of.frame.llr[i] < 0) != (s[i] != 0));
            bestErr = std::min(bestErr, e);
        }
        good++; errs += bestErr; nb += sent[0].size();
    }
    const double ber = nb ? (double)errs / (double)nb : 1.0;
    CHECK(good >= NF - 1, "%d Hz: %d good frames of %d (%d popped)", fs, good, NF, got);
    CHECK(bandSnrDb > 90 ? errs == 0 : ber < 2e-2, "%d Hz: BER %.2e at %.0f dB", fs, ber, bandSnrDb);
    printf("ofdm %7d Hz, K %6d (%.1f kHz), %s: %d/%d frames good, BER %.1e; modulate %.0f ms per superframe, stream decode %.0f ms per superframe\n", fs, K,
           K * 23.4375 / 1000, bandSnrDb > 90 ? "noiseless" : "AWGN", good, NF, ber, genMs / NF, rxMs / (NF + 1));
}

// The widest table row through the whole chain: time per superframe to generate and to decode.
static void widestRow() {
    ProfileId widest = widthProfileId(8, 1, SignalVariant::Weak);
    double wmax = 0;
    for (ProfileId id : allProfiles()) if (profileById(id).widthHz() > wmax) { wmax = profileById(id).widthHz(); widest = id; }
    const int SF = 4;
    Generator g;
    g.setProfile(widest);
    const BroadcastProfile& p = g.profile();
    for (int s = 0; s < p.slots; s++) {
        SlotInput in;
        in.channels = p.stereo ? 2 : 1;
        in.pcm.resize((size_t)(2.4 * SF * 48000) * (size_t)in.channels);
        for (size_t i = 0; i < in.pcm.size(); i++) in.pcm[i] = (float)(0.2 * std::sin(0.02 * (double)(i / in.channels) * (1 + s)));
        g.setSlot(s, in);
    }
    const auto t0 = std::chrono::steady_clock::now();
    const std::vector<float> tx = g.render();
    const double genMs = msSince(t0);
    std::vector<float> in((size_t)(0.1 * p.sampleRate), 0.f);
    in.insert(in.end(), tx.begin(), tx.end());
    in.insert(in.end(), tx.size() / (size_t)SF, 0.f);
    KaalmReceiver rx(widest);
    rx.selectSlot(0);
    const auto t1 = std::chrono::steady_clock::now();
    const size_t chunk = (size_t)p.sampleRate / 10;
    for (size_t i = 0; i < in.size(); i += chunk) rx.feed(in.data() + i, std::min(chunk, in.size() - i));
    const double rxMs = msSince(t1);
    const KaalmSlotStatus& s = rx.status().slots[0];
    CHECK(s.superframesDecoded >= (uint64_t)SF - 2 && s.controlOk, "%s: %llu of %d superframes decoded", p.name, (unsigned long long)s.superframesDecoded, SF);
    printf("widest row %s: fs %d Hz, %.1f kHz wide, generate %.0f ms per superframe, decode %.0f ms per superframe (%llu of %d decoded)\n", p.name, p.sampleRate, p.widthHz() / 1000,
           genMs / SF, rxMs / (SF + 1), (unsigned long long)s.superframesDecoded, SF);
}

// KaalmDecoder on a wide row: complex baseband at the profile's rate (384 kHz) and at twice that.
static void decoderWide() {
    const ProfileId id = widthProfileId(6, 1, SignalVariant::Weak);   // 6 x 32 kbit/s, weak signal: 109 kHz at 384 kHz
    const int SF = 6;
    Generator g;
    g.setProfile(id);
    const BroadcastProfile& p = g.profile();
    for (int s = 0; s < p.slots; s++) {
        SlotInput in;
        in.channels = 2;
        in.pcm.resize((size_t)(2.4 * SF * 48000) * 2);
        for (size_t i = 0; i < in.pcm.size(); i++) in.pcm[i] = (float)(0.25 * std::sin(0.03 * (double)(i / 2) * (1 + s)));
        in.name = "S" + std::to_string(s);
        g.setSlot(s, in);
    }
    std::vector<cf> bb = g.renderBaseband();
    bb.insert(bb.end(), (size_t)(2.4 * p.sampleRate), cf(0, 0));
    for (int pass = 0; pass < 2; pass++) {
        std::vector<dect2::cf32> in;
        if (pass == 0) in.assign(bb.begin(), bb.end());
        else for (size_t i = 0; i + 1 < bb.size(); i++) { in.push_back(bb[i]); in.push_back(0.5f * (bb[i] + bb[i + 1])); }
        dect2::KaalmDecoder d(id);
        d.configure(pass == 0 ? p.sampleRate : 2.0 * p.sampleRate);
        d.setPlaySlot(0);
        d.setSilent(true);
        const auto t0 = std::chrono::steady_clock::now();
        for (size_t i = 0; i < in.size(); i += 7777) d.feed(in.data() + i, std::min<size_t>(7777, in.size() - i));
        const double ms = msSince(t0);
        dect2::KaalDecoderStatus st;
        CHECK(d.status(st) && st.state == 2 && st.framesOk >= (uint64_t)SF - 2, "decoder at %d Hz input: state %d, %llu superframes ok", pass == 0 ? p.sampleRate : 2 * p.sampleRate, st.state, (unsigned long long)st.framesOk);
        CHECK(d.takeAudio().size() > 48000, "decoder audio");
        printf("KaalmDecoder %s, input %7d Hz: state %d, %llu of %d superframes, %.0f ms per superframe\n", p.name, pass == 0 ? p.sampleRate : 2 * p.sampleRate, st.state,
               (unsigned long long)st.framesOk, SF, ms / (SF + 1));
    }
}

int main() {
    numerology();
    decoderWide();
    ofdmClass(768000, 10000, 1000);   // 234 kHz upper edge
    ofdmClass(768000, 10000, 14);
    ofdmClass(1536000, 20000, 1000);  // 469 kHz upper edge
    ofdmClass(1536000, 20000, 14);
    widestRow();
    printf(g_fail ? "FAILED (%d)\n" : "ok\n", g_fail);
    return g_fail ? 1 : 0;
}
