// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// AO-40 FEC. All vectors are made here; what the encoder sends is checked against the code definitions with arithmetic written out
// below (sync positions, the randomiser's published first bytes, the convolutional code, Reed-Solomon syndromes), then the decoder and
// the stream hunter run on clean, noisy, inverted and damaged windows.
#include "dect2/cubesat/cubesat_ao40.h"
#include <algorithm>
#include <cstring>
#include <random>
#include <string>
#include <vector>
using namespace dect2::cubesat;
#include "../common/test_util.h"
#include "rs_check.h"

static std::vector<uint8_t> randomFrame(std::mt19937& rng) {
    std::vector<uint8_t> f(kAo40Frame);
    for (auto& v : f) v = (uint8_t)rng();
    return f;
}

static void checkFormat(const std::vector<uint8_t>& frame, const std::vector<float>& air) {
    CHECK((int)air.size() == kAo40Window, "length %zu", air.size());
    const std::string sync = "11111110000111011110010110010010000001000100110001011101011011000";
    for (int i = 0; i < kAo40SyncBits; i++) CHECK((air[(size_t)(i * 80)] > 0) == (sync[(size_t)i] == '1'), "sync %d", i);
    // undo the interleaver, then the convolutional code by the generator that is not inverted (0x4F: taps 0,1,2,3,6)
    std::vector<int> logical(kAo40Window);
    for (int i = 0; i < kAo40Window; i++) logical[(size_t)i] = air[(size_t)(80 * (i % 65) + i / 65)] > 0;
    std::vector<int> bits;
    int h[7] = {};
    for (int i = 0; i < 2566; i++) {
        for (int k = 6; k > 0; k--) h[k] = h[k - 1];
        h[0] = logical[(size_t)(65 + 2 * i)] ^ h[1] ^ h[2] ^ h[3] ^ h[6];
        bits.push_back(h[0]);
        const int second = h[0] ^ h[2] ^ h[3] ^ h[5] ^ h[6];      // 0x6D, sent inverted
        CHECK(logical[(size_t)(66 + 2 * i)] == (second ^ 1), "second generator at bit %d", i);
        if (fails) return;
    }
    for (int i = 2560; i < 2566; i++) CHECK(bits[(size_t)i] == 0, "tail bit %d", i);
    std::vector<uint8_t> block(320);
    for (int i = 0; i < 2560; i++) block[(size_t)(i / 8)] |= (uint8_t)(bits[(size_t)i] << (7 - i % 8));
    const std::vector<uint8_t> pn = rscheck::pnSequence(320);
    CHECK(pn[0] == 0xFF && pn[1] == 0x48 && pn[2] == 0x0E && pn[3] == 0xC0, "randomiser definition");
    for (size_t i = 0; i < block.size(); i++) block[i] ^= pn[i];
    for (int i = 0; i < kAo40Frame; i++) CHECK(block[(size_t)i] == frame[(size_t)i], "data byte %d", i);
    for (int w = 0; w < 2; w++) {
        std::vector<uint8_t> word(160);
        for (int i = 0; i < 160; i++) word[(size_t)i] = block[(size_t)(2 * i + w)];
        CHECK(rscheck::syndromesZero(word, 32), "word %d is not a Reed-Solomon word", w);
    }
}

int main() {
    std::mt19937 rng(40);
    std::normal_distribution<float> noise(0.f, 0.7f);
    for (int run = 0; run < 3; run++) {
        const std::vector<uint8_t> frame = randomFrame(rng);
        std::vector<float> air = ao40Encode(frame);
        checkFormat(frame, air);
        std::vector<uint8_t> out, post;
        int errs = -1;
        CHECK(ao40DecodeWindow(air.data(), out, errs, &post) && out == frame && errs == 0 && post.size() == 320, "clean");
        for (float& v : air) v += noise(rng);
        for (int i = 1000; i < 1060; i++) air[(size_t)i] = 0.f;      // a fade
        CHECK(ao40DecodeWindow(air.data(), out, errs) && out == frame, "noise and fade");
    }

    std::vector<uint8_t> shortOut;
    int e = 0;
    CHECK(ao40DecodeWindow(ao40Encode({1, 2, 3}).data(), shortOut, e) && shortOut.size() == 256 && shortOut[2] == 3 && shortOut[3] == 0, "padding");

    const std::vector<uint8_t> frame = randomFrame(rng);
    const std::vector<float> air = ao40Encode(frame);
    for (float sign : {1.f, -1.f}) {
        Ao40Hunter h;
        int got = 0;
        h.onFrame = [&](const std::vector<uint8_t>& f, int) { got += f == frame; };
        for (int i = 0; i < 137; i++) h.push(noise(rng));
        for (float v : air) h.push(sign * v);
        for (float v : air) h.push(sign * v);
        CHECK(got == 2 && h.frames == 2 && h.syncs == 2 && h.failed == 0, "hunter sign %.0f: %d", sign, got);
        h.reset();
        CHECK(h.frames == 2, "reset keeps the counters");
    }
    std::vector<uint8_t> bits;
    const float few[10] = {};
    CHECK(!ao40Viterbi(few, 10, bits), "fewer than 8 bits");
    return testSummary("cubesat_ao40");
}
