// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATSC 3.0 LDPC (16200): the encoder satisfies every parity check of the matrix built from the tables, and the decoder recovers a code
// word from noisy soft bits, for all code rates.
#include "../../core/src/atsc3/atsc3_ldpc.h"
#include "dect2/atsc3/atsc3_ldpc_q16.h"
#include "dect2/dsp/ldpc.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

using namespace dect2::atsc3;

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

// code words of `c` sent as +-1 with noise: Eb/N0 in dB, soft bits in their true scale (positive means 0), `words` back to back
static std::vector<float> noisyWords(const Ldpc& c, int words, double ebn0, std::vector<uint8_t>& sent, unsigned seed) {
    std::mt19937 rng(seed);
    dect2::normal_distribution<float> g(0.f, 1.f);
    const double var = 1.0 / (2.0 * c.k() / c.n() * std::pow(10.0, ebn0 / 10.0));
    const float sigma = (float)std::sqrt(var);
    std::vector<float> llr;
    sent.clear();
    for (int w = 0; w < words; w++) {
        std::vector<uint8_t> bits(c.k());
        for (auto& v : bits) v = rng() & 1;
        c.encode(bits);
        for (uint8_t b : bits) llr.push_back((float)(2.0 / var) * ((b ? -1.f : 1.f) + sigma * g(rng)));
        sent.insert(sent.end(), bits.begin(), bits.end());
    }
    return llr;
}

// the 16-bit kernel on a Type B code against the float decoder, and its error codes
static void int16Kernel() {
    const Ldpc& c = ldpcCode(16200, 8);
    const dect2::LdpcCode* qc = qcCode(16200, 8);
    CHECK(qc != nullptr, "int16: quasi-cyclic form of the Type B code");
    if (!qc) return;
    const int n = 16200, nc = (int)qc->chkStart().size() - 1, edges = qc->chkStart().back();
    std::vector<uint8_t> sent, bits((size_t)17 * n), conv(17);
    std::vector<int32_t> its(17), bad(17);
    std::vector<int16_t> work((size_t)n * 16 + (size_t)nc * 48 + (size_t)edges);
    const std::vector<float> llr = noisyWords(c, 17, 2.0, sent, 41);
    double sum = 0;
    for (float v : llr) sum += std::fabs(v);
    const float scale = (float)(1024.0 * llr.size() / sum);
    auto run = [&](const float* in, int nblk) {
        return dect2_ldpc_layered_q16(in, nblk, n, nc, edges, qc->chkStart().data(), qc->chkVar().data(), 50, qcAlpha(n, 8), scale, 1, 0, 0, 0,
                                      bits.data(), conv.data(), its.data(), bad.data(), work.data());
    };
    if (!dect2_ldpc_q16_available()) {
        CHECK(run(llr.data(), 1) == -3, "int16: says that it is not available");
        printf("int16 kernel: not available here\n");
        return;
    }
    CHECK(run(llr.data(), 0) == -2 && run(llr.data(), 17) == -2, "int16: word count out of range");
    for (int nblk : {1, 15, 16}) {
        CHECK(run(llr.data(), nblk) == 0, "int16: runs");
        for (int w = 0; w < nblk; w++) {
            std::vector<float> one(llr.begin() + (size_t)w * n, llr.begin() + (size_t)(w + 1) * n);
            std::vector<uint8_t> hard;
            const bool ok = c.decode(one, 50, hard);
            char m[100];
            snprintf(m, sizeof m, "int16: word %d of %d agrees with the float decoder", w, nblk);
            CHECK(ok && conv[(size_t)w] && bad[(size_t)w] == 0 && its[(size_t)w] <= 50 &&
                  std::equal(hard.begin(), hard.end(), bits.begin() + (size_t)w * n), m);
        }
    }
    std::vector<float> clean((size_t)n);
    for (int i = 0; i < n; i++) clean[(size_t)i] = sent[(size_t)i] ? -4.f : 4.f;
    CHECK(run(clean.data(), 1) == 0 && conv[0] && its[0] == 0, "int16: a clean word needs no sweep");
    const std::vector<int32_t> start = {0, 129};
    std::vector<int32_t> var(129);
    for (int i = 0; i < 129; i++) var[(size_t)i] = i;
    CHECK(dect2_ldpc_layered_q16(llr.data(), 1, 129, 1, 129, start.data(), var.data(), 5, 0.8f, scale, 0, 0, 0, 0, bits.data(), conv.data(), its.data(),
                                 bad.data(), work.data()) == -1, "int16: check of degree 129");
}

// the 8-bit batch decoder (soft bits in steps of 1/2) may need at most 0.5 dB more than the float decoder on a Type A code
static void int8AgainstFloat() {
    const Ldpc& c = ldpcCode(16200, 4);
    const int n = 16200, words = 8;
    for (double ebn0 = -1.0; ebn0 <= 5.0; ebn0 += 0.25) {
        std::vector<uint8_t> sent;
        std::vector<float> llr = noisyWords(c, words, ebn0, sent, 43);
        bool all = true;
        for (int w = 0; w < words && all; w++) {
            std::vector<float> one(llr.begin() + (size_t)w * n, llr.begin() + (size_t)(w + 1) * n);
            std::vector<uint8_t> hard;
            all = c.decode(one, 60, hard);
        }
        if (!all) continue;
        llr = noisyWords(c, words, ebn0 + 0.5, sent, 43);
        std::vector<int8_t> q(llr.size());
        for (size_t i = 0; i < llr.size(); i++) q[i] = (int8_t)std::lround(std::min(31.f, std::max(-31.f, 2.f * llr[i])));
        std::vector<const int8_t*> in;
        for (int w = 0; w < words; w++) in.push_back(q.data() + (size_t)w * n);
        std::vector<std::vector<uint8_t>> hard;
        std::vector<char> ok;
        c.decodeBatch(in, 40, hard, ok);
        for (int w = 0; w < words; w++)
            CHECK(ok[(size_t)w] && std::equal(hard[(size_t)w].begin(), hard[(size_t)w].end(), sent.begin() + (size_t)w * n), "8-bit within 0.5 dB of float");
        printf("float decodes all words at Eb/N0 %.2f dB\n", ebn0);
        return;
    }
    CHECK(false, "8-bit: the float decoder never decoded all words");
}

int main() {
    int16Kernel();
    int8AgainstFloat();
    std::mt19937 rng(11);
    dect2::normal_distribution<float> g(0.f, 1.f);
    for (int r = 2; r <= 13; r++) {
        const Ldpc& c = ldpc16200(r);
        char m[100];
        snprintf(m, sizeof m, "code %d/15 exists", r);
        CHECK(c.ok() && c.k() == 1080 * r, m);
        std::vector<uint8_t> bits(c.k());
        for (auto& b : bits) b = rng() & 1;
        c.encode(bits);
        // the decoder's own check says the noiseless code word is valid iff the encoder matches the graph built from the tables
        std::vector<float> llr(16200);
        for (int i = 0; i < 16200; i++) llr[i] = bits[i] ? -8.f : 8.f;
        std::vector<uint8_t> hard;
        int it = 0;
        bool ok = c.decode(llr, 5, hard, &it);
        snprintf(m, sizeof m, "noiseless code word of rate %d/15 is a code word", r);
        CHECK(ok && hard == bits, m);
        // noisy: BPSK at an Eb/N0 comfortably above the threshold of these codes
        double rate = r / 15.0, ebn0 = std::pow(10.0, (r <= 5 ? 1.5 : r <= 9 ? 2.5 : r <= 12 ? 3.5 : 5.0) / 10.0);
        float sigma = (float)std::sqrt(1.0 / (2 * rate * ebn0));
        for (int i = 0; i < 16200; i++) {
            float x = bits[i] ? -1.f : 1.f;
            float y = x + sigma * g(rng);
            llr[i] = 2 * y / (sigma * sigma);
        }
        ok = c.decode(llr, 80, hard, &it);
        snprintf(m, sizeof m, "decode noisy rate %d/15", r);
        CHECK(ok && hard == bits, m);
        printf("  rate %2d/15: decoded in %d iterations\n", r, it);
    }
    // the 64800-bit codes
    for (int r = 2; r <= 13; r++) {
        const Ldpc& c = ldpcCode(64800, r);
        char m[100];
        snprintf(m, sizeof m, "64800 code %d/15 exists", r);
        CHECK(c.ok() && c.k() == 4320 * r, m);
        std::vector<uint8_t> bits(c.k());
        for (auto& b : bits) b = rng() & 1;
        c.encode(bits);
        std::vector<float> llr(64800);
        for (int i = 0; i < 64800; i++) llr[i] = bits[i] ? -8.f : 8.f;
        std::vector<uint8_t> hard;
        int it = 0;
        bool ok = c.decode(llr, 5, hard, &it);
        snprintf(m, sizeof m, "noiseless 64800 code word of rate %d/15 is a code word", r);
        CHECK(ok && hard == bits, m);
        double rate = r / 15.0, ebn0 = std::pow(10.0, (r <= 5 ? 1.0 : r <= 9 ? 1.8 : r <= 12 ? 2.8 : 4.0) / 10.0);
        float sigma = (float)std::sqrt(1.0 / (2 * rate * ebn0));
        for (int i = 0; i < 64800; i++) llr[i] = 2 * ((bits[i] ? -1.f : 1.f) + sigma * g(rng)) / (sigma * sigma);
        ok = c.decode(llr, 80, hard, &it);
        snprintf(m, sizeof m, "decode noisy 64800 rate %d/15", r);
        CHECK(ok && hard == bits, m);
        printf("  64800 rate %2d/15: decoded in %d iterations\n", r, it);
        // the 8-bit batch decoder takes every code (7/15 has checks of degree 86, more than the 64 it first allowed)
        std::vector<int8_t> q(64800);
        for (int i = 0; i < 64800; i++) q[i] = bits[i] ? -20 : 20;
        std::vector<std::vector<uint8_t>> bh;
        std::vector<char> bok;
        c.decodeBatch({q.data()}, 40, bh, bok);
        snprintf(m, sizeof m, "batch decode 64800 rate %d/15", r);
        CHECK(bok[0] && bh[0] == bits, m);
    }
    printf(fails ? "atsc3 ldpc: FAILED\n" : "atsc3 ldpc: ok\n");
    return fails ? 1 : 0;
}
