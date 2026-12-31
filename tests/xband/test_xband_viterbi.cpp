// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The block Viterbi decoder of the X-band links against the plain one (hrpt::Viterbi, a pair at a time): the same bits for the same soft values
// on noisy input, no more wrong bits with its shorter soft values than the plain decoder makes with the long ones, and a fraction of the cost.
#include "dect2/dsp/viterbi27_block.h"
#include "dect2/common/stable_random.h"
#include "dect2/dsp/scalar_math.h"
#include "dect2/hrpt/hrpt_gen.h"
#include "dect2/hrpt/hrpt_proto.h"
#include "dect2/xband/xband_kernels.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Signal { std::vector<uint8_t> bits; std::vector<float> a, b; };
// Coded bits as +-1 with noise; the noise alone where the signal fades
static Signal coded(size_t n, double ebN0, uint32_t seed, size_t fadeFrom = 0, size_t fadeTo = 0) {
    std::mt19937 r(seed);
    dect2::normal_distribution<float> nd(0, (float)std::sqrt(1 / std::pow(10, ebN0 / 10)));
    hrpt::CcsdsEncoder e;
    Signal s;
    for (size_t i = 0; i < n; i++) {
        const int bit = (int)(r() & 1);
        uint8_t c, d;
        e.push(bit, c, d);
        d ^= 1;   // the encoder has the second bit inverted, the decoders take it as it was
        const float amp = i >= fadeFrom && i < fadeTo ? 0.f : 1.f;
        s.bits.push_back((uint8_t)bit); s.a.push_back((c ? amp : -amp) + nd(r)); s.b.push_back((d ? amp : -amp) + nd(r));
    }
    return s;
}
static std::vector<int8_t> soft(const Signal& s, float gain, int limit) {
    std::vector<int8_t> v(2 * s.a.size());
    xband::softPairs(s.a.data(), gain, s.b.data(), gain, limit, s.a.size(), v.data());
    return v;
}
static std::vector<uint8_t> plain(const std::vector<int8_t>& v) {
    hrpt::Viterbi d;
    for (size_t i = 0; i < v.size(); i += 2) d.push(v[i], v[i + 1]);
    d.flush();
    return d.out();
}
static std::vector<uint8_t> block(const std::vector<int8_t>& v, size_t len) {
    dsp::BlockViterbi27 d;
    std::vector<uint64_t> w;
    std::vector<uint8_t> out, rest;
    d.push(v.data(), std::min<size_t>(100, v.size() / 2), w);   // dropped by the reset
    d.reset(); w.clear();
    for (size_t i = 0; i < v.size() / 2; i += len) d.push(&v[2 * i], std::min(len, v.size() / 2 - i), w);
    for (uint64_t x : w) for (int k = 63; k >= 0; k--) out.push_back((uint8_t)(x >> k & 1));
    d.flush(rest);
    CHECK(rest.size() < 160, "%zu bits waited", rest.size());
    out.insert(out.end(), rest.begin(), rest.end());
    return out;
}
static size_t apart(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    CHECK(a.size() == b.size(), "%zu and %zu bits", a.size(), b.size());
    size_t n = 0;
    for (size_t i = 0; i < std::min(a.size(), b.size()); i++) n += a[i] != b[i];
    return n;
}

static void softBits() {
    std::vector<float> v;
    for (int i = -400; i <= 400; i++) for (float d : {-1e-6f, 0.f, 1e-6f}) v.push_back((float)i * 0.5f + d);
    std::vector<int8_t> o(2 * v.size());
    xband::softPairs(v.data(), 1, v.data(), -1, 127, v.size(), o.data());
    size_t bad = 0;
    for (size_t i = 0; i < v.size(); i++) bad += o[2 * i] != dsp::softBit8(v[i]) || o[2 * i + 1] != dsp::softBit8(-v[i]);
    CHECK(bad == 0, "%zu soft bits differ from softBit8", bad);
}

int main() {
    softBits();
    // the same soft values, from a clean signal to one that cannot be decoded and noise alone in the middle
    for (double ebN0 : {8.0, 4.0, 2.0, 0.0, -3.0}) {
        const std::vector<int8_t> v = soft(coded(200000, ebN0, 5, 90000, 110000), 14, dsp::BlockViterbi27::kMax);
        const std::vector<uint8_t> p = plain(v);
        for (size_t len : {(size_t)1, (size_t)63, (size_t)1000, (size_t)200000}) {
            const size_t d = apart(p, block(v, len));
            CHECK(d == 0, "%.0f dB, blocks of %zu: %zu bits differ", ebN0, len, d);
        }
    }
    // wrong bits of the two with the soft values each is given
    for (double ebN0 : {2.0, 3.0, 4.0}) {
        const Signal s = coded(1000000, ebN0, 9);
        const size_t p = apart(s.bits, plain(soft(s, 40, 127))), b = apart(s.bits, block(soft(s, 14, dsp::BlockViterbi27::kMax), 2048));
        printf("  Eb/N0 %.0f dB: %zu wrong bits in a million, plain decoder %zu\n", ebN0, b, p);
        CHECK((double)b < 1.12 * (double)p + 40, "%.0f dB: %zu wrong bits, plain %zu", ebN0, b, p);
    }
    // the cost: a third of the plain decoder's or less where there are vectors, checked with a wide margin
    const std::vector<int8_t> v = soft(coded(1000000, 5, 3), 14, dsp::BlockViterbi27::kMax);
    double tp = 1e9, tb = 1e9;
    size_t n = 0;
    for (int k = 0; k < 5; k++) {
        double t = threadCpuSecs(); n += plain(v).size(); tp = std::min(tp, threadCpuSecs() - t);
        dsp::BlockViterbi27 d; std::vector<uint64_t> w; w.reserve(1 << 14);
        t = threadCpuSecs();
        for (size_t i = 0; i < 1000000; i += 2048) d.push(&v[2 * i], std::min<size_t>(2048, 1000000 - i), w);
        tb = std::min(tb, threadCpuSecs() - t); n += w.size();
    }
    printf("  %.2f ns a bit, plain decoder %.2f\n", tb * 1e3, tp * 1e3);
#if defined(NDEBUG) && (defined(__x86_64__) || defined(__aarch64__)) && !defined(DECT2_TEST_FORCE_AVX2)   // forced: an emulator, whose time says nothing
    if (!cpuClockCoarse()) CHECK(tb < 0.6 * tp, "%.2f ns a bit against %.2f", tb * 1e3, tp * 1e3);
#endif
    CHECK(n > 0, "no bits");
    printf(fails ? "FAILED %d\n" : "OK\n", fails);
    return fails != 0;
}
