// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The words the DTMB LDPC decoder passes without an iteration (their hard decisions are a codeword once the five punctured bits are solved), and
// only those: every single parity check is seen to count, and damaged, erased, random and not-a-number input is not taken for clean. With an
// iteration limit of 0 the decoder can only say ok through that shortcut. All of it for the float decoder and, where there is one, the fixed point
// one, which must also give the same words as the float one on noise and, with its second try, on words whose bits differ greatly in strength.
#include "dect2/dtmb/dtmb_ldpc.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

using namespace dect2::dtmb;

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { if (failures++ < 40) { printf("FAIL line %d: %s  ", __LINE__, #c); printf(__VA_ARGS__); printf("\n"); } } } while (0)

using Word = std::vector<uint8_t>;

// For every parity check, the parity bits of an error pattern that breaks this check and no other: the inverse of the parity part of the matrix
static std::vector<std::vector<uint64_t>> singleCheckErrors(const LdpcCode& code) {
    int count = 0, rows = 0;
    const LdpcBlock* b = ldpcBlocks(code.rate(), count, rows);
    const size_t n = (size_t)code.parityBits(), w = (n + 63) / 64;
    std::vector<std::vector<uint64_t>> m(n, std::vector<uint64_t>(2 * w, 0));
    for (int k = 0; k < count; k++) {
        if (b[k].col >= rows) continue;
        for (int i = 0; i < kLdpcZ; i++) {
            const size_t v = (size_t)(b[k].col * kLdpcZ + (i + b[k].shift) % kLdpcZ);
            m[(size_t)(b[k].row * kLdpcZ + i)][v / 64] ^= 1ull << (v % 64);
        }
    }
    for (size_t i = 0; i < n; i++) m[i][w + i / 64] |= 1ull << (i % 64);
    for (size_t c = 0; c < n; c++) {
        size_t p = c;
        while (p < n && !((m[p][c / 64] >> (c % 64)) & 1)) p++;
        if (p == n) { CHECK(false, "singular matrix"); return {}; }
        std::swap(m[p], m[c]);
        const uint64_t* s = m[c].data();
        for (size_t r = 0; r < n; r++) {
            uint64_t* d = m[r].data();
            if (r != c && ((d[c / 64] >> (c % 64)) & 1)) for (size_t k = c / 64; k < 2 * w; k++) d[k] ^= s[k];
        }
    }
    for (auto& r : m) r.erase(r.begin(), r.begin() + (std::ptrdiff_t)w);   // row v, bit k: parity bit v is in the pattern of check k
    return m;
}

// whether the hard decisions are a codeword for some value of the five punctured bits, the slow way
static bool isCodeword(const LdpcCode& code, const std::vector<float>& llr) {
    Word full((size_t)kLdpcVars);
    for (int i = 0; i < kLdpcSent; i++) full[(size_t)i + 5] = llr[(size_t)i] < 0.f;
    for (int p = 0; p < 32; p++) {
        for (int k = 0; k < 5; k++) full[(size_t)k] = (uint8_t)((p >> k) & 1);
        if (code.syndromeWeight(full.data()) == 0) return true;
    }
    return false;
}

static void testRate(Rate rate, bool fixed) {
    const LdpcCode& code = ldpcCode(rate);
    LdpcCode::Decoder dec(code), ref(code);
    dec.setFixedPoint(fixed);
    ref.setFixedPoint(false);
    const size_t k = (size_t)code.infoBits(), sentN = (size_t)kLdpcSent;
    std::mt19937 rng(4100u + (unsigned)rate);
    std::normal_distribution<float> nd(0.f, 1.f);
    Word info(k), full((size_t)kLdpcVars), out(k), outRef(k);
    std::vector<float> llr(sentN);
    auto newWord = [&] {
        for (auto& x : info) x = (uint8_t)(rng() & 1);
        code.encodeFull(info.data(), full.data());
        for (size_t i = 0; i < sentN; i++) llr[i] = (full[i + 5] ? -4.f : 4.f) * (1.f + 0.2f * (float)(rng() % 5));
    };
    auto same = [&] { return std::memcmp(out.data(), info.data(), k) == 0; };
    char name[40];
    snprintf(name, sizeof name, "rate %s %s", rateName(rate), fixed ? "fixed" : "float");

    // clean words, whatever their punctured bits
    unsigned patterns = 0;
    for (int n = 0; n < 300; n++) {
        newWord();
        unsigned p = 0;
        for (int i = 0; i < 5; i++) p |= (unsigned)full[(size_t)i] << i;
        patterns |= 1u << p;
        std::fill(out.begin(), out.end(), (uint8_t)2);
        const auto r = dec.decode(llr.data(), out.data(), 0);
        CHECK(r.ok && same(), "%s: clean word with punctured bits %u needs an iteration", name, p);
    }
    CHECK(patterns == 0xFFFFFFFFu, "%s: punctured patterns seen %08x", name, patterns);

    // one unsatisfied check, for each check of the matrix
    const auto inv = singleCheckErrors(code);
    long passed = 0;
    for (size_t c = 0; c < inv.size(); c++) {
        if (c % 127 == 0) newWord();
        Word w = full;
        for (size_t v = 0; v < inv.size(); v++) w[v] ^= (uint8_t)((inv[v][c / 64] >> (c % 64)) & 1);
        if (c % 401 == 0) CHECK(code.syndromeWeight(w.data()) == 1, "%s: pattern of check %zu", name, c);
        std::vector<float> x(sentN);
        for (size_t i = 0; i < sentN; i++) x[i] = w[i + 5] ? -4.f : 4.f;
        passed += dec.decode(x.data(), out.data(), 0).ok;
    }
    CHECK(passed == 0, "%s: %ld words with one unsatisfied check taken for clean", name, passed);

    // one wrong bit, every position; the iterations then repair it
    newWord();
    passed = 0;
    for (size_t i = 0; i < sentN; i++) {
        llr[i] = -llr[i];
        passed += dec.decode(llr.data(), out.data(), 0).ok;
        if (i % 97 == 0) {
            const auto r = dec.decode(llr.data(), out.data(), 60);
            CHECK(r.ok && r.iterations >= 1 && same(), "%s: wrong bit %zu not repaired", name, i);
        }
        llr[i] = -llr[i];
    }
    CHECK(passed == 0, "%s: %ld words with one wrong bit taken for clean", name, passed);

    // 1 to 20 wrong bits, anywhere or side by side
    passed = 0;
    for (int n = 0; n < 2000; n++) {
        newWord();
        const int wrong = 1 + n % 20;
        const size_t at = rng() % (sentN - 20);
        for (int j = 0; j < wrong;) {
            const size_t i = (n / 20) & 1 ? at + (size_t)j : rng() % sentN;
            if ((llr[i] < 0.f) != (full[i + 5] != 0)) continue;
            llr[i] = -llr[i];
            j++;
        }
        passed += dec.decode(llr.data(), out.data(), 0).ok;
        if (n % 10 == 0) {
            const auto r = dec.decode(llr.data(), out.data(), 60);
            CHECK(r.ok && same(), "%s: %d wrong bits not repaired", name, wrong);
        }
    }
    CHECK(passed == 0, "%s: %ld words with wrong bits taken for clean", name, passed);

    // erasures and values that are not a number: both read as a zero bit, clean only when the bits they hide were zeros. The iterations repair
    // erasures; a value that is not a number counts as a certain zero, which they cannot always overrule.
    int cleanSeen = 0;
    for (int n = 0; n < 60; n++) {
        newWord();
        const float hole = n & 1 ? std::numeric_limits<float>::quiet_NaN() : 0.f;
        const int holes = n < 20 ? 1 : n < 40 ? 3 : 200;
        for (int j = 0; j < holes; j++) llr[rng() % sentN] = hole;
        const bool want = isCodeword(code, llr), got = dec.decode(llr.data(), out.data(), 0).ok;
        cleanSeen += want;
        CHECK(want == got, "%s: %d holes, codeword %d, taken for clean %d", name, holes, want, got);
        CHECK(!got || same(), "%s: %d holes, wrong bits", name, holes);
        const auto r = dec.decode(llr.data(), out.data(), 60);
        if (!(n & 1)) CHECK(r.ok && same(), "%s: %d holes not repaired", name, holes);
        CHECK(!r.ok || same(), "%s: %d holes, wrong word accepted", name, holes);
    }
    CHECK(cleanSeen > 0 && cleanSeen < 60, "%s: %d of 60 words with holes are codewords", name, cleanSeen);

    // no signal at all
    std::fill(llr.begin(), llr.end(), 0.f);
    CHECK(!dec.decode(llr.data(), out.data(), 60).ok, "%s: all zero", name);
    for (int n = 0; n < 200; n++) {
        for (auto& v : llr) v = nd(rng) * (n & 1 ? 100.f : 1.f);
        CHECK(!dec.decode(llr.data(), out.data(), n < 20 ? 60 : 0).ok, "%s: noise accepted", name);
    }

    // The outer code sees what was sent: a wrong bit inside a codeword is left for BCH, which corrects it
    const int blocks = (int)k / kBchN;
    for (int n = 0; n < 20; n++) {
        for (int b = 0; b < blocks; b++) {
            uint8_t msg[kBchK];
            for (auto& x : msg) x = (uint8_t)(rng() & 1);
            bchEncode(msg, &info[(size_t)(b * kBchN)]);
        }
        const Word right = info;
        const size_t bad = rng() % k;
        info[bad] ^= 1;
        code.encodeFull(info.data(), full.data());
        for (size_t i = 0; i < sentN; i++) llr[i] = full[i + 5] ? -4.f : 4.f;
        CHECK(dec.decode(llr.data(), out.data(), 0).ok && same(), "%s: word with a wrong information bit", name);
        for (int b = 0; b < blocks; b++) CHECK(bchDecode(&out[(size_t)(b * kBchN)]) == (b == (int)bad / kBchN ? 1 : 0), "%s: BCH block %d", name, b);
        CHECK(out == right, "%s: BCH output", name);
    }

    // noise about 1 dB above the threshold: the same words as the float decoder, in the same number of iterations but for a few
    const double db[3] = {3.0, 3.2, 4.2};
    const float sigma = (float)std::sqrt(0.5 / ((double)k / kLdpcSent * std::pow(10.0, db[(int)rate] / 10)));
    long it = 0, itRef = 0;
    for (int n = 0; n < 100; n++) {
        newWord();
        for (size_t i = 0; i < sentN; i++) llr[i] = 2.f * ((full[i + 5] ? -1.f : 1.f) + sigma * nd(rng)) / (sigma * sigma);
        const auto r = dec.decode(llr.data(), out.data(), 60), f = ref.decode(llr.data(), outRef.data(), 60);
        CHECK(r.ok && f.ok && same() && out == outRef, "%s: noisy word %d: ok %d, float %d", name, n, r.ok, f.ok);
        it += r.iterations; itRef += f.iterations;
    }
    CHECK(std::labs(it - itRef) <= itRef / 50 + 2, "%s: %ld iterations, float %ld", name, it, itRef);
    printf("%s: %ld iterations on 100 noisy words, float %ld; %d failures so far\n", name, it, itRef, failures);
}

// Bits of very different strength, as those of 64QAM: the weak ones must not be rounded away. Near the threshold, where many words fail.
static void testWeakBits() {
    const LdpcCode& code = ldpcCode(Rate::R08);
    LdpcCode::Decoder fx(code), ref(code);
    ref.setFixedPoint(false);
    const size_t k = (size_t)code.infoBits();
    std::mt19937 rng(6400);
    std::normal_distribution<float> nd(0.f, 1.f);
    const float amp[3] = {2.f, 1.f, 0.5f};
    Word info(k), sent((size_t)kLdpcSent), out(k);
    std::vector<float> llr((size_t)kLdpcSent);
    int lost = 0, lostRef = 0;
    for (int n = 0; n < 1500; n++) {
        for (auto& x : info) x = (uint8_t)(rng() & 1);
        code.encode(info.data(), sent.data());
        for (size_t i = 0; i < sent.size(); i++) {
            const float a = 2.44f * amp[i % 3];
            llr[i] = 2.f * a * ((sent[i] ? -a : a) + nd(rng));
        }
        lost += !fx.decode(llr.data(), out.data(), 60).ok || out != info;
        lostRef += !ref.decode(llr.data(), out.data(), 60).ok || out != info;
    }
    printf("bits of different strength: %d of 1500 words lost, float %d\n", lost, lostRef);
    CHECK(lostRef > 200 && lostRef < 1200, "level: %d", lostRef);
    CHECK(lost <= lostRef + lostRef / 10, "the fixed point decoder loses %d words, float %d", lost, lostRef);
}

// Words whose bits differ so much in strength that 16 bits cannot hold them: decoded by the second try, in float
static void testSecondTry() {
    const size_t sentN = (size_t)kLdpcSent;
    std::mt19937 rng(5900);
    std::normal_distribution<float> nd(0.f, 1.f);
    std::vector<float> llr(sentN);
    // 1: interference pulses, 30 % of the symbols (2 bits each) at 35 dB and the rest near the threshold: the strong ones set the scale and the
    //    weak ones are rounded away. 2: a carrier wave, 100 bits up to ten times as strong as the rest and half of them wrong: the totals grow to
    //    the clip before the wrong ones are overruled. 3: 15 % of the bits at 27 dB: fewer weak ones, and the strong ones may not hide them.
    for (int kind = 1; kind <= 3; kind++) {
        const LdpcCode& code = ldpcCode(kind == 2 ? Rate::R04 : Rate::R08);
        LdpcCode::Decoder fx(code), ref(code);
        ref.setFixedPoint(false);
        Word info((size_t)code.infoBits()), sent(sentN), out(info.size());
        const int words = 200;
        int lost = 0, lostRef = 0;
        for (int n = 0; n < words; n++) {
            for (auto& x : info) x = (uint8_t)(rng() & 1);
            code.encode(info.data(), sent.data());
            float a = 0.f;
            for (size_t i = 0; i < sentN; i++) {
                const float s = sent[i] ? -1.f : 1.f;
                if (kind == 1) {
                    if (i % 2 == 0) a = std::sqrt(std::pow(10.f, (rng() % 10 < 3 ? 35.f : 4.4f) / 10.f));   // signal / noise of a bit
                    llr[i] = 2.f * a * (s * a + nd(rng));
                } else if (kind == 3) {
                    a = std::sqrt(std::pow(10.f, (rng() % 100 < 15 ? 27.f : 4.8f) / 10.f));
                    llr[i] = 2.f * a * (s * a + nd(rng));
                } else llr[i] = s * (0.2f + 0.02f * (float)(rng() % 100));
            }
            if (kind == 2) for (int j = 0; j < 100; j++) {
                const size_t i = rng() % sentN;
                llr[i] = (rng() & 1 ? 10.f : -10.f) * (0.2f + 0.008f * (float)(rng() % 100));
            }
            lost += !fx.decode(llr.data(), out.data(), 60).ok || out != info;
            lostRef += !ref.decode(llr.data(), out.data(), 60).ok || out != info;
        }
        printf("%s: %d of %d words lost, float %d\n", kind == 1 ? "30 % of the symbols strong" : kind == 2 ? "a few bits far stronger" : "15 % of the bits strong", lost, words, lostRef);
        CHECK(lostRef < words / 5, "kind %d, level: %d", kind, lostRef);
        CHECK(lost <= lostRef + words / 50, "kind %d: %d words lost, float %d", kind, lost, lostRef);
    }
}

int main() {
    for (int r = 0; r < 3; r++)
        for (int fx = 0; fx <= (LdpcCode::Decoder::hasFixedPoint() ? 1 : 0); fx++) testRate((Rate)r, fx != 0);
    if (LdpcCode::Decoder::hasFixedPoint()) { testWeakBits(); testSecondTry(); }
    printf(failures ? "dtmb_ldpcclean: %d FAILED\n" : "dtmb_ldpcclean: all passed\n", failures);
    return failures ? 1 : 0;
}
