// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/voice/vocoder_fec.h"
#include <algorithm>
#include <atomic>
#include <cstring>

namespace dect2::voicefec {

namespace {

std::atomic<bool> gOn{true};

constexpr uint32_t kGenPoly = 0xC75;   // x^11 + x^10 + x^6 + x^5 + x^4 + x^2 + 1, the generator of the cyclic Golay (23,12) code

struct Book {
    uint32_t w23[4096];
    uint32_t w24[4096];
    Book() {
        for (uint32_t d = 0; d < 4096; d++) {
            uint32_t r = d << 11;
            for (int i = 22; i >= 11; i--) if (r & (1u << i)) r ^= kGenPoly << (i - 11);
            const uint32_t cw = (d << 11) | (r & 0x7FF);
            w23[d] = cw;
            w24[d] = (cw << 1) | (uint32_t)__builtin_parity(cw);
        }
    }
};
const Book& book() { static const Book b; return b; }

struct Cand { uint32_t data; int cost; int flips; };

// the best three code words by cost
void best3(uint32_t rx, const uint8_t* rel, int n, Cand out[3]) {
    const uint32_t* w = n == 24 ? book().w24 : book().w23;
    // the cost of every pattern of 8 wrong bits, once for each byte of the word: three look-ups a code word
    uint16_t t[3][256];
    for (int k = 0; k < 3; k++) {
        t[k][0] = 0;
        for (int b = 0; b < 8; b++) {
            const int at = 8 * k + b, r = at < n ? rel[at] : 0;
            for (int i = 0; i < 1 << b; i++) t[k][(1 << b) + i] = (uint16_t)(t[k][i] + r);
        }
    }
    for (int i = 0; i < 3; i++) out[i] = {0, 1 << 30, 0};
    for (uint32_t d = 0; d < 4096; d++) {
        const uint32_t diff = w[d] ^ rx;
        const int c = t[0][diff & 255] + t[1][diff >> 8 & 255] + t[2][diff >> 16 & 255];
        if (c >= out[2].cost) continue;
        const Cand cur{d, c, __builtin_popcount(diff)};
        if (c < out[0].cost) { out[2] = out[1]; out[1] = out[0]; out[0] = cur; }
        else if (c < out[1].cost) { out[2] = out[1]; out[1] = cur; }
        else out[2] = cur;
    }
}

// The errors of a hard word: the (23,12) code is perfect, every remainder belongs to exactly one pattern of up to 3 wrong bits.
struct Patterns {
    uint32_t e[2048];
    static uint32_t remainder(uint32_t w) { return book().w23[w >> 11 & 0xFFF] ^ (w & 0x7FFFFF); }   // of the systematic word: only the 11 parity bits can differ
    Patterns() {
        for (uint32_t& v : e) v = 0;
        for (int a = 0; a < 23; a++)
            for (int b = a; b < 23; b++)
                for (int c = b; c < 23; c++) {
                    const uint32_t p = 1u << a | 1u << b | 1u << c;
                    e[remainder(p)] = p;
                }
    }
};

// the whitening of C1 from the 12 data bits of C0 (the AMBE modulation sequence): bit j of the result is the mask of fr[1][j]
uint32_t c1Mask(uint32_t c0data) {
    unsigned pr = (16u * c0data) & 0xFFFF;
    uint32_t m = 0;
    for (int k = 1; k <= 23; k++) {
        pr = (173u * pr + 13849u) & 0xFFFF;
        if (pr >> 15) m |= 1u << (23 - k);
    }
    return m;
}

} // namespace

bool enabled() { return gOn.load(); }
void setEnabled(bool on) { gOn.store(on); }

uint32_t golay23Encode(uint32_t d) { return book().w23[d & 0xFFF]; }
uint32_t golay24Encode(uint32_t d) { return book().w24[d & 0xFFF]; }

Decoded golaySoft(uint32_t rx, const uint8_t* rel, int n) {
    Cand c[3];
    best3(rx, rel, n, c);
    Decoded d;
    d.data = c[0].data;
    d.word = n == 24 ? golay24Encode(c[0].data) : golay23Encode(c[0].data);
    d.cost = c[0].cost; d.flips = c[0].flips;
    d.margin = c[1].cost - c[0].cost;
    return d;
}

int hardErrors(const char fr[4][24]) {
    static const Patterns pat;
    uint32_t rx0 = 0, rx1 = 0;
    for (int j = 0; j < 24; j++) rx0 |= (uint32_t)(fr[0][j] & 1) << j;
    for (int j = 0; j < 23; j++) rx1 |= (uint32_t)(fr[1][j] & 1) << j;
    const uint32_t w = (rx0 >> 1) ^ pat.e[Patterns::remainder(rx0 >> 1)];   // bit 0 is the parity of the other 23
    const uint32_t x = rx1 ^ c1Mask(w >> 11);
    return __builtin_popcount(rx0 ^ (w << 1 | (uint32_t)__builtin_parity(w))) + __builtin_popcount(pat.e[Patterns::remainder(x)]);
}

void imbeXor88(char fr[8][23], const uint8_t ks[11]) {
    static const Patterns pat;
    static const int kData[8] = {12, 12, 12, 12, 11, 11, 11, 7};
    // the parity bits of each of the 11 data bits of the Hamming (15,11) code, the first data bit first
    static const uint8_t kHam[11] = {15, 14, 13, 12, 11, 10, 9, 7, 6, 5, 3};
    uint32_t rx = 0;
    for (int j = 0; j < 23; j++) rx |= (uint32_t)(fr[0][j] & 1) << j;
    const uint32_t u0 = ((rx ^ pat.e[Patterns::remainder(rx)]) >> 11) & 0xFFF;
    int at = 0;
    unsigned p0 = 0, p1 = 0;   // the whitening as it is, and as it has to be for the new c0 data
    for (int w = 0; w < 8; w++) {
        uint32_t k = 0;
        for (int i = 0; i < kData[w]; i++, at++) k = (k << 1) | ((ks[at >> 3] >> (7 - (at & 7))) & 1u);
        uint32_t x = k;
        int n = 7;
        if (w < 4) { x = golay23Encode(k); n = 23; }
        else if (w < 7) {
            uint32_t par = 0;
            for (int i = 0; i < 11; i++) if ((k >> (10 - i)) & 1) par ^= kHam[i];
            x = k << 4 | par; n = 15;
        }
        if (w == 0) { p0 = 16u * u0; p1 = 16u * (u0 ^ k); }
        for (int j = n - 1; j >= 0; j--) {
            uint32_t b = (x >> j) & 1;
            if (w > 0 && w < 7) {
                p0 = (173u * p0 + 13849u) & 0xFFFF; p1 = (173u * p1 + 13849u) & 0xFFFF;
                b ^= (p0 ^ p1) >> 15;
            }
            fr[w][j] = (char)((fr[w][j] ^ (int)b) & 1);
        }
    }
}

FrameInfo AmbeProtector::process(const char fr[4][24], const uint8_t rel[4][24], char out[4][24]) {
    FrameInfo fi;
    frames++;
    memcpy(out, fr, 96);
    uint32_t rx0 = 0, rx1 = 0;
    uint8_t r0[24], r1[23];
    for (int j = 0; j < 24; j++) { rx0 |= (uint32_t)(fr[0][j] & 1) << j; r0[j] = rel[0][j]; }
    for (int j = 0; j < 23; j++) { rx1 |= (uint32_t)(fr[1][j] & 1) << j; r1[j] = rel[1][j]; }

    const Book& bk = book();
    const uint32_t d0 = (rx0 >> 12) & 0xFFF;   // the data of the extended word (w24 = Golay (23,12) << 1 | parity): bits 23..12
    const uint32_t m0 = c1Mask(d0);
    const uint32_t x1 = rx1 ^ m0;
    bool bad = false;
    if (bk.w24[d0] == rx0 && bk.w23[(x1 >> 11) & 0xFFF] == x1) {
        // both words are code words as received: nothing to correct
    } else {
        Cand c0[3];
        best3(rx0, r0, 24, c0);
        int bestTotal = 1 << 30, secondTotal = 1 << 30, bi = 0;
        Cand bestC1{};
        for (int i = 0; i < 3; i++) {
            if (c0[i].cost >= (1 << 30)) continue;
            Cand c1[3];
            best3(rx1 ^ c1Mask(c0[i].data), r1, 23, c1);
            const int t = c0[i].cost + c1[0].cost;
            if (t < bestTotal) { secondTotal = bestTotal; bestTotal = t; bi = i; bestC1 = c1[0]; }
            else if (t < secondTotal) secondTotal = t;
        }
        const uint32_t w0 = bk.w24[c0[bi].data];
        const uint32_t w1 = bk.w23[bestC1.data] ^ c1Mask(c0[bi].data);
        for (int j = 0; j < 24; j++) out[0][j] = (char)((w0 >> j) & 1);
        for (int j = 0; j < 23; j++) out[1][j] = (char)((w1 >> j) & 1);
        fi.c0Flips = c0[bi].flips; fi.c1Flips = bestC1.flips; fi.cost = bestTotal;
        fi.repaired = fi.c0Flips + fi.c1Flips > 0;
        // an unreliable decision: too many bits changed (the Golay code is perfect: beyond 3 errors a word is just as near a wrong code word),
        // or a runner-up nearly as good
        const int margin = secondTotal - bestTotal;
        bad = fi.c0Flips >= 4 || fi.c1Flips >= 5 || fi.c0Flips + fi.c1Flips >= 7 || margin < 40;
    }

    if (fi.repaired) repairedFrames++;
    if (!bad) {
        memcpy(last_, out, 96);
        have_ = true; repeats_ = 0;
        return fi;
    }
    // conceal: the first bad frame in a row repeats the last good frame once, every later one is muted (never invented speech)
    fi.concealed = true; fi.repaired = false;
    concealedFrames++; repairedFrames -= fi.c0Flips + fi.c1Flips > 0 ? 1 : 0;
    repeats_++;
    fi.gain = repeats_ <= kMaxRepeats ? 1.f : 0.f;
    if (have_) memcpy(out, last_, 96);
    else fi.gain = 0.f;
    return fi;
}

FrameInfo AmbeProtector::processHard(const char fr[4][24], char out[4][24]) {
    uint8_t rel[4][24];
    memset(rel, 128, sizeof(rel));
    return process(fr, rel, out);
}

FrameInfo FrameConcealer::step(const char* in, char* out, size_t n, bool bad, int errs) {
    FrameInfo fi;
    frames++;
    if (!bad) {
        memcpy(out, in, n);
        last_.assign(in, in + n);
        have_ = true; repeats_ = 0;
        fi.c0Flips = errs; fi.repaired = errs > 0;
        if (fi.repaired) repairedFrames++;
        return fi;
    }
    fi.concealed = true;
    concealedFrames++;
    repeats_++;
    fi.gain = repeats_ == 1 ? 0.7f : 0.f;
    if (have_) memcpy(out, last_.data(), n); else { memcpy(out, in, n); fi.gain = 0.f; }
    return fi;
}

void permuteReliability(const int perm[96], const uint8_t rel72[72], uint8_t rel[4][24]) {
    for (int i = 0; i < 96; i++) rel[i / 24][i % 24] = perm[i] >= 0 && perm[i] < 72 ? rel72[perm[i]] : 128;
}

void ambeData49(const char fr[4][24], uint8_t d[49]) {
    int k = 0;
    uint32_t d0 = 0;
    for (int j = 23; j >= 12; j--) { d[k++] = (uint8_t)(fr[0][j] & 1); d0 = (d0 << 1) | (uint32_t)(fr[0][j] & 1); }
    const uint32_t m = c1Mask(d0);
    for (int j = 22; j >= 11; j--) d[k++] = (uint8_t)((fr[1][j] ^ (int)((m >> j) & 1)) & 1);
    for (int j = 10; j >= 0; j--) d[k++] = (uint8_t)(fr[2][j] & 1);
    for (int j = 13; j >= 0; j--) d[k++] = (uint8_t)(fr[3][j] & 1);
}

void ambeFrameFrom49(const uint8_t d[49], char fr[4][24]) {
    uint32_t d0 = 0, d1 = 0;
    for (int i = 0; i < 12; i++) { d0 = (d0 << 1) | (d[i] & 1u); d1 = (d1 << 1) | (d[12 + i] & 1u); }
    const uint32_t w0 = golay24Encode(d0), w1 = golay23Encode(d1) ^ c1Mask(d0);
    for (int j = 0; j < 24; j++) fr[0][j] = (char)((w0 >> j) & 1);
    for (int j = 0; j < 23; j++) fr[1][j] = (char)((w1 >> j) & 1);
    fr[1][23] = 0;
    for (int i = 0; i < 11; i++) fr[2][10 - i] = (char)(d[24 + i] & 1);
    for (int i = 0; i < 14; i++) fr[3][13 - i] = (char)(d[35 + i] & 1);
}

} // namespace dect2::voicefec
