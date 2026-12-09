// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL sweep start-position ID: see kaal_sweeppos.h.
#include "dect2/kaal/kaal_sweeppos.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/kaal/kaal_phy.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace dect2 {
namespace kaal {
namespace {
using cf = std::complex<float>;
const double kPi = 3.14159265358979323846;
constexpr int L = kSwL;

const std::vector<cf>& baseChirp2() {   // wrapped up chirp (-5 .. +5 kHz), two periods long so a cyclic shift is a contiguous slice
    static const std::vector<cf> t = [] {
        std::vector<cf> a(2 * (size_t)L);
        double ph = 0;
        for (int n = 0; n < L; n++) {
            a[(size_t)n] = cf((float)std::cos(ph), (float)std::sin(ph));
            double f = std::fmod(-5000.0 + 10000.0 * n / L + 5000.0, 10000.0) - 5000.0;
            ph += 2 * kPi * f / 48000.0;
        }
        for (int n = 0; n < L; n++) a[(size_t)(L + n)] = a[(size_t)n];
        return a;
    }();
    return t;
}
int shiftOf(int pos, int mode) { return (int)((long)pos * L / sweepPosCount(mode)); }

uint16_t crc16(const std::vector<uint8_t>& bits) {
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < bits.size(); i += 8) {
        uint8_t b = 0;
        for (size_t k = 0; k < 8; k++) b = (uint8_t)((b << 1) | (i + k < bits.size() ? bits[i + k] : 0));
        c ^= (uint16_t)(b << 8);
        for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    }
    return c;
}
void putBits(std::vector<uint8_t>& v, unsigned x, int n) { for (int i = n - 1; i >= 0; i--) v.push_back((uint8_t)((x >> i) & 1)); }
unsigned getBits(const std::vector<uint8_t>& v, size_t& p, int n) { unsigned x = 0; while (n-- > 0) x = (x << 1) | v[p++]; return x; }
int groupBits(int n) { return n == 3 ? 16 : n == 2 ? 11 : 6; }

bool packText(const std::string& in, std::vector<uint8_t>& bits) {
    if (in.empty() || (int)in.size() > kPosMaxChars) return false;
    std::string s = in;
    for (char& c : s) if (c >= 'a' && c <= 'z') c = (char)(c - 32);
    std::vector<int> code;
    for (char c : s) { const char* p = std::strchr(kIdAlphabet, c); if (!p || c == 0) return false; code.push_back((int)(p - kIdAlphabet)); }
    bits.clear();
    putBits(bits, (unsigned)s.size() - 1, 4);
    for (size_t i = 0; i < code.size(); i += 3) {
        const int n = (int)std::min<size_t>(3, code.size() - i);
        unsigned v = 0;
        for (int k = 0; k < n; k++) v = v * 40 + (unsigned)code[i + (size_t)k];
        putBits(bits, v, groupBits(n));
    }
    putBits(bits, crc16(bits), 16);
    return true;
}
bool unpackText(const std::vector<uint8_t>& bits, std::string& out) {
    size_t p = 0;
    const int len = (int)getBits(bits, p, 4) + 1;
    std::string s;
    for (int i = 0; i < len; i += 3) {
        const int n = std::min(3, len - i);
        unsigned v = getBits(bits, p, groupBits(n));
        char ch[3];
        for (int k = n - 1; k >= 0; k--) { ch[k] = kIdAlphabet[v % 40]; v /= 40; }
        if (v) return false;
        s.append(ch, (size_t)n);
    }
    std::vector<uint8_t> body(bits.begin(), bits.begin() + (std::ptrdiff_t)p);
    if (getBits(bits, p, 16) != crc16(body)) return false;
    out = s;
    return true;
}
}  // namespace

bool sweepPosSymbols(const std::string& text, int mode, std::vector<int>& syms) {
    if (mode != 1 && mode != 2) return false;
    std::vector<uint8_t> bits;
    if (!packText(text, bits)) return false;
    const int bpp = sweepPosBits(mode), np = sweepPosPayloadPeriods(mode);
    bits.resize((size_t)np * (size_t)bpp, 0);
    syms.assign({kSwFast2, kSwFast1, 100});
    for (int q = 0; q < np; q++) { size_t p = (size_t)q * (size_t)bpp; syms.push_back(100 + (int)getBits(bits, p, bpp)); }
    return true;
}

std::complex<double> sweepPosSampleAt(int kind, int mode, int m) {
    if (kind < 100) return sweepSampleAt(kind, m);
    const cf v = baseChirp2()[(size_t)(m + shiftOf(kind - 100, mode))];
    return std::complex<double>(v.real(), v.imag());
}

// ---------------------------------------------------------------- receiver
namespace {
// |cyclic correlation|^2 of the period y[0..L) with the base chirp rotated by s
float cyc(const cf* y, int s) {
    const cf* b = baseChirp2().data() + s;
    float re = 0, im = 0;
    for (int n = 0; n < L; n++) { re += y[n].real() * b[n].real() + y[n].imag() * b[n].imag(); im += y[n].imag() * b[n].real() - y[n].real() * b[n].imag(); }
    return re * re + im * im;
}

struct Search {
    const cf* x;
    size_t n;
    std::vector<float> h;
    double mean = 0;
};

bool attempt(const Search& S, size_t n0, int mode, std::string& out) {
    const int M = sweepPosCount(mode), Nc = sweepPosCycle(mode), np = sweepPosPayloadPeriods(mode), bpp = sweepPosBits(mode);
    std::vector<std::vector<float>> acc((size_t)np, std::vector<float>((size_t)M, 0.f));
    std::vector<float> e((size_t)M);
    double p = (double)n0;
    for (int j = 0; j < 12; j++, p += (double)Nc * L) {
        long best = (long)p;
        float bv = -1;   // follow clock drift: re-find the header near the expected place
        for (long k = (long)p - 150; k <= (long)p + 150; k++) if (k >= 0 && (size_t)k < S.h.size() && S.h[(size_t)k] > bv) { bv = S.h[(size_t)k]; best = k; }
        if ((size_t)best + (size_t)Nc * L > S.n) break;
        if (bv < 5.0 * S.mean) continue;
        p = (double)best;
        const cf* ref = S.x + best + 2L * L;
        int rs = 0;
        float rv = -1;
        for (int r = -700; r <= 700; r++) { const float v = cyc(ref, (r + L) % L); if (v > rv) { rv = v; rs = r; } }
        for (int q = 0; q < np; q++) {
            const cf* y = S.x + best + (3L + q) * L;
            double sum = 0;
            for (int m = 0; m < M; m++) { e[(size_t)m] = cyc(y, (shiftOf(m, mode) + rs + 2 * L) % L); sum += e[(size_t)m]; }
            const float inv = (float)(M / (sum > 0 ? sum : 1));
            for (int m = 0; m < M; m++) acc[(size_t)q][(size_t)m] += e[(size_t)m] * inv;
        }
        std::vector<uint8_t> bits;
        for (int q = 0; q < np; q++) {
            int b = 0;
            for (int m = 1; m < M; m++) if (acc[(size_t)q][(size_t)m] > acc[(size_t)q][(size_t)b]) b = m;
            putBits(bits, (unsigned)b, bpp);
        }
        if (unpackText(bits, out)) return true;
    }
    return false;
}
}  // namespace

bool sweepPosDecode(const cf* x, size_t n, SweepPosResult& r) {
    if (n < (size_t)5 * L) return false;
    size_t nfft = 1;
    while (nfft < n + (size_t)L) nfft <<= 1;
    Fft fft((int)nfft);
    std::vector<cf> xd(x, x + n);
    std::complex<double> mean(0, 0);
    for (const cf& v : xd) mean += std::complex<double>(v);
    const cf mu((float)(mean.real() / (double)n), (float)(mean.imag() / (double)n));
    for (cf& v : xd) v -= mu;
    std::vector<cf> A(nfft, cf(0, 0)), B(nfft), C(nfft);
    std::copy(xd.begin(), xd.end(), A.begin());
    fft.forward(A.data());
    std::vector<float> e[2];
    for (int v = 0; v < 2; v++) {   // fast1 (v = 0), fast2 (v = 1): energy of the matched filter at every lag
        const auto& t = sweepVariantTemplate(v == 0 ? kSwFast1 : kSwFast2);
        std::fill(B.begin(), B.end(), cf(0, 0));
        std::copy(t.begin(), t.end(), B.begin());
        fft.forward(B.data());
        for (size_t i = 0; i < nfft; i++) C[i] = A[i] * std::conj(B[i]);
        fft.inverse(C.data());
        e[v].resize(n);
        for (size_t i = 0; i < n; i++) e[v][i] = std::norm(C[i]);
    }
    Search S{xd.data(), n, {}, 0};
    const size_t nh = n - (size_t)4 * L;
    S.h.assign(nh, 0.f);
    double sum = 0;
    for (size_t i = 0; i < nh; i++) { S.h[i] = e[1][i] + e[0][i + (size_t)L]; sum += S.h[i]; }   // fast2, then fast1 one period later
    S.mean = sum / (double)nh;
    std::vector<size_t> idx(nh);
    for (size_t i = 0; i < nh; i++) idx[i] = i;
    const size_t top = std::min<size_t>(nh, 40000);
    std::partial_sort(idx.begin(), idx.begin() + (std::ptrdiff_t)top, idx.end(), [&](size_t a, size_t b) { return S.h[a] > S.h[b]; });
    std::vector<size_t> seeds;
    for (size_t k = 0; k < top && seeds.size() < 8; k++) {
        bool far = true;
        for (size_t s : seeds) if ((size_t)std::labs((long)s - (long)idx[k]) < 3000) far = false;
        if (far && S.h[idx[k]] > 8.0 * S.mean) seeds.push_back(idx[k]);
    }
    for (size_t s : seeds) {
        for (int mode = 1; mode <= 2; mode++) {
            // the seed is one cycle start: walk back to the earliest cycle of that phase so every cycle in the buffer is combined
            const size_t cy = (size_t)sweepPosCycle(mode) * L;
            std::string txt;
            if (attempt(S, s % cy, mode, txt)) {
                r.valid = true; r.mode = mode; r.text = txt; r.peakDb = (float)(10 * std::log10(S.h[s] / S.mean));
                return true;
            }
        }
    }
    return false;
}

}  // namespace kaal
}  // namespace dect2
