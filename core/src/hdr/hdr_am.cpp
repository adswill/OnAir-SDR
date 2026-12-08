// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio AM physical layer (NRSC-5 layer 1, AM: sections 11 to 14). The standard's up-converter keeps the spectrum the right way
// round, so subcarrier k is k spacings above the carrier. The analog carrier is on the real axis.
#include "dect2/hdr/hdr_phy.h"
#include "dect2/hdr/hdr_fec.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>
#include <deque>

namespace dect2 { namespace hdr {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kUp = 16;                     // kRateFm / kRateAm
constexpr int kReach = 174;                 // a pulse covers +-kReach samples of kRateAm around its centre
constexpr int kSpill = kReach - kSymAm / 2; // how far it reaches past its symbol period

// constellation levels of one axis, indexed by that axis's bits (tables 12-1, 12-4, 12-5)
const float kAxis64[8] = {-3.5f, 3.5f, -0.5f, 0.5f, -2.5f, 2.5f, -1.5f, 1.5f};
const float kAxis16[4] = {-1.5f, 1.5f, -0.5f, 0.5f};
const float kAxis4[2] = {-0.5f, 0.5f};

// pulse shape (13.2) at `over` points per sample of kRateAm, centre at index kReach * over
std::vector<float> amPulse(int over) {
    const double alpha = (double)kCpAm / kFftAm, flat = (1 - alpha) / 2 * kFftAm, foot = (1 + alpha) / 2 * kFftAm;
    const double sigma = kSymAm / 90.0, du = 1.0 / 16;
    std::vector<double> g;
    for (double u = -5 * sigma; u <= 5 * sigma; u += du) g.push_back(std::exp(-0.5 * u * u / (sigma * sigma)));
    double norm = 0;
    for (double v : g) norm += v;
    std::vector<float> w((size_t)(2 * kReach * over + 1));
    for (size_t i = 0; i < w.size(); i++) {
        const double x = (double)i / over - kReach;
        double sum = 0;
        for (size_t j = 0; j < g.size(); j++) {
            const double a = std::fabs(x - (-5 * sigma + (double)j * du));
            if (a <= flat) sum += g[j];
            else if (a < foot) sum += g[j] * 0.5 * (1 + std::cos(kPi * (a - flat) / (foot - flat)));
        }
        w[i] = (float)std::sqrt(sum / norm);
    }
    return w;
}

uint32_t parityOf(uint32_t v) {
    uint32_t p = 0;
    for (; v; v >>= 1) p ^= v & 1u;
    return p;
}

// the 32-bit system control word (11.2); bit 31 goes out in row 0. Power level, PIDS power and bandwidth flags are 0.
uint32_t amControlWord(int bc, int smi) {
    uint32_t w = (0x32u << 25) | (1u << 22) | (3u << 9);       // the sync bits
    const uint32_t count = (uint32_t)bc & 7u;
    w |= count << 12;
    w |= parityOf(count) << 11;
    w |= ((uint32_t)smi & 31u) << 1;
    w |= parityOf((uint32_t)smi & 31u);
    return w;
}

cf32 mirrored(cf32 v) { return -std::conj(v); }   // what the lower sideband carries

}

cf32 amQam64(int w) { return cf32(kAxis64[w & 7], kAxis64[(w >> 3) & 7]); }
cf32 amQam16(int w) { return cf32(kAxis16[w & 3], kAxis16[(w >> 2) & 3]); }
cf32 amQpsk(int w) { return cf32(kAxis4[w & 1], kAxis4[(w >> 1) & 1]); }

// ---- transmitter

// The pulses are built directly at kRateFm (an inverse transform kUp times as long), so there is no interpolation filter.
// The output runs kSpill samples of kRateAm behind the symbol grid.
AmTx::AmTx() : X_((size_t)kFftAm * kUp), shape_(amPulse(kUp)), over_((size_t)(2 * kSpill) * kUp) {}

void AmTx::block(const uint8_t* pl, const uint8_t* pu, const uint8_t* s, const uint8_t* t, const uint8_t* pids, int bc, const AmLevels& lv,
                 std::vector<cf32>& out, bool ma3) {
    const int n = kFftAm * kUp, period = kSymAm * kUp, reach = kReach * kUp;
    std::vector<cf32> y((size_t)(kBlk * period + 2 * kSpill * kUp), cf32(0, 0));
    std::copy(over_.begin(), over_.end(), y.begin());
    const uint32_t word = amControlWord(bc, ma3 ? 2 : 1);
    Fft fft(n);
    auto at = [&](int k) -> cf32& { return X_[(size_t)(k < 0 ? k + n : k)]; };
    for (int row = 0; row < kBlk; row++) {
        std::fill(X_.begin(), X_.end(), cf32(0, 0));
        const cf32 ref = cf32(0, (word >> (31 - row)) & 1u ? 0.5f : -0.5f) * lv.ref;
        at(1) = ref;
        at(-1) = mirrored(ref);
        const int e = row * kAmCols;
        const cf32 p0 = (amQam16(pids[2 * row])) * lv.pids, p1 = amQam16(pids[2 * row + 1]) * lv.pids;
        for (int c = 0; c < kAmCols; c++) {
            const cf32 low = amQam64(pl[e + c]) * lv.pri, high = amQam64(pu[e + c]) * lv.pri;
            if (!ma3) {
                at(57 + c) = high;
                at(-(57 + c)) = mirrored(low);
                const cf32 sec = amQam16(s[e + c]) * lv.sec, ter = amQpsk(t[e + c]) * lv.ter;
                at(2 + c) = ter;
                at(-(2 + c)) = mirrored(ter);
                at(28 + c) = sec;
                at(-(28 + c)) = mirrored(sec);
            } else {
                at(2 + c) = high;
                at(-(2 + c)) = mirrored(low);
                at(28 + c) = amQam64(s[e + c]) * lv.sec;
                at(-(28 + c)) = mirrored(amQam64(t[e + c]) * lv.ter);
            }
        }
        if (!ma3) {
            at(27) = p0;
            at(-27) = mirrored(p0);
            at(53) = p1;
            at(-53) = mirrored(p1);
        } else {
            at(-27) = mirrored(p0);
            at(27) = p1;
        }
        fft.inverse(X_.data());
        const int centre = (kSpill + kSymAm / 2 + row * kSymAm) * kUp;
        for (int m = -reach; m <= reach; m++) y[(size_t)(centre + m)] += X_[(size_t)((m + n) % n)] * shape_[(size_t)(m + reach)];
    }
    out.insert(out.end(), y.begin(), y.begin() + (std::ptrdiff_t)kBlk * period);
    std::copy(y.begin() + (std::ptrdiff_t)kBlk * period, y.end(), over_.begin());
}

}}
