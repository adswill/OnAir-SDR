// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio FM physical layer (NRSC-5 layer 1, FM: sections 11 to 14). Everything here works on the standard's baseband y(t); the
// samples on the air are its conjugate, because the standard's up-converter inverts the spectrum (14.2.2).
#include "dect2/hdr/hdr_phy.h"
#include "dect2/hdr/hdr_fec.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>

namespace dect2 { namespace hdr {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kEdge = 546;            // outermost subcarrier
constexpr int kSpacing = 19;          // reference subcarrier spacing: a reference and the 18 data subcarriers of a partition
constexpr int kPartData = 18;
constexpr int kMainParts = 10;        // primary main partitions per sideband
constexpr int kMaxParts = kMainParts + 2;

int binOf(int k) { return k < 0 ? k + kFftFm : k; }

// extended partitions per sideband in each primary service mode handled here
int extendedParts(int psmi) { return psmi == 2 ? 1 : psmi == 3 || psmi == 11 ? 2 : 0; }

// Subcarriers are counted from the outer edge inwards, the same way in both sidebands (side 0 = negative numbers, 1 = positive).
// Reference d is at +-(546 - 19 d); partition p lies between references p and p + 1.
int refCarrier(int side, int d) { return side ? kEdge - kSpacing * d : -kEdge + kSpacing * d; }
int partStart(int side, int p) { return side ? kEdge - kSpacing * (p + 1) + 1 : -kEdge + kSpacing * p + 1; }

// Which bits a partition carries: its first column in a row of the main matrix, or of the extended one
struct PartBits { bool extended; int column, rowLen; };
PartBits partBits(int side, int p, int ext) {
    if (p < kMainParts) {
        const int matrixPart = side ? 2 * kMainParts - 1 - p : p;
        return {false, matrixPart * 2 * kPartData, 2 * kMainParts * 2 * kPartData};
    }
    const int e = p - kMainParts;
    const int matrixPart = side ? 2 * ext - 1 - e : e;
    return {true, matrixPart * 2 * kPartData, 2 * ext * 2 * kPartData};
}

// The 32-bit system control word of a primary reference subcarrier (11.2). Bit 31 goes out first, in row 0.
uint32_t evenParity(uint32_t v) {
    uint32_t p = 0;
    for (; v; v >>= 1) p ^= v & 1u;
    return p;
}
// reference subcarrier identification (table 11-3), by distance from the edge
uint32_t refId(int d) {
    static const uint32_t id[4] = {2, 1, 0, 3};
    return id[d & 3];
}
uint32_t controlWord(int d, int bc, int psmi) {
    const uint32_t rsid = refId(d), count = (uint32_t)bc & 15u, mode = (uint32_t)psmi & 63u;
    uint32_t w = 0x32u << 25;                        // sync bits 31..25
    w |= 1u << 22;                                   // sync
    w |= rsid << 20;
    w |= evenParity(rsid) << 18;                     // the secondary channel indicator (bit 19) is 0 here
    w |= count << 12;
    w |= evenParity(count) << 11;
    w |= 3u << 9;                                    // sync
    w |= 1u << 8;                                    // always 1
    w |= mode << 1;
    w |= evenParity(mode) ^ 1u;                      // parity over bit 8 and the mode
    return w;
}

// pulse shape (13.2): a quarter sine up over the first kCpFm samples and down over the last
std::vector<float> pulseShape() {
    std::vector<float> h((size_t)kSymFm, 1.f);
    for (int m = 0; m < kCpFm; m++) {
        h[(size_t)m] = (float)std::sin(0.5 * kPi * m / kCpFm);
        h[(size_t)(kFftFm + m)] = (float)std::cos(0.5 * kPi * m / kCpFm);
    }
    return h;
}

}

FmTx::FmTx() : X_((size_t)kFftFm), shape_(pulseShape()) {}

void FmTx::block(const uint8_t* pm, const uint8_t* px, int bc, int psmi, float amp, std::vector<cf32>& out) {
    const int ext = px ? extendedParts(psmi) : 0;
    const int parts = kMainParts + ext;
    Fft fft(kFftFm);
    // every control word holds an even number of ones, so the differential encoders (11.3) start each block from 0
    uint32_t word[kMaxParts + 1], state[kMaxParts + 1] = {};
    for (int d = 0; d <= parts; d++) word[d] = controlWord(d, bc, psmi);
    out.reserve(out.size() + (size_t)kBlk * kSymFm);
    for (int row = 0; row < kBlk; row++) {
        std::fill(X_.begin(), X_.end(), cf32(0, 0));
        for (int d = 0; d <= parts; d++) {
            state[d] ^= (word[d] >> (31 - row)) & 1u;
            const float v = state[d] ? amp : -amp;
            X_[(size_t)binOf(refCarrier(0, d))] = cf32(v, v);
            X_[(size_t)binOf(refCarrier(1, d))] = cf32(v, v);
        }
        for (int side = 0; side < 2; side++)
            for (int p = 0; p < parts; p++) {
                const PartBits b = partBits(side, p, ext);
                const uint8_t* bits = (b.extended ? px : pm) + (size_t)row * (size_t)b.rowLen + b.column;
                const int k0 = partStart(side, p);
                for (int c = 0; c < kPartData; c++)
                    X_[(size_t)binOf(k0 + c)] = cf32(bits[2 * c] ? amp : -amp, bits[2 * c + 1] ? amp : -amp);
            }
        fft.inverse(X_.data());
        for (int m = 0; m < kSymFm; m++) out.push_back(std::conj(X_[(size_t)(m % kFftFm)]) * shape_[(size_t)m]);
    }
}

}}
