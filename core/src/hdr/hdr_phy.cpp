// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio FM physical layer (NRSC-5 layer 1, FM: sections 11 to 14). Everything here works on the standard's baseband y(t); the
// samples on the air are its conjugate, because the standard's up-converter inverts the spectrum (14.2.2).
#include "dect2/hdr/hdr_phy.h"
#include "dect2/common/mathconst.h"
#include "dect2/hdr/hdr_fec.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/fir_dot.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>

namespace dect2 { namespace hdr {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kEdge = 546;            // outermost subcarrier
constexpr int kSpacing = 19;          // reference subcarrier spacing: a reference and the 18 data subcarriers of a partition
constexpr int kPartData = 18;
constexpr int kMainParts = 10;        // primary main partitions per sideband
constexpr int kMaxParts = kMainParts + 4;

int binOf(int k) { return k < 0 ? k + kFftFm : k; }

// The defined mode a service mode indicator is received as: itself, or for a reserved one its backward compatible default (table 6-4)
int compatibleMode(int psmi) {
    static const uint8_t mode[64] = {
        0, 1,  2, 3,  1, 5, 6, 5,   // 0 to 7
        6, 1,  2, 11, 1, 5, 6, 5,   // 8 to 15
        6, 1,  2, 3,  1, 5, 6, 5,   // 16 to 23
        6, 1,  2, 11, 1, 5, 6, 5,   // 24 to 31
        6, 1,  2, 3,  1, 5, 6, 5,   // 32 to 39
        6, 1,  2, 11, 1, 5, 6, 5,   // 40 to 47
        6, 1,  2, 3,  1, 5, 6, 5,   // 48 to 55
        6, 1,  2, 11, 1, 5, 6, 5,   // 56 to 63
    };
    return psmi >= 0 && psmi < 64 ? mode[psmi] : 0;
}
// extended partitions per sideband that are read (those of MP5 and MP6 are not)
int extendedParts(int psmi) {
    const int m = compatibleMode(psmi);
    return m == 2 ? 1 : m == 3 ? 2 : m == 11 ? 4 : 0;
}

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
    // a row of the extended bits is PX1 and then, in MP11, PX2 (table 12-6)
    const int n = std::min(ext, 2);
    int e = p - kMainParts, first = 0;
    if (e >= 2) { e -= 2; first = 4; }
    const int matrixPart = first + (side ? 2 * n - 1 - e : e);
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

// ---- receiver

namespace {

constexpr int kHalf = kEdge + 40;              // subcarriers kept: the occupied ones and the carrier search margin
constexpr int kCarriers = 2 * kHalf + 1;
constexpr int kMaxShift = kHalf - kEdge;       // carrier search, in subcarrier spacings (about +-14.5 kHz)
constexpr int kAcqSyms = 32;                   // symbols averaged to find the symbol timing
constexpr int kSyncSyms = 2 * kBlk;            // symbols searched for the block sync
constexpr int kTaps = 97, kTapDelay = kTaps / 2;
constexpr int kFiltSize = 4096;                // FFT of the timing search's sideband filters
constexpr int kP1Blocks = 16;                  // blocks of a P1 frame
constexpr int kP1Enough = 8;                   // with this many of them the code can fill in the rest
constexpr float kSteady = 0.25f;               // how well the phase slopes of half a block must agree to correct the timing by them

// control word bits known before decoding: the sync bits, the always-1 bit, and the reference identification
constexpr uint32_t kKnownBits = (0x3Fu << 25) | (7u << 20) | (1u << 17) | (7u << 8);
// those that differ from one reference subcarrier to the next
constexpr uint32_t kOwnBits = (3u << 20) | (1u << 18);

// The most channel bit errors a P1 frame with this many of its blocks can show and still be decoded. The fewer there are, the better any
// guess fits them: noise alone shows 0.07 with 8 blocks and 0.2 with 15.
double partialBerLimit(int blocks) { return std::min(0.13, 0.045 + 0.018 * (blocks - kP1Enough)); }

uint32_t rowBit(uint32_t word, int row) { return (word >> (31 - row)) & 1u; }

// band pass for the sideband above the carrier (about 115 to 215 kHz); its conjugate passes the one below. Keeps the analog host out of the
// timing search
std::vector<cf32> sidebandFilter() {
    std::vector<cf32> t((size_t)kTaps);
    for (int i = 0; i < kTaps; i++) {
        const double n = i - kTapDelay;
        const double fc = 50000.0 / kRateFm;
        const double lp = n == 0 ? 2 * fc : std::sin(2 * kPi * fc * n) / (kPi * n);
        const double win = 0.42 - 0.5 * std::cos(2 * kPi * i / (kTaps - 1)) + 0.08 * std::cos(4 * kPi * i / (kTaps - 1));
        const double a = 2 * kPi * 164000.0 / kRateFm * n;
        t[(size_t)i] = cf32((float)(lp * win * std::cos(a)), (float)(lp * win * std::sin(a)));
    }
    return t;
}

}

struct FmRx::Impl {
    L1Sink* sink;
    L1Stats st;
    std::vector<float> shape = pulseShape();
    Fft filtFft{kFiltSize};
    std::vector<cf32> pass[2], filt = std::vector<cf32>((size_t)kFiltSize), filtOut = filt;   // the two sideband filters, as spectra
    std::vector<float> gain;                   // the weights of the repeated part, each value twice (fir_dot.h)
    Fft fft{kFftFm};
    std::vector<cf32> work = std::vector<cf32>((size_t)kFftFm);

    std::vector<cf32> buf;                     // conjugated input
    int64_t base = 0;                          // sample number of buf[0]
    double pos = 0, step = kSymFm;             // where the next symbol starts, and samples per symbol of the sender's clock
    double w = 0;                              // carrier offset, radians per sample
    std::vector<cf32> grid;                    // symbols x kCarriers

    bool wordKnown = false;
    uint32_t lastWord = 0;                     // the control word of the last readable block
    bool fresh = true;                         // the next block is the first after acquisition
    int badBlocks = 0;
    int bc = -1, bcOdd = 0, mode = -1, modeNext = -1;
    std::vector<float> pm = std::vector<float>((size_t)kPmBlock), px, pxPair[2], p1 = std::vector<float>((size_t)16 * kPmBlock);
    // The P1 frame being collected outlives a lost sync: what comes after a dropout still belongs to it when the block timing fits
    bool p1Known = false;
    double p1Start = 0;                        // sample number where it begins (below 0 when that was before the reception)
    uint32_t p1Taken = 0, p1Good = 0;          // its blocks received so far, and those whose control word was readable
    bool announce = false;                     // block sync was found again, and it is not known yet whether the frames go on
    int pxHave = 0;
    PxDeinterleaver deint[2];             // PX1 (P3) and PX2 (P4)
    Viterbi vit;

    explicit Impl(L1Sink* s) : sink(s) {
        const std::vector<cf32> taps = sidebandFilter();
        for (int side = 0; side < 2; side++) {      // a correlation with the taps: they go in backwards, around the end
            pass[side].assign((size_t)kFiltSize, cf32(0, 0));
            for (int j = 0; j < kTaps; j++) pass[side][(size_t)((kFiltSize - j) % kFiltSize)] = (side ? std::conj(taps[(size_t)j]) : taps[(size_t)j]) * (1.f / kFiltSize);
            filtFft.forward(pass[side].data());
        }
        std::vector<float> g;
        for (int m = 0; m < kCpFm; m++) g.push_back(shape[(size_t)m] * shape[(size_t)(kFftFm + m)]);
        gain = firDoubleTaps(g.data(), kCpFm);
    }

    void reset() {
        st = L1Stats();
        buf.clear();
        base = 0;
        p1Known = false;
        p1Taken = p1Good = 0;
        announce = false;
        wordKnown = false;
        restart(0);
    }

    // back to the search, from sample number `from`
    void restart(int64_t from) {
        st.state = 0;
        st.bc = -1;
        st.mode = -1;
        st.merLower = st.merUpper = 0;
        st.constel.clear();
        pos = (double)std::max(from, base);
        step = kSymFm;
        w = 0;
        fresh = true;
        badBlocks = 0;
        bc = -1; bcOdd = 0; mode = -1; modeNext = -1;
        pxHave = 0;
        for (PxDeinterleaver& d : deint) d.reset(0);
    }

    int64_t end() const { return base + (int64_t)buf.size(); }

    cf32& at(int sym, int k) { return grid[(size_t)sym * kCarriers + (size_t)(k + kHalf)]; }

    // The matched filter of one symbol that starts at `start` (fractional): shape, fold the tail onto the head, transform, and take
    // out the phase slope left by starting on a whole sample
    void demod(int sym, double start, double origin) {
        const int64_t i0 = (int64_t)std::llround(start);
        const cf32* x = buf.data() + (i0 - base);
        const double ph = -w * ((double)i0 - origin);
        cf32 rot((float)std::cos(ph), (float)std::sin(ph));
        const cf32 inc((float)std::cos(w), -(float)std::sin(w));
        for (int m = 0; m < kSymFm; m++) {
            const cf32 v = x[m] * rot * shape[(size_t)m];
            rot *= inc;
            if (m < kFftFm) work[(size_t)m] = v; else work[(size_t)(m - kFftFm)] += v;
        }
        fft.forward(work.data());
        const double slope = -2 * kPi * ((double)i0 - start) / kFftFm;
        const cf32 sInc((float)std::cos(slope), (float)std::sin(slope));
        cf32 s((float)std::cos(-slope * kHalf), (float)std::sin(-slope * kHalf));
        for (int k = -kHalf; k <= kHalf; k++) {
            at(sym, k) = work[(size_t)binOf(k)] * s;
            s *= sInc;
        }
    }

    // Symbol timing and the fraction of the carrier offset, from the samples every symbol repeats kFftFm later
    bool findSymbols() {
        const int len = (kAcqSyms + 1) * kSymFm;
        const int64_t from = (int64_t)pos;
        if (end() - from < len + kTaps) return false;
        const cf32* x = buf.data() + (from - base);
        // each sideband on its own, then both together: one of them may be under a neighbouring station
        std::vector<cf32> r[2] = {std::vector<cf32>((size_t)len), std::vector<cf32>((size_t)len)};
        // this search is all the receiver does where there is no station: the filters run over FFT blocks
        constexpr int kStep = kFiltSize - kTaps + 1;
        for (int i0 = 0; i0 < len; i0 += kStep) {
            const int have = std::min(kFiltSize, len + kTaps - 1 - i0);
            std::copy(x + i0, x + i0 + have, filt.begin());
            std::fill(filt.begin() + have, filt.end(), cf32(0, 0));
            filtFft.forward(filt.data());
            for (int side = 0; side < 2; side++) {
                for (int k = 0; k < kFiltSize; k++) {
                    const cf32 a = filt[(size_t)k], h = pass[side][(size_t)k];
                    filtOut[(size_t)k] = cf32(a.real() * h.real() - a.imag() * h.imag(), a.real() * h.imag() + a.imag() * h.real());
                }
                filtFft.inverse(filtOut.data());
                std::copy_n(filtOut.begin(), std::min(kStep, len - i0), r[side].begin() + i0);
            }
        }
        float best = 0;
        int bestT = 0;
        cf32 bestC(0, 0);
        std::vector<cf32> prod[2];
        std::vector<cf32> power((size_t)(kSymFm + kCpFm), cf32(0, 0));    // real: one sideband, imaginary: the other
        for (int side = 0; side < 2; side++) {
            prod[side].assign((size_t)(kSymFm + kCpFm), cf32(0, 0));
            for (int s = 0; s < kAcqSyms; s++)
                for (int u = 0; u < kSymFm + kCpFm && s * kSymFm + u + kFftFm < len; u++) {
                    const cf32 a = r[side][(size_t)(s * kSymFm + u)], b = r[side][(size_t)(s * kSymFm + u + kFftFm)];
                    prod[side][(size_t)u] += a * std::conj(b);
                    const float e = 0.5f * (std::norm(a) + std::norm(b));
                    power[(size_t)u] += side ? cf32(0.f, e) : cf32(e, 0.f);
                }
        }
        std::vector<cf32> corr[2] = {std::vector<cf32>((size_t)kSymFm), std::vector<cf32>((size_t)kSymFm)}, energy((size_t)kSymFm);
        for (int t = 0; t < kSymFm; t++) {
            for (int side = 0; side < 2; side++) corr[side][(size_t)t] = firDot(gain.data(), prod[side].data() + t, kCpFm);
            energy[(size_t)t] = firDot(gain.data(), power.data() + t, kCpFm);
        }
        for (int use = 1; use <= 3; use++)            // bit 0: one sideband, bit 1: the other
            for (int t = 0; t < kSymFm; t++) {
                cf32 c(0, 0);
                float e = 0;
                if (use & 1) { c += corr[0][(size_t)t]; e += energy[(size_t)t].real(); }
                if (use & 2) { c += corr[1][(size_t)t]; e += energy[(size_t)t].imag(); }
                const float rho = e > 0 ? math::mag(c) / e : 0.f;
                if (rho > best) { best = rho; bestT = t; bestC = c; }
            }
        if (best < 0.15f) {
            pos += kAcqSyms * kSymFm;
            return true;
        }
        w = -(double)std::arg(bestC) / kFftFm;
        pos = (double)(from + (bestT + kTapDelay) % kSymFm);
        st.state = 1;
        return true;
    }

    // Looks for the control words: the symbol that starts a block and the whole subcarrier part of the carrier offset
    bool findBlocks() {
        if ((double)end() < pos + kSyncSyms * step + 2) return false;
        grid.resize((size_t)kSyncSyms * kCarriers);
        for (int n = 0; n < kSyncSyms; n++) demod(n, pos + n * step, pos);
        uint32_t known[kMainParts + 1];
        for (int d = 0; d <= kMainParts; d++) known[d] = controlWord(d, 0, 0);
        float best = 0, bestOne = 0;
        int bestShift = 0, bestRow = 0;
        std::vector<cf32> diff((size_t)kSyncSyms * 2 * (kMainParts + 1));
        for (int s = -kMaxShift; s <= kMaxShift; s++) {
            const double a = -2 * kPi * s * kCpFm / kFftFm;
            const cf32 turn((float)std::cos(a), (float)std::sin(a));
            for (int n = 1; n < kSyncSyms; n++)
                for (int side = 0; side < 2; side++)
                    for (int d = 0; d <= kMainParts; d++) {
                        const int k = refCarrier(side, d) + s;
                        diff[(size_t)((n * 2 + side) * (kMainParts + 1) + d)] = at(n, k) * std::conj(at(n - 1, k)) * turn;
                    }
            for (int o = 0; o < kBlk; o++) {
                float num[2] = {0, 0}, den[2] = {0, 0};
                for (int row = 1; row < kBlk; row++) {
                    if (!rowBit(kKnownBits, row)) continue;
                    for (int side = 0; side < 2; side++)
                        for (int d = 0; d <= kMainParts; d++) {
                            const cf32 v = diff[(size_t)(((o + row) * 2 + side) * (kMainParts + 1) + d)];
                            num[side] += rowBit(known[d], row) ? -v.real() : v.real();
                            den[side] += math::mag(v);
                        }
                }
                const float lo = den[0] > 0 ? num[0] / den[0] : 0.f, hi = den[1] > 0 ? num[1] / den[1] : 0.f;
                // either sideband alone is enough: the other may be under a neighbouring station
                const float one = std::max(lo, hi), score = one + 0.5f * (lo + hi);
                if (score > best) { best = score; bestOne = one; bestShift = s; bestRow = o; }
            }
        }
        if (bestOne < 0.6f) {
            restart((int64_t)(pos + kBlk * step));
            return true;
        }
        w += 2 * kPi * bestShift / kFftFm;
        pos += bestRow * step;
        st.state = 2;
        st.syncs++;
        announce = true;
        return true;
    }

    // one block while in sync
    bool trackBlock() {
        // with room for the first block to be taken again a little later
        if ((double)end() < pos + kBlk * step + 4 * kCpFm) return false;
        grid.resize((size_t)kBlk * kCarriers);
        for (int pass = 0;; pass++) {
            for (int n = 0; n < kBlk; n++) demod(n, pos + n * step, pos);
            if (!block(fresh && pass < 3)) break;
        }
        return true;
    }

    // Demodulates the block in the grid. Returns true if it should be taken again with the corrected timing (only when allowed).
    bool block(bool mayRepeat) {
        // the control word, each sideband weighed by how well its known bits agree
        float soft[kBlk] = {}, q[2] = {0, 0};
        for (int side = 0; side < 2; side++) {
            float sum[kBlk] = {}, num = 0, den = 0, mag = 0;
            for (int d = 0; d <= kMainParts; d++) {
                const uint32_t known = controlWord(d, 0, 0);
                const int k = refCarrier(side, d);
                for (int row = 1; row < kBlk; row++) {
                    const cf32 v = at(row, k) * std::conj(at(row - 1, k));
                    mag += math::mag(v);
                    if (!rowBit(kOwnBits, row)) sum[row] += v.real();
                    if (rowBit(kKnownBits, row)) { num += rowBit(known, row) ? -v.real() : v.real(); den += math::mag(v); }
                }
            }
            q[side] = den > 0 ? num / den : 0.f;
            const float g = std::max(q[side], 0.05f);
            for (int row = 1; row < kBlk; row++) soft[row] += mag > 0 ? sum[row] * g * g / mag : 0.f;
        }
        uint32_t word = 0;
        uint32_t lostBits = 0;
        float meanSoft = 0;
        for (int row = 1; row < kBlk; row++) meanSoft += std::fabs(soft[row]) / (kBlk - 1);
        for (int row = 1; row < kBlk; row++) {
            // a bit lost in a dropout is taken from the block before: a wrong one would turn round every symbol after it
            const bool lost = std::fabs(soft[row]) < 0.3f * meanSoft;
            if (lost) lostBits |= 1u << (31 - row);
            if (lost && wordKnown ? rowBit(lastWord, row) != 0 : soft[row] < 0) word |= 1u << (31 - row);
        }
        const float quality = std::max(q[0], q[1]);
        const bool good = quality > 0.35f;
        const bool bcOk = good && !(lostBits & (0x3Fu << 11)) && !evenParity((word >> 11) & 0x3Fu);
        const bool modeOk = good && !evenParity(word & 0x1FFu);
        const int rxBc = (int)((word >> 12) & 15u), rxMode = (int)((word >> 1) & 63u);

        // block count and service mode run on through a damaged word; a change has to be seen twice
        int nowBc = bc < 0 ? -1 : (bc + 1) & 15;
        int odd = 0;
        if (bcOk) {
            if (nowBc < 0) nowBc = rxBc;
            else if (rxBc != nowBc) {
                odd = ((rxBc - nowBc) & 15) + 1;
                if (odd == bcOdd) { nowBc = rxBc; odd = 0; }
            }
        }
        int nowMode = mode;
        if (modeOk) {
            if (mode < 0 || rxMode == modeNext) nowMode = rxMode;
        }
        const int ext = extendedParts(nowMode);
        const int parts = kMainParts + ext;

        // the sent reference values, rebuilt from what is known, give the channel at every reference of every symbol
        std::vector<cf32> h((size_t)kBlk * 2 * (kMaxParts + 1));
        auto H = [&](std::vector<cf32>& v, int n, int side, int d) -> cf32& { return v[(size_t)((n * 2 + side) * (kMaxParts + 1) + d)]; };
        const uint32_t fixed = controlWord(0, 0, 0);
        for (int d = 0; d <= parts; d++) {
            const uint32_t syncBits = kKnownBits & ~kOwnBits;
            uint32_t wd = (word & ~(syncBits | kOwnBits)) | (fixed & syncBits);
            wd |= refId(d) << 20;
            wd |= (evenParity(refId(d)) ^ ((word >> 19) & 1u)) << 18;
            if (nowBc >= 0) wd = (wd & ~(0x1Fu << 11)) | ((uint32_t)nowBc << 12) | (evenParity((uint32_t)nowBc ^ ((word >> 16) & 1u)) << 11);
            if (nowMode >= 0) wd = (wd & ~0x7Fu) | ((uint32_t)nowMode << 1) | (evenParity((uint32_t)nowMode) ^ 1u ^ ((word >> 7) & 1u));
            uint32_t state = 0;
            for (int n = 0; n < kBlk; n++) {
                state ^= rowBit(wd, n);
                const cf32 ref = state ? cf32(0.5f, -0.5f) : cf32(-0.5f, 0.5f);
                for (int side = 0; side < 2; side++) H(h, n, side, d) = at(n, refCarrier(side, d)) * ref;
            }
        }

        // timing error from the phase slope across the references (each half of the block, so that the clock shows), and the
        // carrier error from their rotation between symbols (averaged over the sidebands, where a timing drift cancels)
        cf32 slope[2] = {};
        float slopeAbs[2] = {0, 0};
        double turn = 0;
        int sides = 0;
        for (int side = 0; side < 2; side++) {
            if (q[side] < 0.35f) continue;
            cf32 spin(0, 0);
            for (int n = 0; n < kBlk; n++)
                for (int d = 0; d <= parts; d++) {
                    if (d < parts) {
                        const cf32 v = H(h, n, side, d + 1) * std::conj(H(h, n, side, d));
                        slope[n >= kBlk / 2] += side ? std::conj(v) : v;
                        slopeAbs[n >= kBlk / 2] += math::mag(v);
                    }
                    if (n) spin += H(h, n, side, d) * std::conj(H(h, n - 1, side, d));
                }
            turn += std::arg(spin);
            sides++;
        }
        // a block that lost its signal on the way says nothing about the clock: the loops hold
        for (int i = 0; i < 2; i++)
            if (math::mag(slope[i]) <= kSteady * slopeAbs[i]) sides = 0;
        const double perRad = kFftFm / (2 * kPi * kSpacing);
        const double e1 = std::arg(slope[0]) * perRad, e2 = std::arg(slope[1]) * perRad;
        const double late = 0.5 * (e1 + e2), drift = (e2 - e1) / (kBlk / 2);
        if (sides) turn /= sides;
        if (mayRepeat && sides && (std::fabs(late) > 1.0 || std::fabs(drift) > 0.06)) {
            const double atStart = late - drift * 0.5 * (kBlk - 1);
            if ((double)base <= pos - atStart) {
                pos -= atStart;
                step = std::min(kSymFm * 1.0003, std::max(kSymFm * 0.9997, step - drift));
                w += turn / step;
                return true;
            }
        }
        fresh = false;
        bc = nowBc;
        bcOdd = odd;
        if (nowMode != mode) {
            pxHave = 0;
            for (PxDeinterleaver& d : deint) d.reset(0);
        }
        mode = nowMode;
        if (modeOk) modeNext = rxMode;
        if (bcOk && modeOk) { lastWord = word; wordKnown = true; }
        st.bc = bc;
        st.mode = mode;

        demap(h, parts, ext);
        if (bc >= 0) deliver(ext, good);
        if (bc < 0 || mode < 0) pxHave = 0;

        // loops
        const double atEnd = late + drift * 0.5 * kBlk;
        if (sides) {
            step = std::min(kSymFm * 1.0003, std::max(kSymFm * 0.9997, step - 0.3 * drift - 0.05 * late / kBlk));
            w += 0.6 * turn / step;
        }
        pos += kBlk * step - (sides ? 0.6 * atEnd : 0.0);
        st.cfoHz = -w * kRateFm / (2 * kPi);          // the input is conjugated here
        badBlocks = good ? 0 : badBlocks + 1;
        if (badBlocks >= 3) restart((int64_t)pos);
        return false;
    }

    // soft bits of every data subcarrier, scaled by the noise found in its partition
    // How much each symbol of the block counts: the mean noise over its own
    void symbolTrust(const std::vector<cf32>& hs, int side, int parts, std::array<float, kBlk>& trust) {
        std::array<float, kBlk> noise{};
        float mean = 0;
        for (int n = 0; n < kBlk; n++) {
            const cf32* ref = &hs[(size_t)((n * 2 + side) * (kMaxParts + 1))];
            for (int p = 0; p < parts; p++) {
                const cf32 lo = ref[side ? p + 1 : p], hi = ref[side ? p : p + 1];
                for (int c = 0; c < kPartData; c++) {
                    const cf32 g = lo + (hi - lo) * ((float)(c + 1) / kSpacing);
                    const cf32 v = at(n, partStart(side, p) + c), z = v * std::conj(g);
                    noise[(size_t)n] += std::norm(v - g * cf32(z.real() < 0 ? -1.f : 1.f, z.imag() < 0 ? -1.f : 1.f));
                }
            }
            mean += noise[(size_t)n] / kBlk;
        }
        for (int n = 0; n < kBlk; n++) trust[(size_t)n] = noise[(size_t)n] > 0 ? std::min(2.f, mean / noise[(size_t)n]) : 0.f;
    }

    void demap(std::vector<cf32>& h, int parts, int ext) {
        std::vector<cf32> hs(h.size());
        for (int n = 0; n < kBlk; n++)
            for (int side = 0; side < 2; side++)
                for (int d = 0; d <= parts; d++) {
                    cf32 s(0, 0);
                    const int a = std::max(0, n - 3), b = std::min(kBlk - 1, n + 3);
                    for (int m = a; m <= b; m++) s += h[(size_t)((m * 2 + side) * (kMaxParts + 1) + d)];
                    hs[(size_t)((n * 2 + side) * (kMaxParts + 1) + d)] = s * (1.f / (float)(b - a + 1));
                }
        px.assign((size_t)ext * 2 * 2 * kPartData * kBlk, 0.f);
        st.constel.clear();
        float sig[2] = {0, 0}, noise[2] = {0, 0};
        std::vector<cf32> y((size_t)kBlk * kPartData);
        for (int side = 0; side < 2; side++) {
            // what a click or a fade left in single symbols: their noise against the block's, over the whole sideband
            std::array<float, kBlk> trust;
            symbolTrust(hs, side, parts, trust);
            for (int p = 0; p < parts; p++) {
                const int k0 = partStart(side, p);
                float n0 = 0, s0 = 0;
                for (int n = 0; n < kBlk; n++) {
                    const cf32* ref = &hs[(size_t)((n * 2 + side) * (kMaxParts + 1))];
                    // the reference just below the partition and the one just above it, in subcarrier number
                    const cf32 lo = ref[side ? p + 1 : p], hi = ref[side ? p : p + 1];
                    for (int c = 0; c < kPartData; c++) {
                        const cf32 g = lo + (hi - lo) * ((float)(c + 1) / kSpacing);
                        const cf32 v = at(n, k0 + c);
                        const cf32 z = v * std::conj(g);
                        const cf32 dec(z.real() < 0 ? -1.f : 1.f, z.imag() < 0 ? -1.f : 1.f);
                        n0 += std::norm(v - g * dec);
                        s0 += 2 * std::norm(g);
                        y[(size_t)(n * kPartData + c)] = z;
                        const int i = n * kPartData + c;
                        if (p == 4 && i % 3 == 0 && std::norm(g) > 0) st.constel.push_back(z * (0.7071f / std::norm(g)));
                    }
                }
                sig[side] += s0;
                noise[side] += n0;
                const float scale = 1.f / std::max(n0 / (float)(kBlk * kPartData), 1e-4f * s0 / (float)(kBlk * kPartData) + 1e-20f);
                const PartBits b = partBits(side, p, ext);
                float* out = (b.extended ? px.data() : pm.data()) + b.column;
                for (int n = 0; n < kBlk; n++)
                    for (int c = 0; c < kPartData; c++) {
                        const cf32 z = y[(size_t)(n * kPartData + c)] * (scale * trust[(size_t)n]);
                        out[(size_t)n * (size_t)b.rowLen + (size_t)(2 * c)] = z.real();
                        out[(size_t)n * (size_t)b.rowLen + (size_t)(2 * c + 1)] = z.imag();
                    }
            }
        }
        // positive subcarrier numbers are below the carrier on the air
        st.merLower = noise[1] > 0 ? 10 * std::log10(sig[1] / noise[1] + 1e-9f) : 0.f;
        st.merUpper = noise[0] > 0 ? 10 * std::log10(sig[0] / noise[0] + 1e-9f) : 0.f;
    }

    // channel decoding of one transfer frame: soft holds 3 len values
    std::vector<uint8_t> decode(const std::vector<float>& soft, int len) {
        std::vector<uint8_t> bits((size_t)len);
        vit.decode(kCodeFm, soft.data(), (size_t)len, bits.data());
        return bits;
    }

    // Decodes the collected P1 frame. An incomplete one is passed on only when it surely decoded, so that it cannot count as a bad frame.
    bool finishP1() {
        const int blocks = std::popcount(p1Good);
        const bool whole = p1Taken == (1u << kP1Blocks) - 1;
        if (!whole) {
            if (blocks < kP1Enough) return false;
            for (int b = 0; b < kP1Blocks; b++)
                if (!((p1Good >> b) & 1u)) std::fill_n(p1.begin() + (std::ptrdiff_t)b * kPmBlock, kPmBlock, 0.f);
        }
        const std::vector<int>& where = fmP1Pos();
        std::vector<float> soft((size_t)kP1LenFm * 3, 0.f);
        size_t k = 0;
        for (size_t i = 0; i < soft.size(); i++)
            if (kPunct25[i % 6]) soft[i] = p1[(size_t)where[k++]];
        std::vector<uint8_t> bits = decode(soft, kP1LenFm);
        int counted = 0;
        const int errors = reencodeErrors(kCodeFm, soft.data(), bits.data(), bits.size(), &counted);
        const double ber = counted ? (double)errors / counted : 0.0;
        if (!whole && ber > partialBerLimit(blocks)) return false;
        st.ber = ber;
        scramble(bits.data(), bits.size());
        st.p1Frames++;
        if (sink && !sink->transfer(bits.data(), kP1LenFm, 0)) st.p1Bad++;
        return true;
    }

    // Puts the current block into its P1 frame: the one being collected, or the next one, or, when the timing does not fit, a new one
    void placeP1(bool good) {
        const double start = pos - bc * kBlk * step, length = kP1Blocks * kBlk * step, near = 0.5 * kSymFm;
        bool goesOn = p1Known && std::fabs(start - p1Start) < near;
        if (!goesOn) {
            goesOn = p1Known && std::fabs(start - p1Start - length) < near && finishP1();
            p1Taken = 0;
        }
        if (announce && !goesOn && sink) sink->blockSync();
        announce = false;
        p1Known = true;
        p1Start = start;
        if (!p1Taken) {
            p1Good = 0;
            std::fill(p1.begin(), p1.end(), 0.f);
        }
        std::copy(pm.begin(), pm.end(), p1.begin() + (std::ptrdiff_t)bc * kPmBlock);
        p1Taken |= 1u << bc;
        if (good) p1Good |= 1u << bc;
        if (bc < kP1Blocks - 1) return;
        finishP1();
        p1Taken = p1Good = 0;   // when the whole next frame is lost, this one must not be decoded again in its place
        p1Start = start + length;
    }

    void deliver(int ext, bool good) {
        // PIDS: one frame in every block
        {
            const std::vector<int>& where = fmPidsPos();
            std::vector<float> soft((size_t)kPidsLen * 3, 0.f);
            size_t k = 0;
            for (size_t i = 0; i < soft.size(); i++)
                if (kPunct25[i % 6]) soft[i] = pm[(size_t)where[k++]];
            std::vector<uint8_t> bits = decode(soft, kPidsLen);
            scramble(bits.data(), bits.size());
            if (sink) sink->pids(bits.data());
        }
        placeP1(good);
        // P3, and in MP11 also P4: a frame of each in every pair of blocks, through their long interleavers
        if (!ext) return;
        const int len = ext == 1 ? kP3LenMp2 : kP3LenMp3;
        const int matrices = ext > 2 ? 2 : 1;
        const size_t row = px.size() / kBlk, part = row / (size_t)matrices;
        const bool second = bc & 1;
        if (second && !pxHave) return;
        pxHave = !second;
        for (int m = 0; m < matrices; m++) {
            if (deint[m].frameLen() != len) deint[m].reset(len);
            if (!second) pxPair[m].clear();
            for (int n = 0; n < kBlk; n++) {
                const auto from = px.begin() + (std::ptrdiff_t)((size_t)n * row + (size_t)m * part);
                pxPair[m].insert(pxPair[m].end(), from, from + (std::ptrdiff_t)part);
            }
            std::vector<float> soft;
            if (!second || !deint[m].push(pxPair[m].data(), soft)) continue;
            std::vector<uint8_t> bits = decode(soft, len);
            scramble(bits.data(), bits.size());
            if (sink) sink->transfer(bits.data(), len, 1 + m);
        }
    }

    void feed(const cf32* x, size_t n) {
        // in pieces, so that the buffer stays small whatever the caller hands over
        while (n) {
            const size_t take = std::min(n, (size_t)kBlk * kSymFm);
            for (size_t i = 0; i < take; i++) buf.push_back(std::conj(x[i]));
            x += take;
            n -= take;
            for (bool more = true; more;)
                more = st.state == 0 ? findSymbols() : st.state == 1 ? findBlocks() : trackBlock();
            const int64_t used = std::min((int64_t)pos - kSymFm, end());
            if (used - base > kBlk * kSymFm) {
                buf.erase(buf.begin(), buf.begin() + (std::ptrdiff_t)(used - base));
                base = used;
            }
        }
    }
};

FmRx::FmRx(L1Sink* sink) : p_(new Impl(sink)) { p_->reset(); }
FmRx::~FmRx() = default;
void FmRx::reset() { p_->reset(); }
void FmRx::feed(const cf32* x, size_t n) { p_->feed(x, n); }
int FmRx::state() const { return p_->st.state; }
L1Stats FmRx::stats() const { return p_->st; }

}}
