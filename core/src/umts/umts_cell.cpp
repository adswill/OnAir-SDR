// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// UMTS cell search: see umts_cell.h. Code tables: 3GPP TS 25.213 clauses 5.1.2 (scrambling), 5.2.3 (synchronisation codes) and table 4.
#include "dect2/umts/umts_cell.h"
#include "dect2/umts/umts_bch.h"
#include "dect2/common/stable_random.h"
#include "dect2/dsp/chip_corr.h"
#include "dect2/dsp/simd.h"
#include <numeric>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <random>
#include <vector>

namespace dect2 {
namespace {
using namespace umts;
constexpr double kPi = 3.14159265358979323846;
const int kSeq[64][15] = {
#include "umts_ssc.inc"
};
// the Golay pieces: psc = (1+j) a..., ssc built from z and a Hadamard row
const int a[16] = {1, 1, 1, 1, 1, 1, -1, -1, 1, -1, 1, -1, 1, -1, -1, 1};
const int zSeq[16] = {1, 1, 1, -1, 1, 1, -1, -1, 1, -1, 1, -1, -1, -1, -1, -1};
const int pscSeq[16] = {1, 1, 1, -1, -1, 1, -1, -1, 1, 1, 1, -1, 1, -1, 1, 1};

const std::vector<int>& psc() { static const std::vector<int> v = [] { std::vector<int> o(256); for (int i = 0; i < 16; i++) for (int k = 0; k < 16; k++) o[(size_t)(i * 16 + k)] = pscSeq[i] * a[k]; return o; }(); return v; }
int bitParity(int v) { int p = 0; while (v) { p ^= v & 1; v >>= 1; } return p; }
const std::vector<std::vector<int>>& ssc() {
    static const std::vector<std::vector<int>> all = [] {
        int b[16]; for (int i = 0; i < 16; i++) b[i] = i < 8 ? a[i] : -a[i];
        std::vector<std::vector<int>> v(16, std::vector<int>(256));
        for (int k = 0; k < 16; k++) {
            const int m = 16 * k;
            for (int i = 0; i < 256; i++) {
                const int h = bitParity(i & m) ? -1 : 1;
                v[(size_t)k][(size_t)i] = h * zSeq[i >> 4] * b[i & 15];
            }
        }
        return v;
    }();
    return all;
}
// the downlink scrambling code n, 38400 chips (Gold, x18+x7+1 and x18+x10+x7+x5+1). I = z_n(i), Q = z_n(i + 131072 mod 262143)
struct Gold {
    std::vector<uint8_t> x, y;
    Gold() {
        const int L = 262143 + 131072 + 38400 + 1;
        x.resize((size_t)L); y.resize((size_t)L);
        x[0] = 1; for (int i = 1; i < 18; i++) x[(size_t)i] = 0;
        for (int i = 0; i < 18; i++) y[(size_t)i] = 1;
        for (int i = 0; i + 18 < L; i++) { x[(size_t)i + 18] = x[(size_t)i + 7] ^ x[(size_t)i]; y[(size_t)i + 18] = y[(size_t)i + 10] ^ y[(size_t)i + 7] ^ y[(size_t)i + 5] ^ y[(size_t)i]; }
    }
};
const Gold& gold() { static const Gold g; return g; }
void scramble(int n, std::vector<cf32>& out) {
    const Gold& g = gold();
    out.resize(38400);
    const uint8_t *xi = &g.x[(size_t)n], *xq = &g.x[(size_t)n + 131072], *yi = g.y.data(), *yq = &g.y[131072];   // n <= 8176: never past the end of the period
    for (int i = 0; i < 38400; i++) out[(size_t)i] = cf32((float)(1 - 2 * (xi[i] ^ yi[i])), (float)(1 - 2 * (xq[i] ^ yq[i])));
}

using Split = dsp::SplitSignal;
cf32 dot(const Split& x, size_t at, const Split& c, size_t cAt, int n) { return dsp::correlate(x, at, c, cAt, n); }
// The primary synchronisation code is a 16-chip piece repeated with signs: d[s] = the piece at chip s, for n positions
DECT2_SIMD_BODY void pieceBody(const float* x, int n, float* d) {
    for (int s = 0; s < n; s += 8) {
        Vec8f sum{}, v;
        for (int k = 0; k < 16; k++) { DECT2_VEC_LOAD(v, x + s + k); if (a[k] > 0) sum += v; else sum -= v; }
        DECT2_VEC_STORE(d + s, sum);
    }
}
DECT2_AVX2_DISPATCH(void, piece, (const float* x, int n, float* d), (x, n, d))
// The power of the whole code at n positions (a multiple of 8), for the carrier offsets +w and -w at once: cs, sn = the turn of each of the 16
// pieces, with the piece's sign in it
DECT2_SIMD_BODY void codePowerBody(const float* dr, const float* di, const float* cs, const float* sn, int n, float* plus, float* minus) {
    for (int s = 0; s < n; s += 8) {
        Vec8f rc{}, ic{}, rs{}, is{}, r, i;
        for (int b = 0; b < 16; b++) {
            DECT2_VEC_LOAD(r, dr + s + 16 * b); DECT2_VEC_LOAD(i, di + s + 16 * b);
            rc += r * cs[b]; ic += i * cs[b]; rs += r * sn[b]; is += i * sn[b];
        }
        const Vec8f pr = rc + is, pi = ic - rs, mr = rc - is, mi = ic + rs;
        const Vec8f p = pr * pr + pi * pi, m = mr * mr + mi * mi;
        DECT2_VEC_STORE(plus + s, p); DECT2_VEC_STORE(minus + s, m);
    }
}
DECT2_AVX2_DISPATCH(void, codePower, (const float* dr, const float* di, const float* cs, const float* sn, int n, float* plus, float* minus), (dr, di, cs, sn, n, plus, minus))
// x turned back by a carrier offset, parts apart
void derotate(const std::vector<cf32>& x, double hz, std::vector<cf32>& tmp, Split& out) {
    tmp.resize(x.size());
    double ph = 0;
    dsp::mixBlock(x.data(), x.size(), tmp.data(), ph, -2 * kPi * hz / kChipRate);
    out.set(tmp.data(), tmp.size());
}
}  // namespace

namespace {
struct Strongest { bool ok = false; int pos = 0, phase = 0; double cfo = 0; };

std::vector<UmtsCell> searchBlock(const cf32* x2, size_t n, double maxCfoHz, int maxCells, Strongest* st) {
    std::vector<UmtsCell> found;
    // chip-rate samples (every second sample) and their power
    const size_t N = n / 2;
    if (N < (size_t)kChipsPerFrame * 2) return found;
    std::vector<cf32> c(N);
    double ptot = 0;
    for (size_t i = 0; i < N; i++) { c[i] = x2[2 * i]; ptot += std::norm(c[i]); }
    ptot /= (double)N;
    if (ptot <= 0) return found;
    const int bins = std::max(1, (int)std::ceil(maxCfoHz / 2500.0));
    struct Pk { int pos; double m; double cfo; int phase; };
    std::vector<Pk> peaks;
    std::vector<double> slot((size_t)kChipsPerSlot * 4);
    // a correlation of 256 chips is split into 16 sub-sums of 16 chips, so each frequency bin only re-sums 16 values; per position the best bin is kept
    for (int phase = 0; phase < 2; phase++) {          // (half-chip timing: this pass uses the other sample of each pair)
        Split ch, d;
        ch.set(x2 + phase, N, 2);
        d.re.assign(N + 32, 0.f); d.im.assign(N + 32, 0.f);
        std::vector<double> pwr((size_t)kChipsPerSlot, 0.0);
        std::vector<int> cnt((size_t)kChipsPerSlot, 0);
        std::vector<double> frq((size_t)kChipsPerSlot, 0.0);
        const size_t nb = (size_t)(2 * bins + 1);
        std::vector<double> binP((size_t)kChipsPerSlot * nb, 0.0);
        // the pieces once for every position, then the whole code from 16 of them for each frequency bin
        const size_t positions = N - 511;
        piece(ch.re.data(), (int)((N - 16) / 8 * 8), d.re.data());
        piece(ch.im.data(), (int)((N - 16) / 8 * 8), d.im.data());
        std::vector<float> plus((size_t)kChipsPerSlot), minus((size_t)kChipsPerSlot);
        for (int b = 0; b <= bins; b++) {
            float cs[16], sn[16];
            for (int q = 0; q < 16; q++) { const double w = 2 * kPi * b * 2500.0 * 16 / kChipRate * q; cs[q] = (float)(pscSeq[q] * std::cos(w)); sn[q] = (float)(pscSeq[q] * std::sin(w)); }
            for (size_t s = 0; s < positions; s += (size_t)kChipsPerSlot) {
                const int m = (int)std::min<size_t>((size_t)kChipsPerSlot, positions - s);
                codePower(&d.re[s], &d.im[s], cs, sn, (m + 7) / 8 * 8, plus.data(), minus.data());
                for (int i = 0; i < m; i++) binP[(size_t)i * nb + (size_t)(bins + b)] += plus[(size_t)i];
                if (b) for (int i = 0; i < m; i++) binP[(size_t)i * nb + (size_t)(bins - b)] += minus[(size_t)i];
                else for (int i = 0; i < m; i++) cnt[(size_t)i]++;
            }
        }
        for (int i = 0; i < kChipsPerSlot; i++) { double bm = -1; int bd = 0; for (int d = 0; d < (int)nb; d++) if (binP[(size_t)i * nb + (size_t)d] > bm) { bm = binP[(size_t)i * nb + (size_t)d]; bd = d; } pwr[(size_t)i] = bm; frq[(size_t)i] = (bd - bins) * 2500.0; }
        double floor = 0; for (int i = 0; i < kChipsPerSlot; i++) { if (cnt[(size_t)i]) pwr[(size_t)i] /= cnt[(size_t)i]; floor += pwr[(size_t)i]; }
        floor /= kChipsPerSlot;
        std::vector<int> order(kChipsPerSlot); std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a2, int b2) { return pwr[(size_t)a2] > pwr[(size_t)b2]; });
        for (int k = 0; k < std::min(kChipsPerSlot, 40); k++) {
            const int o = order[(size_t)k];
            if (pwr[(size_t)o] < floor * 2.5) break;
            bool near = false;
            for (auto& q : peaks) { const int d = std::abs(q.pos - o); if (std::min(d, kChipsPerSlot - d) < 4) near = true; }
            if (near) continue;
            peaks.push_back({o, pwr[(size_t)o], frq[(size_t)o], phase});
        }
        if (phase == 0 && !peaks.empty()) break;       // the first pass found something: its timing is good enough
    }
    std::sort(peaks.begin(), peaks.end(), [](const Pk& a2, const Pk& b2) { return a2.m > b2.m; });
    if (st && !peaks.empty()) { st->ok = true; st->pos = peaks[0].pos; st->phase = peaks[0].phase; st->cfo = peaks[0].cfo; }
    static const std::vector<Split> S = [] {   // the secondary codes, for dot()
        std::vector<Split> v(16);
        for (int k = 0; k < 16; k++) { std::vector<cf32> t(256); for (int i = 0; i < 256; i++) t[(size_t)i] = cf32((float)ssc()[(size_t)k][(size_t)i], 0.f); v[(size_t)k].set(t.data(), 256); }
        return v;
    }();
    std::vector<cf32> tmp;
    Split der, cod;   // the block without the cell's carrier offset; a scrambling code
    for (const Pk& pk : peaks) {
        if ((int)found.size() >= maxCells) break;
        // the secondary code of each slot of the block
        const int slots = std::min((int)((N - (size_t)pk.pos) / kChipsPerSlot) - 1, 15 * 6);
        std::vector<std::vector<double>> ms((size_t)slots, std::vector<double>(16, 0.0));
        derotate(c, pk.cfo, tmp, der);
        for (int sl = 0; sl < slots; sl++)
            for (int k = 0; k < 16; k++) ms[(size_t)sl][(size_t)k] = std::norm(dot(der, (size_t)pk.pos + (size_t)sl * kChipsPerSlot, S[(size_t)k], 0, 256));
        // table 4: the group and the frame position
        double best = -1; int bg = -1, bo = 0;
        for (int g = 0; g < 64; g++) for (int o = 0; o < 15; o++) {
            double m = 0;
            for (int sl = 0; sl < slots; sl++) m += ms[(size_t)sl][(size_t)kSeq[g][(sl + o) % 15]];
            if (m > best) { best = m; bg = g; bo = o; }
        }
        if (bg < 0) continue;
        // the frame starts where slot number 0 is: the position of the first peak's slot with number (bo)
        const int startSlot = (15 - bo) % 15;
        const size_t frame0 = (size_t)pk.pos + (size_t)startSlot * kChipsPerSlot;
        if (frame0 + 38400 > N) continue;
        // the CPICH on the eight codes of the group: symbol (1+j), spreading all ones, over one frame
        double bestC = -1, sec = 0; int bcode = -1; double bCfo = pk.cfo;
        double perCode[8] = {};
        static thread_local std::vector<cf32> code;
        for (int k = 0; k < 8; k++) {
            scramble(16 * (bg * 8 + k), code);
            cod.set(code.data(), code.size());
            // sums of 64 chips, in which the seven carrier offsets tried turn the signal by 7 degrees at most
            cf32 part[15][40];
            for (int sl = 0; sl < 15; sl++) for (int q = 0; q < 40; q++) { const size_t ci = (size_t)(sl * 2560 + q * 64); part[sl][q] = dot(der, frame0 + ci, cod, ci, 64); }
            for (int fb = -3; fb <= 3; fb++) {
                cf32 turn[40];
                for (int q = 0; q < 40; q++) turn[q] = std::polar(1.f, (float)(-2 * kPi * fb * 400.0 * 64 * q / kChipRate));
                double m = 0;
                for (int sl = 0; sl < 15; sl++) {       // coherent over a slot, added in power over the frame: a few hundred Hz of frequency error are harmless
                    cf32 acc(0, 0);
                    for (int q = 0; q < 40; q++) acc += part[sl][q] * turn[q];
                    m += std::norm(acc);
                }
                m /= 2560.0 * 2560.0 * 15;
                perCode[k] = std::max(perCode[k], m);
                if (m > bestC) { bestC = m; bcode = k; bCfo = pk.cfo + fb * 400.0; }
            }
        }
        for (int k = 0; k < 8; k++) if (k != bcode) sec = std::max(sec, perCode[k]);
        if (bcode < 0 || bestC < 2.5 * sec) continue;
        // the CPICH symbol is (1+j)/sqrt-less: amplitude in c is about that of a unit-power chip, so |acc/38400|^2 is its power times two (1+j squared magnitude 2 at the code's unit components)
        const double cpichPow = bestC / 2.0;
        UmtsCell cell;
        cell.scramblingCode = bg * 8 + bcode;
        cell.group = bg;
        cell.frameOffsetChips = (int)(frame0 % 38400);
        cell.cfoHz = bCfo;
        cell.ecIoDb = 10 * std::log10(std::max(1e-12, cpichPow) / ptot);
        cell.rscpDbfs = 10 * std::log10(std::max(1e-12, cpichPow));
        cell.slotPeak = pk.pos;
        // the broadcast channel, where the block holds whole 20 ms transport blocks: P-CCPCH on code 1 of SF 256, off for the first 256 chips of a slot
        {
            static thread_local std::vector<cf32> code2;
            scramble(16 * (bg * 8 + bcode), code2);
            cod.set(code2.data(), code2.size());
            derotate(c, bCfo, tmp, der);
            umts::BchParser parser;
            for (int parity = 0; parity < 2; parity++) {
                int good = 0;
                for (size_t tti = 0;; tti++) {
                    const size_t start = frame0 + (size_t)parity * 38400 + tti * 76800;
                    if (start + 76800 > N) break;
                    std::vector<float> soft(540);
                    for (int fr = 0; fr < 2; fr++) for (int sl = 0; sl < 15; sl++) {
                        const size_t sb = start + (size_t)fr * 38400 + (size_t)sl * 2560;
                        const cf32 cp = dot(der, sb, cod, (size_t)(sl * 2560), 2560);
                        const cf32 h = cp / cf32(1, 1);                 // the channel, from the pilot (1 + j)
                        for (int sy = 0; sy < 9; sy++) {
                            const size_t ci = (size_t)sl * 2560 + 256 + (size_t)sy * 256;
                            const size_t at = start + (size_t)fr * 38400 + ci;
                            const cf32 r = dot(der, at, cod, ci, 128) - dot(der, at + 128, cod, ci + 128, 128);   // code 1: the second half turned over
                            const cf32 z = r * std::conj(h);
                            const size_t idx = (size_t)fr * 270 + (size_t)sl * 18 + (size_t)sy * 2;
                            soft[idx] = z.real(); soft[idx + 1] = z.imag();
                        }
                    }
                    uint8_t tb[umts::kBchInfo];
                    if (umts::bchDecode(soft.data(), tb)) { parser.feed(tb); good++; }
                }
                cell.bchBlocks += good;
                if (good) break;
            }
            const umts::BchInfo& bi = parser.info();
            if (bi.haveMib) { cell.mcc = bi.mcc; cell.mnc = bi.mnc; cell.mncDigits = bi.mncDigits; }
            if (bi.haveSib3) cell.cellIdentity = bi.cellIdentity;
            if (bi.haveSib1) cell.cnDomains = bi.cnDomains;
            cell.bch = bi;
        }
        bool dup = false;
        for (auto& f : found) if (f.scramblingCode == cell.scramblingCode) dup = true;
        if (!dup) found.push_back(cell);
    }
    return found;
}

// The sample clock of the block from the strongest P-SCH: its peak in every frame (half-chip steps, interpolated), a line through them.
// Returns false when fewer than three frames show it. pos0: the peak's position in the first frame, in samples; rate: samples per nominal sample.
bool clockOf(const cf32* x2, size_t n, const Strongest& st, double& pos0, double& rate) {
    const std::vector<int>& p = psc();
    const double w = 2 * kPi * st.cfo / (2 * kChipRate);
    std::vector<cf32> pr(256);
    for (int k = 0; k < 256; k++) pr[(size_t)k] = (float)p[(size_t)k] * cf32((float)std::cos(w * 2 * k), (float)std::sin(w * 2 * k));
    Split ref, half[2];   // the code; the even and the odd samples
    ref.set(pr.data(), 256);
    half[0].set(x2, n / 2, 2); half[1].set(x2 + 1, n / 2, 2);
    const int R = 48;   // +-24 chips: 80 ms at 75 ppm
    std::vector<std::pair<double, double>> pts;
    for (int f = 0;; f++) {
        std::vector<double> m((size_t)(2 * R + 1), 0.0);
        int used = 0;
        for (int j = 0; j < 15; j++) {
            const long c0 = 2L * (st.pos + (long)(15 * f + j) * kChipsPerSlot) + st.phase;
            if (c0 + R + 512 > (long)n) break;
            if (c0 - R < 0) continue;
            used++;
            for (int d = -R; d <= R; d++) m[(size_t)(d + R)] += std::norm(dot(half[(c0 + d) & 1], (size_t)((c0 + d) >> 1), ref, 0, 256));
        }
        if (used < 8) break;
        int pk = 1;
        for (int i = 1; i < 2 * R; i++) if (m[(size_t)i] > m[(size_t)pk]) pk = i;
        double mean = 0; for (double v : m) mean += v; mean /= (double)m.size();
        if (m[(size_t)pk] < 3 * mean) continue;
        const double a = m[(size_t)pk - 1], b = m[(size_t)pk], c = m[(size_t)pk + 1], den = a - 2 * b + c;
        const double frac = den < 0 ? 0.5 * (a - c) / den : 0;
        pts.push_back({(double)f, 2.0 * (st.pos + 15.0 * f * kChipsPerSlot) + st.phase + (pk - R) + frac});
    }
    if (pts.size() < 3) return false;
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (const auto& q : pts) { sx += q.first; sy += q.second; sxx += q.first * q.first; sxy += q.first * q.second; }
    const double k = (double)pts.size(), den = k * sxx - sx * sx;
    if (den <= 0) return false;
    const double slope = (k * sxy - sx * sy) / den;   // samples a frame
    pos0 = (sy - slope * sx) / k;
    rate = slope / (2.0 * 38400);
    return std::fabs(rate - 1) < 300e-6;
}
}  // namespace

std::vector<UmtsCell> umtsCellSearch(const cf32* x2, size_t n, double maxCfoHz, int maxCells, double* scanMs) {
    const auto t0 = std::chrono::steady_clock::now();
    Strongest st;
    std::vector<UmtsCell> found = searchBlock(x2, n, maxCfoHz, maxCells, &st);
    // A sample clock a few ppm off moves the chips through the samples within the block (1.5 chips in 80 ms at 5 ppm) and the frame and
    // broadcast correlations, one sample a chip, fall apart. With the clock measured on the P-SCH the block is resampled to the cell's chip
    // clock, its chips on the even samples, and searched again; the better of the two searches is kept.
    double pos0 = 0, rate = 1;
    if (st.ok && clockOf(x2, n, st, pos0, rate)) {
        const double K0 = 2 * std::floor(pos0 / 2);   // output sample K0 is the peak: an even sample, on a chip
        const double off = pos0 - K0 - std::round(pos0 - K0);
        if (std::fabs(rate - 1) > 0.5e-6 || std::fabs(off) > 0.2) {
            std::vector<cf32> y;
            y.reserve(n);
            for (size_t k = 0;; k++) {   // 4-point Lagrange
                const double t = pos0 + ((double)k - K0) * rate;
                if (t + 2 >= (double)n) break;
                if (t < 1) { y.push_back(cf32(0, 0)); continue; }
                const size_t i = (size_t)t;
                const float fr = (float)(t - (double)i);
                const float w0 = -fr * (fr - 1) * (fr - 2) / 6, w1 = (fr + 1) * (fr - 1) * (fr - 2) / 2, w2 = -(fr + 1) * fr * (fr - 2) / 2, w3 = (fr + 1) * fr * (fr - 1) / 6;
                y.push_back(x2[i - 1] * w0 + x2[i] * w1 + x2[i + 1] * w2 + x2[i + 2] * w3);
            }
            if (y.size() % 2) y.pop_back();
            std::vector<UmtsCell> again = searchBlock(y.data(), y.size(), maxCfoHz, maxCells, nullptr);
            auto score = [](const std::vector<UmtsCell>& v) { int s2 = 0; for (const auto& c : v) s2 += 100 + c.bchBlocks; return s2; };
            if (score(again) > score(found)) found = std::move(again);
        }
    }
    if (scanMs) *scanMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return found;
}

std::vector<cf32> umtsGenerate(const std::vector<UmtsTxCell>& cells, size_t samples, double snrDb, unsigned seed) {
    std::vector<cf32> out(samples, cf32(0, 0));
    std::mt19937 rng(seed);
    dect2::normal_distribution<float> nd(0.f, 1.f);
    const std::vector<int>& p = psc();
    const auto& S = ssc();
    for (const UmtsTxCell& c : cells) {
        const int g = c.code / 8, k = c.code % 8;
        std::vector<cf32> code; scramble(16 * (g * 8 + k), code);
        // the broadcast channel: MIB and SIB 3 in alternating transport blocks
        std::vector<std::vector<uint8_t>> tb;
        if (c.mcc >= 0) { auto m = umts::bchEncode(umts::bchMakeMib(c.mcc, c.mnc, c.mncDigits).data()); auto s3 = umts::bchEncode(umts::bchMakeSib3(c.cellIdentity).data()); tb.push_back(m); tb.push_back(s3); }
        const int frames = (int)(samples / 76800) + 3;
        std::vector<std::vector<cf32>> allFrames;
        std::vector<cf32> chips((size_t)38400);
        for (int i = 0; i < 38400; i++) chips[(size_t)i] = code[(size_t)i] * cf32(1, 1) * (float)(0.3);    // CPICH
        if (c.dataPower > 0) { for (int i = 0; i < 38400; i++) { const int b = (int)(rng() & 3); chips[(size_t)i] += code[(size_t)i] * cf32(b & 1 ? 1.f : -1.f, b & 2 ? 1.f : -1.f) * (float)std::sqrt(c.dataPower); } }
        for (int sl = 0; sl < 15; sl++) {
            const int cc = kSeq[g][sl];
            for (int i = 0; i < 256; i++) chips[(size_t)(sl * 2560 + i)] += cf32(1, 1) * 0.7f * (float)p[(size_t)i] * 0.5f + cf32(1, 1) * 0.7f * (float)S[(size_t)cc][(size_t)i] * 0.5f;
        }
        for (int f = 0; f < frames; f++) {
            std::vector<cf32> fr = chips;
            if (!tb.empty()) {
                const auto& t = tb[(size_t)((f / 2) % 2)];
                for (int sl = 0; sl < 15; sl++) for (int sy = 0; sy < 9; sy++) {
                    const int bitI = t[(size_t)(f & 1) * 270 + (size_t)sl * 18 + (size_t)sy * 2], bitQ = t[(size_t)(f & 1) * 270 + (size_t)sl * 18 + (size_t)sy * 2 + 1];
                    const cf32 sv(bitI ? -1.f : 1.f, bitQ ? -1.f : 1.f);
                    for (int i = 0; i < 256; i++) { const int ci = sl * 2560 + 256 + sy * 256 + i; fr[(size_t)ci] += code[(size_t)ci] * sv * (i < 128 ? 0.3f : -0.3f); }
                }
            }
            allFrames.push_back(std::move(fr));
        }
        for (size_t i = 0; i < samples; i++) {
            const size_t ch0 = i / 2 + (size_t)c.chipOffset;
            const size_t chip = ch0 % 38400;
            const auto& chips = allFrames[std::min<size_t>(ch0 / 38400, allFrames.size() - 1)];
            const double w = 2 * kPi * c.cfoHz * (double)i / (2 * kChipRate);
            out[i] += chips[chip] * (float)c.amp * cf32((float)std::cos(w), (float)std::sin(w));
        }
    }
    double pw = 0; for (auto& v : out) pw += std::norm(v);
    pw /= (double)samples;
    const float sg = snrDb < 150 ? (float)std::sqrt(pw * std::pow(10.0, -snrDb / 10) / 2) : 0.f;
    if (sg > 0) for (auto& v : out) v += cf32(nd(rng), nd(rng)) * sg;
    return out;
}

}  // namespace dect2
