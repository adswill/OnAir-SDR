// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATSC 3.0 L1-Detail additional parity (A/322 6.5.3.2, L1B_L1_Detail_additional_parity_mode 1 and 2): the parity bits of the next frame's L1-Detail
// that a frame carries after its own L1-Detail cells. On the cells of every L1-Detail FEC mode, and through the Preamble of two frames, the
// receiver that has the additional parity decodes the L1-Detail at signal to noise ratios where it does not decode without it.
#include "dect2/atsc3/atsc3_preamble.h"
#include "dect2/common/stable_random.h"
#include <cmath>
#include <cstdio>
#include <random>

using namespace dect2;
using namespace dect2::atsc3;

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

static std::mt19937 rng(2026);
static dect2::normal_distribution<float> gauss(0.f, 1.f);

static std::vector<cf32> noisy(const std::vector<cf32>& x, double snrDb) {
    double p = 0;
    for (const cf32& v : x) p += std::norm(v);
    p /= (double)std::max<size_t>(1, x.size());
    const float sigma = (float)std::sqrt(p * std::pow(10.0, -snrDb / 10.0) / 2.0);
    std::vector<cf32> y(x);
    for (auto& v : y) v += cf32{gauss(rng), gauss(rng)} * sigma;
    return y;
}

// ---- on the cells
static void cellLevel() {
    const int sizeBytes = 300;
    for (int mode = 1; mode <= 7; mode++)
        for (int K = 1; K <= 2; K++) {
            char m[160];
            std::vector<uint8_t> bits((size_t)sizeBytes * 8);
            for (auto& b : bits) b = rng() & 1;
            std::vector<cf32> ap;
            auto cells = encodeL1Detail(bits, mode, K, &ap);
            const int nCells = l1DetailCells(sizeBytes, mode);
            snprintf(m, sizeof m, "mode %d, K %d: the cell counts match (%zu cells, %zu additional parity cells, %d announced)", mode, K, cells.size(), ap.size(), l1DetailApCells(sizeBytes, mode, K));
            CHECK((int)cells.size() == nCells && !ap.empty() && (int)ap.size() == l1DetailApCells(sizeBytes, mode, K), m);
            if ((int)cells.size() != nCells || ap.empty()) continue;
            // the L1-Detail cells are the same with or without the additional parity
            CHECK(encodeL1Detail(bits, mode) == cells, "the additional parity leaves the L1-Detail cells as they are");
            // clean: both decode
            {
                std::vector<uint8_t> out;
                L1ApInput in; in.mode = K; in.cells = ap; in.noise = 0.01f;
                CHECK(decodeL1Detail(cells.data(), nCells, 0.01f, mode, sizeBytes, out, nullptr, nullptr, &in) && out == bits, "clean cells decode with the additional parity");
            }
            auto trial = [&](double snr, bool useAp) {
                const auto c = noisy(cells, snr);
                L1ApInput in; in.mode = K; in.cells = noisy(ap, snr); in.noise = (float)std::pow(10.0, -snr / 10.0);
                std::vector<uint8_t> out;
                const bool ok = decodeL1Detail(c.data(), nCells, (float)std::pow(10.0, -snr / 10.0), mode, sizeBytes, out, nullptr, nullptr, useAp ? &in : nullptr);
                return ok && out == bits;
            };
            // where the plain cells begin to decode, then the stretch below it
            double t0 = 40;
            for (double s = -8; s <= 40; s += 1.0) {
                int ok = 0;
                for (int i = 0; i < 3; i++) ok += trial(s, false);
                if (ok == 3) { t0 = s; break; }
            }
            int sumP = 0, sumA = 0, best = 0;
            for (double s = t0 - 4.0; s <= t0 + 1e-9; s += 0.5) {
                int p = 0, a = 0;
                for (int i = 0; i < 6; i++) {   // the same noise for both: paired
                    const auto c = noisy(cells, s);
                    L1ApInput in; in.mode = K; in.cells = noisy(ap, s); in.noise = (float)std::pow(10.0, -s / 10.0);
                    std::vector<uint8_t> out;
                    const float nv = (float)std::pow(10.0, -s / 10.0);
                    p += decodeL1Detail(c.data(), nCells, nv, mode, sizeBytes, out, nullptr, nullptr, nullptr) && out == bits;
                    a += decodeL1Detail(c.data(), nCells, nv, mode, sizeBytes, out, nullptr, nullptr, &in) && out == bits;
                }
                sumP += p; sumA += a; best = std::max(best, a - p);
            }
            printf("  L1-Detail mode %d, K %d: plain decodes from %.0f dB; in the 4 dB below, %d of 54 without and %d of 54 with the additional parity (best gap %d of 6)\n", mode, K, t0, sumP, sumA, best);
            snprintf(m, sizeof m, "mode %d, K %d: the additional parity never hurts (%d without, %d with)", mode, K, sumP, sumA);
            CHECK(sumA >= sumP, m);
            if (K == 2) {
                snprintf(m, sizeof m, "mode %d, K 2: the additional parity decodes more blocks below the plain threshold (%d without, %d with)", mode, sumP, sumA);
                CHECK(sumA > sumP, m);
            }
            if (K == 2 && mode == 3) CHECK(best >= 3, "mode 3, K 2: at some SNR the additional parity decodes where the plain cells fail");
        }
}

// ---- through the Preamble of two frames
static const int kMode = 3;

static std::vector<cf32> preambleOf(const Bootstrap& bs, int bsid, int startShift, int K, const std::vector<cf32>* ap, L1Basic& l1, std::vector<uint8_t>* bits) {
    l1 = L1Basic();
    l1.numSubframes = 0; l1.preambleNumSymbols = 1; l1.preambleReducedCarriers = 2; l1.l1DetailFecType = kMode - 1;
    l1.firstSubFftSize = 0; l1.firstSubGuardInterval = 1; l1.firstSubNumOfdmSymbols = 99;
    l1.l1DetailAdditionalParityMode = K;
    L1Detail d;
    L1DetailSubframe sf;
    for (int i = 0; i < 6; i++) {
        L1DetailPlp p;
        p.id = i; p.start = 500 * i + startShift; p.size = 3000 + 7 * i; p.fecType = 3; p.mod = 4; p.cod = 5; p.tiMode = 0; p.fecBlockStart = i; p.type = 0;
        sf.plps.push_back(p);
    }
    d.subframes = {sf};
    d.bsid = bsid;
    return buildPreamble(bs, l1, d, 1, nullptr, nullptr, ap, bits);
}

static void preambleLevel() {
    Bootstrap bs;
    bs.minorVersion = 0; bs.numSymbols = 4; bs.systemBandwidth = 0; bs.bsrCoefficient = 8; bs.preambleStructure = 10; bs.minTimeToNext = 7;
    for (int K = 1; K <= 2; K++) {
        char m[200];
        // frame B's L1-Detail, the additional parity of it that frame A carries, and (the wrong parity) that of another L1-Detail
        L1Basic l1B, l1A, l1X, l1W;
        std::vector<uint8_t> bitsB, bitsX;
        auto preB = preambleOf(bs, 0x2222, 0, 0, nullptr, l1B, &bitsB);
        auto preX = preambleOf(bs, 0x3333, 40, 0, nullptr, l1X, &bitsX);
        CHECK(!preB.empty() && !preX.empty() && bitsB.size() == bitsX.size() && bitsB != bitsX, "frame B and the other L1-Detail are built, of the same size");
        if (preB.empty() || preX.empty()) continue;
        std::vector<cf32> apB, apX;
        encodeL1Detail(bitsB, kMode, K, &apB);
        encodeL1Detail(bitsX, kMode, K, &apX);
        auto preA = preambleOf(bs, 0x1111, 0, K, &apB, l1A, nullptr);
        auto preW = preambleOf(bs, 0x1111, 0, K, &apX, l1W, nullptr);
        CHECK(!preA.empty() && !preW.empty(), "frame A carries the additional parity");
        if (preA.empty() || preW.empty()) continue;
        CHECK(l1A.l1DetailAdditionalParityMode == K && l1A.l1DetailTotalCells == l1B.l1DetailTotalCells + (int)apB.size(), "L1-Basic counts the additional parity cells in the L1-Detail total");
        // clean
        {
            auto pad = [](std::vector<cf32> v) { v.resize(v.size() + 500, cf32(0, 0)); return v; };
            auto ra = pad(preA), rb = pad(preB);
            auto resA = decodePreamble(ra.data(), ra.size(), bs);
            CHECK(resA.basicOk && resA.detailOk && resA.ap.mode == K && resA.ap.cells.size() == apB.size(), "frame A: the additional parity is read from the Preamble");
            auto resB = decodePreamble(rb.data(), rb.size(), bs, &resA.ap);
            CHECK(resB.detailOk && resB.detail.bsid == 0x2222, "frame B decodes with the additional parity of frame A");
        }
        auto trialSet = [&](double snr, int& plain, int& withAp, int& wrongBad) {
            auto pad = [](std::vector<cf32> v) { v.resize(v.size() + 500, cf32(0, 0)); return v; };
            auto rb = noisy(pad(preB), snr);
            auto ra = noisy(pad(preA), snr), rw = noisy(pad(preW), snr);
            auto resB = decodePreamble(rb.data(), rb.size(), bs);
            auto resA = decodePreamble(ra.data(), ra.size(), bs);
            auto resW = decodePreamble(rw.data(), rw.size(), bs);
            plain += resB.detailOk && resB.detail.bsid == 0x2222;
            if (resA.basicOk) {
                auto r2 = decodePreamble(rb.data(), rb.size(), bs, &resA.ap);
                withAp += r2.detailOk && r2.detail.bsid == 0x2222;
            }
            if (resW.basicOk) {   // the parity of other bits: never a wrong L1-Detail, and no decode where the plain cells fail
                auto r3 = decodePreamble(rb.data(), rb.size(), bs, &resW.ap);
                if (r3.detailOk && !(resB.detailOk)) wrongBad++;
                if (r3.detailOk && r3.detail.bsid != 0x2222) wrongBad++;
            }
        };
        double t0 = 20;
        for (double s = -8; s <= 20; s += 1.0) {
            int p = 0, a = 0, w = 0;
            for (int i = 0; i < 3; i++) trialSet(s, p, a, w);
            if (p == 3) { t0 = s; break; }
        }
        int sumP = 0, sumA = 0, best = 0, wrong = 0;
        for (double s = t0 - 4.0; s <= t0 + 1e-9; s += 0.5) {
            int p = 0, a = 0;
            for (int i = 0; i < 6; i++) trialSet(s, p, a, wrong);
            sumP += p; sumA += a; best = std::max(best, a - p);
        }
        printf("  Preamble, K %d: plain L1-Detail from %.0f dB; in the 4 dB below, %d of 54 without and %d with the additional parity (best gap %d of 6)\n", K, t0, sumP, sumA, best);
        snprintf(m, sizeof m, "Preamble, K %d: the additional parity never hurts (%d without, %d with)", K, sumP, sumA);
        CHECK(sumA >= sumP, m);
        snprintf(m, sizeof m, "Preamble, K %d: the additional parity decodes L1-Detail where it fails without (%d without, %d with)", K, sumP, sumA);
        CHECK(sumA > sumP, m);
        if (K == 2) CHECK(best >= 3, "Preamble, K 2: at some SNR the L1-Detail decodes with the additional parity and fails without it");
        snprintf(m, sizeof m, "Preamble, K %d: additional parity of other bits gives no L1-Detail (%d)", K, wrong);
        CHECK(wrong == 0, m);
    }
}

int main() {
    cellLevel();
    preambleLevel();
    printf(fails ? "atsc3 l1 additional parity: FAILED\n" : "atsc3 l1 additional parity: ok\n");
    return fails ? 1 : 0;
}
