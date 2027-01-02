// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT modulator: every mode, width, modulation and code rate through a receiver that knows the timing, back to the same packets; clean, with a
// constant gain and phase, and with noise. Then the open points of the standard, other sample rates, spectrum and level.
#include "dect2/common/mathconst.h"
#include "dect2/common/stable_random.h"
#include "dect2/drm/drm_fec.h"
#include "dect2/drm/drm_fft.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/navdat/navdat_gen.h"
#include <cmath>
#include <random>
using namespace dect2;
using namespace dect2::navdat;
#include "../common/test_util.h"

static std::mt19937 rng(11);
using Packet = std::vector<uint8_t>;
static const Tis kTis{9, 1234, 13, 37, 42};

static Packet randomPacket(int bytes, Assumptions::Crc c) {
    Packet p((size_t)bytes);
    for (auto& x : p) x = (uint8_t)(rng() >> 24);
    Bits b;
    for (size_t i = 0; i + 2 < p.size(); i++) for (int j = 7; j >= 0; j--) b.push_back((p[i] >> j) & 1);
    const uint32_t crc = crc16(b.data(), b.size(), c);
    p[p.size() - 2] = (uint8_t)(crc >> 8); p[p.size() - 1] = (uint8_t)crc;
    return p;
}
static PacketSource listSource(const std::vector<Packet>& v) {
    return [v, i = size_t(0)]() mutable { return i < v.size() ? v[i++] : Packet(); };
}
static std::string name(const Mis& m) {
    char s[64];
    snprintf(s, sizeof s, "%c %d kHz %d-QAM %s", modeParams(m.mode).name, widthKhz(m.width), 1 << m.qam, m.rate34 ? "3/4" : "1/2");
    return s;
}
// max-log LLRs of the bits of a cell, positive favours 0; n0: noise power
static void demap(int qam, cf32 z, float n0, float* llr) {
    const int lv = qam / 2;
    const float a = drm::qamNorm(lv);
    for (int r = 0; r < 2; r++) {
        float best[3][2];
        for (auto& b : best) b[0] = b[1] = 1e9f;
        for (int v = 0; v < 1 << lv; v++) {
            const float e = (r ? z.imag() : z.real()) - a * (float)drm::railValue(lv, v & 1, (v >> 1) & 1, (v >> 2) & 1);
            for (int l = 0; l < lv; l++) { float& b = best[l][(v >> l) & 1]; b = std::min(b, e * e); }
        }
        for (int l = 0; l < lv; l++) llr[r * lv + l] = (best[l][1] - best[l][0]) / n0;
    }
}

// The ideal receiver. iq starts with a head frame; false when something differs from what was sent
struct Result { bool ok = true; int mis = 0, tis = 0, blocks = 0; float pilotError = 0; };   // wrong ones
static Result receive(const std::vector<cf32>& iq, const Mis& sent, const Assumptions& a, float n0, std::vector<Packet>& packets, int superFrame = 5) {
    Result res;
    const ModeParams& p = modeParams(sent.mode);
    const auto lay = makeLayout(sent.mode, sent.width, a);
    const DataCoding d = dataCoding(sent);
    drm::DrmFft fft(p.nu);
    LdpcCode code(d.n, d.k);
    Bits packet;
    int inPacket = 0;
    for (size_t f = 0; (f + 1) * (size_t)kFrameLen <= iq.size(); f++) {
        std::vector<std::vector<cf32>> x;
        for (int s = 0; s < p.ns; s++) {
            const cf32* q = &iq[f * (size_t)kFrameLen + (size_t)(s * p.symLen() + p.ng)];
            x.emplace_back(q, q + p.nu);
            fft.forward(x.back().data());
        }
        auto at = [&](Cell c) { return x[(size_t)c.sym - 1][(size_t)(c.k < 0 ? c.k + p.nu : c.k)]; };
        auto pilot = [&](int s, int k) { return std::sqrt(2.f) * (float)pilotSign(sent.mode, lay->K, s, k, a); };
        cf32 h(0, 0);
        for (int s = 2; s <= p.ns; s++) for (int k = -lay->K; k <= lay->K; k++) if (isPilot(sent.mode, s, k)) h += at({(int16_t)s, (int16_t)k}) * pilot(s, k);
        h /= 2.f * (float)lay->pilots;
        for (int s = 2; s <= p.ns; s++) for (int k = -lay->K; k <= lay->K; k++) if (isPilot(sent.mode, s, k))
            res.pilotError = std::max(res.pilotError, std::abs(at({(int16_t)s, (int16_t)k}) / h - pilot(s, k)));
        const bool head = f % (size_t)superFrame == 0;
        auto stream = [&](const std::vector<Cell>& cells, int qam) {
            std::vector<float> l(cells.size() * (size_t)qam);
            for (size_t i = 0; i < cells.size(); i++) demap(qam, at(cells[i]) / h, n0, &l[i * (size_t)qam]);
            return l;
        };
        if (head) {
            Mis m; Tis t;
            if (misDecode(stream(lay->mis, 2).data(), a, m) < 0.3f || !(m == sent)) res.mis++;
            if (!tisDecode(stream(lay->tis, sent.tis16 ? 4 : 2).data(), sent.tis16, a, t) || !(t == kTis)) res.tis++;
        }
        const std::vector<Cell>& cells = head ? lay->data : lay->dataStd;
        const size_t used = (size_t)d.n / 2;
        std::vector<float> llr((size_t)(d.blocks * d.n));
        for (size_t i = 0; i < used; i++) {
            float l[6];
            demap(sent.qam, at(cells[i]) / h, n0, l);
            for (int b = 0; b < sent.qam; b++) llr[codedBitIndex(sent.qam, used, i, b, a)] = l[b];
        }
        for (int b = 0; b < d.blocks; b++) {
            Bits info((size_t)d.k);
            if (!code.decode(&llr[(size_t)(b * d.n)], info.data())) res.blocks++;
            if (a.scrambleData != Assumptions::Scramble::Off) scrambleBits(info.data(), info.size(), scrambleStart(d, b, inPacket, a));
            packet.insert(packet.end(), info.begin(), info.end());
            if (++inPacket < d.packetBlocks) continue;
            Packet out((size_t)d.packetBytes);
            for (size_t i = 0; i < 8 * out.size(); i++) out[i / 8] = (uint8_t)(out[i / 8] << 1 | packet[i]);
            packets.push_back(out);
            packet.clear(); inPacket = 0;
        }
    }
    res.ok = !res.mis && !res.tis && !res.blocks;
    return res;
}
static std::vector<cf32> frames(NavdatGenerator& g, size_t n) {
    std::vector<cf32> iq(n * (size_t)kFrameLen);
    for (size_t f = 0; f < n; f++) g.frame(&iq[f * (size_t)kFrameLen]);
    return iq;
}
// Two packets, one length of filler: the frames that takes
static size_t framesFor(const DataCoding& d) { return std::max<size_t>(6, (size_t)((3 * d.packetBlocks + d.blocks - 1) / d.blocks)); }
static bool same(const std::vector<Packet>& got, const std::vector<Packet>& sent) {
    if (got.size() <= sent.size() || !std::equal(sent.begin(), sent.end(), got.begin())) return false;
    for (size_t i = sent.size(); i < got.size(); i++) for (uint8_t b : got[i]) if (b != 0xFF) return false;
    return true;
}

static void everyKind() {
    // Es/N0 of a cell in dB for the noisy run, 3 dB more for the short codes of 1 kHz, whose losses fade out slowly (64-QAM 1/2: 2 % at 16 dB)
    static const double snr[3][2] = {{3.5, 6.5}, {10.5, 13.5}, {15.5, 19.5}};
    int kinds = 0;
    for (int mo = 0; mo < 3; mo++) for (int w = 0; w < 4; w++) for (int q = 0; q < 3; q++) for (int r = 0; r < 2; r++) {
        GenConfig c;
        c.mis.mode = (Mode)mo; c.mis.width = (Width)w; c.mis.qam = 2 * q + 2; c.mis.rate34 = r; c.mis.tis16 = q > 0 && r;   // (16-QAM needs about 9 dB in the TIS as well)
        c.tis = kTis;
        const DataCoding d = dataCoding(c.mis);
        const std::vector<Packet> sent = {randomPacket(d.packetBytes, c.assume.crcData), randomPacket(d.packetBytes, c.assume.crcData)};
        NavdatGenerator g(c, listSource(sent));
        const std::string id = name(c.mis);
        std::vector<cf32> iq = frames(g, framesFor(d));
        kinds++;

        std::vector<Packet> got;
        Result res = receive(iq, c.mis, c.assume, 0.01f, got);
        CHECK(res.ok && same(got, sent), "%s: %zu packets", id.c_str(), got.size());
        CHECK(res.pilotError < 1e-3f, "%s: pilots off by %g", id.c_str(), res.pilotError);

        // level: rms of the useful parts of a head frame (the others leave the places of MIS and TIS empty), peak, and nothing in symbol 1 of a standard frame behind the end of the one before
        const ModeParams& p = modeParams(c.mis.mode);
        double pw = 0, peak = 0, gap = 0; size_t n = 0;
        for (size_t i = 0; i < iq.size(); i++) {
            const size_t f = i / (size_t)kFrameLen, in = i % (size_t)kFrameLen;
            peak = std::max(peak, (double)std::abs(iq[i]));
            if (in >= (size_t)p.symLen()) {
                if (f % 5 == 0 && in % (size_t)p.symLen() >= (size_t)p.ng) { pw += std::norm(iq[i]); n++; }
            }
            else if (f % 5 && in >= 16) gap = std::max(gap, (double)std::abs(iq[i]));
        }
        CHECK(std::abs(std::sqrt(pw / (double)n) / c.level - 1) < 0.04, "%s: rms %.3f", id.c_str(), std::sqrt(pw / (double)n));
        CHECK(peak < 0.9 && peak > 0.4, "%s: peak %.3f", id.c_str(), peak);
        CHECK(gap == 0, "%s: symbol 1 of a standard frame, %g", id.c_str(), gap);

        std::vector<cf32> turned = iq;
        for (cf32& z : turned) z *= std::polar(0.037f, 2.1f);
        got.clear();
        res = receive(turned, c.mis, c.assume, 0.01f, got);
        CHECK(res.ok && same(got, sent), "%s with a gain and a phase", id.c_str());

        const double n0 = std::pow(10.0, -(snr[q][r] + (w == 0 ? 3 : 0)) / 10);   // for a cell of power 1, which has gain^2 per sample and nu times that in the FFT
        dect2::normal_distribution<float> noise(0.f, g.cellGain() * (float)std::sqrt(n0 * p.nu / 2));
        for (cf32& z : iq) { const float re = noise(rng); z += cf32(re, noise(rng)); }
        got.clear();
        res = receive(iq, c.mis, c.assume, (float)n0, got);
        CHECK(res.ok && same(got, sent), "%s with noise: lost %d MIS, %d TIS, %d blocks", id.c_str(), res.mis, res.tis, res.blocks);
    }
    CHECK(kinds == 72, "%d kinds", kinds);
}

static void openPoints() {
    std::vector<Assumptions> v(13);
    v[0].tisFirst = true; v[1].cellsByCarrier = true; v[2].blocksAcrossBits = true; v[3].dataFillsStandardFrame = true;
    v[4].scrambleData = Assumptions::Scramble::PerFrame; v[5].scrambleData = Assumptions::Scramble::PerPacket; v[6].scrambleData = Assumptions::Scramble::Off;
    v[7].scrambleSignal = false; v[8].pilotsDescending = true; v[9].tisHalvesMixed = true; v[10].syncInEveryFrame = true; v[11].syncAmplitude = 1.4f;
    v[12].crcSignal = Assumptions::Crc::Zero;
    for (const Assumptions& a : v) {
        GenConfig c;
        c.mis.mode = Mode::B; c.mis.width = Width::k5; c.mis.qam = 6; c.mis.tis16 = true; c.mis.rate34 = true;
        c.tis = kTis; c.assume = a;
        const DataCoding d = dataCoding(c.mis);
        const std::vector<Packet> sent = {randomPacket(d.packetBytes, a.crcData), randomPacket(d.packetBytes, a.crcData)};
        NavdatGenerator g(c, listSource(sent));
        const std::vector<cf32> iq = frames(g, framesFor(d));
        std::vector<Packet> got;
        CHECK(receive(iq, c.mis, a, 0.01f, got).ok && same(got, sent), "%s", a.describe().c_str());
        // symbol 1 of the first two frames against the printed sequence
        const ModeParams& p = modeParams(c.mis.mode);
        const auto s = syncSequence(c.mis.mode, c.mis.width);
        const int K = edgeCarrier(c.mis.mode, c.mis.width);
        drm::DrmFft fft(p.nu);
        for (int f = 0; f < 2; f++) {
            std::vector<cf32> x(iq.begin() + f * kFrameLen + p.ng, iq.begin() + f * kFrameLen + p.symLen());
            fft.forward(x.data());
            float worst = 0;
            const float amp = f == 0 || a.syncInEveryFrame ? a.syncAmplitude : 0.f;
            for (int k = -K; k <= K; k++) worst = std::max(worst, std::abs(x[(size_t)(k < 0 ? k + p.nu : k)] / (g.cellGain() * (float)p.nu) - amp * (float)s[(size_t)(k + K)]));
            CHECK(worst < 1e-3f, "symbol 1 of frame %d off by %g (%s)", f, worst, a.describe().c_str());
        }
    }
    // The codes are systematic, so without the scrambler the first cells show the first bits of the packet: 0xB1 in 4-QAM is 10 11 00 01
    GenConfig c;
    c.assume.scrambleData = Assumptions::Scramble::Off;
    c.superFrame = 1;
    Packet pk((size_t)dataCoding(c.mis).packetBytes, 0);
    pk[0] = 0xB1;
    std::vector<Packet> bad = {Packet(5, 0), pk};                            // a packet of a wrong length goes out as filler
    NavdatGenerator g(c, listSource(bad));
    const std::vector<cf32> iq = frames(g, 2);
    const auto lay = makeLayout(c.mis.mode, c.mis.width, c.assume);
    const ModeParams& p = modeParams(c.mis.mode);
    drm::DrmFft fft(p.nu);
    static const uint8_t want[2][8] = {{1, 1, 1, 1, 1, 1, 1, 1}, {1, 0, 1, 1, 0, 0, 0, 1}};
    for (int f = 0; f < 2; f++) for (size_t i = 0; i < 4; i++) {
        const Cell cell = lay->data[i];
        std::vector<cf32> x(iq.begin() + f * kFrameLen + (cell.sym - 1) * p.symLen() + p.ng, iq.begin() + f * kFrameLen + cell.sym * p.symLen());
        fft.forward(x.data());
        const cf32 z = x[(size_t)(cell.k < 0 ? cell.k + p.nu : cell.k)];
        CHECK((z.real() < 0) == want[f][2 * i] && (z.imag() < 0) == want[f][2 * i + 1], "bit order, frame %d cell %zu", f, i);
    }
}

// generate() at other rates, in blocks of any size, brought back to 12 kHz by taking every n-th sample
static void otherRates() {
    for (int up : {1, 4, 20, 100}) {
        GenConfig c;
        c.mis.qam = 6; c.mis.rate34 = true; c.tis = kTis; c.rate = kRate * up;
        const DataCoding d = dataCoding(c.mis);
        const std::vector<Packet> sent = {randomPacket(d.packetBytes, c.assume.crcData), randomPacket(d.packetBytes, c.assume.crcData)};
        NavdatGenerator one(c, listSource(sent)), two(c, listSource(sent));
        const size_t n = 6 * (size_t)kFrameLen * (size_t)up;
        std::vector<cf32> x(n), y(n), low;
        one.generate(x.data(), n);
        for (size_t at = 0, m = 1; at < n; at += m, m = m * 3 % 70001) { m = std::min(m, n - at); two.generate(&y[at], m); }
        CHECK(x == y, "%d times 12 kHz: blocks change the signal", up);
        for (size_t i = 0; i < n; i += (size_t)up) low.push_back(x[i]);
        std::vector<Packet> got;
        const Result res = receive(low, c.mis, c.assume, 0.01f, got);
        CHECK(res.ok && same(got, sent), "%d times 12 kHz", up);
        CHECK(res.pilotError < 0.03f, "%d times 12 kHz: pilots off by %.3f", up, res.pilotError);
    }
    // a radio's rate that is no multiple, and back
    GenConfig c;
    c.tis = kTis; c.rate = 2.5e6;
    const std::vector<Packet> sent = {randomPacket(dataCoding(c.mis).packetBytes, c.assume.crcData)};
    NavdatGenerator g(c, listSource(sent));
    std::vector<cf32> x(3000000), low;
    g.generate(x.data(), x.size());
    ExactResampler down;
    down.configure(c.rate, kRate);
    down.process(x.data(), x.size(), low);
    std::vector<Packet> got;
    CHECK(receive(low, c.mis, c.assume, 0.01f, got).ok && same(got, sent), "2.5 MHz");
}

// Power spectrum at 120 kHz against the emission mask of 10 kHz (Figure 18), and the share of the power inside the nominal width
static void spectrum() {
    for (int mo = 0; mo < 3; mo++) for (int w = 0; w < 4; w++) {
        GenConfig c;
        c.mis.mode = (Mode)mo; c.mis.width = (Width)w; c.tis = kTis; c.rate = 120000;
        const int bytes = dataCoding(c.mis).packetBytes;
        NavdatGenerator g(c, [&] { return randomPacket(bytes, Assumptions::Crc::OnesInverted); });
        const int N = 1200;                                                  // 100 Hz
        std::vector<cf32> x((size_t)N * 400);
        g.generate(x.data(), x.size());
        std::vector<float> win((size_t)N);
        for (int i = 0; i < N; i++) win[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * M_PI * i / N));
        std::vector<double> ps((size_t)N, 0);
        drm::DrmFft fft(N);
        for (size_t at = 0; at + (size_t)N <= x.size(); at += (size_t)N / 2) {
            std::vector<cf32> b(x.begin() + (ptrdiff_t)at, x.begin() + (ptrdiff_t)at + N);
            for (int i = 0; i < N; i++) b[(size_t)i] *= win[(size_t)i];
            fft.forward(b.data());
            for (int i = 0; i < N; i++) ps[(size_t)i] += std::norm(b[(size_t)i]);
        }
        const double half = 500.0 * widthKhz((Width)w);
        double in = 0, all = 0, margin = 1e9;
        for (int i = 0; i < N; i++) { const double f = std::abs(i < N / 2 ? i : i - N) * 100.0; all += ps[(size_t)i]; if (f <= half) in += ps[(size_t)i]; }
        const double ref = in / (2 * half / 100);
        for (int i = 0; i < N; i++) {
            const double f = std::abs(i < N / 2 ? i : i - N) * 100.0;
            if (f < 5300) continue;
            const double mask = f >= 29800 ? -50 : -30 - 20 * std::log(f / 5300) / std::log(29800.0 / 5300);
            margin = std::min(margin, mask - 10 * std::log10(ps[(size_t)i] / ref + 1e-12));
        }
        printf("%c %2d kHz: %.2f %% of the power inside, %.1f dB below the mask\n", modeParams(c.mis.mode).name, widthKhz((Width)w), 100 * in / all, margin);
        CHECK(in / all > 0.985, "%s: power outside", name(c.mis).c_str());
        CHECK(margin > 0, "%s: over the mask by %.1f dB", name(c.mis).c_str(), -margin);
    }
}

int main() {
    everyKind();
    openPoints();
    otherRates();
    spectrum();
    return testSummary("navdat_gen");
}
