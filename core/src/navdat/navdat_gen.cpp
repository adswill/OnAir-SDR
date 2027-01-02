// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT modulator (see navdat_gen.h).
#include "dect2/navdat/navdat_gen.h"
#include "dect2/common/mathconst.h"
#include "dect2/drm/drm_fec.h"
#include "dect2/drm/drm_fft.h"
#include "dect2/dsp/exact_resampler.h"
#include <algorithm>
#include <cmath>

namespace dect2::navdat {

namespace {
// Neighbouring symbols fade into each other over this many samples at the start of the guard interval. Hard edges miss the emission mask
// (M.2010-3 Figure 18): about -24 dB at 5.3 kHz where it wants -30.
constexpr int kFade = 16;
constexpr size_t kChunk = 240;         // samples at kRate resampled at a time
}

struct NavdatGenerator::Impl {
    GenConfig c;
    PacketSource source;
    ModeParams mp;
    std::shared_ptr<const Layout> lay;
    DataCoding dc;
    LdpcCode code;
    drm::DrmFft fft;
    float gain = 0.f;
    std::vector<cf32> head, standard;  // the fixed cells of both kinds of frame: ns x nu in the order of the FFT, gain included
    std::vector<cf32> grid;
    float fade[kFade];
    cf32 tail[kFade] = {};             // the end of the last symbol, still to be added
    int inSuper = 0;                   // the next frame's place in the super-frame

    Bits packet, info, coded;
    int packetBlock = 0;               // blocks of `packet` already sent

    std::vector<ExactResampler> stages;
    std::vector<cf32> fr, in, out;     // a frame, and the samples between and after the stages
    size_t frAt = 0, outAt = 0;

    Impl(const GenConfig& cfg, PacketSource s)
        : c(cfg), source(std::move(s)), mp(modeParams(cfg.mis.mode)), lay(makeLayout(cfg.mis.mode, cfg.mis.width, cfg.assume)),
          dc(dataCoding(cfg.mis)), code(dc.n, dc.k), fft(mp.nu) {
        const size_t cells = (size_t)mp.ns * (size_t)mp.nu;
        gain = c.level / std::sqrt((float)(2 * lay->pilots + kMisCells + kTisCells + dc.n / 2) / (float)(mp.ns - 1));
        head.assign(cells, cf32(0, 0));
        for (int sym = 2; sym <= mp.ns; sym++) for (int k = -lay->K; k <= lay->K; k++)
            if (isPilot(lay->mode, sym, k)) cell(head, sym, k) = cf32(gain * std::sqrt(2.f) * (float)pilotSign(lay->mode, lay->K, sym, k, c.assume), 0);
        standard = head;
        for (int k = -lay->K; k <= lay->K; k++) cell(head, 1, k) = cf32(gain * c.assume.syncAmplitude * (float)lay->sync[(size_t)(k + lay->K)], 0);
        if (c.assume.syncInEveryFrame) std::copy_n(head.begin(), mp.nu, standard.begin());
        map(head, lay->mis, misEncode(c.mis, c.assume), 2);
        map(head, lay->tis, tisEncode(c.tis, c.mis.tis16, c.assume), c.mis.tis16 ? 4 : 2);
        for (int i = 0; i < kFade; i++) fade[i] = (float)(0.5 - 0.5 * std::cos(M_PI * (i + 0.5) / kFade));
        info.resize((size_t)dc.k);
        coded.resize((size_t)(dc.blocks * dc.n));
        // at most four times up in one stage; behind the first one the signal fills a quarter of the band and a short filter will do
        double r = kRate;
        auto stage = [&](double to) { stages.emplace_back(); stages.back().configure(r, to, r == kRate ? 16 : 4); r = to; };
        while (c.rate > 4 * r) stage(4 * r);
        if (c.rate != r) stage(c.rate);
        fr.resize((size_t)kFrameLen);
        frAt = fr.size();
    }

    cf32& cell(std::vector<cf32>& g, int sym, int k) const { return g[(size_t)(sym - 1) * (size_t)mp.nu + (size_t)(k < 0 ? k + mp.nu : k)]; }
    void map(std::vector<cf32>& g, const std::vector<Cell>& cells, const Bits& b, int qam) const {
        for (size_t i = 0; i < cells.size(); i++) cell(g, cells[i].sym, cells[i].k) = gain * drm::qamMap(qam / 2, &b[i * (size_t)qam]);
    }

    void nextPacket() {
        const std::vector<uint8_t> p = source ? source() : std::vector<uint8_t>();
        const size_t n = (size_t)dc.packetBytes;
        packet.assign(8 * n, 1);
        if (p.size() == n) for (size_t i = 0; i < packet.size(); i++) packet[i] = (uint8_t)((p[i / 8] >> (7 - i % 8)) & 1);
        packetBlock = 0;
    }

    // The coded bits of a frame. A packet may take part of a frame or several frames, across super-frames too.
    void codeFrame() {
        for (int b = 0; b < dc.blocks; b++) {
            if (packet.empty() || packetBlock == dc.packetBlocks) nextPacket();
            std::copy_n(packet.begin() + (ptrdiff_t)packetBlock * dc.k, dc.k, info.begin());
            if (c.assume.scrambleData != Assumptions::Scramble::Off) scrambleBits(info.data(), info.size(), scrambleStart(dc, b, packetBlock, c.assume));
            code.encode(info.data(), &coded[(size_t)(b * dc.n)]);
            packetBlock++;
        }
    }

    void frame(cf32* o) {
        const bool isHead = inSuper == 0;
        inSuper = (inSuper + 1) % std::max(1, c.superFrame);
        grid = isHead ? head : standard;
        codeFrame();
        const std::vector<Cell>& cells = isHead ? lay->data : lay->dataStd;
        const size_t used = (size_t)dc.n / 2;
        const int qam = 2 * dc.blocks;
        for (size_t i = 0; i < used; i++) {
            uint8_t b[6];
            for (int j = 0; j < qam; j++) b[j] = coded[codedBitIndex(qam, used, i, j, c.assume)];
            cell(grid, cells[i].sym, cells[i].k) = gain * drm::qamMap(dc.blocks, b);
        }
        for (int s = 0; s < mp.ns; s++, o += mp.symLen()) {
            cf32* x = &grid[(size_t)s * (size_t)mp.nu];
            fft.inverse(x);
            std::copy_n(x + mp.nu - mp.ng, mp.ng, o);
            std::copy_n(x, mp.nu, o + mp.ng);
            for (int i = 0; i < kFade; i++) {
                o[i] = o[i] * fade[i] + tail[i];
                tail[i] = x[i] * (1.f - fade[i]);
            }
        }
    }

    void refill() {
        if (frAt == fr.size()) { frame(fr.data()); frAt = 0; }
        out.assign(fr.begin() + (ptrdiff_t)frAt, fr.begin() + (ptrdiff_t)(frAt + kChunk));
        frAt += kChunk;
        for (ExactResampler& r : stages) { in.swap(out); out.clear(); r.process(in.data(), in.size(), out); }
        outAt = 0;
    }
};

NavdatGenerator::NavdatGenerator(const GenConfig& c, PacketSource source) : p_(std::make_unique<Impl>(c, std::move(source))) {}
NavdatGenerator::~NavdatGenerator() = default;
void NavdatGenerator::frame(cf32* out) { p_->frame(out); }
const DataCoding& NavdatGenerator::coding() const { return p_->dc; }
float NavdatGenerator::cellGain() const { return p_->gain; }

void NavdatGenerator::generate(cf32* out, size_t n) {
    while (n > 0) {
        if (p_->outAt == p_->out.size()) { p_->refill(); continue; }
        const size_t m = std::min(n, p_->out.size() - p_->outAt);
        out = std::copy_n(p_->out.begin() + (ptrdiff_t)p_->outAt, m, out);
        p_->outAt += m;
        n -= m;
    }
}

} // namespace dect2::navdat
