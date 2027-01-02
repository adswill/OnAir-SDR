// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/wbhf/wbhf_gen.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/fir_dot.h"
#include "dect2/dsp/rrc.h"
#include <algorithm>
#include <cmath>

namespace dect2::wbhf {
namespace {

bool valid(const GenConfig& c) {
    return bandwidth(c.mode.kHz) && c.tlcBlocks >= 0 && c.tlcBlocks <= 255 && c.superFrames >= 1 && c.superFrames <= 32 && (!c.shortFixed || c.superFrames == 1);
}

}   // namespace

void preambleSymbol(const Bandwidth& b, const std::array<uint8_t, 256>& pn, int dibit, std::vector<uint8_t>& out) {
    // above 24 kHz the symbol is longer than the 256 entries: they start over (UNCERTAIN 2 of wbhf_tables.h)
    for (int i = 0; i < b.preambleChips; i++) out.push_back((uint8_t)((pn[(size_t)i & 255] + kPreambleWalsh[dibit & 3][i & 3]) & 7));
}

void preamble(const GenConfig& c, std::vector<uint8_t>& out) {
    if (!valid(c)) return;
    const Bandwidth& b = *bandwidth(c.mode.kHz);
    for (int n = 0; n < c.tlcBlocks; n++)
        for (int i = 0; i < b.preambleChips; i++) out.push_back(tlcSymbol(i));
    for (int count = c.superFrames - 1; count >= 0; count--) {
        if (c.shortFixed) preambleSymbol(b, fixedPn(), kFixedDibitSingle, out);
        else for (int d : kFixedDibits) preambleSymbol(b, fixedPn(), d, out);
        for (int d : countDibits(count)) preambleSymbol(b, countPn(), d, out);
        for (int d : widDibits(c.mode.wid, c.mode.len, c.mode.k)) preambleSymbol(b, widPn(), d, out);
    }
}

size_t preambleSymbols(const GenConfig& c) {
    if (!valid(c)) return 0;
    return (size_t)(c.tlcBlocks + c.superFrames * ((c.shortFixed ? 1 : 9) + 4 + 5)) * (size_t)bandwidth(c.mode.kHz)->preambleChips;
}

std::vector<cf32> symbols(const GenConfig& c, std::span<const uint8_t> message) {
    std::vector<cf32> out;
    BlockCodec codec;
    if (!valid(c) || !codec.configure(c.mode)) return out;
    std::vector<uint8_t> bytes(message.begin(), message.end()), pre;
    if (c.eom) for (int s = 24; s >= 0; s -= 8) bytes.push_back((uint8_t)(kEom >> s));
    const size_t block = codec.inputBytes(), blocks = (bytes.size() + block - 1) / block;
    bytes.resize(blocks * block, 0);

    const Waveform& w = codec.waveformRow();
    const size_t u = (size_t)codec.unitSymbols(), frames = (size_t)codec.units();
    preamble(c, pre);
    out.reserve(pre.size() + (size_t)w.k + blocks * frames * (u + (size_t)w.k));
    const auto psk = constellation(Mod::Psk8);
    for (uint8_t s : pre) out.push_back(psk[s]);
    if (w.mod == Mod::Walsh) {
        for (size_t b = 0; b < blocks; b++) codec.encode(&bytes[b * block], out);
        return out;
    }
    const auto plain = miniProbe(w.k, false, c.tables), marked = miniProbe(w.k, true, c.tables);
    const size_t period = (size_t)interleaver(c.mode.kHz, c.mode.wid, Intl::Long)->frames;   // whatever interleaver is used
    out.insert(out.end(), plain.begin(), plain.end());
    std::vector<cf32> data;
    for (size_t b = 0; b < blocks; b++) {
        data.clear();
        codec.encode(&bytes[b * block], data);
        for (size_t f = 0; f < frames; f++) {
            const auto from = data.begin() + (std::ptrdiff_t)(f * u);
            out.insert(out.end(), from, from + (std::ptrdiff_t)u);
            const auto& p = (b * frames + f) % period == period - 2 ? marked : plain;   // after the second-to-last data block
            out.insert(out.end(), p.begin(), p.end());
        }
    }
    return out;
}

bool Modulator::configure(int kHz, double rate, std::optional<double> centreHz) {
    const Bandwidth* b = bandwidth(kHz);
    if (!b) return false;
    const double centre = centreHz.value_or(b->subCarrierHz);
    if (!(rate > 0) || std::fabs(centre) + spanHz(kHz) / 2 > rate / 2) return false;
    step_ = b->symbolRate / rate;
    bank_.clear();
    for (int p = 0; p <= kPhases; p++) {
        float h[kTaps];
        for (int k = 0; k < kTaps; k++) h[k] = (float)dsp::rrc((double)p / kPhases + kDelay - 1 - k, 0.35);   // line_[k] is symbol k, the output just after symbol kDelay - 1
        const auto d = firDoubleTaps(h, kTaps);
        bank_.insert(bank_.end(), d.begin(), d.end());
    }
    mix_ = centre != 0;
    mixer_.set(2 * math::kPi * centre / rate);
    mixer_.ph = 0;
    line_.assign((size_t)kTaps - 1, cf32());
    frac_ = 0;
    return true;
}

void Modulator::process(const cf32* sym, size_t n, std::vector<cf32>& out) {
    line_.insert(line_.end(), sym, sym + n);
    const size_t start = out.size();
    size_t at = 0;
    out.reserve(start + (size_t)((double)n / step_) + 2);
    while (at + (size_t)kTaps <= line_.size()) {
        const double x = frac_ * kPhases;
        const int p = std::min((int)x, kPhases - 1);
        const float f = (float)(x - p);
        const float* h = &bank_[(size_t)(p * 2 * kTaps)];
        const cf32 a = firDot(h, &line_[at], kTaps), b = firDot(h + 2 * kTaps, &line_[at], kTaps);
        out.push_back(a + (b - a) * f);
        frac_ += step_;
        while (frac_ >= 1) { frac_ -= 1; at++; }
    }
    line_.erase(line_.begin(), line_.begin() + (std::ptrdiff_t)std::min(at, line_.size()));
    if (mix_) mixer_.mix(out.data() + start, out.size() - start, out.data() + start);
}

void Modulator::flush(std::vector<cf32>& out) {
    const std::vector<cf32> tail((size_t)kTaps, cf32());
    process(tail.data(), tail.size(), out);
    line_.assign((size_t)kTaps - 1, cf32());
    frac_ = 0;
}

std::vector<cf32> samples(const GenConfig& c, std::span<const uint8_t> message, double rate, std::optional<double> centreHz) {
    std::vector<cf32> out;
    Modulator m;
    const auto s = symbols(c, message);
    if (s.empty() || !m.configure(c.mode.kHz, rate, centreHz)) return out;
    m.process(s.data(), s.size(), out);
    m.flush(out);
    return out;
}

}   // namespace dect2::wbhf
