// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 OnAir contributors

#pragma once
#include "dect2/mesh/mesh_lora.h"
#include <algorithm>
#include <array>
#include <vector>
#include <cmath>
#include <functional>

namespace dect2::rclink {

// LR1121, ExpressLRS 3.5/4.1: 16 preamble bits, two sync bytes,
// 300 kbit/s FSK, 100 kHz deviation. Share the hop filter with FLRC.
struct ElrsFsk {
    lora::ChanBuf samples;
    int64_t next = 0;

    // LR1121 user manual 8.4.3.4 and 8.5.6. DcFree 0x01 selects
    // SX126x-compatible whitening on both bands, seed 0x0100.
    static void dewhiten(uint8_t* p, size_t length) {
        unsigned state = 0x100;
        for (size_t i = 0; i < length; ++i) {
            for (int bit = 7; bit >= 0; --bit) {
                p[i] ^= (state & 1) << bit;
                const unsigned feedback = (state ^ (state >> 5)) & 1;
                state = (state >> 1) | (feedback << 8);
            }
        }
    }

    // ExpressLRS FEC.cpp: two groups of eight Hamming(7,4) words.
    // Syndrome columns for data bits 0..3 are 7,6,5,3.
    static void unpack(const uint8_t* encoded, uint8_t* payload) {
        constexpr uint8_t parity[] = {7, 6, 5, 3};
        constexpr uint8_t correct[] = {0, 0, 0, 8, 0, 4, 2, 1};
        for (int i = 0; i < 16; ++i) {
            unsigned word = 0;
            for (int j = 0; j < 7; ++j)
                word |= ((encoded[2 * j + i / 8] >> (i % 8)) & 1) << j;
            unsigned syndrome = word >> 4;
            for (int j = 0; j < 4; ++j) if (word & (1 << j)) syndrome ^= parity[j];
            const unsigned nibble = (word & 15) ^ correct[syndrome];
            payload[i / 2] |= nibble << (4 * (i % 2));
        }
    }

    struct Frame {
        std::array<uint8_t, 13> bytes{};
        uint8_t uid4 = 0, uid5 = 0;
        double startSample = 0;
        double cfo = 0;
        float snr = 0;
    };

    static float energy(const cf32* x, int n) {
        float sum = 0;
        for (int i = 0; i < n; ++i) sum += std::norm(x[i]);
        return sum;
    }

    static bool demod(const cf32* x, int n, double rate, bool ism, Frame& out) {
        const double sps = rate / 300000;
        const int length = ism ? 14 : 13;
        std::vector<float> phase(n);
        // Auto also sees LoRa and FLRC bursts. Only integrate the
        // payload phase after the 16-symbol GFSK preamble passes.
        int have = 1;
        auto extend = [&](int end) {
            for (; have < end; ++have)
                phase[have] = phase[have - 1] + std::arg(x[have] * std::conj(x[have - 1]));
        };
        auto at = [&](double pos) {
            const int i = (int)pos;
            return phase[i] + (phase[i + 1] - phase[i]) * (float)(pos - i);
        };
        // Fit the alternating preamble to obtain clock phase and carrier
        // error. The following 16 bits vary with the link.
        // Anchor the first symbol to the rising edge. An alternating
        // prefix in the sync word would otherwise shift timing by whole bits.
        const float level = energy(x + n / 3, n / 3) / (n / 3);
        int edge = 0;
        while (edge < 12 * sps && std::norm(x[edge]) < level * 0.45f) ++edge;
        double start = 0;
        float best = 0, offset = 0;
        const int bits = 32 + 8 * length;
        const double end = std::min(n - 1 - bits * sps, edge + 0.5 * sps);
        extend(std::min(n, (int)(end + 16 * sps) + 2));
        for (double t = std::max(0., edge - 0.5 * sps); t < end; t += 0.25) {
            float mean = 0, alternating = 0, power = 0;
            float last = at(t);
            for (int i = 0; i < 16; ++i) {
                const float pos = at(t + (i + 1) * sps);
                const float value = pos - last;
                last = pos;
                mean += value;
                alternating += i % 2 ? -value : value;
                power += value * value;
            }
            mean /= 16;
            if (std::fabs(mean) > 1.4f || std::fabs(alternating) < 16) continue;
            const float score = alternating * alternating / std::max(1.f, 16 * (power - 16 * mean * mean));
            const float quality = score * std::min(1.f, std::fabs(alternating) / 32.f);
            if (quality > best) {
                start = t;
                best = quality;
                offset = mean;
            }
        }
        if (best < 0.78f) return false;
        extend(n);
        out.startSample = start;
        out.cfo = offset * 300000 / (2 * M_PI);
        uint8_t data[16]{};
        for (int i = 16; i < bits; ++i) {
            const float delta = at(start + (i + 1) * sps) - at(start + i * sps);
            if (delta > offset) data[i / 8 - 2] |= 128 >> (i % 8);
        }
        out.uid5 = data[0];
        out.uid4 = data[1];
        dewhiten(data + 2, length);
        if (ism) unpack(data + 2, out.bytes.data());
        else std::copy_n(data + 2, length, out.bytes.begin());
        return true;
    }

    static bool detect(const cf32* x, int block, int need, double rate, bool ism, Frame& frame) {
        const float noise = std::max(1e-15f, energy(x, block));
        const float signal = energy(x + 2 * block, block);
        if (signal < 4 * noise || energy(x + 3 * block, block) < 4 * noise) return false;
        if (!demod(x, need, rate, ism, frame)) return false;
        frame.snr = 10 * std::log10(signal / noise - 1);
        return true;
    }

    void feed(const lora::Channelizer& filter, const std::function<void(const Frame&)>& receive) {
        const size_t count = filter.lastOutCount();
        if (!count) return;
        samples.append(filter.lastOut(), count);
        const double sps = filter.outRate() / 300000;
        const int block = (int)std::round(4 * sps);
        const int need = (int)std::ceil(144 * sps) + 3 * block + 2;
        while (next + need <= samples.end()) {
            const cf32* x = samples.at(next);
            next += block;
            Frame frame;
            if (!detect(x, block, need, filter.outRate(), true, frame)) continue;
            frame.startSample += next - block;
            receive(frame);
            next += (int)(125 * sps);
        }
        samples.trim(next);
    }
};

} // namespace dect2::rclink
