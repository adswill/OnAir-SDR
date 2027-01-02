// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 OnAir contributors

#pragma once
#include "rc_elrs_fsk.h"
#include "dect2/common/crc.h"
#include <bit>

namespace dect2::rclink {

// SX1280 fixed-length FLRC, ExpressLRS common.cpp and SX1280.cpp.
// The four F/D modes share one air format. Only SYNC announces the rate.
struct ElrsFlrc {
    static constexpr double bitRate = 650000;
    static constexpr int preamble = 32 + 21;
    static constexpr int body = preamble + 32;
    static constexpr int steps = (8 + 3) * 8 + 6;
    static constexpr int length = body + 2 * steps;
    static constexpr int gate = 12; // symbol periods per energy window
    lora::ChanBuf samples;
    int64_t next = 0;

    struct Frame : ElrsFsk::Frame {
        std::array<uint8_t, 4> sync{};
        bool v4 = false;

        bool matchesPrefix(const std::array<uint8_t, 6>& uid) const {
            // ExpressLRS SX1280.cpp swaps these two prefixes for the
            // SX1280 FLRC sync word erratum (datasheet section 16.4).
            uint8_t a = uid[2], b = uid[3];
            if ((a == 0x8c && b == 0x38) || (a == 0x63 && b == 0x0e)) std::swap(a, b);
            return sync[0] == a && sync[1] == b;
        }
    };

    // FLRC uses precoded MSK. Each tone represents the change between
    // adjacent coded bits, XORed with an alternating mask.
    static constexpr int tone(int previous, int bit, int index) {
        return (previous ^ bit ^ (index & 1)) ? -1 : 1;
    }

    static int expected(int i) {
        constexpr unsigned word = 0x1e4d25;
        if (i < 32) return (i & 1) ? 1 : -1;
        const int bit = (word >> (52 - i)) & 1;
        const int prev = i == 32 ? 0 : (word >> (53 - i)) & 1;
        return tone(prev, bit, i);
    }

    // Rate 1/2, K=7, octal 133/171 (newest bit first). Carry the previous
    // coded bit in the trellis so a tone error cannot invert the packet.
    static std::array<uint8_t, 11> decode(const float* soft, int lastSyncBit) {
        constexpr float unreachable = -1e20f;
        std::array<float, 128> scores, updated;
        uint8_t back[steps][128]{};
        scores.fill(unreachable);
        scores[lastSyncBit] = 0;
        for (int i = 0; i < steps; ++i) {
            updated.fill(unreachable);
            for (int state = 0; state < 128; ++state) {
                if (scores[state] == unreachable) continue;
                for (unsigned bit = 0; bit < 2; ++bit) {
                    const unsigned reg = (state >> 1) | (bit << 6);
                    const int a = std::popcount(reg & 0133u) & 1;
                    const int b = std::popcount(reg & 0171u) & 1;
                    const int dest = (reg & 126) | b;
                    const float score = scores[state] + tone(state & 1, a, body) * soft[2 * i]
                                                       + tone(a, b, body + 1) * soft[2 * i + 1];
                    if (score > updated[dest]) {
                        updated[dest] = score;
                        back[i][dest] = (uint8_t)state;
                    }
                }
            }
            scores = updated;
        }
        // Six terminating zeroes force the convolutional state to zero.
        int state = scores[1] > scores[0];
        std::array<uint8_t, 11> data{};
        for (int i = steps - 1; i >= 0; --i) {
            if (i < 88) data[i / 8] |= ((state >> 6) & 1) << (7 - i % 8);
            state = back[i][state];
        }
        return data;
    }

    static bool verify(Frame& frame, const std::array<uint8_t, 11>& data) {
        const uint32_t received = (data[8] << 16) | (data[9] << 8) | data[10];
        auto checksum = [&](uint16_t seed) {
            const auto init = crc::msbBytes<24, 0x5d6dcb>(frame.sync.data(), 4, 0xff0000u | seed);
            return crc::msbBytes<24, 0x5d6dcb>(data.data(), 8, init);
        };
        // In v3 the low sync half is the CRC seed. v4 applies the
        // version to opposite bytes in OtaGetUidSeed and OtaCrcInitializer.
        const uint16_t low = (frame.sync[2] << 8) | frame.sync[3];
        frame.v4 = checksum(low ^ 0x0404) == received;
        if (!frame.v4 && checksum(low) != received) return false;
        frame.uid4 = frame.sync[2];
        frame.uid5 = frame.sync[3] ^ (frame.v4 ? 4 : 3);
        std::copy_n(data.begin(), 8, frame.bytes.begin());
        return true;
    }

    static bool demod(const cf32* x, double sps, Frame& frame) {
        auto at = [&](double pos) {
            const int i = (int)pos;
            return x[i] + (x[i + 1] - x[i]) * (float)(pos - i);
        };
        // A burst starts in the first three windows. Symbols 36..43
        // should still have alternating AGC tones. Check two phases
        // before spending time on a fine preamble search.
        auto alternating = [&](double t) {
            cf32 prev = at(t);
            float sum = 0, power = 0;
            for (int i = 1; i <= 8; ++i) {
                const cf32 sample = at(t + i * sps);
                sum = (sample * std::conj(prev)).imag() - sum;
                power += std::norm(sample);
                prev = sample;
            }
            return std::abs(sum) > 0.52f * power;
        };
        const double agc = 3 * gate * sps;
        if (!alternating(agc) && !alternating(agc - 0.5 * sps)) return false;
        // Correlate the final AGC bits and fixed preamble. The signed
        // quadrature component identifies polarity; phase gives CFO.
        double start = 0;
        float best = 0;
        cf32 rotation{};
        for (double t = 0; t < 3 * gate * sps; t += 0.5) {
            cf32 prev = at(t + 16 * sps);
            cf32 sum{};
            float power = 0;
            for (int i = 16; i < preamble; ++i) {
                const cf32 sample = at(t + (i + 1) * sps);
                sum += sample * std::conj(prev) * (float)expected(i);
                power += std::norm(sample);
                prev = sample;
            }
            const float score = std::abs(sum.imag()) / std::max(power, 1e-15f);
            if (score > best) {
                best = score;
                start = t;
                rotation = sum;
            }
        }
        if (best < 0.75f) return false;
        const float polarity = rotation.imag() < 0 ? -1.f : 1.f;
        frame.startSample = start;
        frame.cfo = std::atan2(-rotation.real() * polarity, std::abs(rotation.imag())) * bitRate / (2 * M_PI);
        rotation = std::conj(rotation) / std::abs(rotation);
        std::array<float, 2 * steps> soft{};
        cf32 prev = at(start + preamble * sps);
        int bit = 1; // final fixed preamble bit
        for (int i = preamble; i < length; ++i) {
            const cf32 sample = at(start + (i + 1) * sps);
            const float value = (sample * std::conj(prev) * rotation).real();
            prev = sample;
            if (i < body) {
                bit ^= (value < 0) ^ (i & 1);
                frame.sync[(i - preamble) / 8] |= bit << (7 - (i - preamble) % 8);
            } else {
                soft[i - body] = value;
            }
        }
        return verify(frame, decode(soft.data(), bit));
    }

    void feed(const lora::Channelizer& filter, const std::function<void(const Frame&)>& receive) {
        const size_t count = filter.lastOutCount();
        if (!count) return;
        samples.append(filter.lastOut(), count);
        const double sps = filter.outRate() / bitRate;
        const int block = (int)std::round(gate * sps);
        const int need = (int)std::ceil((length + 3 * gate) * sps) + 2;
        while (next + need <= samples.end()) {
            const cf32* x = samples.at(next);
            next += block;
            const float noise = std::max(1e-15f, ElrsFsk::energy(x, block));
            const float signal = ElrsFsk::energy(x + 2 * block, block);
            if (signal < 4 * noise || ElrsFsk::energy(x + 3 * block, block) < 4 * noise) continue;
            Frame frame;
            if (!demod(x, sps, frame)) continue;
            frame.startSample += next - block;
            frame.snr = 10 * std::log10(signal / noise - 1);
            receive(frame);
            next += (int)(length * sps);
        }
        samples.trim(next);
    }
};

} // namespace dect2::rclink
