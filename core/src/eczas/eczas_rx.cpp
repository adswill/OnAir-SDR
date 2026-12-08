// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// e-CzasPL frame reader (see eczas_rx.h).
//
// Every input value is tried as the sampling instant of the last bit of a frame, so the 96 bits lie ten values apart behind it. The frame starts
// with 0x5555 and the packet header starts with the bits 01, which makes 18 alternating bits, 0 first: that pattern is correlated, and a peak of
// the correlation fixes the bit timing. The pattern repeats every two bits, so a peak can also appear two bits early or late; the peaks close to
// each other form a group, and the best frame of the group is taken (a good check byte first, then right sync bits, then the cleaner pattern).
#include "dect2/eczas/eczas_rx.h"
#include <algorithm>
#include <cmath>
#include <complex>

namespace dect2::eczas {
namespace {

constexpr int kPatternBits = 18;
constexpr int kSyncBits = 16;
constexpr float kMinAmplitude = 0.3f;     // of the nominal keying; noise alone and a bare carrier stay well below
constexpr float kMinCorrelation = 0.7f;   // normalised correlation with the pattern
constexpr float kMinEye = 0.2f;           // each pattern bit must be on its side by this much of the amplitude
constexpr int kGroupSamples = 8 * kSamplesPerBit;

constexpr float expected(int bit) { return (bit & 1) ? 1.f : -1.f; }
constexpr int64_t sampleOfBit(int64_t lastBit, int bit) { return lastBit - (int64_t)(kFrameBits - 1 - bit) * kSamplesPerBit; }

} // namespace

void EczasFrameReader::reset() {
    ring_.fill(0.f);
    count_ = 0;
    amp1_ = amp2_ = off1_ = 0;
    best_ = Candidate();
    queue_.clear();
    stats_ = EczasRxStats();
}

bool EczasFrameReader::pop(EczasRxPacket& out) {
    if (queue_.empty()) return false;
    out = queue_.front();
    queue_.pop_front();
    return true;
}

// Half the distance between the means of the one bits and the zero bits of the pattern; offset: their midpoint (a left-over frequency error in
// the step detector, a phase error in the state detector). The step into bit 0 depends on what was sent before the frame, so it is left out.
float EczasFrameReader::syncAmplitude(int64_t lastBit, float& offset) const {
    float sum[2] = {0, 0};
    int n[2] = {0, 0};
    for (int k = det_ == Detector::Step ? 1 : 0; k < kPatternBits; k++) {
        sum[k & 1] += at(sampleOfBit(lastBit, k));
        n[k & 1]++;
    }
    const float zero = sum[0] / (float)n[0], one = sum[1] / (float)n[1];
    offset = 0.5f * (one + zero);
    return 0.5f * (one - zero);
}

void EczasFrameReader::feed(float value) {
    ring_[(size_t)(count_ & (kRing - 1))] = std::isfinite(value) ? value : 0.f;
    const int64_t now = count_++;
    float offset = 0;
    const float amp = now >= (int64_t)(kFrameBits - 1) * kSamplesPerBit ? syncAmplitude(now, offset) : 0.f;
    if (amp1_ >= kMinAmplitude && amp1_ >= amp2_ && amp1_ > amp) {   // the value before this one was a peak
        const float curve = amp2_ - 2 * amp1_ + amp;
        const double fraction = curve < 0 ? std::clamp(0.5 * (amp2_ - amp) / curve, -0.5, 0.5) : 0.0;
        consider(now - 1, amp1_, off1_, fraction);
    }
    amp2_ = amp1_;
    amp1_ = amp;
    off1_ = offset;
    if (best_.rank >= 0 && now - best_.since > kGroupSamples) finishGroup();
}

void EczasFrameReader::consider(int64_t lastBit, float amplitude, float offset, double fraction) {
    float energy = 0, scatter = 0, eye = 1e9f;
    int used = 0;
    for (int k = det_ == Detector::Step ? 1 : 0; k < kPatternBits; k++, used++) {
        const float v = at(sampleOfBit(lastBit, k)) - offset;
        const float err = v - amplitude * expected(k);
        energy += v * v;
        scatter += err * err;
        eye = std::min(eye, v * expected(k));
    }
    const float correlation = amplitude * std::sqrt((float)used / std::max(energy, 1e-12f));
    if (correlation < kMinCorrelation) return;

    Candidate c;
    c.pkt.bit0Sample = (double)sampleOfBit(lastBit, 0) + fraction;
    c.pkt.syncQuality = std::min(99.f, amplitude / std::sqrt(scatter / (float)used + 1e-6f));
    c.rank = 0;
    if (eye > kMinEye * amplitude) {
        uint8_t* f = c.pkt.frame;
        f[0] = (uint8_t)(kSyncWord >> 8);
        f[1] = (uint8_t)(kSyncWord & 0xFF);
        auto value = [&](int k) { return at(sampleOfBit(lastBit, k)) - offset; };
        auto put = [&](int k, int bit) { f[k / 8] |= (uint8_t)(bit << (7 - k % 8)); };
        if (det_ == Detector::State) {
            for (int k = kSyncBits; k < kFrameBits; k++) put(k, value(k) > 0);
        } else {
            // two keying states, a value says how the state changed: the most likely state sequence, from state 1 (the last sync bit)
            constexpr int kData = kFrameBits - kSyncBits;
            float cost[2] = {1e9f, 0.f};
            uint8_t from[kData][2];
            for (int i = 0; i < kData; i++) {
                const float v = value(kSyncBits + i);
                float next[2];
                for (int s = 0; s < 2; s++) {
                    const float e0 = v - amplitude * (float)s, e1 = v - amplitude * (float)(s - 1);
                    const float c0 = cost[0] + e0 * e0, c1 = cost[1] + e1 * e1;
                    from[i][s] = c1 < c0;
                    next[s] = std::min(c0, c1);
                }
                cost[0] = next[0];
                cost[1] = next[1];
            }
            int s = cost[1] < cost[0];
            for (int i = kData - 1; i >= 0; i--) {
                put(kSyncBits + i, s);
                s = from[i][s];
            }
        }
        c.rank = decodeTimeFrame(f, c.pkt.time) ? 2 : 1;
    }
    if (best_.rank < 0) {
        c.since = lastBit;
        best_ = c;
    } else if (c.rank > best_.rank || (c.rank == best_.rank && c.pkt.syncQuality > best_.pkt.syncQuality)) {
        c.since = best_.since;
        best_ = c;
    }
}

void EczasFrameReader::finishGroup() {
    stats_.syncs++;
    if (best_.rank == 0) {
        stats_.falseSync++;
    } else {
        stats_.frames++;
        const DecodeStatus st = best_.pkt.time.status;
        if (st == DecodeStatus::CrcOk) stats_.crcOk++;
        else if (st == DecodeStatus::BadCrc) stats_.crcBad++;
        else stats_.otherType++;
        queue_.push_back(best_.pkt);
    }
    best_ = Candidate();
}

namespace {

using cd = std::complex<double>;

// mean over [i - half, i + half], cut at the ends: no delay
std::vector<cd> centredMean(const std::vector<cd>& x, size_t half) {
    std::vector<cd> sum(x.size() + 1), out(x.size());
    for (size_t i = 0; i < x.size(); i++) sum[i + 1] = sum[i] + x[i];
    for (size_t i = 0; i < x.size(); i++) {
        const size_t a = i > half ? i - half : 0, b = std::min(x.size(), i + half + 1);
        out[i] = (sum[b] - sum[a]) / (double)(b - a);
    }
    return out;
}

} // namespace

std::vector<EczasRxPacket> decodeRecording(const float* audio, size_t n, double rateHz, double toneHz) {
    std::vector<EczasRxPacket> out;
    if (!audio || !(rateHz >= 4 * kSymbolRateHz) || !std::isfinite(toneHz)) return out;
    constexpr double kTwoPi = 6.283185307179586;
    constexpr double kKeyingRad = kTwoPi / 10;              // 36 degrees between the two keying states (GUM)
    constexpr size_t kRefHalf = (size_t)kSymbolRateHz / 2;  // the phase reference is the mean over one second

    // the tone to 0 Hz, averaged down to the symbol sample rate
    std::vector<cd> z;
    cd acc = 0;
    size_t inBin = 0;
    for (size_t i = 0; i < n; i++) {
        const double v = std::isfinite(audio[i]) ? audio[i] : 0.f;
        acc += v * std::polar(1.0, -kTwoPi * std::fmod(toneHz * (double)i / rateHz, 1.0));
        inBin++;
        if ((double)(i + 1) >= (double)(z.size() + 1) * rateHz / kSymbolRateHz) {
            z.push_back(acc / (double)inBin);
            acc = 0;
            inBin = 0;
        }
    }
    if (z.size() < (size_t)kFrameBits * kSamplesPerBit) return out;

    // what is left of the carrier frequency, from the mean turn between neighbours of the filtered signal
    std::vector<cd> y;
    for (int pass = 0; pass < 3; pass++) {
        y = centredMean(z, kSamplesPerBit / 2);
        cd turn = 0;
        for (size_t i = 1; i < y.size(); i++) turn += y[i] * std::conj(y[i - 1]);
        const double step = std::arg(turn);
        for (size_t i = 0; i < z.size(); i++) z[i] *= std::polar(1.0, -std::fmod(step * (double)i, kTwoPi));
    }
    y = centredMean(z, kSamplesPerBit / 2);
    const std::vector<cd> ref = centredMean(y, kRefHalf);

    EczasFrameReader step(Detector::Step), state(Detector::State);
    auto take = [&out](EczasFrameReader& r) {
        EczasRxPacket p;
        while (r.pop(p)) {
            auto same = std::find_if(out.begin(), out.end(), [&](const EczasRxPacket& q) {
                return std::fabs(q.bit0Sample - p.bit0Sample) < (double)(kFrameBits * kSamplesPerBit);
            });
            if (same == out.end()) out.push_back(p);
            else if (p.time.status == DecodeStatus::CrcOk && same->time.status != DecodeStatus::CrcOk) *same = p;
        }
    };
    const size_t tail = 2 * kGroupSamples;   // lets the readers close the last group
    for (size_t i = 0; i < y.size() + tail; i++) {
        float dStep = 0, dState = 0;
        if (i < y.size()) {
            if (i >= (size_t)kSamplesPerBit) dStep = (float)(std::arg(y[i] * std::conj(y[i - kSamplesPerBit])) / kKeyingRad);
            dState = (float)(std::arg(y[i] * std::conj(ref[i])) / (0.5 * kKeyingRad));
        }
        step.feed(dStep);
        state.feed(dState);
        take(step);
        take(state);
    }
    std::sort(out.begin(), out.end(), [](const EczasRxPacket& a, const EczasRxPacket& b) { return a.bit0Sample < b.bit0Sample; });
    return out;
}

} // namespace dect2::eczas
