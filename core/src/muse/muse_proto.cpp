// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/muse/muse_proto.h"
#include <algorithm>
#include <cmath>

namespace dect2::muse {
namespace {

// Extended Hamming (8,4), bit 0 = d1 ... bit 3 = d4, bits 4..7 = p1..p4
unsigned hamming(unsigned d) {
    const unsigned d1 = d & 1, d2 = (d >> 1) & 1, d3 = (d >> 2) & 1, d4 = (d >> 3) & 1;
    return d | (d1 ^ d2 ^ d3) << 4 | (d2 ^ d3 ^ d4) << 5 | (d1 ^ d2 ^ d4) << 6 | (d1 ^ d3 ^ d4) << 7;
}

// The data nibble of a received byte with at most one wrong bit, else -1
int hammingDecode(unsigned w) {
    for (unsigned d = 0; d < 16; d++) {
        const unsigned diff = hamming(d) ^ w;
        if ((diff & (diff - 1)) == 0) return (int)d;
    }
    return -1;
}

float* controlSample(float* frame, int field, int group, int i) {
    return frame + (kControlRow[field] + group / 5) * kCols + kControlCol + (group % 5) * 16 + i;
}

} // namespace

void writeControl(float* frame, int field, const Control& c) {
    uint32_t bits = 0;   // bit n-1 of the word is control bit n
    auto put = [&](int first, int count, int v) {
        if (v > 0) bits |= (uint32_t)(v & ((1 << count) - 1)) << (first - 1);
    };
    put(1, 1, c.yPhase); put(2, 4, c.hVector); put(6, 3, c.vVector); put(9, 1, c.yFramePhase); put(10, 1, c.cFramePhase);
    put(14, 1, c.sensitivity); put(15, 1, c.edgeOff); put(16, 3, c.motion); put(24, 1, c.still);
    for (int g = 0; g < 25; g++) {
        const unsigned w = g < 24 ? hamming((bits >> (4 * (g % 8))) & 15) : 0;
        for (int b = 0; b < 8; b++) {
            const float v = (w >> b) & 1 ? 239.0f : 16.0f;
            *controlSample(frame, field, g, 2 * b) = v;
            *controlSample(frame, field, g, 2 * b + 1) = v;
        }
    }
}

Control readControl(const float* frame, int field) {
    int copy[3][8];
    for (int g = 0; g < 24; g++) {
        unsigned w = 0;
        for (int b = 0; b < 8; b++) {
            float sum = 0;
            for (int i = 0; i < 2; i++) sum += std::clamp(*controlSample(const_cast<float*>(frame), field, g, 2 * b + i), 0.0f, 255.0f);
            if (sum > 256) w |= 1u << b;
        }
        copy[g / 8][g % 8] = hammingDecode(w);
    }
    int nibble[8];
    for (int n = 0; n < 8; n++) {
        const int a = copy[0][n], b = copy[1][n], c = copy[2][n];
        const int good = (a >= 0) + (b >= 0) + (c >= 0);
        int v = -1;
        if (a >= 0 && (a == b || a == c)) v = a;
        else if (b >= 0 && b == c) v = b;
        else if (good == 1) v = a >= 0 ? a : b >= 0 ? b : c;
        else if (good == 2) v = a >= 0 ? a : b;   // they disagree: the earlier one
        nibble[n] = v;
    }
    auto get = [&](int first, int count) {
        int v = 0;
        for (int i = 0; i < count; i++) {
            const int bit = first - 1 + i;
            if (nibble[bit / 4] < 0) return -1;
            v |= ((nibble[bit / 4] >> (bit % 4)) & 1) << i;
        }
        return v;
    };
    Control c;
    c.yPhase = get(1, 1); c.hVector = get(2, 4); c.vVector = get(6, 3); c.yFramePhase = get(9, 1); c.cFramePhase = get(10, 1);
    c.sensitivity = get(14, 1); c.edgeOff = get(15, 1); c.motion = get(16, 3); c.still = get(24, 1);
    return c;
}

float nlDeemphasis(float v) {
    const float x = 2 * (v - 128), ax = std::fabs(x);
    float y;
    if (ax <= 224) y = ax / 2;
    else if (ax <= 512) {
        const float t = (ax - 96.65f) / 483.50f;
        y = 964.23f - 883.43f * std::sqrt(std::max(0.0f, 1 - t * t));
    } else y = 512;
    return 128 + std::copysign(y, x);
}

float nlEmphasis(float v) {
    const float d = v - 128, y = std::min(std::fabs(d), 512.0f);
    float x;
    if (y <= 112) x = 2 * y;
    else {
        const float t = (964.23f - y) / 883.43f;
        x = 96.65f + 483.50f * std::sqrt(std::max(0.0f, 1 - t * t));
    }
    return 128 + std::copysign(x / 2, d);
}

float removeGammaY(float v) {
    const float n = (std::clamp(v, 16.0f, 239.0f) - 16) / 223;
    return 16 + 223 * (0.6f * n * n + 0.4f * n);
}

float applyGammaY(float v) {
    const float m = (std::clamp(v, 16.0f, 239.0f) - 16) / 223;
    return 16 + 223 * (-0.4f + std::sqrt(0.16f + 2.4f * m)) / 1.2f;
}

float removeGammaC(float v) {
    const float d = v - 128, y = std::min(std::fabs(d), 112.0f) / 112;
    float g;
    if (y < 5.0f / 72) g = 0.6f * y;
    else if (y < 47.0f / 264) {
        const float a = -48.0f / 11, b = 67.0f / 33, c = -1.0f / 132 - y;
        g = (-b + std::sqrt(std::max(0.0f, b * b - 4 * a * c))) / (2 * a);
    } else g = (33.0f / 31) * (y - 2.0f / 33);
    return 128 + std::copysign(112 * g, d);
}

float applyGammaC(float v) {
    const float d = v - 128, x = std::min(std::fabs(d), 112.0f) / 112;
    float y;
    if (x < 1.0f / 24) y = x / 0.6f;
    else if (x < 0.125f) y = (-48.0f / 11) * x * x + (67.0f / 33) * x - 1.0f / 132;
    else y = x * 31 / 33 + 2.0f / 33;
    return 128 + std::copysign(112 * y, d);
}

} // namespace dect2::muse
