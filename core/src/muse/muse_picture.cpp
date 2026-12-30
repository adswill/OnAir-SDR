// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Picture reconstruction. A field sends every other point of a 748 wide grid (a quincunx).
//  - Moving areas: the missing points come from this field alone, through a diamond-passband half-band filter. Our design:
//    the ideal response sinc((x+y)/2) sinc((x-y)/2) out to |x|+|y| = 5, with a raised cosine window, unit gain.
//  - Still areas (our design, from first principles): when the same field one frame ago was sampled at the other points,
//    its samples are the missing ones. Motion is judged by comparing samples taken at equal points two frames apart
//    (now with two frames ago, one frame ago with three frames ago). The motion vector of the control signal is not used.

#include "dect2/muse/muse_picture.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::muse {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kReach = 5, kPadW = kGridW + 2 * kReach, kPadH = kFieldRows + 2 * kReach;
constexpr float kStillBelow = 7.0f, kMovingAbove = 15.0f;   // mean sample difference, in levels

struct Tap { int offset; float w; };

std::vector<Tap> diamondTaps() {
    auto sinc = [](double x) { return std::fabs(x) < 1e-9 ? 1.0 : std::sin(kPi * x) / (kPi * x); };
    std::vector<Tap> t;
    double sum = 0;
    for (int y = -kReach; y <= kReach; y++)
        for (int x = -kReach; x <= kReach; x++) {
            const int d = std::abs(x) + std::abs(y);
            if (!(d & 1) || d > kReach) continue;
            const double w = sinc((x + y) / 2.0) * sinc((x - y) / 2.0) * (0.5 + 0.5 * std::cos(kPi * d / (kReach + 2.0)));
            t.push_back({y * kPadW + x, (float)w});
            sum += w;
        }
    for (Tap& k : t) k.w = (float)(k.w / sum);
    return t;
}

int mirror(int i, int n) { return i < 0 ? -i : i >= n ? 2 * (n - 1) - i : i; }

float mean(const float* frame, int row, int from, int to) {
    float s = 0;
    for (int c = from; c < to; c++) s += frame[row * kCols + c];
    return s / (float)(to - from);
}

// Both de-emphasis stages and the gamma for the picture columns [from, from + count) of a line
void pictureSpan(const float* line, int from, int count, bool chroma, float* out) {
    float tmp[kLumaN + 6];
    for (int i = -3; i < count + 3; i++) {
        const int c = from + i;
        float v;
        if (i >= 0 && i < count) v = nlDeemphasis(line[c]);
        else if (chroma && i < 0) v = line[c];
        else v = 128;
        tmp[i + 3] = v;
    }
    for (int i = 0; i < count; i++) {
        const float* s = tmp + i + 3;
        float v = kDeemph[0] * s[0];
        for (int k = 1; k < 4; k++) v += kDeemph[k] * (s[-k] + s[k]);
        out[i] = chroma ? removeGammaC(v) : removeGammaY(v);
    }
}

uint8_t byte(float v) { return (uint8_t)(std::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f); }

} // namespace

FrameCheck restoreLevels(float* frame) {
    FrameCheck r;
    // a few samples inside each reference, clear of the edges
    const float white = mean(frame, 0, kRefFrom + 8, kRefTo - 8);
    const float black = mean(frame, 1, kRefFrom + 8, kRefTo - 8);
    const float clamp = 0.5f * (mean(frame, kClampRow[0], kClampFrom + 8, kClampTo - 8) + mean(frame, kClampRow[1], kClampFrom + 8, kClampTo - 8));
    if (white - black > 60) {
        const float x[3] = {black, clamp, white}, y[3] = {16, 128, 239};
        const float mx = (x[0] + x[1] + x[2]) / 3, my = (y[0] + y[1] + y[2]) / 3;
        float sxx = 0, sxy = 0;
        for (int i = 0; i < 3; i++) { sxx += (x[i] - mx) * (x[i] - mx); sxy += (x[i] - mx) * (y[i] - my); }
        const float a = sxy / sxx, b = my - a * mx;
        for (int i = 0; i < kFrameSamples; i++) frame[i] = a * frame[i] + b;
        r.levelsOk = true;
    }
    r.pulseOk = mean(frame, 0, kPulseFrom + 4, kPulseTo - 4) - mean(frame, 1, kPulseFrom + 4, kPulseTo - 4) > 100;
    return r;
}

PictureDecoder::PictureDecoder() = default;

// The 17 MB of a picture's planes are taken with the first frame: every receiver of the program has this decoder, and nearly none sees MUSE
void PictureDecoder::allocate() {
    luma_.resize(kFieldRows * kLumaN);
    chroma_.resize(kFieldRows * kChromaN);
    grid_.resize(kFieldRows * kGridW);
    pad_.resize(kPadW * kPadH);
    motion_.resize(kFieldRows * kLumaN);
    planeY_.resize(kPicW * kPicH);
    planeR_.resize(kPicW * kPicH);
    planeB_.resize(kPicW * kPicH);
}

void PictureDecoder::reset() {
    for (auto& p : past_)
        for (Stored& s : p) s.valid = false;
}

void PictureDecoder::decode(const float* frame, const Control control[2], uint8_t* rgba) {
    if (planeB_.empty()) allocate();
    static const std::vector<Tap> taps = diamondTaps();
    for (int f = 0; f < 2; f++) {
        const Control& ctl = control[f];
        const int phase = ctl.yPhase >= 0 ? ctl.yPhase : f;
        const int cphase = ctl.cFramePhase >= 0 ? ctl.cFramePhase : 0;
        for (int r = 0; r < kFieldRows; r++) {
            pictureSpan(frame + (kLumaRow[f] + r) * kCols, kLumaCol, kLumaN, false, &luma_[r * kLumaN]);
            pictureSpan(frame + (kChromaRow[f] + r) * kCols, kChromaCol, kChromaN, true, &chroma_[r * kChromaN]);
        }

        // luminance: samples onto the grid, mirrored margins, then the missing points
        auto offsetOf = [phase](int r) { return (phase + r + 1) & 1; };
        for (int r = 0; r < kFieldRows; r++)
            for (int c = 0; c < kLumaN; c++) pad_[(r + kReach) * kPadW + 2 * c + offsetOf(r) + kReach] = luma_[r * kLumaN + c];
        for (int r = 0; r < kFieldRows; r++) {
            float* row = &pad_[(r + kReach) * kPadW + kReach];
            const int q = offsetOf(r);
            for (int x = 1; x <= kReach; x++) {
                // a mirrored column keeps its parity, so it holds a sample exactly where the quincunx wants one
                if ((x & 1) == q) row[-x] = row[x];
                const int right = kGridW - 1 + x;
                if ((right & 1) == q) row[right] = row[mirror(right, kGridW)];
            }
        }
        for (int m = 1; m <= kReach; m++) {
            std::memcpy(&pad_[(kReach - m) * kPadW], &pad_[(kReach + m) * kPadW], kPadW * sizeof(float));
            std::memcpy(&pad_[(kReach + kFieldRows - 1 + m) * kPadW], &pad_[(kReach + kFieldRows - 1 - m) * kPadW], kPadW * sizeof(float));
        }
        for (int r = 0; r < kFieldRows; r++) {
            const float* in = &pad_[(r + kReach) * kPadW + kReach];
            float* out = &grid_[r * kGridW];
            const int q = offsetOf(r);
            for (int c = 0; c < kLumaN; c++) {
                const int have = 2 * c + q, miss = 2 * c + 1 - q;
                out[have] = in[have];
                float v = 0;
                for (const Tap& t : taps) v += t.w * in[miss + t.offset];
                out[miss] = v;
            }
        }

        // still areas: take the missing points from the same field one frame ago
        const Stored& one = past_[f][0];
        const bool moving = ctl.motion >= 3;
        const bool still = ctl.motion == 1 || ctl.still == 1;
        if (one.valid && one.phase != phase && !moving) {
            const Stored& two = past_[f][1];
            const Stored& three = past_[f][2];
            const bool detect = two.valid && two.phase == phase && three.valid && three.phase == one.phase;
            if (still || detect) {
                if (!still)
                    for (int i = 0; i < kFieldRows * kLumaN; i++)
                        motion_[i] = std::max(std::fabs(luma_[i] - two.samples[i]), std::fabs(one.samples[i] - three.samples[i]));
                for (int r = 0; r < kFieldRows; r++) {
                    const int q = offsetOf(r);
                    for (int c = 0; c < kLumaN; c++) {
                        float k = 1;
                        if (!still) {
                            float m = 0;
                            for (int dy = -1; dy <= 1; dy++)
                                for (int dx = -1; dx <= 1; dx++)
                                    m += motion_[std::clamp(r + dy, 0, kFieldRows - 1) * kLumaN + std::clamp(c + dx, 0, kLumaN - 1)];
                            k = std::clamp((kMovingAbove - m / 9) / (kMovingAbove - kStillBelow), 0.0f, 1.0f);
                        }
                        // the other frame's sample at grid point 2c + 1 - q is its sample number c
                        float& v = grid_[r * kGridW + 2 * c + 1 - q];
                        v += k * (one.samples[r * kLumaN + c] - v);
                    }
                }
            }
        }
        past_[f][2] = std::move(past_[f][1]);
        past_[f][1] = std::move(past_[f][0]);
        past_[f][0].samples = luma_;
        past_[f][0].phase = phase;
        past_[f][0].valid = true;

        // 748 to 1122 (cubic) into the interlaced frame
        for (int r = 0; r < kFieldRows; r++) {
            const float* g = &grid_[r * kGridW];
            float* out = &planeY_[(2 * r + f) * kPicW];
            for (int x = 0; x < kPicW; x++) {
                const int i = x * 2 / 3;
                const float t = (float)(x * 2 % 3) / 3;
                const float a = g[mirror(i - 1, kGridW)], b = g[i], c = g[mirror(i + 1, kGridW)], d = g[mirror(i + 2, kGridW)];
                const float v = b + 0.5f * t * (c - a + t * (2 * a - 5 * b + 4 * c - d + t * (3 * (b - c) + d - a)));
                out[x] = (v - 16) / kLumaSpan;
            }
        }

        // colour: line sequential, the other difference signal is the mean of the neighbouring rows
        for (int r = 0; r < kFieldRows; r++) {
            const bool ownIsR = ((r + cphase) & 1) == 0;
            const int up = r > 0 ? r - 1 : r + 1, down = r + 1 < kFieldRows ? r + 1 : r - 1;
            float* own = (ownIsR ? planeR_ : planeB_).data() + (2 * r + f) * kPicW;
            float* other = (ownIsR ? planeB_ : planeR_).data() + (2 * r + f) * kPicW;
            for (int x = 0; x < kPicW; x++) {
                const float p = std::clamp((x + 0.5f) * kChromaN / kPicW - 0.5f, 0.0f, (float)(kChromaN - 1));
                const int i = std::min((int)p, kChromaN - 2);
                const float t = p - (float)i;
                auto sample = [&](int row) { return chroma_[row * kChromaN + i] * (1 - t) + chroma_[row * kChromaN + i + 1] * t; };
                own[x] = (sample(r) - 128) / kChromaSpan;
                other[x] = (0.5f * (sample(up) + sample(down)) - 128) / kChromaSpan;
            }
        }
    }
    for (int i = 0; i < kPicW * kPicH; i++) {
        const float y = planeY_[i], red = y + kPrScale * planeR_[i], blue = y + kPbScale * planeB_[i];
        rgba[4 * i] = byte(red);
        rgba[4 * i + 1] = byte((y - kYr * red - kYb * blue) / kYg);
        rgba[4 * i + 2] = byte(blue);
        rgba[4 * i + 3] = 255;
    }
}

} // namespace dect2::muse
