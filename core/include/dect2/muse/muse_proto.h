// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE frame layout, line sync shape, control signal and transmission curves.
// Levels run 0..255 with 16 black, 128 middle and 239 white. A frame is kLines rows of kCols samples at 16.2 MHz.
// Rows and columns are counted from 0.
#pragma once
#include <cstdint>

namespace dect2::muse {

constexpr double kSymRate = 16.2e6;
constexpr double kDeviationHz = 1.9e6;   // 112 levels either side of 128
constexpr int kCols = 480, kLines = 1125, kFrameSamples = kCols * kLines;
constexpr int kFieldRows = 516;          // picture rows per field
constexpr int kPicW = 1122, kPicH = 2 * kFieldRows;
constexpr int kLumaN = 374, kLumaCol = 106, kGridW = 2 * kLumaN;
constexpr int kChromaN = 94, kChromaCol = 11;
constexpr int kLumaRow[2] = {46, 608};
constexpr int kChromaRow[2] = {42, 604};
constexpr int kControlRow[2] = {558, 1120};
constexpr int kControlRows = 5, kControlCol = 19, kControlCols = 80;
constexpr int kClampRow[2] = {562, 1124};
constexpr int kClampFrom = 127, kClampTo = 383;     // [from, to)
constexpr int kRefFrom = 19, kRefTo = 259;          // white reference row 0, black reference row 1
constexpr int kPulseFrom = 312, kPulseTo = 478;     // frame pulse, rows 0 and 1
constexpr int kSyncCols = 11, kSyncInstant = 5;
constexpr double kSyncStep = 121.0;

// +1 rising, -1 falling. Rows 1 and 2 are the only neighbours with the same polarity.
inline int syncPolarity(int row) {
    if (row == 0) return 1;
    if (row == 1) return -1;
    return (row & 1) ? 1 : -1;
}
// Offset from 128 of a rising sync at column 0..10
inline float syncShape(int col) {
    static constexpr float k[kSyncCols] = {0, -60.5f, -60.5f, -60.5f, -30, 0, 30, 60.5f, 60.5f, 60.5f, 0};
    return k[col];
}

// The control signal of one field. -1 = unknown (could not be recovered).
struct Control {
    int yPhase = -1;        // luminance field subsampling phase
    int hVector = -1;       // 0..15 as sent
    int vVector = -1;       // 0..7 as sent
    int yFramePhase = -1;
    int cFramePhase = -1;
    int sensitivity = -1;
    int edgeOff = -1;
    int motion = -1;        // 0 normal, 1 still, 2 slightly moving, 3 scene change, 4..7 moving
    int still = -1;
};

// Writes the five control rows of a field into a frame (unknown values are sent as 0)
void writeControl(float* frame, int field, const Control& c);
Control readControl(const float* frame, int field);

// Non-linear emphasis (transmitter) and de-emphasis (receiver), on levels
float nlDeemphasis(float v);
float nlEmphasis(float v);
// Linear de-emphasis, a symmetric 7-tap filter along the line: tap 0 is the centre
constexpr float kDeemph[4] = {0.5f, 5.0f / 32, 1.0f / 16, 1.0f / 32};
// Transmission gamma: "remove" is the receiver direction, "apply" the transmitter's
float removeGammaY(float v);
float applyGammaY(float v);
float removeGammaC(float v);
float applyGammaC(float v);

// Colour matrix: SMPTE 240M (the colorimetry of 1125-line analogue HDTV). Our choice; not verified against a MUSE signal.
constexpr float kYr = 0.212f, kYg = 0.701f, kYb = 0.087f, kPrScale = 1.576f, kPbScale = 1.826f;
constexpr float kLumaSpan = 223.0f, kChromaSpan = 222.0f;

} // namespace dect2::muse
