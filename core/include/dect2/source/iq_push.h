// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// IQ samples that the platform receives and pushes in (Android: the PlutoSDR USB-IIO driver in the app), for the
// "pluto-push" source. One input for the whole process; every function may be called from any thread, also a reset or a
// new rate while the platform is pushing. Frames are interleaved signed 16-bit I/Q, full scale 32768: a converter with
// fewer bits (the Pluto's 12) is shifted up. Nothing here opens a USB device.
#pragma once
#include <cstddef>
#include <cstdint>

namespace dect2 {

struct IqPushControl {
    double centerHz = 0;
    double sampleRate = 0;
    double gainDb = 0;
    bool hardwareAgc = false;
};

// The rate the platform receives at (Hz) and a fresh, empty buffer of about `seconds` of IQ, at most iqPushMaxFrames. Call before the
// source starts (it does so itself when the rate is another one).
constexpr size_t iqPushMaxFrames = 4u << 20;   // 16 MB: half a second at 8 Msps, more than a phone's USB port delivers
void iqPushConfigure(int sampleRate, double seconds = 0.5);
int iqPushRate();                       // 0 until configured
// Appends frames; when the buffer is full the oldest ones are dropped (counted in iqPushDropped). Returns the frames kept.
size_t iqPushWrite(const int16_t* interleaved, size_t frames);
// Up to maxFrames frames that have arrived, oldest first, as interleaved floats in -1..1; 0 when none.
size_t iqPushRead(float* interleaved, size_t maxFrames);
size_t iqPushAvailable();
uint64_t iqPushDropped();
void iqPushReset();                     // empties the buffer (the rate stays)
void iqPushRelease();                   // frees the buffer (the source does it when it stops): frames that still come are ignored until iqPushConfigure

// The settings requested by the receiver; the platform driver polls these and applies them to the radio.
void iqPushSetControl(double centerHz, double sampleRate, double gainDb);
void iqPushSetHardwareAgc(bool on);
IqPushControl iqPushControl();

} // namespace dect2
