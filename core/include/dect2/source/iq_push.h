// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// IQ samples that the platform receives and pushes in (Android: the PlutoSDR USB-IIO driver in the app), for the
// "pluto-push" source. One input for the whole process; thread-safe. Frames are interleaved 8-bit I/Q bytes in
// unsigned offset-binary order, zero at 128, the same format as the other 8-bit USB radios. The byte container is
// int8_t only because that is the existing push interface. Nothing here opens a USB device.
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

// The rate the platform receives at (Hz) and a fresh, empty buffer of about `seconds` of IQ. Call before the source starts.
void iqPushConfigure(int sampleRate, double seconds = 0.5);
int iqPushRate();                       // 0 until configured
// Appends interleaved 8-bit I/Q bytes in unsigned offset-binary order (zero at 128); when the buffer is full the oldest frames are dropped
// (counted in iqPushDropped). Returns the frames kept.
size_t iqPushWrite(const int8_t* interleaved, size_t frames);
// Up to maxFrames frames that have arrived, oldest first, as interleaved floats in -1..1; 0 when none.
size_t iqPushRead(float* interleaved, size_t maxFrames);
size_t iqPushAvailable();
uint64_t iqPushDropped();
void iqPushReset();                     // empties the buffer (the rate stays)

// The settings requested by the receiver; the platform driver polls these and applies them to the radio.
void iqPushSetControl(double centerHz, double sampleRate, double gainDb);
void iqPushSetHardwareAgc(bool on);
IqPushControl iqPushControl();

} // namespace dect2
