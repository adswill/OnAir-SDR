// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// AM stereo test signal. Nothing is transmitted: the samples only exist in memory or in a file.
//
// One medium-wave station with C-QUAM stereo: left and right tones (440 and 660 Hz, 0.35 each), over white noise. The radio sits
// tuneOffsetHz above the dial.
//
// C-QUAM (Motorola; NRSC, ITU-R BS.1062): the quadrature signal I + jQ with I = 1 + L + R and Q = L - R + pilot (25 Hz) gives the phase
// phi = atan2(Q, I); the transmitter sends I e^(j phi). The envelope is exactly 1 + L + R, so an envelope detector hears the mono sum
// without distortion, and a stereo receiver gets Q back as I tan(phi).
//
// SynthConfig (makeCquamSynth):
//   snrDb       carrier over the noise in 10 kHz (the default channel filter, 5 kHz either side)
//   cfoHz       the radio's tuning error
//   modeOpt[0]  0 C-QUAM stereo, 1 plain AM (mono, no pilot), 2 noise only
//   modeOpt[1]  1 the left channel silent (a separation check)
//   modeVal[0]  Hz the station sits from the dial (0)
//   modeVal[1]  fading depth 0 .. 1: the whole signal swings between 1 and 1 - depth (0 none)
//   modeVal[2]  fading rate in Hz (0.5)
//   modeVal[3]  Hz of the left tone (440; the right tone is 1.5 times that)
#pragma once
#include "dect2/engine/mode_synth.h"
#include <complex>
#include <cstddef>
#include <functional>
#include <memory>

namespace dect2 {

constexpr double kCquamSynthAmp = 0.3;     // carrier amplitude (full scale 1)
constexpr double kCquamPilotDepth = 0.05;  // the pilot in the quadrature part, relative to the carrier

std::unique_ptr<ModeSynth> makeCquamSynth(const SynthConfig& cfg, double sampleRate);

// The complex envelope of one C-QUAM sample, carrier 1: sum = L + R, diff = L - R + pilot. 1 + sum below 0 (over-modulation) is cut at 0.
std::complex<double> cquamModulate(double sum, double diff);

// The AM stereo transmitter: the session's 48 kHz stereo sound (microphone or file) or test tones, band-limited, on a C-QUAM carrier.
struct CquamTxConfig {
    double carrierHz = 0;          // where the carrier sits in the samples
    std::function<void(float* stereo, int frames)> pull48k;   // interleaved 48 kHz stereo; empty: the test tones
    bool stereo = true;            // false: plain AM of (L + R) / 2, no pilot
    double depth = 0.9;            // peak of L + R for a full-scale input (0.9 = 90 % modulation)
    double audioBwHz = 5000;       // low-pass of the audio (4th order); 10000 is the NRSC limit of the 10 kHz channel plan
    double pilotPct = 5;           // the 25 Hz pilot in the quadrature part, percent of the carrier (0: none, receivers stay mono)
    int testSound = 0;             // without pull48k: 0 left 440 Hz and right 660 Hz, 1 left only, 2 right only
    float level = 0.3f;            // carrier amplitude (full scale 1)
};
std::unique_ptr<ModeSynth> makeCquamTxSynth(const CquamTxConfig& cfg, double sampleRate);

} // namespace dect2
