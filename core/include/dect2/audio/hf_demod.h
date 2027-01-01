// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The demodulator of the ham decoders' shared audio front end (HF digital, HF ALE): upper or lower sideband, narrow FM or AM, and "Auto",
// which picks the upper sideband below 30 MHz and narrow FM at and above it (VHF / UHF SSTV and data, e.g. the ISS on 145.800 MHz).
#pragma once
#include "dect2/horus/horus_modes.h"

namespace dect2 {

enum HfDemod { HfDemodUsb = 0, HfDemodLsb, HfDemodNfm, HfDemodAm, HfDemodAuto, HfDemodCount };

inline const char* hfDemodName(int d) {
    static const char* const n[] = {"USB", "LSB", "NFM", "AM", "Auto"};
    return d >= 0 && d < HfDemodCount ? n[d] : "USB";
}

// Auto (or anything out of range) to the one used at dialMhz: USB below 30 MHz, NFM at and above
inline int hfDemodResolve(int d, double dialMhz) {
    if (d >= HfDemodUsb && d <= HfDemodAm) return d;
    return dialMhz >= 30.0 ? HfDemodNfm : HfDemodUsb;
}

// The HF digital entries whose signals are sideband-only at every frequency (bitmask of the entry's decoders: 4 FreeDV, 8 FT8 / FT4 / FT2 / WSPR /
// JT65 ..., 16 HamDRM, 32 keyboard modes): Auto never picks narrow FM for them, also at and above 30 MHz (FT8 / FT4 on 6, 4 and 2 m are upper sideband).
// RTTY (1) and SSTV (2) keep the plain Auto: VHF SSTV is FM.
inline bool hfdigSidebandOnly(int decoderMask) { return decoderMask == 4 || decoderMask == 8 || decoderMask == 16 || decoderMask == 32; }

inline int hfDemodResolveFor(int d, double dialMhz, bool sidebandOnly) {
    if (sidebandOnly && d == HfDemodAuto) return HfDemodUsb;
    return hfDemodResolve(d, dialMhz);
}

// "Monitor audio" in the mode of family `family`: Horus balloons are upper sideband on 70 cm, so Auto is USB on the dial there (#835)
inline int monitorDemodResolve(int d, double dialMhz, int family) { return hfDemodResolveFor(d, dialMhz, family == horus::kFamily); }

// The modes whose receiver listens through the sideband front end (hfdig::UsbAudio): the audio is 200 .. 3800 Hz above the dial in USB, below it in LSB.
// stdMode: 27 HF digital, 51 ALE, 142 ARDOP, 205 PACTOR-I, 207 ROS (HF), 239 .. 241 PACTOR HF.
inline bool sidebandBoxMode(int stdMode) {
    return stdMode == 27 || stdMode == 51 || stdMode == 142 || stdMode == 205 || stdMode == 207 || (stdMode >= 239 && stdMode <= 241);
}
// How wide the channel box is, in MHz: the mode's own width in USB / LSB; on FM the receiver's 12.5 kHz channel (SSTV from the space station on
// 145.800 / 437.550 MHz showed 3 kHz, #1136), on AM both sidebands of its 3 kHz audio.
inline double boxWidthMhz(int stdMode, int demod, double modeWidthMhz) {
    if (!sidebandBoxMode(stdMode) || !(modeWidthMhz > 0)) return modeWidthMhz;
    return demod == HfDemodNfm ? 0.0125 : demod == HfDemodAm ? 0.006 : modeWidthMhz;
}
// Where the channel box sits relative to the dial, in MHz: half its width above the dial in USB, below in LSB, 0 when the box is centred
// (every other mode, and NFM / AM, which listen on both sides of the dial). `demod` is the resolved HfDemod.
inline double boxCentreOffsetMhz(int stdMode, int demod, double widthMhz) {
    if (!sidebandBoxMode(stdMode) || !(widthMhz > 0)) return 0;
    return demod == HfDemodUsb ? widthMhz / 2 : demod == HfDemodLsb ? -widthMhz / 2 : 0;
}

} // namespace dect2
