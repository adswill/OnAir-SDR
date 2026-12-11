// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// xHE-AAC for the DRM transmitter through exhale (the open Extended HE-AAC encoder of ecodis). OnAir never ships or links it: the user gets it
// (the DRM transmit panel has the button) and OnAir finds it at run time, either
//   * the library (libexhale / exhaleLib: built with -DBUILD_SHARED_LIBS=ON; its C functions exhaleCreate ... exhaleEncodeFrame), which codes
//     live sound (microphone, a looped file) frame by frame, or
//   * the program (exhale / exhale.exe, the usual download), which codes a sound file once before the transmission starts.
// Both: 48 kHz output with eSBR (2:1, 2048 samples per access unit), mono or stereo, the presets a..g (CVBR about 18 + 6 p kbit/s per channel).
#pragma once
#include "dect2/drm/drm_gen.h"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

// The DRM static config of clause 5.3.2 (what DrmTxConfig::audioXheConfig and the SDC carry) from an AudioSpecificConfig of audio object type 42
// (USAC) with one SCE or CPE and any extension elements after it, the inverse of drm::xheAscFromSdc. rateHz/channels: the stream's. false + why:
// a config DRM cannot carry (a rate DRM has no code for, MPEG Surround, more than one audio element, an LFE, 768 samples per frame).
// preRollFirst (when given): an AudioPreRoll element before the audio element (exhale writes it) is accepted and left out; the access units must
// then go through xheStripPreRoll.
bool drmXheConfigFromAsc(const std::vector<uint8_t>& asc, std::vector<uint8_t>& cfg, int& rateHz, int& channels, std::string& why, bool* preRollFirst = nullptr);
// An access unit of such a stream without its AudioPreRoll element: the independency flag, then the audio element. false: cut short.
bool xheStripPreRoll(const std::vector<uint8_t>& in, std::vector<uint8_t>& out);

struct XheEncoderStatus {
    std::string lib;                        // the exhale library that loaded (live coding), empty: none
    std::string exe;                        // the exhale program found (files), empty: none
    std::vector<std::string> failed;        // "<file>: <reason>" for libraries that were there but did not load
    bool live() const { return !lib.empty(); }
    bool any() const { return !lib.empty() || !exe.empty(); }
};
XheEncoderStatus xheEncoderStatus();        // looked for once, again after xheEncoderRescan()
void xheEncoderRescan();
const char* xheEncoderGetUrl();             // where to get exhale (the releases page of the exhale sources)

// The highest exhale preset (0..6 = a..g) whose rate fits `kbps` of audio with a margin for its variable rate, -1: none (under 18 kbit/s mono)
int xhePresetFor(double kbps, int channels);
double xhePresetKbps(int preset, int channels);

// Live coding with the exhale library: 48 kHz interleaved stereo from pull48k (as makeDrmAacPullSource), mixed to mono for one channel.
// Sets tc.audioCoding = 3, audioRateHz = 48000, audioMode and audioXheConfig. nullptr + err when the library is missing or refuses.
std::unique_ptr<DrmAudioSource> makeDrmXheLiveSource(DrmTxConfig& tc, std::function<int(float* stereo, int frames)> pull48k, int preset, int channels, std::string& err);
// A sound file (anything FFmpeg reads: MP3, WAV, FLAC, OGG, M4A ...) coded once, before the transmission, with the library or else the program,
// then sent in real time and again from the start at its end. At most `maxSeconds` of the file. Sets tc as above.
std::unique_ptr<DrmAudioSource> makeDrmXheFileEncoded(DrmTxConfig& tc, const std::string& audioFile, int preset, int channels, std::string& err, double maxSeconds = 1800);
// The same for access units that are already coded (an .m4a of exhale or any xHE-AAC encoder): tc from its config, sent in real time, looped.
std::unique_ptr<DrmAudioSource> makeDrmXheM4aSource(DrmTxConfig& tc, const std::string& m4aFile, std::string& err);

// The audio bit rate the channel leaves for xHE-AAC (kbit/s): the stream of a transmitter with this config, less the super frame header,
// a directory of 10 borders and the text message
double drmXheCapacityKbps(const DrmTxConfig& tc);

} // namespace dect2
