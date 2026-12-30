// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CDR sound on transmit: a DRA+ ENCODER as an add-on the user installs ("libonair_draenc"), loaded at run time. OnAir ships no DRA+ encoder and
// no encoder source (the codec's patent and licence status is not verified, docs/CODECS.md "DRA+ (CDR sound)"); without the library the CDR
// transmitter has no live sound.
//
// Finding it works like the decoder add-on (cdr_dra.h): DECT2_DRAENC_PATH (a full path), the OnAir codecs folders, the program's folder, the
// system's places. The library exports four C functions, in this order of use:
//
//   void* DRAEncCreate(int sampleRate, int channels, int bitrate);
//       sampleRate 24000, 32000 or 48000 Hz, channels 1 or 2, bitrate in bit/s. Null when it cannot make an encoder for these settings.
//   int   DRAEncFrameSize(void* enc);
//       Samples per channel that one DRAEncEncode call takes; constant for the encoder's life (1024 for DRA+). Zero or less = unusable.
//   int   DRAEncEncode(void* enc, const short* pcm, int frames, unsigned char* out, int outCap);
//       pcm = `frames` (always DRAEncFrameSize) interleaved 16-bit samples per channel. Writes one unit to `out` (at most `outCap` bytes):
//       one DRA frame (0x7FFF sync, the header's frame size in 32-bit words, exactly as the decoder add-on expects) optionally followed by
//       extension bytes. Returns the unit's length, 0 when the encoder has no unit yet (its start-up delay), or a negative number on failure.
//   void  DRAEncDestroy(void* enc);
#pragma once
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace dect2 { namespace cdr {

bool draEncAvailable(std::string* path = nullptr, std::string* problem = nullptr);   // found and usable; else `problem` says why not ("" = no file found)
bool draEncRescan();                                                                 // look again (the "Look again" button); true when usable
std::vector<std::string> draEncFileNames();                                          // the names OnAir looks for, no folder

// One programme: 48 kHz interleaved stereo float in, DRA+ units out. Sample rates other than 48 kHz are made with the project's resampler.
// Nothing grows without a limit: input is held for at most one frame, at most kMaxQueued units wait for take() (the oldest are dropped, counted).
class DraFeed {
public:
    static constexpr size_t kMaxQueued = 32;
    static constexpr int kInRate = 48000;
    DraFeed(int sampleRate, int channels, int bitrate);
    ~DraFeed();
    DraFeed(const DraFeed&) = delete;
    DraFeed& operator=(const DraFeed&) = delete;
    bool ok() const;                            // an encoder is running; false at once if there is no add-on, or after a failure
    const std::string& problem() const { return problem_; }   // a plain sentence when !ok()
    int frameSamples() const;                   // samples per channel in one unit's frame (the add-on's DRAEncFrameSize), 0 when !ok()
    void push(const float* stereo48k, size_t frames);
    bool take(std::vector<uint8_t>& unit);      // the oldest unit; false when there is none yet
    uint64_t dropped() const { return dropped_; }

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
    std::string problem_;
    std::deque<std::vector<uint8_t>> queue_;
    uint64_t dropped_ = 0;
    void encode();
    void fail(const char* why);
};

}} // namespace dect2::cdr
