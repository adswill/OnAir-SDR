// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio sound on transmit: HDC through a library the user builds (the fdk-aac branch with an HDC encoder), loaded at run time. OnAir ships
// no HDC code (docs/CODECS.md, "HD Radio sound, transmit"); without the library the digital programmes carry filler packets.
#pragma once
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace dect2 { namespace hdr {

bool hdcEncoderAvailable(std::string* path = nullptr, std::string* problem = nullptr);   // as hdcAvailable(): problem "" = no file found
bool hdcEncoderRescan();

// One programme: 44.1 kHz stereo in, HDC packets out, each 2048 samples and at most maxBytes() long
class HdcFeed {
public:
    HdcFeed(int bitrate, int channels);
    ~HdcFeed();
    bool ok() const;
    int maxBytes() const { return maxBytes_; }
    void push(const float* stereo44k, size_t frames);
    std::vector<uint8_t> take();        // the oldest packet; silence is coded when there is none yet

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
    int maxBytes_ = 0;
    std::deque<std::vector<uint8_t>> queue_;
    void encode();
};

}} // namespace dect2::hdr
