// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RTMP input of the video generator: a small listening server, so that OBS or
// another computer can send its picture and sound to the generator. The protocol
// and the FLV container are FFmpeg's.
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2::vgen {

constexpr const char* kRtmpDefaultUrl = "rtmp://0.0.0.0:1935/live/stream";
constexpr int kRtmpDefaultPort = 1935;

// rtmp://[host][:port]/app[/key]. listenUrl is the same address written in full.
bool parseRtmpListenUrl(const std::string& url, std::string& listenUrl, int& port, std::string& err);

// The "Server" and "Stream key" to type into the sender. Both empty for a bad address.
void rtmpObsSettings(const std::string& url, const std::string& thisPc, std::string& server, std::string& key);

// False, with the reason, when the linked FFmpeg cannot serve RTMP.
bool rtmpSupported(std::string& why);

class RtmpInput {
public:
    RtmpInput();
    ~RtmpInput();
    RtmpInput(const RtmpInput&) = delete;
    RtmpInput& operator=(const RtmpInput&) = delete;

    // Listens on its own thread. A port that is taken shows in status(), not here.
    bool start(const std::string& url, int sampleRate, std::string& err);
    void stop();

    bool connected() const;
    std::string status() const;

    // True when the picture changed since `serial`, which is then updated.
    // Planar YUV 4:2:0; w = h = 0 and empty planes after the sender left.
    bool picture(std::vector<uint8_t>& y, std::vector<uint8_t>& u, std::vector<uint8_t>& v, int& w, int& h,
                 uint64_t& serial) const;
    // n frames of interleaved stereo at the rate given to start(), silence when there is none.
    void readAudio(float* stereo, int n);

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

} // namespace dect2::vgen
