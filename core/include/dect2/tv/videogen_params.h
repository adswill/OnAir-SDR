// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Video generator: encoder settings, encoder discovery and the bitrate estimate of the resulting transport stream.
#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

struct AVCodec;
struct AVCodecContext;
struct AVDictionary;
struct AVFrame;
struct AVPacket;

namespace dect2::vgen {

// The order of these enums is saved to disk.
enum class Codec { Mpeg2, H264, Hevc };
enum class AudioCodec { None, Aac, Mp2, Ac3 };
enum class RateControl { Cbr, ConstrainedVbr, Crf };
enum class FrameTypes { IPB, IP, IOnly };
enum class TsContent { VideoOnly, VideoAudio, VideoMultiAudio };
enum class Param {
    VideoCodec, VideoBitrate, Resolution, FrameRate, Gop, FrameTypes, Profile, RateControl, PixelFormat, Preset,
    Latency, AudioCodec, AudioBitrate, SampleRate, Channels, TsContent, MuxRate, TotalRate, Service, Count
};

struct EncoderInfo {
    std::string name;    // FFmpeg name
    std::string label;
    Codec codec = Codec::Mpeg2;
    AudioCodec audio = AudioCodec::None;
    bool hardware = false;
};

struct EncoderProblem {
    std::string name, reason;
};

struct EncoderCaps {
    bool preset = false, zeroLatency = false, profile = false, bFrames = false, crf = false;
};

constexpr const char* kPresets[] = {"ultrafast", "superfast", "veryfast", "faster", "fast", "medium", "slow"};
constexpr int kNumPresets = 7;
constexpr const char* kProfiles[] = {"baseline", "main", "high"};
constexpr int kNumProfiles = 3;
constexpr int kMpeg2MinBitsPerMb = 160, kMpeg2CbrBitsPerMb = 900;

// All rates in kbit/s.
struct Budget {
    double video = 0, videoPeak = 0, audio = 0, pesTs = 0, psiSi = 0, total = 0, peak = 0;
    int suggestedMux = 0, mux = 0;
};

struct Settings {
    TsContent content = TsContent::VideoAudio;
    std::string videoEncoder = "libx264";
    RateControl rc = RateControl::Cbr;
    bool autoBitrate = true;
    int videoKbps = 1000;
    int crf = 23;
    double fps = 15;
    int width = 720;
    int height = 576;
    double gopSeconds = 2;
    FrameTypes frames = FrameTypes::IPB;
    int profile = 1;    // index into kProfiles
    int preset = 2;     // index into kPresets
    bool zeroLatency = false;
    std::string audioEncoder = "aac";
    int audioTracks = 2;
    int audioKbps = 96;
    int sampleRate = 48000;
    int channels = 1;
    bool autoMux = true;
    int muxKbps = 1300;
    int serviceId = 1;
    bool autoPids = true;
    int pmtPid = 0x1000;
    int videoPid = 0x100;
    int audioPid = 0x101;    // track n uses audioPid + n
    std::string serviceName = "OnAir SDR video";
    std::string provider = "OnAir";
};

// The encoders are tried once and the result is cached. This is slow: call from a worker thread.
const std::vector<EncoderInfo>& videoEncoders();
const std::vector<EncoderInfo>& audioEncoders();
const std::vector<EncoderProblem>& videoEncoderProblems();
bool encoderHardware(const std::string& encoder);

Codec codecOf(const std::string& encoder);
AudioCodec audioCodecOf(const std::string& encoder);
EncoderCaps capsOf(const std::string& encoder);
std::string pickVideoEncoder(const std::string& wanted, const std::vector<EncoderInfo>& have);
const char* codecName(Codec);
const char* audioCodecName(AudioCodec);
int audioTrackCount(const Settings&);
std::string profileName(const std::string& encoder, int p);

// Fills the context and the options before avcodec_open2. full = false leaves out the extras an encoder may refuse.
// Returns false if the encoder takes neither NV12 nor YUV420P.
bool setupVideoEncoder(AVCodecContext*, AVDictionary** opts, const AVCodec*, const std::string& encoder, bool hwMode,
                       const Settings&, int W, int H, int fpsNum, int fpsDen, bool full);
// Sends a frame (nullptr flushes) and hands the ready packets to take. Returns 0 or an FFmpeg error code.
int sendToEncoder(AVCodecContext*, const AVFrame*, AVPacket*, const std::function<void(AVPacket*)>& take);

double bitsPerPixel(Codec, FrameTypes);
int macroblocks(int width, int height);
int minVideoKbps(const Settings&);
bool mpeg2CbrHeaders(int width, int height, int64_t bitsPerSecond);
int suggestVideoKbps(const Settings&);
int effectiveVideoKbps(const Settings&);
Budget estimate(const Settings&);
std::vector<std::string> checkSettings(const Settings&, const Budget&);

const char* paramLabel(Param);
std::string paramValue(Param, const Settings&);

std::string saveSettings(const Settings&);
void loadSettings(const std::string& text, Settings&);

} // namespace dect2::vgen
