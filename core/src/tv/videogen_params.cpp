// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tv/videogen_params.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <locale>
#include <sstream>
#include <thread>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/channel_layout.h>
#include <libavutil/dict.h>
#include <libavutil/error.h>
#include <libavutil/frame.h>
}

namespace dect2::vgen {

namespace {

bool startsWith(const std::string& s, const char* p) { return s.rfind(p, 0) == 0; }
bool endsWith(const std::string& s, const char* p) {
    size_t n = std::strlen(p);
    return s.size() >= n && s.compare(s.size() - n, n, p) == 0;
}

#ifdef AV_PROFILE_H264_MAIN
constexpr int kH264ProfileIds[] = {AV_PROFILE_H264_CONSTRAINED_BASELINE, AV_PROFILE_H264_MAIN, AV_PROFILE_H264_HIGH};
#else
constexpr int kH264ProfileIds[] = {FF_PROFILE_H264_CONSTRAINED_BASELINE, FF_PROFILE_H264_MAIN, FF_PROFILE_H264_HIGH};
#endif

// An encoder that does not state its pixel formats takes any.
bool takesPixelFormat(const AVCodec* codec, AVPixelFormat want) {
#if LIBAVCODEC_VERSION_INT >= AV_VERSION_INT(61, 13, 100)
    const void* list = nullptr;
    int n = 0;
    if (avcodec_get_supported_config(nullptr, codec, AV_CODEC_CONFIG_PIX_FORMAT, 0, &list, &n) < 0 || !list) return true;
    const AVPixelFormat* f = static_cast<const AVPixelFormat*>(list);
    return std::find(f, f + n, want) != f + n;
#else
    if (!codec->pix_fmts) return true;
    for (const AVPixelFormat* f = codec->pix_fmts; *f != AV_PIX_FMT_NONE; ++f)
        if (*f == want) return true;
    return false;
#endif
}

AVSampleFormat firstSampleFormat(const AVCodec* codec) {
#if LIBAVCODEC_VERSION_INT >= AV_VERSION_INT(61, 13, 100)
    const void* list = nullptr;
    int n = 0;
    if (avcodec_get_supported_config(nullptr, codec, AV_CODEC_CONFIG_SAMPLE_FORMAT, 0, &list, &n) >= 0 && list && n > 0)
        return static_cast<const AVSampleFormat*>(list)[0];
#else
    if (codec->sample_fmts && codec->sample_fmts[0] != AV_SAMPLE_FMT_NONE) return codec->sample_fmts[0];
#endif
    return AV_SAMPLE_FMT_FLTP;
}

std::string errorText(int err) {
    char buf[AV_ERROR_MAX_STRING_SIZE] = {};
    av_strerror(err, buf, sizeof buf);
    return buf;
}

struct Candidate {
    const char* name;
    bool hardware;
};

constexpr Candidate kVideoCandidates[] = {
    {"mpeg2video", false},
    {"libx264", false},          {"h264_nvenc", true}, {"h264_qsv", true},   {"h264_amf", true},
    {"h264_videotoolbox", true}, {"h264_mf", true},    {"h264_vaapi", true}, {"libopenh264", false},
    {"libx265", false},          {"hevc_nvenc", true}, {"hevc_qsv", true},   {"hevc_amf", true},
    {"hevc_videotoolbox", true}, {"hevc_mf", true},    {"hevc_vaapi", true},
};

// Encodes three black pictures. Returns an empty string when a packet came out, else the reason.
std::string tryVideoEncoder(const AVCodec* codec, const std::string& name, bool hwMode) {
    Settings s;
    s.videoEncoder = name;
    s.autoBitrate = false;
    s.videoKbps = 500;
    s.fps = 25;
    s.width = 320;
    s.height = 240;

    AVCodecContext* ctx = avcodec_alloc_context3(codec);
    AVFrame* frame = av_frame_alloc();
    AVPacket* pkt = av_packet_alloc();
    AVDictionary* opts = nullptr;
    auto run = [&]() -> std::string {
        if (!ctx || !frame || !pkt) return "out of memory";
        if (!setupVideoEncoder(ctx, &opts, codec, name, hwMode, s, s.width, s.height, 25, 1, false))
            return "wrong pixel formats (it wants frames in GPU memory)";
        if (name == "libx265") av_dict_set(&opts, "x265-params", "log-level=none:scenecut=0:strict-cbr=1", 0);
        int r = avcodec_open2(ctx, codec, &opts);
        if (r < 0) return "does not open: " + errorText(r);

        frame->format = ctx->pix_fmt;
        frame->width = ctx->width;
        frame->height = ctx->height;
        if (av_frame_get_buffer(frame, 0) < 0) return "out of memory";

        int packets = 0;
        const std::function<void(AVPacket*)> count = [&](AVPacket*) { ++packets; };
        for (int i = 0; i < 3; ++i) {
            if (av_frame_make_writable(frame) < 0) return "out of memory";
            std::memset(frame->data[0], 16, size_t(frame->linesize[0]) * frame->height);
            const int planes = frame->format == AV_PIX_FMT_NV12 ? 1 : 2;
            for (int p = 1; p <= planes; ++p)
                std::memset(frame->data[p], 128, size_t(frame->linesize[p]) * (frame->height / 2));
            frame->pts = i;
            r = sendToEncoder(ctx, frame, pkt, count);
            if (r < 0) return "does not encode: " + errorText(r);
        }
        r = sendToEncoder(ctx, nullptr, pkt, count);
        if (r < 0) return "does not finish: " + errorText(r);
        return packets > 0 ? std::string() : std::string("produces no output");
    };
    std::string reason = run();
    av_dict_free(&opts);
    av_packet_free(&pkt);
    av_frame_free(&frame);
    avcodec_free_context(&ctx);
    return reason;
}

struct VideoList {
    std::vector<EncoderInfo> found;
    std::vector<EncoderProblem> problems;
};

VideoList findVideoEncoders() {
    VideoList out;
    for (const Candidate& c : kVideoCandidates) {
        const AVCodec* codec = avcodec_find_encoder_by_name(c.name);
        if (!codec) continue;
        const std::string name = c.name;
        const bool mf = endsWith(name, "_mf");
        bool hardware = c.hardware;
        std::string reason = tryVideoEncoder(codec, name, hardware);
        if (!reason.empty() && mf) {
            out.problems.push_back({name + " (hardware)", reason});
            hardware = false;
            reason = tryVideoEncoder(codec, name, hardware);
        }
        if (!reason.empty()) {
            out.problems.push_back({name, reason});
            continue;
        }
        EncoderInfo info;
        info.name = name;
        info.codec = codecOf(name);
        info.hardware = hardware;
        info.label = std::string(codecName(info.codec)) + " (" + name;
        if (mf) info.label += hardware ? ", hardware" : ", software";
        info.label += ")";
        out.found.push_back(std::move(info));
    }
    return out;
}

const VideoList& videoList() {
    static const VideoList list = findVideoEncoders();
    return list;
}

std::vector<EncoderInfo> findAudioEncoders() {
    std::vector<EncoderInfo> out;
    for (const char* name : {"aac", "mp2", "ac3"}) {
        const AVCodec* codec = avcodec_find_encoder_by_name(name);
        if (!codec) continue;
        AVCodecContext* ctx = avcodec_alloc_context3(codec);
        if (!ctx) continue;
        ctx->sample_rate = 48000;
        av_channel_layout_default(&ctx->ch_layout, 1);
        ctx->bit_rate = 96000;
        ctx->sample_fmt = firstSampleFormat(codec);
        if (avcodec_open2(ctx, codec, nullptr) >= 0) {
            EncoderInfo info;
            info.name = name;
            info.audio = audioCodecOf(name);
            info.label = audioCodecName(info.audio);
            out.push_back(std::move(info));
        }
        avcodec_free_context(&ctx);
    }
    return out;
}

std::string rateText(double kbps) {
    char buf[48];
    if (kbps >= 10000) std::snprintf(buf, sizeof buf, "%.2f Mbit/s", kbps / 1000);
    else std::snprintf(buf, sizeof buf, "%.0f kbit/s", kbps);
    return buf;
}

} // namespace

const std::vector<EncoderInfo>& videoEncoders() { return videoList().found; }
const std::vector<EncoderProblem>& videoEncoderProblems() { return videoList().problems; }

const std::vector<EncoderInfo>& audioEncoders() {
    static const std::vector<EncoderInfo> list = findAudioEncoders();
    return list;
}

bool encoderHardware(const std::string& encoder) {
    for (const EncoderInfo& e : videoEncoders())
        if (e.name == encoder) return e.hardware;
    for (const Candidate& c : kVideoCandidates)
        if (encoder == c.name) return c.hardware;
    return false;
}

Codec codecOf(const std::string& encoder) {
    if (encoder == "libx264" || encoder == "libopenh264" || startsWith(encoder, "h264_")) return Codec::H264;
    if (encoder == "libx265" || startsWith(encoder, "hevc_")) return Codec::Hevc;
    return Codec::Mpeg2;
}

AudioCodec audioCodecOf(const std::string& encoder) {
    if (encoder == "aac") return AudioCodec::Aac;
    if (encoder == "mp2" || encoder == "mp2fixed") return AudioCodec::Mp2;
    if (encoder == "ac3" || encoder == "ac3_fixed") return AudioCodec::Ac3;
    return AudioCodec::None;
}

EncoderCaps capsOf(const std::string& encoder) {
    // Order: preset, zeroLatency, profile, bFrames, crf.
    if (encoder == "libx264") return {true, true, true, true, true};
    if (encoder == "libx265") return {true, true, false, true, true};
    if (encoder == "mpeg2video") return {false, false, false, true, false};
    // The TS muxer refuses the B-frame timestamps of the Media Foundation and VideoToolbox encoders.
    if (encoder == "libopenh264" || encoder == "h264_mf" || encoder == "h264_videotoolbox")
        return {false, false, true, false, false};
    if (encoder == "hevc_mf") return {};
    if (codecOf(encoder) == Codec::H264) return {false, false, true, true, false};
    return {};    // older GPUs refuse HEVC B-frames
}

std::string pickVideoEncoder(const std::string& wanted, const std::vector<EncoderInfo>& have) {
    for (const EncoderInfo& e : have)
        if (e.name == wanted) return wanted;
    const Codec codec = codecOf(wanted);
    for (const EncoderInfo& e : have)
        if (e.codec == codec) return e.name;
    return "mpeg2video";
}

const char* codecName(Codec c) {
    switch (c) {
    case Codec::H264: return "H.264";
    case Codec::Hevc: return "H.265";
    default: return "MPEG-2";
    }
}

const char* audioCodecName(AudioCodec c) {
    switch (c) {
    case AudioCodec::Aac: return "AAC";
    case AudioCodec::Mp2: return "MPEG-1 Layer II";
    case AudioCodec::Ac3: return "AC-3";
    default: return "-";
    }
}

int audioTrackCount(const Settings& s) {
    if (s.content == TsContent::VideoOnly || s.audioEncoder.empty()) return 0;
    if (s.content == TsContent::VideoAudio) return 1;
    return std::clamp(s.audioTracks, 2, 4);
}

std::string profileName(const std::string& encoder, int p) {
    p = std::clamp(p, 0, kNumProfiles - 1);
    if (encoder == "h264_amf" && p == 0) return "constrained_baseline";
    if (encoder == "h264_amf" || encoder == "libx264" || encoder == "h264_nvenc" || encoder == "h264_qsv" ||
        encoder == "h264_videotoolbox")
        return kProfiles[p];
    return "";
}

bool setupVideoEncoder(AVCodecContext* ctx, AVDictionary** opts, const AVCodec* codec, const std::string& encoder,
                       bool hwMode, const Settings& s, int W, int H, int fpsNum, int fpsDen, bool full) {
    const bool nvenc = endsWith(encoder, "_nvenc"), amf = endsWith(encoder, "_amf"), qsv = endsWith(encoder, "_qsv");
    const bool toolbox = endsWith(encoder, "_videotoolbox"), mf = endsWith(encoder, "_mf");
    const bool preferNv12 = nvenc || amf || qsv || toolbox || (mf && hwMode);
    const AVPixelFormat first = preferNv12 ? AV_PIX_FMT_NV12 : AV_PIX_FMT_YUV420P;
    const AVPixelFormat second = preferNv12 ? AV_PIX_FMT_YUV420P : AV_PIX_FMT_NV12;
    if (takesPixelFormat(codec, first)) ctx->pix_fmt = first;
    else if (takesPixelFormat(codec, second)) ctx->pix_fmt = second;
    else return false;

    ctx->width = W;
    ctx->height = H;
    ctx->framerate = AVRational{fpsNum, fpsDen};
    ctx->time_base = AVRational{fpsDen, fpsNum};
    ctx->sample_aspect_ratio = AVRational{1, 1};

    const EncoderCaps caps = capsOf(encoder);
    const double fps = double(fpsNum) / fpsDen;
    const int gop = s.frames == FrameTypes::IOnly ? 1 : std::max(1, int(std::lround(s.gopSeconds * fps)));
    int bFrames = full && s.frames == FrameTypes::IPB && caps.bFrames ? 2 : 0;
    if (caps.profile && s.profile <= 0) bFrames = 0;
    ctx->gop_size = gop;
    ctx->max_b_frames = std::min(bFrames, gop - 1);

    const int64_t rate = int64_t(effectiveVideoKbps(s)) * 1000;
    RateControl rc = s.rc;
    if (rc == RateControl::Crf && !caps.crf) rc = RateControl::ConstrainedVbr;

    int64_t mean = rate, minimum = 0, maximum = rate, buffer = rate;
    if (rc == RateControl::Cbr) {
        minimum = rate;
        if (encoder == "libx264") av_dict_set(opts, "nal-hrd", "cbr", 0);
        if (nvenc || (full && amf)) av_dict_set(opts, "rc", "cbr", 0);
        if (full && mf) av_dict_set(opts, "rate_control", "cbr", 0);
    } else if (rc == RateControl::ConstrainedVbr) {
        maximum = buffer = rate * 3 / 2;
        if (nvenc) av_dict_set(opts, "rc", "vbr", 0);
        if (full && amf) av_dict_set(opts, "rc", "vbr_peak", 0);
        if (full && mf) av_dict_set(opts, "rate_control", "pc_vbr", 0);
    } else {
        mean = 0;
        maximum = buffer = rate * 2;
        av_dict_set_int(opts, "crf", s.crf, 0);
    }
    if (codecOf(encoder) == Codec::Mpeg2) {
        const int64_t vbvCap = W <= 720 && H <= 576 ? 1835008 : 9781248;
        // vbv_delay is 16 bits at 90 kHz, so the buffer must drain within it.
        buffer = std::min({buffer, vbvCap, maximum * 7 / 10});
        // FFmpeg aborts in CBR when one picture outlasts vbv_delay; VBR headers avoid that.
        if (minimum > 0 && !mpeg2CbrHeaders(W, H, rate)) minimum = 0;
        ctx->rc_initial_buffer_occupancy = int(buffer * 3 / 4);
    }
    ctx->bit_rate = mean;
    ctx->rc_min_rate = minimum;
    ctx->rc_max_rate = maximum;
    ctx->rc_buffer_size = int(buffer);

    if (caps.preset) av_dict_set(opts, "preset", kPresets[std::clamp(s.preset, 0, kNumPresets - 1)], 0);
    if (caps.zeroLatency && s.zeroLatency) av_dict_set(opts, "tune", "zerolatency", 0);
    if (full && caps.profile) {
        const std::string name = profileName(encoder, s.profile);
        if (!name.empty()) av_dict_set(opts, "profile", name.c_str(), 0);
        else ctx->profile = kH264ProfileIds[std::clamp(s.profile, 0, kNumProfiles - 1)];
    }
    if (mf && hwMode) av_dict_set(opts, "hw_encoding", "1", 0);
    if (encoder == "libx264") av_dict_set(opts, "x264-params", "scenecut=0", 0);
    if (encoder == "libx265") {
        std::string params = "log-level=error:scenecut=0";
        if (rc == RateControl::Cbr) params += ":strict-cbr=1";
        av_dict_set(opts, "x265-params", params.c_str(), 0);
    }
    return true;
}

int sendToEncoder(AVCodecContext* ctx, const AVFrame* frame, AVPacket* pkt, const std::function<void(AVPacket*)>& take) {
    auto drain = [&]() {
        for (;;) {
            const int r = avcodec_receive_packet(ctx, pkt);
            if (r < 0) return r;
            take(pkt);
            av_packet_unref(pkt);
        }
    };
    auto pause = [] { std::this_thread::sleep_for(std::chrono::milliseconds(1)); };

    for (int tries = 0;; ++tries) {
        const int r = avcodec_send_frame(ctx, frame);
        if (r >= 0 || (!frame && r == AVERROR_EOF)) break;
        if (r != AVERROR(EAGAIN) || tries >= 2000) return r;
        const int d = drain();
        if (d != AVERROR(EAGAIN)) return d;
        pause();
    }
    if (frame) {
        drain();
        return 0;
    }
    for (int tries = 0; tries < 5000; ++tries) {
        const int d = drain();
        if (d == AVERROR_EOF) return 0;
        if (d != AVERROR(EAGAIN)) return d;
        pause();
    }
    return AVERROR(EAGAIN);
}

double bitsPerPixel(Codec c, FrameTypes f) {
    const double base = c == Codec::H264 ? 0.161 : c == Codec::Hevc ? 0.113 : 0.32;
    if (f == FrameTypes::IP) return base * 1.15;
    if (f == FrameTypes::IOnly) return base * (c == Codec::Mpeg2 ? 2.5 : 3.0);
    return base;
}

int macroblocks(int width, int height) { return ((std::max(1, width) + 15) / 16) * ((std::max(1, height) + 15) / 16); }

int minVideoKbps(const Settings& s) {
    if (codecOf(s.videoEncoder) != Codec::Mpeg2) return 10;
    const int64_t bits = int64_t(macroblocks(s.width, s.height)) * kMpeg2MinBitsPerMb;
    return std::max(10, int((bits + 9999) / 10000 * 10));
}

bool mpeg2CbrHeaders(int width, int height, int64_t bitsPerSecond) {
    return bitsPerSecond >= int64_t(macroblocks(width, height)) * kMpeg2CbrBitsPerMb;
}

int suggestVideoKbps(const Settings& s) {
    const double kbps = bitsPerPixel(codecOf(s.videoEncoder), s.frames) * s.width * s.height * std::max(0.1, s.fps) / 1000;
    return std::max({int(std::lround(kbps / 10)) * 10, 50, minVideoKbps(s)});
}

int effectiveVideoKbps(const Settings& s) {
    return std::max(minVideoKbps(s), s.autoBitrate ? suggestVideoKbps(s) : s.videoKbps);
}

Budget estimate(const Settings& s) {
    Budget b;
    b.video = effectiveVideoKbps(s);
    b.videoPeak = b.video * (s.rc == RateControl::Cbr ? 1.0 : s.rc == RateControl::ConstrainedVbr ? 1.5 : 2.0);
    const int tracks = audioTrackCount(s);
    b.audio = double(tracks) * s.audioKbps;

    // 4 header bytes for every 184 payload bytes of a TS packet.
    const auto header = [](double r) { return r * 4 / 184; };
    const double videoPes = std::max(0.1, s.fps) * (19 + 92) * 8 / 1000;
    const double audioPes = tracks * std::max(2.0, s.audioKbps * 1000.0 / 8 / 2930) * (14 + 92) * 8 / 1000;
    const double pcr = 25 * 8 * 8 / 1000.0;
    b.pesTs = header(b.video) + header(b.audio) + videoPes + audioPes + pcr;
    b.psiSi = (10 + 10 + 2) * 188 * 8 / 1000.0;    // PAT, PMT and SDT packets per second
    b.total = b.video + b.audio + b.pesTs + b.psiSi;
    b.peak = b.total + (b.videoPeak - b.video) + header(b.videoPeak - b.video);
    b.suggestedMux = int(std::ceil(b.peak * 1.03 / 10)) * 10;
    b.mux = s.autoMux ? b.suggestedMux : std::max(100, s.muxKbps);
    return b;
}

std::vector<std::string> checkSettings(const Settings& s, const Budget& b) {
    std::vector<std::string> out;
    const EncoderCaps caps = capsOf(s.videoEncoder);
    const bool wantsB = s.frames == FrameTypes::IPB;
    if (b.mux < b.peak) out.push_back("The mux rate is below the peak stream rate, so the muxer runs late and playback may stutter.");
    if (s.width % 2 || s.height % 2) out.push_back("4:2:0 video needs an even width and height.");
    if (wantsB && !caps.bFrames) out.push_back("This encoder makes no B-frames here, so I and P frames are used.");
    if (wantsB && caps.profile && s.profile == 0) out.push_back("The Baseline profile has no B-frames, so I and P frames are used.");
    if (s.rc == RateControl::Crf && !caps.crf) out.push_back("This encoder has no CRF mode, so constrained VBR is used.");
    if (codecOf(s.videoEncoder) == Codec::Mpeg2 && (s.width > 1920 || s.height > 1152))
        out.push_back("MPEG-2 video goes no higher than 1920x1152.");
    if (!s.autoBitrate && s.videoKbps < minVideoKbps(s))
        out.push_back("The video bitrate is under the MPEG-2 minimum for this picture size, so " +
                      rateText(minVideoKbps(s)) + " is used.");
    return out;
}

const char* paramLabel(Param p) {
    static const char* const labels[] = {
        "Video codec", "Video bitrate", "Resolution", "Frame rate", "GOP", "Frame types", "Profile", "Rate control",
        "Pixel format", "Encoder preset", "Latency tuning", "Audio codec", "Audio bitrate", "Sample rate",
        "Audio channels", "TS content", "TS mux rate", "Total TS rate", "Service"};
    const int i = int(p);
    return i >= 0 && i < int(Param::Count) ? labels[i] : "";
}

std::string paramValue(Param p, const Settings& s) {
    const EncoderCaps caps = capsOf(s.videoEncoder);
    const int tracks = audioTrackCount(s);
    char buf[64] = {};
    switch (p) {
    case Param::VideoCodec: return std::string(codecName(codecOf(s.videoEncoder))) + " (" + s.videoEncoder + ")";
    case Param::VideoBitrate:
        if (s.rc == RateControl::Crf && caps.crf) return "CRF " + std::to_string(s.crf);
        return rateText(effectiveVideoKbps(s));
    case Param::Resolution: return std::to_string(s.width) + "x" + std::to_string(s.height);
    case Param::FrameRate:
        std::snprintf(buf, sizeof buf, "%.*f fps", s.fps == std::floor(s.fps) ? 0 : 1, s.fps);
        return buf;
    case Param::Gop:
        if (s.frames == FrameTypes::IOnly) return "all-intra";
        std::snprintf(buf, sizeof buf, "%.1f s (%d frames)", s.gopSeconds,
                      std::max(1, int(std::lround(s.gopSeconds * s.fps))));
        return buf;
    case Param::FrameTypes:
        return s.frames == FrameTypes::IPB ? "I/P/B" : s.frames == FrameTypes::IP ? "I/P" : "I-only";
    case Param::Profile: return caps.profile ? kProfiles[std::clamp(s.profile, 0, kNumProfiles - 1)] : "-";
    case Param::RateControl:
        return s.rc == RateControl::Cbr ? "CBR" : s.rc == RateControl::ConstrainedVbr ? "Constrained VBR" : "VBR/CRF";
    case Param::PixelFormat: return "yuv420p 8-bit";
    case Param::Preset: return caps.preset ? kPresets[std::clamp(s.preset, 0, kNumPresets - 1)] : "-";
    case Param::Latency: return s.zeroLatency && caps.zeroLatency ? "zerolatency" : "default";
    case Param::AudioCodec: return tracks ? audioCodecName(audioCodecOf(s.audioEncoder)) : "no audio";
    case Param::AudioBitrate: return tracks ? rateText(s.audioKbps) : "-";
    case Param::SampleRate:
        std::snprintf(buf, sizeof buf, "%.1f kHz", s.sampleRate / 1000.0);
        return buf;
    case Param::Channels: return s.channels >= 2 ? "stereo" : "mono";
    case Param::TsContent: return tracks ? "video + " + std::to_string(tracks) + " audio" : std::string("video only");
    case Param::MuxRate: return rateText(estimate(s).mux);
    case Param::TotalRate: return rateText(estimate(s).total);
    case Param::Service: return s.serviceName + " (" + std::to_string(s.serviceId) + ")";
    case Param::Count: break;
    }
    return "";
}

std::string saveSettings(const Settings& s) {
    std::ostringstream o;
    o.imbue(std::locale::classic());
    o << "content=" << int(s.content) << "\nvenc=" << s.videoEncoder << "\nrc=" << int(s.rc)
      << "\nautobr=" << int(s.autoBitrate) << "\nvkbps=" << s.videoKbps << "\ncrf=" << s.crf << "\nfps=" << s.fps
      << "\nw=" << s.width << "\nh=" << s.height << "\ngop=" << s.gopSeconds << "\nframes=" << int(s.frames)
      << "\nprofile=" << s.profile << "\npreset=" << s.preset << "\nzerolat=" << int(s.zeroLatency)
      << "\naenc=" << s.audioEncoder << "\natracks=" << s.audioTracks << "\nakbps=" << s.audioKbps
      << "\narate=" << s.sampleRate << "\nach=" << s.channels << "\nautomux=" << int(s.autoMux)
      << "\nmux=" << s.muxKbps << "\nsid=" << s.serviceId << "\nautopid=" << int(s.autoPids)
      << "\npmtpid=" << s.pmtPid << "\nvpid=" << s.videoPid << "\napid=" << s.audioPid
      << "\nsname=" << s.serviceName << "\nsprov=" << s.provider << "\n";
    return o.str();
}

void loadSettings(const std::string& text, Settings& s) {
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        std::istringstream num(v);
        num.imbue(std::locale::classic());
        double d = 0;
        if (!(num >> d)) d = 0;
        const auto real = [d](double lo, double hi) { return std::clamp(d, lo, hi); };
        const auto whole = [&real](int lo, int hi) { return int(real(lo, hi)); };

        if (k == "content") s.content = TsContent(whole(0, 2));
        else if (k == "venc") { if (!v.empty()) s.videoEncoder = v; }
        else if (k == "rc") s.rc = RateControl(whole(0, 2));
        else if (k == "autobr") s.autoBitrate = d != 0;
        else if (k == "vkbps") s.videoKbps = whole(10, 100000);
        else if (k == "crf") s.crf = whole(0, 51);
        else if (k == "fps") s.fps = real(1, 60);
        else if (k == "w") s.width = whole(16, 3840) & ~1;
        else if (k == "h") s.height = whole(16, 2160) & ~1;
        else if (k == "gop") s.gopSeconds = real(0.1, 10);
        else if (k == "frames") s.frames = FrameTypes(whole(0, 2));
        else if (k == "profile") s.profile = whole(0, kNumProfiles - 1);
        else if (k == "preset") s.preset = whole(0, kNumPresets - 1);
        else if (k == "zerolat") s.zeroLatency = d != 0;
        else if (k == "aenc") s.audioEncoder = v;
        else if (k == "atracks") s.audioTracks = whole(2, 4);
        else if (k == "akbps") s.audioKbps = whole(16, 640);
        else if (k == "arate") s.sampleRate = whole(8000, 48000);
        else if (k == "ach") s.channels = whole(1, 2);
        else if (k == "automux") s.autoMux = d != 0;
        else if (k == "mux") s.muxKbps = whole(100, 200000);
        else if (k == "sid") s.serviceId = whole(1, 65535);
        else if (k == "autopid") s.autoPids = d != 0;
        else if (k == "pmtpid") s.pmtPid = whole(0x20, 0x1FFE);
        else if (k == "vpid") s.videoPid = whole(0x20, 0x1FFE);
        else if (k == "apid") s.audioPid = whole(0x20, 0x1FFA);
        else if (k == "sname") s.serviceName = v;
        else if (k == "sprov") s.provider = v;
    }
}

} // namespace dect2::vgen
