// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Digital video generator engine (see videogen.h): one worker thread takes pictures and sound from the chosen source, adds the overlay,
// encodes with FFmpeg and writes one MPEG transport stream.
#include "dect2/tv/videogen.h"
#include "dect2/audio/audioin.h"
#include "dect2/audio/videoin.h"
#include "dect2/common/thread_name.h"
#include "dect2/common/u8file.h"
#include "dect2/tv/tsout.h"
#include "dect2/tv/videogen_rtmp.h"
#include "dect2/common/diag.h"
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <set>
#include <mutex>
#include <system_error>
#include <thread>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/channel_layout.h>
#include <libavutil/opt.h>
#include <libswresample/swresample.h>
#include <libswscale/swscale.h>
}

namespace dect2::vgen {

namespace {

std::string avText(int code) {
    char b[AV_ERROR_MAX_STRING_SIZE] = {};
    av_strerror(code, b, sizeof b);
    return b;
}

// A YUV 4:2:0 picture without padding, even sizes
struct Yuv {
    int w = 0, h = 0;
    std::vector<uint8_t> y, u, v;
    void size(int nw, int nh) {
        w = nw; h = nh;
        y.resize((size_t)w * h);
        u.resize((size_t)(w / 2) * (h / 2));
        v.resize(u.size());
    }
    void black() {
        std::fill(y.begin(), y.end(), (uint8_t)16);
        std::fill(u.begin(), u.end(), (uint8_t)128);
        std::fill(v.begin(), v.end(), (uint8_t)128);
    }
};

// src into dst (already sized) as fitPlan says; black around it
void fitInto(const Yuv& src, Yuv& dst, Fit fit, SwsContext*& sws) {
    dst.black();
    if (src.w < 2 || src.h < 2) return;
    const FitPlan f = fitPlan(src.w, src.h, dst.w, dst.h, fit);
    if (f.sw < 2 || f.sh < 2 || f.dw < 2 || f.dh < 2) return;
    sws = sws_getCachedContext(sws, f.sw, f.sh, AV_PIX_FMT_YUV420P, f.dw, f.dh, AV_PIX_FMT_YUV420P, SWS_BICUBIC, nullptr, nullptr, nullptr);
    if (!sws) return;
    const int scw = src.w / 2, dcw = dst.w / 2;
    const uint8_t* sp[3] = {src.y.data() + (size_t)f.sy * src.w + f.sx,
                            src.u.data() + (size_t)(f.sy / 2) * scw + f.sx / 2,
                            src.v.data() + (size_t)(f.sy / 2) * scw + f.sx / 2};
    const int ss[3] = {src.w, scw, scw};
    uint8_t* dp[3] = {dst.y.data() + (size_t)f.dy * dst.w + f.dx,
                      dst.u.data() + (size_t)(f.dy / 2) * dcw + f.dx / 2,
                      dst.v.data() + (size_t)(f.dy / 2) * dcw + f.dx / 2};
    const int ds[3] = {dst.w, dcw, dcw};
    sws_scale(sws, sp, ss, 0, f.sh, dp, ds);
}

// One stream (the pictures or the sound) of a media file, decoded frame by frame
struct MediaReader {
    AVFormatContext* fc = nullptr;
    AVCodecContext* dec = nullptr;
    AVFrame* frame = nullptr;
    AVPacket* pkt = nullptr;
    SwsContext* sws = nullptr;
    SwrContext* swr = nullptr;
    int si = -1;
    int rate = 48000;
    int loops = 0, framesThisLoop = 0;
    double loopBase = 0, lastT = 0, frameDur = 0.04, startT = 0;
    bool loopFile = true;   // false: next() ends at the end of the file (a playlist moves on to the next one)
    MediaReader() = default;
    MediaReader(const MediaReader&) = delete;
    MediaReader& operator=(const MediaReader&) = delete;
    ~MediaReader() { release(); }
    void release() {
        av_frame_free(&frame);
        av_packet_free(&pkt);
        avcodec_free_context(&dec);
        avformat_close_input(&fc);
        swr_free(&swr);
        sws_freeContext(sws);
        sws = nullptr; fc = nullptr; dec = nullptr; si = -1;
        loops = 0; framesThisLoop = 0; loopBase = lastT = 0; frameDur = 0.04;
        startT = 0;
    }

    bool open(const std::string& path, bool video, int sampleRate, std::string& err) {
        release();
        rate = sampleRate;
        auto no = [&](const std::string& why) { err = "cannot open " + path + ": " + why; release(); return false; };
        int r = avformat_open_input(&fc, path.c_str(), nullptr, nullptr);
        if (r < 0) return no(avText(r));
        r = avformat_find_stream_info(fc, nullptr);
        if (r < 0) return no(avText(r));
        r = av_find_best_stream(fc, video ? AVMEDIA_TYPE_VIDEO : AVMEDIA_TYPE_AUDIO, -1, -1, nullptr, 0);
        if (r < 0) return no(video ? "it has no pictures" : "it has no sound");
        si = r;
        const AVStream* stream = fc->streams[si];
        const AVCodec* codec = avcodec_find_decoder(stream->codecpar->codec_id);
        if (!codec) return no("no decoder for it");
        dec = avcodec_alloc_context3(codec);
        frame = av_frame_alloc();
        pkt = av_packet_alloc();
        if (!dec || !frame || !pkt) return no("out of memory");
        r = avcodec_parameters_to_context(dec, stream->codecpar);
        if (r >= 0) r = avcodec_open2(dec, codec, nullptr);
        if (r < 0) return no(avText(r));
        if (stream->avg_frame_rate.num > 0 && stream->avg_frame_rate.den > 0) frameDur = 1.0 / av_q2d(stream->avg_frame_rate);
        if (stream->start_time != AV_NOPTS_VALUE) startT = stream->start_time * av_q2d(stream->time_base);
        return true;
    }

    // The next decoded frame; with loopFile the file starts again at its end
    bool next() {
        if (!dec) return false;
        for (;;) {
            int r = avcodec_receive_frame(dec, frame);
            if (r >= 0) { framesThisLoop++; return true; }
            if (r == AVERROR(EAGAIN)) {
                if (av_read_frame(fc, pkt) >= 0) {
                    if (pkt->stream_index == si) avcodec_send_packet(dec, pkt);   // a damaged packet is skipped
                    av_packet_unref(pkt);
                } else {
                    avcodec_send_packet(dec, nullptr);   // end of the file: drain the decoder
                }
            } else {
                if (framesThisLoop == 0 || !loopFile) return false;   // nothing came out of the last pass: looping would never end
                if (av_seek_frame(fc, -1, fc->start_time != AV_NOPTS_VALUE ? fc->start_time : 0, AVSEEK_FLAG_BACKWARD) < 0) return false;
                avcodec_flush_buffers(dec);
                loops++;
                framesThisLoop = 0;
                loopBase = lastT + frameDur;
            }
        }
    }

    // Stream time of the frame next() has just given; it never goes back
    double frameTime() {
        const int64_t ts = frame->best_effort_timestamp;
        double t;
        if (ts != AV_NOPTS_VALUE) t = loopBase + ts * av_q2d(fc->streams[si]->time_base) - startT;
        else t = framesThisLoop <= 1 ? loopBase : lastT + frameDur;
        lastT = std::max(lastT, t);
        return lastT;
    }

    bool toYuv(Yuv& out) {
        const int w = frame->width & ~1, h = frame->height & ~1;
        if (w < 2 || h < 2) return false;
        sws = sws_getCachedContext(sws, w, h, (AVPixelFormat)frame->format, w, h, AV_PIX_FMT_YUV420P, SWS_BICUBIC, nullptr, nullptr, nullptr);
        if (!sws) return false;
        out.size(w, h);
        uint8_t* dp[3] = {out.y.data(), out.u.data(), out.v.data()};
        const int ds[3] = {w, w / 2, w / 2};
        sws_scale(sws, frame->data, frame->linesize, 0, h, dp, ds);
        return true;
    }

    // Decodes one frame and appends it as stereo float at `rate`
    bool audioInto(std::vector<float>& fifo) {
        if (!next()) return false;
        if (!swr) {
            AVChannelLayout in = {}, stereo = {};
            if (frame->ch_layout.order == AV_CHANNEL_ORDER_UNSPEC) av_channel_layout_default(&in, frame->ch_layout.nb_channels);
            else av_channel_layout_copy(&in, &frame->ch_layout);
            av_channel_layout_default(&stereo, 2);
            const int r = swr_alloc_set_opts2(&swr, &stereo, AV_SAMPLE_FMT_FLT, rate, &in, (AVSampleFormat)frame->format, frame->sample_rate, 0, nullptr);
            av_channel_layout_uninit(&in);
            if (r < 0 || swr_init(swr) < 0) { swr_free(&swr); return false; }
        }
        const int room = swr_get_out_samples(swr, frame->nb_samples);
        if (room <= 0) return true;
        const size_t had = fifo.size();
        fifo.resize(had + (size_t)room * 2);
        uint8_t* dp[1] = {reinterpret_cast<uint8_t*>(fifo.data() + had)};
        const int got = swr_convert(swr, dp, room, (const uint8_t**)frame->extended_data, frame->nb_samples);
        fifo.resize(had + (size_t)std::max(0, got) * 2);
        return true;
    }
};

// Where the muxer's bytes go: a file, the transmitter's queue or the network; nowhere when none is set
struct TsSink {
    FILE* f = nullptr;
    OutputManager* net = nullptr;
    int hubId = 0;               // Output::Transmitter: the queue of this generator (videogen_hub.cpp)
    std::vector<uint8_t> part;   // the start of a packet that is not whole yet
    uint64_t bytes = 0;
    bool failed = false;
    void write(const uint8_t* data, size_t n) {
        bytes += n;
        if (f && std::fwrite(data, 1, n, f) != n) failed = true;
        if (hubId > 0) {
            part.insert(part.end(), data, data + n);
            const size_t whole = part.size() / 188;
            if (whole) {
                generatorPush(hubId, part.data(), whole);
                part.erase(part.begin(), part.begin() + (std::ptrdiff_t)(whole * 188));
            }
        } else if (net) {
            part.insert(part.end(), data, data + n);
            const size_t whole = part.size() / 188;
            if (whole) {
                net->packets(part.data(), whole, nullptr);
                part.erase(part.begin(), part.begin() + (std::ptrdiff_t)(whole * 188));
            }
        }
    }
    bool close() {
        const bool ok = !f || std::fclose(f) == 0;
        f = nullptr;
        return ok;
    }
    ~TsSink() { close(); }
};

#if LIBAVFORMAT_VERSION_MAJOR >= 61
int writeTs(void* opaque, const uint8_t* buf, int n) {
#else
int writeTs(void* opaque, uint8_t* buf, int n) {
#endif
    TsSink* sink = static_cast<TsSink*>(opaque);
    sink->write(buf, (size_t)n);
    return sink->failed ? AVERROR(EIO) : n;
}

AVSampleFormat firstSampleFormat(const AVCodec* codec) {
    const AVSampleFormat* list = nullptr;
#if LIBAVCODEC_VERSION_INT >= AV_VERSION_INT(61, 13, 100)
    const void* got = nullptr;
    int count = 0;
    if (avcodec_get_supported_config(nullptr, codec, AV_CODEC_CONFIG_SAMPLE_FORMAT, 0, &got, &count) >= 0 && count > 0)
        list = static_cast<const AVSampleFormat*>(got);
#else
    list = codec->sample_fmts;
#endif
    return list && list[0] != AV_SAMPLE_FMT_NONE ? list[0] : AV_SAMPLE_FMT_FLTP;
}

// One block of stereo float into an encoder frame (1 or 2 channels, float or 16 bit, packed or planar)
void fillAudio(AVFrame* fr, const float* stereo, int n, int channels) {
    const AVSampleFormat fmt = (AVSampleFormat)fr->format;
    const bool planar = fmt == AV_SAMPLE_FMT_FLTP || fmt == AV_SAMPLE_FMT_S16P;
    const bool isFloat = fmt == AV_SAMPLE_FMT_FLT || fmt == AV_SAMPLE_FMT_FLTP;
    for (int i = 0; i < n; i++) {
        for (int ch = 0; ch < channels; ch++) {
            float x = channels == 1 ? 0.5f * (stereo[2 * i] + stereo[2 * i + 1]) : stereo[2 * i + ch];
            x = std::clamp(x, -1.0f, 1.0f);
            uint8_t* plane = fr->data[planar ? ch : 0];
            const int at = planar ? i : i * channels + ch;
            if (isFloat) reinterpret_cast<float*>(plane)[at] = x;
            else reinterpret_cast<int16_t*>(plane)[at] = (int16_t)std::lround(x * 32767.0f);
        }
    }
}

struct Track {
    AVCodecContext* ctx = nullptr;
    AVStream* stream = nullptr;
    AVFrame* frame = nullptr;
};

// The encoders and the muxer of one run, freed together
struct Libav {
    AVCodecContext* video = nullptr;
    AVStream* videoStream = nullptr;
    AVFrame* videoFrame = nullptr;
    std::vector<Track> audio;
    AVFormatContext* mux = nullptr;
    AVIOContext* io = nullptr;
    AVPacket* pkt = nullptr;
    ~Libav() {
        av_packet_free(&pkt);
        av_frame_free(&videoFrame);
        avcodec_free_context(&video);
        for (Track& t : audio) { av_frame_free(&t.frame); avcodec_free_context(&t.ctx); }
        avformat_free_context(mux);
        if (io) { av_freep(&io->buffer); avio_context_free(&io); }
    }
};

// Takes the transmitter's queue rate back on every way out of a run
struct RateGuard {
    int id = 0;
    ~RateGuard() { if (id > 0) generatorSetRate(id, 0); }
};

} // namespace

FitPlan fitPlan(int srcW, int srcH, int dstW, int dstH, Fit f) {
    srcW &= ~1; srcH &= ~1; dstW &= ~1; dstH &= ~1;
    FitPlan p;
    p.sw = srcW; p.sh = srcH; p.dw = dstW; p.dh = dstH;
    if (f == Fit::Stretch || srcW <= 0 || srcH <= 0 || dstW <= 0 || dstH <= 0) return p;
    const double sa = (double)srcW / srcH, da = (double)dstW / dstH;
    auto even = [](double x, int cap) { return std::min((int)std::lround(x) & ~1, cap); };
    if (f == Fit::Letterbox) {
        if (sa > da) { p.dh = even(dstW / sa, dstH); p.dy = ((dstH - p.dh) / 2) & ~1; }
        else { p.dw = even(dstH * sa, dstW); p.dx = ((dstW - p.dw) / 2) & ~1; }
    } else {
        if (sa > da) { p.sw = even(srcH * da, srcW); p.sx = ((srcW - p.sw) / 2) & ~1; }
        else { p.sh = even(srcW / da, srcH); p.sy = ((srcH - p.sh) / 2) & ~1; }
    }
    return p;
}

// The same picture as the transmitter's demo stream, designed at 640x360 and 25 pictures a second
void drawTestCard(uint8_t* y, int ys, uint8_t* u, int us, uint8_t* v, int vs, int W, int H, int n, double fps, int picture) {
    if (W <= 0 || H <= 0) return;
    static const uint8_t barY[8] = {235, 210, 170, 145, 106, 81, 41, 16};
    static const uint8_t barU[8] = {128, 16, 166, 54, 202, 90, 240, 128};
    static const uint8_t barV[8] = {128, 146, 16, 34, 222, 240, 110, 128};
    struct Px { uint8_t y, u, v; };
    const double t = fps > 0 ? n / fps : 0.0, k = H / 360.0;
    const int square = std::max(2, (int)std::lround(40 * k));
    const int64_t scroll = (int64_t)n * std::max(1, (int)std::lround(2 * k));
    const int64_t sweep = (int64_t)n * std::max(1, (int)std::lround(6 * k));
    const double bx = W * (0.5 + 0.42 * std::sin(1.3 * t)), by = H * (0.62 + 0.17 * std::sin(2.9 * t));
    const double inner = std::lround(14 * k), outer = std::lround(46 * k);
    auto grey = [&](int col, int m, int64_t offset) { return Px{(uint8_t)(16 + (int)(((int64_t)col * m + offset) % W) * 219 / W), 128, 128}; };
    auto pixel = [&](int col, int row) -> Px {
        if (picture == 2) return grey(col, 1, 0);
        if (picture == 1 || row < 0.38 * H) {
            const int b = col * 8 / W;
            return Px{barY[b], barU[b], barV[b]};
        }
        if (row < 0.44 * H) return grey(col, 3, sweep);
        const double d = std::hypot(col - bx, row - by);
        if (d < inner) return Px{235, 128, 128};
        if (d < outer) return Px{210, 90, 170};
        const bool odd = (((col + scroll) / square + row / square) & 1) != 0;
        return odd ? Px{70, 134, 122} : Px{52, 128, 128};
    };
    for (int row = 0; row < H; row++) {
        for (int col = 0; col < W; col++) {
            const Px p = pixel(col, row);
            y[(size_t)row * ys + col] = p.y;
            if (!(row & 1) && !(col & 1) && row / 2 < H / 2 && col / 2 < W / 2) {
                u[(size_t)(row / 2) * us + col / 2] = p.u;
                v[(size_t)(row / 2) * vs + col / 2] = p.v;
            }
        }
    }
    // a bar that fills once a second
    const int margin = std::max(1, (int)std::lround(20 * k));
    const int period = std::max(1, (int)std::lround(fps));
    const int length = std::max(0, (int)((int64_t)(n % period) * (W - 2 * margin) / period));
    const int top = std::max(0, H - (int)std::lround(22 * k)), bottom = std::min(H, H - (int)std::lround(12 * k));
    for (int row = top; row < bottom; row++)
        for (int col = margin; col < std::min(W, margin + length); col++) y[(size_t)row * ys + col] = 235;
}

bool isMulticast(const std::string& host) {
    const int first = std::atoi(host.c_str());
    return first >= 224 && first <= 239;
}

double mediaSeconds(const std::string& path) {
    if (path.empty()) return 0;
    AVFormatContext* fc = nullptr;
    if (avformat_open_input(&fc, path.c_str(), nullptr, nullptr) < 0) return 0;
    double s = 0;
    if (avformat_find_stream_info(fc, nullptr) >= 0 && fc->duration != AV_NOPTS_VALUE && fc->duration > 0) s = (double)fc->duration / AV_TIME_BASE;
    avformat_close_input(&fc);
    return s;
}

std::string streamUrl(Output o, const std::string& host, int port) {
    if (o == Output::File || o == Output::Transmitter) return std::string();
    return (o == Output::Rtp ? "rtp://" : "udp://") + host + ":" + std::to_string(port);
}

std::string vlcOpenUrl(Output o, const std::string& host, int port) {
    if (o == Output::File || o == Output::Transmitter) return std::string();
    return (o == Output::Rtp ? "rtp://@" : "udp://@") + (isMulticast(host) ? host : std::string()) + ":" + std::to_string(port);
}

static std::string lowerExt(const std::string& path) {
    std::string e = std::filesystem::path(path).extension().string();
    for (char& ch : e) ch = (char)std::tolower((unsigned char)ch);
    return e;
}
AudioSource audioForSource(Source source, AudioSource current) {
    if (source == Source::VideoFile || source == Source::Rtmp) return current == AudioSource::Tone || current == AudioSource::Silence ? AudioSource::FromFile : current;
    return current == AudioSource::FromFile ? AudioSource::Tone : current;
}

MediaKind mediaKind(const std::string& path) {
    static const std::set<std::string> pic = {".png", ".jpg", ".jpeg", ".bmp", ".gif", ".tif", ".tiff", ".webp", ".ppm", ".pgm", ".pnm"};
    static const std::set<std::string> vid = {".mp4", ".m4v", ".mov", ".mkv", ".avi", ".webm", ".ts", ".m2ts", ".mts", ".mpg", ".mpeg", ".vob", ".wmv", ".flv", ".ogv", ".3gp"};
    static const std::set<std::string> aud = {".wav", ".mp3", ".flac", ".ogg", ".oga", ".opus", ".m4a", ".aac", ".wma", ".aif", ".aiff", ".mp2", ".ac3"};
    const std::string e = lowerExt(path);
    if (pic.count(e)) return MediaKind::Picture;
    if (vid.count(e)) return MediaKind::Video;
    if (aud.count(e)) return MediaKind::Audio;
    return MediaKind::Unknown;
}
std::vector<std::string> listMedia(const std::string& path, MediaKind kind) {
    namespace fsx = std::filesystem;
    std::vector<std::string> out;
    std::error_code ec;
    if (path.empty()) return out;
    if (fsx::is_directory(fsx::path(path), ec)) {
        for (const auto& de : fsx::directory_iterator(fsx::path(path), ec)) {
            std::error_code e2;
            if (!de.is_regular_file(e2)) continue;
            if (mediaKind(de.path().string()) == kind) out.push_back(de.path().string());
        }
        auto key = [](const std::string& x) { std::string k = fsx::path(x).filename().string(); for (char& ch : k) ch = (char)std::tolower((unsigned char)ch); return k; };
        std::sort(out.begin(), out.end(), [&](const std::string& a, const std::string& b) { return key(a) < key(b); });
    } else if (fsx::exists(fsx::path(path), ec)) {
        out.push_back(path);
    }
    return out;
}

MediaKind dropKind(const std::string& path) {
    std::error_code ec;
    if (!std::filesystem::is_directory(std::filesystem::path(path), ec)) return mediaKind(path);
    for (MediaKind k : {MediaKind::Picture, MediaKind::Video, MediaKind::Audio})
        if (!listMedia(path, k).empty()) return k;
    return MediaKind::Unknown;
}

struct VideoGenerator::Impl {
    mutable std::mutex mu;
    std::condition_variable cv;
    std::thread th;
    std::atomic<bool> stopReq{false};
    GenStats st;
    Layout layout;
    uint64_t layoutSerial = 0;
    std::vector<uint8_t> shot;   // the preview picture, RGBA
    int shotW = 0, shotH = 0;
    uint64_t shotSerial = 0;

    void run(const GenConfig& c);
    void fail(const std::string& e) { DIAG_ERROR(753702, "The video generator stopped with an error: %s.", e.c_str()); std::lock_guard<std::mutex> lk(mu); if (st.error.empty()) st.error = e; }
};

void VideoGenerator::Impl::run(const GenConfig& c) {
    const Settings& s = c.enc;
    const int W = s.width & ~1, H = s.height & ~1;
    const AVRational rateQ = av_d2q(std::clamp(s.fps, 0.5, 120.0), 1001);
    const double fps = av_q2d(rateQ);
    const bool live = c.source == Source::Camera || c.source == Source::Rtmp || c.output != Output::File || c.previewOnly;
    const int64_t total = c.output == Output::File && !c.previewOnly ? std::max<int64_t>(1, std::llround(c.seconds * fps)) : 0;
    const Budget budget = estimate(s);
    const std::string venc = pickVideoEncoder(s.videoEncoder, videoEncoders());
    std::vector<ArgOpt> userOpts;
    { std::string aerr; parseEncoderArgs(c.ffmpegArgs, userOpts, aerr); }   // already checked in start()
    const int tracks = c.previewOnly ? 0 : audioTrackCount(s);
    std::string aenc;
    if (tracks > 0) {
        for (const EncoderInfo& e : audioEncoders())
            if (e.name == s.audioEncoder) aenc = e.name;
        if (aenc.empty() && !audioEncoders().empty()) aenc = audioEncoders().front().name;
        if (aenc.empty()) { fail("this FFmpeg has no sound encoder; set the stream to video only"); return; }
    }
    { std::lock_guard<std::mutex> lk(mu); st.videoEncoder = venc; st.audioEncoder = aenc; }

    VideoIn camera;
    RtmpInput rtmp;
    AudioIn mic;
    MediaReader vfile, afile;
    Yuv still, src, base, out;
    base.size(W, H);
    base.black();
    std::string err;
    std::vector<std::string> vlist, alist;   // the picture / video files and the sound files, in play order
    size_t vidx = 0, aidx = 0;
    if (c.source == Source::Camera && !camera.start(VideoIn::Camera, c.cameraId, err)) { fail(err.empty() ? "cannot open the camera" : err); return; }
    if (c.source == Source::Rtmp && !rtmp.start(c.rtmpUrl, s.sampleRate, err)) { fail(err.empty() ? "cannot start the RTMP server" : err); return; }
    if (c.source == Source::Picture || c.source == Source::VideoFile) {
        vlist = listMedia(c.path, c.source == Source::Picture ? MediaKind::Picture : MediaKind::Video);
        if (vlist.empty()) { fail("no " + std::string(c.source == Source::Picture ? "pictures" : "videos") + " in " + c.path); return; }
        if (!vfile.open(vlist[0], true, s.sampleRate, err)) { fail(err); return; }
        vfile.loopFile = vlist.size() < 2 && c.loop && c.source != Source::Picture;
        if (c.source == Source::Picture) {
            if (!vfile.next() || !vfile.toYuv(still)) { fail("cannot decode the picture " + vlist[0]); return; }

        } else if (vlist.size() > 1 || !c.loop) {
            vfile.loopFile = false;
        }
    }
    bool fileSound = false;
    if (tracks > 0 && (c.audio == AudioSource::AudioFile || (c.audio == AudioSource::FromFile && c.source == Source::VideoFile))) {
        std::string aerr;
        if (c.audio == AudioSource::AudioFile) alist = listMedia(c.audioPath, MediaKind::Audio);
        else alist = vlist;
        if (c.audio == AudioSource::AudioFile && alist.empty()) { fail("no sound files in " + c.audioPath); return; }
        if (!alist.empty()) {
            fileSound = afile.open(alist[0], false, s.sampleRate, aerr);   // a file without sound gives silence
            if (c.audio == AudioSource::AudioFile && !fileSound) { fail(aerr); return; }
            afile.loopFile = alist.size() < 2 && c.loop;
        }
    }
    if (tracks > 0 && c.audio == AudioSource::Microphone && !mic.start(AudioIn::Mic, s.sampleRate, c.micId, 0, err)) { fail(err.empty() ? "cannot open the microphone" : err); return; }

    std::unique_ptr<OutputManager> net;
    TsSink sink;
    RateGuard rateGuard;
    if (!c.previewOnly && c.output == Output::File) {
        sink.f = u8fopen(c.tsPath, "wb");
        if (!sink.f) { fail("cannot write " + c.tsPath + ": " + std::strerror(errno)); return; }
    } else if (!c.previewOnly && c.output == Output::Transmitter) {
        sink.hubId = c.instanceId;
        generatorClear(c.instanceId);
        generatorSetRate(c.instanceId, budget.mux * 1000.0);
        rateGuard.id = c.instanceId;
    } else if (!c.previewOnly) {
        net = std::make_unique<OutputManager>();
        OutputConfig oc;
        oc.udp = true;
        oc.host = c.host;
        oc.port = c.port;
        oc.ttl = c.ttl;
        oc.rtp = c.output == Output::Rtp;
        net->configure(oc);
        const std::string ne = net->stats().error;
        if (!ne.empty()) { fail(ne); return; }
        sink.net = net.get();
    }

    Libav av;
    av.pkt = av_packet_alloc();
    {
        const AVCodec* codec = avcodec_find_encoder_by_name(venc.c_str());
        if (!codec) { fail("this FFmpeg has no video encoder called " + venc); return; }
        const bool hwMode = encoderHardware(venc);
        bool badFormat = false;
        auto attempt = [&](bool full) {
            avcodec_free_context(&av.video);
            av.video = avcodec_alloc_context3(codec);
            if (!av.video) return AVERROR(ENOMEM);
            AVDictionary* o = nullptr;
            if (!setupVideoEncoder(av.video, &o, codec, venc, hwMode, s, W, H, rateQ.num, rateQ.den, full)) {
                badFormat = true;
                av_dict_free(&o);
                return AVERROR(EINVAL);
            }
            for (const ArgOpt& a : userOpts) av_dict_set(&o, a.key.c_str(), a.value.c_str(), 0);   // the user's own encoder options win
            const int r = avcodec_open2(av.video, codec, &o);
            if (r >= 0 && o) {   // options the encoder did not know are left in the dictionary: say so
                std::string bad;
                for (const AVDictionaryEntry* e = nullptr; (e = av_dict_iterate(o, e));) bad += (bad.empty() ? "-" : " -") + std::string(e->key);
                std::lock_guard<std::mutex> lk(mu);
                st.notice = (st.notice.empty() ? "" : st.notice + "; ") + venc + " did not use " + bad;
            }
            av_dict_free(&o);
            return r;
        };
        int r = attempt(true);
        if (r < 0 && !badFormat) {
            const std::string first = avText(r);
            { std::lock_guard<std::mutex> lk(mu); st.notice = venc + " refused the profile, B-frames or rate control mode (" + first + "), so it runs without them"; }
            r = attempt(false);
            if (r < 0 && !badFormat) {
                const std::string second = avText(r);
                fail("the video encoder " + venc + " does not open: " + first + (second == first ? "" : "; " + second));
                return;
            }
        }
        if (badFormat) { fail("the video encoder " + venc + " takes neither YUV420 nor NV12"); return; }
    }
    av.videoFrame = av_frame_alloc();
    if (!av.videoFrame || !av.pkt) { fail("out of memory"); return; }
    av.videoFrame->format = av.video->pix_fmt;
    av.videoFrame->width = W;
    av.videoFrame->height = H;
    if (av_frame_get_buffer(av.videoFrame, 0) < 0) { fail("out of memory"); return; }

    int fs = 1152;
    const int channels = std::clamp(s.channels, 1, 2);
    if (!c.previewOnly) {
        if (avformat_alloc_output_context2(&av.mux, nullptr, "mpegts", nullptr) < 0 || !av.mux) { fail("this FFmpeg cannot write MPEG transport streams"); return; }
        constexpr int kIoSize = 188 * 64;
        uint8_t* buffer = (uint8_t*)av_malloc(kIoSize);
        if (buffer) av.io = avio_alloc_context(buffer, kIoSize, 1, &sink, nullptr, writeTs, nullptr);
        if (!av.io) { av_free(buffer); fail("out of memory"); return; }
        av.mux->pb = av.io;
        av.mux->flags |= AVFMT_FLAG_CUSTOM_IO;
        av.mux->max_delay = 700000;
        av_dict_set(&av.mux->metadata, "service_name", s.serviceName.c_str(), 0);
        av_dict_set(&av.mux->metadata, "service_provider", s.provider.c_str(), 0);

        av.videoStream = avformat_new_stream(av.mux, nullptr);
        if (!av.videoStream || avcodec_parameters_from_context(av.videoStream->codecpar, av.video) < 0) { fail("out of memory"); return; }
        av.videoStream->time_base = av.video->time_base;
        if (!s.autoPids) av.videoStream->id = s.videoPid;

        const AVCodec* codec = tracks > 0 ? avcodec_find_encoder_by_name(aenc.c_str()) : nullptr;
        if (tracks > 0 && !codec) { fail("this FFmpeg has no sound encoder called " + aenc); return; }
        for (int k = 0; k < tracks; k++) {
            av.audio.emplace_back();
            Track& t = av.audio.back();
            t.ctx = avcodec_alloc_context3(codec);
            t.frame = av_frame_alloc();
            if (!t.ctx || !t.frame) { fail("out of memory"); return; }
            t.ctx->sample_fmt = firstSampleFormat(codec);
            const AVSampleFormat fmt = t.ctx->sample_fmt;
            if (fmt != AV_SAMPLE_FMT_FLT && fmt != AV_SAMPLE_FMT_FLTP && fmt != AV_SAMPLE_FMT_S16 && fmt != AV_SAMPLE_FMT_S16P) {
                fail("the sound encoder " + aenc + " wants a sample format the generator does not make");
                return;
            }
            t.ctx->sample_rate = s.sampleRate;
            t.ctx->bit_rate = (int64_t)s.audioKbps * 1000;
            av_channel_layout_default(&t.ctx->ch_layout, channels);
            t.ctx->time_base = AVRational{1, s.sampleRate};
            const int r = avcodec_open2(t.ctx, codec, nullptr);
            if (r < 0) { fail("the sound encoder " + aenc + " does not open: " + avText(r)); return; }
            if (t.ctx->frame_size > 0) fs = t.ctx->frame_size;
            t.frame->format = fmt;
            t.frame->nb_samples = fs;
            t.frame->sample_rate = s.sampleRate;
            if (av_channel_layout_copy(&t.frame->ch_layout, &t.ctx->ch_layout) < 0 || av_frame_get_buffer(t.frame, 0) < 0) { fail("out of memory"); return; }
            t.stream = avformat_new_stream(av.mux, nullptr);
            if (!t.stream || avcodec_parameters_from_context(t.stream->codecpar, t.ctx) < 0) { fail("out of memory"); return; }
            t.stream->time_base = t.ctx->time_base;
            if (!s.autoPids) t.stream->id = s.audioPid + k;
            if (tracks > 1) av_dict_set(&t.stream->metadata, "title", ("Track " + std::to_string(k + 1)).c_str(), 0);
        }

        AVDictionary* mo = nullptr;
        av_dict_set_int(&mo, "muxrate", (int64_t)budget.mux * 1000, 0);
        av_dict_set_int(&mo, "mpegts_service_id", s.serviceId, 0);
        av_dict_set(&mo, "pcr_period", "40", 0);
        av_dict_set(&mo, "pat_period", "0.1", 0);
        av_dict_set(&mo, "sdt_period", "0.5", 0);
        if (!s.autoPids) av_dict_set_int(&mo, "mpegts_pmt_start_pid", s.pmtPid, 0);
        const int r = avformat_write_header(av.mux, &mo);
        av_dict_free(&mo);
        if (r < 0) { fail("the muxer cannot start: " + avText(r)); return; }
    }

    bool dead = false;   // an error: end the run without finishing the stream
    auto outputOk = [&]() {
        std::string e;
        if (sink.failed) e = "cannot write " + c.tsPath;
        else if (net) e = net->stats().error;
        if (e.empty()) return true;
        fail(e);
        dead = true;
        return false;
    };
    // sends a picture or sound frame (null: flush) and writes what comes out
    auto encode = [&](AVCodecContext* ctx, AVStream* stream, const AVFrame* fr, const std::string& name) {
        int muxError = 0;
        const int r = sendToEncoder(ctx, fr, av.pkt, [&](AVPacket* p) {
            if (ctx == av.video && p->duration == 0) p->duration = 1;
            av_packet_rescale_ts(p, ctx->time_base, stream->time_base);
            p->stream_index = stream->index;
            const int w = av_interleaved_write_frame(av.mux, p);
            if (w < 0 && muxError == 0) muxError = w;
        });
        if (!outputOk()) return false;
        if (muxError < 0) fail("the muxer refused a packet from " + name + ": " + avText(muxError));
        else if (r < 0) fail("the encoder " + name + " failed: " + avText(r));
        else return true;
        dead = true;
        return false;
    };

    OverlayRenderer renderer;
    renderer.setFont(c.font);
    Layout shown;
    uint64_t shownSerial = 0;
    bool rolling = false;
    std::vector<uint8_t> overlayRgba;

    SwsContext* fitSws = nullptr;
    SwsContext* shotSws = nullptr;
    std::vector<float> fifo, block((size_t)fs * 2);
    int64_t samples = 0;     // sound encoded so far
    double phase = 0;
    uint64_t rtmpSerial = 0;
    bool haveRtmp = false;
    bool haveFileFrame = false, firstFile = true, pending = false, fileEnded = false, lastShown = false;
    double pendingT = 0;
    int late = 0;
    int64_t frames = 0;
        bool listDone = false;      // loop off and the last file has ended: the stream ends too
        double slideT = 0;          // a folder of pictures: when the next one is due
        auto openVideo = [&](size_t i, double at) {
            vfile.release();
            std::string e;
            if (!vfile.open(vlist[i], true, s.sampleRate, e)) return false;
            vfile.loopFile = false;
            vfile.loopBase = at;
            return true;
        };
        // the next decoded frame of the video playlist (a single looped file loops inside the reader)
        auto nextVideoFrame = [&](double at) {
            if (vfile.next()) return true;
            if (vlist.size() < 2 && c.loop) return false;
            for (size_t tries = 0; tries < vlist.size(); tries++) {
                if (++vidx >= vlist.size()) {
                    if (!c.loop) { listDone = true; return false; }
                    vidx = 0;
                }
                if (openVideo(vidx, at) && vfile.next()) return true;
            }
            listDone = true;
            return false;
        };
        auto audioMore = [&]() {
            if (afile.audioInto(fifo)) return true;
            if (alist.size() < 2 && c.loop) return false;
            for (size_t tries = 0; tries < alist.size(); tries++) {
                if (aidx >= alist.size()) { if (!c.loop) return false; aidx = 0; }
                else if (++aidx >= alist.size()) { if (!c.loop) return false; aidx = 0; }
                afile.release();
                std::string e;
                if (afile.open(alist[aidx], false, s.sampleRate, e)) { afile.loopFile = false; if (afile.audioInto(fifo)) return true; }
            }
            return false;
        };

        SwsContext* frameSws = nullptr;
        std::vector<uint8_t> frameRgb;
        const auto start = std::chrono::steady_clock::now();
        auto lastShot = start - std::chrono::seconds(1);

        for (int64_t n = 0; !stopReq && !dead && (total == 0 || n < total); n++) {
            if (live) {
                const auto due = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(n / fps));
                if (std::chrono::steady_clock::now() - due > std::chrono::milliseconds(200)) late++;
                else
                    while (!stopReq && std::chrono::steady_clock::now() < due)
                        std::this_thread::sleep_until(std::min(due, std::chrono::steady_clock::now() + std::chrono::milliseconds(20)));
                if (stopReq) break;
            }
            const double t = n / fps;

            if (c.source == Source::Camera) {
                const int cw = camera.width() & ~1, ch = camera.height() & ~1;
                if (cw >= 2 && ch >= 2) {
                    src.size(cw, ch);
                    if (camera.copyYuv420(cw, ch, src.y.data(), src.u.data(), src.v.data())) fitInto(src, base, c.fit, fitSws);
                }
            } else if (c.source == Source::Rtmp) {
                if (rtmp.picture(src.y, src.u, src.v, src.w, src.h, rtmpSerial)) haveRtmp = true;
                if (!rtmp.connected()) haveRtmp = false;
                if (haveRtmp) fitInto(src, base, c.fit, fitSws);
                else base.black();
            } else if (c.source == Source::Generator) {
                drawTestCard(base.y.data(), W, base.u.data(), W / 2, base.v.data(), W / 2, W, H, (int)(n % (1 << 30)), fps, c.pattern);
            } else if (c.source == Source::Picture) {
                if (vlist.size() > 1 && t >= slideT + std::max(0.5, c.slideSeconds)) {   // the next picture of the folder
                    slideT = t;
                    for (size_t tries = 0; tries < vlist.size(); tries++) {
                        if (++vidx >= vlist.size()) {
                            if (!c.loop) { listDone = true; break; }
                            vidx = 0;
                        }
                        if (openVideo(vidx, 0) && vfile.next() && vfile.toYuv(still)) break;
                    }
                }
                fitInto(still, base, c.fit, fitSws);
            } else {
                bool replaced = false;
                if (firstFile) {
                    firstFile = false;
                    if (nextVideoFrame(t)) { vfile.frameTime(); haveFileFrame = vfile.toYuv(src); }   // the first frame is shown from t = 0
                    replaced = true;
                }
                while (!lastShown && !fileEnded) {   // one frame is decoded ahead and shown when its time has come
                    if (!pending) {
                        if (!nextVideoFrame(t)) { fileEnded = true; break; }
                        pendingT = vfile.frameTime();
                        pending = true;
                    }
                    if (pendingT > t + 1e-6) break;
                    if (vfile.toYuv(src)) haveFileFrame = replaced = true;
                    pending = false;
                }
                if (lastShown) fileEnded = true;
                else if (fileEnded && listDone && replaced) { fileEnded = false; lastShown = true; }   // the last frame gets its turn
                if (haveFileFrame) fitInto(src, base, c.fit, fitSws);
            }
            if (listDone && (c.source == Source::Picture || fileEnded)) break;   // loop off: the last file has played

            bool redraw = false;
            {
                std::lock_guard<std::mutex> lk(mu);
                if (shownSerial != layoutSerial) { shown = layout; shownSerial = layoutSerial; redraw = true; }
            }
            if (redraw) rolling = std::any_of(shown.blocks.begin(), shown.blocks.end(), [](const Block& b) { return b.kind == BlockKind::Rolling; });
            out = base;   // the overlay goes on a copy: a held picture does not collect it twice
            if (!shown.blocks.empty()) {
                if (redraw || rolling) renderer.render(shown, s, t, W, H, overlayRgba);
                if (overlayRgba.size() >= (size_t)W * H * 4)
                    OverlayRenderer::blendYuv420(overlayRgba.data(), W, H, out.y.data(), W, out.u.data(), W / 2, out.v.data(), W / 2);
            }

            if (!c.previewOnly) {
                AVFrame* fr = av.videoFrame;
                if (av_frame_make_writable(fr) < 0) { fail("out of memory"); dead = true; break; }
                for (int row = 0; row < H; row++) std::memcpy(fr->data[0] + (size_t)row * fr->linesize[0], out.y.data() + (size_t)row * W, W);
                for (int row = 0; row < H / 2; row++) {
                    const uint8_t* u = out.u.data() + (size_t)row * (W / 2);
                    const uint8_t* v = out.v.data() + (size_t)row * (W / 2);
                    if (fr->format == AV_PIX_FMT_NV12) {
                        uint8_t* d = fr->data[1] + (size_t)row * fr->linesize[1];
                        for (int col = 0; col < W / 2; col++) { d[2 * col] = u[col]; d[2 * col + 1] = v[col]; }
                    } else {
                        std::memcpy(fr->data[1] + (size_t)row * fr->linesize[1], u, W / 2);
                        std::memcpy(fr->data[2] + (size_t)row * fr->linesize[2], v, W / 2);
                    }
                }
                fr->pts = n;
                if (!encode(av.video, av.videoStream, fr, venc)) break;
            }

            if (tracks > 0) {
                while (!dead && (double)samples / s.sampleRate < (n + 1) / fps) {
                    std::fill(block.begin(), block.end(), 0.0f);
                    if (c.audio == AudioSource::Tone) {
                        const double step = 2.0 * 3.14159265358979323846 * c.toneHz / s.sampleRate;
                        for (int i = 0; i < fs; i++) {
                            block[2 * i] = block[2 * i + 1] = (float)(0.1 * std::sin(phase));
                            phase = std::fmod(phase + step, 2.0 * 3.14159265358979323846);
                        }
                    } else if (c.audio == AudioSource::Microphone) {
                        mic.read(block.data(), fs);
                    } else if (c.audio == AudioSource::FromFile && c.source == Source::Rtmp) {
                        rtmp.readAudio(block.data(), fs);
                    } else if (fileSound) {
                        while (fifo.size() < (size_t)fs * 2 && audioMore()) {}
                        const size_t have = std::min(fifo.size(), block.size());
                        std::copy(fifo.begin(), fifo.begin() + (std::ptrdiff_t)have, block.begin());
                        fifo.erase(fifo.begin(), fifo.begin() + (std::ptrdiff_t)have);
                    }
                    if (c.instanceId > 0) generatorPublishAudio(c.instanceId, block.data(), fs, s.sampleRate);
                    for (Track& tr : av.audio) {
                        if (av_frame_make_writable(tr.frame) < 0) { fail("out of memory"); dead = true; break; }
                        fillAudio(tr.frame, block.data(), fs, channels);
                        tr.frame->pts = samples;
                        if (!encode(tr.ctx, tr.stream, tr.frame, aenc)) break;
                    }
                    samples += fs;
                }
            }
            if (net && !dead) net->burstDone(1.0 / fps);

            if (c.instanceId > 0 && generatorHasFrameSink(c.instanceId)) {   // the analog transmitter takes the picture itself
                const int fw = std::min(W, 720) & ~1, fh = std::max(2, (int)std::lround((double)fw * H / W) & ~1);
                frameSws = sws_getCachedContext(frameSws, W, H, AV_PIX_FMT_YUV420P, fw, fh, AV_PIX_FMT_RGB24, SWS_BILINEAR, nullptr, nullptr, nullptr);
                if (frameSws) {
                    frameRgb.resize((size_t)fw * fh * 3);
                    const uint8_t* sp[3] = {out.y.data(), out.u.data(), out.v.data()};
                    const int ss[3] = {W, W / 2, W / 2};
                    uint8_t* d[1] = {frameRgb.data()};
                    const int ds[1] = {fw * 3};
                    sws_scale(frameSws, sp, ss, 0, H, d, ds);
                    generatorPublishFrame(c.instanceId, fw, fh, frameRgb.data());
                }
            }

            const auto now = std::chrono::steady_clock::now();
            if (c.previewOnly && now - lastShot >= std::chrono::milliseconds(120)) {
                lastShot = now;
                const int pw = std::min(W, 640) & ~1, ph = std::max(2, (int)std::lround((double)pw * H / W) & ~1);
                shotSws = sws_getCachedContext(shotSws, W, H, AV_PIX_FMT_YUV420P, pw, ph, AV_PIX_FMT_RGBA, SWS_BILINEAR, nullptr, nullptr, nullptr);
                if (shotSws) {
                    std::vector<uint8_t> rgba((size_t)pw * ph * 4);
                    const uint8_t* sp[3] = {out.y.data(), out.u.data(), out.v.data()};
                    const int ss[3] = {W, W / 2, W / 2};
                    uint8_t* d[1] = {rgba.data()};
                    const int ds[1] = {pw * 4};
                    sws_scale(shotSws, sp, ss, 0, H, d, ds);
                    std::lock_guard<std::mutex> lk(mu);
                    shot.swap(rgba);
                    shotW = pw;
                    shotH = ph;
                    shotSerial++;
                }
            }

            frames++;
            std::lock_guard<std::mutex> lk(mu);
            st.frames = (uint64_t)frames;
            st.seconds = frames / fps;
            st.bytes = sink.bytes;
            st.kbps = sink.bytes * 8.0 / st.seconds / 1000.0;
            st.progress = total > 0 ? (double)frames / total : 0;
            st.lateFrames = late;
            if (c.source == Source::Rtmp) st.input = rtmp.status();
        }
        sws_freeContext(frameSws);
        sws_freeContext(fitSws);
        sws_freeContext(shotSws);

    if (!c.previewOnly && !dead && encode(av.video, av.videoStream, nullptr, venc)) {
        for (Track& tr : av.audio)
            if (!encode(tr.ctx, tr.stream, nullptr, aenc)) break;
        if (!dead) {
            const int r = av_write_trailer(av.mux);
            avio_flush(av.io);
            if (outputOk() && r < 0) fail("the muxer cannot finish the stream: " + avText(r));
        }
    }
    if (!sink.close()) fail("cannot close " + c.tsPath);
    if (net) {
        net->burstDone(1.0 / fps);
        for (int i = 0; i < 50 && !stopReq && !dead; i++) std::this_thread::sleep_for(std::chrono::milliseconds(20));   // let the paced queue drain
        net->close();
    }
    camera.stop();
    rtmp.stop();
    mic.stop();
    std::lock_guard<std::mutex> lk(mu);
    st.bytes = sink.bytes;
    if (st.seconds > 0) st.kbps = sink.bytes * 8.0 / st.seconds / 1000.0;
}

VideoGenerator::VideoGenerator() : p_(std::make_unique<Impl>()) {}
VideoGenerator::~VideoGenerator() { stop(); }

bool VideoGenerator::start(const GenConfig& c, std::string& err) {
    auto refuse = [&](std::string m) { err = std::move(m); DIAG(763812, "The video generator was not started because of its settings: %s.", err.c_str()); return false; };
    if (running()) return refuse("already running");
    if (p_->th.joinable()) p_->th.join();
    if (c.output == Output::File && !c.previewOnly && c.tsPath.empty()) return refuse("choose a .ts file to write");
    if ((c.source == Source::Picture || c.source == Source::VideoFile) && c.path.empty()) return refuse("choose a picture or video file (or a folder)");
    if ((c.source == Source::Picture || c.source == Source::VideoFile) && listMedia(c.path, c.source == Source::Picture ? MediaKind::Picture : MediaKind::Video).empty()) return refuse("there is nothing to play in " + c.path);
    if (c.audio == AudioSource::AudioFile && !c.previewOnly && listMedia(c.audioPath, MediaKind::Audio).empty()) return refuse("choose a sound file (or a folder of them)");
    if (c.source == Source::Rtmp) {
        std::string why, lu;
        int port = 0;
        if (!rtmpSupported(why)) return refuse("RTMP input: " + why);
        if (!parseRtmpListenUrl(c.rtmpUrl, lu, port, why)) return refuse("RTMP address: " + why);
    }
    if (c.source == Source::Generator && (c.pattern < 0 || c.pattern > 2)) return refuse("the test pattern must be 0 to 2");
    if (c.output == Output::Transmitter && !c.previewOnly && (c.instanceId < 1 || c.instanceId > kMaxInstances)) return refuse("the generator number must be 1 to " + std::to_string(kMaxInstances));
    { std::vector<ArgOpt> uo; std::string aerr; if (!parseEncoderArgs(c.ffmpegArgs, uo, aerr)) return refuse("FFmpeg arguments: " + aerr); }
    if ((c.output == Output::Udp || c.output == Output::Rtp) && !c.previewOnly && (c.port <= 0 || c.port > 65535)) return refuse("the port must be 1 to 65535");
    if (c.enc.width < 16 || c.enc.height < 16) return refuse("the picture is too small");

    Impl* im = p_.get();
    im->stopReq = false;
    {
        std::lock_guard<std::mutex> lk(im->mu);
        im->st = GenStats{};
        im->st.running = true;
        im->layout = c.overlay;
        im->layoutSerial++;
        im->shot.clear();          // the last run's picture must not be handed out again
        im->shotW = im->shotH = 0;
    }
    im->th = namedThread("onair-videogen", [im, c] {
        try {
            im->run(c);
        } catch (const std::exception& e) {
            im->fail(e.what());
        }
        {
            std::lock_guard<std::mutex> lk(im->mu);
            im->st.running = false;
            im->st.finished = im->st.error.empty();
        }
        im->cv.notify_all();
    });
    return true;
}

void VideoGenerator::stop() {
    p_->stopReq = true;
    if (p_->th.joinable()) p_->th.join();
}

bool VideoGenerator::running() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->st.running;
}

bool VideoGenerator::wait(double timeoutSeconds) {
    std::unique_lock<std::mutex> lk(p_->mu);
    return p_->cv.wait_for(lk, std::chrono::duration<double>(timeoutSeconds), [this] { return !p_->st.running; });
}

GenStats VideoGenerator::stats() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->st;
}

void VideoGenerator::setOverlay(const Layout& layout) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->layout = layout;
    p_->layoutSerial++;
}

bool VideoGenerator::preview(std::vector<uint8_t>& rgba, int& w, int& h, uint64_t& serial) const {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->shot.empty() || serial == p_->shotSerial) return false;
    rgba = p_->shot;
    w = p_->shotW;
    h = p_->shotH;
    serial = p_->shotSerial;
    return true;
}

} // namespace dect2::vgen
