// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tv/videogen_rtmp.h"

#include "dect2/common/diag.h"
#include "dect2/common/thread_name.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libswresample/swresample.h>
#include <libswscale/swscale.h>
}

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>

namespace dect2::vgen {
namespace {

using Clock = std::chrono::steady_clock;
constexpr auto kSilence = std::chrono::seconds(10);
constexpr auto kShowFailure = std::chrono::seconds(2);

struct Address {
    std::string host, app, key;
    int port = kRtmpDefaultPort;
};

bool splitUrl(const std::string& url, Address& a, std::string& err) {
    const size_t first = url.find_first_not_of(" \t");
    const size_t last = url.find_last_not_of(" \t/");
    std::string s = first == std::string::npos || last == std::string::npos || last < first
                        ? std::string()
                        : url.substr(first, last - first + 1);

    std::string scheme = s.substr(0, 7);
    for (char& c : scheme)
        if (c >= 'A' && c <= 'Z') c = char(c - 'A' + 'a');
    if (scheme != "rtmp://") {
        DIAG_DEBUG(753354, "Refused a listen address that does not start with rtmp://.");
        err = "the address must start with rtmp:// (rtmps and other protocols are not served)";
        return false;
    }
    s.erase(0, 7);
    const size_t slash = s.find('/');
    std::string host = s.substr(0, slash);

    size_t colon = std::string::npos;
    if (!host.empty() && host[0] == '[') {
        const size_t close = host.find(']');
        if (close == std::string::npos || (close + 1 < host.size() && host[close + 1] != ':')) {
            err = "the address is not a host name or IP address";
            return false;
        }
        if (close + 1 < host.size()) colon = close + 1;
    } else {
        colon = host.find(':');
    }
    if (colon != std::string::npos) {
        const std::string digits = host.substr(colon + 1);
        host.erase(colon);
        if (digits.empty() || digits.size() > 5 || digits.find_first_not_of("0123456789") != std::string::npos) {
            err = "the port after the ':' must be a number";
            return false;
        }
        a.port = std::stoi(digits);
        if (a.port < 1 || a.port > 65535) {
            DIAG_DEBUG(902196, "The RTMP listen port %d is outside the valid range.", a.port);
            err = "the port must be 1 to 65535";
            return false;
        }
    }
    if (host.find_first_of(" \t?#@") != std::string::npos) {
        err = "the address is not a host name or IP address";
        return false;
    }
    a.host = host.empty() ? "0.0.0.0" : host;

    if (slash == std::string::npos) {
        err = "add the application name after the port, e.g. rtmp://0.0.0.0:1935/live/stream";
        return false;
    }
    const std::string path = s.substr(slash + 1);
    const size_t next = path.find('/');
    a.app = path.substr(0, next);
    a.key = next == std::string::npos ? std::string() : path.substr(next + 1);
    if (a.app.empty()) {
        err = "the application name (after the port) is empty";
        return false;
    }
    if (path.find_first_of("?# \t") != std::string::npos) {
        err = "the address cannot have ? or # parts or spaces";
        return false;
    }
    return true;
}

std::string fullUrl(const Address& a) {
    std::string u = "rtmp://" + a.host + ":" + std::to_string(a.port) + "/" + a.app;
    if (!a.key.empty()) u += "/" + a.key;
    return u;
}

std::string ffError(int code) {
    char text[AV_ERROR_MAX_STRING_SIZE] = {};
    av_strerror(code, text, sizeof text);
    return text;
}

} // namespace

bool parseRtmpListenUrl(const std::string& url, std::string& listenUrl, int& port, std::string& err) {
    Address a;
    if (!splitUrl(url, a, err)) return false;
    listenUrl = fullUrl(a);
    port = a.port;
    err.clear();
    return true;
}

void rtmpObsSettings(const std::string& url, const std::string& thisPc, std::string& server, std::string& key) {
    server.clear();
    key.clear();
    Address a;
    std::string err;
    if (!splitUrl(url, a, err)) return;
    const bool any = a.host == "0.0.0.0" || a.host == "::" || a.host == "[::]";
    server = "rtmp://" + (any ? thisPc : a.host);
    if (a.port != kRtmpDefaultPort) server += ":" + std::to_string(a.port);
    server += "/" + a.app;
    key = a.key;
}

bool rtmpSupported(std::string& why) {
    void* at = nullptr;
    bool rtmp = false;
    while (const char* name = avio_enum_protocols(&at, 0))
        if (std::strcmp(name, "rtmp") == 0) rtmp = true;   // run to the end: that resets the iterator
    if (!rtmp) {
        why = "this FFmpeg was built without the RTMP protocol (network support)";
        return false;
    }
    if (std::strstr(avformat_configuration(), "--enable-librtmp")) {
        why = "this FFmpeg uses librtmp for RTMP, which cannot act as a server (OnAir SDR's own FFmpeg builds use "
              "FFmpeg's RTMP)";
        return false;
    }
    if (!av_find_input_format("flv")) {
        why = "this FFmpeg was built without the FLV demuxer";
        return false;
    }
    why.clear();
    return true;
}

struct RtmpInput::Impl {
    std::thread thread;
    std::atomic<bool> quit{false};

    mutable std::mutex m;
    std::condition_variable wake;
    std::string status;
    bool connected = false;
    std::vector<uint8_t> y, u, v;
    int w = 0, h = 0;
    uint64_t serial = 0;
    std::deque<float> audio;        // interleaved stereo
    bool playing = false;

    std::string url;
    int port = kRtmpDefaultPort;
    int rate = 48000;

    // worker thread only: drops a connected sender that has gone quiet
    bool watchSilence = false;
    Clock::time_point lastData;

    struct Session {
        AVIOContext* io = nullptr;
        AVFormatContext* fmt = nullptr;
        AVCodecContext* video = nullptr;
        AVCodecContext* sound = nullptr;
        SwsContext* sws = nullptr;
        SwrContext* swr = nullptr;
        AVPacket* packet = av_packet_alloc();
        AVFrame* frame = av_frame_alloc();
        ~Session() {
            av_frame_free(&frame);
            av_packet_free(&packet);
            swr_free(&swr);
            sws_freeContext(sws);
            avcodec_free_context(&sound);
            avcodec_free_context(&video);
            avformat_close_input(&fmt);
            avio_closep(&io);
        }
    };

    static int interrupted(void* self) {
        const Impl* d = static_cast<const Impl*>(self);
        return d->quit.load() || (d->watchSilence && Clock::now() - d->lastData > kSilence);
    }

    void setStatus(const std::string& s) {
        std::lock_guard<std::mutex> lock(m);
        status = s;
    }

    void waiting() { setStatus("Waiting for a sender on port " + std::to_string(port)); }

    void disconnected() {
        std::lock_guard<std::mutex> lock(m);
        connected = false;
        audio.clear();
        playing = false;
        if (w > 0) {
            y.clear();
            u.clear();
            v.clear();
            w = h = 0;
            serial++;
        }
    }

    static AVCodecContext* openDecoder(const AVStream* st) {
        const AVCodec* codec = avcodec_find_decoder(st->codecpar->codec_id);
        if (!codec) return nullptr;
        AVCodecContext* c = avcodec_alloc_context3(codec);
        if (!c) return nullptr;
        c->thread_type = FF_THREAD_SLICE;   // frame threads would add delay
        c->thread_count = 0;
        if (avcodec_parameters_to_context(c, st->codecpar) < 0 || avcodec_open2(c, codec, nullptr) < 0)
            avcodec_free_context(&c);
        return c;
    }

    void showFrame(Session& s) {
        const AVFrame* f = s.frame;
        const int ew = f->width & ~1, eh = f->height & ~1;
        if (ew < 2 || eh < 2) return;
        s.sws = sws_getCachedContext(s.sws, ew, eh, AVPixelFormat(f->format), ew, eh, AV_PIX_FMT_YUV420P, SWS_BILINEAR,
                                     nullptr, nullptr, nullptr);
        if (!s.sws) return;
        std::vector<uint8_t> ny(size_t(ew) * eh), nu(size_t(ew / 2) * (eh / 2)), nv(nu.size());
        uint8_t* dst[4] = {ny.data(), nu.data(), nv.data(), nullptr};
        const int stride[4] = {ew, ew / 2, ew / 2, 0};
        sws_scale(s.sws, f->data, f->linesize, 0, eh, dst, stride);
        std::lock_guard<std::mutex> lock(m);
        y.swap(ny);
        u.swap(nu);
        v.swap(nv);
        w = ew;
        h = eh;
        serial++;
    }

    void playFrame(Session& s) {
        AVFrame* f = s.frame;
        if (!s.swr) {
            AVChannelLayout stereo = AV_CHANNEL_LAYOUT_STEREO;
            if (swr_alloc_set_opts2(&s.swr, &stereo, AV_SAMPLE_FMT_FLT, rate, &f->ch_layout,
                                    AVSampleFormat(f->format), f->sample_rate, 0, nullptr) < 0 ||
                swr_init(s.swr) < 0) {
                swr_free(&s.swr);
                return;
            }
        }
        const int room = swr_get_out_samples(s.swr, f->nb_samples);
        if (room <= 0) return;
        std::vector<float> out(size_t(room) * 2);
        uint8_t* dst = reinterpret_cast<uint8_t*>(out.data());
        const int n = swr_convert(s.swr, &dst, room, const_cast<const uint8_t**>(f->extended_data), f->nb_samples);
        if (n <= 0) return;
        std::lock_guard<std::mutex> lock(m);
        audio.insert(audio.end(), out.begin(), out.begin() + ptrdiff_t(n) * 2);
        const size_t most = size_t(rate) * 2 * 2;   // 2 s
        if (audio.size() > most) audio.erase(audio.begin(), audio.begin() + ptrdiff_t(audio.size() - most));
    }

    void decode(Session& s, AVCodecContext* c, bool isVideo) {
        if (avcodec_send_packet(c, s.packet) < 0) return;
        while (avcodec_receive_frame(c, s.frame) >= 0) {
            if (isVideo) showFrame(s);
            else playFrame(s);
            av_frame_unref(s.frame);
        }
    }

    // Waits for one sender and plays it. False: leave the status text up for a while.
    bool serve() {
        Session s;
        if (!s.packet || !s.frame) {
            setStatus("out of memory");
            return false;
        }
        const AVIOInterruptCB cb{&Impl::interrupted, this};
        waiting();
        AVDictionary* options = nullptr;
        av_dict_set(&options, "listen", "1", 0);
        int r = avio_open2(&s.io, url.c_str(), AVIO_FLAG_READ, &cb, &options);   // returns once a sender publishes
        av_dict_free(&options);
        if (quit) return true;
        if (r < 0) {
            setStatus("Cannot listen on port " + std::to_string(port) + ": " + ffError(r));
            return false;
        }
        lastData = Clock::now();
        watchSilence = true;
        setStatus("A sender connected, reading its stream");

        s.fmt = avformat_alloc_context();
        if (!s.fmt) {
            setStatus("out of memory");
            return false;
        }
        s.fmt->pb = s.io;
        s.fmt->interrupt_callback = cb;
        s.fmt->max_analyze_duration = AV_TIME_BASE * 3 / 10;
        s.fmt->fps_probe_size = 0;
        r = avformat_open_input(&s.fmt, nullptr, av_find_input_format("flv"), nullptr);
        if (r >= 0) r = avformat_find_stream_info(s.fmt, nullptr);
        if (quit) return true;
        if (r < 0) {
            setStatus("cannot read the stream: " + ffError(r));
            return false;
        }
        const int vi = av_find_best_stream(s.fmt, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
        if (vi < 0) {
            setStatus("the sender's stream has no picture");
            return false;
        }
        const AVCodecParameters* vp = s.fmt->streams[vi]->codecpar;
        s.video = openDecoder(s.fmt->streams[vi]);
        if (!s.video) {
            setStatus(std::string("this FFmpeg cannot decode the sender's ") + avcodec_get_name(vp->codec_id) +
                      " picture");
            return false;
        }
        const int ai = av_find_best_stream(s.fmt, AVMEDIA_TYPE_AUDIO, -1, -1, nullptr, 0);
        if (ai >= 0) s.sound = openDecoder(s.fmt->streams[ai]);
        {
            std::lock_guard<std::mutex> lock(m);
            connected = true;
            status = "Receiving " + std::to_string(vp->width) + "x" + std::to_string(vp->height) + " " +
                     avcodec_get_name(vp->codec_id);
            status += s.sound ? std::string(" + ") + avcodec_get_name(s.sound->codec_id) : std::string(", no sound");
        }
        while (!quit) {
            r = av_read_frame(s.fmt, s.packet);
            if (r == AVERROR(EAGAIN)) {
                if (interrupted(this)) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            if (r < 0) break;
            lastData = Clock::now();
            if (s.packet->stream_index == vi) decode(s, s.video, true);
            else if (s.sound && s.packet->stream_index == ai) decode(s, s.sound, false);
            av_packet_unref(s.packet);
        }
        return true;
    }

    void run() {
        while (!quit) {
            watchSilence = false;
            const bool again = serve();
            watchSilence = false;
            disconnected();
            if (!again) {
                std::unique_lock<std::mutex> lock(m);
                wake.wait_for(lock, kShowFailure, [this] { return quit.load(); });
            }
        }
    }
};

RtmpInput::RtmpInput() : d_(std::make_unique<Impl>()) {}

RtmpInput::~RtmpInput() { stop(); }

bool RtmpInput::start(const std::string& url, int sampleRate, std::string& err) {
    stop();
    if (!rtmpSupported(err)) return false;
    std::string listenUrl;
    int port = 0;
    if (!parseRtmpListenUrl(url, listenUrl, port, err)) return false;
    static std::once_flag network;
    std::call_once(network, [] { avformat_network_init(); });
    d_->url = listenUrl;
    d_->port = port;
    d_->rate = std::clamp(sampleRate, 8000, 192000);
    d_->quit = false;
    d_->waiting();
    d_->thread = namedThread("onair-rtmp", [d = d_.get()] { d->run(); });
    return true;
}

void RtmpInput::stop() {
    if (!d_->thread.joinable()) return;
    {
        std::lock_guard<std::mutex> lock(d_->m);
        d_->quit = true;
    }
    d_->wake.notify_all();
    d_->thread.join();
    d_->setStatus(std::string());
}

bool RtmpInput::connected() const {
    std::lock_guard<std::mutex> lock(d_->m);
    return d_->connected;
}

std::string RtmpInput::status() const {
    std::lock_guard<std::mutex> lock(d_->m);
    return d_->status;
}

bool RtmpInput::picture(std::vector<uint8_t>& y, std::vector<uint8_t>& u, std::vector<uint8_t>& v, int& w, int& h,
                        uint64_t& serial) const {
    std::lock_guard<std::mutex> lock(d_->m);
    if (serial == d_->serial) return false;
    y = d_->y;
    u = d_->u;
    v = d_->v;
    w = d_->w;
    h = d_->h;
    serial = d_->serial;
    return true;
}

void RtmpInput::readAudio(float* stereo, int n) {
    if (n <= 0) return;
    std::fill(stereo, stereo + size_t(n) * 2, 0.0f);
    std::lock_guard<std::mutex> lock(d_->m);
    std::deque<float>& a = d_->audio;
    const size_t second = size_t(d_->rate) * 2;
    if (a.size() > second / 2) {
        const size_t drop = (a.size() - second / 5) & ~size_t(1);
        a.erase(a.begin(), a.begin() + ptrdiff_t(drop));
    }
    if (!d_->playing) {
        if (a.size() < second / 10) return;
        d_->playing = true;
    }
    const size_t take = std::min(a.size(), size_t(n) * 2);
    std::copy(a.begin(), a.begin() + ptrdiff_t(take), stereo);
    a.erase(a.begin(), a.begin() + ptrdiff_t(take));
    if (take < size_t(n) * 2) d_->playing = false;
}

} // namespace dect2::vgen
