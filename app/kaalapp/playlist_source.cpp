// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "playlist_source.h"
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/channel_layout.h>
#include <libavutil/dict.h>
#include <libswresample/swresample.h>
}
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace kaalapp {

struct TrackDecoder::Impl {
    AVFormatContext* fmt = nullptr;
    AVCodecContext* ctx = nullptr;
    SwrContext* swr = nullptr;
    AVPacket* pk = nullptr;
    AVFrame* fr = nullptr;
    AVChannelLayout outL{};
    int si = -1, rate = 48000;
    double seconds = 0;
    std::string title;
    std::vector<float> buf;   // decoded, not yet handed out
    size_t pos = 0;
    bool drained = false;

    ~Impl() {
        if (fr) av_frame_free(&fr);
        if (pk) av_packet_free(&pk);
        if (swr) swr_free(&swr);
        if (ctx) avcodec_free_context(&ctx);
        if (fmt) avformat_close_input(&fmt);
        av_channel_layout_uninit(&outL);
    }
    void append(AVFrame* f) {
        const int maxOut = (int)((int64_t)f->nb_samples * rate / std::max(1, ctx->sample_rate) + 256);
        const size_t at = buf.size();
        buf.resize(at + (size_t)maxOut * 2);
        uint8_t* out[1] = {(uint8_t*)(buf.data() + at)};
        const int got = swr_convert(swr, out, maxOut, (const uint8_t**)f->extended_data, f->nb_samples);
        buf.resize(at + (size_t)std::max(0, got) * 2);
    }
    // more decoded sound into buf; false when the file is over
    bool fill() {
        if (drained) return false;
        while (av_read_frame(fmt, pk) >= 0) {
            if (pk->stream_index != si) { av_packet_unref(pk); continue; }
            if (avcodec_send_packet(ctx, pk) == 0)
                while (avcodec_receive_frame(ctx, fr) == 0) append(fr);
            av_packet_unref(pk);
            return true;
        }
        avcodec_send_packet(ctx, nullptr);
        while (avcodec_receive_frame(ctx, fr) == 0) append(fr);
        {   // what the resampler still holds
            const size_t at = buf.size();
            buf.resize(at + 8192 * 2);
            uint8_t* out[1] = {(uint8_t*)(buf.data() + at)};
            const int got = swr_convert(swr, out, 8192, nullptr, 0);
            buf.resize(at + (size_t)std::max(0, got) * 2);
        }
        drained = true;
        return true;
    }
};

TrackDecoder::TrackDecoder() : p_(new Impl) {}
TrackDecoder::~TrackDecoder() = default;
double TrackDecoder::seconds() const { return p_->seconds; }
std::string TrackDecoder::title() const { return p_->title; }

bool TrackDecoder::open(const std::string& path, int rate, std::string& err) {
    Impl& d = *p_;
    d.rate = rate;
    if (avformat_open_input(&d.fmt, path.c_str(), nullptr, nullptr) < 0) { d.fmt = nullptr; err = "cannot open " + path; return false; }
    if (avformat_find_stream_info(d.fmt, nullptr) < 0) { err = "cannot read " + path; return false; }
    d.si = av_find_best_stream(d.fmt, AVMEDIA_TYPE_AUDIO, -1, -1, nullptr, 0);
    if (d.si < 0) { err = "no audio in " + path; return false; }
    AVStream* st = d.fmt->streams[d.si];
    const AVCodec* codec = avcodec_find_decoder(st->codecpar->codec_id);
    d.ctx = codec ? avcodec_alloc_context3(codec) : nullptr;
    if (!d.ctx || avcodec_parameters_to_context(d.ctx, st->codecpar) < 0 || avcodec_open2(d.ctx, codec, nullptr) < 0) { err = "cannot decode " + path; return false; }
    av_channel_layout_default(&d.outL, 2);
    swr_alloc_set_opts2(&d.swr, &d.outL, AV_SAMPLE_FMT_FLT, rate, &d.ctx->ch_layout, d.ctx->sample_fmt, d.ctx->sample_rate, 0, nullptr);
    if (!d.swr || swr_init(d.swr) < 0) { err = "cannot resample " + path; return false; }
    d.pk = av_packet_alloc();
    d.fr = av_frame_alloc();
    if (!d.pk || !d.fr) { err = "out of memory"; return false; }
    if (st->duration > 0 && st->time_base.den > 0) d.seconds = (double)st->duration * av_q2d(st->time_base);
    else if (d.fmt->duration > 0) d.seconds = (double)d.fmt->duration / AV_TIME_BASE;
    for (AVDictionary* m : {d.fmt->metadata, st->metadata}) {
        if (!d.title.empty() || !m) continue;
        if (AVDictionaryEntry* e = av_dict_get(m, "title", nullptr, 0)) d.title = e->value;
    }
    return true;
}

int TrackDecoder::read(float* stereo, int frames) {
    Impl& d = *p_;
    int i = 0;
    while (i < frames) {
        if (d.pos + 1 >= d.buf.size()) {
            d.buf.clear();
            d.pos = 0;
            if (!d.fill()) break;
            continue;
        }
        const size_t have = (d.buf.size() - d.pos) / 2;
        const size_t k = std::min((size_t)(frames - i), have);
        std::memcpy(stereo + 2 * (size_t)i, d.buf.data() + d.pos, k * 2 * sizeof(float));
        d.pos += k * 2;
        i += (int)k;
    }
    return i;
}

std::string readTitleTag(const std::string& path) {
    TrackDecoder d;
    std::string err;
    return d.open(path, 48000, err) ? d.title() : "";
}

PlaylistSource::PlaylistSource(const SlotConfig& c, int rate) : cfg_(c), rate_(rate), bad_(c.tracks.size(), 0) {
    cfg_.sanitize();
    bad_.assign(cfg_.tracks.size(), 0);
    cur_ = PlaylistCursor(cfg_.tracks.size(), cfg_.shuffle, cfg_.seed, cfg_.repeat, [this](size_t i) { return !bad_[i] && trackExists(cfg_.tracks[i]); });
}

// opens track idx; on failure marks it bad and returns false
bool PlaylistSource::openCurrent(int idx) {
    auto d = std::make_unique<TrackDecoder>();
    std::string err;
    if (!d->open(cfg_.tracks[(size_t)idx], rate_, err)) { bad_[(size_t)idx] = 1; return false; }
    dec_ = std::move(d);
    return true;
}

void PlaylistSource::change(int idx, double atSec) {
    std::lock_guard<std::mutex> l(mu_);
    st_.cur = TrackInfo();
    if (idx >= 0) {
        st_.cur.index = idx;
        st_.cur.path = cfg_.tracks[(size_t)idx];
        st_.cur.title = dec_ ? dec_->title() : "";
        st_.cur.label = trackLabel(st_.cur.path, st_.cur.title);
        st_.cur.seconds = dec_ ? dec_->seconds() : 0;
    }
    st_.next = TrackInfo();
    const int nx = cur_.peekNext();
    if (nx >= 0) { st_.next.index = nx; st_.next.path = cfg_.tracks[(size_t)nx]; st_.next.label = fileStem(st_.next.path); }
    st_.finished = idx < 0;
    st_.changes++;
    if (idx >= 0) marks_.push_back({(uint16_t)st_.changes, st_.cur.label, st_.cur.seconds, atSec});
    changes_ = st_.changes;
    framesDone_ = 0;
    elapsedFrames_ = 0;
}

int PlaylistSource::pull(float* stereo, int n) {
    int i = 0;
    int guard = 0;
    {   // the guide's timeline of this block starts with the track that is already playing
        std::lock_guard<std::mutex> l(mu_);
        marks_.clear();
        blockSec_ = (double)n / (rate_ > 0 ? rate_ : 1);
        if (st_.cur.index >= 0 && dec_) marks_.push_back({(uint16_t)st_.changes, st_.cur.label, st_.cur.seconds, -framesDone_ / (rate_ > 0 ? rate_ : 1)});
    }
    // a request from the buttons, or the very first track
    int want = -2;   // -2 nothing to do, -1 finish, else the track to open
    if (!started_) { started_ = true; want = cur_.start(); }
    else if (skipReq_.exchange(false)) { want = cur_.next(true); }
    else if (prevReq_.exchange(false)) { want = cur_.prev(); }
    while (true) {
        if (want != -2) {
            while (want >= 0 && !openCurrent(want)) want = cur_.next(true);   // an unreadable file is skipped
            if (want < 0) dec_.reset();
            change(want, (double)i / (rate_ > 0 ? rate_ : 1));
            want = -2;
        }
        if (i >= n || !dec_) break;
        const int got = dec_->read(stereo + 2 * (size_t)i, n - i);
        i += got;
        framesDone_ += got;
        elapsedFrames_ = framesDone_;
        if (i >= n) break;
        if (++guard > 64) break;
        want = cur_.next(false);   // the track ended: the next one continues inside this block
    }
    if (i < n) std::memset(stereo + 2 * (size_t)i, 0, (size_t)(n - i) * 2 * sizeof(float));
    return n;
}

dect2::kaalm::GuideSchedule PlaylistSource::guideSchedule(size_t maxUpcoming) {
    dect2::kaalm::GuideSchedule g;
    std::vector<Mark> marks;
    uint64_t counter = 0;
    double blockSec = 0;
    {
        std::lock_guard<std::mutex> l(mu_);
        marks = marks_;
        blockSec = blockSec_;
        counter = st_.changes;
    }
    g.trackCount = (uint16_t)std::min<size_t>(cfg_.tracks.size(), 65535);
    if (marks.empty()) return g;
    for (const Mark& m : marks) {
        dect2::kaalm::GuideTrack t;
        t.counter = m.counter;
        t.title = m.label;
        t.durationSec = (uint16_t)std::min(65535.0, std::floor(m.seconds + 0.5));
        t.startSec = m.atSec;
        g.tracks.push_back(std::move(t));
    }
    int probes = 2;   // read at most two files ahead per call: the guide fills up over the first segments without stalling the encoder
    const std::vector<int> ahead = cur_.peekAhead(maxUpcoming);
    for (size_t k = 0; k < ahead.size(); k++) {
        const std::string& path = cfg_.tracks[(size_t)ahead[k]];
        auto it = probe_.find(path);
        if (it == probe_.end() && probes > 0) {
            probes--;
            TrackDecoder d;
            std::string err;
            Probe p{fileStem(path), 0};
            if (d.open(path, rate_, err)) { p.label = trackLabel(path, d.title()); p.seconds = d.seconds(); }
            it = probe_.emplace(path, p).first;
        }
        dect2::kaalm::GuideTrack t;
        t.counter = (uint16_t)(counter + 1 + k);
        t.title = it != probe_.end() ? it->second.label : fileStem(path);
        t.durationSec = it != probe_.end() ? (uint16_t)std::min(65535.0, std::floor(it->second.seconds + 0.5)) : 0;
        t.startSec = blockSec + 1.0 + (double)k;   // after the block: only the order matters
        g.tracks.push_back(std::move(t));
    }
    return g;
}

PlaylistStatus PlaylistSource::status() const {
    std::lock_guard<std::mutex> l(mu_);
    PlaylistStatus s = st_;
    s.elapsed = elapsedFrames_.load() / (rate_ > 0 ? rate_ : 1);
    return s;
}

}  // namespace kaalapp
