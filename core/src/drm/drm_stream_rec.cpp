// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM xHE-AAC stream recording to MP4 audio (dect2/drm/drm_stream_rec.h, #893).
#include "dect2/drm/drm_stream_rec.h"
#include "dect2/common/diag.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/channel_layout.h>
#include <libavutil/mem.h>
}

#include <cstring>

namespace dect2::drm {

struct XheRecorder::Impl {
    bool active = false;
    std::string path, error;
    std::vector<uint8_t> asc;
    AVFormatContext* oc = nullptr;
    AVStream* st = nullptr;
    int64_t pts = 0, lastDur = 0;
    uint64_t frames = 0, bytes = 0;

    void close() {
        if (!oc) return;
        av_write_trailer(oc);
        if (oc->pb) avio_closep(&oc->pb);
        avformat_free_context(oc);
        oc = nullptr; st = nullptr;
    }
    bool open(const std::vector<uint8_t>& a, int rate, int channels) {
        if (avformat_alloc_output_context2(&oc, nullptr, "ipod", path.c_str()) < 0 || !oc) { error = "the MP4 audio writer is not available"; oc = nullptr; return false; }
        st = avformat_new_stream(oc, nullptr);
        if (!st) { error = "the MP4 audio writer is not available"; avformat_free_context(oc); oc = nullptr; return false; }
        AVCodecParameters* par = st->codecpar;
        par->codec_type = AVMEDIA_TYPE_AUDIO;
        par->codec_id = AV_CODEC_ID_AAC;
        par->sample_rate = rate;
        av_channel_layout_default(&par->ch_layout, channels == 2 ? 2 : 1);
        par->extradata = (uint8_t*)av_mallocz(a.size() + AV_INPUT_BUFFER_PADDING_SIZE);
        std::memcpy(par->extradata, a.data(), a.size());
        par->extradata_size = (int)a.size();
        st->time_base = AVRational{1, 48000};
        if (avio_open(&oc->pb, path.c_str(), AVIO_FLAG_WRITE) < 0) { error = "the file " + path + " cannot be created"; avformat_free_context(oc); oc = nullptr; return false; }
        if (avformat_write_header(oc, nullptr) < 0) { error = "the MP4 header could not be written"; avio_closep(&oc->pb); avformat_free_context(oc); oc = nullptr; return false; }
        asc = a;
        return true;
    }
};

XheRecorder& XheRecorder::instance() { static XheRecorder* r = new XheRecorder(); return *r; }   // never destroyed: the DRM thread may offer at exit
XheRecorder::XheRecorder() : p_(new Impl) {}
XheRecorder::~XheRecorder() { stop(); }

bool XheRecorder::start(const std::string& path, std::string& err) {
    std::lock_guard<std::mutex> lk(mu_);
    Impl& d = *p_;
    d.close();
    d = Impl();
    if (path.empty()) { err = "no file name"; return false; }
    d.path = path;
    d.active = true;
    return true;
}

void XheRecorder::stop() {
    std::lock_guard<std::mutex> lk(mu_);
    p_->close();
    p_->active = false;
}

bool XheRecorder::active() const { std::lock_guard<std::mutex> lk(mu_); return p_->active; }

void XheRecorder::offer(const std::vector<uint8_t>& asc, int sampleRate, int channels, const uint8_t* au, size_t n, int samples48k) {
    std::lock_guard<std::mutex> lk(mu_);
    Impl& d = *p_;
    if (!d.active || asc.empty() || !au || n == 0 || sampleRate <= 0) return;
    if (d.oc && asc != d.asc) {   // another stream: one file holds one config
        d.close(); d.active = false; d.error = "the stream changed (another service or configuration), so the recording ended";
        DIAG_DEBUG(381206, "The xHE-AAC configuration changed during a DRM stream recording, so the recording file %s is closed.", d.path.c_str());
        return;
    }
    if (!d.oc && !d.open(asc, sampleRate, channels)) {
        d.active = false;
        DIAG_ERROR(381207, "The DRM stream recording %s could not be started: %s.", d.path.c_str(), d.error.c_str());
        return;
    }
    int64_t dur = samples48k > 0 ? samples48k : d.lastDur;
    if (dur <= 0) dur = (int64_t)2048 * 48000 / sampleRate;   // an xHE-AAC frame with SBR until the decoder says otherwise
    d.lastDur = dur;
    AVPacket* pkt = av_packet_alloc();
    if (!pkt || av_new_packet(pkt, (int)n) < 0) { av_packet_free(&pkt); return; }
    std::memcpy(pkt->data, au, n);
    pkt->stream_index = 0;
    pkt->pts = pkt->dts = d.pts;
    pkt->duration = dur;
    pkt->flags = AV_PKT_FLAG_KEY;
    av_packet_rescale_ts(pkt, AVRational{1, 48000}, d.st->time_base);
    const int r = av_interleaved_write_frame(d.oc, pkt);
    av_packet_free(&pkt);
    if (r < 0) {
        d.close(); d.active = false; d.error = "writing failed (the disk may be full)";
        DIAG_ERROR(381208, "Writing the DRM stream recording %s failed (the disk may be full), so the recording stops.", d.path.c_str());
        return;
    }
    d.pts += dur;
    d.frames++;
    d.bytes += n;
}

StreamRecStats XheRecorder::stats() const {
    std::lock_guard<std::mutex> lk(mu_);
    const Impl& d = *p_;
    StreamRecStats s;
    s.active = d.active; s.writing = d.oc != nullptr; s.path = d.path; s.error = d.error;
    s.frames = d.frames; s.bytes = d.bytes; s.seconds = d.pts / 48000.0;
    return s;
}

}  // namespace dect2::drm
