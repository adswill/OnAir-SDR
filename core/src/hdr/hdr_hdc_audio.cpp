// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HdcAudio (hdr_hdc.h). Each program has a ring of 64 packet slots, one per sequence number, and a play position that moves one slot
// per packet period of signal time, whether or not the program is heard. Layer 2 places the position behind the newest PDU (by twice
// its latency), so packets are in their slots before they are due.
#include "dect2/hdr/hdr_hdc.h"
#include "dect2/audio/audioout.h"
#include <algorithm>
#include <cmath>
#include <mutex>

namespace dect2 { namespace hdr {

namespace {
constexpr int kPrograms = 8;
constexpr unsigned kSlots = 64;
constexpr int kMaxSilent = 3;           // empty slots in a row that are filled with silence before a program counts as stopped
constexpr int kMaxErrors = 3;           // decode errors in a row that restart the decoder
constexpr unsigned kJitter = 8;         // slots a running position may differ from the header's before it is moved
constexpr unsigned kLate = 8;           // a packet this little behind the position is too late to keep
constexpr int kMaxTicks = 512;          // a longer jump of the clock is skipped
constexpr double kOutRate = 48000.0;

struct Stream {
    std::vector<uint8_t> slot[kSlots];  // empty: nothing usable
    std::vector<uint8_t> front;         // first half of a packet that goes on in the next PDU
    unsigned frontSeq = 0, pos = 0;
    bool aligned = false;
    bool live = false;                  // has had a packet and has not stopped
    int silent = 0;
};

// 44.1 kHz stereo to 48 kHz, cubic interpolation, continuous over packets
struct Resampler {
    float h[4][2] = {};
    double t = 0;
    void reset() { *this = Resampler(); }
    void push(float l, float r, std::vector<float>& out) {
        for (int i = 0; i < 3; i++) { h[i][0] = h[i + 1][0]; h[i][1] = h[i + 1][1]; }
        h[3][0] = l; h[3][1] = r;
        for (; t < 1.0; t += kHdcRate / kOutRate) {
            const float x = (float)t;
            for (int c = 0; c < 2; c++) {
                const float a = h[0][c], b = h[1][c], d = h[2][c], e = h[3][c];
                out.push_back(b + 0.5f * x * (d - a + x * (2 * a - 5 * b + 4 * d - e + x * (3 * (b - d) + e - a))));
            }
        }
        t -= 1.0;
    }
};
}

struct HdcAudio::Impl {
    std::mutex mu;
    Stream streams[kPrograms];
    std::unique_ptr<HdcDecoder> decoder;
    bool used = false;                  // the decoder state has seen a packet
    int errorRun = 0;
    int playing = -1;                   // program the decoder belongs to
    bool started = false;               // the clock has an origin
    double origin = 0;
    int64_t ticks = 0;
    Resampler resampler;
    std::unique_ptr<AudioOut> out;
    std::function<void(const float*, size_t)> tap;
    uint64_t decoded = 0, errors = 0, lost = 0, resets = 0;
    double lastAudio = -1e9;

    void restart() {
        if (decoder && used) { decoder->reset(); resets++; }
        used = false;
        errorRun = 0;
    }

    void silence(std::vector<float>& pcm) {
        for (int i = 0; i < kHdcFrameSamples; i++) resampler.push(0, 0, pcm);
    }

    void select(int program) {
        if (program == playing) return;
        playing = program;
        if (decoder) decoder->reset();
        used = false;
        errorRun = 0;
        resampler.reset();
        if (out) out->flush();
    }

    // One packet period: every program moves on, the selected one is heard
    void tick(double sec, std::vector<float>& pcm) {
        const bool haveLib = hdcAvailable();
        for (int n = 0; n < kPrograms; n++) {
            Stream& s = streams[n];
            if (!s.aligned) continue;
            std::vector<uint8_t> packet;
            packet.swap(s.slot[s.pos]);
            s.pos = (s.pos + 1) % kSlots;
            const bool heard = n == playing && haveLib;
            if (packet.empty()) {
                if (!s.live) continue;
                if (++s.silent >= kMaxSilent) s.live = false;
                if (heard) { lost++; restart(); silence(pcm); }
                continue;
            }
            s.live = true;
            s.silent = 0;
            if (heard) play(packet, sec, pcm);
        }
    }

    void play(const std::vector<uint8_t>& packet, double sec, std::vector<float>& pcm) {
        if (!decoder || !decoder->ok()) decoder.reset(new HdcDecoder);
        std::vector<int16_t> x;
        const int frames = decoder->decode(packet.data(), packet.size(), x);
        used = true;
        if (frames < 0) {
            errors++;
            silence(pcm);
            if (++errorRun >= kMaxErrors) restart();
            return;
        }
        errorRun = 0;
        decoded++;
        lastAudio = sec;
        for (int i = 0; i < frames; i++) resampler.push(x[2 * (size_t)i] / 32768.f, x[2 * (size_t)i + 1] / 32768.f, pcm);
    }
};

HdcAudio::HdcAudio() : p_(new Impl) {}
HdcAudio::~HdcAudio() = default;

void HdcAudio::align(int program, int stream, unsigned offset) {
    if (program < 0 || program >= kPrograms || stream != 0) return;    // only the core stream is played
    std::lock_guard<std::mutex> lk(p_->mu);
    Stream& s = p_->streams[program];
    offset %= kSlots;
    const unsigned apart = (offset - s.pos) % kSlots;
    if (!s.aligned || !s.live || std::min(apart, kSlots - apart) > kJitter) s.pos = offset;
    s.aligned = true;
}

void HdcAudio::push(int program, int stream, unsigned seq, Shape shape, bool crcOk, const uint8_t* data, size_t n) {
    if (program < 0 || program >= kPrograms || stream != 0) return;
    std::lock_guard<std::mutex> lk(p_->mu);
    Stream& s = p_->streams[program];
    seq %= kSlots;
    if (shape == HalfFront) {
        s.front.clear();
        if (crcOk) s.front.assign(data, data + n);
        s.frontSeq = seq;
        return;
    }
    std::vector<uint8_t> packet;
    if (shape == HalfBack) {
        if (crcOk && !s.front.empty() && s.frontSeq == seq) {
            packet.swap(s.front);
            packet.insert(packet.end(), data, data + n);
        }
        s.front.clear();
    } else if (crcOk) {
        packet.assign(data, data + n);
    }
    if (packet.empty()) return;
    if (s.live && (seq - s.pos) % kSlots >= kSlots - kLate) return;
    s.slot[seq] = std::move(packet);
}

void HdcAudio::advanceTo(double sec) {
    std::vector<float> pcm;
    std::function<void(const float*, size_t)> tap;
    {
        std::lock_guard<std::mutex> lk(p_->mu);
        Impl& m = *p_;
        const double period = kHdcFrameSamples / kHdcRate;
        if (!m.started || sec < m.origin + (double)m.ticks * period - period) {
            m.started = true;
            m.origin = sec;
            m.ticks = 0;
        }
        const int64_t due = (int64_t)std::floor((sec - m.origin) / period + 1e-6);
        m.select(program_.load());
        for (int64_t i = std::max(m.ticks, due - kMaxTicks); i < due; i++) m.tick(sec, pcm);
        m.ticks = std::max(m.ticks, due);
        if (pcm.empty()) return;
        tap = m.tap;
        if (silent_.load()) m.out.reset();
        else {
            if (!m.out) {
                m.out.reset(new AudioOut);
                m.out->start((int)kOutRate);
                m.out->setStartThreshold((int)kOutRate / 5);
            }
            m.out->setVolume(volume_.load());
            m.out->setMuted(muted_.load());
            if (m.out->bufferedFrames() > (int)kOutRate * 2) m.out->flush();   // the input ran ahead of the sound card
            m.out->write(pcm.data(), (int)(pcm.size() / 2));
        }
    }
    if (tap) tap(pcm.data(), pcm.size() / 2);
}

void HdcAudio::reset() {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    for (Stream& s : m.streams) s = Stream();
    m.decoder.reset();
    m.used = false;
    m.errorRun = 0;
    m.playing = -1;
    m.started = false;
    m.ticks = 0;
    m.resampler.reset();
    if (m.out) m.out->flush();
    m.decoded = m.errors = m.lost = m.resets = 0;
    m.lastAudio = -1e9;
}

void HdcAudio::setTap(std::function<void(const float*, size_t)> cb) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->tap = std::move(cb);
}

HdcAudio::Stats HdcAudio::stats() const {
    Stats st;
    st.libFound = hdcAvailable(&st.libPath, &st.libProblem);
    st.program = program_.load();
    std::lock_guard<std::mutex> lk(p_->mu);
    st.decoded = p_->decoded;
    st.errors = p_->errors;
    st.lost = p_->lost;
    st.resets = p_->resets;
    st.lastAudioSec = p_->lastAudio;
    return st;
}

}} // namespace dect2::hdr
