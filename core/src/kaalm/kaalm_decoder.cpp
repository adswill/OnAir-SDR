// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/kaalm_decoder.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mutex>

namespace dect2 {

struct KaalmDecoder::Impl {
    mutable std::mutex mu;
    kaalm::KaalmReceiver rx;
    kaalm::ProfileId id;
    double inRate = 48000;
    double pos = 0;                 // fractional read position into the previous-sample + block (linear resampler)
    cf32 prev{0, 0};
    float volume = 1.f;
    bool muted = false, silent = false;
    int play = 0;
    uint64_t sent = 0, reported = 0, fed = 0;
    std::function<void(const int16_t*, size_t)> tap;
    std::vector<float> out48;       // played slot audio since takeAudio()
    explicit Impl(kaalm::ProfileId i) : rx(i), id(i) {}

    void resampleFeed(const cf32* iq, size_t n) {
        const double fsP = (double)rx.profile().sampleRate;
        if (std::fabs(inRate - fsP) < 1e-6) { rx.feedBaseband(iq, n); return; }
        const double step = inRate / fsP;   // input samples per output sample
        std::vector<cf32> o;
        o.reserve((size_t)((double)n / step) + 2);
        // pos is measured from `prev` (index 0) so that iq[i] sits at i + 1
        while (pos < (double)n) {
            const size_t k = (size_t)pos;
            const float u = (float)(pos - (double)k);
            const cf32 a = k == 0 ? prev : iq[k - 1];
            const cf32 b = iq[k];
            o.push_back(a * (1 - u) + b * u);
            pos += step;
        }
        pos -= (double)n;
        prev = iq[n - 1];
        if (!o.empty()) rx.feedBaseband(o.data(), o.size());
    }

    void collectAudio() {
        std::vector<float> a = rx.takeAudio(play);
        if (a.empty()) return;
        const int ch = std::max(1, rx.audioChannels(play));
        const float g = muted ? 0.f : volume;
        for (float& v : a) v *= g;
        if (tap) {
            std::vector<int16_t> m;
            const size_t frames = a.size() / ch;
            m.reserve(frames / 3 + 1);
            for (size_t t = 0; t + 2 < frames; t += 3) {   // 48 kHz -> 16 kHz: mean of 3 frames, channels averaged
                float s = 0;
                for (int k = 0; k < 3; k++)
                    for (int c = 0; c < ch; c++) s += a[(t + k) * ch + c];
                s /= (float)(3 * ch);
                m.push_back((int16_t)std::max(-32768.f, std::min(32767.f, s * 32767.f)));
            }
            if (!m.empty()) tap(m.data(), m.size());
        }
        out48.insert(out48.end(), a.begin(), a.end());
        constexpr size_t cap = 48000u * 2 * 30;   // nobody reading: keep the last 30 s
        if (out48.size() > cap) out48.erase(out48.begin(), out48.begin() + (long)(out48.size() - cap));
    }
};

KaalmDecoder::KaalmDecoder(kaalm::ProfileId id) : p_(new Impl(id)) {}
KaalmDecoder::~KaalmDecoder() = default;

void KaalmDecoder::configure(double inputRateHz) {
    std::lock_guard<std::mutex> l(p_->mu);
    if (inputRateHz > 1000) p_->inRate = inputRateHz;
    p_->pos = 0;
    p_->prev = cf32(0, 0);
}

void KaalmDecoder::reset() {
    std::lock_guard<std::mutex> l(p_->mu);
    p_->rx.reset();
    p_->pos = 0;
    p_->prev = cf32(0, 0);
    p_->sent = p_->reported = p_->fed = 0;
    p_->out48.clear();
}

void KaalmDecoder::feed(const cf32* iq, size_t n) {
    if (!n) return;
    std::lock_guard<std::mutex> l(p_->mu);
    p_->fed += n;
    p_->resampleFeed(iq, n);
    p_->collectAudio();
}

bool KaalmDecoder::status(KaalDecoderStatus& out) {
    std::lock_guard<std::mutex> l(p_->mu);
    const kaalm::KaalmStatus& s = p_->rx.status();
    if (s.superframes == p_->reported && p_->reported != 0) return false;
    p_->reported = s.superframes;
    out = KaalDecoderStatus();
    out.state = p_->fed == 0 ? 0 : (s.locked ? 2 : 1);
    out.cfoHz = s.cfoHz;
    out.snrDb = s.snrDb;
    const kaalm::KaalmSlotStatus* ss = p_->play < (int)s.slots.size() ? &s.slots[p_->play] : nullptr;
    if (ss) {
        out.framesOk = ss->superframesDecoded;
        out.framesBad = ss->superframesFailed;
        out.callsign = ss->callsign;
    }
    const kaalm::StationMetadata md = p_->rx.metadata(p_->play);
    if (out.callsign.empty()) out.callsign = md.callsign;
    out.text = md.nowPlaying;
    out.beaconValid = ss && ss->controlOk;
    out.beacons = ss ? ss->superframesDecoded : 0;
    char b[160];
    const std::string nm = md.stationName.empty() && ss ? ss->name : md.stationName;
    std::snprintf(b, sizeof b, "KAAL-M %s  %s  slot %d %s  SNR %.0f dB  levels %d/%d", s.locked ? "locked" : "searching", nm.c_str(), p_->play,
                  out.text.c_str(), (double)s.snrDb, ss ? ss->levelsOk : 0, ss ? ss->levels : 0);
    out.summary = b;
    return true;
}

std::vector<KaalSlotInfo> KaalmDecoder::slots() const {
    std::lock_guard<std::mutex> l(p_->mu);
    const kaalm::KaalmStatus& s = p_->rx.status();
    std::vector<KaalSlotInfo> v;
    for (int i = 0; i < p_->rx.profile().slots; i++) {
        KaalSlotInfo si;
        si.index = i;
        si.talker = i < (int)s.slots.size() ? s.slots[i].name : std::string();
        const bool known = i < (int)s.slots.size() && s.slots[i].controlOk;
        si.profile = known ? p_->rx.profile().name : "idle";
        si.voice = known;
        si.playing = i == p_->play;
        v.push_back(si);
    }
    return v;
}

int KaalmDecoder::slotCount() const { return p_->rx.profile().slots; }

void KaalmDecoder::setPlaySlot(int slot) {
    std::lock_guard<std::mutex> l(p_->mu);
    p_->play = slot < 0 || slot >= p_->rx.profile().slots ? 0 : slot;
    p_->rx.selectSlot(p_->play);
    p_->out48.clear();
}
void KaalmDecoder::setVolume(float v) { std::lock_guard<std::mutex> l(p_->mu); p_->volume = std::max(0.f, std::min(1.f, v)); }
void KaalmDecoder::setMuted(bool m) { std::lock_guard<std::mutex> l(p_->mu); p_->muted = m; }
void KaalmDecoder::setSilent(bool s) { std::lock_guard<std::mutex> l(p_->mu); p_->silent = s; }
void KaalmDecoder::setAudioTap(std::function<void(const int16_t*, size_t)> cb) { std::lock_guard<std::mutex> l(p_->mu); p_->tap = std::move(cb); }

kaalm::StationMetadata KaalmDecoder::metadata() const { std::lock_guard<std::mutex> l(p_->mu); return p_->rx.metadata(p_->play); }
kaalm::GuideView KaalmDecoder::guide() const { std::lock_guard<std::mutex> l(p_->mu); return p_->rx.guide(p_->play); }
std::vector<kaalm::Picture> KaalmDecoder::pictures() const { std::lock_guard<std::mutex> l(p_->mu); return p_->rx.pictures(p_->play); }
std::vector<float> KaalmDecoder::takeAudio() {
    std::lock_guard<std::mutex> l(p_->mu);
    std::vector<float> o;
    o.swap(p_->out48);
    return o;
}
int KaalmDecoder::audioChannels() const { std::lock_guard<std::mutex> l(p_->mu); return p_->rx.audioChannels(p_->play); }
std::string KaalmDecoder::stationName() const {
    std::lock_guard<std::mutex> l(p_->mu);
    const std::string n = p_->rx.metadata(p_->play).stationName;
    if (!n.empty()) return n;
    const kaalm::KaalmStatus& s = p_->rx.status();
    return p_->play < (int)s.slots.size() ? s.slots[p_->play].name : std::string();
}
std::string KaalmDecoder::nowPlaying() const { std::lock_guard<std::mutex> l(p_->mu); return p_->rx.metadata(p_->play).nowPlaying; }
kaalm::KaalmStatus KaalmDecoder::receiverStatus() const { std::lock_guard<std::mutex> l(p_->mu); return p_->rx.status(); }

}  // namespace dect2
