// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KaalDecoder over the KAAL v3 / v4 voice receiver.
#include "dect2/kaal/kaal_decoder.h"
#include "dect2/kaal/kaal_live.h"
#include "dect2/kaal/kaal_slots.h"
#include "dect2/kaal/kaal_tel.h"
#include <mutex>

namespace dect2 {
namespace {

class VoiceDecoder : public KaalDecoder {
public:
    const char* name() const override { return "KAAL voice v3 / v4"; }
    void configure(double r) override { rx_.configure(r); }
    void reset() override { rx_.reset(); seq_ = 0; }
    void feed(const cf32* iq, size_t n) override { rx_.feed(iq, n); }
    bool status(KaalDecoderStatus& o) override {
        KaalTelemetry t;
        if (!rx_.telemetry(t, seq_)) return false;
        seq_ = t.seq;
        o.state = t.state; o.cfoHz = t.cfoHz; o.snrDb = t.snrDb;
        o.framesOk = t.blocksOk; o.framesBad = t.blocksBad;
        o.beaconValid = t.beaconValid; o.beacons = t.beacons; o.callsign = t.callsign; o.grid = t.grid; o.text = t.text; o.lat = t.lat; o.lon = t.lon;
        o.summary = kaalSummary(t);
        std::lock_guard<std::mutex> lk(mu_);
        slots_.clear();
        if (t.state == 2 && t.frameVersion == 4) {
            for (int i = 0; i < 4; i++) {
                KaalSlotInfo s;
                s.index = i;
                const int pr = t.v4Profile[i];
                const bool known = pr >= 0 && pr < kaal::v4::kProfiles;
                s.profile = known ? kaal::v4::profileName((kaal::v4::Profile)pr) : "?";
                s.voice = known && kaal::v4::profileVoice((kaal::v4::Profile)pr);
                s.talker = t.v4Call[i];
                s.playing = t.v4PlaySlot == i;
                slots_.push_back(s);
            }
        } else if (t.state == 2) {   // frame version 3: one voice stream
            KaalSlotInfo s;
            s.profile = t.bitrateKbps > 0 ? "voice " + std::to_string(t.bitrateKbps) + "k" : "voice";
            s.talker = t.sweepIdValid ? t.sweepId : t.callsign;
            s.voice = s.playing = true;
            slots_.push_back(s);
        }
        return true;
    }
    std::vector<KaalSlotInfo> slots() const override { std::lock_guard<std::mutex> lk(mu_); return slots_; }
    int slotCount() const override { std::lock_guard<std::mutex> lk(mu_); return (int)slots_.size(); }
    void setPlaySlot(int s) override { rx_.setPlaySlot(s); }
    void setVolume(float v) override { rx_.setVolume(v); }
    void setMuted(bool m) override { rx_.setMuted(m); }
    void setSilent(bool s) override { rx_.setSilent(s); }
    void setAudioTap(std::function<void(const int16_t*, size_t)> cb) override { rx_.setAudioTap(std::move(cb)); }

private:
    KaalLiveReceiver rx_;
    uint64_t seq_ = 0;
    mutable std::mutex mu_;
    std::vector<KaalSlotInfo> slots_;
};

} // namespace

std::unique_ptr<KaalDecoder> makeKaalVoiceDecoder() { return std::make_unique<VoiceDecoder>(); }

} // namespace dect2
