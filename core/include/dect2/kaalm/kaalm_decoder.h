// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KaalDecoder (the onair-kaal app's receiver interface) on top of KaalmReceiver: the OFDM two-slot music receiver behind the same
// interface as the KAAL v3 / v4 voice receiver.
//
//   KaalmDecoder d;  d.configure(48000);  d.setPlaySlot(0);  d.feed(iq, n);  d.status(st);
//   d.metadata(); d.pictures(); d.takeAudio();       // KAAL-M extras beyond the interface
//
// Input is complex baseband with the channel centre at 0 Hz; any rate is accepted (linear resampling to the profile's own OFDM sample rate, 48 kHz
// to 1.536 MHz, when it differs; the channel must already be filtered to the input band). Slots map one to one onto the profile's slots (both are music slots). The audio tap receives the played slot as
// 16 kHz mono; takeAudio() returns the full 48 kHz interleaved audio of the played slot.
// Threading as the interface: feed() from one thread, status() / slots() / setters from another (a mutex guards the receiver).
#pragma once
#include "dect2/kaal/kaal_decoder.h"
#include "dect2/kaalm/receiver.h"

namespace dect2 {

class KaalmDecoder : public KaalDecoder {
public:
    explicit KaalmDecoder(kaalm::ProfileId id = kaalm::ProfileId::Layered2x24);
    ~KaalmDecoder() override;
    const char* name() const override { return "KAAL-M"; }
    void configure(double inputRateHz) override;
    void reset() override;
    void feed(const cf32* iq, size_t n) override;
    bool status(KaalDecoderStatus& out) override;
    std::vector<KaalSlotInfo> slots() const override;
    int slotCount() const override;
    void setPlaySlot(int slot) override;           // -1: slot 0
    void setVolume(float v) override;
    void setMuted(bool m) override;
    void setSilent(bool s) override;
    void setAudioTap(std::function<void(const int16_t*, size_t)> cb) override;

    // ---- KAAL-M extras ----
    kaalm::StationMetadata metadata() const;               // of the played slot
    kaalm::GuideView guide() const;                        // song guide of the played slot (valid = false when the station sends none)
    std::vector<kaalm::Picture> pictures() const;          // completely received pictures of the played slot
    std::vector<float> takeAudio();                        // 48 kHz interleaved, volume applied, since the last call
    int audioChannels() const;
    std::string stationName() const;                       // metadata station name, else the slot's service table name
    std::string nowPlaying() const;
    kaalm::KaalmStatus receiverStatus() const;

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace dect2
