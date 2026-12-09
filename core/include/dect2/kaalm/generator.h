// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M transmit chain: profile + per-slot audio + metadata + pictures -> real passband audio (48 kHz) or complex baseband.
//
//   Generator g; g.setProfile(ProfileId::Layered2x24); g.setSlot(0, src); g.setMetadata(md); g.setPictures(pics);
//   std::vector<float> audio = g.render();
// Each slot's audio is encoded once with the layered music codec, cut into 2.4 s superframes (60 groups of 40 ms), packed into the
// slot payload (framing.h), split over the multilevel codeword sets (multilevel.h) and modulated by the OFDM modem (ofdm.h). The
// output has one 2.4 s superframe per 2.4 s of the longest slot input; shorter inputs continue with silence.
#pragma once
#include "dect2/kaalm/framing.h"
#include "dect2/kaalm/guide.h"
#include "dect2/kaalm/multilevel.h"
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace dect2::kaalm {

struct SlotInput {
    std::vector<float> pcm;     // interleaved samples at 48 kHz in [-1, 1]
    int channels = 2;           // 1 or 2
    std::string name;           // service table name (16)
    std::string callsign;       // (12)
};

struct RenderStats {
    int superframes = 0;
    double audioSeconds = 0;     // length of the output
    double wallSeconds = 0;      // time spent in render()
    double realtimeFactor = 0;   // audioSeconds / wallSeconds
    size_t pictureRecordsSent = 0;
};

class Generator {
public:
    Generator();
    void setProfile(ProfileId id);
    const BroadcastProfile& profile() const { return p_; }
    // Slot i of the profile (throws std::out_of_range otherwise).
    void setSlot(int i, const SlotInput& in);
    // Same, reading a 16-bit PCM or float WAV file (mono or stereo, any rate: resampled to 48 kHz). Throws std::runtime_error on failure.
    void setSlotFromWav(int i, const std::string& path, const std::string& name, const std::string& callsign);
    void setMetadata(const StationMetadata& m) { md_ = m; }
    // The metadata of one slot, when it differs from the shared setMetadata (each slot has its own control stream, so its own name, callsign, now playing).
    void setSlotMetadata(int i, const StationMetadata& m) { slotMd_[i] = m; }
    // The song guide of one slot (guide.h): the tracks of this render with their start times, then the ones that follow. Not set: no guide.
    void setSlotGuide(int i, const GuideSchedule& g) { slotGuide_[i] = g; }
    void setPictures(const std::vector<Picture>& p) { pics_ = p; }
    void setUtcStart(uint32_t utcSeconds) { utc_ = utcSeconds; }
    int superframes();
    // The picture and metadata carousels, the control block's superframe counter and the UTC time continue across render() calls
    // (a long programme rendered in segments keeps cycling through the records). Superframe index of the first frame of the next /
    // current render; resetCarousel() restarts from 0.
    uint64_t carouselPosition() const { return sfBase_; }
    void resetCarousel() { sfBase_ = 0; lastSf_ = 0; }
    // A new Generator per segment continues the carousels where the last one stopped: pass the sum of the earlier renders' superframes.
    void setCarouselPosition(uint64_t superframes) { sfBase_ = superframes; lastSf_ = 0; }
    // Real passband audio at 48 kHz (RMS 0.2).
    std::vector<float> render();
    // Complex baseband at 48 kHz: the passband signal's analytic form shifted to the channel centre.
    std::vector<cf> renderBaseband();
    // Centre frequency of the occupied band in the passband output (Hz).
    double centerHz() const;
    const RenderStats& stats() const { return stats_; }
    // Level byte vectors of one superframe of one slot (what a receiver must recover): for tests.
    std::vector<std::vector<uint8_t>> slotLevelBytes(int slot, int superframe);
private:
    BroadcastProfile p_;
    std::vector<SlotInput> in_;
    StationMetadata md_;
    std::map<int, StationMetadata> slotMd_;
    std::map<int, GuideSchedule> slotGuide_;
    std::vector<Picture> pics_;
    uint32_t utc_ = 0;
    uint64_t sfBase_ = 0;   // superframes sent by the renders before the current one
    uint64_t lastSf_ = 0;   // length of the current render
    RenderStats stats_;
    struct SlotState;
    std::vector<std::shared_ptr<SlotState>> st_;
    void prepare();
};

}  // namespace dect2::kaalm
