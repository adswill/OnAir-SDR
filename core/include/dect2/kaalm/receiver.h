// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M receiver: endless 48 kHz input -> lock, per-slot layered audio, metadata and pictures.
//
//   KaalmReceiver rx(ProfileId::Layered2x24);
//   rx.selectSlot(0);
//   rx.feed(samples, n);                         // real passband audio, or feedBaseband() with complex baseband (both 48 kHz)
//   std::vector<float> pcm = rx.takeAudio();     // interleaved 48 kHz, audioChannels() channels
//   rx.status(); rx.metadata(); rx.pictures();
//
// The whole channel is demodulated once per superframe (OfdmStream); the selected slot is decoded level by level with successive
// cancellation (level l re-uses the hard bits of the decoded lower levels when they all converged, otherwise the plain soft bits).
// Audio packets whose bytes fall inside a failed level are dropped, the layered decoder plays whatever layers arrived and conceals a
// group without layer 0. A lost superframe (fade, dropout) is concealed group by group, so the audio stays continuous.
// The other slots' base level is decoded as well (cheap) so that the service table can list every slot name.
#pragma once
#include "dect2/kaalm/framing.h"
#include "dect2/kaalm/guide.h"
#include "dect2/kaalm/multilevel.h"
#include "dect2/kaalm/music_codec.h"
#include "dect2/kaalm/ofdm_stream.h"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2::kaalm {

struct KaalmSlotStatus {
    bool controlOk = false;                 // a valid control block was read in the last superframe
    int levelsOk = 0;                       // levels of the last superframe whose codewords all converged
    int levels = 0;
    bool levelOk[kMaxLevels] = {};          // per level (0 = most robust)
    int audioLayersOk = 0;                  // audio layers received in the last superframe (smallest over its groups)
    uint64_t superframesDecoded = 0;        // superframes with at least level 0 ok
    uint64_t superframesFull = 0;           // all levels ok
    uint64_t superframesFailed = 0;         // level 0 failed
    uint64_t levelOkCount[kMaxLevels] = {}; // superframes in which each level converged (selected slot only: other slots run level 0)
    uint64_t codewordsOk = 0, codewordsBad = 0;   // totals over all levels
    uint64_t groupsConcealed = 0;           // 40 ms groups without a layer 0 (frame lost or level 0 failed)
    std::string name, callsign;             // service table entry
};

struct KaalmStatus {
    bool locked = false;
    double cfoHz = 0;
    double driftPpm = 0;
    float snrDb = 0;                        // band SNR estimate, smoothed over the last superframes
    uint64_t superframes = 0;               // demodulated frames (good or not)
    uint64_t lostSuperframes = 0;           // bad frames plus gaps
    uint64_t searches = 0, relocks = 0;
    int selectedSlot = 0;
    std::vector<KaalmSlotStatus> slots;
};

class KaalmReceiver {
public:
    explicit KaalmReceiver(ProfileId id = ProfileId::Layered2x24);
    ~KaalmReceiver();
    const BroadcastProfile& profile() const;
    void reset();
    // Slot whose audio, metadata and pictures are decoded in full (others: service table only). Clears nothing.
    void selectSlot(int slot);
    // The radio's centre moved by deltaHz. A move smaller than the channel keeps the lock and shifts the carrier offset; a larger one drops the lock and
    // the undelivered audio at once (the stream now holds another station, or none).
    void retuned(double deltaHz);
    int selectedSlot() const;
    // Aided channel re-estimation passes between levels (default 1; 0 = off). For measurements.
    void setAidedPasses(int n);

    void feed(const float* passband, size_t n);
    // Complex baseband at 48 kHz as produced by Generator::renderBaseband (the channel centre at 0 Hz).
    void feedBaseband(const std::complex<float>* iq, size_t n);

    const KaalmStatus& status() const;
    // Decoded audio of a slot (default: the selected one) since the last call; interleaved samples at 48 kHz.
    std::vector<float> takeAudio(int slot = -1);
    int audioChannels(int slot = -1) const;     // 0 until the first control block of the slot was read
    StationMetadata metadata(int slot = -1) const;
    // The song guide of a slot (guide.h): empty (valid = false) until the transmitter's clock chunk was read. Elapsed time is as of the newest control block.
    GuideView guide(int slot = -1) const;
    // Completely received pictures (all chunks present, in order of completion).
    std::vector<Picture> pictures(int slot = -1) const;
    // Control block of the last good superframe of a slot.
    bool lastControl(ControlBlock& out, int slot = -1) const;

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// Receiver that learns the many-station layout (number of stations N and the rate, profile.h) from the signal: it buffers the
// first superframes, finds the occupied width with one cheap decode per width (hypotheses sharing a width share the lock verdict),
// then accepts the (N, rate) whose slot-0 control block passes its CRC and names itself in the profile byte. From then on it behaves
// like the KaalmReceiver of that profile (receiver()): slots 0..N-1 give names, callsigns, now-playing and the audio of each station.
class KaalmAutoReceiver {
public:
    KaalmAutoReceiver();
    void feed(const float* passband, size_t n);
    bool found() const { return rx_ != nullptr; }
    int stations() const { return found() ? rx_->profile().slots : 0; }
    StationRate stationRate() const { return rate_; }
    double channelHz() const { return found() ? rx_->profile().channelHz() : 0; }
    KaalmReceiver* receiver() { return rx_.get(); }
    int selectedSlot() const { return sel_; }
    void selectSlot(int s) { sel_ = s; if (rx_) rx_->selectSlot(s); }
private:
    std::vector<float> buf_;
    std::unique_ptr<KaalmReceiver> rx_;
    StationRate rate_ = StationRate::K4;
    int sel_ = 0;
    size_t nextTry_ = 0;
    bool discover();
};

}  // namespace dect2::kaalm
