// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Multi-station receive of the onair-kaal app: ONE wideband stream (the rtl_tcp input, up to 2.4 Msps) is searched for KAAL signals, and every
// confirmed station gets its own channelizer (mixer, low-pass, decimator) and its own KaalDecoder, so they all decode at the same time.
// MultiKaalDecoder is a KaalDecoder: it plugs into KaalRtlInput::setDecoder(), so the one socket stays in KaalRtlInput. Its status() / slots() /
// setters speak for the selected station; stations() lists all of them.
// Pure logic (no GUI): detectSignals, StationTable, Channelizer, MultiKaalDecoder.
#pragma once
#include "dect2/kaal/kaal_decoder.h"
#include "auto_rx.h"
#include "station_mixer.h"
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace kaalapp {

// ---- detection ----
struct Detection {
    double offsetHz = 0;   // centre of the signal from the centre of the stream
    double bwHz = 0;       // nominal width: 10 or 20 kHz
    double rawBwHz = 0;    // measured width of the run above the threshold
    float snrDb = 0;       // mean level in the run over the noise floor (per bin)
};
// Groups the peaks of a power spectrum (dB per bin, DC-centred, spanHz wide) into bandwidth-shaped candidates (5 .. 32 kHz; a wider run of up to
// 90 kHz is split into 20 kHz blocks). The noise floor is the median bin.
std::vector<Detection> detectSignals(const std::vector<float>& psdDb, double spanHz, float thresholdDb = 5.f);

// ---- station table ----
struct Station {
    int id = 0;
    double freqHz = 0;        // absolute centre
    double bwHz = 10e3;
    float snrDb = 0;          // smoothed
    double firstSeen = 0, lastSeen = 0;   // stream seconds
    int hits = 0;
    bool locked = false, confirmed = false;   // locked now / has locked at least once
    double lockedSince = 0, lastLockedSeen = 0;   // lock is dropped only after 2 s of not-locked (hysteresis)
    int state = 0;            // 0 none, 1 searching, 2 locked (decoder)
    std::string name, callsign, grid, text;
    double probeStart = -1;   // stream time the decoder was started
};
struct TableParams {
    int maxStations = 8;
    double matchHz = 7000;        // a detection this close to a station is that station
    int probeHits = 2;            // sightings before a decoder is started
    int showHits = 3;             // sightings before the card is shown (a locked one is always shown)
    double holdUnlockedSec = 4, holdLockedSec = 20, probeTimeoutSec = 10, blockSec = 20;
};
class StationTable {
public:
    explicit StationTable(TableParams p = TableParams()) : p_(p) {}
    void setParams(const TableParams& p) { p_ = p; }
    const TableParams& params() const { return p_; }
    // One detection pass at stream time now (absolute centre = centreHz + offset). Returns the ids that just reached probeHits: start a decoder for each.
    std::vector<int> observe(const std::vector<Detection>& det, double centreHz, double now);
    void setState(int id, int decoderState, float snrDb, double now);   // from the decoder: 2 = locked
    void refine(int id, double freqHz);                                  // the carrier a decoder measured; merges with a neighbour that now overlaps
    // Removes what has timed out (unconfirmed probes are blocked for a while).
    void expire(double now);
    std::vector<int> takeRemoved();   // ids removed since the last call (expire, evictions, merges)
    bool evictWeakest();              // drops the weakest station (unlocked and low SNR first); false when empty
    void drop(int id);                // removes one station now (reported by takeRemoved)
    void clear();
    void touchAll(double now);        // a retune: the time spent blind does not count against the stations that stay
    const std::vector<Station>& all() const { return s_; }
    Station* find(int id);
    bool visible(const Station& s) const { return s.confirmed || s.locked || s.hits >= p_.showHits; }
    bool started(const Station& s) const { return s.probeStart >= 0; }
    int startedCount() const;
private:
    TableParams p_;
    std::vector<Station> s_;
    struct Block { double hz, until; };
    std::vector<Block> block_;
    std::vector<int> removed_;
    int nextId_ = 1;
    void remove(size_t i);
};

// ---- channelizer ----
// Mixes a station to 0 Hz, low-passes (cutoff cutoffHz) and decimates. Output rate = inRate / decim.
class Channelizer {
public:
    Channelizer(double inRateHz, int decim, double offsetHz, double cutoffHz = 30e3);
    void process(const dect2::cf32* x, size_t n, std::vector<dect2::cf32>& out);
    double outRate() const { return inRate_ / decim_; }
    double offsetHz() const { return offset_; }
    void setOffset(double hz) { offset_ = hz; }   // the mixer phase runs on: the station keeps its decoder state
private:
    double inRate_, offset_, phase_ = 0;
    int decim_;
    std::vector<float> taps_;
    std::vector<dect2::cf32> hist_;   // the last taps-1 mixed samples
    size_t skip_ = 0;                 // mixed samples to skip before the next output
    std::vector<dect2::cf32> buf_;
};

// ---- the multi-station decoder ----
struct MultiOptions {
    bool autoDetect = true;
    int maxStations = 8;       // at most kMaxWarm: the strongest stay warm
    bool monitorAll = false;   // mix every locked station at reduced volume
    bool sync = false;         // tests: feed() waits for the decoders instead of dropping blocks
};
struct StationView {
    int id = 0;
    double freqHz = 0, bwHz = 0;
    float snrDb = 0;
    int state = 0;             // 1 searching, 2 locked
    bool selected = false;
    std::string name, callsign, grid, text;   // name: "KAAL 144.800 MHz" until the callsign is known, or what setName gave
    std::string kind;          // what the station carries: "Music", "Voice and data" or "" while unknown (only with the auto receiver per station)
    int logoSerial = 0;        // changes when setLogo is called
    bool warm = false;         // decoding with its audio ready: selecting it is heard at once
    std::vector<AutoStationTab> channels;   // every channel (slot) of this station's signal: name, now playing, guide; filled for warm stations
    int slot = 0;              // the channel of this station that is playing
};
struct Logo { int w = 0, h = 0; std::vector<unsigned char> rgba; };

constexpr int kMaxWarm = 8;   // stations decoded (and kept ready) at the same time

class MultiKaalDecoder : public dect2::KaalDecoder {
public:
    MultiKaalDecoder();
    ~MultiKaalDecoder() override;
    // KaalDecoder: status / slots / setters speak for the selected station
    const char* name() const override { return "KAAL multi-station"; }
    void configure(double inputRateHz) override;
    void reset() override;
    // The radio's centre moved by deltaHz and the stream goes on: stations still inside the span stay warm (their mixers shift by -deltaHz, decoders
    // and table entries are kept); the others are dropped at once. The detector restarts on the new spectrum.
    void retuned(double deltaHz) override;
    void feed(const dect2::cf32* iq, size_t n) override;
    bool status(dect2::KaalDecoderStatus& out) override;
    std::vector<dect2::KaalSlotInfo> slots() const override;
    int slotCount() const override;
    void setPlaySlot(int slot) override;
    void setVolume(float v) override;
    void setMuted(bool m) override;
    void setSilent(bool s) override;
    void setAudioTap(std::function<void(const int16_t*, size_t)> cb) override;

    // multi-station API (any thread)
    void setOptions(const MultiOptions& o);
    MultiOptions options() const;
    void setCentreHz(double hz);   // the radio's tuned centre; a change drops the stations (they are searched again)
    double centreHz() const;
    double spanHz() const;
    std::vector<StationView> stations() const;     // visible ones, strongest first
    void select(int id);                           // listen to this one (others decode silently); same as selectStation
    // Instant switch: audio, status and metadata come from this station at once. No retune, no decoder reset, no device reopen.
    void selectStation(int id);
    int stationAt(double freqHz) const;            // the shown station whose passband holds this frequency (nearest centre), or -1
    std::shared_ptr<StationMixer> mixer() const;   // the sound: the output (SharedAudio) pulls from it
    int selectedId() const;
    void preferCallsign(const std::string& cs);    // select the station with this callsign as soon as it is heard (until the user selects one)
    void setName(int id, const std::string& name);
    void setLogo(int id, int w, int h, const unsigned char* rgba);   // RGBA8
    bool logo(int id, Logo& out) const;
    // the receiver of every station (default: the voice decoder; the app sets the auto receiver)
    void setDecoderFactory(std::function<std::unique_ptr<dect2::KaalDecoder>()> f);
    void setRecordDir(const std::string& dir);
    void setRecording(bool on);                    // the selected station
    bool selectedView(AutoView& out) const;        // the auto receiver of the selected station
    double cpuLoad() const;                        // busy cores spent in the decoders (1.0 = one core)
    uint64_t droppedBlocks() const;
    int activeDecoders() const;

private:
    std::vector<StationView> stationsLocked() const;   // stations() with the lock held by the caller
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace kaalapp
