// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The one receiver of the onair-kaal app: the same IQ goes to the voice and data decoder and to a music receiver for every music profile, all in
// parallel. The best lock drives the view; it switches only when another receiver is clearly better for a few seconds (no flip-flopping).
#pragma once
#include "dect2/kaal/kaal_decoder.h"
#include "kaalm_rx.h"
#include <memory>
#include <string>
#include <vector>

namespace kaalapp {

enum class AutoKind { Searching, VoiceData, Music };

struct AutoStationTab { std::string name; bool live = false; };   // live: the slot's control block is decoded (it has audio)

struct AutoView {
    AutoKind kind = AutoKind::Searching;
    std::string profileText;            // for a tooltip only
    std::string stationName, callsign, nowPlaying, bio, country, language;
    std::string status;                 // while nothing is picked: "Searching..." / "Found signal, syncing..."; picked but silent yet: "Locked, buffering..."
    std::string quality;                // "Mono" / "Stereo" / "Full quality" (music), "Voice and data"
    float snrDb = 0, signal = 0;        // signal 0..1 for the bar
    uint64_t concealed = 0;
    double bandwidthHz = 0;
    float level = 0;
    std::vector<AutoStationTab> stations;   // two-station signals: Station 1 / Station 2
    int selected = 0;
    std::vector<KaalmPicture> pictures;
    uint64_t pictureSeq = 0;
    bool recording = false;
    std::string recordPath;
    std::string searchNote;             // while Searching: best SNR seen and how many receivers see a signal
};

class AutoReceiver : public dect2::KaalDecoder {
public:
    AutoReceiver();
    ~AutoReceiver() override;
    const char* name() const override { return "KAAL"; }
    void configure(double inputRateHz) override;
    void reset() override;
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
    void setRecordDir(const std::string& dir);
    void setRecording(bool on);
    // Async mode: every music receiver decodes its superframes on its own worker thread (see KaalmRx::setAsync); flush() waits for the queued ones.
    void setAsync(bool on);
    void flush();
    AutoView view() const;   // a copy of the newest snapshot; never waits for the receivers
    std::shared_ptr<const AutoView> viewShared() const;   // the snapshot itself (no copy): replaced by the feeding thread at the end of every feed()
    // Stream time (seconds of IQ since the last reset) of the first audio / first audible audio the picked receiver delivered; -1 until then.
    double firstAudioSec() const;
    double firstAudibleSec() const;
    double lastAudibleSec() const;

    // The switching rule (pure). Index 0 is the voice decoder, 1.. the music receivers; active -1 is none. Returns the index to use now.
    struct Cand { bool locked = false; float snr = 0; double lockedFor = 0; };
    static int choose(int active, const std::vector<Cand>& c, double activeLostFor, double& betterFor, int& betterIdx, double dt);

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace kaalapp
