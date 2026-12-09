// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the song-list audio source of a slot. Decodes the tracks one after the other (FFmpeg, resampled to 48 kHz stereo like the single-file
// source) and joins them without a gap: the first frames of the next track follow the last frame of the one before inside the same block.
#pragma once
#include "audio_source.h"
#include "playlist.h"
#include "dect2/kaalm/guide.h"
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>

namespace kaalapp {

struct TrackInfo {
    int index = -1;            // into SlotConfig::tracks, -1 none
    std::string path, title;   // title from the tags ("" when the file has none)
    std::string label;         // trackLabel(path, title)
    double seconds = 0;        // from the container, 0 when unknown
};

struct PlaylistStatus {
    TrackInfo cur, next;       // next.label only (index, path)
    double elapsed = 0;        // seconds of the current track already played
    uint64_t changes = 0;      // counts every track change (starts at 1 with the first track)
    bool finished = false;     // Play once ran out, or nothing can be played
};

// One file decoded to 48 kHz stereo float.
class TrackDecoder {
public:
    TrackDecoder();
    ~TrackDecoder();
    bool open(const std::string& path, int rate, std::string& err);
    int read(float* stereo, int frames);   // frames made; fewer than asked only at the end of the file
    double seconds() const;
    std::string title() const;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

std::string readTitleTag(const std::string& path);   // the title tag, "" when none or unreadable

class PlaylistSource : public IAudioSource {
public:
    explicit PlaylistSource(const SlotConfig& c, int rate = 48000);
    // Always n frames of interleaved stereo (zeros once finished). Called from the transmit thread only.
    int pull(float* stereo, int n);
    size_t read(float* interleaved, size_t frames) override { return (size_t)pull(interleaved, (int)frames); }
    int sampleRate() const override { return rate_; }
    int channels() const override { return 2; }
    void skip() { skipReq_ = true; }
    void previous() { prevReq_ = true; }
    PlaylistStatus status() const;
    uint64_t changeCount() const { return changes_.load(); }   // cheap: has the track changed since I last looked
    // The song guide of the block the last pull() made (call from the transmit thread right after it): the tracks that played in the block
    // with their start times relative to its first frame (negative: already playing), then the next `maxUpcoming` ones in play order
    // (shuffle and repeat applied) with their length and title when they could be read (0 / file name until then).
    dect2::kaalm::GuideSchedule guideSchedule(size_t maxUpcoming = 8);
private:
    bool openCurrent(int idx);
    void change(int idx, double atSec);
    SlotConfig cfg_;
    int rate_;
    PlaylistCursor cur_;
    std::unique_ptr<TrackDecoder> dec_;
    std::vector<char> bad_;
    bool started_ = false;
    double framesDone_ = 0;
    std::atomic<bool> skipReq_{false}, prevReq_{false};
    mutable std::mutex mu_;
    PlaylistStatus st_;
    std::atomic<double> elapsedFrames_{0};
    std::atomic<uint64_t> changes_{0};
    struct Mark { uint16_t counter; std::string label; double seconds; double atSec; };
    std::vector<Mark> marks_;      // the tracks of the last pull(), guarded by mu_
    double blockSec_ = 0;
    struct Probe { std::string label; double seconds; };
    std::map<std::string, Probe> probe_;   // upcoming files read ahead (guideSchedule only)
};

}  // namespace kaalapp
