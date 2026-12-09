// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M song guide: what is playing, how far it has got, what comes next. It rides in the slot's slow metadata cells (framing.h) as
// extra items, so a receiver that does not know them skips them (MetadataAssembler ignores item numbers above 6).
//
//   MetaItem 7 (clock), one 8-byte chunk, big endian: [0-1] play counter of the current track (1 for the first track played since
//     the broadcast started, it counts every change), [2-3] tracks in the list (0 unknown), [4-5] length of the current track in
//     seconds (0 unknown), [6-7] seconds already played at the start of the superframe that carries the chunk. Track N of M is
//     ((counter - 1) mod M) + 1. The chunk is atomic (one chunk even on the narrow ladder), the control block CRC protects it.
//   MetaItem 8 + (counter mod 8) (8 .. 15), one upcoming track each: [0-1] its play counter, [2-3] length in seconds (0 unknown),
//     [4 .. n-2) title (UTF-8, no terminator), [n-2, n) CRC-16/CCITT-FALSE of the bytes before it. 6 to 46 bytes in chunks.
//     The ring slot depends on the counter, so a track change rewrites one slot only. A receiver shows the entries whose counter
//     is 1 to 8 above the current one, in counter order, and forgets an entry that is not refreshed.
// Transmit schedule (scheduleMetadata): with a guide present, half of the superframes of the full control block carry guide chunks
// (superframes 2 and 3 of every 4), the clock chunk first and again after every 4 entry chunks; the narrow ladder gives it superframes
// 3 and 7 of every 8 and sends 3 titles of 16 characters. Bytes per second: full 32 B / 2.4 s x 1/2 = 6.7 B/s at most, narrow
// 8 B / 2.4 s x 1/4 = 0.8 B/s. A guide of 8 typical titles (one chunk each) is complete after about 50 s, 8 long ones after about 100 s.
#pragma once
#include "dect2/kaalm/framing.h"
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::kaalm {

constexpr int kGuideRing = 8;
constexpr uint8_t kGuideNowItem = 7;
constexpr uint8_t kGuideEntryItem0 = 8;   // 8 .. 15

// ---- transmit ---------------------------------------------------------------------------------------------------
struct GuideTrack {
    uint16_t counter = 0;        // play counter (1 for the first track played)
    std::string title;
    uint16_t durationSec = 0;    // 0 = unknown
    double startSec = 0;         // start of the track relative to the first superframe of this render (negative: already playing)
};
struct GuideSchedule {
    uint16_t trackCount = 0;                // tracks in the list, 0 unknown
    std::vector<GuideTrack> tracks;         // in play order: the tracks of this render, then the ones that follow
};
struct GuideSettings {
    size_t maxUpcoming = 8;
    size_t maxTitle = 40;
};
GuideSettings guideSettingsFor(const BroadcastProfile& p);   // fewer and shorter titles on the narrow ladder
// The guide chunks of the superframe that starts tSec into the render, in sending order (clock chunk first, repeated after every 4
// entry chunks). Empty when the schedule has no track.
std::vector<MetaChunk> guideChunks(const GuideSchedule& s, double tSec, const GuideSettings& set, size_t chunkBytes);

// ---- receive ----------------------------------------------------------------------------------------------------
struct GuideEntry {
    uint16_t counter = 0;
    std::string title;
    uint16_t durationSec = 0;
};
struct GuideView {
    bool valid = false;               // the clock chunk has been received
    uint16_t counter = 0;             // play counter of the current track
    int trackIndex = 0, trackCount = 0;   // "track N of M"; 0 when unknown
    int durationSec = 0;              // 0 unknown
    double elapsedSec = 0;            // already played now (clock extrapolated, never beyond the length when it is known)
    std::vector<GuideEntry> upcoming; // the next tracks in order
    uint32_t superframe = 0;          // the control block counter the view was made at (a changed value = new data arrived)
    void advance(double sec) { elapsedSec += std::max(0.0, sec); if (durationSec > 0 && elapsedSec > durationSec) elapsedSec = durationSec; }
    double remainingSec() const { return durationSec > 0 ? durationSec - elapsedSec : 0; }
    double progress() const { return durationSec > 0 ? elapsedSec / durationSec : 0; }
};
// Feed every metadata chunk of a slot with the superframe counter of its control block; read back the view.
class GuideAssembler {
public:
    void add(const MetaChunk& c, uint32_t superframe);
    // superframe: the newest control block seen; extraSec: wall time since it arrived (smooth progress between superframes).
    GuideView view(uint32_t superframe, double extraSec = 0, double superframeSeconds = 2.4) const;
    void clear();
private:
    struct Part { std::string buf; std::vector<uint8_t> have; };
    struct Slot { bool valid = false; GuideEntry e; uint32_t sf = 0; };
    bool clock_ = false;
    uint16_t counter_ = 0, count_ = 0, dur_ = 0, elapsed_ = 0;
    uint32_t clockSf_ = 0;
    Part part_[kGuideRing];
    Slot slot_[kGuideRing];
};

}  // namespace dect2::kaalm
