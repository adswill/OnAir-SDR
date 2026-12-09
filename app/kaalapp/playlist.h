// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the per-slot model (service name, station callsign, now-playing text, song list) and the pure logic around it: play order with a seeded
// shuffle, repeat modes, name derivation, .m3u8 text. No GUI, no sound. Slot A is today's KAAL; slots A and B are the two slots of the KAAL-M music
// engine. SlotConfig is what that engine reads.
#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace kaalapp {

constexpr int kSlotCount = 2;                 // A and B
constexpr int kKaalmStationSlots = 8;         // the stations of the KAAL-M Transmit page
constexpr bool kSlotBAvailable = false;       // B is shown disabled until the KAAL-M engine exposes two slots
constexpr size_t kServiceNameMax = 16, kSlotCallsignMax = 12, kNowPlayingMax = 64, kMaxTracks = 1000;

enum class RepeatMode { List = 0, One = 1, Once = 2 };   // Repeat list (default), Repeat one, Play once

struct SlotConfig {
    std::string serviceName;      // up to 16 characters; used when useFileName is off
    bool useFileName = false;     // the service name follows the current track (title tag, else the file name)
    std::string callsign;         // station callsign of the slot, up to 12 characters
    std::string nowPlaying;       // follows the current track while playing (up to 64); not saved
    std::vector<std::string> tracks;
    bool shuffle = false;
    RepeatMode repeat = RepeatMode::List;
    uint32_t seed = 1;            // shuffle seed (the order is the same for the same seed)
    void sanitize();
};

// Cut at the limit without splitting a UTF-8 sequence; line breaks become spaces
std::string cutText(std::string s, size_t maxBytes);
// "/a/b/Song One.mp3" -> "Song One"
std::string fileStem(const std::string& path);
// The title from the file's tags when there is one, else the file name without its extension
std::string trackLabel(const std::string& path, const std::string& title);
// The service name to send: the typed one, or (useFileName) the current track's label; 16 characters at most
std::string serviceNameFor(const SlotConfig& c, const std::string& path, const std::string& title);
std::string nowPlayingFor(const std::string& path, const std::string& title);   // 64 characters at most
// The beacon text a track change sends: "service: now playing" (100 characters at most); the one alone when the other is empty
std::string beaconTextFor(const std::string& service, const std::string& nowPlaying);

// 0 .. n-1 in play order. Not shuffled: 0, 1, 2 ...; shuffled: a Fisher-Yates permutation that depends only on (n, seed, round).
std::vector<size_t> playOrder(size_t n, bool shuffle, uint32_t seed, uint32_t round = 0);

// Where the list is. usable(i) false skips a track (a missing file); every move returns the track index, or -1 when nothing can be played
// (the list ended in Play once, or no track is usable).
class PlaylistCursor {
public:
    PlaylistCursor() = default;
    PlaylistCursor(size_t n, bool shuffle, uint32_t seed, RepeatMode repeat, std::function<bool(size_t)> usable = nullptr);
    int start();                       // the first usable track in play order
    int current() const { return cur_; }
    int next(bool manual = false);     // the track that follows; manual (the Skip button) leaves Repeat one
    int prev();
    int peekNext() const;              // what next() would give, without moving
    std::vector<int> peekAhead(size_t k) const;   // the next k tracks in play order (shuffle and repeat applied), without moving; shorter when the list ends
    bool finished() const { return finished_; }
private:
    int land(long pos, int dir);
    size_t n_ = 0;
    bool shuffle_ = false;
    uint32_t seed_ = 1, round_ = 0;
    RepeatMode repeat_ = RepeatMode::List;
    std::function<bool(size_t)> usable_;
    std::vector<size_t> order_;
    long pos_ = -1;
    int cur_ = -1;
    bool finished_ = false;
};

// .m3u8 as plain text: one path per line, '#' lines are comments, blank lines and a UTF-8 BOM are ignored. A relative path is resolved against baseDir.
std::vector<std::string> parseM3u8(const std::string& text, const std::string& baseDir = "");
std::string saveM3u8Text(const std::vector<std::string>& tracks);
bool loadM3u8File(const std::string& file, std::vector<std::string>& tracks, std::string& err);
bool saveM3u8File(const std::string& file, const std::vector<std::string>& tracks, std::string& err);

bool isAudioFile(const std::string& path);                          // by extension: wav flac mp3 m4a ogg aiff aif
std::vector<std::string> listAudioFolder(const std::string& dir);   // the audio files of a folder, sorted by name (no sub-folders)
bool trackExists(const std::string& path);

}  // namespace kaalapp
