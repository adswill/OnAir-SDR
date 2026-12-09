// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "playlist.h"
#include "dect2/common/incognito.h"
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace kaalapp {

namespace fs = std::filesystem;

std::string cutText(std::string s, size_t n) {
    for (char& c : s) if (c == '\n' || c == '\r' || c == '\t') c = ' ';
    if (s.size() <= n) return s;
    size_t k = n;
    while (k > 0 && ((unsigned char)s[k] & 0xC0) == 0x80) k--;   // do not stop inside a multi-byte character
    s.resize(k);
    return s;
}

std::string fileStem(const std::string& path) {
    const size_t cut = path.find_last_of("/\\");
    std::string f = cut == std::string::npos ? path : path.substr(cut + 1);
    const size_t dot = f.find_last_of('.');
    if (dot != std::string::npos && dot > 0) f.resize(dot);
    return f;
}

std::string trackLabel(const std::string& path, const std::string& title) {
    std::string t = title;
    while (!t.empty() && std::isspace((unsigned char)t.back())) t.pop_back();
    size_t a = 0;
    while (a < t.size() && std::isspace((unsigned char)t[a])) a++;
    t = t.substr(a);
    return t.empty() ? fileStem(path) : t;
}

std::string serviceNameFor(const SlotConfig& c, const std::string& path, const std::string& title) {
    if (c.useFileName && !path.empty()) return cutText(trackLabel(path, title), kServiceNameMax);
    return cutText(c.serviceName, kServiceNameMax);
}

std::string nowPlayingFor(const std::string& path, const std::string& title) { return path.empty() ? "" : cutText(trackLabel(path, title), kNowPlayingMax); }

std::string beaconTextFor(const std::string& service, const std::string& np) {
    if (service.empty()) return cutText(np, 100);
    if (np.empty()) return cutText(service, 100);
    return cutText(service + ": " + np, 100);
}

void SlotConfig::sanitize() {
    serviceName = cutText(serviceName, kServiceNameMax);
    callsign = cutText(callsign, kSlotCallsignMax);
    nowPlaying = cutText(nowPlaying, kNowPlayingMax);
    if (tracks.size() > kMaxTracks) tracks.resize(kMaxTracks);
    for (auto& t : tracks) for (char& c : t) if (c == '\n' || c == '\r') c = ' ';
    const int r = (int)repeat;
    if (r < 0 || r > 2) repeat = RepeatMode::List;
}

std::vector<size_t> playOrder(size_t n, bool shuffle, uint32_t seed, uint32_t round) {
    std::vector<size_t> o(n);
    for (size_t i = 0; i < n; i++) o[i] = i;
    if (!shuffle || n < 2) return o;
    uint64_t x = (((uint64_t)seed << 32) | (uint32_t)(round * 2654435761u + 0x9E3779B9u)) | 1;   // xorshift64*, the same on every platform
    auto rnd = [&x]() { x ^= x >> 12; x ^= x << 25; x ^= x >> 27; return x * 2685821657736338717ull; };
    for (size_t i = n - 1; i > 0; i--) std::swap(o[i], o[(size_t)(rnd() % (i + 1))]);
    return o;
}

PlaylistCursor::PlaylistCursor(size_t n, bool shuffle, uint32_t seed, RepeatMode repeat, std::function<bool(size_t)> usable)
    : n_(n), shuffle_(shuffle), seed_(seed), repeat_(repeat), usable_(std::move(usable)), order_(playOrder(n, shuffle, seed, 0)) {}

// moves from pos in direction dir to the first usable track; wraps in the repeat modes; -1 and finished when there is none
int PlaylistCursor::land(long pos, int dir) {
    if (n_ == 0) { finished_ = true; cur_ = -1; return -1; }
    for (size_t tries = 0; tries <= n_ + 1; tries++) {
        if (pos >= (long)n_) {
            if (repeat_ == RepeatMode::Once) { finished_ = true; cur_ = -1; return -1; }
            pos = 0; round_++; order_ = playOrder(n_, shuffle_, seed_, round_);
        } else if (pos < 0) {
            pos = (long)n_ - 1;   // before the first: the last one (the order of this round stays)
        }
        const size_t idx = order_[(size_t)pos];
        if (!usable_ || usable_(idx)) { pos_ = pos; cur_ = (int)idx; return cur_; }
        pos += dir;
    }
    finished_ = true; cur_ = -1;
    return -1;
}

int PlaylistCursor::start() { finished_ = false; round_ = 0; order_ = playOrder(n_, shuffle_, seed_, 0); return land(0, 1); }

int PlaylistCursor::next(bool manual) {
    if (finished_ || pos_ < 0) return -1;
    if (repeat_ == RepeatMode::One && !manual) return cur_;
    return land(pos_ + 1, 1);
}

int PlaylistCursor::prev() {
    if (finished_ || pos_ < 0) return -1;
    return land(pos_ - 1, -1);
}

int PlaylistCursor::peekNext() const {
    if (finished_ || pos_ < 0) return -1;
    if (repeat_ == RepeatMode::One) return cur_;
    PlaylistCursor c = *this;
    return c.land(pos_ + 1, 1);
}

std::vector<int> PlaylistCursor::peekAhead(size_t k) const {
    std::vector<int> out;
    if (finished_ || pos_ < 0) return out;
    PlaylistCursor c = *this;
    for (size_t i = 0; i < k; i++) {
        const int t = c.next(false);
        if (t < 0) break;
        out.push_back(t);
    }
    return out;
}

std::vector<std::string> parseM3u8(const std::string& text, const std::string& baseDir) {
    std::vector<std::string> out;
    std::istringstream in(text);
    bool first = true;
    for (std::string line; std::getline(in, line);) {
        if (first && line.compare(0, 3, "\xEF\xBB\xBF") == 0) line.erase(0, 3);
        first = false;
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) line.pop_back();
        size_t a = 0;
        while (a < line.size() && (line[a] == ' ' || line[a] == '\t')) a++;
        line.erase(0, a);
        if (line.empty() || line[0] == '#') continue;
        const bool absolute = line[0] == '/' || (line.size() > 2 && line[1] == ':' && (line[2] == '\\' || line[2] == '/'));
        out.push_back(absolute || baseDir.empty() ? line : (fs::path(baseDir) / line).lexically_normal().string());
        if (out.size() >= kMaxTracks) break;
    }
    return out;
}

std::string saveM3u8Text(const std::vector<std::string>& tracks) {
    std::string o = "#EXTM3U\n";
    for (const auto& t : tracks) o += t + "\n";
    return o;
}

bool loadM3u8File(const std::string& file, std::vector<std::string>& tracks, std::string& err) {
    std::ifstream f(file, std::ios::binary);
    if (!f) { err = "cannot read " + file; return false; }
    std::stringstream b;
    b << f.rdbuf();
    tracks = parseM3u8(b.str(), fs::path(file).parent_path().string());
    return true;
}

bool saveM3u8File(const std::string& file, const std::vector<std::string>& tracks, std::string& err) {
    dect2::SaveStream f(file, std::ios::binary | std::ios::trunc);
    if (!f) { err = "cannot write " + file; return false; }
    f << saveM3u8Text(tracks);
    if (!f) { err = "writing " + file + " failed"; return false; }
    return true;
}

bool isAudioFile(const std::string& path) {
    std::string e = fs::path(path).extension().string();
    for (char& c : e) c = (char)std::tolower((unsigned char)c);
    return e == ".wav" || e == ".flac" || e == ".mp3" || e == ".m4a" || e == ".ogg" || e == ".aiff" || e == ".aif";
}

std::vector<std::string> listAudioFolder(const std::string& dir) {
    std::vector<std::string> out;
    std::error_code ec;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
        if (it->is_regular_file(ec) && isAudioFile(it->path().string())) out.push_back(it->path().string());
    }
    auto low = [](std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; };
    std::sort(out.begin(), out.end(), [&](const std::string& a, const std::string& b) {
        const std::string la = low(fs::path(a).filename().string()), lb = low(fs::path(b).filename().string());
        return la != lb ? la < lb : a < b;
    });
    if (out.size() > kMaxTracks) out.resize(kMaxTracks);
    return out;
}

bool trackExists(const std::string& path) {
    std::error_code ec;
    return fs::is_regular_file(path, ec);
}

}  // namespace kaalapp
