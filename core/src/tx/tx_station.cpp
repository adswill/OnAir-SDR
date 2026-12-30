// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The broadcast station behind the transmitter (tx_station.h): the song list decoded as the transmitter reads its sound, now playing, the
// station's name and text, the events, and what FM's RDS shows of them.
#include "dect2/tx/tx_station.h"
#include "dect2/common/diag.h"
#include "dect2/common/str.h"
#include "dect2/fm/rds_live.h"
#include "../audio/audio_file_stream.h"
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <deque>
#include <filesystem>
#include <mutex>
#include <random>

namespace dect2 {

namespace fs = std::filesystem;

namespace {

constexpr size_t kMaxEvents = 256;
constexpr int kMaxNext = 8;

std::string s8(const std::u8string& u) { return std::string(u.begin(), u.end()); }   // C++20: u8string() is char8_t
std::string num(double v) { char b[32]; snprintf(b, sizeof b, "%.1f", v); return b; }

bool audioExt(const fs::path& p) {
    std::string e = p.extension().string();
    for (char& c : e) c = (char)std::tolower((unsigned char)c);
    static const char* ok[] = {".wav", ".flac", ".mp3", ".ogg", ".opus", ".mka", ".aiff", ".aif", ".m4a", ".aac"};
    for (const char* x : ok) if (e == x) return true;
    return false;
}

std::string label(const std::string& title, const std::string& artist) { return artist.empty() ? title : artist + " - " + title; }

} // namespace

const char* txRepeatName(TxRepeat r) { return r == TxRepeat::One ? "one" : r == TxRepeat::Once ? "once" : "list"; }
bool txRepeatParse(const std::string& s, TxRepeat& r) {
    if (s == "list") r = TxRepeat::List;
    else if (s == "one") r = TxRepeat::One;
    else if (s == "once") r = TxRepeat::Once;
    else return false;
    return true;
}

void txSongRadioText(const std::string& title, const std::string& artist, std::string& rt, int tagType[2], int tagStart[2], int tagLen[2]) {
    rt = label(title, artist);
    if (rt.size() > 64) rt.resize(64);
    struct T { int type, start, len; };
    T a{4, 0, (int)artist.size() - 1}, t{1, artist.empty() ? 0 : (int)artist.size() + 3, (int)title.size() - 1};
    std::vector<T> v;
    if (!artist.empty()) v.push_back(a);
    if (!title.empty()) v.push_back(t);
    for (T& x : v) x.len = std::min(x.len, (int)rt.size() - 1 - x.start);
    v.erase(std::remove_if(v.begin(), v.end(), [](const T& x) { return x.len < 0; }), v.end());
    // the first tag of a group has a 6-bit length, the second a 5-bit one: the longer goes first
    std::sort(v.begin(), v.end(), [](const T& x, const T& y) { return x.len > y.len; });
    for (int i = 0; i < 2; i++) {
        tagType[i] = i < (int)v.size() ? v[(size_t)i].type : 0;
        tagStart[i] = i < (int)v.size() ? v[(size_t)i].start : 0;
        tagLen[i] = i < (int)v.size() ? std::min(v[(size_t)i].len, i == 0 ? 63 : 31) : 0;
    }
}

struct TxStation::Impl {
    mutable std::mutex mu;
    std::condition_variable evCv;
    std::string folder, name, text;
    std::vector<TxSong> list;
    std::vector<int> order;            // the play order: list indices (shuffled or not)
    int cur = -1;                      // the list index playing (its file open), -1 none
    int want = -1;                     // the list index to play from the next read (a skip), -1 none
    bool ended = false;                // repeat once: the list has played to its end
    bool stalled = false;              // no song of the list could be opened: silence until the list or a skip changes it
    bool shuffle = false;
    TxRepeat rep = TxRepeat::List;
    int rate = 48000;
    std::unique_ptr<AudioFileStream> st;
    std::vector<float> buf;
    size_t bufPos = 0;
    uint64_t frames = 0;               // frames of the song playing that were read
    uint64_t item = 0;
    int emptyRun = 0;                  // songs in a row that opened but gave no sound: past the list's length it stops (stalled)
    // now playing from outside
    bool extOn = false;
    TxNowPlaying ext;
    std::chrono::steady_clock::time_point extStart;
    // RDS: the radio text the FM transmitter started with, shown again when nothing plays
    std::string baseRt;
    bool rdsUsed = false;
    // events
    std::deque<std::pair<uint64_t, std::string>> ev;
    uint64_t evSeq = 0;
    std::mt19937 rng{std::random_device{}()};

    void event(const std::string& type, const std::string& fields) {
        const uint64_t n = ++evSeq;
        ev.emplace_back(n, "{\"event\":" + std::to_string(n) + ",\"type\":\"" + type + "\",\"time\":" + std::to_string((long long)std::time(nullptr)) +
                               (fields.empty() ? "" : "," + fields) + "}");
        while (ev.size() > kMaxEvents) ev.pop_front();
        evCv.notify_all();
    }
    std::string songObj(int idx) const {
        if (idx < 0 || idx >= (int)list.size()) return "null";
        const TxSong& s = list[(size_t)idx];
        return "{\"number\":" + std::to_string(idx + 1) + ",\"title\":\"" + str::jsonEscape(s.title) + "\",\"artist\":\"" + str::jsonEscape(s.artist) + "\",\"album\":\"" + str::jsonEscape(s.album) +
               "\",\"seconds\":" + num(s.seconds) + ",\"file\":\"" + str::jsonEscape(s8(fs::u8path(s.file).filename().u8string())) + "\"}";
    }

    void rebuildOrder() {
        order.resize(list.size());
        for (size_t i = 0; i < order.size(); i++) order[i] = (int)i;
        if (!shuffle) return;
        std::shuffle(order.begin(), order.end(), rng);
        const int first = want >= 0 ? want : cur;   // what plays now stays first, the rest follow in the new order
        if (first >= 0) { auto it = std::find(order.begin(), order.end(), first); if (it != order.end()) std::rotate(order.begin(), it, it + 1); }
    }
    int posOf(int idx) const { auto it = std::find(order.begin(), order.end(), idx); return it == order.end() ? -1 : (int)(it - order.begin()); }
    // the song after `from` (-1: the first), -1 after the last one of a list played once
    int nextOf(int from, bool reshuffle) {
        if (order.empty()) return -1;
        const int p = from < 0 ? -1 : posOf(from);
        if (p + 1 < (int)order.size()) return order[(size_t)(p + 1)];
        if (rep == TxRepeat::Once) return -1;
        if (shuffle && reshuffle && order.size() > 1) {   // a new round in a new order, not starting with the song just played
            std::shuffle(order.begin(), order.end(), rng);
            if (order[0] == from) std::swap(order[0], order[1]);
        }
        return order[0];
    }
    int prevOf(int from) const {
        if (order.empty()) return -1;
        const int p = from < 0 ? 0 : posOf(from);
        if (p > 0) return order[(size_t)(p - 1)];
        return rep == TxRepeat::List ? order.back() : order[0];
    }
    std::vector<int> upcoming(int from) const {
        std::vector<int> v;
        if (order.empty() || rep == TxRepeat::One) return v;
        int p = from < 0 ? -1 : posOf(from);
        for (size_t k = 0; k + 1 < order.size() + (from < 0 ? 1 : 0) && (int)v.size() < kMaxNext; k++) {
            p++;
            if (p >= (int)order.size()) { if (rep == TxRepeat::Once) break; p = 0; }
            v.push_back(order[(size_t)p]);
        }
        return v;
    }

    TxNowPlaying now() const {
        TxNowPlaying n;
        if (extOn) {
            n = ext;
            n.elapsed = ext.elapsed + std::chrono::duration<double>(std::chrono::steady_clock::now() - extStart).count();
            if (n.seconds > 0) n.elapsed = std::min(n.elapsed, n.seconds);
            return n;
        }
        if (cur < 0) return n;
        const TxSong& s = list[(size_t)cur];
        n.title = s.title; n.artist = s.artist; n.album = s.album; n.seconds = s.seconds;
        n.elapsed = (double)frames / rate;
        n.song = cur + 1;
        n.item = item;
        for (int i : upcoming(cur)) n.next.push_back(label(list[(size_t)i].title, list[(size_t)i].artist));
        return n;
    }

    void pushRds() {   // a change of the station: from now on RDS follows it
        rdsUsed = true;
        RdsLive& L = RdsLive::global();
        std::string e;
        if (!name.empty()) L.apply("PS", name, e);
        const TxNowPlaying n = now();
        if (!n.title.empty()) {
            std::string rt;
            int ty[2], at[2], ln[2];
            txSongRadioText(n.title, n.artist, rt, ty, at, ln);
            RdsTag a, b;
            a.type = ty[0]; a.start = at[0]; a.len = ln[0];
            b.type = ty[1]; b.start = at[1]; b.len = ln[1];
            L.setSongText(rt, a, b);
        } else L.apply("RT", text.empty() ? baseRt : text, e);
    }

    // opens song `idx` (a skip or the next one); one that cannot be opened is skipped, and after a whole list of them it stops (stalled)
    void open(int idx) {
        st.reset();
        buf.clear(); bufPos = 0;
        for (size_t tries = 0; idx >= 0 && tries < list.size(); tries++) {
            auto s = std::make_unique<AudioFileStream>();
            if (s->open(list[(size_t)idx].file, rate)) {
                st = std::move(s);
                cur = idx; frames = 0; item++;
                ended = false;
                std::string nx = "[";
                for (int i : upcoming(cur)) { if (nx.size() > 1) nx += ','; nx += songObj(i); }
                event("song", "\"song\":" + songObj(cur) + ",\"next\":" + nx + "]");
                pushRds();
                return;
            }
            DIAG_EVERY(374162, 5, "The song %s of the transmit song list could not be opened, so it is skipped.", list[(size_t)idx].file.c_str());
            event("error", "\"song\":" + songObj(idx) + ",\"message\":\"the file could not be opened\"");
            idx = nextOf(idx, true);
        }
        cur = -1;
        if (idx >= 0) stalled = true;
        else { ended = !list.empty(); if (ended) event("ended", ""); }
        pushRds();
    }
    void songEnded() {
        if (frames > 0) emptyRun = 0;
        else if (++emptyRun > (int)list.size()) { st.reset(); cur = -1; stalled = true; pushRds(); return; }
        if (rep == TxRepeat::One) { open(cur); return; }
        const int nx = nextOf(cur, true);
        if (nx < 0) {
            st.reset(); cur = -1; ended = true;
            event("ended", "");
            pushRds();
            return;
        }
        open(nx);
    }
    void listChanged() {
        stalled = false;
        emptyRun = 0;
        rebuildOrder();
        event("list", "\"songs\":" + std::to_string(list.size()));
    }
    static int mapMoved(int i, int from, int to) {
        if (i < 0) return i;
        if (i == from) return to;
        if (from < to && i > from && i <= to) return i - 1;
        if (from > to && i >= to && i < from) return i + 1;
        return i;
    }
    bool insert(TxSong s, int at, std::string& err) {
        if (at < 0 || at > (int)list.size() + 1) { err = "at must be a song number from 1 to " + std::to_string(list.size() + 1) + ", or 0 for the end"; return false; }
        const int pos = at == 0 ? (int)list.size() : at - 1;
        list.insert(list.begin() + pos, std::move(s));
        if (cur >= pos) cur++;
        if (want >= pos) want++;
        listChanged();
        return true;
    }
};

TxStation::TxStation() : p_(new Impl) {}
TxStation::~TxStation() = default;
TxStation& TxStation::global() { static TxStation s; return s; }

void TxStation::setFolder(const std::string& dir) { std::lock_guard<std::mutex> lk(p_->mu); p_->folder = dir; }
std::string TxStation::folder() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->folder; }
std::vector<std::string> TxStation::folderSongs() const {
    const std::string dir = folder();
    std::vector<std::string> v;
    if (dir.empty()) return v;
    std::error_code ec;
    for (fs::directory_iterator it(fs::u8path(dir), ec), end; !ec && it != end; it.increment(ec)) {
        std::error_code e2;
        if (it->is_regular_file(e2) && audioExt(it->path())) v.push_back(s8(it->path().filename().u8string()));
    }
    std::sort(v.begin(), v.end());
    return v;
}

static bool probe(const std::string& path, TxSong& s, std::string& err) {
    s.file = path;
    if (!audioFileTags(path, s.title, s.artist, s.album, s.seconds)) { err = "not an audio file that can be read"; return false; }
    if (s.title.empty()) s.title = s8(fs::u8path(path).stem().u8string());
    return true;
}

bool TxStation::addFile(const std::string& path, int at, std::string& err) {
    TxSong s;
    if (!probe(path, s, err)) return false;   // outside the lock: it opens the file
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->insert(std::move(s), at, err);
}

bool TxStation::addFromFolder(const std::string& nm, int at, std::string& err) {
    const std::string dir = folder();
    if (dir.empty()) { err = "no music folder is set"; return false; }
    if (nm.empty() || nm.find('/') != std::string::npos || nm.find('\\') != std::string::npos || nm.find("..") != std::string::npos || nm[0] == '.' || nm.find(':') != std::string::npos) {
        err = "file must be a name in the music folder, not a path";
        return false;
    }
    const fs::path p = fs::u8path(dir) / fs::u8path(nm);
    std::error_code ec;
    if (!fs::is_regular_file(p, ec)) { err = "the music folder has no file " + nm; return false; }
    if (!audioExt(p)) { err = "not a song (WAV, FLAC, MP3, Ogg, Opus, MKA, AIFF, M4A, AAC)"; return false; }
    return addFile(s8(p.u8string()), at, err);
}

int TxStation::addAllFromFolder(int at) {
    int n = 0;
    std::string err;
    for (const std::string& f : folderSongs()) if (addFromFolder(f, at == 0 ? 0 : at + n, err)) n++;
    return n;
}

bool TxStation::remove(int song, std::string& err) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    if (song < 1 || song > (int)d.list.size()) { err = "no song number " + std::to_string(song); return false; }
    const int idx = song - 1;
    d.list.erase(d.list.begin() + idx);
    if (d.want == idx) d.want = -1; else if (d.want > idx) d.want--;
    if (d.cur == idx) {   // the song playing goes: the one that took its place plays next
        d.st.reset(); d.cur = -1;
        if (!d.list.empty() && d.want < 0) d.want = std::min(idx, (int)d.list.size() - 1);
    } else if (d.cur > idx) d.cur--;
    d.listChanged();
    if (d.list.empty()) d.pushRds();
    return true;
}

bool TxStation::move(int song, int to, std::string& err) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    const int n = (int)d.list.size();
    if (song < 1 || song > n) { err = "no song number " + std::to_string(song); return false; }
    if (to < 1 || to > n) { err = "to must be a song number from 1 to " + std::to_string(n); return false; }
    const int from = song - 1, t = to - 1;
    if (from == t) return true;
    TxSong s = std::move(d.list[(size_t)from]);
    d.list.erase(d.list.begin() + from);
    d.list.insert(d.list.begin() + t, std::move(s));
    d.cur = Impl::mapMoved(d.cur, from, t);
    d.want = Impl::mapMoved(d.want, from, t);
    d.listChanged();
    return true;
}

void TxStation::clear() {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    d.list.clear();
    d.st.reset();
    d.cur = d.want = -1;
    d.ended = false;
    d.listChanged();
    d.pushRds();
}

bool TxStation::play(int song, std::string& err) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    if (song < 1 || song > (int)d.list.size()) { err = d.list.empty() ? "the song list is empty" : "no song number " + std::to_string(song); return false; }
    d.want = song - 1;
    d.stalled = false;
    if (d.shuffle) d.rebuildOrder();   // the order goes on from the chosen song
    d.event("skip", "\"song\":" + d.songObj(d.want));
    return true;
}

bool TxStation::next(std::string& err) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    if (d.list.empty()) { err = "the song list is empty"; return false; }
    const int from = d.want >= 0 ? d.want : d.cur;
    const int nx = d.nextOf(from, true);
    if (nx < 0) { err = "the last song of the list is playing (repeat is once)"; return false; }
    d.want = nx;
    d.stalled = false;
    d.event("skip", "\"song\":" + d.songObj(nx));
    return true;
}

bool TxStation::previous(std::string& err) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    if (d.list.empty()) { err = "the song list is empty"; return false; }
    const int pv = d.prevOf(d.want >= 0 ? d.want : d.cur);
    d.want = pv;
    d.stalled = false;
    d.event("skip", "\"song\":" + d.songObj(pv));
    return true;
}

void TxStation::setShuffle(bool on) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->shuffle == on) return;
    p_->shuffle = on;
    p_->listChanged();
}
void TxStation::setRepeat(TxRepeat r) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->rep == r) return;
    p_->rep = r;
    p_->listChanged();
}
bool TxStation::shuffle() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->shuffle; }
TxRepeat TxStation::repeat() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rep; }
std::vector<TxSong> TxStation::songs() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->list; }
int TxStation::current() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->want >= 0 ? p_->want + 1 : p_->cur + 1; }

void TxStation::setName(const std::string& n) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->name = n;
    p_->event("station", "\"name\":\"" + str::jsonEscape(n) + "\"");
    p_->pushRds();
}
void TxStation::setText(const std::string& t) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->text = t;
    p_->event("station", "\"text\":\"" + str::jsonEscape(t) + "\"");
    p_->pushRds();
}
std::string TxStation::name() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->name; }
std::string TxStation::text() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->text; }

void TxStation::setNowPlaying(const std::string& title, const std::string& artist, const std::string& album, double seconds, double elapsed,
                              const std::vector<std::string>& next) {
    if (title.empty()) { clearNowPlaying(); return; }
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    const bool fresh = !d.extOn || title != d.ext.title || artist != d.ext.artist;
    if (fresh) d.item++;
    d.extOn = true;
    d.ext = TxNowPlaying();
    d.ext.title = title; d.ext.artist = artist; d.ext.album = album;
    d.ext.seconds = std::max(0.0, seconds);
    d.ext.elapsed = std::max(0.0, elapsed);
    d.ext.item = d.item;
    for (const std::string& s : next) if (!s.empty() && (int)d.ext.next.size() < kMaxNext) d.ext.next.push_back(s);
    d.extStart = std::chrono::steady_clock::now();
    if (fresh) d.event("nowplaying", "\"title\":\"" + str::jsonEscape(title) + "\",\"artist\":\"" + str::jsonEscape(artist) + "\"");
    d.pushRds();
}
void TxStation::clearNowPlaying() {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (!p_->extOn) return;
    p_->extOn = false;
    p_->ext = TxNowPlaying();
    p_->event("nowplaying", "\"title\":\"\"");
    p_->pushRds();
}
TxNowPlaying TxStation::nowPlaying() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->now(); }

int TxStation::read(float* out, int n) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    int i = 0;
    while (i < n) {
        if (d.want >= 0) { const int w = d.want; d.want = -1; d.open(w); }
        if (!d.st) {
            if (d.cur < 0 && !d.ended && !d.stalled && !d.order.empty()) { d.open(d.nextOf(-1, false)); if (d.st) continue; }
            break;
        }
        if (d.bufPos + 1 >= d.buf.size()) {
            d.buf.clear();
            d.bufPos = 0;
            if (!d.st->decodeSome(d.buf) && d.buf.empty()) { d.songEnded(); if (!d.st) break; continue; }
            if (d.buf.size() < 2) continue;
        }
        out[2 * i] = d.buf[d.bufPos];
        out[2 * i + 1] = d.buf[d.bufPos + 1];
        d.bufPos += 2;
        d.frames++;
        i++;
    }
    for (; i < n; i++) out[2 * i] = out[2 * i + 1] = 0.f;
    return n;
}

void TxStation::setRate(int hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    if (hz < 8000 || hz > 384000 || hz == d.rate) return;
    d.rate = hz;
    if (d.st && d.want < 0) d.want = d.cur;   // the song playing starts again at the new rate
}

std::vector<std::string> TxStation::eventsSince(uint64_t& cursor, int waitMs) {
    std::unique_lock<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    if (cursor > d.evSeq) cursor = d.evSeq;   // a number from before a restart of the program
    if (d.evSeq <= cursor && waitMs > 0) d.evCv.wait_for(lk, std::chrono::milliseconds(waitMs), [&] { return d.evSeq > cursor; });
    std::vector<std::string> v;
    for (const auto& e : d.ev) if (e.first > cursor) v.push_back(e.second);
    cursor = d.evSeq;
    return v;
}
uint64_t TxStation::lastEvent() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->evSeq; }

std::string TxStation::songJson(int song) const { std::lock_guard<std::mutex> lk(p_->mu); return p_->songObj(song - 1); }

std::string TxStation::json() const {
    const std::vector<std::string> folderFiles = folderSongs();
    std::lock_guard<std::mutex> lk(p_->mu);
    const Impl& d = *p_;
    const TxNowPlaying n = d.now();
    std::string o = "{\"name\":\"" + str::jsonEscape(d.name) + "\",\"text\":\"" + str::jsonEscape(d.text) + "\",\"shuffle\":" + (d.shuffle ? "true" : "false") + ",\"repeat\":\"" +
                    txRepeatName(d.rep) + "\",\"playing\":" + (d.cur >= 0 ? "true" : "false") + ",\"ended\":" + (d.ended ? "true" : "false") +
                    ",\"current\":" + std::to_string(d.want >= 0 ? d.want + 1 : d.cur + 1) + ",\"now\":";
    if (n.title.empty()) o += "null";
    else {
        o += "{\"title\":\"" + str::jsonEscape(n.title) + "\",\"artist\":\"" + str::jsonEscape(n.artist) + "\",\"album\":\"" + str::jsonEscape(n.album) + "\",\"seconds\":" + num(n.seconds) +
             ",\"elapsed\":" + num(n.elapsed) + ",\"song\":" + std::to_string(n.song) + ",\"item\":" + std::to_string(n.item) + ",\"next\":[";
        for (size_t i = 0; i < n.next.size(); i++) o += std::string(i ? "," : "") + "\"" + str::jsonEscape(n.next[i]) + "\"";
        o += "]}";
    }
    o += ",\"songs\":[";
    for (size_t i = 0; i < d.list.size(); i++) o += std::string(i ? "," : "") + d.songObj((int)i);
    o += "],\"folder\":\"" + str::jsonEscape(d.folder) + "\",\"folderSongs\":[";
    for (size_t i = 0; i < folderFiles.size(); i++) o += std::string(i ? "," : "") + "\"" + str::jsonEscape(folderFiles[i]) + "\"";
    return o + "],\"event\":" + std::to_string(d.evSeq) + "}";
}

void TxStation::pushRds() {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& d = *p_;
    d.baseRt = RdsLive::global().get().rt;   // the transmitter's own text, for when nothing plays
    if (d.rdsUsed || !d.name.empty() || !d.text.empty() || d.extOn || !d.list.empty()) d.pushRds();   // an unused station leaves RDS as the request set it
}

} // namespace dect2
