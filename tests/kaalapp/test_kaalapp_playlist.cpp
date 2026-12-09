// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal playlists: play order, shuffle with a seed, repeat modes, name derivation, .m3u8, missing files, the settings round trip and the gapless
// source (two generated WAV files). No GUI, no sound.
#include "playlist_source.h"
#include "settings.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <set>
#include <unistd.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

namespace fs = std::filesystem;
using namespace kaalapp;

static void wav(const std::string& path, int rate, int frames, int16_t value) {
    std::ofstream f(path, std::ios::binary);
    auto w32 = [&](uint32_t v) { f.write((const char*)&v, 4); };
    auto w16 = [&](uint16_t v) { f.write((const char*)&v, 2); };
    const uint32_t bytes = (uint32_t)frames * 4;
    f.write("RIFF", 4); w32(36 + bytes); f.write("WAVEfmt ", 8); w32(16); w16(1); w16(2); w32((uint32_t)rate); w32((uint32_t)rate * 4); w16(4); w16(16);
    f.write("data", 4); w32(bytes);
    for (int i = 0; i < frames; i++) { w16((uint16_t)value); w16((uint16_t)value); }
}

static std::vector<int> drain(PlaylistSource& src, int blocks, int blockFrames) {   // the track number (value / 1000) of every frame
    std::vector<int> out;
    std::vector<float> b((size_t)blockFrames * 2);
    for (int k = 0; k < blocks; k++) {
        src.pull(b.data(), blockFrames);
        for (int i = 0; i < blockFrames; i++) out.push_back((int)std::lround(b[(size_t)i * 2] * 32768.0 / 1000.0));
    }
    return out;
}

int main() {
    const fs::path dir = fs::temp_directory_path() / ("kaalapp_playlist_test_" + std::to_string((long)getpid()));
    fs::create_directories(dir);
    {   // order and shuffle
        CHECK(playOrder(4, false, 7) == (std::vector<size_t>{0, 1, 2, 3}));
        const auto a = playOrder(50, true, 42), b = playOrder(50, true, 42), c = playOrder(50, true, 43), r1 = playOrder(50, true, 42, 1);
        CHECK(a == b && a != c && a != r1);
        CHECK(std::set<size_t>(a.begin(), a.end()).size() == 50 && *std::max_element(a.begin(), a.end()) == 49);
        CHECK(a != playOrder(50, false, 42));
        CHECK(playOrder(0, true, 1).empty() && playOrder(1, true, 1) == std::vector<size_t>{0});
    }
    {   // repeat list: wraps; repeat one: stays unless skipped; play once: ends; prev wraps
        PlaylistCursor l(3, false, 1, RepeatMode::List);
        CHECK(l.start() == 0 && l.next() == 1 && l.next() == 2 && l.peekNext() == 0 && l.next() == 0 && l.prev() == 2 && l.prev() == 1);
        PlaylistCursor o(3, false, 1, RepeatMode::One);
        CHECK(o.start() == 0 && o.next() == 0 && o.next() == 0 && o.next(true) == 1 && o.next() == 1 && o.peekNext() == 1);
        PlaylistCursor once(2, false, 1, RepeatMode::Once);
        CHECK(once.start() == 0 && once.next() == 1 && once.peekNext() == -1 && once.next() == -1 && once.finished() && once.next() == -1);
        PlaylistCursor none(0, false, 1, RepeatMode::List);
        CHECK(none.start() == -1 && none.finished());
        // shuffled repeat list plays every track once per round
        PlaylistCursor s(6, true, 5, RepeatMode::List);
        std::set<int> seen;
        seen.insert(s.start());
        for (int i = 0; i < 5; i++) seen.insert(s.next());
        CHECK(seen.size() == 6);
    }
    {   // missing files are skipped
        const std::vector<bool> ok = {true, false, true, false};
        PlaylistCursor c(4, false, 1, RepeatMode::List, [&](size_t i) { return (bool)ok[i]; });
        CHECK(c.start() == 0 && c.next() == 2 && c.next() == 0 && c.prev() == 2);
        PlaylistCursor allBad(3, false, 1, RepeatMode::List, [](size_t) { return false; });
        CHECK(allBad.start() == -1 && allBad.finished());
        PlaylistCursor lastBad(3, false, 1, RepeatMode::Once, [](size_t i) { return i != 2; });
        CHECK(lastBad.start() == 0 && lastBad.next() == 1 && lastBad.next() == -1);
    }
    {   // names
        CHECK(fileStem("/a/b/Song One.mp3") == "Song One" && fileStem("C:\\m\\x.y.flac") == "x.y" && fileStem(".hidden") == ".hidden");
        CHECK(trackLabel("/a/Song.mp3", "") == "Song" && trackLabel("/a/Song.mp3", "  Real Title ") == "Real Title" && trackLabel("/a/Song.mp3", "   ") == "Song");
        SlotConfig c;
        c.serviceName = "Radio Alpha 123456789";
        CHECK(serviceNameFor(c, "/a/x.mp3", "T") == "Radio Alpha 1234");
        c.useFileName = true;
        CHECK(serviceNameFor(c, "/a/A very long file name here.mp3", "") == "A very long file");
        CHECK(serviceNameFor(c, "/a/x.mp3", "Tagged") == "Tagged");
        CHECK(serviceNameFor(c, "", "") == "Radio Alpha 1234");   // nothing playing: the typed name
        CHECK(nowPlayingFor("/a/" + std::string(100, 'q') + ".mp3", "").size() == 64 && nowPlayingFor("", "x").empty());
        CHECK(cutText("\xC3\xA9\xC3\xA9\xC3\xA9", 5) == "\xC3\xA9\xC3\xA9");   // never half a character
        CHECK(beaconTextFor("Svc", "Song") == "Svc: Song" && beaconTextFor("", "Song") == "Song" && beaconTextFor("Svc", "") == "Svc");
        SlotConfig big;
        big.serviceName = std::string(40, 'a'); big.callsign = std::string(40, 'b'); big.nowPlaying = std::string(200, 'c');
        big.sanitize();
        CHECK(big.serviceName.size() == 16 && big.callsign.size() == 12 && big.nowPlaying.size() == 64);
    }
    {   // m3u8
        const auto t = parseM3u8("\xEF\xBB\xBF#EXTM3U\r\n#EXTINF:1,x\r\n/music/a.mp3\r\n\r\n  /music/b b.flac  \r\nrel/c.wav\r\n", "/lists");
        CHECK(t.size() == 3 && t[0] == "/music/a.mp3" && t[1] == "/music/b b.flac" && t[2] == "/lists/rel/c.wav");
        CHECK(parseM3u8("# only a comment\n\n").empty());
        const std::vector<std::string> in = {"/x/1.mp3", "/x/two words.wav"};
        CHECK(parseM3u8(saveM3u8Text(in)) == in);
        const std::string f = (dir / "list.m3u8").string();
        std::string err;
        CHECK(saveM3u8File(f, in, err));
        std::vector<std::string> back;
        CHECK(loadM3u8File(f, back, err) && back == in);
        CHECK(!loadM3u8File((dir / "nope.m3u8").string(), back, err) && !err.empty());
    }
    {   // folder listing: audio only, sorted by name
        const fs::path d = dir / "folder";
        fs::create_directories(d / "sub");
        for (const char* n : {"b.wav", "A.mp3", "c.txt", "a2.flac"}) std::ofstream((d / n).string()) << "x";
        const auto l = listAudioFolder(d.string());
        CHECK(l.size() == 3 && fs::path(l[0]).filename() == "A.mp3" && fs::path(l[1]).filename() == "a2.flac" && fs::path(l[2]).filename() == "b.wav");
        CHECK(listAudioFolder((dir / "missing").string()).empty());
        CHECK(isAudioFile("x.MP3") && !isAudioFile("x.txt") && trackExists(l[0]) && !trackExists((d / "sub").string()));
    }
    {   // settings round trip
        Settings s;
        s.slots[0].serviceName = "My Station"; s.slots[0].callsign = "A1BC/P"; s.slots[0].useFileName = true; s.slots[0].shuffle = true;
        s.slots[0].repeat = RepeatMode::Once; s.slots[0].seed = 123456789u;
        s.slots[0].tracks = {"/m/one.mp3", "/m/with space.wav", "/gone/x.flac"};
        s.slots[1].serviceName = "B side"; s.slots[1].tracks = {"/m/b.mp3"};
        const Settings b = Settings::parse(s.text());
        CHECK(b.text() == s.text());
        CHECK(b.slots[0].tracks == s.slots[0].tracks && b.slots[0].serviceName == "My Station" && b.slots[0].callsign == "A1BC/P");
        CHECK(b.slots[0].useFileName && b.slots[0].shuffle && b.slots[0].repeat == RepeatMode::Once && b.slots[0].seed == 123456789u);
        CHECK(b.slots[1].serviceName == "B side" && b.slots[1].tracks.size() == 1 && !b.slots[1].shuffle && b.slots[1].repeat == RepeatMode::List);
        const Settings d = Settings::parse("slota.count=3\nslota.t0=/a.mp3\nslota.t2=/c.mp3\nslota.repeat=9\nslota.seed=-4\nslota.name=" + std::string(40, 'z') + "\n");
        CHECK(d.slots[0].tracks.size() == 2 && d.slots[0].repeat == RepeatMode::List && d.slots[0].seed == 1 && d.slots[0].serviceName.size() == 16);
        const Settings e;
        CHECK(!e.slots[0].shuffle && e.slots[0].repeat == RepeatMode::List);   // defaults: shuffle off, Repeat list
    }
    {   // the gapless source: 1000-frame track "1", 700-frame track "2", a missing file between, Repeat list
        const std::string a = (dir / "a.wav").string(), b = (dir / "b.wav").string(), c = (dir / "c.wav").string();
        wav(a, 48000, 1000, 1000); wav(b, 48000, 700, 2000);
        {
            SlotConfig sc;
            sc.tracks = {a, (dir / "missing.wav").string(), b};
            PlaylistSource src(sc);
            const auto v = drain(src, 1, 1);   // starts on track 1
            CHECK(v[0] == 1);
            const auto v2 = drain(src, 9, 300);   // 2700 frames after the first one
            std::vector<int> all = v;
            all.insert(all.end(), v2.begin(), v2.end());
            // 1000 x 1, 700 x 2, 1000 x 1, ... no zero anywhere
            bool ok = true;
            for (size_t i = 0; i < all.size(); i++) {
                const size_t m = i % 1700;
                const int want = m < 1000 ? 1 : 2;
                if (all[i] != want) { ok = false; fprintf(stderr, "frame %zu: %d want %d\n", i, all[i], want); break; }
            }
            CHECK(ok);
            const PlaylistStatus st = src.status();
            CHECK(st.cur.index == 2 || st.cur.index == 0);
            CHECK(st.changes >= 3 && !st.finished);
        }
        {   // play once ends in silence; skip and previous
            SlotConfig sc;
            sc.tracks = {a, b};
            sc.repeat = RepeatMode::Once;
            PlaylistSource src(sc);
            const auto v = drain(src, 1, 1900);
            CHECK(v[999] == 1 && v[1000] == 2 && v[1699] == 2 && v[1700] == 0 && v[1899] == 0);
            CHECK(src.status().finished);
            SlotConfig s2;
            s2.tracks = {a, b};
            PlaylistSource q(s2);
            drain(q, 1, 100);
            CHECK(q.status().cur.index == 0 && q.status().next.index == 1 && q.status().cur.label == "a");
            q.skip();
            const auto w = drain(q, 1, 10);
            CHECK(w[0] == 2 && q.status().cur.index == 1);
            q.previous();
            CHECK(drain(q, 1, 10)[0] == 1);
            CHECK(q.status().elapsed > 0 && q.status().cur.seconds > 0.01);
        }
        {   // repeat one stays on the track; nothing playable gives silence and finished
            SlotConfig sc;
            sc.tracks = {b};
            sc.repeat = RepeatMode::One;
            PlaylistSource src(sc);
            const auto v = drain(src, 1, 2100);
            bool ok = true;
            for (int x : v) ok = ok && x == 2;
            CHECK(ok);
            SlotConfig bad;
            bad.tracks = {(dir / "x.wav").string()};
            PlaylistSource q(bad);
            CHECK(drain(q, 1, 50)[0] == 0 && q.status().finished);
            std::ofstream((dir / "junk.mp3").string()) << "not audio at all";
            SlotConfig junk;
            junk.tracks = {(dir / "junk.mp3").string(), a};
            PlaylistSource j(junk);
            CHECK(drain(j, 1, 10)[0] == 1);   // an unreadable file is skipped
        }
        {   // resampling: a 24 kHz file plays twice as many frames at 48 kHz
            wav(c, 24000, 500, 3000);
            SlotConfig sc;
            sc.tracks = {c};
            sc.repeat = RepeatMode::Once;
            PlaylistSource src(sc);
            const auto v = drain(src, 1, 1200);
            int n = 0;
            for (int x : v) if (x == 3) n++;
            CHECK(n > 960 && n <= 1010);
            CHECK(readTitleTag(c).empty());
        }
    }
    std::error_code ec;
    fs::remove_all(dir, ec);
    if (fails) { fprintf(stderr, "%d failures\n", fails); return 1; }
    printf("test_kaalapp_playlist: ok\n");
    return 0;
}
