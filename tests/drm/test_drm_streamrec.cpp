// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #893: the DRM "as broadcast" recording writes the xHE-AAC access units into an MP4 audio file: an ftyp box, the AudioSpecificConfig of the
// stream in the esds box, every access unit in mdat, nothing before the first unit, and the recording ends when the config changes.
#include "dect2/drm/drm_stream_rec.h"
#include "dect2/drm/drm_audio.h"
#include "dect2/drm/drm_msg.h"
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

using namespace dect2::drm;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static std::vector<uint8_t> readFile(const std::string& p) { std::ifstream f(p, std::ios::binary); return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), {}); }
static size_t find(const std::vector<uint8_t>& h, const std::vector<uint8_t>& n) {
    if (n.empty() || h.size() < n.size()) return std::string::npos;
    for (size_t i = 0; i + n.size() <= h.size(); i++) if (std::memcmp(&h[i], n.data(), n.size()) == 0) return i;
    return std::string::npos;
}
static std::vector<uint8_t> tag(const char* t) { return std::vector<uint8_t>(t, t + 4); }

int main() {
    // a real xHE-AAC config: 38.4 kHz mono, 2:1 SBR (the bits of tests/drm/test_drm_xhe_lib.cpp)
    struct Bits { std::vector<uint8_t> b; int n = 0; void put(unsigned v, int k) { for (int i = k - 1; i >= 0; i--) { if ((n & 7) == 0) b.push_back(0); if ((v >> i) & 1) b.back() |= (uint8_t)(0x80 >> (n & 7)); n++; } } };
    SdcAudio a; a.coding = 3; a.mode = 0; a.rateCode = 6;
    Bits c; c.put(2, 2); c.put(1, 1); c.put(0, 3); c.put(5, 4); c.put(9, 4); c.put(0, 2);
    c.put(1, 2); c.put(3, 4); c.put(0, 4); c.put(0, 1); c.put(0, 1);
    a.config = c.b;
    const std::vector<uint8_t> asc = xheAscFromSdc(a);
    CHECK(!asc.empty(), "the ASC is built");

    const std::string path = (std::filesystem::temp_directory_path() / "onair_test_drm_streamrec.m4a").string();
    std::filesystem::remove(path);
    XheRecorder& r = XheRecorder::instance();
    std::string err;
    CHECK(r.start(path, err), "start: %s", err.c_str());
    CHECK(r.active() && !r.stats().writing, "active, nothing written before the first unit");
    CHECK(!std::filesystem::exists(path), "no file before the first access unit");

    std::vector<std::vector<uint8_t>> units;
    for (int k = 0; k < 50; k++) { std::vector<uint8_t> u((size_t)(60 + k * 3)); for (size_t i = 0; i < u.size(); i++) u[i] = (uint8_t)(k * 7 + i * 13); units.push_back(u); }
    for (auto& u : units) r.offer(asc, 38400, 1, u.data(), u.size(), 2560);   // 2048 samples at 38.4 kHz = 2560 at 48 kHz
    const StreamRecStats s = r.stats();
    CHECK(s.writing && s.frames == 50, "50 units written (%llu)", (unsigned long long)s.frames);
    CHECK(s.seconds > 2.6 && s.seconds < 2.7, "50 x 53.3 ms = 2.67 s (%.3f)", s.seconds);
    r.stop();
    CHECK(!r.active(), "stopped");

    const std::vector<uint8_t> f = readFile(path);
    CHECK(f.size() > 8 && find(f, tag("ftyp")) == 4, "an MP4 file (%zu bytes)", f.size());
    CHECK(find(f, tag("mp4a")) != std::string::npos && find(f, tag("esds")) != std::string::npos, "an mp4a track with an esds box");
    CHECK(find(f, asc) != std::string::npos, "the AudioSpecificConfig is in the file");
    CHECK(find(f, units[0]) != std::string::npos && find(f, units[49]) != std::string::npos, "the access units are in the file, unchanged");

    // another config during a recording ends it
    CHECK(r.start(path, err), "start again");
    r.offer(asc, 38400, 1, units[0].data(), units[0].size(), 2560);
    std::vector<uint8_t> other = asc; other.back() ^= 0x01;
    r.offer(other, 38400, 1, units[1].data(), units[1].size(), 2560);
    const StreamRecStats s2 = r.stats();
    CHECK(!s2.active && !s2.error.empty() && s2.frames == 1, "a new config ends the recording (active %d, frames %llu)", s2.active, (unsigned long long)s2.frames);
    r.offer(asc, 38400, 1, units[2].data(), units[2].size(), 2560);
    CHECK(r.stats().frames == 1, "nothing is written after it ended");
    std::filesystem::remove(path);
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
