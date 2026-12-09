// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M codec command line (standalone build in core/src/kaalm/CMakeLists.txt).
//   kaalm_codec_cli encode in.wav out.kam [--stereo] [--hi] [--internal 24000|32000]
//   kaalm_codec_cli decode in.kam out.wav [--drop-layers N]
// Stream: 16-byte header, then per 40 ms group all layer packets back to back (fixed sizes per profile).
//   "KAM1", profile u8, channels u8, internalRate/1000 u8, reserved u8, ioRate u32le, frames u32le (per channel)
#include "dect2/kaalm/music_codec.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>

using namespace dect2::kaalm;

static bool readFile(const char* p, std::vector<unsigned char>& d) {
    std::ifstream f(p, std::ios::binary);
    if (!f) return false;
    d.assign(std::istreambuf_iterator<char>(f), {});
    return true;
}
static unsigned le32(const unsigned char* p) { return p[0] | p[1] << 8 | p[2] << 16 | (unsigned)p[3] << 24; }
static void put32(std::vector<unsigned char>& o, unsigned v) { for (int i = 0; i < 4; i++) o.push_back((v >> (8 * i)) & 255); }

static bool loadWav(const char* path, std::vector<float>& out, int& rate, int& ch) {
    std::vector<unsigned char> d;
    if (!readFile(path, d) || d.size() < 44 || std::memcmp(d.data(), "RIFF", 4) || std::memcmp(&d[8], "WAVE", 4)) return false;
    size_t o = 12;
    int bits = 0, fmt = 0;
    while (o + 8 <= d.size()) {
        const unsigned sz = le32(&d[o + 4]);
        if (!std::memcmp(&d[o], "fmt ", 4) && o + 24 <= d.size()) { fmt = d[o + 8] | d[o + 9] << 8; ch = d[o + 10] | d[o + 11] << 8; rate = (int)le32(&d[o + 12]); bits = d[o + 22] | d[o + 23] << 8; }
        if (!std::memcmp(&d[o], "data", 4)) {
            if (fmt != 1 || bits != 16 || ch < 1 || ch > 2) return false;
            const size_t n = std::min<size_t>(sz, d.size() - o - 8) / 2;
            out.resize(n);
            for (size_t i = 0; i < n; i++) out[i] = (short)(d[o + 8 + 2 * i] | d[o + 9 + 2 * i] << 8) / 32768.f;
            return true;
        }
        o += 8 + (size_t)sz + (sz & 1);
    }
    return false;
}

static bool saveWav(const char* path, const std::vector<float>& pcm, int rate, int ch) {
    std::vector<unsigned char> o{'R', 'I', 'F', 'F'};
    const unsigned dbytes = (unsigned)pcm.size() * 2;
    put32(o, 36 + dbytes);
    for (char c : {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '}) o.push_back((unsigned char)c);
    put32(o, 16); o.push_back(1); o.push_back(0); o.push_back((unsigned char)ch); o.push_back(0);
    put32(o, (unsigned)rate); put32(o, (unsigned)(rate * ch * 2)); o.push_back((unsigned char)(ch * 2)); o.push_back(0); o.push_back(16); o.push_back(0);
    for (char c : {'d', 'a', 't', 'a'}) o.push_back((unsigned char)c);
    put32(o, dbytes);
    for (float v : pcm) {
        const int s = (int)std::lround(std::max(-1.0f, std::min(1.0f, v)) * 32767.f);
        o.push_back(s & 255); o.push_back((s >> 8) & 255);
    }
    std::ofstream f(path, std::ios::binary);
    f.write((const char*)o.data(), (std::streamsize)o.size());
    return (bool)f;
}

static int usage() {
    std::fprintf(stderr, "usage: kaalm_codec_cli encode in.wav out.kam [--stereo] [--hi] [--internal 24000|32000]\n"
                         "       kaalm_codec_cli decode in.kam out.wav [--drop-layers N]\n");
    return 2;
}

int main(int argc, char** argv) {
    if (argc < 4) return usage();
    const std::string mode = argv[1];
    bool stereo = false, hi = false;
    int internal = 24000, drop = 0;
    for (int i = 4; i < argc; i++) {
        const std::string a = argv[i];
        if (a == "--stereo") stereo = true;
        else if (a == "--hi") hi = true;
        else if (a == "--internal" && i + 1 < argc) internal = std::atoi(argv[++i]);
        else if (a == "--drop-layers" && i + 1 < argc) drop = std::atoi(argv[++i]);
        else return usage();
    }
    if (mode == "encode") {
        std::vector<float> in;
        int rate = 0, ch = 0;
        if (!loadWav(argv[2], in, rate, ch)) { std::fprintf(stderr, "cannot read 16-bit mono/stereo wav %s\n", argv[2]); return 1; }
        Config c;
        c.profile = hi ? Profile::Hi : Profile::Std;
        c.channels = stereo ? 2 : 1;
        c.internalRate = internal;
        c.ioRate = rate;
        if (!configValid(c)) { std::fprintf(stderr, "unsupported rate or channel setup\n"); return 1; }
        std::vector<float> pcm;  // match the stream's channel count: duplicate mono for --stereo, average stereo for mono
        const size_t frames = in.size() / ch;
        for (size_t i = 0; i < frames; i++) {
            if (c.channels == 2) { pcm.push_back(in[i * ch]); pcm.push_back(in[i * ch + (ch == 2 ? 1 : 0)]); }
            else pcm.push_back(ch == 2 ? 0.5f * (in[2 * i] + in[2 * i + 1]) : in[i]);
        }
        Encoder enc(c);
        const auto groups = enc.encode(pcm);
        std::vector<unsigned char> o{'K', 'A', 'M', '1', (unsigned char)c.profile, (unsigned char)c.channels, (unsigned char)(internal / 1000), 0};
        put32(o, (unsigned)rate);
        put32(o, (unsigned)frames);
        const ProfileInfo& pi = enc.info();
        for (const auto& g : groups) for (int k = 0; k < pi.numLayers; k++) o.insert(o.end(), g[k].begin(), g[k].end());
        std::ofstream f(argv[3], std::ios::binary);
        f.write((const char*)o.data(), (std::streamsize)o.size());
        if (!f) { std::fprintf(stderr, "cannot write %s\n", argv[3]); return 1; }
        std::printf("%s, %d ch, %d Hz io, %d Hz internal, %zu groups of 40 ms\n", hi ? "Hi" : "Std", c.channels, rate, internal, groups.size());
        int cum = 0;
        for (int k = 0; k < pi.numLayers; k++) {
            cum += pi.layerBytes[k];
            std::printf("layer %d: %d bytes/group, %zu bytes total, prefix %.1f kbit/s\n", k, pi.layerBytes[k], groups.size() * pi.layerBytes[k], cum * 0.2);
        }
        std::printf("stream: %zu bytes (16 header + %zu payload)\n", o.size(), o.size() - 16);
        return 0;
    }
    if (mode == "decode") {
        std::vector<unsigned char> d;
        if (!readFile(argv[2], d) || d.size() < 16 || std::memcmp(d.data(), "KAM1", 4)) { std::fprintf(stderr, "not a KAM1 stream\n"); return 1; }
        Config c;
        c.profile = d[4] ? Profile::Hi : Profile::Std;
        c.channels = d[5];
        c.internalRate = d[6] * 1000;
        c.ioRate = (int)le32(&d[8]);
        const unsigned frames = le32(&d[12]);
        if (!configValid(c)) { std::fprintf(stderr, "bad stream header\n"); return 1; }
        const ProfileInfo pi = profileInfo(c);
        const size_t groups = (d.size() - 16) / pi.groupBytes;
        if (drop < 0 || drop > pi.numLayers - 1) { std::fprintf(stderr, "--drop-layers must be 0..%d\n", pi.numLayers - 1); return 1; }
        Decoder dec(c, (long long)frames);
        std::vector<float> out;
        size_t pos = 16;
        for (size_t g = 0; g < groups; g++) {
            std::vector<Packet> l(pi.numLayers);
            for (int k = 0; k < pi.numLayers; k++) {
                if (k < pi.numLayers - drop) l[k].assign(d.begin() + pos, d.begin() + pos + pi.layerBytes[k]);
                pos += pi.layerBytes[k];
            }
            dec.decodeGroup(l, out);
        }
        dec.finish(out);
        if (!saveWav(argv[3], out, c.ioRate, c.channels)) { std::fprintf(stderr, "cannot write %s\n", argv[3]); return 1; }
        std::printf("decoded %zu groups, %d of %d layers, %zu frames\n", groups, pi.numLayers - drop, pi.numLayers, out.size() / c.channels);
        return 0;
    }
    return usage();
}
