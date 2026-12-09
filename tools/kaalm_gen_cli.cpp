// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// kaalm_gen_cli: WAV file(s) + text arguments -> 48 kHz WAV of a KAAL-M broadcast.
//   kaalm_gen_cli --profile 2x24 --slot0 a.wav --slot1 b.wav --name0 "Radio One" --call0 ABC123 --station "Group" --now "Artist - Title"
//                 [--bio text] [--country AE] [--lang en] [--af 6090000,7300000] [--pic cover.jpg] [--baseband] -o out.wav
// Profiles: 2x24, 2x32, 1x72, 1x32, 1x16, 1x6. --baseband writes a 2-channel float WAV (I, Q) instead of the real passband.
#include "dect2/kaalm/generator.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>

using namespace dect2::kaalm;

static void wr32(FILE* f, uint32_t v) { for (int i = 0; i < 4; i++) std::fputc((int)(v >> (8 * i)) & 255, f); }
static void wr16(FILE* f, uint16_t v) { std::fputc(v & 255, f); std::fputc(v >> 8, f); }
static bool writeWav(const char* path, const float* d, size_t frames, int ch, bool floatFmt) {
    FILE* f = std::fopen(path, "wb");
    if (!f) return false;
    const int bytes = floatFmt ? 4 : 2;
    const uint32_t dataLen = (uint32_t)(frames * ch * bytes);
    std::fwrite("RIFF", 1, 4, f); wr32(f, 36 + dataLen); std::fwrite("WAVEfmt ", 1, 8, f);
    wr32(f, 16); wr16(f, floatFmt ? 3 : 1); wr16(f, (uint16_t)ch); wr32(f, 48000); wr32(f, 48000 * ch * bytes);
    wr16(f, (uint16_t)(ch * bytes)); wr16(f, (uint16_t)(bytes * 8));
    std::fwrite("data", 1, 4, f); wr32(f, dataLen);
    for (size_t i = 0; i < frames * ch; i++) {
        if (floatFmt) std::fwrite(&d[i], 4, 1, f);
        else { const float v = std::max(-1.f, std::min(1.f, d[i])); wr16(f, (uint16_t)(int16_t)std::lround(v * 32767)); }
    }
    std::fclose(f);
    return true;
}

int main(int argc, char** argv) {
    std::string out, prof = "2x24", wav[2], name[2], call[2], pics;
    StationMetadata md;
    bool baseband = false;
    std::vector<Picture> pictures;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto val = [&]() -> std::string { if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); std::exit(2); } return argv[++i]; };
        if (a == "-o") out = val();
        else if (a == "--profile") prof = val();
        else if (a == "--slot0") wav[0] = val();
        else if (a == "--slot1") wav[1] = val();
        else if (a == "--name0") name[0] = val();
        else if (a == "--name1") name[1] = val();
        else if (a == "--call0") call[0] = val();
        else if (a == "--call1") call[1] = val();
        else if (a == "--station") md.stationName = val();
        else if (a == "--callsign") md.callsign = val();
        else if (a == "--now") md.nowPlaying = val();
        else if (a == "--bio") md.bio = val();
        else if (a == "--country") md.country = val();
        else if (a == "--lang") md.language = val();
        else if (a == "--af") { std::string v = val(); size_t p = 0; while (p < v.size()) { size_t q = v.find(',', p); if (q == std::string::npos) q = v.size(); md.alternateFrequenciesHz.push_back((uint32_t)std::strtoul(v.substr(p, q - p).c_str(), nullptr, 10)); p = q + 1; } }
        else if (a == "--pic") {
            std::ifstream f(val(), std::ios::binary);
            Picture pc;
            pc.id = (uint16_t)(pictures.size() + 1);
            pc.title = "picture " + std::to_string(pc.id);
            pc.data.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
            if (pc.data.empty()) { std::fprintf(stderr, "cannot read picture\n"); return 2; }
            pictures.push_back(pc);
        }
        else if (a == "--baseband") baseband = true;
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
    }
    if (out.empty()) { std::fprintf(stderr, "usage: kaalm_gen_cli --profile 2x24 --slot0 a.wav [--slot1 b.wav] ... -o out.wav\n"); return 2; }
    ProfileId id;
    if (prof == "2x24") id = ProfileId::Layered2x24;
    else if (prof == "2x32") id = ProfileId::Strong2x32;
    else if (prof == "1x72") id = ProfileId::Stereo1x72;
    else if (prof == "1x32") id = ProfileId::Narrow1x32;
    else if (prof == "1x16") id = ProfileId::Narrow1x16;
    else if (prof == "1x6") id = ProfileId::Ssb1x6;
    else { std::fprintf(stderr, "unknown profile %s\n", prof.c_str()); return 2; }
    try {
        Generator g;
        g.setProfile(id);
        for (int s = 0; s < g.profile().slots; s++)
            if (!wav[s].empty()) g.setSlotFromWav(s, wav[s], name[s], call[s]);
        g.setMetadata(md);
        g.setPictures(pictures);
        bool ok;
        if (baseband) {
            const auto z = g.renderBaseband();
            std::vector<float> iq(z.size() * 2);
            for (size_t i = 0; i < z.size(); i++) { iq[2 * i] = z[i].real(); iq[2 * i + 1] = z[i].imag(); }
            ok = writeWav(out.c_str(), iq.data(), z.size(), 2, true);
        } else {
            const auto x = g.render();
            ok = writeWav(out.c_str(), x.data(), x.size(), 1, false);
        }
        if (!ok) { std::fprintf(stderr, "cannot write %s\n", out.c_str()); return 1; }
        const RenderStats& st = g.stats();
        std::printf("%s: %d superframes, %.1f s, generated %.1fx real time\n", g.profile().name, st.superframes, st.audioSeconds, st.realtimeFactor);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
    return 0;
}
