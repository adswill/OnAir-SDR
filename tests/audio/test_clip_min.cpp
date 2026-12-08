// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Delete clips shorter than N s" (audio/clip_min.h) in the per-call recorder and the audio recorder.
#include "dect2/audio/audio_rec.h"
#include "dect2/audio/clip_min.h"
#include "dect2/trunkpool/trunkpool.h"
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

using namespace dect2;
namespace fs = std::filesystem;

static int fails = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); fails++; } } while (0)

static std::string slurp(const fs::path& p) {
    std::ifstream f(p, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

// one trunked call of `sec` seconds; the wav path when kept
static std::string call(const fs::path& dir, int id, double sec) {
    tpool::CallRecorder r;
    tpool::CallMeta m;
    m.id = (decltype(m.id))id; m.system = "t"; m.tg = 1;
    CHECK(r.begin(dir.string(), m));
    const std::vector<float> x((size_t)(sec * 8000), 0.25f);
    r.feed(x.data(), (int)x.size(), 8000);
    return r.finish(nullptr);
}

// `secs`: alternating sound and silence, starting with sound
static void record(const fs::path& path, const AudioRecOptions& o, const std::vector<double>& secs) {
    AudioRecorder& rec = AudioRecorder::instance();
    std::string err;
    CHECK(rec.start(path.string(), o, err));
    static int src = 0;
    bool sound = true;
    for (double s : secs) {
        const std::vector<float> x((size_t)(s * 48000) * 2, sound ? 0.25f : 0.f);
        AudioRecorder::offer(&src, x.data(), (int)(x.size() / 2), 48000);
        sound = !sound;
    }
    rec.stop();
}

int main() {
    const fs::path dir = fs::temp_directory_path() / "onair_test_clip_min";
    fs::remove_all(dir);
    fs::create_directories(dir);

    // off by default: everything is kept
    CHECK(clipmin::seconds() == 0);
    CHECK(!clipmin::tooShort(0.01));
    CHECK(fs::exists(call(dir, 1, 0.25)));

    clipmin::setSeconds(1.0);
    CHECK(call(dir, 2, 0.5).empty());
    const std::string eq = call(dir, 3, 1.0), longer = call(dir, 4, 2.0);
    CHECK(!eq.empty() && fs::exists(eq));
    CHECK(!longer.empty() && fs::exists(longer));
    int wav = 0, json = 0;
    for (const auto& e : fs::directory_iterator(dir)) { wav += e.path().extension() == ".wav"; json += e.path().extension() == ".json"; }
    CHECK(wav == 3 && json == 3);   // the dropped call left neither file

    // a recording the user starts and stops by hand is kept, however short
    const fs::path manual = dir / "manual.wav";
    record(manual, AudioRecOptions(), {0.5});
    CHECK(fs::exists(manual));
    CHECK(AudioRecorder::instance().stats().files == 1);

    // one file per transmission: the short one goes (its pre-roll and hang do not count), the long one stays
    AudioRecOptions split;
    split.gated = true; split.split = true;
    record(dir / "s.wav", split, {0.5, 5.0, 2.0, 5.0});
    CHECK(!fs::exists(dir / "s.wav"));
    CHECK(fs::exists(dir / "s_2.wav"));
    CHECK(AudioRecorder::instance().stats().files == 1);

    // a file already there under the same name is not touched
    const fs::path old = dir / "p.wav";
    { std::ofstream f(old, std::ios::binary); f << "keep me"; }
    record(old, split, {0.5});
    CHECK(slurp(old) == "keep me");
    CHECK(AudioRecorder::instance().stats().files == 0);
    CHECK(!fs::exists(dir / "p_2.wav"));

    // a recording OnAir starts itself for one transmission
    AudioRecOptions clip;
    clip.autoClip = true;
    record(dir / "hit.wav", clip, {0.5});
    CHECK(!fs::exists(dir / "hit.wav"));

    clipmin::setSeconds(0);
    record(dir / "off.wav", split, {0.5});
    CHECK(fs::exists(dir / "off.wav"));

    fs::remove_all(dir);
    if (!fails) std::printf("ok\n");
    return fails ? 1 : 0;
}
