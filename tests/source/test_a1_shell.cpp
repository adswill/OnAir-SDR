// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// 5.2 app shell fixes: a huge WAV fmt chunk is refused, IQ recording continues in a new numbered file instead of stopping at the cap
// (capHit_ reset on every start, SigMF sampleCount counts only written samples, gaps become annotations).
#include "dect2/source/iq_file.h"
#include "dect2/source/iq_record.h"
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <chrono>

using namespace dect2;
namespace fs = std::filesystem;
static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

static std::string slurp(const fs::path& p) { std::ifstream f(p, std::ios::binary); return std::string(std::istreambuf_iterator<char>(f), {}); }

int main() {
    const fs::path dir = fs::temp_directory_path() / "onair_a1_shell";
    fs::remove_all(dir);
    fs::create_directories(dir);

    {   // a WAV whose fmt chunk claims 4 GB is refused before anything is allocated
        const fs::path w = dir / "huge.wav";
        std::ofstream f(w, std::ios::binary);
        const unsigned char h[] = {'R','I','F','F', 0x24,0,0,0, 'W','A','V','E', 'f','m','t',' ', 0xF0,0xFF,0xFF,0xFF, 1,0,2,0};
        f.write((const char*)h, sizeof h);
        f.close();
        IqFileInfo info; std::string err;
        CHECK(!probeIqFile(w.string(), info, err, false) && !err.empty(), "a 4 GB fmt chunk is refused");
    }

    {   // the cap rolls over into numbered files; capHit_ is reset by start(), the BLUE branch included
        IqRecorder r;
        r.setMaxBytes(4096);
        r.setSigmf(true, 100e6, "test");
        std::vector<cf32> blk(1024, cf32(0.5f, -0.5f));   // 2048 bytes as cs8
        std::string err;
        const std::string base = (dir / "rec.cs8").string();
        CHECK(r.start(base, FileFormat::CS8, 1e6, err), "recording starts");
        for (int i = 0; i < 6; i++) { r.push(blk.data(), blk.size()); std::this_thread::sleep_for(std::chrono::milliseconds(20)); }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        CHECK(r.capReached(), "the cap was reached");
        CHECK(r.active(), "the recording is still running after the cap");
        r.stop();
        const RecordingStats st = r.stats();
        CHECK(st.segment >= 2, "the recording continued in a second file");
        CHECK(fs::exists(dir / "rec_part2.cs8"), "the second file exists");
        CHECK(fs::exists(dir / "rec_part2.sigmf-meta"), "the second file has its own SigMF meta");
        CHECK(fs::file_size(dir / "rec.cs8") == 4096, "the first file holds exactly the cap");
        CHECK(slurp(dir / "rec.sigmf-meta").find("\"core:sample_count\": 2048") != std::string::npos, "the first meta counts the samples written to it");
        std::string e2;
        CHECK(r.start((dir / "x.tmp").string(), FileFormat::CS8, 1e6, e2), "a BLUE recording starts");
        CHECK(!r.capReached(), "start() clears the cap flag, also for BLUE");
        r.stop();
    }

    {   // gaps become annotations
        const std::string j = sigmfAddGaps("{\n  \"annotations\": []\n}\n", {{10, 5}});
        CHECK(j.find("\"core:sample_start\": 10") != std::string::npos && j.find("5 samples were dropped") != std::string::npos, "a gap is annotated");
        CHECK(sigmfAddGaps("{\"annotations\": []}", {}) == "{\"annotations\": []}", "no gap, no change");
    }
    CHECK(IqRecorder::segmentPath("/a/b.c/rec", 3) == "/a/b.c/rec_part3" && IqRecorder::segmentPath("x.cs8", 1) == "x.cs8", "segment names");

    fs::remove_all(dir);
    printf(fails ? "a1 shell: FAILED\n" : "a1 shell: ok\n");
    return fails ? 1 : 0;
}
