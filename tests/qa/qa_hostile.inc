// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// 5.2 hostile input (included by test_qa_sweep.cpp, inside its namespace): every mode gets files that no radio should send but a broken
// cable, a wrong file format or a gain step can, and must neither crash nor hang. Each (mode, input) runs in its own child process through
// the same Engine path a user has, then retunes and stops under the watchdog. A refused start (a file too short) is a pass; a signal, a
// watchdog hang or a time-out is a failure, unless qa_known.inc lists "<id>/hostile" with the reason.
//   test_qa_sweep --hostile [--shard k/N] [--mode id,..]      the sweep (ctest qa_hostile_NN)
//   test_qa_sweep --hostile-run <id> <rate> <kind> <file>     one child (the parent starts it)

struct HostileKind { const char* name; bool f32; };
const HostileKind kHostile[] = {
    {"zeros", false},     // a radio that sends nothing (a stalled USB stream)
    {"clip", false},      // full-scale noise: every sample at the rails
    {"nyquist", false},   // +max / -max on every other sample: a tone at half the sample rate
    {"impulse", false},   // silence with a full-scale spike every 997 samples
    {"tiny", false},      // 17 samples, then the end of the file
    {"step", false},      // silence, a jump to full-scale noise, silence again (a gain step)
    {"dc", false},        // a constant at full scale, no AC at all
    {"nan", true},        // float noise with NaN, +-Inf and 1e30 in it (a broken float file or driver)
};
constexpr int kNHostile = (int)(sizeof kHostile / sizeof kHostile[0]);

// the file of one kind at `rate`, about `secs` long (at most 6 M samples); false when it could not be written
bool writeHostile(int kind, double rate, double secs, const std::string& path) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return false;
    const size_t n = kHostile[kind].f32 ? std::min<size_t>((size_t)(rate * secs), 6000000) : std::string(kHostile[kind].name) == "tiny" ? 17 : std::min<size_t>((size_t)(rate * secs), 6000000);
    uint32_t s = 0x9E3779B9u ^ (uint32_t)kind;
    auto rnd = [&s]() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; };
    const std::string k = kHostile[kind].name;
    if (kHostile[kind].f32) {
        std::vector<float> b(2 * std::min<size_t>(n, 1u << 16));
        for (size_t done = 0; done < n;) {
            const size_t m = std::min(n - done, b.size() / 2);
            for (size_t i = 0; i < m; i++) {
                const size_t j = done + i;
                float re = ((int)(rnd() & 0xFFFF) - 32768) / 32768.f, im = ((int)(rnd() & 0xFFFF) - 32768) / 32768.f;
                if (j % 100 == 0) re = NAN;
                if (j % 257 == 0) im = INFINITY;
                if (j % 263 == 0) re = -INFINITY;
                if (j % 311 == 0) { re = 1e30f; im = -1e30f; }
                b[2 * i] = re; b[2 * i + 1] = im;
            }
            fwrite(b.data(), sizeof(float), 2 * m, f);
            done += m;
        }
    } else {
        std::vector<int16_t> b(2 * std::min<size_t>(n, 1u << 16));
        for (size_t done = 0; done < n;) {
            const size_t m = std::min(n - done, b.size() / 2);
            for (size_t i = 0; i < m; i++) {
                const size_t j = done + i;
                int16_t re = 0, im = 0;
                const auto full = [&]() { return (int16_t)((rnd() & 1) ? 32767 : -32768); };
                if (k == "clip" || k == "tiny") { re = full(); im = full(); }
                else if (k == "nyquist") { re = im = (j & 1) ? 32767 : -32768; }
                else if (k == "impulse") { if (j % 997 == 0) { re = 32767; im = -32768; } }
                else if (k == "step") { if (j >= n / 3 && j < 2 * n / 3) { re = full(); im = full(); } }
                else if (k == "dc") { re = 32767; im = 32767; }
                b[2 * i] = re; b[2 * i + 1] = im;
            }
            fwrite(b.data(), sizeof(int16_t), 2 * m, f);
            done += m;
        }
    }
    const bool ok = ferror(f) == 0;
    fclose(f);
    return ok;
}

// one child: the file through the Engine until it is read, then a retune and a stop; exit 0 when nothing broke
int hostileChild(const Entry& en, double rate, int kind, const std::string& path) {
    setenv("DECT2_NOPACE", "1", 1);
    TuneSettings t;
    tuneFor(en, rate, t);
    t.synth = SynthConfig();
    Watchdog wd;
    Engine e;
    muteAndConfigure(e, en);
    e.setSpectrumEnabled(true);   // the spectrum and level paths see the input as well
    DeviceInfo dev; dev.kind = DeviceInfo::File; dev.name = path;
    FileOptions fo; fo.path = path; fo.format = kHostile[kind].f32 ? FileFormat::CF32 : FileFormat::CI16; fo.sampleRate = rate; fo.loop = false;
    wd.arm("start", 60);
    if (!e.start(dev, t, fo)) { printf("REFUSED\n"); fflush(stdout); _exit(0); }   // refusing such a file is an answer, not a fault
    wd.disarm();
    wd.arm("reading the file", 90);
    const auto t0 = Clock::now();
    double last = -1; auto lastMove = t0;
    RxTelemetry rx; uint64_t seq = 0;
    for (;;) {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        double rxs = 0, sig = 0;
        const std::string lp = e.loadProfile();
        if (const char* p = strstr(lp.c_str(), "receiver ")) sscanf(p, "receiver %lf s for %lf s", &rxs, &sig);
        if (e.latestRx(rx, seq)) seq = rx.seq;   // the telemetry path reads the receiver's state too
        if (sig > last + 1e-6) { last = sig; lastMove = Clock::now(); }
        if (!e.running()) break;                                                       // the end of the file stopped it
        if (Clock::now() - lastMove > std::chrono::seconds(8)) break;                  // nothing more to read
        if (Clock::now() - t0 > std::chrono::seconds(60)) break;
    }
    wd.disarm();
    TuneSettings t2 = t; t2.centerHz += 10e3;
    wd.arm("retune", 30); e.retune(t2); std::this_thread::sleep_for(std::chrono::milliseconds(50));
    wd.arm("stop", 30); e.stop(); wd.disarm();
    printf("OK %.3f\n", last);
    fflush(stdout);
    _exit(0);
}

// the parent: every selected mode with every kind, one child each
int hostileSweep(const std::string& self, const std::vector<const Entry*>& sel) {
    const std::string dir = (std::filesystem::temp_directory_path() / ("qa_hostile_" + std::to_string(getpid()))).string();
    std::filesystem::create_directories(dir);
    int fails = 0, runs = 0, known = 0;
    for (const Entry* en : sel) {
        const double rate = en->rate > 0 ? en->rate : 9.142857e6;
        for (int k = 0; k < kNHostile; k++) {
            const std::string path = dir + "/" + kHostile[k].name + (kHostile[k].f32 ? ".cf32" : ".ci16");
            if (!writeHostile(k, rate, 1.5, path)) { printf("HOSTILE %s %s: could not write the file\n", en->id.c_str(), kHostile[k].name); fails++; continue; }
            char rb[32]; snprintf(rb, sizeof rb, "%.6f", rate);
            const ChildResult r = spawn({self, "--hostile-run", en->id, rb, std::to_string(k), path}, 240, 200);
            runs++;
            std::string why;
            if (r.timedOut) why = "no end after 200 s";
            else if (r.status >= 128) why = "crashed (signal " + std::to_string(r.status - 128) + ")";
            else if (r.status == 42) why = "hung: " + r.out.substr(r.out.find("HANG") == std::string::npos ? 0 : r.out.find("HANG"));
            else if (r.status != 0) why = "exit " + std::to_string(r.status);
            while (!why.empty() && (why.back() == '\n' || why.back() == '\r')) why.pop_back();
            if (why.empty()) continue;
            const std::string cond = std::string("hostile-") + kHostile[k].name;
            if (const char* kw = knownWhy(en->id, cond.c_str()) ? knownWhy(en->id, cond.c_str()) : knownWhy(en->id, "hostile")) { printf("HOSTILE %-14s %-8s known: %s (%s)\n", en->id.c_str(), kHostile[k].name, why.c_str(), kw); known++; continue; }
            printf("HOSTILE %-14s %-8s FAIL: %s\n", en->id.c_str(), kHostile[k].name, why.c_str());
            fails++;
        }
        fflush(stdout);
    }
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
    printf("%zu modes, %d hostile runs, %d failures, %d known\n", sel.size(), runs, fails, known);
    return fails ? 1 : 0;
}
