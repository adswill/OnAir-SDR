// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL_FAKE_PROFILE=N (a kaalm ProfileId: 0 = 2x24, 2 = 1x72 ...) plays one music broadcast of that profile instead (use RATE_HZ 250000, the rate of the
// app's single receiver): the load test of the window, KAAL_PERF=1 onair-kaal prints its frame times.
// Developer tool: a fake rtl_tcp server that plays several synthetic KAAL v4 transmissions (different beacon texts, spread across the span) so the
// multi-station receive view can be tried and photographed without a radio:
//   kaal_fake_rtl PORT [N=3] [RATE_HZ=1024000]      then   ONAIR_KAAL_RX_CONNECT=127.0.0.1:PORT onair-kaal --hidden --mute --tab 2 --shot f.png
#include "../../core/src/net/tcp_client.h"
#include "dect2/kaal/kaal_txgen.h"
#include "dect2/kaalm/generator.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <thread>
#include <vector>
using namespace dect2;

// One music broadcast of a kaalm profile as 8-bit rtl_tcp samples at rate: metadata and a tone per slot (looped by the server).
static std::vector<unsigned char> kaalmIq(int profile, double rate) {
    using namespace dect2::kaalm;
    Generator g;
    g.setProfile((ProfileId)profile);
    for (int s = 0; s < g.profile().slots; s++) {
        SlotInput in;
        in.pcm.resize((size_t)(12 * 48000) * 2);
        for (size_t i = 0; i < in.pcm.size() / 2; i++) in.pcm[2 * i] = in.pcm[2 * i + 1] = (float)(0.3 * std::sin(2 * M_PI * (440.0 + 220 * s) * (double)i / 48000.0));
        in.channels = 2; in.name = "Perf " + std::to_string(s + 1); in.callsign = "PERF";
        g.setSlot(s, in);
    }
    StationMetadata md; md.stationName = "Perf station"; md.callsign = "PERF"; md.nowPlaying = "Test tone"; md.country = "LT"; md.language = "en";
    md.bio = "A synthetic station for measuring the window: a long enough description to need the scroll bar.";
    g.setMetadata(md);
    const std::vector<cf32> bb = g.renderBaseband();
    const size_t n = (size_t)((double)bb.size() * rate / 48000.0);
    std::vector<cf32> x(n);
    float peak = 0;
    for (size_t i = 0; i < n; i++) {
        const double p = (double)i * 48000.0 / rate;
        const size_t k = (size_t)p;
        const float u = (float)(p - (double)k);
        x[i] = bb[std::min(k, bb.size() - 1)] * (1 - u) + bb[std::min(k + 1, bb.size() - 1)] * u;
        peak = std::max(peak, std::max(std::fabs(x[i].real()), std::fabs(x[i].imag())));
    }
    std::mt19937 rng(7);
    std::normal_distribution<float> nd(0.f, 0.01f);
    std::vector<unsigned char> out(n * 2);
    const float gain = peak > 0 ? 0.3f / peak : 1.f;
    for (size_t i = 0; i < n; i++)
        for (int c = 0; c < 2; c++) {
            const float v = std::max(-1.f, std::min(1.f, 0.7f * (gain * (c ? x[i].imag() : x[i].real()) + nd(rng))));
            out[2 * i + (size_t)c] = (unsigned char)std::lround(127.5f + 127.5f * v);
        }
    return out;
}

int main(int argc, char** argv) {
    const int port = argc > 1 ? atoi(argv[1]) : 1240;
    const char* kp = getenv("KAAL_FAKE_PROFILE");
    const int n = kp ? 0 : argc > 2 ? std::max(1, std::min(6, atoi(argv[2]))) : 3;
    const double rate = argc > 3 ? atof(argv[3]) : 1024000;
    const char* calls[] = {"ly2abc", "ly3xyz", "dl1kaa", "g4kal", "oh2uhf", "sm5kaa"};
    const char* names[] = {"Vilnius Beacon: now playing a test tone", "Kaunas relay, weather and traffic every hour", "Berlin Funkturm KAAL", "London repeater", "Helsinki net", "Stockholm"};
    const double offs[] = {-300e3, 40e3, 330e3, -120e3, 190e3, -430e3};
    const double secs = 6;
    const size_t total = (size_t)(rate * secs);
    std::vector<float> acc(total * 2, 0.f);
    for (int k = 0; k < n; k++) {
        TxRequest r;
        r.modeId = "kaal"; r.callsign = calls[k]; r.grid = "KO24pq"; r.lat = 54.687; r.lon = 25.279; r.text = names[k];
        r.opt["kaal.frame"] = 4; r.opt["kaal.powerDbm"] = 30;
        r.pullAudio = [&](float* st, int m) { for (int i = 0; i < 2 * m; i++) st[i] = 0; return m; };
        std::string err;
        auto gen = makeKaalTxGenerator(r, rate, err);
        if (!gen) { fprintf(stderr, "generator: %s\n", err.c_str()); return 1; }
        std::vector<cf32> blk(16384);
        double ph = 0;
        float peak = 0;
        std::vector<cf32> all;
        all.reserve(total + blk.size());
        while (all.size() < total) {
            gen->generate(blk.data(), blk.size());
            for (auto& v : blk) {
                v *= cf32((float)std::cos(ph), (float)std::sin(ph));
                ph += 2 * 3.141592653589793 * offs[k] / rate;
                peak = std::max(peak, std::max(std::fabs(v.real()), std::fabs(v.imag())));
            }
            all.insert(all.end(), blk.begin(), blk.end());
        }
        const float g = peak > 0 ? (0.30f - 0.04f * (float)k) / peak : 1.f;   // a little different level each
        for (size_t i = 0; i < total; i++) { acc[2 * i] += g * all[i].real(); acc[2 * i + 1] += g * all[i].imag(); }
    }
    std::mt19937 rng(7);
    std::normal_distribution<float> nd(0.f, 0.01f);
    std::vector<unsigned char> iq(total * 2);
    for (size_t i = 0; i < iq.size(); i++) {
        const float v = std::max(-1.f, std::min(1.f, 0.7f * (acc[i] + nd(rng))));
        iq[i] = (unsigned char)std::lround(127.5f + 127.5f * v);
    }
    if (kp) iq = kaalmIq(atoi(kp), rate);
    netInit();
    sock_t ls = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
    sockaddr_in a{};
    a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = htons((uint16_t)port);
    if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 2) != 0) { fprintf(stderr, "bind failed\n"); return 1; }
    printf("fake rtl_tcp on 127.0.0.1:%d, %d stations, %.0f Hz\n", port, n, rate);
    fflush(stdout);
    const unsigned char hdr[12] = {'R', 'T', 'L', '0', 0, 0, 0, 5, 0, 0, 0, 29};
    const size_t chunk = (size_t)(rate * 0.02) * 2;
    for (;;) {
        sock_t c = accept(ls, nullptr, nullptr);
        if (c == kBadSock) continue;
        sockSendAll(c, hdr, sizeof hdr);
        size_t pos = 0;
        for (;;) {
            fd_set r2; FD_ZERO(&r2); FD_SET(c, &r2);
            timeval t0{0, 0};
            if (select((int)c + 1, &r2, nullptr, nullptr, &t0) > 0) {
                unsigned char b[256];
                if (sockRecv(c, b, sizeof b) <= 0) break;   // the commands are ignored
            }
            if (pos + chunk > iq.size()) pos = 0;
            if (!sockSendAll(c, iq.data() + pos, chunk)) break;
            pos += chunk;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        sockShutdown(c);
        sockClose(c);
    }
}
