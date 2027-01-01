// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// T2-MI ingest: baseband frames of a T2 test generator packed as T2-MI in TS packets, mixed with other PIDs, and two PLPs. The inner transport streams must come back whole.
// Then in the engine: the PLP chosen inside a DVB-T feed holds over a receiver reset and goes with the channel, so the next one shows its services.
// Simulated only.
#include "dect2/t2/t2mi_in.h"
#include "dect2/t2/t2gen.h"
#include "dect2/dvbt/dvbt_gen.h"
#include "dect2/engine/engine.h"
#include "dect2/engine/engine_testkit.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)
static std::vector<uint8_t> pack(const std::vector<uint8_t>& bits) { std::vector<uint8_t> o(bits.size() / 8, 0); for (size_t i = 0; i < bits.size() / 8; i++) for (int k = 0; k < 8; k++) o[i] |= (uint8_t)(bits[i * 8 + (size_t)k] << (7 - k)); return o; }

// a DVB-T recording of an 8 MHz channel that carries the packets of src
static std::string dvbtRecording(const char* name, std::function<void(uint8_t*)> src, double rate) {
    dvbt::Params p; p.mode = dvbt::k8K; p.guard = dvbt::kGi8; p.mod = dvbt::k64Qam; p.crHp = p.crLp = dvbt::kR23;
    dvbt::Generator g(p, std::move(src));
    std::vector<cf32> v, s;
    while ((double)v.size() < 2.5 * rate) { g.nextSymbol(s); v.insert(v.end(), s.begin(), s.end()); }
    double pw = 0;
    for (const auto& c : v) pw += std::norm(c);
    const float k = (float)(127 * 0.2 / std::sqrt(pw / (double)v.size()));
    std::vector<int8_t> q(2 * v.size());
    for (size_t i = 0; i < v.size(); i++) {
        q[2 * i] = (int8_t)std::clamp(std::round(v[i].real() * k), -127.f, 127.f);
        q[2 * i + 1] = (int8_t)std::clamp(std::round(v[i].imag() * k), -127.f, 127.f);
    }
    const std::string path = (std::filesystem::temp_directory_path() / name).string();
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return "";
    fwrite(q.data(), 1, q.size(), f);
    fclose(f);
    return path;
}

static void channelChange() {
    const double rate = 64e6 / 7;
    // the feed: one packet in four is the channel's own stream, the rest is T2-MI with a service of its own inside PLP 0
    std::vector<uint8_t> mi;
    {
        TxParams p; p.dataSymbols = 20; p.payload = true; p.plpTi = 0; p.plpMod = 1; p.plpCod = 2;
        p.tsSource = dvbt::testTsSourceNamed(3, 77, "Inner");
        T2Generator g(p);
        uint8_t cc = 0, cnt = 0;
        std::vector<cf32> tmp;
        for (int fr = 0; fr < 16; fr++) {
            g.nextFrame(tmp);
            for (auto& bb : g.lastBbFrames()) t2mi::toTs(t2mi::bbPacket(cnt++, 0, (uint8_t)fr, 0, true, pack(bb)), 0x1000, cc, mi);
        }
    }
    auto own = dvbt::testTsSourceNamed(1, 11, "Outer");
    size_t n = 0, at = 0;
    const std::string feed = dvbtRecording("onair_t2mi_feed.cs8", [&](uint8_t* p) {
        if (n++ % 4 == 0) { own(p); return; }
        memcpy(p, mi.data() + at, 188);
        at = at + 376 <= mi.size() ? at + 188 : 0;
    }, rate);
    const std::string plain = dvbtRecording("onair_t2mi_plain.cs8", dvbt::testTsSourceNamed(2, 12, "Plain"), rate);
    CHECK(!feed.empty() && !plain.empty(), "cannot write the recordings");

    Engine e;
    e.setStandard(2);
    const auto play = [&](const std::string& path, double hz) {
        DeviceInfo dev; dev.kind = DeviceInfo::File;
        FileOptions fo; fo.path = path; fo.format = FileFormat::CS8; fo.sampleRate = rate; fo.loop = true;
        TuneSettings t; t.centerHz = hz; t.sampleRate = rate; t.bandwidthMhz = 8;
        const bool ok = e.start(dev, t, fo);
        CHECK(ok, "the engine did not start");
        return ok;
    };
    const auto service = [&](int id) {
        return enginetest::waitFor(60, [&] { for (const auto& s : e.tsSnapshot().services) if (s.id == id) return true; return false; });
    };
    const auto choose = [&] {
        CHECK(enginetest::waitFor(60, [&] { return e.t2miFound() && !e.t2miPlps().empty(); }), "the T2-MI stream was not found in the DVB-T channel");
        e.setT2miPlp(0);
        CHECK(service(77), "the service inside PLP 0 is missing");
    };
    if (play(feed, 500e6)) {
        CHECK(service(11), "the channel's own service is missing");
        choose();
        // what a recording or an output gets over the reset: only the inner stream, never a packet of the outer one (PID 0x1000 carries the T2-MI)
        std::atomic<int> outer{0};
        e.setPacketTap([&](const uint8_t* pk, size_t n, const TsSnapshot*, double) {
            for (size_t i = 0; i < n; i++) if ((((pk[i * 188 + 1] & 0x1F) << 8) | pk[i * 188 + 2]) == 0x1000) outer++;
        });
        e.setDecodeShiftHz(1);   // resets the receiver on the same channel
        const double t0 = enginetest::signalSecs(e);
        enginetest::waitFor(30, [&] { return enginetest::signalSecs(e) > t0 + 0.5; });
        CHECK(e.t2miPlp() == 0 && service(77), "a reset on the same channel lost the chosen PLP (%d)", e.t2miPlp());
        e.setPacketTap({});
        CHECK(outer == 0, "%d packets of the outer stream went on after a reset with a PLP chosen", outer.load());
        e.stop();
        if (play(plain, 506e6)) {
            CHECK(service(12), "an ordinary channel after a T2-MI feed shows no services");
            CHECK(e.t2miPlp() == -1 && !e.t2miFound(), "the T2-MI choice is still there on another channel (PLP %d)", e.t2miPlp());
            e.stop();
        }
        if (play(feed, 500e6)) {   // and when the radio moves without a stop
            choose();
            TuneSettings t; t.centerHz = 500.001e6; t.sampleRate = rate; t.bandwidthMhz = 8;
            CHECK(e.retune(t), "retune");
            CHECK(e.t2miPlp() == -1, "the chosen PLP is still there after a retune (%d)", e.t2miPlp());
            e.stop();
        }
    }
    std::error_code ec;
    std::filesystem::remove(feed, ec);
    std::filesystem::remove(plain, ec);
}

int main() {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    for (int interleave : {0, 1}) {
        struct Src { TxParams p; std::unique_ptr<T2Generator> g; int plp; int pid; } s[2];
        uint64_t count = 0;
        auto ts = [&](uint8_t* p) { memset(p, 0, 188); p[0] = 0x47; p[1] = 0x01; p[2] = 0x23; p[3] = 0x10 | (count++ & 15); for (int k = 4; k < 188; k++) p[k] = (uint8_t)(count * 7 + k); };
        s[0].p.dataSymbols = 20; s[0].p.payload = true; s[0].p.plpTi = 0; s[0].p.tsSource = ts; s[0].plp = 0; s[0].p.plpMod = 1; s[0].p.plpCod = 2;
        s[1].p = s[0].p; s[1].plp = 5; s[1].p.plpId = 5; s[1].p.seed = 7;
        s[0].g.reset(new T2Generator(s[0].p)); s[1].g.reset(new T2Generator(s[1].p));
        std::vector<uint8_t> outer; uint8_t cc = 0, sf = 0, cnt = 0;
        std::vector<cf32> tmp;
        for (int fr = 0; fr < 6; fr++) {
            for (int i = 0; i < 2; i++) {
                if (interleave == 0 && i == 1 && fr % 2 == 0) continue;
                s[i].g->nextFrame(tmp);
                for (auto& bb : s[i].g->lastBbFrames()) { auto pk = t2mi::bbPacket(cnt++, sf, (uint8_t)fr, (uint8_t)s[i].plp, true, pack(bb)); t2mi::toTs(pk, 0x1000, cc, outer); }
            }
            uint8_t o[188]; memset(o, 0xA5, 188); o[0] = 0x47; o[1] = 0x42; o[2] = 0x22; o[3] = 0x10; outer.insert(outer.end(), o, o + 188);   // a PES-like other PID
        }
        std::map<int, uint64_t> got;
        T2miIngest in; in.setSink([&](int plp, const uint8_t* p) { CHECK(p[0] == 0x47, "sync"); got[plp]++; });
        for (size_t i = 0; i + 188 <= outer.size(); i += 188) in.feed(outer.data() + i);
        printf("interleave %d: pid 0x%X, plps %zu, packets plp0 %llu plp5 %llu, lost %llu/%llu\n", interleave, in.pid(), in.plps().size(), (unsigned long long)in.packets(0), (unsigned long long)in.packets(5), (unsigned long long)in.framesLost(0), (unsigned long long)in.framesLost(5));
        CHECK(in.found() && in.pid() == 0x1000, "pid");
        CHECK(got[0] > 40 && got[5] > 40, "packets %llu %llu", (unsigned long long)got[0], (unsigned long long)got[5]);
    }
    channelChange();
    printf(fails ? "t2mi in FAILED\n" : "t2mi in passed\n");
    return fails ? 1 : 0;
}
