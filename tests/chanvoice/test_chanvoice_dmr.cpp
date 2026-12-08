// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DMR inside the amateur FM repeater receiver: a repeater, a simplex handset and an encrypted call are detected and decoded (colour code, slot,
// talkgroup, source) beside an analogue FM station, which still plays. Clear DMR voice is heard, logged and recorded; an encrypted or a muted
// call is neither. The vocoder is the stand-in of tests/p25/fake_mbelib.c. Simulated signals only.
#include "dect2/chanvoice/chv_gen.h"
#include "dect2/chanvoice/chv_rx.h"
#include "dect2/chanvoice/chv_tel.h"
#include "dect2/dmr/dmr_gen.h"
#include "dect2/voice/voice_monitor.h"
#include <cstdlib>
#include <filesystem>
#include <string>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <thread>
using namespace dect2;
using namespace dect2::chv;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

int main() {
    {   // test hook of the loader: the library is taken from DECT2_NATIVE_LIBDIR, by the file name in DECT2_MBELIB_PATH
        const std::string full = FAKE_MBELIB_PATH, dir = full.substr(0, full.find_last_of("/\\"));
#ifdef _WIN32
        _putenv_s("DECT2_NATIVE_LIBDIR", dir.c_str());
        _putenv_s("DECT2_MBELIB_PATH", full.c_str());
#else
        setenv("DECT2_NATIVE_LIBDIR", dir.c_str(), 1);
        setenv("DECT2_MBELIB_PATH", full.c_str(), 1);
#endif
    }
    const double rate = 1e6, centre = 145.6, dmrMhz = 145.625, fmMhz = 145.7;
    for (int kind = 0; kind < 4; kind++) {   // 0 repeater, 1 simplex, 2 encrypted, 3 repeater with every call muted by the user
        const char* name = kind == 0 ? "repeater" : kind == 1 ? "simplex" : kind == 2 ? "encrypted" : "muted";
        const bool heard = kind < 2;
        GenScene sc; sc.rate = rate; sc.centreMhz = centre; sc.durSec = 8.0; sc.noiseSigma = 0.003;
        GenTx fm; fm.mhz = fmMhz; fm.mod = Demod::Nfm; fm.amp = 0.15; fm.speech = false; fm.startSec = 0.3; fm.durSec = 6.0;
        sc.tx = {fm};
        auto x = makeChanVoiceScene(sc);
        DmrGenConfig g; g.rate = rate; g.cc = 5; g.direct = kind == 1; g.encrypted = kind == 2; g.traffic = 2;
        DmrSignal sig(g);
        std::vector<cf32> d(x.size());
        sig.generate(d.data(), d.size());
        const double w = 2 * 3.14159265358979 * (dmrMhz - centre) * 1e6 / rate;
        for (size_t i = 0; i < x.size() && i < (size_t)(6.0 * rate); i++) x[i] += 0.7f * d[i] * cf32((float)std::cos(w * (double)i), (float)std::sin(w * (double)i));

        if (kind == 3) {
            auto st = voice::monitor("dmr").settings();
            st.allowOnly = true; st.allow = "16000000";   // no such talkgroup or radio here
            voice::monitor("dmr").setSettings(st);
        }
        const auto recDir = std::filesystem::temp_directory_path() / ("onair_chv_dmr_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        ChanVoiceReceiver rx;
        rx.setService(Service::Ham); rx.setRegion(1); rx.setSilent(true);
        std::map<int, std::vector<float>> audio;
        rx.setChannelTap([&](int key, int, const float* p, size_t n) { auto& v = audio[key]; v.insert(v.end(), p, p + n); });
        rx.setRecording(true, recDir.string(), 0.2);
        rx.configure(rate);
        rx.setCenterHz(centre * 1e6);
        for (size_t i = 0; i < x.size(); i += 8192) rx.feed(x.data() + i, std::min<size_t>(8192, x.size() - i));
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        ChvTelemetry t;
        rx.telemetry(t, 0);

        const ChvChannelRow *dr = nullptr, *fr = nullptr;
        for (const auto& r : t.rows) {
            if (std::fabs(r.mhz - dmrMhz) < 0.003 && r.dmr.heard) dr = &r;
            if (std::fabs(r.mhz - fmMhz) < 0.003) fr = &r;
        }
        CHECK(dr, "%s: DMR not detected", name);
        if (dr) {
            CHECK(dr->dmr.cc == 5, "%s: colour code %d", name, dr->dmr.cc);
            int matched = 0;
            for (const auto& s : dr->dmr.slot) {
                if (!s.heard) continue;
                for (const auto& tr : sig.truth())
                    if (tr.kind == s.kind && tr.src == s.src && tr.dst == s.dst && (s.slot == 0 || s.slot == tr.slot)) { matched++; break; }
                CHECK(s.encrypted == (kind == 2), "%s: encrypted flag %d", name, (int)s.encrypted);
            }
            CHECK(matched > 0, "%s: no call with the right talkgroup and source", name);
            // the discriminator noise is gone once DMR is recognised; only decoded voice is left
            const auto& a = audio[dr->key];
            size_t loud = 0;
            for (size_t i = a.size() / 4; i < a.size(); i++) if (std::fabs(a[i]) > 0.01f) loud++;
            if (heard) CHECK(loud > 4800, "%s: no DMR voice (%zu samples)", name, loud);
            else CHECK(loud == 0, "%s: %zu samples of a call that must stay silent", name, loud);
            bool logged = false, recorded = false;
            for (const auto& c : t.calls) {
                if (c.key != dr->key) continue;
                logged = logged || !c.dmr.empty();
                recorded = recorded || !c.file.empty();
            }
            CHECK(logged, "%s: no DMR call in the log", name);
            CHECK(recorded == heard, "%s: recorded %d", name, (int)recorded);
        }
        CHECK(fr, "%s: analogue FM channel missing", name);
        if (fr) {
            CHECK(!fr->dmr.heard, "%s: analogue FM taken for DMR", name);
            double s = 0;
            for (float v : audio[fr->key]) s += (double)v * v;
            CHECK(!audio[fr->key].empty() && std::sqrt(s / audio[fr->key].size()) > 0.02, "%s: analogue FM silent", name);
        }
        std::error_code ec;
        std::filesystem::remove_all(recDir, ec);
    }
    printf("%s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails ? 1 : 0;
}
