// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DMR inside the amateur FM repeater receiver: a repeater, a simplex handset and an encrypted call are detected and decoded (colour code, slot,
// talkgroup, source) beside an analogue FM station, which still plays. Simulated signals only.
#include "dect2/chanvoice/chv_gen.h"
#include "dect2/chanvoice/chv_rx.h"
#include "dect2/chanvoice/chv_tel.h"
#include "dect2/dmr/dmr_gen.h"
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
    const double rate = 1e6, centre = 145.6, dmrMhz = 145.625, fmMhz = 145.7;
    for (int kind = 0; kind < 3; kind++) {   // 0 repeater, 1 simplex, 2 encrypted
        const char* name = kind == 0 ? "repeater" : kind == 1 ? "simplex" : "encrypted";
        GenScene sc; sc.rate = rate; sc.centreMhz = centre; sc.durSec = 8.0; sc.noiseSigma = 0.003;
        GenTx fm; fm.mhz = fmMhz; fm.mod = Demod::Nfm; fm.amp = 0.15; fm.speech = false; fm.startSec = 0.3; fm.durSec = 6.0;
        sc.tx = {fm};
        auto x = makeChanVoiceScene(sc);
        DmrGenConfig g; g.rate = rate; g.cc = 5; g.direct = kind == 1; g.encrypted = kind == 2; g.traffic = 2;
        DmrSignal sig(g);
        std::vector<cf32> d(x.size());
        sig.generate(d.data(), d.size());
        const double w = 2 * 3.14159265358979 * (dmrMhz - centre) * 1e6 / rate;
        for (size_t i = 0; i < x.size(); i++) x[i] += 0.7f * d[i] * cf32((float)std::cos(w * (double)i), (float)std::sin(w * (double)i));

        ChanVoiceReceiver rx;
        rx.setService(Service::Ham); rx.setRegion(1); rx.setSilent(true);
        std::map<int, std::vector<float>> audio;
        rx.setChannelTap([&](int key, int, const float* p, size_t n) { auto& v = audio[key]; v.insert(v.end(), p, p + n); });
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
            // the FM discriminator noise of the DMR carrier is muted once it is recognised
            const auto& a = audio[dr->key];
            size_t loud = 0;
            for (size_t i = a.size() / 4; i < a.size(); i++) if (std::fabs(a[i]) > 0.01f) loud++;
            CHECK(loud < a.size() / 20, "%s: %zu of %zu samples of the DMR channel are not silent", name, loud, a.size());
        }
        CHECK(fr, "%s: analogue FM channel missing", name);
        if (fr) {
            CHECK(!fr->dmr.heard, "%s: analogue FM taken for DMR", name);
            double s = 0;
            for (float v : audio[fr->key]) s += (double)v * v;
            CHECK(!audio[fr->key].empty() && std::sqrt(s / audio[fr->key].size()) > 0.02, "%s: analogue FM silent", name);
        }
    }
    printf("%s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails ? 1 : 0;
}
