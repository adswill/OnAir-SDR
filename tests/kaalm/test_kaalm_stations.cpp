// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Many-station KAAL-M through an impaired channel (1.2 kHz carrier offset, 30 ppm clock error, 8-bit quantiser, AWGN): the auto receiver is
// told nothing and must find N and the rate for 3 x 16 kbit/s and 4 x 8 kbit/s, with the base level decoding, at the rate's measured
// threshold + 3 dB (manyStationThresholds, the numbers the Transmit page shows). KAALM_MEASURE=1 instead prints the input SNR at which each
// rate decodes its base level and every level, at N = 1 and 2, for refreshing that table.
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/receiver.h"
#include "hf_channel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static std::vector<float> speechLike(double seconds, uint64_t seed) {
    const size_t n = (size_t)(seconds * 48000);
    std::vector<float> x(n);
    kaalmtest::Rng rng(seed);
    double lp = 0;
    for (size_t i = 0; i < n; i++) {
        const double t = i / 48000.0;
        lp = 0.85 * lp + 0.15 * rng.gauss();
        x[i] = (float)((0.5 + 0.5 * std::sin(2 * M_PI * 4 * t)) * (0.22 * std::sin(2 * M_PI * (120 + 15 * seed) * t) + 0.12 * std::sin(2 * M_PI * 280 * t) + 0.1 * std::sin(2 * M_PI * 700 * t)) + 0.1 * lp);
    }
    return x;
}

static std::vector<float> impair(const std::vector<float>& tx, const BroadcastProfile& p, double snr, uint64_t seed) {
    const OfdmConfig oc = ofdmConfigFor(p);
    const OfdmLayout lay(oc);
    std::vector<float> in(4000, 0.f);
    in.insert(in.end(), tx.begin(), tx.end());
    in.insert(in.end(), (size_t)lay.frameSamples(), 0.f);
    kaalmtest::Watterson w;
    w.fading = false; w.cfoHz = 1200;
    kaalmtest::Rng rng(seed);
    const std::vector<float> y = kaalmtest::applyChannel(in, w, snr, lay.bandwidthHz(), rng, (double)oc.outRms * oc.outRms);
    const double r = 1.0 + 30e-6;   // 30 ppm clock error
    std::vector<float> d((size_t)((double)y.size() / r) - 2);
    float pk = 1e-9f;
    for (size_t i = 0; i < d.size(); i++) {
        const double q = (double)i * r;
        const size_t k = (size_t)q;
        const float u = (float)(q - (double)k);
        d[i] = y[k] * (1 - u) + y[k + 1] * u;
        pk = std::max(pk, std::fabs(d[i]));
    }
    for (float& v : d) v = std::round(v / pk * 127.f) / 127.f * pk;   // 8-bit tuner
    return d;
}

static std::vector<float> render(int N, StationRate r, int sf, Generator& g) {
    g.setProfile(multiSlotId(N, r));
    for (int s = 0; s < N; s++) {
        SlotInput a;
        a.pcm = speechLike(2.4 * sf, 3 + s);
        a.name = "Stn" + std::to_string(s + 1);
        a.callsign = "CS" + std::to_string(s + 1);
        g.setSlot(s, a);
    }
    return g.render();
}

int main() {
    const bool measure = std::getenv("KAALM_MEASURE") != nullptr;
    const int SF = measure ? 10 : 8;
    if (measure) {
        printf("rate N width | input SNR of the base level and of every level (1 dB grid, 95%%)\n");
        const int onlyKbps = std::getenv("KAALM_RATE") ? atoi(std::getenv("KAALM_RATE")) : 0;   // KAALM_RATE=16 KAALM_MAXN=4 KAALM_SNR0=6: one rate, more stations
        const int maxN = std::getenv("KAALM_MAXN") ? atoi(std::getenv("KAALM_MAXN")) : 2;
        const int snr0 = std::getenv("KAALM_SNR0") ? atoi(std::getenv("KAALM_SNR0")) : 0;
        for (int r = 0; r < kNumStationRates - 1; r++)
            for (int N = 1; N <= maxN; N++) {
                if (onlyKbps && stationRateKbps((StationRate)r) != onlyKbps) continue;
                Generator g;
                BroadcastProfile p;
                if (!multiSlotProfile(N, (StationRate)r, p)) continue;
                const std::vector<float> tx = render(N, (StationRate)r, SF, g);
                int base = -1, full = -1;
                for (int snr = snr0; snr <= 40 && full < 0; snr++) {
                    KaalmAutoReceiver rx;
                    rx.selectSlot(0);
                    const std::vector<float> y = impair(tx, p, snr, 7 + snr);
                    for (size_t i = 0; i < y.size(); i += 4800) rx.feed(y.data() + i, std::min<size_t>(4800, y.size() - i));
                    if (!rx.found()) continue;
                    const KaalmSlotStatus& s = rx.receiver()->status().slots[0];
                    const uint64_t need = (uint64_t)std::ceil(0.95 * (SF - 1));
                    if (base < 0 && s.levelOkCount[0] >= need) base = snr;
                    if (s.levelOkCount[0] >= need && s.levelOkCount[1] >= need && s.levelOkCount[2] >= need) full = snr;
                }
                printf("%2d %d %5.2fk base %d full %d\n", stationRateKbps((StationRate)r), N, p.channelHz() / 1000, base, full);
                fflush(stdout);
            }
        return 0;
    }
    struct Case { int N; StationRate r; };
    for (const Case& cs : {Case{3, StationRate::K16}, Case{4, StationRate::K8}}) {
        BroadcastProfile p;
        std::string err;
        CHECK(multiSlotProfile(cs.N, cs.r, p, &err), "%d x %d: %s", cs.N, stationRateKbps(cs.r), err.c_str());
        Generator g;
        const std::vector<float> tx = render(cs.N, cs.r, SF, g);
        const double snr = manyStationThresholds(cs.r).baseDb + 3.0;
        KaalmAutoReceiver rx;
        rx.selectSlot(cs.N - 1);
        const std::vector<float> y = impair(tx, p, snr, 21 + cs.N);
        for (size_t i = 0; i < y.size(); i += 4800) rx.feed(y.data() + i, std::min<size_t>(4800, y.size() - i));
        CHECK(rx.found() && rx.stations() == cs.N && rx.stationRate() == cs.r, "%d x %d kbit/s at %.0f dB: found %d, N %d", cs.N, stationRateKbps(cs.r), snr, (int)rx.found(), rx.stations());
        uint64_t l0 = 0;
        if (rx.found()) l0 = rx.receiver()->status().slots[cs.N - 1].levelOkCount[0];
        CHECK(l0 >= (uint64_t)SF - 3, "%d x %d kbit/s at %.0f dB: base level ok in %llu of %d superframes", cs.N, stationRateKbps(cs.r), snr, (unsigned long long)l0, SF);
        printf("%d x %d kbit/s, %.2f kHz, %.0f dB input: found %d, base level %llu/%d\n", cs.N, stationRateKbps(cs.r), p.channelHz() / 1000, snr, (int)rx.found(), (unsigned long long)l0, SF);
    }
    printf(g_fail ? "FAILED (%d)\n" : "OK\n", g_fail);
    return g_fail ? 1 : 0;
}
