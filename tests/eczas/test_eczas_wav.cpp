// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Decode e-Czas time packets from receiver audio: a generated recording, and WAV recordings when present (scratchpad/eczas_recordings/).
#include "dect2/eczas/eczas_gen.h"
#include "dect2/eczas/eczas_live.h"
#include "dect2/eczas/eczas_rx.h"
#include "dect2/eczas/eczas_tel.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

static int fails = 0;
#define CHECK(c, ...)                                                                                                  \
    do {                                                                                                               \
        if (!(c)) {                                                                                                    \
            printf("FAIL line %d: ", __LINE__);                                                                        \
            printf(__VA_ARGS__);                                                                                       \
            printf("\n");                                                                                              \
            fails++;                                                                                                   \
        }                                                                                                              \
    } while (0)

static bool loadWavMono16(const std::string& path, std::vector<int16_t>& pcm, double& rate) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    char h[12];
    if (!f.read(h, 12) || std::memcmp(h, "RIFF", 4)) return false;
    int ch = 1, bits = 16;
    rate = 0;
    for (;;) {
        char id[4];
        uint32_t n = 0;
        if (!f.read(id, 4) || !f.read(reinterpret_cast<char*>(&n), 4)) return false;
        if (!std::memcmp(id, "fmt ", 4)) {
            uint16_t v[8]{};
            f.read(reinterpret_cast<char*>(v), 16);
            ch = v[1];
            bits = v[7];
            uint32_t sr = 0;
            std::memcpy(&sr, reinterpret_cast<char*>(v) + 4, 4);
            rate = sr;
            f.seekg((long)n - 16, std::ios::cur);
        } else if (!std::memcmp(id, "data", 4)) {
            if (bits != 16 || ch != 1) return false;
            pcm.resize(n / 2);
            f.read(reinterpret_cast<char*>(pcm.data()), (long)n);
            return f.good();
        } else
            f.seekg((long)n + (n & 1), std::ios::cur);
    }
}

// The streaming receiver the app uses on the same recording (audio input, carrier at 1 kHz): the time packets must agree with the signal time of the
// recording (the stamps of two packets differ by the time between them), carry the Polish offset of the season, and be at least as many as stated.
static void checkLive(const std::vector<int16_t>& pcm, double rate, const char* name, size_t minPackets, int tz) {
    using namespace dect2;
    EczasLiveReceiver rx;
    rx.setAudioInput(true, 1000);
    rx.configure(rate);
    std::vector<cf32> blk(4096);
    for (size_t pos = 0; pos < pcm.size(); pos += blk.size()) {
        const size_t n = std::min(blk.size(), pcm.size() - pos);
        for (size_t i = 0; i < n; i++) blk[i] = cf32(pcm[pos + i] / 32768.f, 0.f);
        rx.feed(blk.data(), n);
    }
    EczasTelemetry t;
    rx.telemetry(t, 0);
    std::vector<std::pair<double, double>> st;   // signal time, stamp
    for (const auto& l : t.log) {
        if (l.kind != 0) continue;
        int y, mo, d, h, mi, s;
        if (sscanf(l.text.c_str(), "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &s) != 6) continue;
        double days = 0;
        {   // days from civil
            int yy = y - (mo <= 2);
            const long era = (yy >= 0 ? yy : yy - 399) / 400, yoe = yy - era * 400, doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1, doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
            days = (double)(era * 146097 + doe - 719468);
        }
        st.push_back({l.streamSec, days * 86400 + h * 3600 + mi * 60 + s});
    }
    printf("%s (streaming): %llu syncs, %llu frames, %llu time packets, %llu bad CRC, %llu other slots, SNR %.1f dB, %zu in the log\n", name, (unsigned long long)t.syncs,
           (unsigned long long)t.frames, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad, (unsigned long long)t.otherType, t.snrDb, st.size());
    CHECK(t.blocksOk >= minPackets, "%s: %llu time packets, at least %zu expected", name, (unsigned long long)t.blocksOk, minPackets);
    CHECK(t.pkt.tzHours == tz, "%s: local offset +%d h, +%d h expected (summer time)", name, t.pkt.tzHours, tz);
    CHECK(t.snrDb > 10 && t.snrDb < 40, "%s: carrier SNR %.1f dB", name, t.snrDb);
    int bad = 0;
    for (size_t i = 1; i < st.size(); i++) {
        const double dStream = st[i].first - st[0].first, dStamp = st[i].second - st[0].second;
        if (std::fabs(dStream - dStamp) > 0.5 + 1e-4 * std::fabs(dStamp)) bad++;
        if (std::fmod(st[i].second, 3.0) != 0) bad++;
    }
    CHECK(bad == 0, "%s: %d stamps disagree with the signal time of the recording", name, bad);
}

// The whole-recording decoder: stamps are whole slots, agree with the position in the recording and carry the offset
static void checkOffline(const std::vector<float>& audio, double rate, double tone, const char* name, size_t minPackets, int tz) {
    using namespace dect2::eczas;
    size_t ok = 0;
    int bad = 0;
    double first = 0;
    for (const auto& p : decodeRecording(audio.data(), audio.size(), rate, tone)) {
        if (p.time.status != DecodeStatus::CrcOk) continue;
        const double lead = (double)p.time.utcSec - p.bit0Sample / kSymbolRateHz;
        if (!ok++) first = lead;
        if (std::fabs(lead - first) > 0.5 || p.time.utcSec % 3 != 0 || p.time.tzHours != tz) bad++;
    }
    printf("%s (offline): %zu time packets\n", name, ok);
    CHECK(ok >= minPackets, "%s: %zu time packets offline, at least %zu expected", name, ok, minPackets);
    CHECK(bad == 0, "%s: %d offline packets disagree with the recording", name, bad);
}

// a minute of the test signal as receiver audio: five time packets (slots 0, 4, 8, 12, 16)
static void checkGenerated(double rate, double cfo, double snr) {
    dect2::EczasGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = 1000;
    c.cfoHz = cfo;
    c.snrDb = snr;
    c.startUtc = 1786000000 - 1786000000 % 60 - 1;
    c.tzHours = 2;
    dect2::EczasGenerator g(c);
    std::vector<dect2::cf32> iq((size_t)(62 * rate));
    g.generate(iq.data(), iq.size());
    std::vector<float> audio(iq.size());
    for (size_t i = 0; i < iq.size(); i++) audio[i] = iq[i].real();
    char name[64];
    snprintf(name, sizeof name, "generated %.0f Hz, %+.0f Hz, %.0f dB", rate, cfo, snr);
    checkOffline(audio, rate, 1000, name, 5, 2);
}

int main() {
    checkGenerated(8000, 0, 40);
    checkGenerated(48000, 37, 28);
    checkGenerated(11025, -80, 28);
    for (const char* base : {"224k_1836", "224k_2102"}) {
        std::vector<int16_t> pcm;
        double rate = 0;
        const std::string p = std::string(DECT2_SOURCE_DIR) + "/scratchpad/eczas_recordings/" + base + ".wav";
        if (loadWavMono16(p, pcm, rate)) {
            const size_t minPackets = std::string(base) == "224k_1836" ? 3 : 25;
            checkLive(pcm, rate, base, minPackets, 2);
            std::vector<float> audio(pcm.size());
            for (size_t i = 0; i < pcm.size(); i++) audio[i] = pcm[i] / 32768.f;
            checkOffline(audio, rate, 1000, base, minPackets, 2);
        } else printf("%s: not found, skipped\n", p.c_str());
    }
    return fails ? 1 : 0;
}
