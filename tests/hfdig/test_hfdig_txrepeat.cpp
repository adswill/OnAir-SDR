// One-pass and repeated message transmissions, and the FT8 slot alignment with repeat off
#include "dect2/hfdig/hfdig_kbd.h"
#include "dect2/tx/tx.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;

static int fails = 0;
static void check(bool ok, const char* what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }

constexpr double kRate = 48000;

// the generator puts the dial the tune offset below the IQ centre: mixed back, then the real part of the upper sideband, down to 8 kHz; stops when the generator has finished or after maxSec
static std::vector<float> run(TxGenerator& g, double maxSec) {
    std::vector<float> a;
    std::vector<cf32> b(4800);
    const double w = 2 * 3.14159265358979323846 * txModeTuneOffsetHz(*txModeById("olivia")) / kRate;   // the same for the whole HF digital family
    uint64_t n = 0;
    while (!g.finished() && a.size() < (size_t)(maxSec * 8000)) {
        g.generate(b.data(), b.size());
        for (cf32& v : b) v *= std::polar(1.f, (float)std::fmod(w * (double)n++, 2 * 3.14159265358979323846));
        for (size_t i = 0; i + 6 <= b.size(); i += 6) { float s = 0; for (int k = 0; k < 6; k++) s += b[i + (size_t)k].real(); a.push_back(s / 6); }
    }
    return a;
}

static int heard(const std::vector<float>& a, const std::string& msg) {
    auto dec = makeKbdDecoder();
    KbdConfig c;
    c.tones = 8; c.bandwidth = 500; c.autoCentre = false;
    dec->setConfig(c);
    for (size_t i = 0; i < a.size(); i += 800) dec->feedAudio(a.data() + i, std::min<size_t>(800, a.size() - i));
    const std::vector<float> quiet(8000 * 8, 0.f);
    dec->feedAudio(quiet.data(), quiet.size());
    HfdigKbdTelemetry t;
    dec->telemetry(t);
    printf("     decoded: [%s]\n", t.text.c_str());
    int n = 0;
    for (size_t p = t.text.find(msg); p != std::string::npos; p = t.text.find(msg, p + 1)) n++;
    return n;
}

static double longestSilence(const std::vector<float>& a, size_t skip) {
    size_t best = 0, cur = 0;
    for (size_t i = skip; i < a.size(); i++) { cur = std::fabs(a[i]) < 1e-5f ? cur + 1 : 0; best = std::max(best, cur); }
    return (double)best / 8000;
}

int main() {
    const std::string msg = "CQ DE LY0AIR TEST";
    TxRequest r;
    r.modeId = "olivia";
    r.text = msg;
    r.basebandSink = true;   // 48 kHz IQ, as for a file or sound card: a radio's minimum rate does not apply
    r.opt["kbd.tones"] = 8;
    r.opt["kbd.bw"] = 500;
    r.toneHz = 1500;   // where the decoder below looks (a request's default tone is 1000 Hz)
    const TxModeSpec* m = txModeById(r.modeId);
    if (!m) { printf("FAIL no olivia mode\n"); return 1; }
    check(txModeRepeats(*m), "olivia is a repeating message mode");
    std::string err;

    r.loop = false;
    auto one = makeTxGenerator(*m, r, kRate, err);
    check(one != nullptr, "one-pass generator");
    if (!one) printf("     %s\n", err.c_str());
    if (!one) return 1;
    const auto a1 = run(*one, 600);
    const double len1 = (double)a1.size() / 8000;
    printf("     one pass: %.1f s\n", len1);
    check(one->finished(), "one pass ends by itself");
    check(heard(a1, msg) == 1, "one pass: the message is decoded exactly once");

    r.loop = true; r.repeatCount = 3; r.repeatPauseSec = 4;
    auto three = makeTxGenerator(*m, r, kRate, err);
    check(three != nullptr, "repeat generator");
    if (!three) return 1;
    const auto a3 = run(*three, 600);
    const double len3 = (double)a3.size() / 8000;
    printf("     three passes: %.1f s\n", len3);
    check(three->finished(), "three passes end by themselves");
    check(std::fabs(len3 - (3 * len1 + 8)) < 1.0, "length is three messages and two pauses");
    check(longestSilence(a3, 0) >= 4.0, "the pause is silent");
    check(heard(a3, msg) == 3, "the message is decoded three times");

    // FT8 with repeat off starts where the clock is in the 15 s slot (the signal begins 0.5 s into a slot)
    TxRequest f;
    f.modeId = "ft8"; f.callsign = "LY0AIR"; f.grid = "KO24"; f.loop = false; f.basebandSink = true;
    const TxModeSpec* fm = txModeById(f.modeId);
    if (!fm) { printf("FAIL no ft8 mode\n"); return 1; }
    auto clock = [] { return std::fmod(std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(), 15.0); };
    while (clock() < 3 || clock() > 10) std::this_thread::sleep_for(std::chrono::milliseconds(100));   // away from the slot start, where unaligned audio looks the same
    const double at = clock();
    auto ft8 = makeTxGenerator(*fm, f, kRate, err);
    check(ft8 != nullptr, "ft8 generator");
    if (!ft8) return 1;
    const auto af = run(*ft8, 25);
    size_t quietRun = 0, onset = 0;
    for (size_t i = 0; i < af.size() && !onset; i++) {   // the first signal after at least a second of silence is the start of a transmission
        if (std::fabs(af[i]) < 0.01f) quietRun++;
        else { if (quietRun > 8000) onset = i; quietRun = 0; }
    }
    const double slot = std::fmod(at + (double)onset / 8000, 15.0);
    printf("     built %.2f s into the slot, signal at %.2f s, slot time %.2f\n", at, (double)onset / 8000, slot);
    check(onset && std::fabs(slot - 0.5) < 0.3, "ft8 stays on the slot with repeat off");

    // a carrier tune has no message to end on: with repeat off it still stops after the asked seconds
    TxRequest c = r;
    c.loop = false; c.carrierTune = true; c.onceSeconds = 0.5; c.tune.centerHz = 14.07e6;
    TxSession s;
    check(s.start(makeNullTxSink(), c, TxRateLimits{}, err), "carrier session starts");
    for (int i = 0; i < 100 && s.running(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    check(!s.running(), "a carrier tune with repeat off ends by itself");
    s.stop();

    printf(fails ? "FAILED %d\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
