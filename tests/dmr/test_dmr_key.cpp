// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A DMR call encrypted with a known 40-bit RC4 key, received with the key as the Keys window stores it (#412, #581): the vocoder bits come back
// with the key number, without it, after a missed PI header and with unflagged headers. No key or a wrong one never gives the voice.
#include "dect2/dmr/dmr_gen.h"
#include "dect2/dmr/dmr_mi.h"
#include "dect2/dmr/dmr_rx.h"
#include "dect2/voicekeys/voice_keys.h"
#include "keys_logic.h"
#include <cstdio>
#include <functional>
#include <set>
#include <string>
using namespace dect2;
static int fails = 0;
#define CHECK(c, what) do { if (!(c)) { std::printf("FAIL: %s\n", what); fails++; } else std::printf("ok: %s\n", what); } while (0)

static const char* kKeyHex = "1A2B3C4D5E";

static voicekeys::VoiceKey uiKey(const char* hex, const char* id, const char* alg = "") {
    keyswin::KeyForm f;
    f.name = "mine"; f.hex = hex; f.keyId = id; f.algId = alg;
    for (size_t i = 0; i < keyswin::protocolChoices().size(); i++) if (keyswin::protocolChoices()[i] == voicekeys::Protocol::Dmr) f.protocol = (int)i;
    for (size_t i = 0; i < keyswin::algorithmChoices().size(); i++) if (keyswin::algorithmChoices()[i] == voicekeys::Algorithm::Rc4) f.algorithm = (int)i;
    voicekeys::VoiceKey k;
    const std::string err = keyswin::keyFromForm(f, k);
    if (!err.empty()) { std::printf("FAIL: key form: %s\n", err.c_str()); fails++; }
    return k;
}

struct Result { int frames = 0, right = 0, tail = 0, tailRight = 0; uint64_t skipped = 0; std::string note; };

// `during` runs when half of the signal has been heard; skipSec: the receiver is switched on that late
static Result run(std::vector<voicekeys::VoiceKey> keys, const std::function<void(DmrGenConfig&)>& set = {}, double skipSec = 0,
                  const std::function<void()>& during = {}) {
    voicekeys::store().setLegalAccepted(true);
    voicekeys::store().setAll(std::move(keys));
    std::vector<std::array<uint8_t, 49>> plain;
    DmrGenConfig c;
    c.rate = 1.2e6; c.direct = true; c.encrypted = true; c.textMessages = false; c.talkerAlias = false;
    c.superMin = 14; c.superSpan = 1;
    c.testKey = {0x1A, 0x2B, 0x3C, 0x4D, 0x5E}; c.testKeyId = 7; c.testPlain = &plain;
    if (set) set(c);
    DmrSignal gen(c);
    DmrReceiver rx;
    rx.setSilent(true);
    rx.configure(c.rate);
    std::vector<std::string> got;
    rx.setVoiceDataCallback([&](int, int, const uint8_t* d) { got.emplace_back((const char*)d, 45); });   // the last four bits carry the indicator
    std::vector<cf32> buf(60000);
    Result r;
    const int blocks = 110;   // 5.5 s, inside one long call and its start
    for (int i = 0; i < blocks; i++) {
        gen.generate(buf.data(), buf.size());
        if (i * 0.05 < skipSec) continue;
        if (i == blocks / 2 && during) during();
        rx.feed(buf.data(), buf.size());
        DmrTelemetry t;
        rx.telemetry(t, 0);
        for (const DmrSlot& s : t.slot) if (*s.keyNote) r.note = s.keyNote;
    }
    std::set<std::string> truth;
    for (const auto& p : plain) truth.insert(std::string((const char*)p.data(), 45));
    for (size_t i = 0; i < got.size(); i++) {
        const bool ok = truth.count(got[i]) > 0;
        r.frames++; r.right += ok;
        if (!ok && r.frames - r.right <= 3) std::printf("   frame %zu is wrong\n", i);
        if (i >= got.size() / 2) { r.tail++; r.tailRight += ok; }
    }
    r.skipped = rx.encryptedBurstsSkipped();
    std::printf("   %d frames, %d right, %d bursts skipped, note \"%s\"\n", r.frames, r.right, (int)r.skipped, r.note.c_str());
    return r;
}
static bool good(const Result& r, int least) { return r.frames >= least && r.right == r.frames; }

int main() {
    uint8_t nib[6][3];
    uint32_t mi = 0;
    dmr::miEncode(0xDEADBEEF, nib);
    nib[1][0] ^= 4; nib[4][2] ^= 1;
    CHECK(dmr::miDecode(nib, mi) == 2 && mi == 0xDEADBEEF, "the indicator in the voice survives two bit errors");
    dmr::Bits f;
    int alg = 0, id = 0;
    dmr::encIdEncode(1, 200, f);
    f[9] ^= 1;
    CHECK(dmr::encIdDecode(f, alg, id) && alg == 1 && id == 200, "algorithm and key number of burst F");

    auto noPi = [](DmrGenConfig& c) { c.testPi = false; };
    CHECK(good(run({uiKey(kKeyHex, "7")}), 150), "right key with its key ID");
    CHECK(good(run({uiKey(kKeyHex, "")}), 150), "right key without a key ID");
    CHECK(good(run({uiKey(kKeyHex, "7", "0x01")}), 150), "algorithm id written without the manufacturer part");
    CHECK(good(run({uiKey("0102030405", ""), uiKey(kKeyHex, "7")}), 150), "the key that names the ID goes before one without");
    const Result late = run({uiKey(kKeyHex, "7")}, {}, 1.5);
    CHECK(good(late, 90), "switched on in the middle of the call, and its start is not played scrambled");
    const auto rasCall = [](DmrGenConfig& c) { c.testPi = false; c.testRas = true; };
    CHECK(good(run({uiKey(kKeyHex, "7")}, rasCall), 120), "restricted access: no header can be read, no scrambled start");
    CHECK(run({}, rasCall).frames == 0, "the same without a key: nothing is played");
    // a clear call whose headers cannot be read is played from its first voice burst on
    const Result plainCall = run({}, [&](DmrGenConfig& c) { c.testPi = false; c.encrypted = false; c.testKey.clear(); c.testBasic = 0; });
    CHECK(plainCall.frames >= 235, "a clear call with readable headers");
    const Result plainRas = run({}, [&](DmrGenConfig& c) { rasCall(c); c.encrypted = false; c.testKey.clear(); c.testBasic = 0; });
    // (one frame may carry a bit error of the channel: 14 of its bits have no protection)
    CHECK(plainRas.frames == plainCall.frames && plainRas.right >= plainCall.right - 1, "a clear call with unreadable headers loses nothing");
    CHECK(good(run({uiKey(kKeyHex, "")}, noPi), 60), "PI header missed, key without ID");
    CHECK(good(run({uiKey(kKeyHex, "7")}, [](DmrGenConfig& c) { c.testPi = c.testKeyInF = false; }), 60), "PI header missed, the call never names its key");
    const Result ras = run({uiKey(kKeyHex, "7")}, [](DmrGenConfig& c) { c.testPi = false; c.encrypted = false; });
    CHECK(ras.tail > 50 && ras.tailRight == ras.tail, "headers do not say encrypted: seen from the voice itself");
    CHECK(good(run({}, {}, 0, [] { voicekeys::store().setAll({uiKey(kKeyHex, "7")}); }), 40), "key added during the call");

    Result r = run({});
    CHECK(r.frames == 0 && r.skipped > 20 && !r.note.empty(), "no key: nothing decoded, and the reason is shown");
    r = run({uiKey(kKeyHex, "8")});
    CHECK(r.frames == 0 && r.note.find("another key ID") != std::string::npos, "a key with another ID is not used");
    r = run({uiKey("1A2B3C4D5F", "7")});
    CHECK(r.right == 0, "a wrong key never gives the voice");
    r = run({uiKey(kKeyHex, "7"), uiKey("0102030405", "9")}, [](DmrGenConfig& c) { c.testPi = c.testKeyInF = false; });
    CHECK(r.frames == 0, "key number unknown and several keys fit: none is tried");
    voicekeys::store().setAll({});
    std::printf(fails ? "dmr key: %d FAILED\n" : "dmr key: all passed\n", fails);
    return fails ? 1 : 0;
}
