// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Scrambled NXDN calls with a key the user has entered, through the real receiver up to the codec (a stand-in that only records its frames).
// The transmitter side is made here: the 49 vocoder bits of every voice frame are scrambled with a reference sequence (written down below,
// not made with OnAir's code) and then coded with this file's own AMBE channel coder, so that the scrambler's place in front of the FEC and
// its restart with every superframe are not checked against the receiver's own code. A lost frame, an unreadable SACCH, a late entry, a
// wrong key and a cipher that OnAir cannot open are covered. NOT covered: a recording of a real call.
#include "dect2/codec/codec_registry.h"
#include "dect2/nxdn/nxdn_ambe.h"
#include "dect2/nxdn/nxdn_gen.h"
#include "dect2/nxdn/nxdn_proto.h"
#include "dect2/nxdn/nxdn_rx.h"
#include "dect2/nxdn/nxdn_tel.h"
#include "dect2/voice/vocoder_fec.h"
#include "dect2/voicekeys/voice_keys.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

using Bytes = std::vector<uint8_t>;
static std::mutex gMu;
static std::vector<Bytes> gSeen;   // the frames that reached the codec

struct Recorder final : codec::SpeechCodec {
    int sampleRate() const override { return 8000; }
    std::vector<int16_t> decode(const std::vector<uint8_t>& coded) override { std::lock_guard<std::mutex> lk(gMu); gSeen.push_back(coded); return std::vector<int16_t>(160, 100); }
};

// The scrambler (x^15 + x^14 + 1, one bit a shift, the register's lowest bit first) for the key 0x1ACF: the 16 x 49 bits of a superframe, made with a
// separate Python script from the recurrence s[n + 15] = s[n] + s[n + 1]
static const char* const kScramble =
    "f3582bd0f8e2124c6da96df76c3368ab73fb281af05e21c4c49a9b5f5bc3d888d332eaae7fe5005e01c404981b505be1"
    "d844d19ae55e5fc5c09c834b0bba399c954b7fbb019a055c1fc840b183a509de34c4ba9b9f5943d788f13226acd7eaf07e21";

static int scrambleBit(int i) {
    const char b[3] = {kScramble[i / 8 * 2], kScramble[i / 8 * 2 + 1], 0};
    return (int)(strtol(b, nullptr, 16) >> (7 - i % 8)) & 1;
}

static void clearData(uint32_t fn, uint8_t d[49]) {
    uint32_t s = fn * 2654435761u + 4242u;
    for (int i = 0; i < 49; i++) { s = s * 1103515245u + 12345u; d[i] = (uint8_t)((s >> 16) & 1); }
}

// 49 data bits -> the four code words: Golay (24,12), Golay (23,12) whitened from the first 12 data bits, 11 and 14 plain bits
static void ambeCode(const uint8_t d[49], char fr[4][24]) {
    memset(fr, 0, 4 * 24);
    unsigned u0 = 0;
    for (int i = 0; i < 12; i++) u0 = u0 * 2 + d[i];
    unsigned p = 16 * u0;
    for (int w = 0; w < 2; w++) {
        unsigned r = 0, ones = 0;
        uint8_t c[24] = {};
        for (int i = 0; i < 12; i++) c[i] = d[12 * w + i];
        for (int i = 0; i < 23; i++) { r = r << 1 | c[i]; if (r & 0x800) r ^= 0xC75; }
        for (int i = 0; i < 11; i++) c[12 + i] = (uint8_t)(r >> (10 - i) & 1);
        if (w == 0) { for (int i = 0; i < 23; i++) ones += c[i]; c[23] = (uint8_t)(ones & 1); }
        const int n = w == 0 ? 24 : 23;
        for (int i = 0; i < n; i++) {
            if (w == 1) { p = (173 * p + 13849) % 65536; c[i] ^= (uint8_t)(p / 32768); }
            fr[w][n - 1 - i] = (char)c[i];
        }
    }
    for (int i = 0; i < 11; i++) fr[2][10 - i] = (char)d[24 + i];
    for (int i = 0; i < 14; i++) fr[3][13 - i] = (char)d[35 + i];
}

// the four code words -> the 72 bits in the order on the air
static void onAir(const char fr[4][24], uint8_t bits[72]) {
    int perm[96];
    voicefec::permutationOf([](const uint8_t* b, char f[4][24]) { nxdn::ambeFrame(b, f); }, perm);
    for (int i = 0; i < 96; i++) if (perm[i] >= 0) bits[perm[i]] = (uint8_t)(fr[i / 24][i % 24] & 1);
}

static constexpr int kFrames = 6 * 16;   // six superframes

struct Out { std::vector<int> frames; int unknown = 0; std::string status; };   // frames: the sent frame that each one at the codec is equal to

static Out run(uint16_t key, int cipher, void (*change)(NxdnGenTx&)) {
    voicekeys::VoiceKey k;
    k.name = "test"; k.protocol = voicekeys::Protocol::Nxdn; k.algorithm = voicekeys::Algorithm::Scrambler; k.keyId = 0;
    k.key = {(uint8_t)(key >> 8), (uint8_t)key};
    voicekeys::store().clear(); voicekeys::store().setLegalAccepted(true); voicekeys::store().add(k);
    NxdnGenTx tx;
    tx.baud = 4800; tx.cipher = cipher; tx.durSec = kFrames / 4 * 0.04;
    tx.voice = [](uint32_t fn, uint8_t bits[72]) {
        uint8_t d[49]; char fr[4][24];
        clearData(fn, d);
        for (int i = 0; i < 49; i++) d[i] ^= (uint8_t)scrambleBit((int)(fn % 16) * 49 + i);
        ambeCode(d, fr);
        onAir(fr, bits);
    };
    change(tx);
    NxdnGenConfig g;
    g.rate = 500000; g.snrDb = 40; g.loop = false; g.txs.push_back(tx);
    NxdnGenerator gen(g);
    NxdnReceiver rx;
    rx.setSilent(true);
    rx.configure(g.rate);
    { std::lock_guard<std::mutex> lk(gMu); gSeen.clear(); }
    std::vector<cf32> buf(25000);
    for (double s = 0; s < 3; s += (double)buf.size() / g.rate) { gen.generate(buf.data(), buf.size()); rx.feed(buf.data(), buf.size()); }
    Out o;
    std::lock_guard<std::mutex> lk(gMu);
    for (const Bytes& b : gSeen) {
        int at = -1;
        for (int fn = 0; fn < kFrames && at < 0; fn++) {
            uint8_t d[49]; char fr[4][24];
            clearData((uint32_t)fn, d); ambeCode(d, fr);
            if (codec::packCodeWords(&fr[0][0], 4, 24) == b) at = fn;
        }
        if (at >= 0) o.frames.push_back(at); else o.unknown++;
    }
    NxdnTelemetry t;
    rx.telemetry(t, 0);
    if (!t.log.empty()) o.status = t.log[0].decrypt;
    return o;
}

static bool isRange(const std::vector<int>& v, int from, int to, int skipFrom = 0, int skipTo = 0) {
    size_t at = 0;
    for (int i = from; i < to; i++) { if (i >= skipFrom && i < skipTo) continue; if (at >= v.size() || v[at++] != i) return false; }
    return at == v.size();
}
static void show(const char* what, const Out& o) { printf("%s: %zu frames opened, %d wrong, \"%s\"\n", what, o.frames.size(), o.unknown, o.status.c_str()); }

int main() {
    codec::setPluginFactory("ambe2", [] { return std::make_unique<Recorder>(); }, "test");
    {   // a frame that cannot be repaired is replaced by the last one as it was heard, not by the encrypted one under the next key stream
        uint8_t d[49], bits[72], rel[72]; char fr[4][24];
        clearData(1, d); ambeCode(d, fr);
        const Bytes want = codec::packCodeWords(&fr[0][0], 4, 24);
        int n = 0;
        NxdnAmbe a;
        a.data49 = [&](uint8_t* x) { for (int i = 0; i < 49; i++) x[i] ^= (uint8_t)scrambleBit(49 * n + i); };
        for (int i = 0; i < 49; i++) d[i] ^= (uint8_t)scrambleBit(i);
        ambeCode(d, fr); onAir(fr, bits);
        memset(rel, 200, sizeof rel);
        int16_t pcm[160];
        gSeen.clear();
        a.decodeSoft(bits, rel, pcm);
        n = 1;
        for (int i = 0; i < 72; i++) bits[i] ^= (uint8_t)(i * 7 % 3 == 0);
        a.decodeSoft(bits, rel, pcm);
        int concealed = 0;
        a.fecCounts(nullptr, nullptr, &concealed);
        CHECK(concealed == 1, "the damaged frame was not concealed");
        CHECK(gSeen.size() == 2 && gSeen[0] == want && gSeen[1] == want, "the concealed frame is not the one before it");
    }
    Out o = run(0x1ACF, 1, [](NxdnGenTx&) {});
    show("whole call", o);
    CHECK(isRange(o.frames, 0, kFrames) && o.unknown == 0 && o.status == "decrypted with key test", "whole call");
    o = run(0x1ACF, 1, [](NxdnGenTx& t) { t.lostFrameAt = 9; });
    show("lost frame", o);
    CHECK(isRange(o.frames, 0, kFrames, 36, 40), "lost frame: what follows it is not right");
    o = run(0x1ACF, 1, [](NxdnGenTx& t) { t.badSacchAt = 8; });
    show("unreadable SACCH", o);
    CHECK(isRange(o.frames, 0, kFrames) && o.unknown == 0, "unreadable SACCH");
    // joined in the third frame of a superframe: the cipher is believed when two whole superframes have named it
    o = run(0x1ACF, 1, [](NxdnGenTx& t) { t.noHeader = true; t.skipFrames = 2; });
    show("late entry", o);
    CHECK(!o.frames.empty() && isRange(o.frames, o.frames[0], kFrames) && o.frames[0] <= 48, "late entry");
    o = run(0x1ACE, 1, [](NxdnGenTx&) {});
    show("wrong key", o);
    CHECK(o.frames.empty() && o.unknown > 0, "a wrong key opened frames");
    o = run(0x1ACF, 2, [](NxdnGenTx&) {});
    show("DES", o);
    CHECK(o.frames.empty() && o.unknown == 0 && o.status == "encrypted: unsupported algorithm", "DES must not reach the codec");
    voicekeys::store().clear();
    return testSummary("nxdn key");
}
