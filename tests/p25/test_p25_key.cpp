// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Encrypted P25 phase 1 calls with a key the user has entered (ADP, DES-OFB, AES-256-OFB): header, two-part superframes and encryption sync
// through the real receiver. The transmitter side is made here: the 88 data bits of every voice frame are changed with reference key
// streams (p25_key_vectors.h, openssl) and then coded with this file's own IMBE channel coder, so that the cipher's place in front of the
// FEC, its position in the superframe and the use of the message indicators are not checked against the receiver's own code.
// A damaged encryption sync, a lost LDU1, a late entry and a wrong key are covered. NOT covered: a recording of a real call.
#include "dect2/p25/p25_gen.h"
#include "dect2/p25/p25_proto.h"
#include "dect2/p25/p25_rx.h"
#include "dect2/p25/p25_tel.h"
#include "dect2/voice/vocoder_fec.h"
#include "dect2/voicekeys/voice_decrypt.h"
#include "dect2/voicekeys/voice_keys.h"
#include "p25_key_vectors.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static std::vector<uint8_t> fromHex(const char* s) {
    std::vector<uint8_t> v;
    for (; s[0] && s[1]; s += 2) { const char b[3] = {s[0], s[1], 0}; v.push_back((uint8_t)strtol(b, nullptr, 16)); }
    return v;
}

// 88 data bits -> the 144 bits of the frame (c0 first, each word's highest bit first as in imbeFlatten's input): TIA-102.BABA
static void imbeCode(const uint8_t d[88], char fr[8][23]) {
    memset(fr, 0, 8 * 23);
    int at = 0;
    unsigned u0 = 0;
    for (int i = 0; i < 12; i++) u0 = u0 * 2 + d[i];
    unsigned p = 16 * u0;
    for (int w = 0; w < 8; w++) {
        const int k = w < 4 ? 12 : w < 7 ? 11 : 7, n = w < 4 ? 23 : w < 7 ? 15 : 7;
        std::vector<uint8_t> c(d + at, d + at + k);
        at += k;
        if (w < 4) {                       // the remainder of the data shifted by 11, modulo x^11 + x^10 + x^6 + x^5 + x^4 + x^2 + 1
            unsigned r = 0;
            for (int i = 0; i < k + 11; i++) { r = r << 1 | (i < k ? c[(size_t)i] : 0u); if (r & 0x800) r ^= 0xC75; }
            for (int i = 10; i >= 0; i--) c.push_back((uint8_t)(r >> i & 1));
        } else if (w < 7) {                // each parity bit covers the data bits of its mask
            static const unsigned mask[4] = {0x7F0, 0x78E, 0x66D, 0x55B};
            unsigned v = 0;
            for (int i = 0; i < 11; i++) v = v << 1 | c[(size_t)i];
            for (unsigned m : mask) c.push_back((uint8_t)(__builtin_popcount(v & m) & 1));
        }
        for (int i = 0; i < n; i++) {
            if (w > 0 && w < 7) { p = (173 * p + 13849) % 65536; c[(size_t)i] ^= (uint8_t)(p / 32768); }
            fr[w][n - 1 - i] = (char)c[(size_t)i];
        }
    }
}

static void clearData(uint32_t fn, uint8_t d[88]) {
    uint32_t s = fn * 2654435761u + 99u;
    for (int i = 0; i < 88; i++) { s = s * 1103515245u + 12345u; d[i] = (uint8_t)((s >> 16) & 1); }
}

struct Cipher { const char* name; voicekeys::Algorithm alg; int algId; const char* key; const char* const* ks; };
static const Cipher kCiphers[3] = {{"ADP", voicekeys::Algorithm::Rc4, 0xAA, kKeyAdp, kKsAdp},
                                   {"DES-OFB", voicekeys::Algorithm::DesOfb, 0x81, kKeyDes, kKsDes},
                                   {"AES-256", voicekeys::Algorithm::Aes256Ofb, 0x84, kKeyAes, kKsAes}};

struct Out { std::vector<int> frames; int notClear = 0, unknown = 0; std::string status; };   // frames: the sent frame each opened frame is equal to

static Out run(const Cipher& c, const std::vector<uint8_t>& key, void (*change)(P25GenTx&)) {
    voicekeys::VoiceKey k;
    k.name = "test"; k.protocol = voicekeys::Protocol::P25; k.algorithm = c.alg; k.keyId = 0x1234; k.key = key;
    voicekeys::store().clear(); voicekeys::store().setLegalAccepted(true); voicekeys::store().add(k);
    P25GenTx tx;
    tx.algId = c.algId; tx.keyId = 0x1234; tx.durSec = 4 * 0.36;
    for (const char* m : kMi) { std::array<uint8_t, 9> a{}; const auto v = fromHex(m); std::copy(v.begin(), v.end(), a.begin()); tx.mis.push_back(a); }
    std::vector<std::vector<uint8_t>> ks;
    for (int i = 0; i < 4; i++) ks.push_back(fromHex(c.ks[i]));
    tx.voice = [&ks](uint32_t fn, uint8_t bits[144]) {
        uint8_t d[88]; char fr[8][23];
        clearData(fn, d);
        const uint8_t* s = ks[fn / 18].data() + 11 * (fn % 18);
        for (int i = 0; i < 88; i++) d[i] ^= (uint8_t)(s[i / 8] >> (7 - i % 8) & 1);
        imbeCode(d, fr);
        p25::imbeFlatten(fr, bits);
    };
    change(tx);
    std::vector<std::vector<uint8_t>> want;
    for (uint32_t fn = 0; fn < 72; fn++) {
        uint8_t d[88], b[144]; char fr[8][23];
        clearData(fn, d); imbeCode(d, fr); p25::imbeFlatten(fr, b);
        want.emplace_back(b, b + 144);
    }
    P25GenConfig g;
    g.rate = 500000; g.snrDb = 40; g.loop = false; g.txs.push_back(tx);
    P25Generator gen(g);
    P25Receiver rx;
    rx.setSilent(true);
    rx.configure(g.rate);
    Out o;
    rx.setVoiceTap([&](const uint8_t* b, bool clear) {
        if (!clear) { o.notClear++; return; }
        for (int fn = 0; fn < 72; fn++) if (memcmp(b, want[(size_t)fn].data(), 144) == 0) { o.frames.push_back(fn); return; }
        o.unknown++;
    });
    std::vector<cf32> buf(25000);
    for (double s = 0; s < 3.5; s += (double)buf.size() / g.rate) { gen.generate(buf.data(), buf.size()); rx.feed(buf.data(), buf.size()); }
    P25Telemetry t;
    rx.telemetry(t, 0);
    if (!t.log.empty()) o.status = t.log[0].decrypt;
    return o;
}

static bool isRange(const std::vector<int>& v, int from, int to, int skipFrom = 0, int skipTo = 0) {
    size_t at = 0;
    for (int i = from; i < to; i++) { if (i >= skipFrom && i < skipTo) continue; if (at >= v.size() || v[at++] != i) return false; }
    return at == v.size();
}
static void show(const char* what, const char* alg, const Out& o) {
    printf("%s, %s: %zu frames opened, %d wrong, %d left encrypted, \"%s\"\n", alg, what, o.frames.size(), o.unknown, o.notClear, o.status.c_str());
}

int main() {
    // the message indicator sequence
    for (int i = 0; i + 1 < 5; i++) {
        auto m = fromHex(kMi[i]); m.push_back(0x5A);
        voicekeys::p25NextMi(m.data());
        const auto n = fromHex(kMi[i + 1]);
        CHECK(memcmp(m.data(), n.data(), 8) == 0 && m[8] == 0, "message indicator %d", i + 1);
    }
    // the key stream goes through the channel code, and transmission errors stay where they were
    for (uint32_t fn = 0; fn < 50; fn++) {
        uint8_t d[88], ks[11] = {}; char fr[8][23], want[8][23];
        clearData(fn, d); imbeCode(d, want);
        for (int i = 0; i < 88; i++) { const int b = (int)((fn * 31 + (uint32_t)i * 7) % 5 < 2); ks[i / 8] |= (uint8_t)(b << (7 - i % 8)); d[i] ^= (uint8_t)b; }
        imbeCode(d, fr);
        for (uint32_t e = 0; e < 3; e++) { const int j = (int)((fn + e * 7) % 23); fr[0][j] ^= 1; want[0][j] ^= 1; }
        fr[2][fn % 23] ^= 1; want[2][fn % 23] ^= 1; fr[5][fn % 15] ^= 1; want[5][fn % 15] ^= 1;
        voicefec::imbeXor88(fr, ks);
        CHECK(memcmp(fr, want, sizeof fr) == 0, "frame %u through the channel code", fn);
    }
    for (const Cipher& c : kCiphers) {
        const auto key = fromHex(c.key);
        Out o = run(c, key, [](P25GenTx&) {});
        show("whole call", c.name, o);
        CHECK(isRange(o.frames, 0, 72) && o.unknown == 0 && o.notClear == 0 && o.status == "decrypted with key test", "%s: whole call", c.name);
        o = run(c, key, [](P25GenTx& t) { t.badEsAt = 1; });
        show("damaged encryption sync", c.name, o);
        CHECK(isRange(o.frames, 0, 72) && o.unknown == 0 && o.notClear == 0, "%s: damaged encryption sync", c.name);
        o = run(c, key, [](P25GenTx& t) { t.lostLdu1At = 2; });
        show("lost LDU1", c.name, o);
        CHECK(isRange(o.frames, 0, 72, 36, 45) && o.unknown == 0, "%s: lost LDU1", c.name);
        // joined at the LDU2 of the first superframe: the call starts with the next LDU1, its LDU2 names the key for the superframe after it
        o = run(c, key, [](P25GenTx& t) { t.noHeader = true; t.skipFirstLdu1 = true; });
        show("late entry", c.name, o);
        CHECK(isRange(o.frames, 36, 72) && o.unknown == 0, "%s: late entry", c.name);
        // the same late entry, over before the next superframe: the key is named but nothing was opened
        o = run(c, key, [](P25GenTx& t) { t.noHeader = true; t.durSec = 0.36; });
        show("ends before the second superframe", c.name, o);
        CHECK(o.frames.empty() && o.status == "encrypted: waiting for the start value of the call", "%s: nothing opened, \"%s\"", c.name, o.status.c_str());
        auto wrong = key; wrong[1] ^= 0x10;
        o = run(c, wrong, [](P25GenTx&) {});
        show("wrong key", c.name, o);
        CHECK(o.frames.empty() && o.unknown == 72, "%s: a wrong key opened frames", c.name);
    }
    voicekeys::store().clear();
    return testSummary("p25 key");
}
