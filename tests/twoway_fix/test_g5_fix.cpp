// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Regression tests for the G5 audit fixes (two-way radio, cellular, pagers): POCSAG open page limits, voice key CSV id parsing, and the CDMA2000
// Sync Channel parser and receiver edges. Nothing here decodes a subscriber identity: only the broadcast Sync Channel Message fields are used.
#include "dect2/cdma/cdma.h"
#include "dect2/cdma/cdma_rx.h"
#include "dect2/common/stable_random.h"
#include "dect2/pager/pager_proto.h"
#include "dect2/voicekeys/voice_keys.h"
#include <algorithm>
#include <chrono>
#include <random>
#include <thread>
#include <vector>
using namespace dect2;
using namespace dect2::voicekeys;
#include "../common/test_util.h"

static uint32_t failedWord() {
    for (uint32_t w = 0x12345678u;; w += 0x9E37u) if (pager::pocsagClassify(w).kind == pager::PocsagWord::Failed) return w;
}

static void testPocsagCap() {
    using namespace dect2::pager;
    const uint32_t addr = encodeWord(0x0A5A50), data = encodeWord(0x100000 | 0x12345), bad = failedWord();
    CHECK(pocsagClassify(addr).kind == PocsagWord::Address && pocsagClassify(data).kind == PocsagWord::Data, "test words classify");
    {   // fails without the fix: the page stays open through any run of failed words, so nothing is emitted before flush() and a later good word is appended after a huge gap
        PocsagParser p; std::vector<PagerMessage> out;
        p.word(addr, 0, out);
        for (int i = 0; i < 45; i++) p.word(bad, 1, out);
        CHECK(out.size() == 1, "page closed by the failed run: %zu messages", out.size());
        p.word(data, 2, out);
        p.flush(out);
        CHECK(out.size() == 1, "a word after the closed page is not appended: %zu messages", out.size());
    }
    {   // fails without the fix: millions of failed words grow raw_ and gap_ without limit, then one good word allocates gap*20 bits twice
        PocsagParser p; std::vector<PagerMessage> out;
        for (int round = 0; round < 3; round++) { p.word(addr, 0, out); for (int i = 0; i < 2000000; i++) p.word(bad, 1, out); }
        p.word(data, 2, out); p.flush(out);
        CHECK(out.size() >= 3, "pages emitted during the noise: %zu", out.size());
        for (auto& m : out) CHECK(m.alphaText.size() < 400 && m.numText.size() < 400, "message length stays bounded (%zu)", m.alphaText.size());
    }
    {   // fails without the fix: a page of data words has no length limit
        PocsagParser p; std::vector<PagerMessage> out;
        p.word(addr, 0, out);
        for (int i = 0; i < 5000; i++) p.word(data, 1, out);
        p.flush(out);
        size_t longest = 0; for (auto& m : out) longest = std::max(longest, m.numText.size());
        CHECK(longest <= 100 * 5, "longest page %zu digits", longest);
    }
}

static void testKeyIds() {
    std::vector<VoiceKey> keys; std::vector<std::string> errors;
    // fails without the fix: base 0 reads 0100 as octal 64 and 08 as invalid (-1), so the key matches the wrong call or none
    const int n = KeyStore::parseCsv("name,protocol,algorithm,key,keyid,algid,talkgroup\n"
                                     "a,dmr,rc4,0102030405,0100,08,0100\n"
                                     "b,dmr,rc4,0102030405,0x10,0x84,0x0100\n", keys, errors);
    CHECK(n == 2 && keys.size() == 2, "imported %d (%zu errors)", n, errors.size());
    if (keys.size() == 2) {
        CHECK(keys[0].keyId == 100 && keys[0].algId == 8 && keys[0].talkgroup == 100, "decimal ids: %d %d %ld", keys[0].keyId, keys[0].algId, keys[0].talkgroup);
        CHECK(keys[1].keyId == 16 && keys[1].algId == 0x84 && keys[1].talkgroup == 256, "explicit hex ids: %d %d %ld", keys[1].keyId, keys[1].algId, keys[1].talkgroup);
    }
}

static void testCdma() {
    using namespace dect2::cdma;
    SyncMsg m; m.sid = 4139; m.nid = 12; m.pilotPn = 100; m.sysTime = 17000000000ULL; m.lpSec = 18; m.cdmaFreq = 283;
    const Bits pdu = encodeSyncPdu(m);
    // the capsule's CRC-30 must reject a corrupted frame
    { Bits cap = encapsulate(pdu); cap[40] ^= 1;
      std::vector<Bits> got; SyncReassembler ra; uint8_t f[32];
      for (int fr = 0; fr < 9; fr++) { f[0] = fr == 0; for (int i = 0; i < 31; i++) { size_t k = (size_t)(31 * fr + i); f[i + 1] = fr < 8 && k < cap.size() ? cap[k] : 0; } ra.frame(f, got); }
      CHECK(got.empty() && ra.crcFails >= 1, "a corrupted capsule is rejected (%zu pdus, %d crc fails)", got.size(), ra.crcFails); }
    // a short or wrong-type PDU is not a Sync Channel Message
    { SyncMsg r; Bits shortPdu(pdu.begin(), pdu.begin() + 40); CHECK(!parseSyncPdu(shortPdu, r), "truncated PDU rejected");
      CHECK(!parseSyncPdu(Bits(), r), "empty PDU rejected");
      Bits wrong = pdu; wrong[0] ^= 1; wrong[3] ^= 1; CHECK(!parseSyncPdu(wrong, r), "wrong message type rejected"); }
    CHECK(parseSyncPdu(pdu, m) && m.sid == 4139 && m.nid == 12 && m.pilotPn == 100, "intact PDU still parses");
    // receiver: noise gives no cell, odd chunk sizes are safe, clearResults empties the table
    { CdmaReceiver rx; rx.configure(kFs);
      std::vector<cf32> x((size_t)kFs); std::mt19937 rng(5); dect2::normal_distribution<float> g(0.f, 0.1f); for (auto& v : x) v = cf32(g(rng), g(rng));
      for (size_t o = 0; o < x.size();) { const size_t k = std::min<size_t>(1 + (o % 7919), x.size() - o); rx.feed(x.data() + o, k); o += k; }
      for (int w = 0; w < 100 && rx.busy(); w++) std::this_thread::sleep_for(std::chrono::milliseconds(50));
      CdmaTelemetry t; rx.telemetry(t, 0);
      size_t ids = 0; for (auto& c : t.cells) ids += c.hasMsg;
      CHECK(ids == 0, "noise: %zu identified cells", ids);
      rx.clearResults(); CdmaTelemetry t2; rx.telemetry(t2, 0); CHECK(t2.cells.empty(), "clearResults empties the cell table"); }
}

int main() {
    testPocsagCap();
    testKeyIds();
    testCdma();
    return testSummary("g5 fix");
}
