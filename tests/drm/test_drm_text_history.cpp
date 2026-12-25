// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unit and receiver integration tests for DRM per-service text message history
// (core/include/dect2/drm/drm_text_history.h and DrmReceiver::textHistory).
#include "dect2/drm/drm_gen.h"
#include "dect2/drm/drm_rx.h"
#include "dect2/drm/drm_text_history.h"
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace dect2;

static int fails = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::fprintf(stderr, "FAIL (%s:%d): %s\n", __FILE__, __LINE__, msg); fails++; } } while (0)

static void testHistoryContainer() {
    // 1. Trimming (ASCII + UTF-8 NBSP + ideographic space), blank suppression, consecutive dedup, non-consecutive repeat
    {
        DrmTextHistory h;
        h.syncServiceId(0, 0x123456);
        h.record(0, "  \t\r\n \xC2\xA0 \xE3\x80\x80 ", 100);
        DrmTextHistoryView v;
        CHECK(h.view(0, 0x123456, v), "view valid");
        CHECK(v.current.empty() && v.previous.empty(), "blank text ignored");

        h.record(0, " \xC2\xA0Track A\xE3\x80\x80\n", 101);
        h.record(0, "Track A  ", 102);
        CHECK(h.view(0, 0x123456, v), "view valid after dedup");
        CHECK(v.current == "Track A", "trimmed current");
        CHECK(v.previous.empty(), "consecutive duplicate suppressed");

        h.record(0, "Track B", 103);
        h.record(0, "Track A", 104);
        CHECK(h.view(0, 0x123456, v), "view valid after repeat");
        CHECK(v.current == "Track A", "current updated");
        CHECK(v.previous.size() == 2, "two previous entries");
        CHECK(v.previous[0].text == "Track B" && v.previous[0].timestamp == 103, "newest previous first");
        CHECK(v.previous[1].text == "Track A" && v.previous[1].timestamp == 101, "original timestamp kept");
    }

    // 2. Bounded to 50 previous messages (51 total including current)
    {
        DrmTextHistory h;
        for (int i = 1; i <= 65; ++i) {
            h.record(1, "Msg " + std::to_string(i), 1000 + i);
        }
        DrmTextHistoryView v;
        CHECK(h.view(1, 0, v), "view bounded");
        CHECK(v.current == "Msg 65", "latest is current");
        CHECK(v.previous.size() == kMaxDrmTextPrevious, "exactly 50 previous messages");
        CHECK(v.previous.front().text == "Msg 64", "first previous is Msg 64");
        CHECK(v.previous.back().text == "Msg 15", "oldest retained previous is Msg 15");
    }

    // 3. Clearing current text preserves previous messages; clearSlot drops them
    {
        DrmTextHistory h;
        h.record(0, "First", 200);
        h.record(0, "Second", 201);
        h.record(0, "   ", 202);
        DrmTextHistoryView v;
        CHECK(h.view(0, 0, v), "view after clear");
        CHECK(v.current.empty(), "current cleared");
        CHECK(v.previous.size() == 2 && v.previous[0].text == "Second" && v.previous[1].text == "First", "previous preserved");

        h.clearSlot(0);
        CHECK(h.view(0, 0, v) && v.current.empty() && v.previous.empty(), "clearSlot clears entries");
    }

    // 4. Multi-service isolation, short-id slot reuse invalidation, and stale service-id rejection
    {
        DrmTextHistory h;
        CHECK(!h.syncServiceId(0, 0x00AAAA), "initial sid does not reset");
        CHECK(!h.syncServiceId(1, 0x00BBBB), "initial sid slot 1 does not reset");
        h.record(0, "Service A msg 1", 300);
        h.record(0, "Service A msg 2", 301);
        h.record(1, "Service B msg 1", 302);

        DrmTextHistoryView va, vb;
        CHECK(h.view(0, 0x00AAAA, va) && va.current == "Service A msg 2" && va.previous.size() == 1, "slot 0 isolated");
        CHECK(h.view(1, 0x00BBBB, vb) && vb.current == "Service B msg 1" && vb.previous.empty(), "slot 1 isolated");
        CHECK(!h.view(0, 0x00CCCC, va), "mismatched expected service id rejected");

        CHECK(h.syncServiceId(0, 0x00CCCC), "changed sid resets slot 0");
        CHECK(h.view(0, 0x00CCCC, va) && va.current.empty() && va.previous.empty(), "reused slot 0 cleared");
        CHECK(h.view(1, 0x00BBBB, vb) && vb.current == "Service B msg 1", "slot 1 untouched");
    }
}

static void testReceiverIntegration() {
    // A. End-to-end multiple messages -> history -> stale service id rejection -> reset clears history
    {
        DrmTxConfig cfg;
        cfg.mode = drm::kModeB;
        cfg.occupancy = 3;
        cfg.serviceId = 0x112233;
        cfg.label = "HIST1";
        cfg.textMessage = true;
        cfg.messages = {"First message", "Second message"};
        DrmTransmitter tx(cfg, nullptr);
        CHECK(tx.ok(), "tx A ok");
        if (!tx.ok()) return;

        DrmReceiver rx;
        rx.setSilent(true);
        rx.configure(tx.sampleRate());

        DrmTextHistoryView view;
        std::vector<cf32> buf;
        bool sawHistory = false;
        for (int k = 0; k < 120 && !sawHistory; ++k) {
            buf.clear();
            tx.superFrame(buf);
            rx.feed(buf.data(), buf.size());
            if (rx.textHistory(-1, 0, view) && view.previous.size() >= 1 &&
                ((view.current == "Second message" && view.previous[0].text == "First message") ||
                 (view.current == "First message" && view.previous[0].text == "Second message"))) {
                sawHistory = true;
            }
        }
        CHECK(sawHistory, "receiver recorded first and second DRM text messages");
        CHECK(view.shortId == 0 && view.serviceId == 0x112233, "receiver reported exact shortId and serviceId");

        DrmTextHistoryView wrong;
        CHECK(!rx.textHistory(0, 0x999999, wrong), "receiver rejected mismatched serviceId");

        // Reset simulates retune / restart on same frequency
        rx.reset();
        DrmTextHistoryView afterReset;
        CHECK(!rx.textHistory(-1, 0, afterReset) && afterReset.current.empty() && afterReset.previous.empty(),
              "receiver reset cleared text history");
    }

    // B. Fallback selection when selected service does not exist in multiplex
    {
        DrmTxConfig cfg;
        cfg.mode = drm::kModeB;
        cfg.occupancy = 3;
        cfg.serviceId = 0x223344;
        cfg.label = "FALLBACK";
        cfg.textMessage = true;
        cfg.messages = {"Fallback text"};
        DrmTransmitter tx(cfg, nullptr);
        CHECK(tx.ok(), "tx B ok");
        if (!tx.ok()) return;

        DrmReceiver rx;
        rx.setSilent(true);
        rx.configure(tx.sampleRate());
        rx.selectService(2);   // absent slot; must fall back to slot 0

        DrmTextHistoryView view;
        std::vector<cf32> buf;
        bool saw = false;
        for (int k = 0; k < 40 && !saw; ++k) {
            buf.clear();
            tx.superFrame(buf);
            rx.feed(buf.data(), buf.size());
            if (rx.textHistory(-1, 0, view) && view.shortId == 0 && view.current == "Fallback text") saw = true;
        }
        CHECK(saw, "receiver fell back to active service when selected slot absent");
    }

    // C. Service replacement on same shortId without reset, with text signalling disabled on new service
    {
        DrmTxConfig cfg1;
        cfg1.mode = drm::kModeB;
        cfg1.occupancy = 3;
        cfg1.serviceId = 0x334455;
        cfg1.label = "OLD";
        cfg1.textMessage = true;
        cfg1.messages = {"Old service text"};
        DrmTransmitter tx1(cfg1, nullptr);
        CHECK(tx1.ok(), "tx C1 ok");
        if (!tx1.ok()) return;

        DrmTxConfig cfg2 = cfg1;
        cfg2.serviceId = 0x667788;
        cfg2.label = "NEW";
        cfg2.textMessage = false;
        cfg2.messages.clear();
        DrmTransmitter tx2(cfg2, nullptr);
        CHECK(tx2.ok(), "tx C2 ok");
        if (!tx2.ok()) return;

        DrmReceiver rx;
        rx.setSilent(true);
        rx.configure(tx1.sampleRate());

        DrmTextHistoryView view;
        std::vector<cf32> buf;
        bool sawOld = false;
        for (int k = 0; k < 40 && !sawOld; ++k) {
            buf.clear();
            tx1.superFrame(buf);
            rx.feed(buf.data(), buf.size());
            if (rx.textHistory(-1, 0, view) && view.serviceId == 0x334455 && view.current == "Old service text") sawOld = true;
        }
        CHECK(sawOld, "received old service text before replacement");

        // Feed replacement service on the same shortId without calling rx.reset()
        DrmTelemetry tel;
        uint64_t seq = 0;
        bool replaced = false;
        for (int k = 0; k < 40 && !replaced; ++k) {
            buf.clear();
            tx2.superFrame(buf);
            rx.feed(buf.data(), buf.size());
            if (rx.telemetry(tel, seq)) seq = tel.seq;
            for (const auto& s : tel.services) {
                if (s.shortId == 0 && (s.id & 0xFFFFFFu) == 0x667788) replaced = true;
            }
        }
        CHECK(replaced, "receiver switched to replacement service id on shortId 0");
        DrmTextHistoryView afterReplace;
        CHECK(!rx.textHistory(-1, 0, afterReplace) && afterReplace.current.empty() && afterReplace.previous.empty(),
              "replacement service with text disabled invalidated old service text history");
    }
}

int main() {
    testHistoryContainer();
    testReceiverIntegration();
    if (fails) {
        std::fprintf(stderr, "%d test(s) failed\n", fails);
        return 1;
    }
    std::printf("test_drm_text_history: all passed\n");
    return 0;
}
