// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The panel JSON read back (dect2/results/web_import.h, 5.4): what a desktop app on an OnAir server does with the server's results.
//  1. every standard: export -> import -> export gives the same text (the reader takes back everything the writer writes);
//  2. values come back: ADS-B rows, text, a 64-bit counter, NaN (null), the top block (the TV modes' own members);
//  3. pictures: the exporter's PNG decodes back to its pixels; the JSON parser refuses broken text.
#include "dect2/results/web_import.h"
#include "dect2/results/web_schema.h"
#include "dect2/t2/t2rx.h"
#include "../common/test_util.h"
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

using namespace dect2;

static std::string full(const RxTelemetry& rx) {
    std::string s;
    webschema::panelJsonFull(rx, s, 8u << 20);
    return s;
}

int main() {
    {   // 1. the fixed point, for every standard with a block
        const std::vector<int> stds = webschema::schemaStandards();
        CHECK(stds.size() >= 100, "standards: %zu", stds.size());
        int same = 0;
        for (int sd : stds) {
            RxTelemetry t;
            t.standard = sd;
            const std::string a = full(t);
            RxTelemetry b;
            CHECK(webimport::panelImport(a, b), "standard %d imports", sd);
            const std::string c = full(b);
            if (a == c) same++;
            else {
                size_t i = 0;
                while (i < a.size() && i < c.size() && a[i] == c[i]) i++;
                const size_t from = i > 60 ? i - 60 : 0;
                CHECK(false, "standard %d differs at %zu: ...%.120s | ...%.120s", sd, i, a.c_str() + from, c.c_str() + from);
            }
        }
        CHECK(same == (int)stds.size(), "%d of %zu standards round trip", same, stds.size());
    }
    {   // 2. values: ADS-B rows, text, a counter over 2^53, NaN, the top block
        RxTelemetry t;
        t.standard = 12;
        t.blocksOk = (1ull << 60) + 3;
        t.cfoHz = std::nan("");
        t.adsb.aircraft.resize(2);
        t.adsb.aircraft[0].icao = 0x4CA123;
        t.adsb.aircraft[0].callsign = "RYR12AB \"x\" \xC3\xA9";   // quotes and UTF-8 survive the escaping
        t.adsb.aircraft[0].lat = 54.7;
        t.adsb.aircraft[0].lon = -25.25;
        t.adsb.aircraft[0].hasAlt = true;
        t.adsb.aircraft[0].altFt = -1200;
        t.adsb.aircraft[1].icao = 0x1000001;
        RxTelemetry b;
        CHECK(webimport::panelImport(full(t), b), "check failed");
        CHECK(b.standard == 12 && b.adsb.aircraft.size() == 2, "check failed");
        CHECK(b.adsb.aircraft[0].icao == 0x4CA123u && b.adsb.aircraft[1].icao == 0x1000001u, "check failed");
        CHECK(b.adsb.aircraft[0].callsign == t.adsb.aircraft[0].callsign, "text: %s", b.adsb.aircraft[0].callsign.c_str());
        CHECK(b.adsb.aircraft[0].lat == 54.7 && b.adsb.aircraft[0].lon == -25.25, "check failed");
        CHECK(b.adsb.aircraft[0].hasAlt && b.adsb.aircraft[0].altFt == -1200, "check failed");
        CHECK(b.blocksOk == (1ull << 60) + 3, "64-bit counter: %llu", (unsigned long long)b.blocksOk);
        CHECK(std::isnan(b.cfoHz), "null reads back as NaN");
        // a server without the top block: the common block's counters still come through
        std::string old;
        webschema::panelJson(t, old);
        RxTelemetry c;
        CHECK(webimport::panelImport(old, c) && c.standard == 12 && c.adsb.aircraft.size() == 2 && c.blocksOk == t.blocksOk, "check failed");
        // a later report replaces the earlier one completely
        t.adsb.aircraft.resize(1);
        CHECK(webimport::panelImport(full(t), b) && b.adsb.aircraft.size() == 1, "check failed");
    }
    {   // a list handed out as shared_ptr<const ...>: a pager's pages (the desktop app showed the server's counters and no page)
        RxTelemetry t;
        t.standard = 24;
        t.pager.messagesTotal = 2;
        auto pages = std::make_shared<std::vector<PagerMessage>>(2);
        (*pages)[0].serial = 7; (*pages)[0].address = 1234567; (*pages)[0].function = 3; (*pages)[0].text = "Einsatz \"B2\" Z\xC3\xBCrich";
        (*pages)[1].serial = 6; (*pages)[1].flex = true; (*pages)[1].address = 42;
        t.pager.messages = pages;
        RxTelemetry b;
        CHECK(webimport::panelImport(full(t), b) && b.standard == 24 && b.pager.messagesTotal == 2, "check failed");
        CHECK(b.pager.messages && b.pager.messages->size() == 2, "the pages are read: %zu", b.pager.messages ? b.pager.messages->size() : (size_t)0);
        if (b.pager.messages && b.pager.messages->size() == 2) {
            const PagerMessage& m = (*b.pager.messages)[0];
            CHECK(m.serial == 7 && m.address == 1234567u && m.function == 3 && m.text == (*pages)[0].text, "page: %s", m.text.c_str());
            CHECK((*b.pager.messages)[1].flex && (*b.pager.messages)[1].address == 42u, "check failed");
        }
        t.pager.messages.reset();   // none: null on the wire, null here
        CHECK(webimport::panelImport(full(t), b) && !b.pager.messages, "check failed");
    }
    {   // a list kept oldest first and longer than the cap: its newest rows go (FT8's 1000 decodes: the first 200 were ten minutes old)
        RxTelemetry t;
        t.standard = 26;
        t.hfdig.ftx.nowUtc = 1797891523.25;
        t.hfdig.ftx.decodes.resize(300);
        for (size_t i = 0; i < 300; i++) { t.hfdig.ftx.decodes[i].slotUtc = 1797890000.0 + 15.0 * (double)i; t.hfdig.ftx.decodes[i].msg = "CQ T" + std::to_string(i); }
        RxTelemetry b;
        CHECK(webimport::panelImport(full(t), b) && b.standard == 26, "check failed");
        CHECK(b.hfdig.ftx.decodes.size() == 200, "the cap holds: %zu", b.hfdig.ftx.decodes.size());
        if (b.hfdig.ftx.decodes.size() == 200) {
            CHECK(b.hfdig.ftx.decodes.back().msg == "CQ T299" && b.hfdig.ftx.decodes.front().msg == "CQ T100", "the newest rows: %s .. %s", b.hfdig.ftx.decodes.front().msg.c_str(), b.hfdig.ftx.decodes.back().msg.c_str());
            CHECK(b.hfdig.ftx.decodes.back().slotUtc == t.hfdig.ftx.decodes.back().slotUtc, "check failed");
        }
        CHECK(std::fabs(b.hfdig.ftx.nowUtc - t.hfdig.ftx.nowUtc) < 0.01, "the slot clock keeps its seconds: %.2f", b.hfdig.ftx.nowUtc);
    }
    {   // a list of lists: every inner list goes out whole (the writer once took the row number from the inner loop: 1, 5, 9)
        RxTelemetry t;
        t.blockMap = {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}};
        const std::string s = full(t);
        CHECK(s.find("\"blockMap\":[[1,2,3],[4,5,6],[7,8,9]]") != std::string::npos, "the inner lists");
        RxTelemetry b;
        CHECK(webimport::panelImport(s, b) && b.blockMap == t.blockMap, "and back");
    }
    {   // 3. pictures and the parser
        uint8_t g[15];
        for (int i = 0; i < 15; i++) g[i] = (uint8_t)(i * 17);
        std::string s;
        webschema::detail::vimage(s, g, 15, 5, 3);
        CHECK(s.size() > 2 && s.front() == '"', "check failed");
        std::vector<uint8_t> px;
        int w = 0, h = 0;
        CHECK(webimport::decodeImageUrl(s.substr(1, s.size() - 2), px, w, h) && w == 5 && h == 3 && px.size() == 15 && memcmp(px.data(), g, 15) == 0, "grey picture");
        uint8_t rgb[24];
        for (int i = 0; i < 24; i++) rgb[i] = (uint8_t)(255 - i * 9);
        s.clear();
        webschema::detail::vimage(s, rgb, 24, 4, 2);
        CHECK(webimport::decodeImageUrl(s.substr(1, s.size() - 2), px, w, h) && w == 4 && h == 2 && px.size() == 24 && memcmp(px.data(), rgb, 24) == 0, "RGB picture");
        CHECK(!webimport::decodeImageUrl("data:image/png;base64,AAAA", px, w, h), "check failed");
        CHECK(!webimport::decodeImageUrl("data:image/jpeg;base64,AAAA", px, w, h), "check failed");
        webimport::JN j;
        CHECK(webimport::parse("{\"a\":[1,-2.5e3,true,null,\"\\u00e9\\ud83d\\ude00\"]}", j) && j.get("a") && j.get("a")->a.size() == 5, "check failed");
        CHECK(j.get("a")->a[1].num == -2500 && j.get("a")->a[4].str == "\xC3\xA9\xF0\x9F\x98\x80", "check failed");
        CHECK(!webimport::parse("{\"a\":1", j) && !webimport::parse("[1,]", j) && !webimport::parse("{\"a\":1} x", j) && !webimport::parse("", j), "check failed");
        CHECK(!webimport::parse(std::string(100, '[') + std::string(100, ']'), j), "nesting is limited");
        RxTelemetry r;
        CHECK(!webimport::panelImport("[]", r) && !webimport::panelImport("{\"fields\":{}}", r), "check failed");
    }
    return testSummary("web_import");
}
