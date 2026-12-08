// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The service guide: delivery units laid out as in OMA BCAST SG 5.4.1.3, the delivery descriptor, and the join into programmes.
#include "dect2/atsc3/atsc3_esg.h"
#include "dect2/tv/epg.h"
#include <cstdio>

using namespace dect2;
using namespace dect2::atsc3;

static int failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); failures++; } } while (0)

static void put(std::vector<uint8_t>& o, uint64_t v, int n) { for (int i = n - 1; i >= 0; i--) o.push_back((uint8_t)(v >> (8 * i))); }

struct Frag { uint32_t version; int type; std::string xml; };
static std::vector<uint8_t> sgdu(const std::vector<Frag>& fr) {
    std::vector<uint8_t> head, body;
    put(head, 0, 4); put(head, 0, 2); put(head, fr.size(), 3);
    for (size_t i = 0; i < fr.size(); i++) {
        put(head, i + 1, 4); put(head, fr[i].version, 4); put(head, body.size(), 4);
        body.push_back(0); body.push_back((uint8_t)fr[i].type);
        body.insert(body.end(), fr[i].xml.begin(), fr[i].xml.end());
    }
    head.insert(head.end(), body.begin(), body.end());
    return head;
}

int main() {
    const uint64_t ntp = 3990000000ull;
    const Frag channel{1, 1, "<Service id=\"s1\" globalServiceID=\"urn:x:7\"><Name>Seven</Name></Service>"};
    const Frag numbered{1, 1, "<Service id=\"s2\"><PrivateExt><a:ATSC3ServiceExtension><a:MajorChannelNum>9</a:MajorChannelNum>"
                              "<a:MinorChannelNum>2</a:MinorChannelNum></a:ATSC3ServiceExtension></PrivateExt></Service>"};
    const Frag news{1, 2, "<Content id=\"c1\"><Name xml:lang=\"en\">News</Name><Description>Evening</Description></Content>"};
    auto schedule = [&](const char* id, const char* service, uint64_t start) {
        return Frag{1, 3, "<Schedule id=\"" + std::string(id) + "\"><ServiceReference idRef=\"" + service + "\"/><ContentReference idRef=\"c1\">"
                          "<PresentationWindow startTime=\"" + std::to_string(start) + "\" endTime=\"" + std::to_string(start + 1800) +
                          "\"/></ContentReference></Schedule>"};
    };
    const std::vector<uint8_t> unit = sgdu({channel, numbered, news, schedule("h1", "s1", ntp), schedule("h2", "s2", ntp + 1800)});

    std::vector<SgFragment> got;
    CHECK(parseSgdu(unit.data(), unit.size(), got));
    CHECK(got.size() == 5 && got[2].type == 2 && got[2].xml == news.xml && got[4].transportId == 5);
    for (size_t n = 0; n < 9 + 12 * 5; n++) CHECK(!parseSgdu(unit.data(), n, got));

    EsgStore store;
    CHECK(!store.complete());
    const std::string sgdd = "<ServiceGuideDeliveryDescriptor id=\"d\"><DescriptorEntry><ServiceGuideDeliveryUnit transportObjectID=\"1\">"
                             "<Fragment id=\"s1\" fragmentEncoding=\"0\" fragmentType=\"1\"/><Fragment id=\"c1\" fragmentType=\"2\"/>"
                             "</ServiceGuideDeliveryUnit></DescriptorEntry></ServiceGuideDeliveryDescriptor>";
    CHECK(store.pushObject(std::vector<uint8_t>(sgdd.begin(), sgdd.end())) == 0);
    CHECK(!store.complete());
    CHECK(store.pushObject(gzipStored(unit.data(), unit.size())) == 5);
    CHECK(store.pushObject(unit) == 0);   // the same versions again
    CHECK(store.complete());
    CHECK(store.fragments() == 5);

    std::vector<SltService> slt(2);
    slt[0].serviceId = 11; slt[0].globalId = "urn:x:7";
    slt[1].serviceId = 12; slt[1].majorChannel = 9; slt[1].minorChannel = 2;
    auto ev = store.events(slt);
    CHECK(ev.size() == 2 && ev[11].size() == 1 && ev[12].size() == 1);
    if (ev[11].size() == 1) {
        CHECK(ev[11][0].start == (int64_t)ntp - 2208988800LL);
        CHECK(ev[11][0].duration == 1800 && ev[11][0].title == "News" && ev[11][0].text == "Evening" && ev[11][0].lang == "en");
    }

    Frag changed = news;
    changed.version = 2;
    changed.xml = "<Content id=\"c1\"><Name>Late news</Name></Content>";
    CHECK(store.pushObject(sgdu({changed})) == 1);
    ev = store.events(slt);
    CHECK(!ev[11].empty() && ev[11][0].title == "Late news");
    CHECK(store.pushObject(sgdu({news})) == 0);   // an older version does not come back
    changed.xml = "<Content id=\"c1\" version=\"1\"><Name xml:lang=\"en\">Late news</Name><Name xml:lang=\"es\">Noticias</Name>"
                  "<Description xml:lang=\"en\">Night</Description><Description xml:lang=\"es\">Noche</Description></Content>";
    CHECK(store.pushObject(sgdu({changed})) == 1);   // the same unit number, a higher version in the XML
    CHECK(store.pushObject(sgdu({changed})) == 0);
    ev = store.events(slt);
    CHECK(!ev[11].empty() && ev[11][0].title == "Late news" && ev[11][0].lang == "en");
    epgSetPreferredLanguage("spa");
    ev = store.events(slt);
    CHECK(!ev[11].empty() && ev[11][0].title == "Noticias" && ev[11][0].text == "Noche" && ev[11][0].lang == "es");
    epgSetPreferredLanguage("");
    store.clear();
    CHECK(store.fragments() == 0 && !store.complete());
    return failures ? 1 : 0;
}
