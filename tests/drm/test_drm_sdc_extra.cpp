// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM SDC data entities 2, 3, 4, 6, 7, 14 from hand-built fields (written with the encoder's sdcPutEntity), and that they go through sdcParse.
#include "dect2/drm/drm_msg.h"
#include "dect2/drm/drm_tel.h"
#include "dect2/drm/drm_afs.h"
#include <cstring>
#include <cstdio>
using namespace dect2::drm;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)
// An audio service can announce EPG and Journaline in different SDC blocks.
static void testAnnouncedApps() {
    SdcInfo sd;
    sd.audio[0].present = true;
    auto signal = [&](int packetId, int type, int domain = kAppDomainDab) {
        SdcApp a;
        a.present = a.packet = a.dataUnit = true;
        a.streamId = 1; a.packetId = packetId; a.packetLen = 45; a.domain = domain;
        a.appData = {static_cast<uint8_t>(type >> 8), static_cast<uint8_t>(type)};
        std::vector<uint8_t> field;
        sdcPutEntity(field, 5, 0, sdcEntityApp(a));
        CHECK(sdcParse(field.data(), (int)field.size(), sd) == 1, "application information");
    };
    signal(0, 0x007, kAppDomainDrm);
    signal(1, 0x5e0);
    CHECK(!dect2::drmAnnouncedApps(sd).any(), "wrong domain or unknown type");
    signal(0, 0x44A);
    signal(1, 0x007);
    auto apps = dect2::drmAnnouncedApps(sd);
    CHECK(apps.epg && apps.journaline && !apps.slides, "applications sharing an audio short id");
    signal(2, 0x002);
    signal(3, 0x003);
    apps = dect2::drmAnnouncedApps(sd);
    CHECK(apps.slides && apps.website && !apps.tpeg, "MOT applications");
    signal(3, 0x004);
    apps = dect2::drmAnnouncedApps(sd);
    CHECK(apps.tpeg && !apps.website, "replaced packet application");
    CHECK(!dect2::drmAnnouncedApps(SdcInfo()).any(), "no stale indicators");
}

int main() {
    testAnnouncedApps();
    std::vector<uint8_t> f;
    sdcPutEntity(f, 4, 0, {0x30, 0xD0 >> 0, 0x40, 0x00, 0x3C});                 // schedule 3: day code, start and duration
    sdcPutEntity(f, 7, 0, {0x20, 0x31, 0x08, 0x80 | 10, 20, 45, 46});           // region 2 at 49 N, 17 E, extents 10, 20, CIRAF 45 46
    sdcPutEntity(f, 6, 0, {0xA0, 0x40 | 0x2 << 4, 0x7C, 0x03 << 0});            // announcements
    sdcPutEntity(f, 14, 0, {0x10, 20, 60, 100});                                // packet FEC: stream 0, R 20, C 60, length 100
    sdcPutEntity(f, 2, 0, {0x60, 0x12, 0x34});                                  // CA, short id 1, audio
    sdcPutEntity(f, 3, 0, {0xB0, 0x50, 0x55, 0x1E, 0xA0});                            // sync + flags: region / schedule 5/5, 7840 kHz
    sdcPutEntity(f, 1, 0, {0x00, 'H', 'i'});
    SdcInfo in; int n = sdcParse(f.data(), (int)f.size(), in);
    const auto& e = in.extra;
    CHECK(n >= 7, "entities %d", n);
    CHECK(e.schedules.size() == 1 && e.schedules[0].id == 3 && e.schedules[0].dayCode == (0xD0 >> 1) && e.schedules[0].durationMin == 60, "schedule %zu", e.schedules.size());
    CHECK(e.regions.size() == 1 && e.regions[0].id == 2 && e.regions[0].latDeg == 49 && e.regions[0].lonDeg == 17 && e.regions[0].latExt == 10 && e.regions[0].lonExt == 20 && e.regions[0].ciraf.size() == 2, "region lat %d lon %d", e.regions.empty() ? 0 : e.regions[0].latDeg, e.regions.empty() ? 0 : e.regions[0].lonDeg);
    CHECK(e.announcements.size() == 1 && e.announcements[0].shortFlags == 0xA, "announcement");
    CHECK(e.packetFec.size() == 1 && e.packetFec[0].r == 20 && e.packetFec[0].c == 60 && e.packetFec[0].packetLen == 100, "fec");
    CHECK(e.ca.size() == 1 && e.ca[0].shortId == 1 && e.ca[0].audio && e.ca[0].info.size() == 2, "ca");
    CHECK(e.altFreq.size() == 1 && e.altFreq[0].shortFlags == 5 && e.altFreq[0].region == 5 && e.altFreq[0].schedule == 5 && !e.altFreq[0].freqKhz.empty() && e.altFreq[0].freqKhz[0] == 0x1EA0, "alt freq");
    { std::vector<uint8_t> g; sdcPutEntity(g, 4, 1, {0x30, 0, 0, 0, 0}); SdcExtra x; sdcParseExtra(g.data(), (int)g.size(), x); CHECK(x.schedules.empty(), "next-version entities are not current"); }
    {   // a two-slot schedule: both slots in SdcExtra and in the AFS list
        std::vector<uint8_t> g;
        sdcPutEntity(g, 4, 0, {0x30, 0x80, 0x40, 0x00, 0x3C, 0x00, 0x80, 0x00, 0x1E});
        SdcExtra x; sdcParseExtra(g.data(), (int)g.size(), x);
        CHECK(x.schedules.size() == 2 && x.schedules[1].durationMin == 30 && x.schedules[0].durationMin == 60, "two slots %zu", x.schedules.size());
        dect2::DrmAfs af; af.feed(g.data(), (int)g.size());
        CHECK(af.schedules().size() == 2, "afs two slots %zu", af.schedules().size());
    }
    {   // unknown entity types are listed, not dropped (and not accumulated over parses)
        std::vector<uint8_t> g;
        sdcPutEntity(g, 10, 0, {0x10, 0xAA, 0xBB});
        sdcPutEntity(g, 15, 0, {0x00, 0x01});
        SdcInfo in; sdcParse(g.data(), (int)g.size(), in); sdcParse(g.data(), (int)g.size(), in);
        CHECK(in.extra.others.size() == 2 && in.extra.others[0].type == 10 && in.extra.others[0].bytes.size() == 2 && in.extra.others[1].type == 15, "others %zu", in.extra.others.size());
        CHECK(in.otherTypes.size() == 2, "otherTypes does not grow: %zu", in.otherTypes.size());
        dect2::DrmTelemetry t; dect2::drmApplySignalling(t, FacInfo(), in);
        CHECK(t.unknownEntities.size() == 2 && t.unknownEntities[0].find("entity type 10, 2 bytes") == 0, "telemetry list");
    }
    {   // alarm: FAC descriptor 30 and SDC 6 with the alarm bit switched on
        FacInfo fac; fac.svc[0].descriptor = 30;
        SdcInfo none; dect2::DrmTelemetry t; dect2::drmApplySignalling(t, fac, none);
        CHECK(t.alarm, "FAC descriptor 30 is an alarm");
        FacInfo quiet; std::vector<uint8_t> g; sdcPutEntity(g, 6, 0, {0xA0, 0x40 | 0x2 << 4, 0x7C, 0x08});   // switching = b3 (warning/alarm)
        SdcInfo in; sdcParse(g.data(), (int)g.size(), in);
        dect2::DrmTelemetry u; dect2::drmApplySignalling(u, quiet, in);
        std::vector<uint8_t> g2; sdcPutEntity(g2, 6, 0, {0xA0, 0x40 | 0x2 << 4, 0x7C, 0x11});   // b0 travel + b4 alarm test: not an alarm
        SdcInfo in2; sdcParse(g2.data(), (int)g2.size(), in2);
        dect2::DrmTelemetry v; dect2::drmApplySignalling(v, quiet, in2);
        CHECK(!v.alarm && v.announcements.size() == 2 && v.announcements[0] == "travel" && v.announcements[1] == "warning/alarm test", "SDC 6 travel + test, %zu names", v.announcements.size());
        CHECK(u.alarm && !u.announcements.empty() && u.announcements[0] == "warning/alarm", "SDC 6 alarm, %zu names", u.announcements.size());
    }
    {   // a Chinese label and text message: kept whole, control codes dropped, no U+FFFD
        const std::string zh = "\xE4\xB8\xAD\xE5\x9B\xBD\xE5\x9B\xBD\xE9\x99\x85\xE5\xB9\xBF\xE6\x92\xAD";
        std::vector<uint8_t> g; sdcPutEntity(g, 1, 0, sdcEntityLabel(0, zh + "\x1F" + "\x0B" + "AB"));
        SdcInfo in; sdcParse(g.data(), (int)g.size(), in);
        CHECK(in.label[0].text == zh + " AB" || in.label[0].text == zh + "AB", "label '%s'", in.label[0].text.c_str());
        CHECK(in.label[0].text.find("\xEF\xBF\xBD") == std::string::npos && in.label[0].text.find('\x1F') == std::string::npos, "label clean");
        TextEncoder enc; enc.set(zh + zh + zh); TextDecoder dec;
        for (int i = 0; i < 200; i++) { uint8_t u[4]; enc.next(u); dec.feed(u); }
        CHECK(dec.text() == zh + zh + zh, "chinese text message '%s'", dec.text().c_str());
    }
    printf(fails ? "drm sdc extra FAILED\n" : "drm sdc extra passed\n");
    return fails ? 1 : 0;
}
