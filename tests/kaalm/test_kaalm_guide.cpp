// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M song guide (guide.h): generator -> control block -> GuideAssembler. The clock and the list of upcoming titles round trip,
// the list builds within a bounded number of superframes and follows a track change, damaged or mixed chunks are ignored, and a
// receiver that does not know the guide items is not disturbed.
#include "dect2/kaalm/generator.h"
#include <cmath>
#include <cstdio>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

// nine tracks: counter 1 is 30 s in and 100 s long, counter 2 starts at 70 s (superframe 30), the rest follow
static GuideSchedule schedule() {
    GuideSchedule s;
    s.trackCount = 24;
    const char* titles[] = {"Opening Theme", "Morning Light", "Harbour Lights - Live", "Slow Train", "Blue Hour", "Paper Boats",
                            "Night Shift", "Coming Home", "Last Waltz", "Extra Track"};
    double start = -30;
    const int dur[] = {100, 90, 200, 180, 210, 150, 160, 170, 190, 120};
    for (int i = 0; i < 10; i++) {
        GuideTrack t;
        t.counter = (uint16_t)(i + 1); t.title = titles[i]; t.durationSec = (uint16_t)dur[i]; t.startSec = start;
        start += dur[i];
        s.tracks.push_back(t);
    }
    return s;
}

static void viaGenerator() {
    Generator g;
    g.setProfile(ProfileId::Layered2x24);
    SlotInput in;
    in.channels = 1; in.name = "Test FM"; in.callsign = "T1";
    in.pcm.assign((size_t)48000 * 120, 0.f);   // 50 superframes of silence
    g.setSlot(0, in);
    g.setSlot(1, in);
    StationMetadata md; md.stationName = "Test FM"; md.nowPlaying = "Opening Theme"; md.bio = std::string(120, 'b');
    g.setMetadata(md);
    g.setSlotGuide(0, schedule());   // slot 1 has none
    GuideAssembler a, none;
    int built = -1, changed = -1;
    for (int sf = 0; sf < 50; sf++) {
        const auto pay = joinLevels(g.slotLevelBytes(0, sf));
        ControlBlock cb;
        CHECK(ControlBlock::unpack(pay.data(), cb), "control block of superframe %d", sf);
        if (cb.meta.len > 0) a.add(cb.meta, cb.superframe);
        const auto pay1 = joinLevels(g.slotLevelBytes(1, sf));
        ControlBlock cb1;
        CHECK(ControlBlock::unpack(pay1.data(), cb1), "control block of slot 1");
        if (cb1.meta.len > 0) none.add(cb1.meta, cb1.superframe);
        const GuideView v = a.view(cb.superframe);
        if (sf == 2) {
            CHECK(v.valid && v.counter == 1 && v.trackCount == 24 && v.trackIndex == 1 && v.durationSec == 100, "clock at superframe 2");
            CHECK(std::fabs(v.elapsedSec - 35) < 0.51, "elapsed %.2f at the clock (35 s)", v.elapsedSec);
        }
        if (v.valid && sf >= 3) {
            // the clock runs on between its chunks: 30 s in at superframe 0
            const double want = std::min(100.0, 30 + sf * 2.4);
            if (v.counter == 1) CHECK(std::fabs(v.elapsedSec - want) < 1.6, "sf %d elapsed %.2f want %.2f", sf, v.elapsedSec, want);
        }
        if (built < 0 && v.counter == 1 && v.upcoming.size() == 8) built = sf;
        if (changed < 0 && v.counter == 2 && v.upcoming.size() == 8 && v.upcoming[0].counter == 3 && v.upcoming[7].counter == 10) changed = sf;
    }
    CHECK(built >= 0 && built <= 24, "list of 8 built at superframe %d (<= 24)", built);
    CHECK(changed >= 30 && changed <= 49, "list follows the track change by superframe %d", changed);
    const GuideView v = a.view(49);
    CHECK(v.counter == 2 && v.trackIndex == 2 && v.upcoming.size() == 8 && v.upcoming[0].title == "Harbour Lights - Live" && v.upcoming[0].durationSec == 200 &&
              v.upcoming[1].title == "Slow Train" && v.upcoming[7].title == "Extra Track",
          "titles and lengths of the upcoming tracks");
    CHECK(!none.view(49).valid, "a slot without a guide shows none");
}

static void damaged() {
    const GuideSchedule s = schedule();
    const auto ch = guideChunks(s, 0, GuideSettings(), 32);
    CHECK(ch.size() >= 10, "chunks %zu", ch.size());
    // damaged entry chunk (title byte flipped, the chunk itself is still well formed): the CRC of the entry rejects it
    GuideAssembler a;
    for (auto c : ch) {
        if (c.item != (MetaItem)kGuideNowItem && c.offset == 0) c.data[5] ^= 0x20;
        a.add(c, 1);
    }
    GuideView v = a.view(1);
    CHECK(v.valid && v.upcoming.empty(), "damaged entries are ignored (%zu shown)", v.upcoming.size());
    // a long title in two chunks, the second chunk of another version: no mixed title is shown
    GuideSchedule s1 = s, s2 = s;
    s1.tracks[1].title = std::string(40, 'a');
    s2.tracks[1].title = std::string(40, 'b');
    const auto c1 = guideChunks(s1, 0, GuideSettings(), 32), c2 = guideChunks(s2, 0, GuideSettings(), 32);
    GuideAssembler m;
    for (const auto& c : c1) if (c.item == (MetaItem)kGuideNowItem || (int)c.item == kGuideEntryItem0 + 2) { if (c.offset == 0) m.add(c, 1); }
    for (const auto& c : c2) if ((int)c.item == kGuideEntryItem0 + 2 && c.offset > 0) m.add(c, 1);
    bool mixed = false;
    for (const auto& e : m.view(1).upcoming) mixed = mixed || (e.counter == 2 && e.title.find('a') != std::string::npos && e.title.find('b') != std::string::npos);
    CHECK(!mixed, "no title made of two versions");
    // then the whole of version 2 arrives: shown
    for (const auto& c : c2) if ((int)c.item == kGuideEntryItem0 + 2) m.add(c, 2);
    bool got = false;
    for (const auto& e : m.view(2).upcoming) got = got || (e.counter == 2 && e.title == std::string(40, 'b'));
    CHECK(got, "the complete new version replaces it");
    // nonsense chunks never crash or show anything
    GuideAssembler z;
    MetaChunk bad;
    bad.item = (MetaItem)kGuideNowItem; bad.total = 3; bad.len = 3;
    z.add(bad, 0);
    bad.item = (MetaItem)9; bad.total = 4; bad.len = 4;
    z.add(bad, 0);
    CHECK(!z.view(0).valid, "nonsense is ignored");
}

static void oldReceiverAndCompact() {
    // MetadataAssembler (what a receiver without the guide runs) skips the guide items
    StationMetadata md; md.stationName = "Radio"; md.nowPlaying = "Song";
    MetadataAssembler as;
    for (const auto& c : metadataChunks(md)) as.add(c);
    const auto before = as.metadata();
    for (const auto& c : guideChunks(schedule(), 10, GuideSettings(), 32)) as.add(c);
    CHECK(as.metadata().stationName == before.stationName && as.metadata().nowPlaying == "Song" && as.metadata().bio.empty(), "old receiver ignores the guide items");

    // the narrow ladder: 8-byte chunks, 3 titles of 16 characters, the guide on superframes 3 and 7 of every 8
    const BroadcastProfile& p = profileById(ProfileId::Audio1x8);
    const GuideSettings gs = guideSettingsFor(p);
    CHECK(gs.maxUpcoming == 3 && gs.maxTitle == 16, "narrow settings");
    GuideSchedule longTrack = schedule();   // no track change during the 80 superframes
    longTrack.tracks[0].durationSec = 1000;
    for (size_t i = 1; i < longTrack.tracks.size(); i++) longTrack.tracks[i].startSec += 900;
    GuideAssembler a;
    int built = -1;
    StationMetadata nm; nm.stationName = "Narrow"; nm.nowPlaying = "A Song";
    const auto base = metadataChunks(nm, 8);
    for (uint32_t sf = 0; sf < 80; sf++) {
        ControlBlock cb;
        cb.profile = (uint8_t)p.id; cb.superframe = sf;
        scheduleMetadataCompact(base, sf, cb, guideChunks(longTrack, sf * 2.4, gs, 8));
        const auto d = cb.packCompact();
        ControlBlock r;
        CHECK(ControlBlock::unpackCompact(d.data(), r), "compact control block");
        if (r.meta.len > 0) a.add(r.meta, r.superframe);
        const GuideView v = a.view(sf);
        if (built < 0 && v.valid && v.counter == 1 && v.upcoming.size() == 3) built = (int)sf;
    }
    CHECK(built >= 0 && built <= 41, "narrow guide with 3 titles built at superframe %d (<= 41)", built);
    const GuideView v = a.view(79);
    CHECK(v.upcoming.size() <= 3 && !v.upcoming.empty() && v.upcoming[0].title.size() <= 16, "narrow titles cut at 16");
    // the now-playing text still gets through beside the guide
    bool np = false;
    MetadataAssembler mm;
    for (uint32_t sf = 0; sf < 80; sf++) {
        ControlBlock cb; cb.superframe = sf;
        scheduleMetadataCompact(base, sf, cb, guideChunks(longTrack, sf * 2.4, gs, 8));
        if (cb.meta.len > 0) mm.add(cb.meta);
    }
    np = mm.metadata().nowPlaying == "A Song" && mm.metadata().stationName == "Narrow";
    CHECK(np, "name and now playing arrive beside the narrow guide");
}

int main() {
    viaGenerator();
    damaged();
    oldReceiverAndCompact();
    if (g_fail == 0) printf("kaalm guide: ok\n");
    return g_fail ? 1 : 0;
}
