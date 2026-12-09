// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M transmit chain structure: bit budgets add up exactly per profile, framing round trips, and the multilevel mapper decodes
// its own output (noiseless cells, both without and with cancellation of lower levels) for every profile.
#include "dect2/kaalm/generator.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static void budgets() {
    for (ProfileId id : allProfiles()) {
        const BroadcastProfile& p = profileById(id);
        CHECK(p.available && !p.unavailableReason[0], "%s available (no width cap)", p.name);
        const ProfileBudget b = computeBudget(p);
        const OfdmLayout lay(ofdmConfigFor(p));
        CHECK(b.dataCells == lay.dataCellsPerFrame(), "%s data cells", p.name);
        CHECK(b.dataCells + b.pilotCells == (size_t)p.dataSymbols * p.numCarriers, "%s cells + pilots", p.name);
        CHECK(b.frameSamples == (size_t)(p.dataSymbols + 1) * 2304 * p.sampleRate / 48000, "%s frame samples (profile rate %d)", p.name, p.sampleRate);
        CHECK(std::fabs(p.superframeSeconds() - 2.4) < 1e-9 && p.groupsPerSuperframe() == 60, "%s superframe is 2.4 s = 60 groups", p.name);
        // the named rate and the measured thresholds are part of the profile (the app shows them as they are)
        if ((int)p.id <= (int)ProfileId::Narrow1x16) CHECK(p.netKbps > 0 && p.baseThresholdDb > 0 && p.baseThresholdDb < p.fullThresholdDb && p.fullThresholdDb <= 20, "%s thresholds %d / %d", p.name, p.baseThresholdDb, p.fullThresholdDb);
        if (p.variantProfile) {   // width variants: the measured table (profile_measured.inc) gives the thresholds; one level, base == full
            CHECK(p.baseThresholdDb > 0 && p.baseThresholdDb <= p.fullThresholdDb && p.fullThresholdDb <= 30, "%s thresholds %d / %d", p.name, p.baseThresholdDb, p.fullThresholdDb);
            CHECK(p.numLevels == 1 && p.netKbps > 0, "%s one level, rate %d", p.name, p.netKbps);
            CHECK(p.sampleRate >= 48000 && p.sampleRate <= 1536000 && p.sampleRate % 48000 == 0 && ((p.sampleRate / 48000) & (p.sampleRate / 48000 - 1)) == 0 && p.sampleRate == variantSampleRate(p.numCarriers), "%s sample rate %d", p.name, p.sampleRate);
            CHECK((13 + p.numCarriers) * 23.4375 < p.sampleRate * 0.48, "%s fits its sample rate", p.name);
            CHECK(ofdmConfigFor(p).fs / ofdmConfigFor(p).fftSize == 48000.0 / 2048 && ofdmConfigFor(p).cpLen * 8 == ofdmConfigFor(p).fftSize, "%s numerology scales with the rate", p.name);
        }
        if (p.layerCount > 0) {   // the own audio layer table adds up to the rate in the name (per 40 ms group)
            int bytes = 0;
            for (int i = 0; i < p.layerCount; i++) bytes += p.layerBytes[i];
            CHECK(std::fabs(bytes * 8 / 0.040 / 1000 - p.netKbps) < 1.5, "%s layer bytes %d vs %d kbit/s", p.name, bytes, p.netKbps);
        }
        size_t cells = 0;
        for (const auto& s : b.slots) {
            cells += s.cells;
            size_t bitsUsed = 0;
            int axis = 0;
            for (const auto& l : s.levels) {
                CHECK(l.bitsAvail == s.cells * 2 * (size_t)l.axisBits, "%s level bits", p.name);
                CHECK((size_t)l.codewords * l.n + l.fillerBits == l.bitsAvail, "%s codewords + filler == level bits", p.name);
                CHECK(l.fillerBits < (size_t)24 * l.codewords, "%s filler %zu < 24 c", p.name, l.fillerBits);
                CHECK(l.n <= 3072 && l.n == 24 * l.Z && l.Z >= 8, "%s n %d", p.name, l.n);
                CHECK(l.k == l.kb * l.Z && l.infoBytes == (size_t)l.codewords * l.k / 8, "%s info", p.name);
                CHECK(l.axisBitOffset == axis, "%s axis offset", p.name);
                axis += l.axisBits;
                bitsUsed += (size_t)l.codewords * l.n + l.fillerBits;
            }
            CHECK(axis * 2 == p.bitsPerCell(), "%s levels cover the label", p.name);
            CHECK(bitsUsed == s.cells * (size_t)p.bitsPerCell(), "%s all label bits accounted", p.name);
            const SlotPayloadLayout lay2 = slotPayloadLayout(p, s);
            CHECK(lay2.fits, "%s control + audio fit (%zu of %zu bytes)", p.name, lay2.pictureOff, lay2.total);
            for (size_t o : lay2.pictureRecOff) CHECK(o + kPictureRecordBytes <= lay2.total, "%s picture record inside the payload", p.name);
            if (p.id == ProfileId::Layered2x24) {
                // every audio layer and the control block lie entirely inside one level: base layer + control in level 0
                CHECK(lay2.strict, "2x24 layout is level-aligned");
                auto levelOf = [&](size_t off) { size_t a = 0; for (size_t v = 0; v < s.levels.size(); v++) { if (off < a + s.levels[v].infoBytes) return (int)v; a += s.levels[v].infoBytes; } return -1; };
                auto sameLevel = [&](size_t off, size_t len) { return levelOf(off) >= 0 && levelOf(off) == levelOf(off + len - 1); };
                CHECK(sameLevel(0, kControlBytes + lay2.layerLen[0]) && levelOf(0) == 0, "control + base layer in level 0");
                for (int l = 0; l < p.audioLayers; l++) CHECK(sameLevel(lay2.layerOff[l], lay2.layerLen[l]), "audio layer %d inside one level", l);
                CHECK(levelOf(lay2.layerOff[1]) == 1 && levelOf(lay2.layerOff[2]) == 2, "enhancement layers in levels 1 and 2");
                for (size_t o : lay2.pictureRecOff) CHECK(sameLevel(o, kPictureRecordBytes), "picture record inside one level");
            }
            printf("  %-20s slot %d: %zu cells, net %.2f kbit/s, audio %zu B, pictures %zu records (%.2f kbit/s)\n", p.name, s.slot, s.cells,
                   s.netKbps, lay2.audioBytes, lay2.pictureBytes / kPictureRecordBytes, lay2.pictureBytes * 8 / 2.4 / 1000);
        }
        CHECK(cells == b.dataCells, "%s slots partition the cells", p.name);
    }
    // the default layered profile keeps pictures; level 0 at rate 1/2 with the 28 B base layer, net about 24 kbit/s
    const ProfileBudget d = computeBudget(profileById(ProfileId::Layered2x24));
    CHECK(d.slots[0].netKbps > 23.5 && d.slots[0].netKbps < 25.0, "2x24 net %.2f", d.slots[0].netKbps);
    const ProfileBudget s72 = computeBudget(profileById(ProfileId::Stereo1x72));
    CHECK(s72.slots[0].netKbps > 53.5 && s72.slots[0].netKbps < 55.0, "1x54 net %.2f", s72.slots[0].netKbps);
    CHECK(slotPayloadLayout(profileById(ProfileId::Layered2x24), d.slots[0]).pictureBytes >= kPictureRecordBytes, "2x24 has picture room");
}

static void framing() {
    ControlBlock c;
    c.profile = 2; c.slot = 1; c.slots = 2; c.audioLayers = 3; c.audioChannels = 2; c.superframe = 123456; c.utcSeconds = 1780000000;
    c.slotName = "Radio One"; c.callsign = "ABC123"; c.pictureBytes = 528;
    StationMetadata md;
    md.stationName = "Radio One"; md.callsign = "ABC123"; md.nowPlaying = "An Artist - A Rather Long Title That Needs Two Chunks Ok";
    md.bio = std::string(200, 'b'); md.country = "AE"; md.language = "en"; md.alternateFrequenciesHz = {6090000, 7300000};
    const auto chunks = metadataChunks(md);
    MetadataAssembler as;
    for (uint32_t sf = 0; sf < 60; sf++) {
        scheduleMetadata(chunks, sf, c);
        const auto d = c.pack();
        ControlBlock r;
        CHECK(ControlBlock::unpack(d.data(), r), "control unpack sf %u", sf);
        CHECK(r.superframe == 123456 && r.slotName == "Radio One" && r.callsign == "ABC123" && r.pictureBytes == 528 && r.slot == 1, "control fields");
        as.add(r.meta);
        if (sf == 0) { auto bad = d; bad[20] ^= 1; ControlBlock x; CHECK(!ControlBlock::unpack(bad.data(), x), "corrupt control block rejected"); }
    }
    const StationMetadata& m = as.metadata();
    CHECK(m.stationName == md.stationName && m.callsign == md.callsign && m.nowPlaying == md.nowPlaying && m.bio == md.bio &&
              m.country == "AE" && m.language == "en" && m.alternateFrequenciesHz == md.alternateFrequenciesHz,
          "metadata reassembled over 60 superframes");

    Picture pic;
    pic.id = 7; pic.title = "cover"; pic.linkText = "example"; pic.data.resize(700);
    for (size_t i = 0; i < pic.data.size(); i++) pic.data[i] = (uint8_t)(i * 7);
    const auto recs = pictureRecords({pic});
    CHECK(recs.size() == 1 + 3, "picture records %zu", recs.size());
    std::vector<uint8_t> got;
    for (const auto& r : recs) {
        PictureRecord pr;
        CHECK(parsePictureRecord(r.data(), pr) && pr.id == 7, "picture record crc");
        if (pr.index != kPictureInfoIndex) got.insert(got.end(), pr.data.begin(), pr.data.end());
    }
    got.resize(700);
    CHECK(got == pic.data, "picture bytes reassembled");
    auto bad = recs[1];
    bad[10] ^= 1;
    PictureRecord pr;
    CHECK(!parsePictureRecord(bad.data(), pr), "corrupt picture record rejected");

    const BroadcastProfile& p = profileById(ProfileId::Layered2x24);
    const ProfileInfo pi = profileInfo(codecConfigFor(p, 2));
    std::vector<std::vector<Packet>> groups(60, std::vector<Packet>(p.audioLayers));
    for (int g = 0; g < 60; g++)
        for (int l = 0; l < p.audioLayers; l++) groups[g][l].assign(pi.layerBytes[l], (uint8_t)(g * 3 + l));
    const auto a = packAudio(groups, p.audioLayers);
    std::vector<std::vector<Packet>> back;
    unpackAudio(a.data(), a.size(), pi, p.audioLayers, 60, back);
    CHECK(back == groups, "audio pack round trip");
    CHECK(slotPayloadLayout(p, computeBudget(p).slots[0]).audioBytes == a.size(), "audio bytes match layout");
}

static void mapperRoundTrip() {
    for (ProfileId id : allProfiles()) {
        const BroadcastProfile& p = profileById(id);
        if (!p.available) continue;
        const OfdmLayout lay(ofdmConfigFor(p));
        const int bps = p.bitsPerCell();
        std::vector<uint8_t> frameBits(lay.bitsPerFrame(), 0);
        std::vector<std::vector<std::vector<uint8_t>>> info(p.slots);
        std::vector<std::unique_ptr<MultilevelMapper>> maps;
        uint32_t seed = 12345 + (uint32_t)id;
        for (int s = 0; s < p.slots; s++) {
            maps.emplace_back(new MultilevelMapper(p, s));
            for (const auto& lp : maps[s]->levels()) {
                std::vector<uint8_t> v(lp.infoBytes);
                for (auto& b : v) { seed = seed * 1664525u + 1013904223u; b = (uint8_t)(seed >> 24); }
                info[s].push_back(v);
            }
            maps[s]->encode(info[s], frameBits);
        }
        // channel: cells at the modem's mapping, small noise
        std::vector<cf> cells(lay.dataCellsPerFrame());
        std::vector<float> llr(frameBits.size());
        uint64_t rs = 99;
        const float nv = 0.002f;
        for (size_t j = 0; j < cells.size(); j++) {
            cf y = qamMap(&frameBits[j * bps], bps);
            rs = rs * 6364136223846793005ull + 1442695040888963407ull;
            const float a = ((float)((rs >> 33) & 0xFFFF) / 65535.f - 0.5f) * 0.05f, b = ((float)((rs >> 17) & 0xFFFF) / 65535.f - 0.5f) * 0.05f;
            y += cf(a, b);
            cells[j] = y;
            qamDemap(y, nv, bps, &llr[j * bps]);
        }
        for (int s = 0; s < p.slots; s++) {
            std::vector<std::vector<uint8_t>> lower;
            for (size_t l = 0; l < maps[s]->levels().size(); l++) {
                auto d0 = maps[s]->decodeLevel((int)l, maps[s]->levelLlrFromFrame((int)l, llr));
                CHECK(d0.allOk() && d0.infoBytes == info[s][l], "%s slot %d level %zu plain decode (%d/%d)", p.name, s, l, d0.codewordsOk, d0.codewords);
                auto d1 = maps[s]->decodeLevel((int)l, maps[s]->demapLevelSic((int)l, cells, nv, lower));
                CHECK(d1.allOk() && d1.infoBytes == info[s][l], "%s slot %d level %zu SIC decode (%d/%d)", p.name, s, l, d1.codewordsOk, d1.codewords);
                CHECK(d1.hardBits == maps[s]->levelBits((int)l, info[s][l]), "%s hard bits equal re-encoded level", p.name);
                lower.push_back(d1.hardBits);
            }
        }
    }
}

int main() {
    budgets();
    framing();
    mapperRoundTrip();
    printf(g_fail ? "FAILED (%d)\n" : "ok\n", g_fail);
    return g_fail ? 1 : 0;
}
