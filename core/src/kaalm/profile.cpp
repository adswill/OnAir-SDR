// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/framing.h"
#include "dect2/kaalm/multilevel.h"
#include "dect2/kaalm/profile.h"
#include <stdexcept>

namespace dect2::kaalm {

namespace {
BroadcastProfile make(ProfileId id, const char* name, int K, int slots, int nl, LevelSpec a, LevelSpec b, LevelSpec c, int layers,
                      kaalm::Profile codec, int rate) {
    BroadcastProfile p;
    p.id = id; p.name = name; p.numCarriers = K; p.slots = slots; p.numLevels = nl;
    p.levels[0] = a; p.levels[1] = b; p.levels[2] = c;
    p.audioLayers = layers; p.codec = codec; p.internalRate = rate;
    return p;
}
BroadcastProfile withBase28(BroadcastProfile p, int total) { p.baseTotalBytes = total; return p; }
// Narrow mono audio profile: one slot, three QPSK levels, layer sizes from the level capacities (see ProfileId::Audio1x12).
BroadcastProfile narrowAudio(ProfileId id, const char* name, int K, LevelSpec a, LevelSpec b, LevelSpec c, int bandLimit, int h0, int h1, int h2) {
    BroadcastProfile p = make(id, name, K, 1, 3, a, b, c, 3, kaalm::Profile::Std, 24000);
    p.autoLayers = true; p.bandLimit = bandLimit;
    p.layerHiBand[0] = h0; p.layerHiBand[1] = h1; p.layerHiBand[2] = h2;
    return p;
}
const std::vector<BroadcastProfile>& table() {
    static const std::vector<BroadcastProfile> t = {
        withBase28(make(ProfileId::Layered2x24, "2x24 layered", 800, 2, 3, {1, 12}, {1, 11}, {1, 18}, 3, kaalm::Profile::Std, 32000), 96),
        make(ProfileId::Strong2x32, "2x32 strong signal", 800, 2, 3, {1, 16}, {1, 19}, {1, 21}, 4, kaalm::Profile::Std, 32000),
        make(ProfileId::Stereo1x72, "1x72 stereo", 800, 1, 1, {3, 21}, {0, 0}, {0, 0}, 6, kaalm::Profile::Hi, 32000),
        make(ProfileId::Narrow1x32, "1x32 at 10 kHz", 400, 1, 3, {1, 16}, {1, 19}, {1, 21}, 4, kaalm::Profile::Std, 32000),
        make(ProfileId::Narrow1x16, "1x16 at 5 kHz", 200, 1, 3, {1, 17}, {1, 19}, {1, 21}, 2, kaalm::Profile::Std, 24000),
        make(ProfileId::Ssb1x6, "1x6.5 at 2.7 kHz", 96, 1, 3, {1, 12}, {1, 14}, {1, 19}, 0, kaalm::Profile::Std, 24000),
        narrowAudio(ProfileId::Audio1x12, "1x12 audio at 4 kHz", 170, {1, 8}, {1, 14}, {1, 19}, 22, 14, 18, 22),
        narrowAudio(ProfileId::Audio1x8, "1x8 audio at 2.7 kHz", 115, {1, 10}, {1, 14}, {1, 19}, 20, 12, 16, 20),
        narrowAudio(ProfileId::Audio1x6, "1x6 audio at 2 kHz", 85, {1, 12}, {1, 16}, {1, 20}, 16, 10, 13, 16),
        narrowAudio(ProfileId::Audio1x4, "1x4 audio at 1.5 kHz", 64, {1, 10}, {1, 17}, {1, 20}, 14, 8, 11, 14),
        narrowAudio(ProfileId::Audio1x2, "1x2 audio at 1 kHz", 43, {1, 12}, {1, 17}, {1, 20}, 12, 8, 10, 12),
    };
    return t;
}
}  // namespace

const BroadcastProfile& profileById(ProfileId id) {
    for (const auto& p : table()) if (p.id == id) return p;
    throw std::invalid_argument("kaalm: unknown profile");
}
const std::vector<ProfileId>& allProfiles() {
    static const std::vector<ProfileId> v = [] { std::vector<ProfileId> r; for (const auto& p : table()) r.push_back(p.id); return r; }();
    return v;
}

OfdmConfig ofdmConfigFor(const BroadcastProfile& p) {
    OfdmConfig c;
    c.fftSize = 2048;
    c.cpLen = 256;
    c.numCarriers = p.numCarriers;
    const double df = c.fs / c.fftSize;
    c.centerHz = (13 + 0.5 * p.numCarriers) * df;
    c.bitsPerCell = p.bitsPerCell();
    c.nSymbols = p.dataSymbols;
    c.pilotDx = p.pilotDx;
    c.pilotDy = p.pilotDy;
    c.contSpacing = 0;
    c.clipRatioDb = 6.5f;
    c.taperHead = c.cpLen * 3 / 16;   // 48 of the 64 samples before the receiver's window
    c.taperTail = c.cpLen * 5 / 8;    // 160 of the 192 samples after it
    return c;
}

kaalm::Config codecConfigFor(const BroadcastProfile& p, int channels) {
    kaalm::Config c;
    c.profile = p.codec;
    c.channels = channels;
    c.internalRate = p.internalRate;
    c.ioRate = 48000;
    if (p.baseTotalBytes > 0) applyLayeredBase28(c, p.baseTotalBytes);
    if (p.autoLayers) {
        // layer l sized to fill level l of the slot (layer 0 shares level 0 with the control block), whole bytes per 40 ms group
        const ProfileBudget b = computeBudget(p);
        const SlotBudget& sb = b.slots[0];
        c.channels = 1;
        c.bandLimit = p.bandLimit;
        c.numLayersOverride = p.audioLayers;
        for (int l = 0; l < p.audioLayers; l++) {
            const size_t cap = sb.levels[l].infoBytes - (l == 0 ? p.controlBytes() : 0);
            c.layerBytesOverride[l] = (int)(cap / (size_t)p.groupsPerSuperframe());
            c.layerHiBandOverride[l] = p.layerHiBand[l];
        }
    }
    return c;
}

ProfileBudget computeBudget(const BroadcastProfile& p) {
    const OfdmLayout lay(ofdmConfigFor(p));
    ProfileBudget b;
    b.dataCells = lay.dataCellsPerFrame();
    b.pilotCells = (size_t)p.dataSymbols * p.numCarriers - b.dataCells;
    b.frameSamples = (size_t)lay.frameSamples();
    const std::vector<uint8_t> so = slotOfCells(b.dataCells, p.slots);
    for (int s = 0; s < p.slots; s++) {
        SlotBudget sb;
        sb.slot = s;
        for (uint8_t v : so) sb.cells += (v == s);
        int off = 0;
        for (int l = 0; l < p.numLevels; l++) {
            LevelPlan lp;
            lp.level = l;
            lp.axisBitOffset = off;
            lp.axisBits = p.levels[l].axisBits;
            lp.kb = p.levels[l].kb;
            off += lp.axisBits;
            lp.bitsAvail = sb.cells * 2 * (size_t)lp.axisBits;
            lp.codewords = (int)((lp.bitsAvail + 3071) / 3072);
            lp.Z = (int)(lp.bitsAvail / (24 * (size_t)lp.codewords));
            lp.n = 24 * lp.Z;
            lp.k = lp.kb * lp.Z;
            lp.fillerBits = lp.bitsAvail - (size_t)lp.codewords * lp.n;
            lp.infoBits = (size_t)lp.codewords * lp.k;
            lp.infoBytes = lp.infoBits / 8;
            sb.infoBytes += lp.infoBytes;
            sb.levels.push_back(lp);
        }
        sb.netKbps = sb.infoBytes * 8.0 / p.superframeSeconds() / 1000.0;
        b.slots.push_back(sb);
    }
    return b;
}

}  // namespace dect2::kaalm
