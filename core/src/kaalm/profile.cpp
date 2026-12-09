// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/multilevel.h"
#include "dect2/kaalm/profile.h"
#include <initializer_list>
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
BroadcastProfile withLayers(BroadcastProfile p, std::initializer_list<int> bytes) {
    p.layerCount = (int)bytes.size();
    int i = 0;
    for (int b : bytes) p.layerBytes[i++] = b;
    return p;
}
BroadcastProfile withNeed(BroadcastProfile p, int kbps, int base, int full) {
    p.netKbps = kbps; p.baseThresholdDb = base; p.fullThresholdDb = full;
    return p;
}
const std::vector<BroadcastProfile>& table() {
    static const std::vector<BroadcastProfile> t = {
        withNeed(withBase28(make(ProfileId::Layered2x24, "2x24 layered", 800, 2, 3, {1, 12}, {1, 11}, {1, 18}, 3, kaalm::Profile::Std, 32000), 96), 24, 7, 18),
        withNeed(withLayers(make(ProfileId::Strong2x32, "2x22 clearer signal", 800, 2, 3, {1, 14}, {1, 13}, {1, 10}, 3, kaalm::Profile::Std, 32000), {39, 38, 29}), 22, 10, 16),
        withNeed(withLayers(make(ProfileId::Stereo1x72, "1x54 stereo", 800, 1, 2, {1, 12}, {2, 17}, {0, 0}, 6, kaalm::Profile::Hi, 32000), {40, 28, 36, 36, 66, 62}), 54, 8, 18),
        withNeed(withLayers(make(ProfileId::Narrow1x32, "1x22 at 10 kHz", 400, 1, 3, {1, 14}, {1, 13}, {1, 10}, 3, kaalm::Profile::Std, 32000), {39, 38, 29}), 22, 11, 15),
        withNeed(withLayers(make(ProfileId::Narrow1x16, "1x11 at 5 kHz", 200, 1, 3, {1, 14}, {1, 13}, {1, 10}, 3, kaalm::Profile::Std, 24000), {19, 19, 14}), 11, 11, 15),
        make(ProfileId::Ssb1x6, "1x6.5 at 2.7 kHz", 96, 1, 3, {1, 12}, {1, 14}, {1, 19}, 0, kaalm::Profile::Std, 24000),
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
    return c;
}

kaalm::Config codecConfigFor(const BroadcastProfile& p, int channels) {
    kaalm::Config c;
    c.profile = p.codec;
    c.channels = channels;
    c.internalRate = p.internalRate;
    c.ioRate = 48000;
    if (p.baseTotalBytes > 0) applyLayeredBase28(c, p.baseTotalBytes);
    if (p.layerCount > 0) {
        c.numLayersOverride = p.layerCount;
        for (int i = 0; i < p.layerCount; i++) { c.layerBytesOverride[i] = p.layerBytes[i]; c.layerHiBandOverride[i] = 0; }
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
