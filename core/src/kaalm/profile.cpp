// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/multilevel.h"
#include "dect2/kaalm/profile.h"
#include "dect2/kaalm/framing.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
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
// ---- the width variants -----------------------------------------------------------------------------------------------
// Measured thresholds (receiver-reported SNR, AWGN / moderate fading) per width variant id, filled from tests/kaalm/test_kaalm_widths.cpp
// (KAALM_WIDTHS=1 prints the table). {id, base, full, fading}
struct Measured { int id, base, full, fading; };
const Measured kMeasured[] = {
#include "profile_measured.inc"
};

struct RateSpec {
    int kbps;
    bool stereo;
    int sampleInternal;          // codec internal rate
    kaalm::Profile codec;
    std::initializer_list<int> layers;   // empty = the codec's own table
    int widthStrongHz, widthWeakHz;     // one station
};
const RateSpec kRates[7] = {
    {72, true, 32000, kaalm::Profile::Hi, {}, 30000, 40000},
    {32, true, 32000, kaalm::Profile::Std, {}, 15000, 25000},
    {16, true, 24000, kaalm::Profile::Std, {25, 15, 20, 20}, 8000, 16000},
    {8, false, 24000, kaalm::Profile::Std, {16, 12, 12}, 4500, 9000},
    {4, false, 24000, kaalm::Profile::Std, {12, 8}, 2700, 5000},
    {2, false, 24000, kaalm::Profile::Std, {10}, 1500, 3000},
    {1, false, 24000, kaalm::Profile::Std, {5}, 1000, 2000},
};

struct LevelCap { int Z = 0, codewords = 0; size_t infoBytes = 0; };
LevelCap levelCap(size_t cells, int axisBits, int kb) {
    LevelCap c;
    const size_t bits = cells * 2 * (size_t)axisBits;
    c.codewords = (int)((bits + 3071) / 3072);
    c.Z = (int)(bits / (24 * (size_t)c.codewords));
    c.infoBytes = (size_t)c.codewords * (size_t)kb * (size_t)c.Z / 8;
    return c;
}

// The lowest-SNR single level code that carries the control block and every audio layer of one slot: the smallest code rate (hence the
// smallest SNR for the width) that still fits, over QPSK, 16 and 64-QAM labels; a higher order costs a little (BICM loss).
void planLevels(BroadcastProfile& p) {
    const OfdmLayout lay(ofdmConfigFor(p));
    const std::vector<uint8_t> so = slotOfCells(lay.dataCellsPerFrame(), p.slots);
    size_t cells = SIZE_MAX;
    for (int s = 0; s < p.slots; s++) { size_t c = 0; for (uint8_t v : so) c += (v == s); cells = std::min(cells, c); }
    const ProfileInfo pi = profileInfo(codecConfigFor(p, 2));
    size_t need = kControlBytes;
    for (int i = 0; i < p.audioLayers; i++) need += (size_t)pi.layerBytes[i] * (size_t)p.groupsPerSuperframe();
    double best = 1e9;
    p.numLevels = 1;
    for (int a = 1; a <= 3; a++)
        for (int kb = 1; kb <= 22; kb++) {
            const LevelCap c = levelCap(cells, a, kb);
            if (c.infoBytes < need) continue;
            const double eta = 2.0 * a * kb / 24.0;
            const double cost = 10.0 * std::log10(std::pow(2.0, eta) - 1.0) + 0.6 * (a - 1) + (kb > 17 ? 0.4 * (kb - 17) : 0.0);
            if (cost < best) { best = cost; p.levels[0] = {a, kb}; }
            break;
        }
    if (best > 1e8) throw std::runtime_error("kaalm: no code fits the width variant");
}

BroadcastProfile makeVariant(int stations, int ri, SignalVariant v) {
    const RateSpec& r = kRates[ri];
    BroadcastProfile p;
    const int one = v == SignalVariant::Strong ? r.widthStrongHz : r.widthWeakHz;
    const int width = one * stations;
    p.id = widthProfileId(stations, ri, v);
    p.variantProfile = true; p.variant = v; p.slots = stations; p.stereo = r.stereo;
    p.numCarriers = (int)std::lround(width / 23.4375);
    p.sampleRate = (13 + p.numCarriers) * 23.4375 < 46000 ? ((13 + p.numCarriers) * 23.4375 < 20000 ? 48000 : 96000) : 192000;
    p.codec = r.codec; p.internalRate = r.sampleInternal; p.netKbps = r.kbps;
    if (r.layers.size()) {
        p.layerCount = (int)r.layers.size();
        int i = 0;
        for (int b : r.layers) p.layerBytes[i++] = b;
        p.audioLayers = p.layerCount;
    } else {
        p.audioLayers = profileInfo(codecConfigFor(p, 2)).numLayers;
    }
    planLevels(p);
    static char names[64][40];
    static int nn = 0;
    char* nm = names[nn++ % 64];
    if (stations == 2) std::snprintf(nm, 40, "2 x %d kbit/s, %s signal", r.kbps, v == SignalVariant::Strong ? "strong" : "weak");
    else std::snprintf(nm, 40, "%d kbit/s, %s signal", r.kbps, v == SignalVariant::Strong ? "strong" : "weak");
    p.name = nm;
    for (const Measured& m : kMeasured) if (m.id == (int)p.id) { p.baseThresholdDb = m.base; p.fullThresholdDb = m.full; p.fadingDb = m.fading; }
    return p;
}

std::vector<BroadcastProfile> legacy();
const std::vector<BroadcastProfile>& table() {
    static const std::vector<BroadcastProfile> t = [] {
        std::vector<BroadcastProfile> v = legacy();
        for (int st = 1; st <= 2; st++)
            for (int ri = st == 2 ? 1 : 0; ri < 7; ri++)
                for (int vv = 0; vv < 2; vv++) v.push_back(makeVariant(st, ri, (SignalVariant)vv));
        return v;
    }();
    return t;
}
std::vector<BroadcastProfile> legacy() {
    return {
        withNeed(withBase28(make(ProfileId::Layered2x24, "2x24 layered", 800, 2, 3, {1, 12}, {1, 11}, {1, 18}, 3, kaalm::Profile::Std, 32000), 96), 24, 7, 18),
        withNeed(withLayers(make(ProfileId::Strong2x32, "2x22 clearer signal", 800, 2, 3, {1, 14}, {1, 13}, {1, 10}, 3, kaalm::Profile::Std, 32000), {39, 38, 29}), 22, 10, 16),
        withNeed(withLayers(make(ProfileId::Stereo1x72, "1x54 stereo", 800, 1, 2, {1, 12}, {2, 17}, {0, 0}, 6, kaalm::Profile::Hi, 32000), {40, 28, 36, 36, 66, 62}), 54, 8, 18),
        withNeed(withLayers(make(ProfileId::Narrow1x32, "1x22 at 10 kHz", 400, 1, 3, {1, 14}, {1, 13}, {1, 10}, 3, kaalm::Profile::Std, 32000), {39, 38, 29}), 22, 11, 15),
        withNeed(withLayers(make(ProfileId::Narrow1x16, "1x11 at 5 kHz", 200, 1, 3, {1, 14}, {1, 13}, {1, 10}, 3, kaalm::Profile::Std, 24000), {19, 19, 14}), 11, 11, 15),
        make(ProfileId::Ssb1x6, "1x6.5 at 2.7 kHz", 96, 1, 3, {1, 12}, {1, 14}, {1, 19}, 0, kaalm::Profile::Std, 24000),
    };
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

const std::vector<ProfileId>& profileList(int stations) {
    static const std::vector<ProfileId> one = [] { std::vector<ProfileId> r; for (const auto& p : table()) if (p.variantProfile && p.slots == 1) r.push_back(p.id); return r; }();
    static const std::vector<ProfileId> two = [] { std::vector<ProfileId> r; for (const auto& p : table()) if (p.variantProfile && p.slots == 2) r.push_back(p.id); return r; }();
    return stations == 2 ? two : one;
}

ProfileId migrateProfileId(int oldId) {
    switch (oldId) {
        case 0: return widthProfileId(2, 1, SignalVariant::Weak);     // 2 x 24 -> 2 x 32 weak signal (same layered two-station idea)
        case 1: return widthProfileId(2, 1, SignalVariant::Strong);   // 2 x 22 clearer signal
        case 2: return widthProfileId(1, 0, SignalVariant::Strong);   // stereo 54 -> 72 strong
        case 3: return widthProfileId(1, 1, SignalVariant::Weak);     // 1 x 22 at 10 kHz -> 32 weak
        case 4: return widthProfileId(1, 2, SignalVariant::Weak);     // 1 x 11 at 5 kHz -> 16 weak
        default: return (ProfileId)oldId;
    }
}

OfdmConfig ofdmConfigFor(const BroadcastProfile& p) {
    OfdmConfig c;
    c.fs = p.sampleRate;
    c.fftSize = 2048 * p.sampleRate / 48000;
    c.cpLen = 256 * p.sampleRate / 48000;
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
