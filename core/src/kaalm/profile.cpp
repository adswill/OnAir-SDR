// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include <cmath>
#include "dect2/kaalm/framing.h"
#include "dect2/kaalm/multilevel.h"
#include "dect2/kaalm/profile.h"
#include <algorithm>
#include <cstdint>
#include <cmath>
#include <deque>
#include <cstdio>
#include <initializer_list>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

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
// Narrow mono audio profile: one slot, three QPSK levels, layer sizes from the level capacities (see ProfileId::Audio1x12).
BroadcastProfile narrowAudio(ProfileId id, const char* name, int K, LevelSpec a, LevelSpec b, LevelSpec c, int bandLimit, int h0, int h1, int h2) {
    BroadcastProfile p = make(id, name, K, 1, 3, a, b, c, 3, kaalm::Profile::Std, 24000);
    p.autoLayers = true; p.bandLimit = bandLimit;
    p.layerHiBand[0] = h0; p.layerHiBand[1] = h1; p.layerHiBand[2] = h2;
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
    int baseTotalBytes = 0;              // > 0 (and no layers): layered table, 28 B base layer + this many bytes per 40 ms in all (24 kbit/s = 120)
};
const RateSpec kRates[kNumWidthRates] = {
    {72, true, 32000, kaalm::Profile::Hi, {}},
    {32, true, 32000, kaalm::Profile::Std, {}},
    {24, true, 32000, kaalm::Profile::Std, {}, 120},
    {16, true, 24000, kaalm::Profile::Std, {25, 15, 20, 20}},
    {8, false, 24000, kaalm::Profile::Std, {16, 12, 12}},
    {4, false, 24000, kaalm::Profile::Std, {12, 8}},
    {2, false, 24000, kaalm::Profile::Std, {10}},
    {1, false, 24000, kaalm::Profile::Std, {5}},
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

// Calibration of the planner's cost to the receiver-reported SNR (AWGN): fitted to the measured thresholds (tests/kaalm/test_kaalm_widths.cpp,
// KAALM_WIDTHS=1; docs/KAAL-PROFILES.md): reported dB = cost + kFitOffset + kFit64Qam (64-QAM labels, one level, lose more).
constexpr double kFitOffset = 3.4, kFit64Qam = 0.0;
// What is left over per rate and variant {strong, weak} after the common fit (measured minus planned, dB; the codeword length and the codec
// layer split change the real threshold of the same code by a few dB between rates): re-fitted by KAALM_WIDTHS=1 runs until the measured
// threshold of every row is within 1 dB of its target.
constexpr double kTrimDb[kNumWidthRates][2] = {
    {0, 3.6}, {0, 0}, {0, 0}, {0, 1.5}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};
constexpr int kMinCarriers = 16;   // narrowest channel the OFDM grid (pilots, preamble, sync) supports
constexpr double kPlanSlackDb = 0.5;   // the planner estimate may exceed the target by this much (the next code rate step is about 1.2 dB)

// The lowest-SNR single level code that carries the control block and every audio layer of one slot: the smallest code rate (hence the
// smallest SNR for the width) that still fits, over QPSK, 16 and 64-QAM labels; a higher order costs a little (BICM loss). Returns the
// planner's cost in dB (the estimate of the SNR the code needs), NAN when no code fits.
double planLevels(BroadcastProfile& p) {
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
    return best > 1e8 ? NAN : best;
}

const Measured* findMeasured(int id) {
    for (const Measured& m : kMeasured) if (m.id == id) return &m;
    return nullptr;
}

// Everything of a width variant except the level code, for `carriers` carriers.
BroadcastProfile variantSkeleton(int stations, int ri, SignalVariant v, int carriers) {
    const RateSpec& r = kRates[ri];
    BroadcastProfile p;
    p.id = widthProfileId(stations, ri, v);
    p.variantProfile = true; p.variant = v; p.slots = stations; p.stereo = r.stereo;
    p.numCarriers = carriers;
    p.codec = r.codec; p.internalRate = r.sampleInternal; p.netKbps = r.kbps; p.baseTotalBytes = r.baseTotalBytes;
    p.sampleRate = (13 + p.numCarriers) * 23.4375 < 46000 ? ((13 + p.numCarriers) * 23.4375 < 20000 ? 48000 : 96000) : 192000;
    if (r.layers.size()) {
        p.layerCount = (int)r.layers.size();
        int i = 0;
        for (int b : r.layers) p.layerBytes[i++] = b;
        p.audioLayers = p.layerCount;
    } else {
        p.audioLayers = profileInfo(codecConfigFor(p, 2)).numLayers;
    }
    return p;
}

BroadcastProfile makeVariant(int stations, int ri, SignalVariant v) {
    const RateSpec& r = kRates[ri];
    const int one = variantCarriers(ri, v);
    BroadcastProfile p = variantSkeleton(stations, ri, v, one * stations);
    const double width = p.numCarriers * 23.4375;
    static std::deque<std::string> text;   // stable storage for the names and reasons (table() builds once)
    char buf[96];
    if (stations > 1) std::snprintf(buf, sizeof buf, "%d x %d kbit/s, %s signal", stations, r.kbps, v == SignalVariant::Strong ? "strong" : "weak");
    else std::snprintf(buf, sizeof buf, "%d kbit/s, %s signal", r.kbps, v == SignalVariant::Strong ? "strong" : "weak");
    text.emplace_back(buf);
    p.name = text.back().c_str();
    if (width > kMaxVariantHz) {
        std::snprintf(buf, sizeof buf, "%d x %.1f kHz = %.1f kHz is wider than the %.0f kHz limit", stations, one * 23.4375 / 1000.0, width / 1000.0, kMaxVariantHz / 1000.0);
        text.emplace_back(buf);
        p.available = false; p.unavailableReason = text.back().c_str();
        p.numLevels = 1; p.levels[0] = {1, 12};
        p.sampleRate = 192000;
        return p;
    }
    if (std::isnan(planLevels(p))) throw std::runtime_error("kaalm: no code fits the width variant");
    // A station of an N station channel has the same width and code rate as a single station, so the thresholds of N > 1 that are not
    // measured themselves are taken from the single station row of the same rate and variant.
    const Measured* m = findMeasured((int)p.id);
    if (!m) m = findMeasured((int)widthProfileId(1, ri, v));
    if (m) { p.baseThresholdDb = m->base; p.fullThresholdDb = m->full; p.fadingDb = m->fading; }
    return p;
}

std::vector<BroadcastProfile> legacy();
const std::vector<BroadcastProfile>& table() {
    static const std::vector<BroadcastProfile> t = [] {
        std::vector<BroadcastProfile> v = legacy();
        for (int st = 1; st <= kMaxVariantStations; st++)
            for (int ri = st > 1 ? 1 : 0; ri < kNumWidthRates; ri++)   // 72 kbit/s: one station only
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
        narrowAudio(ProfileId::Audio1x12, "1x12 audio at 4 kHz", 170, {1, 8}, {1, 14}, {1, 19}, 22, 14, 18, 22),
        narrowAudio(ProfileId::Audio1x8, "1x8 audio at 2.7 kHz", 115, {1, 10}, {1, 14}, {1, 19}, 20, 12, 16, 20),
        narrowAudio(ProfileId::Audio1x6, "1x6 audio at 2 kHz", 85, {1, 12}, {1, 16}, {1, 20}, 16, 10, 13, 16),
        narrowAudio(ProfileId::Audio1x4, "1x4 audio at 1.5 kHz", 64, {1, 10}, {1, 17}, {1, 20}, 14, 8, 11, 14),
        narrowAudio(ProfileId::Audio1x2, "1x2 audio at 1 kHz", 43, {1, 12}, {1, 17}, {1, 20}, 12, 8, 10, 12),
    };
}
}  // namespace

namespace {
struct RateDef {
    LevelSpec lv[3];
    int bandLimit, hi[3], internalRate;
};
RateDef rateDef(StationRate r) {
    switch (r) {
        case StationRate::K1: case StationRate::K2: return {{{1, 12}, {1, 17}, {1, 20}}, 12, {8, 10, 12}, 24000};
        case StationRate::K4: return {{{1, 10}, {1, 17}, {1, 20}}, 14, {8, 11, 14}, 24000};
        case StationRate::K8: return {{{1, 8}, {1, 14}, {1, 19}}, 22, {14, 18, 22}, 24000};
        case StationRate::K16: return {{{1, 17}, {1, 19}, {1, 21}}, 0, {12, 24, 40}, 24000};
        default: return {{{1, 16}, {1, 19}, {1, 21}}, 0, {12, 24, 40}, 32000};
    }
}
const int kWidths[] = {32, 43, 64, 85, 115, 170, 200, 400, 800};   // 48 kHz passband audio holds at most K = 1010 (23.6 kHz): wider channels need a higher sample rate   // numerology widths (carriers at 23.4375 Hz)

BroadcastProfile runtimeProfile(int stations, StationRate r, int K, const char* name) {
    const RateDef d = rateDef(r);
    BroadcastProfile p = make(multiSlotId(stations, r), name, K, stations, 3, d.lv[0], d.lv[1], d.lv[2], 3, kaalm::Profile::Std, d.internalRate);
    p.autoLayers = true;
    p.bandLimit = d.bandLimit;
    for (int i = 0; i < 3; i++) p.layerHiBand[i] = d.hi[i];
    const ManyStationNeed n = manyStationThresholds(r);
    p.netKbps = stationRateKbps(r);
    p.baseThresholdDb = n.baseDb > 0 ? (int)std::lround(n.baseDb - 3.5) : 0;
    p.fullThresholdDb = n.fullDb > 0 ? (int)std::lround(n.fullDb - 3.5) : 0;
    return p;
}
size_t minSlotBytes(const BroadcastProfile& p) {
    const ProfileBudget b = computeBudget(p);
    size_t m = SIZE_MAX;
    for (const auto& s : b.slots) m = std::min(m, s.infoBytes);
    return m;
}
}  // namespace

ManyStationNeed manyStationThresholds(StationRate r) {
    // ESTIMATES, not measured at these station counts yet (input SNR, dB): K72 is the measured 1x54 stereo profile (8 / 18 dB reported SNR + 3.5 dB
    // input to reported, rounded up); the other rates are estimates that sit between the measured 1x11 / 1x22 / 1x54 entries. The Transmit page
    // shows them as "about N dB". Replace with the KAALM_MEASURE=1 run of test_kaalm_stations once it has been measured.
    static const ManyStationNeed t[kNumStationRates] = {{5, 8}, {5, 8}, {6, 9}, {7, 10}, {8, 12}, {10, 14}, {12, 22}};   // K1 K2 K4 K8 K16 K32 K72
    return t[(int)r % kNumStationRates];
}

bool multiSlotProfile(int stations, StationRate r, BroadcastProfile& out, std::string* err) {
    auto fail = [&](const std::string& m) { if (err) *err = m; return false; };
    if (stations < 1 || stations > kMaxStations) return fail("kaalm: stations must be 1.." + std::to_string(kMaxStations));
    if ((int)r < 0 || (int)r >= kNumStationRates) return fail("kaalm: unknown station rate");
    const int kbps = stationRateKbps(r);
    if (r == StationRate::K72) {   // the stereo 64-QAM profile, one station
        if (stations != 1) return fail("kaalm: 54 kbit/s stereo is for one station per channel");
        out = profileById(ProfileId::Stereo1x72);
        out.id = multiSlotId(1, r);
        return true;
    }
    const size_t need = (size_t)kbps * 300 + kCompactControlBytes;   // net bytes per 2.4 s superframe plus the control block
    for (int K : kWidths) {
        if (K * 48000.0 / 2048 > kMaxChannelHz) break;
        BroadcastProfile p = runtimeProfile(stations, r, K, "");
        if (minSlotBytes(p) < need) continue;
        const kaalm::Config cc = codecConfigFor(p, 1);
        bool ok = true;
        for (int l = 0; l < 3; l++) ok = ok && cc.layerBytesOverride[l] >= 3;
        if (!ok) continue;
        out = p;
        return true;
    }
    return fail("too many stations for this rate: " + std::to_string(stations) + " x " + std::to_string(kbps) + " kbit/s does not fit " + std::to_string((int)kMaxChannelHz / 1000) + " kHz");
}

int multiSlotMaxStations(StationRate r) {
    int n = 0;
    BroadcastProfile p;
    while (n < kMaxStations && multiSlotProfile(n + 1, r, p)) n++;
    return n;
}

double plannedThresholdDb(int rateIndex, SignalVariant v, int stations, int carriers, LevelSpec* picked) {
    BroadcastProfile p = variantSkeleton(stations, rateIndex, v, carriers);
    const double c = planLevels(p);
    if (picked) *picked = p.levels[0];
    return std::isnan(c) ? c : c + kFitOffset + (p.levels[0].axisBits == 3 ? kFit64Qam : 0.0) + kTrimDb[rateIndex][(int)v];
}

int variantCarriers(int rateIndex, SignalVariant v) {
    static std::mutex mu;
    static int cache[kNumWidthRates][2] = {};
    std::lock_guard<std::mutex> lk(mu);
    int& k = cache[rateIndex][(int)v];
    if (k) return k;
    const double target = v == SignalVariant::Strong ? kStrongTargetDb : kWeakTargetDb;
    const int maxK = (int)(kMaxVariantHz / 23.4375);
    for (int c = kMinCarriers; c <= maxK; c++) {
        const double t = plannedThresholdDb(rateIndex, v, 1, c);
        if (!std::isnan(t) && t <= target + kPlanSlackDb) return k = c;
    }
    return k = maxK + 1;   // wider than the cap: listed as unavailable
}

const BroadcastProfile& profileById(ProfileId id) {
    if (isMultiSlotId(id)) {
        static std::mutex mu;
        static std::map<int, std::unique_ptr<std::pair<std::string, BroadcastProfile>>> cache;
        std::lock_guard<std::mutex> lk(mu);
        auto& e = cache[(int)id];
        if (!e) {
            BroadcastProfile p;
            std::string err;
            if (!multiSlotProfile(multiSlotStations(id), multiSlotRate(id), p, &err)) { cache.erase((int)id); throw std::invalid_argument(err); }
            e.reset(new std::pair<std::string, BroadcastProfile>());
            char nm[64];
            std::snprintf(nm, sizeof nm, "%dx%d", multiSlotStations(id), stationRateKbps(multiSlotRate(id)));
            e->first = nm;
            e->second = p;
            e->second.name = e->first.c_str();
        }
        return e->second;
    }
    for (const auto& p : table()) if (p.id == id) return p;
    throw std::invalid_argument("kaalm: unknown profile");
}
const std::vector<ProfileId>& allProfiles() {
    static const std::vector<ProfileId> v = [] { std::vector<ProfileId> r; for (const auto& p : table()) r.push_back(p.id); return r; }();
    return v;
}

const std::vector<ProfileId>& profileList(int stations) {
    static const std::vector<std::vector<ProfileId>> lists = [] {
        std::vector<std::vector<ProfileId>> l((size_t)kMaxVariantStations + 1);
        for (const auto& p : table()) if (p.variantProfile) l[(size_t)p.slots].push_back(p.id);
        return l;
    }();
    return lists[(size_t)std::min(std::max(stations, 1), kMaxVariantStations)];
}

void requireAvailable(const BroadcastProfile& p) {
    if (!p.available) throw std::invalid_argument(std::string("kaalm: profile not available: ") + p.unavailableReason);
}

ProfileId migrateProfileId(int oldId) {
    switch (oldId) {
        case 0: return widthProfileId(2, 2, SignalVariant::Weak);     // 2 x 24 layered -> 2 x 24 weak signal
        case 1: return widthProfileId(2, 2, SignalVariant::Strong);   // 2 x 22 clearer signal -> 2 x 24 strong signal
        case 2: return widthProfileId(1, 0, SignalVariant::Strong);   // stereo 54 -> 72 strong
        case 3: return widthProfileId(1, 2, SignalVariant::Weak);     // 1 x 22 at 10 kHz -> 24 weak
        case 4: return widthProfileId(1, 3, SignalVariant::Weak);     // 1 x 11 at 5 kHz -> 16 weak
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
    if (p.layerCount > 0) {
        c.numLayersOverride = p.layerCount;
        for (int i = 0; i < p.layerCount; i++) { c.layerBytesOverride[i] = p.layerBytes[i]; c.layerHiBandOverride[i] = 0; }
    }
    if (p.autoLayers) {
        // layer l sized to fill level l of the slot (layer 0 shares level 0 with the control block), whole bytes per 40 ms group
        const ProfileBudget b = computeBudget(p);
        const SlotBudget* sbp = &b.slots[0];   // many-station profiles: slots differ by a cell, the smallest sets the layer sizes
        for (const auto& s : b.slots) if (s.infoBytes < sbp->infoBytes) sbp = &s;
        const SlotBudget& sb = *sbp;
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
