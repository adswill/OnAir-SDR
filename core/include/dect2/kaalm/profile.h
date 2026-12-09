// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M broadcast profiles: channel width, OFDM grid, slot count, multilevel code layout and the exact bit budget.
//
// A superframe is 1 known preamble symbol + dataSymbols data symbols = 50 OFDM symbols = 2.4 s (exactly 60 codec groups of
// 40 ms), which is also the time interleaver depth (cells of a superframe are spread over all of its symbols). Every slot owns a
// fixed, balanced pseudo-random subset of the data cells. Inside a slot the bit levels of the QAM label (level 0 = sign bit of
// each axis, the most reliable) carry separate LDPC codeword sets ("multilevel coding"): a level covers `axisBits` consecutive
// bit levels of both axes (2 * axisBits bits per cell) and uses `kb` of the 24 information block columns (rate kb / 24).
// Codeword length per level is n = 24 Z with c codewords per superframe, chosen so n <= 3072 and the level bits are filled
// up to fewer than 24 c bits of zero filler.
#pragma once
#include "dect2/kaalm/music_codec.h"
#include "dect2/kaalm/ofdm.h"
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::kaalm {

enum class ProfileId : uint8_t {
    Layered2x24 = 0,   // default: two slots, three levels, 24 kbit/s audio per slot + pictures
    Strong2x32 = 1,    // two slots, 32 kbit/s audio per slot, strong signal only
    Stereo1x72 = 2,    // one slot, 64-QAM single level r0.833, 72 kbit/s stereo
    Narrow1x32 = 3,    // one slot at 10 kHz, 32 kbit/s
    Narrow1x16 = 4,    // one slot at 5 kHz, 16 kbit/s
    Ssb1x6 = 5,        // 2.7 kHz SSB channel, 6.5 kbit/s of data (no KM1 audio fits)
};
constexpr int kNumProfiles = 6;    // the six legacy ids above; the width variants follow from id 16 (see widthProfileId)
constexpr int kMaxLevels = 3;

// Width variants: every music rate in a STRONG signal (narrower channel, needs more signal) and a WEAK signal OK (wider channel, needs
// less signal) variant. Single station rates (kbit/s): 72 32 16 8 4 2 1; two stations (per station): 32 16 8 4 2 1.
enum class SignalVariant : uint8_t { Strong = 0, Weak = 1 };
constexpr int kWidthRates[7] = {72, 32, 16, 8, 4, 2, 1};
constexpr ProfileId widthProfileId(int stations, int rateIndex, SignalVariant v) {
    return (ProfileId)((stations == 2 ? 32 : 16) + rateIndex * 2 + (int)v);
}

struct LevelSpec {
    int axisBits = 1;   // QAM label bit levels (per axis) carried by this level
    int kb = 12;        // information block columns of the 24-column LDPC (rate kb / 24)
};

struct BroadcastProfile {
    ProfileId id = ProfileId::Layered2x24;
    const char* name = "";
    int numCarriers = 800;      // K at 23.4375 Hz spacing: 800 -> 18.75 kHz, 400, 200, 96
    int slots = 2;
    int numLevels = 3;
    LevelSpec levels[kMaxLevels];
    int audioLayers = 3;        // KM1 codec layers carried per slot (0 = no audio)
    kaalm::Profile codec = kaalm::Profile::Std;
    int baseTotalBytes = 0;     // > 0: layered table with a 28 B base layer and this many bytes per 40 ms in all layers (applyLayeredBase28)
    int layerCount = 0;         // > 0: the profile's own audio layer table (layerBytes per 40 ms each) instead of the codec's Std / Hi table
    int layerBytes[kMaxLayers] = {};
    int internalRate = 32000;   // codec internal rate (32 kHz for 20 kHz channels, 24 kHz below)
    // Measured receive thresholds (AWGN, 8-bit tuner, 30 ppm, 1.2 kHz offset) in the SNR the receiver reports (about 3.5 dB below the
    // input SNR): the lowest at which the base layer / every layer decodes. 0 = not measured. fadingDb: extra dB a fading channel needs (0 = not measured).
    int baseThresholdDb = 0;
    int fullThresholdDb = 0;
    int fadingDb = 0;
    int netKbps = 0;            // the audio rate of the name (kbit/s per slot), 0 = data only
    // Width variants (ids >= 16): 0 for the legacy profiles
    int sampleRate = 48000;     // OFDM sample rate: 48 kHz up to 20 kHz channels, 96 / 192 kHz for wider ones (same 23.4375 Hz spacing and 48 ms symbols)
    bool variantProfile = false;
    SignalVariant variant = SignalVariant::Strong;
    bool stereo = true;         // the audio of a slot is stereo (rates of 16 kbit/s and up)
    int dataSymbols = 49;       // per superframe (the preamble symbol comes on top)
    int pilotDx = 8, pilotDy = 4;
    int bitsPerCell() const { int m = 0; for (int i = 0; i < numLevels; i++) m += levels[i].axisBits; return 2 * m; }
    int groupsPerSuperframe() const { return (dataSymbols + 1) * 6 / 5; }   // 50 symbols x 48 ms / 40 ms = 60
    double channelHz() const { return numCarriers * 48000.0 / 2048; }
    double widthHz() const { return channelHz(); }
    double superframeSeconds() const { return (dataSymbols + 1) * 2304.0 / 48000; }
};

const BroadcastProfile& profileById(ProfileId id);
const std::vector<ProfileId>& allProfiles();
// Profiles the user picks from (the width variants only), for one or two stations: ordered by rate, strong signal before weak.
const std::vector<ProfileId>& profileList(int stations);
// Map an old (legacy) profile id to the nearest width variant (for saved settings); other ids come back unchanged.
ProfileId migrateProfileId(int oldId);
// OFDM grid of a profile: N = 2048 (23.4375 Hz), cyclic prefix 256, carriers 13.. (305 Hz first), pilots (8,4), band edges only
// as continual pilots, clip 6.5 dB.
OfdmConfig ofdmConfigFor(const BroadcastProfile& p);
// Codec configuration for one slot (channels 1 or 2).
kaalm::Config codecConfigFor(const BroadcastProfile& p, int channels);

// ---- exact bit budget ----------------------------------------------------------------------------------------------
struct LevelPlan {
    int level = 0;
    int axisBitOffset = 0;   // first label bit level (per axis)
    int axisBits = 1;
    int kb = 12;
    int Z = 0, n = 0, k = 0;
    int codewords = 0;
    size_t bitsAvail = 0;    // cells * 2 * axisBits
    size_t fillerBits = 0;   // bitsAvail - codewords * n
    size_t infoBits = 0;     // codewords * k
    size_t infoBytes = 0;    // infoBits / 8: the byte capacity the framing layer fills
};
struct SlotBudget {
    int slot = 0;
    size_t cells = 0;                // data cells owned by this slot per superframe
    std::vector<LevelPlan> levels;
    size_t infoBytes = 0;            // sum over levels
    double netKbps = 0;              // infoBytes * 8 / superframe seconds
};
struct ProfileBudget {
    size_t dataCells = 0;            // data cells per superframe (all slots)
    size_t pilotCells = 0;           // pilot cells in the data symbols
    size_t frameSamples = 0;         // samples per superframe at 48 kHz
    std::vector<SlotBudget> slots;
};
ProfileBudget computeBudget(const BroadcastProfile& p);

}  // namespace dect2::kaalm
