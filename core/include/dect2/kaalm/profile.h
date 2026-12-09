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
    // Narrow mono audio ladder (speech-grade, low SNR friendly): three levels (QPSK, rates 1/2 .. 5/6 of the mother code), the
    // audio layer sizes follow the level capacities (audioLayers 3, base layer next to the control block in level 0), band limited.
    Audio1x12 = 6,     // 4 kHz channel
    Audio1x8 = 7,      // 2.7 kHz SSB voice channel
    Audio1x6 = 8,      // 2 kHz
    Audio1x4 = 9,      // 1.5 kHz
    Audio1x2 = 10,     // 1 kHz
};
constexpr int kNumProfiles = 11;
constexpr size_t kControlBytes = 86;          // control block of the music profiles
constexpr size_t kCompactControlBytes = 18;   // control block of the narrow audio ladder (framing.h)
constexpr int kMaxLevels = 3;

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
    bool autoLayers = false;    // layer sizes derive from the level capacities (narrow audio ladder, mono only)
    int bandLimit = 0;          // codec band limit (bands of 24 kHz internal rate; 0 = all)
    int layerHiBand[3] = {};    // with autoLayers: top band of each audio layer
    int internalRate = 32000;   // codec internal rate (32 kHz for 20 kHz channels, 24 kHz below)
    int dataSymbols = 49;       // per superframe (the preamble symbol comes on top)
    int pilotDx = 8, pilotDy = 4;
    int bitsPerCell() const { int m = 0; for (int i = 0; i < numLevels; i++) m += levels[i].axisBits; return 2 * m; }
    size_t controlBytes() const { return autoLayers ? kCompactControlBytes : kControlBytes; }
    int groupsPerSuperframe() const { return (dataSymbols + 1) * 6 / 5; }   // 50 symbols x 48 ms / 40 ms = 60
    double channelHz() const { return numCarriers * 48000.0 / 2048; }
    double superframeSeconds() const { return (dataSymbols + 1) * 2304.0 / 48000; }
};

// Ids with bit 7 set are runtime many-station profiles (multiSlotId): built on demand, thrown for when the combination does not fit.
const BroadcastProfile& profileById(ProfileId id);
const std::vector<ProfileId>& allProfiles();

// ---- adjustable many-station profiles --------------------------------------------------------------------------------
// N stations (1..kMaxStations) share one channel; every station is one slot of the narrow audio ladder (compact control block,
// layered mono audio sized by the level capacities). The class fixes the per-station audio quality (the level layout, the band limit
// and the minimum payload of one station); the occupied width is the smallest of the existing numerology widths that gives every
// station at least that payload, so the width grows with N and may not pass kMaxChannelHz. The profile byte of the control block is
// 0x80 | class << 4 | (N - 1), so a receiver learns N and class from any slot's control block.
enum class AudioClass : uint8_t { Speech = 0, Narrow = 1, Music = 2, Good = 3 };   // about 2, 4, 12, 24 kbit/s per station
constexpr int kMaxStations = 16;
constexpr double kMaxChannelHz = 20000.0;
inline ProfileId multiSlotId(int stations, AudioClass c) { return (ProfileId)(0x80 | ((int)c & 7) << 4 | ((stations - 1) & 15)); }
inline bool isMultiSlotId(ProfileId id) { return ((int)id & 0x80) != 0; }
inline int multiSlotStations(ProfileId id) { return ((int)id & 15) + 1; }
inline AudioClass multiSlotClass(ProfileId id) { return (AudioClass)(((int)id >> 4) & 7); }
const char* audioClassName(AudioClass c);
// Fills `out` and returns true; false (with the reason in *err) when N is out of range or the stations do not fit 20 kHz at this class.
bool multiSlotProfile(int stations, AudioClass c, BroadcastProfile& out, std::string* err = nullptr);
// Largest N that fits at a class.
int multiSlotMaxStations(AudioClass c);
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
