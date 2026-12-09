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
    Stereo1x72 = 2,    // one slot, two levels, 54 kbit/s stereo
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

// Width variants: every music rate in a STRONG signal (narrowest channel that works at kStrongTargetDb, full audio) and a WEAK signal
// OK (wider channel that works at kWeakTargetDb) variant, for 1..kMaxVariantStations stations sharing one channel. Net audio rates per
// station (kbit/s): 72 (one station only) 32 24 16 8 4 2 1. The single station width is derived by the planner from the target SNR
// (variantCarriers); N stations are N times as wide. There is no width cap: every row is available, the OFDM sample rate class
// (variantSampleRate) is the smallest of 48 / 96 / 192 / 384 / 768 / 1536 kHz (and doubling beyond) that holds the upper band edge.
// Ids: N = 1: 12 + rateIndex * 2 + variant (12..27); N >= 2: 28 + ((N - 2) * 7 + rateIndex - 1) * 2 + variant (28..125); the ids from 128
// are the runtime many-station profiles (multiSlotId).
enum class SignalVariant : uint8_t { Strong = 0, Weak = 1 };
constexpr int kNumWidthRates = 8;
constexpr int kWidthRates[kNumWidthRates] = {72, 32, 24, 16, 8, 4, 2, 1};
constexpr int kMaxVariantStations = 8;
constexpr double kStrongTargetDb = 18.0;    // receiver-reported SNR a strong signal variant needs (full audio), as narrow as that allows
constexpr double kWeakTargetDb = 10.0;      // receiver-reported SNR a weak signal variant needs (wider)
constexpr ProfileId widthProfileId(int stations, int rateIndex, SignalVariant v) {
    return (ProfileId)(stations == 1 ? 12 + rateIndex * 2 + (int)v : 28 + ((stations - 2) * 7 + rateIndex - 1) * 2 + (int)v);
}
struct LevelSpec {
    int axisBits = 1;   // QAM label bit levels (per axis) carried by this level
    int kb = 12;        // information block columns of the 24-column LDPC (rate kb / 24)
};

// Planner: the SNR (receiver-reported, AWGN) the best single level code of rate index `rateIndex` needs at `stations` x `carriers`
// carriers (NAN when no code fits), and the carriers of a single station of the rate for a target SNR (smallest width that meets it).
double plannedThresholdDb(int rateIndex, SignalVariant v, int stations, int carriers, LevelSpec* picked = nullptr);
int variantCarriers(int rateIndex, SignalVariant v);
// OFDM sample rate class of a channel of `carriers` carriers (23.4375 Hz spacing, first carrier at 13): 48 kHz up to a 20 kHz upper band edge,
// 96 kHz up to 46 kHz, then 192 kHz, 384 kHz, 768 kHz, 1.536 MHz ... (doubling) while the upper edge stays below 0.48 of the rate.
int variantSampleRate(int carriers);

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
    bool autoLayers = false;    // layer sizes derive from the level capacities (narrow audio ladder, mono only)
    int bandLimit = 0;          // codec band limit (bands of 24 kHz internal rate; 0 = all)
    int layerHiBand[3] = {};    // with autoLayers: top band of each audio layer
    int internalRate = 32000;   // codec internal rate (32 kHz for 30 kHz channels, 24 kHz below)
    // Measured receive thresholds (AWGN, 8-bit tuner, 30 ppm, 1.2 kHz offset) in the SNR the receiver reports (about 3.5 dB below the
    // input SNR): the lowest at which the base layer / every layer decodes. 0 = not measured. fadingDb: extra dB a fading channel needs (0 = not measured).
    int baseThresholdDb = 0;
    int fullThresholdDb = 0;
    int fadingDb = 0;
    int netKbps = 0;            // the audio rate of the name (kbit/s per slot), 0 = data only
    // Width variants (ids >= 16): 0 for the legacy profiles
    int sampleRate = 48000;     // OFDM sample rate: 48 kHz up to 20 kHz channels, 96 kHz .. 1.536 MHz (and more) for wider ones (same 23.4375 Hz spacing and 48 ms symbols)
    bool variantProfile = false;
    bool available = true;      // always true now (kept for callers; there is no width cap any more)
    const char* unavailableReason = "";   // always empty
    SignalVariant variant = SignalVariant::Strong;
    bool stereo = true;         // the audio of a slot is stereo (rates of 16 kbit/s and up)
    int dataSymbols = 49;       // per superframe (the preamble symbol comes on top)
    int pilotDx = 8, pilotDy = 4;
    int bitsPerCell() const { int m = 0; for (int i = 0; i < numLevels; i++) m += levels[i].axisBits; return 2 * m; }
    size_t controlBytes() const { return autoLayers ? kCompactControlBytes : kControlBytes; }
    int groupsPerSuperframe() const { return (dataSymbols + 1) * 6 / 5; }   // 50 symbols x 48 ms / 40 ms = 60
    double channelHz() const { return numCarriers * 48000.0 / 2048; }
    double widthHz() const { return channelHz(); }
    double superframeSeconds() const { return (dataSymbols + 1) * 2304.0 / 48000; }
};

// Ids with bit 7 set are runtime many-station profiles (multiSlotId): built on demand, thrown for when the combination does not fit.
const BroadcastProfile& profileById(ProfileId id);
// Throws std::invalid_argument with the reason when the profile is not available (never for the profiles of the table; kept for callers).
void requireAvailable(const BroadcastProfile& p);
const std::vector<ProfileId>& allProfiles();

// ---- adjustable many-station profiles --------------------------------------------------------------------------------
// N stations (1..kMaxStations) share one channel, each at a net audio rate of 1, 2, 4, 8, 16, 32 or 54 kbit/s (the K72 entry, now 54 kbit/s: the stereo profile, N = 1 only).
// Every station is one slot (compact control block, mono audio sized by the level capacities; K72 is the 1x54 stereo profile). The
// occupied width is derived: the smallest numerology width in which every station's slot carries its rate plus the control block, at
// most kMaxChannelHz, so it grows with N and the rate. The profile byte of the control block is 0x80 | rate << 4 | (N - 1), so a
// receiver learns N and the rate from any slot's control block.
enum class StationRate : uint8_t { K1 = 0, K2 = 1, K4 = 2, K8 = 3, K16 = 4, K32 = 5, K72 = 6 };
constexpr int kMaxStations = 16;
constexpr double kMaxChannelHz = 30000.0;
constexpr int kNumStationRates = 7;
inline int stationRateKbps(StationRate r) { static const int v[7] = {1, 2, 4, 8, 16, 32, 54}; return v[(int)r % 7]; }
inline ProfileId multiSlotId(int stations, StationRate r) { return (ProfileId)(0x80 | ((int)r & 7) << 4 | ((stations - 1) & 15)); }
inline bool isMultiSlotId(ProfileId id) { return ((int)id & 0x80) != 0; }
inline int multiSlotStations(ProfileId id) { return ((int)id & 15) + 1; }
inline StationRate multiSlotRate(ProfileId id) { return (StationRate)(((int)id >> 4) & 7); }
// Audio engine of a rate. All of them are carried by the layered band-limited music codec today; KV4 (4 kbit/s) and the 1 / 2 kbit/s
// vocoder drop in here (generator and receiver ask codecEngineForRate only).
enum class CodecEngine : uint8_t { MusicTable, Kv4, Kv1 };
inline CodecEngine codecEngineForRate(StationRate r) { return r == StationRate::K4 ? CodecEngine::Kv4 : (r == StationRate::K1 || r == StationRate::K2) ? CodecEngine::Kv1 : CodecEngine::MusicTable; }
// Fills `out` and returns true; false (with the reason in *err) when N / the rate is out of range or the stations do not fit 30 kHz.
bool multiSlotProfile(int stations, StationRate r, BroadcastProfile& out, std::string* err = nullptr);
// Largest N that fits at a rate.
// Decode thresholds of the many-station family, by rate (measured at N = 1 and 2 through test_kaalm_stations with KAALM_MEASURE=1: AWGN, 1.2 kHz
// offset, 30 ppm, 8-bit tuner): the input SNR at which the base level / every level decodes. The levels' code rates depend on the rate only, and
// the carriers carry the same power at every N, so these are used for every N. The profile fields baseThresholdDb / fullThresholdDb hold the same
// numbers in the SNR the receiver reports (input minus 3.5 dB).
struct ManyStationNeed { int baseDb = 0, fullDb = 0; };
ManyStationNeed manyStationThresholds(StationRate r);
int multiSlotMaxStations(StationRate r);
// Profiles the user picks from (the width variants only), for 1..kMaxVariantStations stations: ordered by rate, strong signal before
// weak. Every row is available.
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
