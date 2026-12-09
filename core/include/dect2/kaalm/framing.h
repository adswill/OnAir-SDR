// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M superframe framing: control stream (service table + metadata chunks), picture carousel records and the byte layout of
// one slot's superframe payload.
//
// Slot payload (the concatenated information bytes of its levels, level 0 first):
//   [control block: kControlBytes][audio: layer-major, all groups of layer 0, then layer 1, ...][picture records, whole, 0xFF pad]
// Level boundaries fall wherever the byte capacities say, so level 0 (the most robust bit level) holds the control block and
// the first audio bytes. A picture record or audio packet that straddles a failed level is lost on its own (audio concealed,
// records fail their CRC). The sync symbol of the OFDM frame is the modem's known preamble symbol; the superframe counter and
// the service table travel in the control block.
#pragma once
#include "dect2/kaalm/profile.h"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::kaalm {

uint16_t crc16(const uint8_t* d, size_t n, uint16_t init = 0xFFFF);   // CRC-16/CCITT-FALSE

constexpr size_t kMetaChunkPayload = 32;
constexpr size_t kPictureChunkBytes = 256;
constexpr size_t kPictureRecordBytes = 2 + 2 + 2 + kPictureChunkBytes + 2;   // id, index, count, data, crc16 = 264
constexpr uint16_t kPictureInfoIndex = 0xFFFF;   // record index carrying the picture info instead of JPEG data

// ---- metadata ----------------------------------------------------------------------------------------------------
struct StationMetadata {
    std::string stationName;   // up to 16 characters
    std::string callsign;      // up to 12
    std::string nowPlaying;    // up to 64
    std::string bio;           // up to 200
    std::string country;       // 2 letters
    std::string language;      // 2 letters
    std::vector<uint32_t> alternateFrequenciesHz;   // up to 8, sent as kHz in 24 bits
};
enum class MetaItem : uint8_t { StationName = 1, Callsign = 2, NowPlaying = 3, Bio = 4, CountryLanguage = 5, AltFreq = 6 };
struct MetaChunk {
    MetaItem item = MetaItem::StationName;
    uint8_t total = 0, offset = 0, len = 0;     // bytes of the item, offset of this chunk, bytes in this chunk (<= 32)
    uint8_t data[kMetaChunkPayload] = {};
};
// Chunks of every item; name and callsign first.
// chunkBytes <= 32 (the narrow ladder sends 8).
std::vector<MetaChunk> metadataChunks(const StationMetadata& m, size_t chunkBytes = kMetaChunkPayload);
// Receiver-side accumulator: feed chunks, read back the assembled metadata.
class MetadataAssembler {
public:
    void add(const MetaChunk& c);
    const StationMetadata& metadata() const;
private:
    mutable StationMetadata md_;
    std::array<std::string, 7> buf_;
};

// ---- control block -----------------------------------------------------------------------------------------------
struct ControlBlock {
    uint8_t profile = 0;          // ProfileId
    uint8_t slot = 0, slots = 1;
    uint8_t audioLayers = 0;
    uint8_t audioChannels = 0;    // 1 or 2
    uint32_t superframe = 0;      // counter
    uint32_t utcSeconds = 0;      // UTC at the start of the superframe
    std::string slotName;         // up to 16 characters: service table entry of this slot
    std::string callsign;         // up to 12
    uint16_t pictureBytes = 0;    // bytes of the slot payload holding picture records
    MetaChunk meta;               // one metadata chunk per superframe (len 0 = none)
    std::array<uint8_t, kControlBytes> pack() const;                       // with sync word and CRC-16
    static bool unpack(const uint8_t* d, ControlBlock& out);               // false when the sync word or CRC fails
    // Compact form (kCompactControlBytes) of the narrow audio ladder: sync, profile, 24-bit superframe counter, one 8-byte metadata
    // chunk, CRC-16. Slot name, callsign and the time travel as metadata items; slot 0 of 1, mono.
    std::array<uint8_t, kCompactControlBytes> packCompact() const;
    static bool unpackCompact(const uint8_t* d, ControlBlock& out);
};
// Metadata schedule: the chunk of superframe s. Even superframes cycle the now-playing chunks (each at least every 9.6 s), odd ones
// round-robin over all other chunks (the service table in every control block already repeats slot name and callsign).
// guide (guide.h): when not empty, superframes 2 and 3 of every 4 carry its chunks (cycling) instead of the others; items 7 .. 15 are the guide's.
void scheduleMetadata(const std::vector<MetaChunk>& all, uint32_t superframe, ControlBlock& cb, const std::vector<MetaChunk>& guide = {});
// Narrow ladder schedule: name, callsign and country every other superframe (so the station is named within two superframes), the
// rest cycling now-playing and the other items.
// guide: when not empty, superframes 3 and 7 of every 8 carry its chunks (cycling).
void scheduleMetadataCompact(const std::vector<MetaChunk>& all, uint32_t superframe, ControlBlock& cb, const std::vector<MetaChunk>& guide = {});

// ---- pictures ----------------------------------------------------------------------------------------------------
struct Picture {
    uint16_t id = 0;
    std::string title;          // up to 64
    std::string linkText;       // up to 64
    uint8_t contentType = 0;    // 0 = JPEG
    uint8_t displaySeconds = 0; // display time (4 bits used)
    std::vector<uint8_t> data;  // JPEG bytes
};
// Carousel records of all pictures in repeat order: per picture one info record then ceil(size / 256) data records.
std::vector<std::array<uint8_t, kPictureRecordBytes>> pictureRecords(const std::vector<Picture>& pics);
struct PictureRecord { uint16_t id = 0, index = 0, count = 0; std::array<uint8_t, kPictureChunkBytes> data{}; };
bool parsePictureRecord(const uint8_t* d, PictureRecord& out);   // false on CRC failure
// Record layout (264 bytes, big endian): [0-1] picture id, [2-3] record index, [4-5] chunk count of the picture, [6-261] 256 data
// bytes, [262-263] CRC-16/CCITT-FALSE of bytes 0-261. Data records have index 0..count-1 (the last one zero padded to 256 bytes).
// The picture info record has index 0xFFFF (kPictureInfoIndex) and, in its data area: [6-69] title (zero padded, 64), [70-133] link
// text (64), [134] content type (0 = JPEG), [135] display seconds (4 bits), [136-139] size of the picture in bytes (32 bit); the
// rest is zero. The carousel repeats info, chunk 0 .. count-1 per picture, the generator rotating through them over superframes.
// Receiver-side accumulator: feed raw 264-byte records (those failing the CRC are ignored), read back complete pictures. A change of
// chunk count or size for a known id restarts that picture.
class PictureAssembler {
public:
    // Returns true when this record completed a picture.
    bool addRecord(const uint8_t* rec);
    size_t completeCount() const { return done_.size(); }
    // Pictures in the order they completed; data = exactly `size` JPEG bytes.
    std::vector<Picture> pictures() const;
private:
    struct Entry {
        bool haveInfo = false;
        Picture pic;
        uint32_t size = 0;
        uint16_t count = 0;
        std::vector<std::array<uint8_t, kPictureChunkBytes>> chunks;
        std::vector<uint8_t> have;
        int got = 0;
        bool complete() const { return haveInfo && count > 0 && got == (int)count; }
    };
    std::vector<std::pair<uint16_t, Entry>> e_;
    std::vector<uint16_t> done_;
    Entry& entry(uint16_t id);
};

// ---- slot payload ------------------------------------------------------------------------------------------------
struct SlotPayloadLayout {
    size_t total = 0;          // payload bytes (sum of level capacities)
    size_t controlOff = 0, audioOff = 0, audioBytes = 0, pictureOff = 0, pictureBytes = 0;   // pictureBytes = whole records that fit
    bool fits = false;         // control + audio fit
    // strict = true: every audio layer (all groups, layer-major) and the control block lie entirely inside one level, base layer
    // in level 0 with the control block; layerOff[l] is the payload offset of layer l. Padding (0xFF) fills the rest of a level.
    // strict = false (the profile's levels are too small for that): layers follow each other from audioOff and may straddle levels.
    bool strict = false;
    size_t layerOff[kMaxLevels + 4] = {};
    size_t layerLen[kMaxLevels + 4] = {};   // bytes of layer l: groups x layerBytes
    std::vector<size_t> pictureRecOff;      // payload offset of every whole picture record (each inside one level)
};
SlotPayloadLayout slotPayloadLayout(const BroadcastProfile& p, const SlotBudget& b);
// Cut a payload into per-level byte vectors (level capacities of the budget) and back.
std::vector<std::vector<uint8_t>> splitIntoLevels(const std::vector<uint8_t>& payload, const SlotBudget& b);
std::vector<uint8_t> joinLevels(const std::vector<std::vector<uint8_t>>& levels);
// Audio packets in layer-major order <-> groups[g][layer].
std::vector<uint8_t> packAudio(const std::vector<std::vector<Packet>>& groups, int layers);
void unpackAudio(const uint8_t* d, size_t n, const ProfileInfo& info, int layers, int groups, std::vector<std::vector<Packet>>& out);

}  // namespace dect2::kaalm
