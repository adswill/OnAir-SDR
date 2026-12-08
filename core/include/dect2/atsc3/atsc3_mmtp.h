// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The MMTP service transport of ATSC 3.0 (A/331; protocol and signalling syntax of ISO/IEC 23008-1). Three layers:
//   1. packet, payload and signalling readers;
//   2. ISO BMFF handling of an MPU: the metadata becomes an init segment of the media track, each movie fragment a moof + mdat,
//      and a fragment with samples missing is cut down to what a decoder can still use;
//   3. MmtpService, which takes the datagrams of one service and hands fragmented MP4 to the remuxer.
// Every reader checks each length against the buffer and returns false rather than read past it.
#pragma once
#include "atsc3_ip.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace dect2 {
namespace atsc3 {

// ---- 1. wire formats
enum MmtpPayloadType { MmtpMpu = 0, MmtpGenericObject = 1, MmtpSignalling = 2, MmtpRepair = 3 };

// The packet header. Version 1 differs from version 0 in the place of the X and R flags, has a four-bit type, and carries two more
// bytes of quality-of-service fields after the sequence number and counter. `payload` points into the parsed buffer.
struct MmtpPacket {
    int version = 0;
    bool counterFlag = false, extensionFlag = false, rap = false;
    int fecType = 0, type = 0;
    uint16_t packetId = 0;
    uint32_t timestamp = 0, sequence = 0, counter = 0;
    const uint8_t* payload = nullptr;
    size_t payloadSize = 0;
};
bool parseMmtpPacket(const uint8_t* data, size_t size, MmtpPacket& p);
// The reverse, for tests. `ext` is the body of the header extension, written when p.extensionFlag is set.
std::vector<uint8_t> makeMmtpPacket(const MmtpPacket& p, const std::vector<uint8_t>& payload, const std::vector<uint8_t>& ext = {});

enum MpuFragmentType { MpuMetadata = 0, MpuMovieFragment = 1, MpuMfu = 2 };
// The payload of an MPU mode packet. `units` are the data units (several only when aggregated), pointing into the parsed buffer.
struct MpuPayload {
    int fragmentType = 0;
    bool timed = true, aggregated = false;
    int fragmentation = 0;       // 0 whole, 1 first, 2 middle, 3 last
    int fragmentCounter = 0;     // how many further pieces of this data unit follow
    uint32_t mpuSequence = 0;
    std::vector<std::pair<const uint8_t*, size_t>> units;
};
bool parseMpuPayload(const uint8_t* data, size_t size, MpuPayload& m);

// The header of a timed media data unit: which sample of which movie fragment, and where in that sample its media bytes go.
constexpr size_t kMfuHeaderBytes = 14;
struct MfuHeader { uint32_t fragmentSequence = 0, sample = 0, offset = 0; int priority = 0, dependencyCounter = 0; };
bool parseMfuHeader(const uint8_t* data, size_t size, MfuHeader& h);

struct SignallingMessage { int id = 0, version = 0; std::vector<uint8_t> payload; };
// `data` is what follows the two-byte signalling payload header (a message split over packets already joined).
bool parseSignallingMessages(const uint8_t* data, size_t size, bool aggregated, bool longLength, std::vector<SignallingMessage>& out);

struct MmtpAsset {
    std::string id, type;                  // asset_id bytes; asset_type as four characters
    std::vector<uint16_t> packetIds;       // the locations inside this MMTP flow
    std::vector<std::pair<uint32_t, uint64_t>> mpuTimes;   // MPU sequence number, 64-bit NTP presentation time
};
struct MpTable {
    int tableId = 0, version = 0, mode = 0;
    std::string packageId;
    std::vector<MmtpAsset> assets;
};
bool parseMpTable(const uint8_t* data, size_t size, MpTable& t);   // the payload of an MPT message (ids 0x11 to 0x20)
std::string assetKind(const std::string& type);                    // "video", "audio", "subtitles", else the type

// ---- 2. MPUs as fragmented MP4
// From the MPU metadata (ftyp, mmpu, moov): the media track and an init segment holding that track only. The MMT hint track and the
// mmpu box (which changes with every MPU) are left out.
struct MpuInit {
    std::string handler;                   // "vide", "soun", ...
    uint32_t trackId = 0, timescale = 0;
    uint32_t trexDuration = 0, trexSize = 0, trexFlags = 0;
    uint32_t hintTrackId = 0, hintTrexSize = 0;
    int nalLengthSize = 0, maxTemporalId = -1;   // from hvcC; -1 when not HEVC or not stated
    std::vector<uint8_t> init;
};
bool readMpuMetadata(const uint8_t* data, size_t size, MpuInit& out);

// A table that announces more than this is refused as a whole.
constexpr uint32_t kMpuMaxSamples = 4096;
constexpr uint32_t kMpuMaxSampleBytes = 8u << 20;
constexpr size_t kMpuMaxBytes = 32u << 20;

// One movie fragment, media track only, with every per-sample value resolved from trun, tfhd or trex.
struct MpuFragment {
    uint32_t sequence = 0;                 // mfhd sequence number
    uint32_t trackId = 0, descriptionIndex = 0;   // 0: tfhd names no sample description
    std::vector<uint32_t> sizes, durations, flags;   // bit 16 of a flags word: not a sync sample
    std::vector<int64_t> compositionOffsets;
    bool hasCompositionOffsets = false;
    uint32_t hintSize = 0;                 // bytes of hint sample in front of the media in each data unit's first piece
    uint64_t mediaBytes = 0;
    uint32_t trunFlags = 0;                // tr_flags of the trun that is written for these samples
    std::vector<uint8_t> trunEntries;      // and its per-sample entries
    std::vector<uint8_t> trafOther;        // other boxes of the media traf, copied through
};
// `data` is a moof, possibly followed by the header of its mdat.
bool readMpuFragment(const uint8_t* data, size_t size, const MpuInit& init, MpuFragment& out);
// moof + mdat; `media` holds the samples back to back.
std::vector<uint8_t> buildMediaSegment(const MpuFragment& f, uint32_t fragmentNumber, uint64_t baseTime, const std::vector<uint8_t>& media);

// HEVC: 1 when no other picture needs this one (a sub-layer non-reference picture of the top sub-layer), 0 when one may, -1 when it
// cannot be told from the bytes given (the start of the sample).
int sampleDisposable(const uint8_t* data, size_t size, const MpuInit& init);
// Which samples to play when only those marked in `whole` are complete. A missing sample that others may need stops output until the
// next sync sample. When `gapAfter` and the fragment ends in samples left out, kept pictures that would be shown after one of those are
// left out too, as a tail in decode order. A video track that marks no sample as non-sync counts as sync at its first sample only.
std::vector<char> playableSamples(const MpuFragment& f, const std::string& handler, const std::vector<char>& whole, const std::vector<char>& disposable,
                                  bool gapAfter);
// `f` with the samples marked in `keep`. The duration of a removed sample goes to the kept one before it, so decode times stay; `lead`
// is the duration removed ahead of the first kept sample. Boxes that index samples are dropped, sdtp is cut to match. False: none kept.
bool keepSamples(const MpuFragment& f, const std::vector<char>& keep, MpuFragment& out, uint64_t& lead);

// ---- 3. one service
struct MmtpStats {
    long packets = 0, bad = 0, signalling = 0, mpts = 0, nonTimed = 0;
    long late = 0, seqRejected = 0, seqRestarts = 0;   // packets of a finished MPU, stray MPU numbers, accepted jumps of the numbering
    long mpusDelivered = 0, mpusDropped = 0, mpusRepaired = 0;
    long fragmentsDelivered = 0, fragmentsLost = 0, fragmentsRepaired = 0;
    long samplesLost = 0, samplesCut = 0;              // incomplete, and complete but unusable
    long initsDelivered = 0, assetsSkipped = 0, moofsRebuilt = 0;
};

class MmtpService {
public:
    MmtpService(uint32_t srcIp, uint32_t dstIp, int dstPort);   // the session the SLT gives for the service; srcIp 0: any
    ~MmtpService();
    // Any UDP datagram; true when it belongs to this session. One thread at a time; the other members are safe from any thread.
    bool push(const UdpDatagram& d);

    bool ready() const;                     // an init segment has gone out
    std::vector<MmtpAsset> assets() const;
    MmtpStats stats() const;
    void setAlignBySequence(bool on);       // place assets by MPU number even when presentation times are signalled

    // Both are set before the first push and called from it, with no lock held. onAsset comes once per video or audio packet id, ahead
    // of that asset's first object. handler is "vide" or "soun". Until an MP table is read, assets are taken from the metadata of their
    // MPUs, and the asset given to onAsset holds the packet id only.
    std::function<void(uint16_t packetId, const std::string& handler, bool init, const std::vector<uint8_t>& data)> onObject;
    std::function<void(uint16_t packetId, const MmtpAsset& asset)> onAsset;

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace atsc3
} // namespace dect2
