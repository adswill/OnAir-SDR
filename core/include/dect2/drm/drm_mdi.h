// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM Multiplex Distribution Interface (MDI, ETSI TS 102 820) carried in DCP AF packets (ETSI TS 102 821).
// Clean-room implementation for recording the decoded multiplex (FAC, SDC, SDCI and MSC streams) to an .af/.mdi file
// and playing such files back through DrmReceiver (audio, text messages, Journaline, MOT slide show, website and EPG).
#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

class JournalineDecoder;
struct DrmTelemetry;
struct DrmDataView;
struct DrmWebsite;
struct DrmEpgView;
struct DrmSlide;

namespace drm {

struct MdiFrame {
    int mode = -1;                           // 0=A, 1=B, 2=C, 3=D, 4=E (robm tag); -1 unknown
    bool isRsci = false;                     // true when decoded from an RSCI *ptr packet (TS 102 349)
    bool hasDlfc = false;
    uint32_t dlfc = 0;                       // DRM logical frame count (dlfc tag)
    bool hasFac = false;
    std::vector<uint8_t> fac;                // packed FAC bits, MSB first (9 bytes DRM30, 15 bytes DRM+ with 4 trailing zero bits)
    bool hasSdc = false;
    int sdcAfsIndex = 0;                     // 4-bit AFS index from the first byte of the sdc_ tag
    std::vector<uint8_t> sdcData;            // raw SDC data field bytes (without the leading AFS byte or trailing 2-byte CRC)
    bool hasSdci = false;
    int protA = 0, protB = 0;
    int nStreams = 0;
    int lenA[4] = {}, lenB[4] = {};          // bytes per logical frame in part A and part B
    bool hasStream[4] = {};
    std::vector<uint8_t> streams[4];         // part A bytes followed by part B bytes (str0 .. str3 tags)
};

// ETSI TS 102 821 CRC-16-CCITT (polynomial 0x1021, initial value 0xFFFF, output inverted).
// Also used for the 16-bit CRC on the sdc_ tag value (TS 102 820 §5.1.4).
uint16_t afCrc16(const uint8_t* data, size_t len);

// Encode one MdiFrame as a TS 102 821 AF packet carrying TS 102 820 TAG items (*ptr, dlfc, robm, fac_, sdci, sdc_, str0..str3).
std::vector<uint8_t> encodeAfPacket(const MdiFrame& f, uint16_t seq);

// Decode one AF packet (starting at "AF" and ending after its 2-byte CRC when AR.CF is set).
// Validates mandatory tags and exact lengths for DMDI packets; accepts RSCI packets while skipping unknown extension tags.
bool decodeAfPacket(const uint8_t* data, size_t len, MdiFrame& out, uint16_t* seqOut = nullptr, bool* crcOkOut = nullptr);

// Scan and decode all valid AF packets from a recorded .af or .mdi file.
bool readMdiFile(const std::string& path, std::vector<MdiFrame>& out, std::string& err, uint64_t* badPackets = nullptr);

struct MdiRecStats {
    bool active = false;
    bool writing = false;
    std::string path, error;
    uint64_t frames = 0, bytes = 0;
    double seconds = 0;
};

class MdiRecorder {
public:
    static MdiRecorder& instance();
    // sourceId: unique backend id to bind the recording to a single DRM receiver (0 binds to the first source that offers a frame).
    bool start(const std::string& path, std::string& err, uint64_t sourceId = 0);
    void stop();
    bool active() const;
    void offer(const MdiFrame& f, uint64_t sourceId = 0);
    MdiRecStats stats() const;
    MdiRecorder();
    ~MdiRecorder();

    struct Impl;

private:
    std::unique_ptr<Impl> p_;
};

struct MdiPlayStats {
    bool active = false;
    bool loading = false;
    bool paused = false;
    bool ended = false;
    std::string path, error;
    size_t frameIndex = 0;
    size_t totalFrames = 0;
    uint64_t badPackets = 0;
    double positionSecs = 0;
    double durationSecs = 0;
};

class MdiPlayer {
public:
    static MdiPlayer& instance();
    bool start(const std::string& path, std::string& err);
    void stop();
    bool active() const;
    void setPaused(bool paused);
    void seekFrame(size_t index);
    void selectService(int shortId);
    void setVolume(float v);
    void setMuted(bool m);
    void setSilent(bool s);
    MdiPlayStats stats() const;
    bool telemetry(DrmTelemetry& out, uint64_t lastSeq) const;
    bool dataView(int shortId, DrmDataView& out) const;
    bool website(DrmWebsite& out) const;
    bool epgView(int shortId, uint32_t serviceId, DrmEpgView& out) const;
    bool takeSlide(int& shortId, DrmSlide& out);
    JournalineDecoder& journaline();
    bool hasJournaline() const;
    MdiPlayer();
    ~MdiPlayer();

    struct Impl;

private:
    std::unique_ptr<Impl> p_;
};

}  // namespace drm
}  // namespace dect2
