// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM MDI protocol encoding/decoding (ETSI TS 102 820 / TS 102 821), recorder and indexed streaming file player.
#include "dect2/drm/drm_mdi.h"
#include "dect2/common/diag.h"
#include "dect2/common/incognito.h"
#include "dect2/common/thread_name.h"
#include "dect2/drm/drm_defs.h"
#include "dect2/drm/drm_rx.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>

namespace dect2 {
namespace drm {

namespace {

inline std::filesystem::path utf8Path(const std::string& p) {
    return std::filesystem::path(std::u8string(p.begin(), p.end()));
}

inline void putBe16(std::vector<uint8_t>& out, uint16_t v) {
    out.push_back((uint8_t)((v >> 8) & 0xFF));
    out.push_back((uint8_t)(v & 0xFF));
}

inline void putBe32(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back((uint8_t)((v >> 24) & 0xFF));
    out.push_back((uint8_t)((v >> 16) & 0xFF));
    out.push_back((uint8_t)((v >> 8) & 0xFF));
    out.push_back((uint8_t)(v & 0xFF));
}

inline uint16_t getBe16(const uint8_t* p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

inline uint32_t getBe32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

inline void putTag(std::vector<uint8_t>& payload, const char tag[4], const uint8_t* data, size_t byteLen, uint32_t bitLen) {
    payload.insert(payload.end(), tag, tag + 4);
    putBe32(payload, bitLen);
    if (byteLen > 0) payload.insert(payload.end(), data, data + byteLen);
}

inline double frameDurationSecs(int mode) {
    return mode == kModeE ? 0.1 : 0.4;
}

enum TagBit : uint32_t {
    kTagPtr  = 1u << 0,
    kTagDlfc = 1u << 1,
    kTagRobm = 1u << 2,
    kTagFac  = 1u << 3,
    kTagSdci = 1u << 4,
    kTagSdc  = 1u << 5,
    kTagStr0 = 1u << 6,
};

constexpr size_t kMaxAfPayloadBytes = 1024 * 1024;
constexpr size_t kMaxIndexedFrames = 2000000;  // safety cap (~222 h of DRM30 or ~55 h of DRM+)

}  // namespace

uint16_t afCrc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return (uint16_t)(crc ^ 0xFFFF);
}

std::vector<uint8_t> encodeAfPacket(const MdiFrame& f, uint16_t seq) {
    std::vector<uint8_t> payload;
    payload.reserve(1024);

    // *ptr: protocol "DMDI", version 1.0 (TS 102 820 §5.1.1)
    const uint8_t ptr[8] = {'D', 'M', 'D', 'I', 0x00, 0x01, 0x00, 0x00};
    putTag(payload, "*ptr", ptr, sizeof(ptr), 64);

    // dlfc: 32-bit logical frame count (TS 102 820 §5.1.2)
    uint8_t dlfc[4] = {
        (uint8_t)((f.dlfc >> 24) & 0xFF),
        (uint8_t)((f.dlfc >> 16) & 0xFF),
        (uint8_t)((f.dlfc >> 8) & 0xFF),
        (uint8_t)(f.dlfc & 0xFF),
    };
    putTag(payload, "dlfc", dlfc, sizeof(dlfc), 32);

    // fac_: 72 bits DRM30 (9 bytes) or 120 bits DRM+ (116 FAC bits + 4 zero alignment bits, TS 102 820 §5.1.3)
    if (f.hasFac && !f.fac.empty()) {
        if (f.mode == kModeE) {
            uint8_t facE[15] = {};
            const size_t n = std::min<size_t>(f.fac.size(), sizeof(facE));
            std::copy_n(f.fac.data(), n, facE);
            facE[14] &= 0xF0;
            putTag(payload, "fac_", facE, sizeof(facE), 120u);
        } else if (f.fac.size() >= 9) {
            putTag(payload, "fac_", f.fac.data(), 9, 72u);
        }
    }

    // sdci: 1-byte protection flags + 3 bytes per stream (12-bit lenA, 12-bit lenB) (TS 102 820 §5.1.5)
    if (f.hasSdci && f.nStreams > 0) {
        const int n = std::min(4, f.nStreams);
        std::vector<uint8_t> sdci;
        sdci.reserve((size_t)(1 + 3 * n));
        sdci.push_back((uint8_t)(((f.protA & 0x03) << 2) | (f.protB & 0x03)));
        for (int i = 0; i < n; ++i) {
            const uint32_t a = (uint32_t)(f.lenA[i] & 0xFFF);
            const uint32_t b = (uint32_t)(f.lenB[i] & 0xFFF);
            const uint32_t v = (a << 12) | b;
            sdci.push_back((uint8_t)((v >> 16) & 0xFF));
            sdci.push_back((uint8_t)((v >> 8) & 0xFF));
            sdci.push_back((uint8_t)(v & 0xFF));
        }
        putTag(payload, "sdci", sdci.data(), sdci.size(), (uint32_t)(sdci.size() * 8));
    }

    // sdc_: 1 byte (4 zero bits + 4-bit AFS index) + SDC data field + 2-byte CRC-16 (TS 102 820 §5.1.4)
    if (f.hasSdc && !f.sdcData.empty()) {
        std::vector<uint8_t> sdc;
        sdc.reserve(1 + f.sdcData.size() + 2);
        sdc.push_back((uint8_t)(f.sdcAfsIndex & 0x0F));
        sdc.insert(sdc.end(), f.sdcData.begin(), f.sdcData.end());
        putBe16(sdc, afCrc16(sdc.data(), sdc.size()));
        putTag(payload, "sdc_", sdc.data(), sdc.size(), (uint32_t)(sdc.size() * 8));
    }

    // robm: 0=A, 1=B, 2=C, 3=D, 4=E
    if (f.mode >= 0 && f.mode <= kModeE) {
        const uint8_t robm = (uint8_t)f.mode;
        putTag(payload, "robm", &robm, 1, 8);
    }

    // str0 .. str3: MSC logical frame bytes (part A then part B)
    for (int i = 0; i < 4; ++i) {
        if (!f.hasStream[i] || f.streams[i].empty()) continue;
        const char tag[4] = {'s', 't', 'r', (char)('0' + i)};
        putTag(payload, tag, f.streams[i].data(), f.streams[i].size(), (uint32_t)(f.streams[i].size() * 8));
    }

    std::vector<uint8_t> pkt;
    pkt.reserve(12 + payload.size());
    pkt.push_back('A');
    pkt.push_back('F');
    putBe32(pkt, (uint32_t)payload.size());
    putBe16(pkt, seq);
    pkt.push_back(0x90);  // CF=1, MAJ=1, MIN=0
    pkt.push_back('T');   // TAG packet
    pkt.insert(pkt.end(), payload.begin(), payload.end());
    putBe16(pkt, afCrc16(pkt.data(), pkt.size()));
    return pkt;
}

bool decodeAfPacket(const uint8_t* data, size_t len, MdiFrame& out, uint16_t* seqOut, bool* crcOkOut) {
    if (crcOkOut) *crcOkOut = false;
    if (!data || len < 12) return false;
    if (data[0] != 'A' || data[1] != 'F') return false;
    const uint32_t payloadLen = getBe32(data + 2);
    if (payloadLen > kMaxAfPayloadBytes || 10 + (size_t)payloadLen + 2 > len) return false;
    const uint16_t seq = getBe16(data + 6);
    const uint8_t ar = data[8];
    const uint8_t pt = data[9];
    if (pt != 'T') return false;

    const bool hasCrc = (ar & 0x80) != 0;
    const uint16_t storedCrc = getBe16(data + 10 + payloadLen);
    bool crcOk = true;
    if (hasCrc) {
        const uint16_t calc = afCrc16(data, 10 + payloadLen);
        crcOk = (storedCrc == calc);
    } else if (storedCrc != 0) {
        // ETSI TS 102 821 §6.1: when CF=0 the CRC field shall be zero.
        crcOk = false;
    }
    if (crcOkOut) *crcOkOut = crcOk;
    if (seqOut) *seqOut = seq;
    if (!crcOk) return false;

    MdiFrame f;
    bool isDmdi = false;
    bool isRsci = false;
    uint32_t seen = 0;
    uint32_t facBitLen = 0;
    uint32_t strBitLen[4] = {};

    size_t pos = 10;
    const size_t end = 10 + payloadLen;
    while (pos + 8 <= end) {
        const char* tag = reinterpret_cast<const char*>(data + pos);
        const uint32_t bitLen = getBe32(data + pos + 4);
        const size_t byteLen = ((size_t)bitLen + 7) / 8;
        pos += 8;
        if (pos + byteLen > end) return false;
        const uint8_t* val = data + pos;
        pos += byteLen;

        if (std::memcmp(tag, "*ptr", 4) == 0) {
            if (seen & kTagPtr) return false;
            seen |= kTagPtr;
            if (bitLen != 64) return false;
            if (std::memcmp(val, "DMDI", 4) == 0) {
                const uint16_t maj = getBe16(val + 4);
                const uint16_t min = getBe16(val + 6);
                // TS 102 820 §5.1.1: revision 1.x (and 0.0 for legacy DRM30).
                if (maj != 1 && !(maj == 0 && min == 0)) return false;
                isDmdi = true;
            } else if (std::memcmp(val, "RSCI", 4) == 0) {
                isRsci = true;
            } else {
                return false;
            }
        } else if (std::memcmp(tag, "dlfc", 4) == 0) {
            if ((seen & kTagDlfc) || bitLen != 32) return false;
            seen |= kTagDlfc;
            f.hasDlfc = true;
            f.dlfc = getBe32(val);
        } else if (std::memcmp(tag, "robm", 4) == 0) {
            if ((seen & kTagRobm) || bitLen != 8) return false;
            seen |= kTagRobm;
            const int m = val[0];
            if (m > kModeE) return false;
            f.mode = m;
        } else if (std::memcmp(tag, "fac_", 4) == 0) {
            if (seen & kTagFac) return false;
            seen |= kTagFac;
            if (bitLen != 72 && bitLen != 120) return false;
            facBitLen = bitLen;
            f.hasFac = true;
            f.fac.assign(val, val + byteLen);
        } else if (std::memcmp(tag, "sdci", 4) == 0) {
            if (seen & kTagSdci) return false;
            seen |= kTagSdci;
            if ((bitLen % 8) != 0 || byteLen < 4 || ((byteLen - 1) % 3) != 0) return false;
            if ((val[0] & 0xF0) != 0) return false;  // TS 102 820 §5.1.5 reserved upper nibble
            const int n = (int)((byteLen - 1) / 3);
            if (n < 1 || n > 4) return false;
            f.hasSdci = true;
            f.protA = (val[0] >> 2) & 0x03;
            f.protB = val[0] & 0x03;
            f.nStreams = n;
            for (int i = 0; i < n; ++i) {
                const uint32_t v = ((uint32_t)val[1 + 3 * i] << 16) | ((uint32_t)val[2 + 3 * i] << 8) | val[3 + 3 * i];
                f.lenA[i] = (int)((v >> 12) & 0xFFF);
                f.lenB[i] = (int)(v & 0xFFF);
            }
        } else if (std::memcmp(tag, "sdc_", 4) == 0) {
            if (seen & kTagSdc) return false;
            seen |= kTagSdc;
            if ((bitLen % 8) != 0 || byteLen < 4) return false;
            if ((val[0] & 0xF0) != 0) return false;  // TS 102 820 §5.1.4 reserved upper nibble
            const uint16_t storedSdcCrc = getBe16(val + byteLen - 2);
            const uint16_t calcSdcCrc = afCrc16(val, byteLen - 2);
            if (storedSdcCrc != calcSdcCrc) return false;
            f.hasSdc = true;
            f.sdcAfsIndex = val[0] & 0x0F;
            f.sdcData.assign(val + 1, val + byteLen - 2);
        } else if (tag[0] == 's' && tag[1] == 't' && tag[2] == 'r' && tag[3] >= '0' && tag[3] <= '3') {
            const int idx = tag[3] - '0';
            const uint32_t bit = kTagStr0 << idx;
            if (seen & bit) return false;
            seen |= bit;
            if ((bitLen % 8) != 0) return false;
            strBitLen[idx] = bitLen;
            f.hasStream[idx] = true;
            f.streams[idx].assign(val, val + byteLen);
        }
        // Unknown extension tags (e.g. RSCI rsn_, rdop, rdel, loff) are safely ignored.
    }

    // TS 102 821 §5.1: ignore 1..7 trailing padding bytes after the last TAG item.

    if (!isDmdi && !isRsci) return false;
    f.isRsci = isRsci;

    // Cross-tag consistency checks.
    if (f.hasFac && (seen & kTagRobm)) {
        if (f.mode == kModeE) {
            if (facBitLen != 120 || (f.fac[14] & 0x0F) != 0) return false;
        } else {
            if (facBitLen != 72) return false;
        }
    }

    if (isDmdi) {
        // ETSI TS 102 820 §5.1 mandatory tags for DMDI packets.
        const uint32_t mandatory = kTagPtr | kTagDlfc | kTagRobm | kTagFac | kTagSdci;
        if ((seen & mandatory) != mandatory) return false;
    }

    if (f.hasSdci) {
        for (int i = 0; i < 4; ++i) {
            const size_t expected = i < f.nStreams ? (size_t)(f.lenA[i] + f.lenB[i]) : 0;
            if (f.hasStream[i]) {
                if (i >= f.nStreams) {
                    // TS 102 820 Table 1: zero-length strN tag is permitted for absent streams.
                    if (strBitLen[i] != 0) return false;
                    f.hasStream[i] = false;
                    continue;
                }
                if (strBitLen[i] / 8 != expected || f.streams[i].size() != expected) return false;
            } else if (isDmdi && i < f.nStreams && expected > 0) {
                // TS 102 820 §5.1.7: declared nonempty stream must be present in DMDI packets.
                return false;
            }
        }
    }

    out = std::move(f);
    return true;
}

bool readMdiFile(const std::string& path, std::vector<MdiFrame>& out, std::string& err, uint64_t* badPackets) {
    out.clear();
    if (badPackets) *badPackets = 0;
    if (path.empty()) {
        err = "no file name";
        return false;
    }
    std::ifstream ifs(utf8Path(path), std::ios::binary | std::ios::ate);
    if (!ifs) {
        err = "cannot open file: " + path;
        return false;
    }
    const std::streamsize sz = ifs.tellg();
    if (sz < 12) {
        err = "file is too small to contain an MDI AF packet";
        return false;
    }
    ifs.seekg(0, std::ios::beg);
    std::vector<uint8_t> buf((size_t)sz);
    if (!ifs.read(reinterpret_cast<char*>(buf.data()), sz)) {
        err = "failed reading file: " + path;
        return false;
    }

    size_t pos = 0;
    uint64_t bad = 0;
    while (pos + 12 <= buf.size()) {
        if (buf[pos] != 'A' || buf[pos + 1] != 'F') {
            ++pos;
            continue;
        }
        const uint32_t payloadLen = getBe32(buf.data() + pos + 2);
        const size_t pktLen = 10 + (size_t)payloadLen + 2;
        if (payloadLen > kMaxAfPayloadBytes || pos + pktLen > buf.size()) {
            ++bad;
            pos += 2;
            continue;
        }
        MdiFrame f;
        bool crcOk = false;
        if (decodeAfPacket(buf.data() + pos, pktLen, f, nullptr, &crcOk)) {
            out.push_back(std::move(f));
            pos += pktLen;
        } else {
            ++bad;
            pos += crcOk ? pktLen : 2;
        }
    }
    if (badPackets) *badPackets = bad;
    if (out.empty()) {
        err = "no valid MDI AF packets found";
        return false;
    }
    return true;
}

// ---------------------------------------------------------------- MdiRecorder

struct MdiRecorder::Impl {
    mutable std::mutex mu;
    std::atomic<bool> active{false};
    std::string path, error;
    dect2::SaveStream ofs;
    uint64_t boundSource = 0;
    uint16_t seq = 0;
    uint64_t frames = 0, bytes = 0;
    double seconds = 0;

    void closeLocked() {
        if (ofs.is_open()) {
            ofs.flush();
            const bool flushFailed = ofs.fail();
            ofs.close();
            if (flushFailed || ofs.fail()) {
                if (error.empty()) error = "flushing or closing the recording file failed";
                DIAG_ERROR(381225, "Closing the DRM MDI recording %s failed.", path.c_str());
            }
        }
    }
};

MdiRecorder& MdiRecorder::instance() {
    static MdiRecorder* r = new MdiRecorder();  // stopped deterministically by exitstop in desktop app
    return *r;
}

MdiRecorder::MdiRecorder() : p_(new Impl) {}
MdiRecorder::~MdiRecorder() { stop(); }

bool MdiRecorder::start(const std::string& path, std::string& err, uint64_t sourceId) {
    if (!incognito::maySave()) {
        err = incognito::kNoSave;
        std::lock_guard<std::mutex> lk(p_->mu);
        p_->active.store(false, std::memory_order_release);
        p_->error = err;
        return false;
    }
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->closeLocked();
    p_->path.clear();
    p_->error.clear();
    p_->boundSource = sourceId;
    p_->seq = 0;
    p_->frames = 0;
    p_->bytes = 0;
    p_->seconds = 0;
    if (path.empty()) {
        err = "no file name";
        p_->active.store(false, std::memory_order_release);
        return false;
    }
    p_->path = path;
    p_->active.store(true, std::memory_order_release);
    return true;
}

void MdiRecorder::stop() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->active.store(false, std::memory_order_release);
    p_->closeLocked();
}

bool MdiRecorder::active() const {
    return p_->active.load(std::memory_order_acquire);
}

void MdiRecorder::offer(const MdiFrame& f, uint64_t sourceId) {
    if (!p_->active.load(std::memory_order_acquire)) return;
    std::lock_guard<std::mutex> lk(p_->mu);
    if (!p_->active.load(std::memory_order_relaxed)) return;
    if (p_->boundSource == 0 && sourceId != 0) {
        p_->boundSource = sourceId;
    } else if (p_->boundSource != 0 && sourceId != p_->boundSource) {
        return;  // ignore frames from unrelated DRM receivers
    }
    if (!p_->ofs.is_open()) {
        p_->ofs.open(utf8Path(p_->path), std::ios::binary | std::ios::trunc);
        if (!p_->ofs) {
            p_->error = "cannot create file: " + p_->path;
            p_->active.store(false, std::memory_order_release);
            DIAG_ERROR(381223, "The DRM MDI recording %s could not be started: %s.", p_->path.c_str(), p_->error.c_str());
            return;
        }
    }
    const std::vector<uint8_t> pkt = encodeAfPacket(f, p_->seq++);
    p_->ofs.write(reinterpret_cast<const char*>(pkt.data()), (std::streamsize)pkt.size());
    if (!p_->ofs) {
        p_->error = "writing failed (the disk may be full)";
        p_->closeLocked();
        p_->active.store(false, std::memory_order_release);
        DIAG_ERROR(381221, "Writing the DRM MDI recording %s failed, so the recording stops.", p_->path.c_str());
        return;
    }
    p_->frames++;
    p_->bytes += pkt.size();
    p_->seconds += frameDurationSecs(f.mode);
}

MdiRecStats MdiRecorder::stats() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    MdiRecStats s;
    s.active = p_->active.load(std::memory_order_acquire);
    s.writing = p_->ofs.is_open();
    s.path = p_->path;
    s.error = p_->error;
    s.frames = p_->frames;
    s.bytes = p_->bytes;
    s.seconds = p_->seconds;
    return s;
}

// ---------------------------------------------------------------- MdiPlayer (indexed background loader + streaming reader)

struct MdiPlayer::Impl {
    struct FrameRef {
        uint64_t offset = 0;
        uint32_t length = 0;
        double startSecs = 0;
        int8_t mode = -1;
        bool hasDlfc = false;
        uint32_t dlfc = 0;
        bool hasFac = false;
        bool hasSdc = false;
        bool hasSdci = false;
    };

    std::mutex lifecycleMu;
    mutable std::mutex mu;
    std::atomic<bool> active{false};
    std::atomic<bool> loading{false};
    std::atomic<bool> paused{false};
    std::atomic<bool> ended{false};
    std::atomic<bool> stopReq{false};
    std::atomic<int64_t> seekReq{-1};
    std::atomic<size_t> frameIndex{0};
    std::string path, error;
    std::vector<FrameRef> index;
    double durationSecs = 0;
    uint64_t badPackets = 0;
    std::ifstream ifs;
    DrmReceiver rx;
    std::thread worker;

    void joinWorker() {
        stopReq.store(true, std::memory_order_release);
        if (worker.joinable()) worker.join();
    }

    bool readFrameAt(size_t i, MdiFrame& out) {
        if (i >= index.size() || !ifs.is_open()) return false;
        const FrameRef& ref = index[i];
        std::vector<uint8_t> buf(ref.length);
        ifs.clear();
        ifs.seekg((std::streamoff)ref.offset, std::ios::beg);
        if (!ifs.read(reinterpret_cast<char*>(buf.data()), (std::streamsize)ref.length)) return false;
        return decodeAfPacket(buf.data(), buf.size(), out, nullptr, nullptr);
    }

    bool buildIndex(const std::string& filePath, std::string& errOut) {
        std::ifstream scan(utf8Path(filePath), std::ios::binary | std::ios::ate);
        if (!scan) {
            errOut = "cannot open file: " + filePath;
            return false;
        }
        const std::streamsize fsz = scan.tellg();
        if (fsz < 12) {
            errOut = "file is too small to contain an MDI AF packet";
            return false;
        }
        scan.seekg(0, std::ios::beg);

        std::vector<FrameRef> refs;
        std::vector<uint8_t> hdr(10);
        std::vector<uint8_t> pktBuf;
        uint64_t pos = 0;
        const uint64_t total = (uint64_t)fsz;
        uint64_t bad = 0;
        double t = 0;

        bool haveLastDlfc = false;
        uint32_t lastDlfc = 0;
        while (pos + 12 <= total && refs.size() < kMaxIndexedFrames) {
            if (stopReq.load(std::memory_order_acquire)) return false;
            scan.clear();
            scan.seekg((std::streamoff)pos, std::ios::beg);
            if (!scan.read(reinterpret_cast<char*>(hdr.data()), 10)) break;
            if (hdr[0] != 'A' || hdr[1] != 'F') {
                ++pos;
                continue;
            }
            const uint32_t payloadLen = getBe32(hdr.data() + 2);
            const uint64_t pktLen = 10 + (uint64_t)payloadLen + 2;
            if (payloadLen > kMaxAfPayloadBytes || pos + pktLen > total) {
                ++bad;
                pos += 2;
                continue;
            }
            pktBuf.resize((size_t)pktLen);
            std::copy(hdr.begin(), hdr.end(), pktBuf.begin());
            if (!scan.read(reinterpret_cast<char*>(pktBuf.data() + 10), (std::streamsize)(pktLen - 10))) break;

            MdiFrame f;
            bool crcOk = false;
            if (decodeAfPacket(pktBuf.data(), pktBuf.size(), f, nullptr, &crcOk)) {
                if (f.hasDlfc && haveLastDlfc && f.dlfc == lastDlfc) {
                    // Deduplicate repeated dlfc packets so duration and playback timing stay accurate.
                    pos += pktLen;
                    continue;
                }
                FrameRef r;
                r.offset = pos;
                r.length = (uint32_t)pktLen;
                r.startSecs = t;
                r.mode = (int8_t)f.mode;
                r.hasDlfc = f.hasDlfc;
                r.dlfc = f.dlfc;
                r.hasFac = f.hasFac;
                r.hasSdc = f.hasSdc;
                r.hasSdci = f.hasSdci;
                if (f.hasDlfc) {
                    if (haveLastDlfc) {
                        const uint32_t delta = f.dlfc - lastDlfc;
                        if (delta >= 0x80000000u && delta > (uint32_t)-32) {
                            // Small backward reorder: deduplicate inside the tail window before inserting.
                            size_t ins = refs.size();
                            bool dup = false;
                            while (ins > 0 && refs[ins - 1].hasDlfc) {
                                const uint32_t d = refs[ins - 1].dlfc - f.dlfc;
                                if (d == 0) { dup = true; break; }
                                if (d >= 0x80000000u) break;
                                --ins;
                            }
                            if (!dup) refs.insert(refs.begin() + (ptrdiff_t)ins, r);
                            pos += pktLen;
                            continue;
                        }
                    }
                    lastDlfc = f.dlfc;
                    haveLastDlfc = true;
                }
                refs.push_back(r);
                t += frameDurationSecs(f.mode);
                pos += pktLen;
            } else {
                ++bad;
                pos += crcOk ? pktLen : 2;
            }
        }
        // Recompute contiguous start timestamps after any reordering.
        t = 0;
        for (auto& r : refs) {
            r.startSecs = t;
            t += frameDurationSecs(r.mode);
        }

        if (refs.empty()) {
            errOut = "no valid MDI AF packets found";
            return false;
        }
        std::lock_guard<std::mutex> lk(mu);
        index = std::move(refs);
        durationSecs = t;
        badPackets = bad;
        return true;
    }

    void primeContextBefore(size_t targetIdx) {
        // Replay up to the last 60 frames' metadata (latest FAC/SDCI plus up to 12 rotating SDC blocks)
        // in chronological order so labels, languages, time and app info are immediately restored after seeking.
        const size_t windowStart = targetIdx > 60 ? targetIdx - 60 : 0;
        std::vector<size_t> sdcFrames;
        int lastFac = -1;
        int lastSdci = -1;
        for (size_t i = windowStart; i < targetIdx; ++i) {
            if (index[i].hasFac) lastFac = (int)i;
            if (index[i].hasSdci) lastSdci = (int)i;
            if (index[i].hasSdc) sdcFrames.push_back(i);
        }
        if (sdcFrames.size() > 12) sdcFrames.erase(sdcFrames.begin(), sdcFrames.end() - 12);

        if (lastFac >= 0) {
            MdiFrame f;
            if (readFrameAt((size_t)lastFac, f)) {
                for (int k = 0; k < 4; ++k) f.hasStream[k] = false;
                f.hasDlfc = false;
                f.hasSdc = false;
                f.hasSdci = false;
                rx.feedMdi(f, false);
            }
        }
        if (lastSdci >= 0) {
            MdiFrame f;
            if (readFrameAt((size_t)lastSdci, f)) {
                for (int k = 0; k < 4; ++k) f.hasStream[k] = false;
                f.hasDlfc = false;
                f.hasFac = false;
                f.hasSdc = false;
                rx.feedMdi(f, false);
            }
        }
        for (size_t idx : sdcFrames) {
            MdiFrame f;
            if (readFrameAt(idx, f)) {
                for (int k = 0; k < 4; ++k) f.hasStream[k] = false;
                f.hasDlfc = false;
                f.hasFac = false;
                f.hasSdci = false;
                rx.feedMdi(f, false);
            }
        }
    }

    void run(const std::string& filePath) {
        std::string errOut;
        if (!buildIndex(filePath, errOut)) {
            if (!stopReq.load(std::memory_order_acquire)) {
                std::lock_guard<std::mutex> lk(mu);
                error = errOut;
                active.store(false, std::memory_order_release);
            }
            loading.store(false, std::memory_order_release);
            return;
        }
        ifs.open(utf8Path(filePath), std::ios::binary);
        if (!ifs) {
            std::lock_guard<std::mutex> lk(mu);
            error = "cannot open file: " + filePath;
            loading.store(false, std::memory_order_release);
            active.store(false, std::memory_order_release);
            return;
        }
        loading.store(false, std::memory_order_release);

        auto nextAt = std::chrono::steady_clock::now();
        int drainTicksLeft = -1;
        while (!stopReq.load(std::memory_order_acquire)) {
            const int64_t req = seekReq.exchange(-1, std::memory_order_acq_rel);
            if (req >= 0) {
                const size_t n = index.size();
                const size_t clamped = n ? std::min((size_t)req, n - 1) : 0;
                rx.releaseAudio();
                rx.reset();
                primeContextBefore(clamped);
                frameIndex.store(clamped, std::memory_order_release);
                ended.store(false, std::memory_order_release);
                drainTicksLeft = -1;
                nextAt = std::chrono::steady_clock::now();
            }
            if (paused.load(std::memory_order_acquire)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                nextAt = std::chrono::steady_clock::now();
                continue;
            }
            const size_t idx = frameIndex.load(std::memory_order_acquire);
            if (idx >= index.size()) {
                // Drain buffered decoded audio before reporting EOF (up to ~1.5 s).
                if (drainTicksLeft < 0) drainTicksLeft = 38;
                if (drainTicksLeft > 0) {
                    rx.advanceMdiAudio(0.04);
                    --drainTicksLeft;
                    std::this_thread::sleep_for(std::chrono::milliseconds(40));
                    continue;
                }
                if (!ended.load(std::memory_order_acquire)) {
                    rx.releaseAudio();
                    ended.store(true, std::memory_order_release);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
                continue;
            }
            drainTicksLeft = -1;
            MdiFrame f;
            double dur = frameDurationSecs(index[idx].mode);
            bool accepted = false;
            if (readFrameAt(idx, f)) {
                dur = frameDurationSecs(f.mode);
                accepted = rx.feedMdi(f, true);
            }
            frameIndex.store(idx + 1, std::memory_order_release);
            if (!accepted) continue;
            nextAt += std::chrono::milliseconds((int)(dur * 1000.0 + 0.5));
            while (!stopReq.load(std::memory_order_acquire) && seekReq.load(std::memory_order_acquire) < 0 &&
                   !paused.load(std::memory_order_acquire)) {
                const auto now = std::chrono::steady_clock::now();
                if (now >= nextAt) break;
                const auto rem = std::chrono::duration_cast<std::chrono::milliseconds>(nextAt - now);
                std::this_thread::sleep_for(std::min(rem, std::chrono::milliseconds(20)));
            }
        }
        ifs.close();
        rx.releaseAudio();
    }
};

MdiPlayer& MdiPlayer::instance() {
    static MdiPlayer* p = new MdiPlayer();  // stopped deterministically by exitstop in desktop app
    return *p;
}

MdiPlayer::MdiPlayer() : p_(new Impl) {}
MdiPlayer::~MdiPlayer() { stop(); }

bool MdiPlayer::start(const std::string& path, std::string& err) {
    std::lock_guard<std::mutex> llk(p_->lifecycleMu);
    p_->joinWorker();
    auto resetState = [&] {
        std::lock_guard<std::mutex> lk(p_->mu);
        p_->active.store(false, std::memory_order_release);
        p_->loading.store(false, std::memory_order_release);
        p_->paused.store(false, std::memory_order_release);
        p_->ended.store(false, std::memory_order_release);
        p_->rx.releaseAudio();
        p_->rx.reset();
        p_->index.clear();
        p_->durationSecs = 0;
        p_->badPackets = 0;
        p_->frameIndex.store(0, std::memory_order_release);
    };
    if (path.empty()) {
        err = "no file name";
        resetState();
        std::lock_guard<std::mutex> lk(p_->mu);
        p_->error = err;
        return false;
    }
    if (!std::filesystem::exists(utf8Path(path))) {
        err = "cannot open file: " + path;
        resetState();
        std::lock_guard<std::mutex> lk(p_->mu);
        p_->error = err;
        return false;
    }
    {
        std::lock_guard<std::mutex> lk(p_->mu);
        p_->path = path;
        p_->error.clear();
        p_->index.clear();
        p_->durationSecs = 0;
        p_->badPackets = 0;
        p_->frameIndex.store(0, std::memory_order_release);
        p_->paused.store(false, std::memory_order_release);
        p_->ended.store(false, std::memory_order_release);
        p_->stopReq.store(false, std::memory_order_release);
        p_->seekReq.store(-1, std::memory_order_release);
        p_->rx.configure(48000.0);
        p_->loading.store(true, std::memory_order_release);
        p_->active.store(true, std::memory_order_release);
    }
    p_->worker = dect2::namedThread("onair-drm-mdi", [this, path] { p_->run(path); });
    return true;
}

void MdiPlayer::stop() {
    std::lock_guard<std::mutex> llk(p_->lifecycleMu);
    p_->joinWorker();
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->active.store(false, std::memory_order_release);
    p_->loading.store(false, std::memory_order_release);
    p_->paused.store(false, std::memory_order_release);
    p_->ended.store(false, std::memory_order_release);
    p_->rx.releaseAudio();
    p_->rx.reset();
    p_->index.clear();
    p_->durationSecs = 0;
    p_->frameIndex.store(0, std::memory_order_release);
}

bool MdiPlayer::active() const {
    return p_->active.load(std::memory_order_acquire);
}

void MdiPlayer::setPaused(bool paused) {
    p_->paused.store(paused, std::memory_order_release);
}

void MdiPlayer::seekFrame(size_t index) {
    p_->seekReq.store((int64_t)index, std::memory_order_release);
}

void MdiPlayer::selectService(int shortId) { p_->rx.selectService(shortId); }
void MdiPlayer::setVolume(float v) { p_->rx.setVolume(v); }
void MdiPlayer::setMuted(bool m) { p_->rx.setMuted(m); }
void MdiPlayer::setSilent(bool s) { p_->rx.setSilent(s); }

MdiPlayStats MdiPlayer::stats() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    MdiPlayStats s;
    s.active = p_->active.load(std::memory_order_acquire);
    s.loading = p_->loading.load(std::memory_order_acquire);
    s.paused = p_->paused.load(std::memory_order_acquire);
    s.ended = p_->ended.load(std::memory_order_acquire);
    s.path = p_->path;
    s.error = p_->error;
    s.totalFrames = p_->index.size();
    s.frameIndex = std::min(p_->frameIndex.load(std::memory_order_acquire), s.totalFrames);
    s.badPackets = p_->badPackets;
    s.durationSecs = p_->durationSecs;
    if (s.frameIndex < p_->index.size()) s.positionSecs = p_->index[s.frameIndex].startSecs;
    else s.positionSecs = p_->durationSecs;
    return s;
}

bool MdiPlayer::telemetry(DrmTelemetry& out, uint64_t lastSeq) const { return p_->rx.telemetry(out, lastSeq); }
bool MdiPlayer::dataView(int shortId, DrmDataView& out) const { return p_->rx.dataView(shortId, out); }
bool MdiPlayer::website(DrmWebsite& out) const { return p_->rx.website(out); }
bool MdiPlayer::epgView(int shortId, uint32_t serviceId, DrmEpgView& out) const { return p_->rx.epgView(shortId, serviceId, out); }
bool MdiPlayer::takeSlide(int& shortId, DrmSlide& out) { return p_->rx.takeSlide(shortId, out); }
JournalineDecoder& MdiPlayer::journaline() { return p_->rx.journaline(); }
bool MdiPlayer::hasJournaline() const { return p_->rx.hasJournaline(); }

}  // namespace drm
}  // namespace dect2
