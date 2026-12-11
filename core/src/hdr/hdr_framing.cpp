// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdr/hdr_framing.h"
#include "dect2/common/crc.h"
#include <algorithm>
#include <cstring>

namespace dect2 { namespace hdr {

namespace {
constexpr uint8_t kFlag = 0x7E, kEscape = 0x7D;
constexpr size_t kMaxFrame = 4096 + 64;
constexpr uint8_t kMarker[4] = {0x7D, 0x3A, 0xE2, 0x42};
constexpr uint8_t kMarkerReversed[4] = {0x42, 0xE2, 0x3A, 0x7D};

void escapeByte(std::vector<uint8_t>& out, uint8_t b) {
    if (b == kFlag || b == kEscape) { out.push_back(kEscape); b ^= 0x20; }
    out.push_back(b);
}
}

void hdlcAppend(std::vector<uint8_t>& out, const std::vector<uint8_t>& frame) {
    const uint16_t fcs = crc::crc16X25(frame.data(), frame.size());
    for (uint8_t b : frame) escapeByte(out, b);
    escapeByte(out, (uint8_t)fcs);
    escapeByte(out, (uint8_t)(fcs >> 8));
    out.push_back(kFlag);
}

void HdlcReader::push(const uint8_t* p, size_t n, const Sink& sink) {
    for (size_t i = 0; i < n; i++) {
        uint8_t b = p[i];
        if (b == kFlag) {
            if (open_ && !escaped_ && frame_.size() > 2) {
                const size_t len = frame_.size() - 2;
                const uint16_t fcs = (uint16_t)(frame_[len] | (frame_[len + 1] << 8));
                sink(frame_.data(), len, crc::crc16X25(frame_.data(), len) == fcs);
            }
            frame_.clear();
            open_ = true;
            escaped_ = false;
        } else if (!open_) {
            continue;
        } else if (b == kEscape) {
            escaped_ = true;
        } else {
            if (escaped_) { b ^= 0x20; escaped_ = false; }
            if (frame_.size() >= kMaxFrame) { reset(); continue; }
            frame_.push_back(b);
        }
    }
}

std::vector<uint8_t> aasFrame(uint16_t port, uint16_t seq, const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> f = {kAasBasic, (uint8_t)port, (uint8_t)(port >> 8), (uint8_t)seq, (uint8_t)(seq >> 8)};
    f.insert(f.end(), payload.begin(), payload.end());
    return f;
}

bool parseAas(const uint8_t* p, size_t n, AasPacket& out) {
    if (n < 5 || p[0] != kAasBasic) return false;
    out.port = (uint16_t)(p[1] | (p[2] << 8));
    out.seq = (uint16_t)(p[3] | (p[4] << 8));
    out.data = p + 5;
    out.size = n - 5;
    return true;
}

void fixedBlock(std::vector<uint8_t>& hdlc, std::vector<uint8_t>& out) {
    const size_t room = (size_t)kFixedBlocksPerMarker * kCodewordBytes, take = std::min(room, hdlc.size());
    out.insert(out.end(), kMarker, kMarker + 4);
    out.insert(out.end(), hdlc.begin(), hdlc.begin() + (std::ptrdiff_t)take);
    out.insert(out.end(), room - take, kFlag);
    hdlc.erase(hdlc.begin(), hdlc.begin() + (std::ptrdiff_t)take);
}

void FixedWriter::region(int subLen, int cccWidth, std::vector<uint8_t>& sub, std::vector<uint8_t>& out) {
    out.insert(out.end(), sub.begin(), sub.begin() + subLen);
    sub.erase(sub.begin(), sub.begin() + subLen);
    if (cccLen_ != subLen) {   // packet length indicator, then mode (parity, depth) and length of the one sub-channel
        cccLen_ = subLen;
        ccc_.clear();
    }
    while ((int)ccc_.size() < cccWidth) {
        if (ccc_.empty()) ccc_.push_back(kFlag);
        hdlcAppend(ccc_, {0x01, 0x00, 0x00, (uint8_t)subLen, (uint8_t)(subLen >> 8)});
    }
    out.insert(out.end(), ccc_.begin(), ccc_.begin() + cccWidth);
    ccc_.erase(ccc_.begin(), ccc_.begin() + cccWidth);
    const uint8_t width = (uint8_t)((cccWidth / 2) * 0x11);
    out.push_back(pdu_ % 4 == 0 ? (uint8_t)pdu_ : width);   // count, width, width, width
    pdu_++;
}

size_t FixedReader::push(const uint8_t* pdu, size_t n, const Sink& sink) {
    if (n == 0) return 0;
    const int sync = pdu[n - 1];
    // A width byte repeats its nibble. A count can look like one, so it takes two equal bytes in a row.
    if (sync == lastSync_ && (sync >> 4) == (sync & 15)) {
        const int w = (sync & 15) ? 2 * (sync & 15) : 1;
        if (w != width_) { width_ = w; streams_.clear(); ccc_.reset(); }
    }
    lastSync_ = sync;
    if (width_ == 0 || n < (size_t)width_ + 1) return 0;
    const size_t tail = (size_t)width_ + 1;
    ccc_.push(pdu + n - tail, (size_t)width_, [this](const uint8_t* p, size_t len, bool ok) { if (ok) config(p, len); });
    size_t total = tail;
    for (const Stream& s : streams_) total += (size_t)s.length;
    if (streams_.empty() || total > n) return 0;
    size_t at = n - total;
    for (size_t i = 0; i < streams_.size(); i++) {
        deblock((int)i, pdu + at, (size_t)streams_[i].length, sink);
        at += (size_t)streams_[i].length;
    }
    return total;
}

void FixedReader::config(const uint8_t* p, size_t n) {
    if (n < 5 || (n - 1) % 4 != 0 || (n - 1) / 4 > kMaxFixedStreams) return;
    std::vector<Stream> next;
    for (size_t i = 1; i < n; i += 4) {
        Stream s;
        s.parity = p[i];
        s.depth = p[i + 1];
        s.length = p[i + 2] | (p[i + 3] << 8);
        if (s.parity > 64 || s.depth > 64) return;
        next.push_back(s);
    }
    bool same = next.size() == streams_.size();
    for (size_t i = 0; same && i < next.size(); i++)
        same = next[i].parity == streams_[i].parity && next[i].depth == streams_[i].depth && next[i].length == streams_[i].length;
    if (!same) streams_ = std::move(next);
}

// Aligns on the block boundary markers and passes on the data bytes of each codeword. The Reed-Solomon parity is dropped without
// correction (the packets' FCS rejects damaged ones); interleaved streams are not read.
void FixedReader::deblock(int index, const uint8_t* p, size_t n, const Sink& sink) {
    Stream& s = streams_[(size_t)index];
    if (s.depth != 0) return;
    s.held.insert(s.held.end(), p, p + n);
    size_t at = 0;
    while (true) {
        if (s.blocksLeft == 0) {
            if (s.held.size() - at < 4) break;
            if (std::memcmp(&s.held[at], kMarker, 4) != 0 && std::memcmp(&s.held[at], kMarkerReversed, 4) != 0) { at++; continue; }
            at += 4;
            s.blocksLeft = kFixedBlocksPerMarker;
        }
        if (s.held.size() - at < (size_t)kCodewordBytes) break;
        sink(index, &s.held[at], (size_t)(kCodewordBytes - s.parity));
        at += kCodewordBytes;
        s.blocksLeft--;
    }
    s.held.erase(s.held.begin(), s.held.begin() + (std::ptrdiff_t)at);
}

}} // namespace dect2::hdr
