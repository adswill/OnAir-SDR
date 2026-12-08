// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The packet transport of the data services (NRSC reference document 1019s): HDLC-like framing, the AAS data packet, and the fixed data
// region at the end of a Layer 2 PDU with its synchronization and configuration control channels.
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace dect2 { namespace hdr {

// Appends `frame`, its 16-bit FCS, the transparency escapes and the closing flag. `out` is expected to end in a flag already.
void hdlcAppend(std::vector<uint8_t>& out, const std::vector<uint8_t>& frame);

// Takes a byte stream cut at arbitrary places and hands out the frames between flags, unescaped and without the FCS.
class HdlcReader {
public:
    using Sink = std::function<void(const uint8_t* p, size_t n, bool fcsOk)>;
    void push(const uint8_t* p, size_t n, const Sink& sink);
    void reset() { frame_.clear(); open_ = false; escaped_ = false; }

private:
    std::vector<uint8_t> frame_;
    bool open_ = false, escaped_ = false;
};

// ---- AAS data packet: format byte 0x21, port, sequence number (both little-endian), payload
constexpr uint8_t kAasBasic = 0x21, kAasEncrypted = 0x26;
std::vector<uint8_t> aasFrame(uint16_t port, uint16_t seq, const std::vector<uint8_t>& payload);   // to be given to hdlcAppend
struct AasPacket { uint16_t port = 0, seq = 0; const uint8_t* data = nullptr; size_t size = 0; };
bool parseAas(const uint8_t* p, size_t n, AasPacket& out);   // false for anything but the basic format

// ---- fixed data
constexpr int kMaxFixedStreams = 4, kFixedBlocksPerMarker = 4, kCodewordBytes = 255;

// Moves up to one marker period (four 255 byte blocks without parity) from `hdlc` to `out`, behind a block boundary marker. A short
// stream is filled with flags.
void fixedBlock(std::vector<uint8_t>& hdlc, std::vector<uint8_t>& out);

// Builds the fixed region of successive PDUs: one sub-channel, then the control channel, then the synchronization byte.
class FixedWriter {
public:
    // Takes subLen bytes from the front of `sub` (it must hold that many) into `out`. cccWidth: 1 or an even number up to 30.
    void region(int subLen, int cccWidth, std::vector<uint8_t>& sub, std::vector<uint8_t>& out);

private:
    std::vector<uint8_t> ccc_;
    int cccLen_ = -1;
    unsigned pdu_ = 0;
};

// Finds the fixed region of successive PDUs of one logical channel and takes the packets' byte streams out of it.
class FixedReader {
public:
    using Sink = std::function<void(int stream, const uint8_t* p, size_t n)>;   // bytes for an HdlcReader per stream
    // Returns the bytes the fixed region takes at the end of the PDU, 0 until the configuration is known.
    size_t push(const uint8_t* pdu, size_t n, const Sink& sink);
    void reset() { *this = FixedReader(); }

private:
    struct Stream {
        int parity = 0, depth = 0, length = 0;
        std::vector<uint8_t> held;   // not yet aligned to a marker, or an incomplete codeword
        int blocksLeft = 0;
    };
    void config(const uint8_t* p, size_t n);
    void deblock(int index, const uint8_t* p, size_t n, const Sink& sink);
    HdlcReader ccc_;
    std::vector<Stream> streams_;
    int width_ = 0, lastSync_ = -1;
};

}} // namespace dect2::hdr
