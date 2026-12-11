// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The audio transport of HD Radio (NRSC reference document 1017s, section 5.2). An audio PDU is, in this order: 8 Reed-Solomon parity
// bytes, the 6 byte control word, one locator per audio packet, optional header expansion bytes, program service data (PSD) and the audio
// packets, each followed by its CRC-8. All positions are byte offsets from the start of the PDU. PDUs follow each other without gaps.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 { namespace hdr {

constexpr int kMaxAudioPackets = 63;

uint8_t audioCrc8(const uint8_t* p, size_t n);          // the check byte that follows an audio packet
int audioLocatorBits(int codecMode, int streamId);      // 12 or 16; 0 for a stream whose layout is not defined

// ---- transmit side
struct AudioPduSpec {
    int codecMode = 0, streamId = 0, program = 0, progType = 0, access = 0;
    int pduSeq = 0, latency = 0, seq = 0;               // seq: number of the first audio packet, 0..63
    std::vector<int> packetBytes;                       // length of each packet without its CRC byte, at most kMaxAudioPackets of them
    uint8_t fill = 0;                                   // the value of every audio byte
    int psdRoom = 0;                                    // bytes reserved for PSD
    int blend = -1;                                     // blend control; -1: 1 (no analog delay) for the main program, 0 for the others
    int gain = 0;                                       // digital audio gain in dB, -8..6 (core stream), or the delay of another stream
    int commonDelay = 0;
};
// Control word, parity, locators and expansion bytes: where the PSD starts
int audioPduHeaderBytes(const AudioPduSpec& s);
// Builds one PDU. PSD bytes are taken from the front of `psd`; room it cannot fill gets HDLC flags (0x7E). A PDU is never shorter than the
// 96 byte header codeword: the PSD area grows to make up the difference.
std::vector<uint8_t> audioPdu(const AudioPduSpec& s, std::vector<uint8_t>& psd);

// ---- receive side
struct AudioPacket {
    int offset = 0, length = 0;     // the audio bytes, without the CRC byte
    int seq = 0;                    // 0..63
    bool crcOk = false;
    bool continued = false;         // the rest of a packet begun in the previous PDU of this stream
    bool unfinished = false;        // goes on in the next PDU of this stream
};
struct AudioPdu {
    int codecMode = 0, streamId = 0, pduSeq = 0;
    int blend = 0, gain = 0;        // gain as AudioPduSpec::gain: signed dB on the core stream, the raw delay on others
    int commonDelay = 0, latency = 0;
    int program = 0;
    int progType = -1, access = 0;  // progType -1: not in this PDU
    int classId = -1;               // -1: no class indication
    bool hasMarker = false;
    uint32_t marker = 0;
    bool encrypted = false;         // the audio packets are encrypted: neither they nor the PSD are to be used
    int psdOffset = 0, psdLength = 0;
    std::vector<AudioPacket> packets;
    int length = 0;                 // bytes of the whole PDU: the next one starts here
    int corrected = 0;              // bytes repaired by the header code
};
// Reads the PDU that starts at data[0]; n is everything left in the frame. The header codeword is error corrected in place. False when there
// is no readable PDU here. A codec mode or stream without a defined layout gives true with no packets only when its length is known
// (codec mode 15), and false otherwise.
bool parseAudioPdu(uint8_t* data, size_t n, AudioPdu& out);

}} // namespace dect2::hdr
