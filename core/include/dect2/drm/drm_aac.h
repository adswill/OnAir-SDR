// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM AAC core decoder (see drm_aac.cpp): one audio frame of an AAC audio super frame in, 960 samples of mono sound at the core rate out.
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2 { namespace drm {

enum class AacFrameStatus { kOk, kDamaged, kUnsupported };

class AacCoreDecoder {
public:
    AacCoreDecoder();
    ~AacCoreDecoder();
    // rateHz: 12000 or 24000, the core rate of the stream (SBR, when present, is not decoded). false: not decodable here, why says it.
    bool configure(int rateHz, bool stereo, std::string* why = nullptr);
    bool open() const;
    int rateHz() const;
    void release();                                         // gives the platform decoder back (a stream of another codec is taking it)
    void reset();                                           // lost frames: forget the overlap with the previous frame
    // true (the default): a lost frame fades the last good one out and the first good frame after a loss fades in; false: silence for a lost frame,
    // the next frame as decoded (a concealment after the decoder takes care of the joins)
    void setLossFades(bool on);
    // SBR (ES 201 980 5.4.2): when on, frame() appends 960 * outputFactor() samples per channel, the core plus the SBR high band at twice the core rate; frames with
    // no valid SBR data give the core alone at that rate. Set it before configure().
    void setSbr(bool on);
    int outputFactor() const;                               // 2 with SBR, else 1
    // Parametric stereo (HE-AAC v2): with SBR and a mono core, frame() then appends interleaved L,R (so 2 * 960 * outputFactor() samples). Set it before configure().
    void setPs(bool on);
    int outputChannels() const;                             // 2 when PS is on, else 1 for a mono core and 2 for a stereo one
    // One frame of the audio super frame with the CRC byte of its header. Appends 960 mono samples at the core rate; for a frame that is damaged (CRC, structure) or uses
    // something that is not handled (pulse data), 960 samples of silence.
    AacFrameStatus frame(const uint8_t* data, int len, uint8_t crc, std::vector<float>& out);
    uint64_t framesDamaged() const;
    uint64_t framesUnsupported() const;
    uint64_t framesDecoded() const;
    struct Impl;
private:
    AacFrameStatus frameCore(const uint8_t* data, int len, uint8_t crc, std::vector<float>& out);
    std::unique_ptr<Impl> p_;
};

}} // namespace dect2::drm
