// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The receiver behind the onair-kaal app: a small interface so another KAAL receiver (the OFDM two-slot music one, KAAL-M) plugs in beside the
// KAAL v3 / v4 voice receiver without the app changing. feed() is called from one thread, status() / slots() and the setters from another.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

struct KaalDecoderStatus {
    int state = 0;                  // 0 no input, 1 searching, 2 locked
    double cfoHz = 0;               // carrier offset the receiver measured
    float snrDb = 0;
    uint64_t framesOk = 0, framesBad = 0;
    bool beaconValid = false;
    uint64_t beacons = 0;           // valid beacon frames so far (a running count)
    std::string callsign, grid, text;
    double lat = 0, lon = 0;
    std::string summary;            // one line for a status bar
};

struct KaalSlotInfo {
    int index = 0;
    std::string profile;            // "idle", "voice 8.0k", "data" ...
    std::string talker;             // the callsign sent for the slot, may be empty
    bool voice = false, playing = false;
};

class KaalDecoder {
public:
    virtual ~KaalDecoder() = default;
    virtual const char* name() const = 0;
    virtual void configure(double inputRateHz) = 0;
    virtual void reset() = 0;
    virtual void retuned(double /*deltaHz*/) {}                    // the radio's centre moved by deltaHz (the IQ stream goes on): the signal moved by -deltaHz in the box
    virtual void feed(const cf32* iq, size_t n) = 0;
    virtual bool status(KaalDecoderStatus& out) = 0;                 // false: nothing new since the last call
    virtual std::vector<KaalSlotInfo> slots() const = 0;
    virtual int slotCount() const = 0;
    virtual void setPlaySlot(int slot) = 0;                          // -1: the first voice slot
    virtual void setVolume(float v) = 0;                             // 0 .. 1
    virtual void setMuted(bool m) = 0;
    virtual void setSilent(bool s) = 0;                              // decode without opening the sound device (tests)
    virtual void setAudioTap(std::function<void(const int16_t*, size_t)> cb) = 0;   // the decoded speech, 16 kHz mono
};

// The KAAL v3 / v4 voice receiver (KaalLiveReceiver) behind the interface
std::unique_ptr<KaalDecoder> makeKaalVoiceDecoder();

} // namespace dect2
