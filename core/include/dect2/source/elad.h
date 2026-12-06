// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ELAD FDM-DUO over its own USB interface (issue #251): the wire facts the libusb driver (core/src/source/elad_usb.cpp) uses, as plain
// functions so tests/source/test_elad.cpp checks them with no radio. Only the receiver at the radio's stand-alone 192 kHz is driven; the
// wider rates need ELAD's closed FPGA images and are not offered. Constants and sequence follow ELAD's own gr-elad (GPL-3.0-or-later,
// THIRD_PARTY.md); no code is copied.
#pragma once
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {
namespace elad {

constexpr uint16_t kVid = 0x1721;
constexpr uint16_t kPidDuo = 0x061a;
constexpr uint8_t kBulkEp = 0x86;
constexpr double kClockHz = 122880000.0;     // the ADC clock; the unit's EEPROM adds a correction
constexpr double kRateHz = 192000.0;
constexpr double kMinFreqHz = 10e3, kMaxFreqHz = 54e6;
constexpr size_t kTransferBytes = 512 * 24;
constexpr uint8_t kReqTypeIn = 0xC0, kReqTypeOut = 0x40;   // vendor, device
constexpr uint8_t kReqEeprom = 0xA2, kReqGateway = 0xE1;
constexpr uint16_t kEepromIndex = 0x0151;
constexpr uint8_t kSubFifoInit = 0xE8, kSubFifoRun = 0xE9, kSubTune = 0xF2;

constexpr bool isDuo(uint16_t vid, uint16_t pid) { return vid == kVid && pid == kPidDuo; }

// EEPROM fields as (address, length)
struct EepromField { uint16_t addr, len; };
constexpr EepromField kEepromRateCorrection{0x4024, 4}, kEepromGlobalDb{0x4028, 4};

// the DDC phase increment for hz against the (corrected) clock: the fraction of the clock, times 2^32, wrapped
inline uint32_t tuningWord(double hz, double clockHz) {
    if (clockHz <= 0) return 0;
    hz = hz < 0 ? 0 : hz;
    const double frac = hz - std::floor(hz / clockHz) * clockHz;
    return (uint32_t)((uint64_t)((4294967296.0 * frac) / clockHz) & 0xFFFFFFFFu);
}

// wValue, wIndex and the two payload bytes of the DUO's tune request: the high byte of wIndex is the sub-command, so only 8 bits of the
// word fit beside it and the top byte travels in the payload
struct TuneRequest { uint16_t value, index; uint8_t data[2]; };
inline TuneRequest tuneRequest(uint32_t word) {
    TuneRequest r;
    r.value = (uint16_t)(word & 0xFFFF);
    r.index = (uint16_t)((kSubTune << 8) | ((word >> 16) & 0xFF));
    r.data[0] = (uint8_t)((word >> 24) & 0xFF);
    r.data[1] = 0x00;
    return r;
}

// wIndex of a FIFO / CAT gateway sub-command
constexpr uint16_t gatewayIndex(uint8_t sub) { return (uint16_t)(sub << 8); }

// a started stream answers the run command with its own code
inline bool fifoStartAcked(const uint8_t* reply, int n) { return n >= 1 && reply[0] == kSubFifoRun; }

// little-endian EEPROM numbers; a float that is not finite (an unprogrammed EEPROM reads 0xFF, a NaN) is refused
inline bool eepromF32(const uint8_t* b, size_t n, float& out) {
    if (n < 4) return false;
    const uint32_t u = (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
    float f; static_assert(sizeof f == sizeof u, "float is 32 bits");
    __builtin_memcpy(&f, &u, sizeof f);
    if (!std::isfinite(f)) return false;
    out = f;
    return true;
}
inline bool eepromI32(const uint8_t* b, size_t n, int32_t& out) {
    if (n < 4) return false;
    out = (int32_t)((uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24);
    return true;
}

// scale from a full-scale wire sample to 1.0: the unit's EEPROM offset plus ELAD's fixed 21.4 dB for the DUO
inline float sampleScale(float globalDb) { return std::pow(10.0f, (21.4f + globalDb) / 20.0f); }

// 32-bit little-endian I then Q, any split of the stream (a component or a sample may straddle two transfers)
class Unpacker {
public:
    void setScale(float s) { scale_ = s; }
    void reset() { have_ = 0; odd_ = false; }
    void feed(const uint8_t* p, size_t n, std::vector<std::complex<float>>& out) {
        for (size_t i = 0; i < n; i++) {
            buf_[have_++] = p[i];
            if (have_ < 4) continue;
            have_ = 0;
            const int32_t v = (int32_t)((uint32_t)buf_[0] | (uint32_t)buf_[1] << 8 | (uint32_t)buf_[2] << 16 | (uint32_t)buf_[3] << 24);
            const float f = (float)v / 2147483648.0f * scale_;
            if (!odd_) { i_ = f; odd_ = true; }
            else { out.emplace_back(i_, f); odd_ = false; }
        }
    }
private:
    float scale_ = 1.0f, i_ = 0;
    uint8_t buf_[4] = {};
    int have_ = 0;
    bool odd_ = false;
};

} // namespace elad
} // namespace dect2
