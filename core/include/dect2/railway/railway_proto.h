// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KLW (end-of-train) and TDCS (dispatch) application frames and their link layer: a 32-bit sync word followed by 26-bit
// code words (16 data, 10 check bits). See docs/railway.md.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::railway {

enum class Protocol { Klw, Tdcs };

constexpr uint32_t kSyncWord = 0x0DD4259Fu;
constexpr int kWordBits = 26;                  // 16 data bits, then 10 check bits

struct Message {
    Protocol protocol = Protocol::Klw;
    int64_t wallTime = 0;
    double timeSec = 0, length = 0, kilometer = 0;
    int correctedBits = 0, pressureKpa = -1, signalType = 0, semaphoreType = 0, locomotiveRole = 0;
    std::vector<uint8_t> raw;                  // the whole frame with its CRC, without the padding byte
    std::string train, locomotive, locoCode, locoSerial, tailId, action, parameter, clockSync, extra;
    unsigned actionCode = 0, commandReserved = 0, speedKmh = 0, weightTonnes = 0, carCount = 0, station = 0, track = 0, actualTrack = 0, driver = 0;
    bool kilometerValid = false, increasingMileage = false, testFrame = false;
};

std::string locomotiveModel(unsigned code);                    // empty for an unknown code
std::string lbjLocomotive(const std::string& eightDigits);     // 4-digit code and 4-digit serial -> "<name or code>-<serial>"

uint16_t crc16(const uint8_t* data, size_t n);                 // CRC-16/XMODEM
uint32_t codeWord(uint16_t data);                              // the 26-bit word for two frame bytes

// All header, length, CRC and field checks of one frame. `out` is reset first and stays default when the frame fails.
bool parseFrame(const std::vector<uint8_t>& frame, Message& out);

// Takes demodulated bits (either polarity), finds the sync word, corrects up to two bits per code word and appends the
// frames that pass every check.
class FrameFinder {
public:
    void feed(bool bit, std::vector<Message>& out);
    uint64_t syncWords = 0;                    // sync words seen
    uint64_t crcFailures = 0;                  // complete frames that failed the checks
    uint64_t abandoned = 0;                    // frames given up before their end
    uint64_t ambiguous = 0;                    // frames with more than one valid reading
private:
    struct Reading { std::vector<uint8_t> bytes; int flipped = 0; };
    struct Collector {
        std::vector<Reading> live, done;
        uint32_t word = 0;
        int bits = 0;
        bool inverted = false;
    };
    bool addWord(Collector& c);                // false when no reading is still growing
    void finish(const Collector& c, std::vector<Message>& out, bool& published);
    std::vector<Collector> collectors_;
    uint32_t shift_ = 0;
};

} // namespace dect2::railway
