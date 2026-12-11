// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Station Information Service (SY_IDD_1020s): the 80-bit PDUs of the PIDS logical channel.
#pragma once
#include "hdr_tel.h"
#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace dect2 { namespace hdr {

constexpr int kSisBits = 80;

// Between the document's bit order (bit 0 first) and the order Layer 1 hands over: bits are reversed within each byte.
// The mapping is its own inverse. in and out must not overlap.
inline void pidsReorder(const uint8_t* in, uint8_t* out) {
    for (int i = 0; i < kSisBits; i++) out[(i & ~7) + 7 - (i & 7)] = in[i];
}

// What a station sends. Texts are UTF-8.
struct SisConfig {
    std::string callSign = "WONR";    // short station name: up to 4 of A-Z space ? - * $
    bool fmSuffix = false;            // "-FM" after the short names
    std::string name;                 // universal short station name, up to 12 bytes
    std::string longName;             // long station name, up to 56 characters of ASCII
    std::string slogan;               // up to 95 bytes
    std::string message;              // station message, up to 190 bytes
    std::string country = "US";
    int facilityId = 0;
    bool location = false;
    double lat = 0, lon = 0; int altM = 0;
    struct Asd { int program, type, access, soundExp; };
    struct Dsd { int type, mime, access; };
    std::vector<Asd> audio;
    std::vector<Dsd> data;
    std::vector<std::pair<int, int>> params;    // SIS parameter messages: index, 16-bit value
    std::string alert;                // emergency alert text
    // the alert's control data: categories (0: none) and the areas it is for
    int alertCategory1 = 0, alertCategory2 = 0;
    int alertFormat = 0;              // 0 SAME, 1 FIPS, 2 ZIP code
    std::vector<int> alertLocations;  // codes as numbers; those that do not fit are not sent
};

class SisEncoder {
public:
    explicit SisEncoder(const SisConfig& c);
    void next(uint8_t* bits80);       // the next PDU, one bit per element, document order
private:
    struct Msg { int id; std::vector<uint8_t> bits; };
    std::vector<Msg> msgs_;
    size_t pos_ = 0;
};

class SisDecoder {
public:
    void reset() { *this = SisDecoder(); }
    bool push(const uint8_t* bits80);               // document order; false: bad CRC, nothing taken
    void fill(HdrTelemetry& t) const;               // the station fields only; programs and data services come from below
    const std::map<int, SisConfig::Asd>& audio() const { return audio_; }   // by program number
    const std::vector<SisConfig::Dsd>& data() const { return data_; }

private:
    // a text sent in numbered frames
    struct Parts {
        std::map<int, std::vector<uint8_t>> frames;
        int sequence = -1;
        void put(int frame, int seq, std::vector<uint8_t> bytes);
        bool join(size_t length, std::vector<uint8_t>& out) const;
    };
    void message(int id, const uint8_t* p);
    void textMessage(const uint8_t* p);
    void nameOrSlogan(const uint8_t* p);
    void longNameFrame(const uint8_t* p);
    void alertFrame(const uint8_t* p);
    void dropAlert();

    HdrTelemetry st_;                 // holds the decoded station fields
    std::map<int, SisConfig::Asd> audio_;
    std::vector<SisConfig::Dsd> data_;
    Parts msg_, uname_, slogan_, long_, alert_;
    int msgLen_ = 0, msgEnc_ = 0, msgSum_ = 0;
    int unameFrames_ = 0, unameEnc_ = 0; bool unameFm_ = false;
    int sloganLen_ = 0, sloganEnc_ = 0;
    int longLast_ = -1;
    int alertLen_ = 0, alertEnc_ = 0, alertCrc_ = 0, alertCnt_ = 0, sinceAlert_ = 0;
    bool haveLat_ = false, haveLon_ = false;
    int altHi_ = 0, altLo_ = 0;
};

}}
