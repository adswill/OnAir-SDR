// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The electronic service guide of ATSC 3.0 (A/332), which uses the fragments and delivery structures of the OMA BCAST Service Guide:
// Service Guide Delivery Units (binary, section 5.4.1.3) carry XML fragments, and a Service Guide Delivery Descriptor lists them.
// Of the fragments, Service (a channel), Content (a programme) and Schedule (when a programme is on a channel) are read.
#pragma once
#include "atsc3_ip.h"
#include "dect2/tv/ts.h"
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace dect2 {
namespace atsc3 {

// Keys of the ATSC 3.0 guide in the TV guide. A service is kGuideSidBase + its SLT service id, which is above every MPEG program
// number; in the guide database a multiplex is {kGuideOnid, broadcast stream id}.
constexpr int kGuideSidBase = 0x10000;
constexpr int kGuideOnid = 0xA330;

struct SgFragment {
    uint32_t transportId = 0, version = 0;
    int encoding = 0;   // 0: XML; the other encodings are not read further
    int type = 0;       // XML only: 1 Service, 2 Content, 3 Schedule
    std::string xml;
};
// An uncompressed delivery unit. False when a count or offset does not fit in `size`.
bool parseSgdu(const uint8_t* data, size_t size, std::vector<SgFragment>& out);

class EsgStore {
public:
    // A file of the guide service, gzip or plain: a delivery unit or a delivery descriptor. Returns how many fragments were new or newer.
    size_t pushObject(const std::vector<uint8_t>& data);
    // Programmes by SLT service id, in start order. A guide channel is matched by globalServiceID, otherwise by its channel number.
    // Name and Description are those of the guide's preferred language (epgPreferredLanguage), else the first sent.
    std::map<int, std::vector<EpgEvent>> events(const std::vector<SltService>& slt) const;
    bool complete() const;      // a descriptor has arrived and every Service, Content and Schedule fragment it lists is held
    size_t fragments() const;
    void clear();
    static constexpr size_t kMaxFragments = 20000;

private:
    // The delivery unit's fragmentVersion, then the version attribute of the XML to tell apart what the unit numbers alike.
    struct Version { uint32_t unit = 0, xml = 0; };
    struct Localised { std::string lang, value; };   // one Name or Description; lang as xml:lang gives it
    struct Channel { Version version; std::string globalId; int major = 0, minor = 0; };
    struct Programme { Version version; std::vector<Localised> titles, texts; };
    struct Airing { std::string programmeId; int64_t start = 0, end = 0; };
    struct Listing { Version version; std::string channelId; std::vector<Airing> airings; };
    bool takeFragment(const SgFragment& f);   // mu_ held
    mutable std::mutex mu_;
    std::map<std::string, Channel> channels_;       // all three by fragment id
    std::map<std::string, Programme> programmes_;
    std::map<std::string, Listing> listings_;
    std::map<std::string, std::vector<std::string>> listed_;   // by descriptor id
};

} // namespace atsc3
} // namespace dect2
