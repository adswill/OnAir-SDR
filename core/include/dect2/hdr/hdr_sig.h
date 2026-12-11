// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Station information guide (SIG): the payload of one AAS packet on kSigPort is the whole guide, a flat run of records.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2 { namespace hdr {

constexpr uint16_t kSigPort = 0x0020;
constexpr int kSigTransportLot = 3;   // transport type of a data component that carries files

struct SigService {
    bool audio = true;
    int number = 1;
    std::string name;                 // UTF-8
    struct Comp {
        bool audio;                   // audio or data component
        int id;                       // component identifier
        int port;                     // data: AAS port; audio: program number (0 = main program)
        int type;                     // data: transport type; audio: audio type
        uint32_t mime;                // content type code (hdr_names.h)
        int sdType;                   // data: service data type; audio: -1
    };
    std::vector<Comp> comps;
};

std::vector<uint8_t> sigTable(const std::vector<SigService>& services);
// Reads records up to the first one that is malformed or unknown and returns the services read so far.
std::vector<SigService> parseSig(const uint8_t* p, size_t n);

}} // namespace dect2::hdr
