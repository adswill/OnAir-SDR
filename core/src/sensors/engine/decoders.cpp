// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where device decoders are looked up by protocol number. The batches are listed in devices/batches.inc (see devices/README.md).
#include "decoders.h"
#include <map>

namespace dect2::subghz {

#define SUBGHZ_BATCH(name) std::vector<DecoderEntry> name();
#include "devices/batches.inc"
#undef SUBGHZ_BATCH

DecodeFn builtinDecoder(unsigned num) {
    static const std::map<unsigned, DecodeFn> all = [] {
        std::map<unsigned, DecodeFn> m;
#define SUBGHZ_BATCH(name) for (const DecoderEntry& e : name()) m[e.num] = e.decode;
#include "devices/batches.inc"
#undef SUBGHZ_BATCH
        return m;
    }();
    const auto it = all.find(num);
    return it == all.end() ? DecodeFn() : it->second;
}

}  // namespace dect2::subghz
