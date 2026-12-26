// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include "dect2/tv/dvbsub.h"
#include "dect2/tv/ts.h"

namespace onair {

// File playback bypasses the live engine. Feed the entire multiplex here,
// before the player's packet ring keeps just the selected A/V PIDs.
class TvFileDemux {
public:
    dect2::DvbSubDecoder subtitles;

    void feedTs(const uint8_t* pkt) {
        services_.feed(pkt);
        subtitles.feedTs(pkt);
    }
    dect2::TsSnapshot snapshot() const { return services_.snapshot(); }
    auto carouselFiles(size_t maxBytes) const { return services_.carouselFiles(maxBytes); }
    void reset() {
        services_.reset();
        subtitles.setStream(-1, 0, 0);   // discard selection and queued pages on close or PLP change
    }

private:
    dect2::TsDemux services_;
};

} // namespace onair
