// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 OnAir contributors

#pragma once
#include "rc_elrs_legacy.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dect2::rclink::ota {

// ExpressLRS common.cpp: timer period in microseconds. DVDA sends
// several copies per control update, with a new nonce on every tick.
inline int periodUs(const ElrsLink& link, ElrsPhy phy) {
    const int index = link.rateIndex;
    if (index < 0) return 0;
    if (link.version == 2) {
        constexpr int ism[] = {2000, 4000, 6666, 20000};
        constexpr int sub[] = {5000, 10000, 20000, 40000};
        if (index >= 4) return 0;
        return phy == ElrsPhy::SubGHz ? sub[index] : ism[index];
    }
    if (phy == ElrsPhy::Flrc2G4 && index <= 3) return index == 1 ? 2000 : 1000;
    if (phy == ElrsPhy::Gfsk2G4 && index == 14) return 1000;
    if (phy == ElrsPhy::LoRa2G4 && index >= 4 && index <= 10) {
        constexpr int ism[] = {2000, 3003, 4000, 6666, 10000, 20000, 6666};
        return ism[index - 4];
    }
    if (phy == ElrsPhy::SubGHz) {
        constexpr int sub[] = {5000, 10000, 10000, 20000, 40000, 5000};
        if (index < 6) return sub[index];
        if (index == 10) return 6666;
        if (index == 12) return 4000;
    }
    return 0;
}

// Wide carries no switch index. Count radio ticks from SYNC, including
// missed hops, and require agreement with the independently checked slot.
// Host callback times are too coarse for this, especially at 1000 Hz.
inline int wideNonce(const ElrsLink& link, ElrsPhy phy, double time, int slot, int interval) {
    const int period = periodUs(link, phy);
    if (!period || link.syncTime < 0 || time < link.syncTime || time - link.syncTime > 3) return -1;
    const double ticks = (time - link.syncTime) * 1e6 / period;
    const int elapsed = (int)std::round(ticks);
    if (elapsed < 1 || std::abs(ticks - elapsed) > 0.25) return -1;
    const int nonce = (link.syncNonce + elapsed) & 255;
    if (nonce % interval + (link.version == 3) != slot) return -1;
    return nonce;
}

inline void put(ElrsChannels& out, int ch, int value, int maximum) {
    out.values[ch] = (uint16_t)value;
    out.maxima[ch] = (uint16_t)maximum;
}

// OTA_Channels_4x10 packs the least significant bit first.
inline void unpack4(ElrsChannels& out, const uint8_t* p, int first) {
    for (int i = 0; i < 4; ++i) {
        const int word = p[i] | (p[i + 1] << 8);
        put(out, first + i, (word >> (2 * i)) & 1023, 1023);
    }
}

inline void hybrid(ElrsChannels& out, uint8_t sw) {
    out.mode = ElrsChannels::Hybrid;
    const bool legacy = out.version == 2;
    put(out, 4, (sw >> (legacy ? 6 : 7)) & 1, 1);
    out.ack = (sw >> (legacy ? 7 : 6)) & 1;
    const int index = (sw >> 3) & 7;
    if (index >= 6) put(out, 11, sw & 15, 15);
    else put(out, 5 + index, sw & 7, 7);
}

inline void wide(ElrsChannels& out, uint8_t sw, int nonce, const ElrsLink& link) {
    out.mode = ElrsChannels::Wide;
    put(out, 4, sw >> 7, 1);
    const bool sixBit = out.version == 4 || (link.tlmDenom > 1 && link.tlmDenom < 8) ||
                        ((out.version == 2 || link.unversioned) && link.tlmDenom == 1);
    if (sixBit) out.ack = (sw >> 6) & 1;
    if (nonce < 0) return;
    const int index = ((nonce & 7) + ((nonce >> 3) & 1)) & 7;
    if (index == 7) {
        out.power = sw & 63;
        out.ack = (sw >> 6) & 1;
    } else {
        // With TLM disabled, OTA v3.0-3.2 and v3.3+ have identical
        // SYNC fields but different switch widths. Keep the wire code.
        if (out.version == 3 && !link.unversioned && link.tlmDenom == 1) return;
        const int mask = sixBit ? 63 : 127;
        put(out, 5 + index, sw & mask, mask);
    }
}

inline void full(ElrsChannels& out, const uint8_t* p, int mode) {
    const bool high = p[0] & 0x40;
    out.ack = (p[0] >> 2) & 1;
    out.power = 1 + ((p[0] >> 3) & 7);
    if (mode == 1) {
        out.mode = ElrsChannels::Full16;
        out.count = 16;
        unpack4(out, p + 1, high ? 8 : 0);
        unpack4(out, p + 6, high ? 12 : 4);
        return;
    }
    if (mode != 0 && mode != 2) {
        // Without SYNC a high bank could start at CH1 or CH9.
        if (!high) unpack4(out, p + 1, 0);
        out.count = high ? 0 : 4;
        return;
    }
    out.mode = mode == 2 ? ElrsChannels::Full12 : ElrsChannels::Full;
    // v3 inserts a one-bit AUX1 between the analog blocks. v4 has
    // contiguous analog channels and a separate arm flag.
    const int second = out.version == 3 ? 5 : 4;
    if (out.version == 3) put(out, 4, p[0] >> 7, 1);
    unpack4(out, p + 1, 0);
    unpack4(out, p + 6, second + (high ? 4 : 0));
    out.count = second + ((high || mode == 2) ? 8 : 4);
}

inline void describe(Decoded& d) {
    const auto& c = d.channels;
    if (!c.count) return;
    d.detail = c.maxima[0] ? "ch1-4" : "CH9-16, CH9-12";
    const int first = c.maxima[0] ? 0 : 8;
    for (int i = first; i < first + 4; ++i) d.detail += " " + std::to_string(c.values[i]);
    if (c.version == 3 && c.mode != ElrsChannels::Full16 && c.maxima[4]) {
        d.detail += ", AUX1 " + std::to_string(c.values[4]);
    }
    if (c.aux1 >= 0 && c.mode == ElrsChannels::Full16) d.detail += ", AUX1 " + std::to_string(c.aux1);
    if (c.armed >= 0) d.detail += ", armed " + std::to_string(c.armed);
    for (int i = first + 4; i < c.count; ++i) {
        if (!c.maxima[i] || (i == 4 && c.version == 3 && c.maxima[i] == 1)) continue;
        d.detail += ", CH" + std::to_string(i + 1) + " " + std::to_string(c.values[i]);
    }
    if (c.ack >= 0) d.detail += ", ACK " + std::to_string(c.ack);
    if (c.power >= 0) d.detail += ", TX power index " + std::to_string(c.power);
}

inline void channels(Decoded& d, const uint8_t* p, size_t n, const ElrsLink& link, int version, int nonce) {
    auto& out = d.channels;
    out.version = version;
    out.rate = link.rateIndex;
    out.count = 12;
    const bool large = n == kElrsOta8;
    if (version == 4) out.armed = (large ? p[0] : p[6]) >> 7;
    if (version == 3) out.aux1 = (large ? p[0] : p[6]) >> 7;
    if (large) {
        full(out, p, link.switchMode);
        describe(d);
        if (!out.count) d.detail += ", high bank";
        return;
    }
    const uint8_t sw = p[6];
    if (version >= 3) {
        unpack4(out, p + 1, 0);
    } else {
        for (int i = 0; i < 4; ++i) put(out, i, (p[1 + i] << 2) | ((p[5] >> (6 - 2 * i)) & 3), 1023);
    }
    if (version == kElrsAddressed) {
        out.mode = ElrsChannels::Legacy;
        if (link.switchMode == 0) {
            const int low[] = {p[5] >> 5, (p[5] >> 2) & 7, ((p[5] & 3) << 1) | (sw >> 7), (sw >> 4) & 6};
            for (int i = 0; i < 4; ++i) put(out, i, (p[1 + i] << 3) | low[i], 2047);
        } else {
            put(out, 4, (sw >> 5) & 3, 3);
        }
        const int index = (sw >> 2) & 7;
        if (index || link.switchMode == 0) put(out, 4 + index, sw & 3, 3);
    } else if (version == 2 && link.switchMode == 0) {
        out.mode = ElrsChannels::Legacy;
        for (int i = 0; i < 8; ++i) put(out, 4 + i, (sw >> (7 - i)) & 1, 1);
    } else if (link.switchMode == 1) {
        hybrid(out, sw);
    } else if (link.switchMode == (version == 2 ? 2 : 0)) {
        wide(out, sw, nonce, link);
    } else {
        out.count = 5;
        put(out, 4, sw >> 7, 1);
    }
    describe(d);
    if (out.mode == ElrsChannels::Wide && out.power < 0 &&
        std::none_of(out.maxima.begin() + 5, out.maxima.end(), [](int value) { return value != 0; }))
        d.detail += ", Wide raw " + std::to_string(sw & 127);
}

inline void packetData(Decoded& d, const uint8_t* p, size_t n, int version, bool stats) {
    const bool large = n == kElrsOta8;
    const uint8_t* payload = p + (large ? 1 : 2);
    const uint8_t* end = p + (large ? 11 : 7);
    if (version == 2 && stats) {
        // Unversioned 1.x and 2.x differ in RSSI sign and flag packing.
        char text[120];
        std::snprintf(text, sizeof text, "LQ %d%%, RSSI raw %02X/%02X, SNR %d dB, MSP ACK %d",
                      p[5], p[2], p[3], (int8_t)p[4], p[6]);
        d.type = "Link stats";
        d.linkStats = text;
        d.detail += ", " + d.linkStats;
        return;
    }
    if (version == 4) {
        d.fragmentIndex = large ? p[0] >> 3 : p[1] & 127;
        const int ack = large ? (p[0] >> 2) & 1 : p[1] >> 7;
        d.detail += ", ACK " + std::to_string(ack);
    } else if ((p[0] & 3) == 1) {
        d.type = "MSP";
        d.fragmentIndex = large ? p[0] >> 2 : p[1];
    } else {
        d.fragmentIndex = large ? p[0] >> 3 : p[1] >> 2;
    }
    d.detail += ", index " + std::to_string(d.fragmentIndex);
    if (stats) {
        d.type = "Link stats";
        char text[160];
        std::snprintf(text, sizeof text, "LQ %d%%, RSSI %d/%d dBm, SNR %.2f dB, antenna %d, Model Match %d, %s %d",
                      payload[2] & 127, -(payload[0] & 127), -(payload[1] & 127), (int8_t)payload[3] / 4.0,
                      payload[0] >> 7, payload[1] >> 7, version == 4 ? "diversity" : "MSP ACK", payload[2] >> 7);
        d.linkStats = text;
        d.detail = d.linkStats + ", " + d.detail;
        payload += 4;
    }
    if (stats && version == 3 && !large) return;
    if (version < 4 && d.downlink && !large && (p[1] & 3) != 2) {
        d.detail += ", raw " + hexOf(p + 1, 6);
        return;
    }
    d.fragment.assign(payload, end);
    d.detail += ", payload " + hexOf(payload, end - payload);
}

} // namespace dect2::rclink::ota
