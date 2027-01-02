// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 OnAir contributors

#pragma once
#include "dect2/common/crc.h"
#include "dect2/rclink/rc_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dect2::rclink::ota {

inline void clearChannels(RcDevice& dev) {
    dev.channels = {};
    dev.channelTimes = {};
    dev.lastRcTime = dev.ackTime = dev.powerTime = -1;
    dev.telemetry.clear();
    dev.linkStats.clear();
    dev.statsTime = dev.telemetryTime = -1;
    dev.hasPos = false;
    dev.lat = dev.lon = dev.altM = 0;
}

inline void updateChannels(RcDevice& dev, const Decoded& d, double now) {
    const auto& frame = d.channels;
    auto& c = dev.channels;
    if (frame.count) {
        if (c.count && (c.version != frame.version || c.mode != frame.mode || c.rate != frame.rate ||
                        now - dev.lastRcTime > 3 || now < dev.lastRcTime))
            clearChannels(dev);
        c.mode = frame.mode;
        c.version = frame.version;
        c.rate = frame.rate;
        c.count = std::max(c.count, frame.count);
        c.armed = frame.armed;
        c.aux1 = frame.aux1;
        if (frame.ack >= 0) {
            c.ack = frame.ack;
            dev.ackTime = now;
        }
        if (frame.power >= 0) {
            c.power = frame.power;
            dev.powerTime = now;
        }
        for (int i = 0; i < frame.count; ++i) {
            if (!frame.maxima[i]) continue;
            dev.channelTimes[i] = now;
            c.values[i] = frame.values[i];
            c.maxima[i] = frame.maxima[i];
        }
        dev.lastRcTime = now;
    }
    if (!d.linkStats.empty()) {
        dev.linkStats = d.linkStats;
        dev.statsTime = now;
    }
    if (!d.telemetry.empty()) {
        dev.telemetry = d.telemetry;
        dev.telemetryTime = now;
    }
}

// CRSF frames are big endian. The advertised length counts type through CRC,
// excluding the address and length. The last OTA fragment can have padding.
inline void crsf(Decoded& d, const std::vector<uint8_t>& data) {
    if (data.size() < 4 || data[1] < 2 || data[1] > 62) return;
    const size_t length = data[1] + 2;
    if (length > data.size() || crc::msbBytes<8, 0xd5>(data.data() + 2, length - 3, 0) != data[length - 1]) return;
    const auto* p = data.data() + 3;
    const size_t size = length - 4;
    auto u16 = [p](int i) { return (p[i] << 8) | p[i + 1]; };
    auto s16 = [u16](int i) { return (int16_t)u16(i); };
    auto s32 = [u16](int i) { return (int32_t)(((uint32_t)u16(i) << 16) | u16(i + 2)); };
    const int type = data[2];
    char text[200];
    if (type == 0x02 && size >= 15) {
        const double lat = s32(0) / 1e7, lon = s32(4) / 1e7;
        const int alt = u16(12) - 1000;
        if (p[14] && std::abs(lat) <= 90 && std::abs(lon) <= 180) {
            d.hasPos = true;
            d.lat = lat;
            d.lon = lon;
            d.altM = alt;
        }
        std::snprintf(text, sizeof text, "GPS %.7f %.7f, %d m, %.1f km/h, %.2f deg, %d sats",
                      lat, lon, alt, u16(8) / 10., u16(10) / 100., p[14]);
    } else if (type == 0x07 && size >= 2) {
        std::snprintf(text, sizeof text, "Vario %.2f m/s", s16(0) / 100.);
    } else if (type == 0x08 && size >= 8) {
        std::snprintf(text, sizeof text, "Battery %.1f V, %.1f A, %d mAh, %d%%",
                      s16(0) / 10., s16(2) / 10., (u16(4) << 8) | p[6], p[7]);
    } else if (type == 0x09 && size >= 2) {
        const int alt = u16(0);
        const double metres = (alt & 32768) ? alt & 32767 : (alt - 10000) / 10.;
        if (size >= 3) {
            const int v = (int8_t)p[2];
            const double climb = std::copysign(std::expm1(std::abs(v) * .026), v);
            std::snprintf(text, sizeof text, "Baro %.1f m, %.2f m/s", metres, climb);
        } else {
            std::snprintf(text, sizeof text, "Baro %.1f m", metres);
        }
    } else if (type == 0x14 && size >= 10) {
        std::snprintf(text, sizeof text, "UL RSSI -%d/-%d dBm, LQ %d%%, SNR %d dB, antenna %d, mode %d, power index %d, DL -%d dBm, LQ %d%%, SNR %d dB",
                      p[0], p[1], p[2], (int8_t)p[3], p[4], p[5], p[6], p[7], p[8], (int8_t)p[9]);
    } else if (type == 0x1e && size >= 6) {
        constexpr double degrees = 180. / (10000 * 3.141592653589793);
        std::snprintf(text, sizeof text, "Pitch %.2f, roll %.2f, yaw %.2f deg",
                      s16(0) * degrees, s16(2) * degrees, s16(4) * degrees);
    } else if (type == 0x21 && size) {
        std::string mode;
        for (size_t i = 0; i < size && p[i]; ++i)
            mode += p[i] >= 32 && p[i] < 127 ? (char)p[i] : '?';
        std::snprintf(text, sizeof text, "Flight mode %s", mode.c_str());
    } else {
        std::snprintf(text, sizeof text, "type 0x%02X, %zu bytes", type, size);
    }
    d.telemetry = std::string("CRSF ") + text;
    d.detail += ", " + d.telemetry + ", raw " + hexOf(data.data(), length);
}

// Stubborn Sender starts at one and finishes with index zero. A retransmit
// must not append the same bytes twice. Never fill holes in a partial message.
struct Assembly {
    int expected = 1;
    double last = -1;
    std::vector<uint8_t> bytes, mavTail;

    // ExpressLRS SerialMavlink wraps chunks in a USB-addressed envelope.
    // One MAVLink message may span multiple complete envelopes.
    void finish(Decoded& d) {
        if (bytes.size() < 2 || bytes[0] != 0x10) {
            crsf(d, bytes);
            return;
        }
        const size_t count = bytes[1];
        if (count > 62 || count + 2 > bytes.size()) {
            mavTail.clear();
            return;
        }
        mavTail.insert(mavTail.end(), bytes.begin() + 2, bytes.begin() + 2 + count);
        size_t used = 0;
        for (const auto& message : mavlinkScan(mavTail.data(), mavTail.size(), &used)) {
            d.telemetry = "MAVLink " + message.id + " " + message.type + ", " + message.detail;
            d.detail += ", " + d.telemetry;
            if (message.hasPos) {
                d.hasPos = true;
                d.lat = message.lat;
                d.lon = message.lon;
                d.altM = message.altM;
            }
        }
        mavTail.erase(mavTail.begin(), mavTail.begin() + used);
    }

    void feed(Decoded& d, double now) {
        const int index = d.fragmentIndex;
        if (index < 0 || d.fragment.empty()) return;
        const bool gap = now < last || now - last > 3;
        if (gap || (index == 1 && expected > 2)) mavTail.clear();
        if (index == 1 || gap) {
            bytes.clear();
            expected = 1;
        }
        if (index == expected - 1 && index > 0) return;
        if ((index && index != expected) || bytes.size() >= 65) {
            mavTail.clear();
            bytes.clear();
            expected = 1;
            return;
        }
        if (!index && bytes.empty()) return;
        bytes.insert(bytes.end(), d.fragment.begin(), d.fragment.end());
        last = now;
        if (index) {
            ++expected;
            return;
        }
        finish(d);
        bytes.clear();
        expected = 1;
    }
};

} // namespace dect2::rclink::ota
