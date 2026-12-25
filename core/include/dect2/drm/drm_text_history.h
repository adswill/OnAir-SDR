// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Bounded per-service DRM text message history keyed by short id (0..3) and invalidated on 24-bit service id changes or receiver reset.
#pragma once
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <string_view>
#include <vector>

namespace dect2 {

inline constexpr size_t kMaxDrmTextPrevious = 50;

struct DrmTextMessage {
    int64_t timestamp = 0;   // Unix epoch seconds when received
    std::string text;
};

struct DrmTextHistoryView {
    int shortId = -1;
    uint32_t serviceId = 0;
    std::string current;
    std::vector<DrmTextMessage> previous;   // newest first, up to kMaxDrmTextPrevious entries
};

inline bool isDrmAsciiSpace(unsigned char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' || c == '\f';
}

inline std::string trimDrmTextMessage(std::string_view s) {
    size_t a = 0;
    size_t b = s.size();
    while (a < b) {
        if (isDrmAsciiSpace((unsigned char)s[a])) {
            a += 1;
        } else if (b - a >= 2 && (unsigned char)s[a] == 0xC2 && (unsigned char)s[a + 1] == 0xA0) {
            a += 2;   // UTF-8 NBSP
        } else if (b - a >= 3 && (unsigned char)s[a] == 0xE3 && (unsigned char)s[a + 1] == 0x80 && (unsigned char)s[a + 2] == 0x80) {
            a += 3;   // UTF-8 ideographic space
        } else {
            break;
        }
    }
    while (b > a) {
        if (isDrmAsciiSpace((unsigned char)s[b - 1])) {
            b -= 1;
        } else if (b - a >= 2 && (unsigned char)s[b - 2] == 0xC2 && (unsigned char)s[b - 1] == 0xA0) {
            b -= 2;
        } else if (b - a >= 3 && (unsigned char)s[b - 3] == 0xE3 && (unsigned char)s[b - 2] == 0x80 && (unsigned char)s[b - 1] == 0x80) {
            b -= 3;
        } else {
            break;
        }
    }
    return std::string(s.substr(a, b - a));
}

class DrmTextHistory {
public:
    // Updates the known 24-bit service id for a short id slot. Returns true when a different service replaced an existing one (slot was cleared).
    bool syncServiceId(int shortId, uint32_t serviceId) {
        if (shortId < 0 || shortId >= 4) return false;
        const uint32_t id = serviceId & 0xFFFFFFu;
        Slot& slot = slots_[shortId];
        if (slot.hasServiceId && slot.serviceId != id) {
            slot.current.clear();
            slot.entries.clear();
            slot.serviceId = id;
            return true;
        }
        slot.hasServiceId = true;
        slot.serviceId = id;
        return false;
    }

    // Records the latest decoded text for a short id. Blank text clears current display while preserving previous messages.
    void record(int shortId, std::string_view rawText, int64_t unixSeconds, size_t maxPrevious = kMaxDrmTextPrevious) {
        if (shortId < 0 || shortId >= 4) return;
        Slot& slot = slots_[shortId];
        const std::string trimmed = trimDrmTextMessage(rawText);
        slot.current = trimmed;
        if (trimmed.empty()) return;
        if (!slot.entries.empty() && slot.entries.front().text == trimmed) return;
        slot.entries.push_front({unixSeconds, trimmed});
        const size_t cap = maxPrevious + 1;
        while (slot.entries.size() > cap) slot.entries.pop_back();
    }

    void clearSlot(int shortId) {
        if (shortId < 0 || shortId >= 4) return;
        slots_[shortId].current.clear();
        slots_[shortId].entries.clear();
    }

    void clearAll() {
        for (auto& slot : slots_) slot = Slot{};
    }

    // Fills a snapshot for shortId. If expectedServiceId != 0 and the slot belongs to a different known service id, returns false.
    bool view(int shortId, uint32_t expectedServiceId, DrmTextHistoryView& out, size_t maxPrevious = kMaxDrmTextPrevious) const {
        out = {};
        if (shortId < 0 || shortId >= 4) return false;
        const Slot& slot = slots_[shortId];
        const uint32_t expected = expectedServiceId & 0xFFFFFFu;
        if (expected != 0 && slot.hasServiceId && slot.serviceId != expected) return false;
        out.shortId = shortId;
        out.serviceId = slot.hasServiceId ? slot.serviceId : 0;
        out.current = slot.current;
        const size_t start = (!slot.current.empty() && !slot.entries.empty() && slot.entries.front().text == slot.current) ? 1 : 0;
        const size_t end = slot.entries.size() > start ? std::min(slot.entries.size(), start + maxPrevious) : start;
        out.previous.reserve(end - start);
        for (size_t i = start; i < end; ++i) out.previous.push_back(slot.entries[i]);
        return true;
    }

private:
    struct Slot {
        bool hasServiceId = false;
        uint32_t serviceId = 0;
        std::string current;
        std::deque<DrmTextMessage> entries;
    };
    Slot slots_[4];
};

} // namespace dect2
