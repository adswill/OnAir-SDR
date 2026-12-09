// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/guide.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::kaalm {

namespace {
constexpr uint32_t kEntryTtlSuperframes = 100;   // 4 minutes: longer than the slowest cycle of the guide chunks

std::string cutUtf8(const std::string& s, size_t maxBytes) {
    if (s.size() <= maxBytes) return s;
    size_t n = maxBytes;
    while (n > 0 && ((uint8_t)s[n] & 0xC0) == 0x80) n--;   // do not split a multi-byte character
    return s.substr(0, n);
}
void chunksOf(std::vector<MetaChunk>& out, uint8_t item, const std::vector<uint8_t>& b, size_t ck) {
    for (size_t off = 0; off < b.size(); off += ck) {
        MetaChunk c;
        c.item = (MetaItem)item;
        c.total = (uint8_t)b.size();
        c.offset = (uint8_t)off;
        c.len = (uint8_t)std::min(ck, b.size() - off);
        std::memcpy(c.data, &b[off], c.len);
        out.push_back(c);
    }
}
void be16(std::vector<uint8_t>& v, unsigned x) { v.push_back((uint8_t)(x >> 8)); v.push_back((uint8_t)x); }
unsigned rd16(const uint8_t* d) { return (unsigned)d[0] << 8 | d[1]; }
}  // namespace

GuideSettings guideSettingsFor(const BroadcastProfile& p) {
    GuideSettings s;
    if (p.autoLayers) { s.maxUpcoming = 3; s.maxTitle = 16; }
    return s;
}

std::vector<MetaChunk> guideChunks(const GuideSchedule& s, double tSec, const GuideSettings& set, size_t chunkBytes) {
    std::vector<MetaChunk> out;
    if (s.tracks.empty()) return out;
    const size_t ck = std::max<size_t>(8, std::min(chunkBytes, kMetaChunkPayload));
    size_t cur = 0;
    for (size_t i = 0; i < s.tracks.size(); i++)
        if (s.tracks[i].startSec <= tSec + 1e-6) cur = i;
    const GuideTrack& t = s.tracks[cur];
    double el = std::max(0.0, tSec - t.startSec);
    if (t.durationSec > 0) el = std::min<double>(el, t.durationSec);
    std::vector<uint8_t> now;
    be16(now, t.counter); be16(now, s.trackCount); be16(now, t.durationSec); be16(now, (unsigned)std::min(65535.0, std::floor(el + 0.5)));
    std::vector<MetaChunk> clock;
    chunksOf(clock, kGuideNowItem, now, ck);
    std::vector<MetaChunk> entries;
    for (size_t i = cur + 1; i < s.tracks.size() && i <= cur + set.maxUpcoming; i++) {
        const GuideTrack& u = s.tracks[i];
        std::vector<uint8_t> b;
        be16(b, u.counter); be16(b, u.durationSec);
        const std::string title = cutUtf8(u.title, std::min<size_t>(set.maxTitle, 40));
        b.insert(b.end(), title.begin(), title.end());
        be16(b, crc16(b.data(), b.size()));
        chunksOf(entries, (uint8_t)(kGuideEntryItem0 + u.counter % kGuideRing), b, ck);
    }
    out.insert(out.end(), clock.begin(), clock.end());
    for (size_t i = 0; i < entries.size(); i++) {
        out.push_back(entries[i]);
        if (i % 4 == 3 && i + 1 < entries.size()) out.insert(out.end(), clock.begin(), clock.end());
    }
    return out;
}

void GuideAssembler::clear() { *this = GuideAssembler(); }

void GuideAssembler::add(const MetaChunk& c, uint32_t superframe) {
    const int it = (int)c.item;
    if (c.len == 0 || (size_t)c.offset + c.len > c.total) return;
    if (it == kGuideNowItem) {
        if (c.total != 8 || c.offset != 0 || c.len != 8) return;
        const uint16_t counter = (uint16_t)rd16(c.data);
        if (clock_ && (uint16_t)(counter - counter_) > 0x8000) {   // the counter went back: another broadcast, forget the old list
            for (auto& s : slot_) s = Slot();
            for (auto& p : part_) p = Part();
        }
        clock_ = true;
        counter_ = counter;
        count_ = (uint16_t)rd16(c.data + 2);
        dur_ = (uint16_t)rd16(c.data + 4);
        elapsed_ = (uint16_t)rd16(c.data + 6);
        clockSf_ = superframe;
        return;
    }
    if (it < kGuideEntryItem0 || it >= kGuideEntryItem0 + kGuideRing || c.total < 6) return;
    Part& p = part_[it - kGuideEntryItem0];
    if (p.buf.size() != c.total) { p.buf.assign(c.total, '\0'); p.have.assign(c.total, 0); }
    std::memcpy(&p.buf[c.offset], c.data, c.len);
    std::memset(&p.have[c.offset], 1, c.len);
    if (std::find(p.have.begin(), p.have.end(), 0) != p.have.end()) return;
    const uint8_t* d = (const uint8_t*)p.buf.data();
    const size_t n = p.buf.size();
    if (crc16(d, n - 2) != rd16(d + n - 2)) return;   // chunks of two versions mixed, or damaged: wait for the next round
    Slot& s = slot_[it - kGuideEntryItem0];
    s.valid = true;
    s.e.counter = (uint16_t)rd16(d);
    s.e.durationSec = (uint16_t)rd16(d + 2);
    s.e.title.assign((const char*)d + 4, n - 6);
    s.sf = superframe;
}

GuideView GuideAssembler::view(uint32_t superframe, double extraSec, double sfSec) const {
    GuideView v;
    if (!clock_) return v;
    v.valid = true;
    v.superframe = superframe;
    v.counter = counter_;
    v.trackCount = count_;
    v.trackIndex = count_ > 0 ? (int)((counter_ - 1u) % count_) + 1 : 0;
    v.durationSec = dur_;
    const double since = (double)(uint32_t)(superframe - clockSf_) * sfSec + std::max(0.0, extraSec);
    v.elapsedSec = elapsed_ + since;
    if (dur_ > 0) v.elapsedSec = std::min<double>(v.elapsedSec, dur_);
    for (const auto& s : slot_) {
        if (!s.valid || (uint32_t)(superframe - s.sf) > kEntryTtlSuperframes) continue;
        const unsigned ahead = (uint16_t)(s.e.counter - counter_);
        if (ahead >= 1 && ahead <= (unsigned)kGuideRing) v.upcoming.push_back(s.e);
    }
    std::sort(v.upcoming.begin(), v.upcoming.end(), [&](const GuideEntry& a, const GuideEntry& b) { return (uint16_t)(a.counter - counter_) < (uint16_t)(b.counter - counter_); });
    return v;
}

}  // namespace dect2::kaalm
