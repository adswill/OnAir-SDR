// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT: messages out of packets and back (see navdat_files.h)
#include "dect2/navdat/navdat_files.h"
#include <algorithm>
#include <string_view>
#include <unordered_map>

namespace dect2::navdat {

int packetCount(size_t n, int bytes) {
    const size_t room = (size_t)bytes - 4, rest = n % room;
    return (int)(n / room + (rest ? 1 : 0) + (rest == room - 1 ? 1 : 0));
}

std::vector<Bits> splitMessage(MessageHead h, const uint8_t* file, size_t n, int bytes, Assumptions::Crc c, bool toggle, int firstId) {
    const size_t hb = (size_t)headBytes(h.mode);
    if (!n || n > (size_t)kFileMax || bytes < (int)hb + 6) return {};
    h.length = (uint32_t)n;
    h.packets = packetCount(hb + n, bytes);
    std::vector<uint8_t> all = packHead(h, c);
    if (all.empty()) return {};
    all.insert(all.end(), file, file + n);
    const size_t room = (size_t)bytes - 4;
    std::vector<Bits> out;
    for (size_t at = 0; at < all.size();) {
        const size_t left = all.size() - at, take = left >= room ? room : std::min(left, room - 2);
        PacketHeader p;
        p.toggle = toggle; p.first = !at; p.last = take == left; p.id = (firstId + (int)out.size()) & 1023;
        out.push_back(packPacket(p, all.data() + at, take, bytes, c));
        at += take;
    }
    return out;
}

// ---------------------------------------------------------------- one message
std::vector<uint8_t> Received::data() const {
    std::vector<uint8_t> v;
    v.reserve(held);
    for (const auto& p : parts) v.insert(v.end(), p.second.begin(), p.second.end());
    if (complete && v.size() > head.length) v.resize(head.length);   // padding without the mark
    return v;
}

std::string Received::text(Assumptions::Text t, const std::string& gap) const {
    if (!hasHead || head.type != 0 || head.encrypted()) return {};
    if (complete) { const auto v = data(); return decodeText(v.data(), v.size(), t); }
    std::vector<std::vector<uint8_t>> runs;      // packets without a hole between them
    int next = -1;
    for (const auto& [k, v] : parts) {
        if (k != next) runs.emplace_back();
        runs.back().insert(runs.back().end(), v.begin(), v.end());
        next = k + 1;
    }
    using Text = Assumptions::Text;
    if (t == Text::Auto) t = std::all_of(runs.begin(), runs.end(), [](const auto& r) { return validUtf8(r.data(), r.size(), true); }) ? Text::Utf8 : Text::Latin1;
    std::string s;
    for (const auto& r : runs) {
        size_t a = 0, n = r.size();
        if (t == Text::Utf8) {                   // a character that lies across a hole is left out
            if (&r != &runs.front()) while (a < n && a < 3 && (r[a] & 0xC0) == 0x80) a++;
            for (size_t cut = 0; cut <= 3 && a + cut <= r.size(); cut++) if (validUtf8(r.data() + a, r.size() - a - cut)) { n = r.size() - cut; break; }
        }
        if (&r != &runs.front()) s += gap;
        s += decodeText(r.data() + a, n - a, t);
    }
    if (next != count) s += gap;
    return s;
}

// ---------------------------------------------------------------- comparing
namespace {
// Is b a broadcast of the same message as a, as far as the head says? Everything but the broadcast count
bool sameHead(const Received& a, const Received& b) {
    const MessageHead &x = a.head, &y = b.head;
    if (a.packetBytes != b.packetBytes || x.number != y.number || x.subject != y.subject || x.length != y.length || x.packets != y.packets || x.mode != y.mode
        || x.priority != y.priority || x.type != y.type || x.mmsi != y.mmsi || x.area.zone != y.area.zone || x.area.radiusNm != y.area.radiusNm) return false;
    for (int i = 0; i < 4; i++) if (x.area.p[i].lat != y.area.p[i].lat || x.area.p[i].lon != y.area.p[i].lon) return false;
    return true;
}
// Packets of b that a does not have, b's numbers moved by `shift`; -1 when one that both have differs
int fresh(const Received& a, const Received& b, int shift = 0) {
    int n = 0;
    for (const auto& [k, v] : b.parts) {
        const auto it = a.parts.find(k + shift);
        if (it == a.parts.end()) n++;
        else if (it->second != v) return -1;
    }
    return n;
}
// Where fragment f fits into message m: the shifts of its packet numbers. At least one packet has to be the same in both, and one that says something:
// not a short rest, not one value repeated, not a packet the message has twice.
std::vector<int> fits(const Received& m, const Received& f) {
    std::vector<int> out;
    if (m.packetBytes != f.packetBytes) return out;
    auto view = [](const std::vector<uint8_t>& v) { return std::string_view((const char*)v.data(), v.size()); };
    auto telling = [](const std::vector<uint8_t>& v) { return v.size() >= 32 && std::any_of(v.begin(), v.end(), [&](uint8_t x) { return x != v[0]; }); };
    std::unordered_map<std::string_view, int> known;      // -1: there twice
    for (const auto& [k, v] : m.parts) if (telling(v)) if (const auto r = known.try_emplace(view(v), k); !r.second) r.first->second = -1;
    std::vector<int> tried;
    for (const auto& [k, v] : f.parts) {
        const auto it = known.find(view(v));
        if (it == known.end() || it->second < 0) continue;
        const int s = it->second - k;
        if (std::find(tried.begin(), tried.end(), s) != tried.end()) continue;
        if (tried.size() >= 8) return {};                 // the same few packets over and over: no telling where it belongs
        tried.push_back(s);
        const int last = f.parts.rbegin()->first + s;
        if (f.parts.begin()->first + s < 1 || last >= m.count || (last == m.count - 1) != f.ended) continue;
        if (m.firstId == 0 && (s < 0 || s % 1024)) continue;   // its IDs start at 0: the ID is the number of the packet
        if (fresh(m, f, s) >= 0) out.push_back(s);
    }
    return out;
}
size_t cost(const Received& m) { return 512 + m.held + 96 * m.parts.size(); }   // with what the map needs
} // namespace

// ---------------------------------------------------------------- packets in
Reassembler::Slot Reassembler::slot(const uint8_t* bits, int bytes, Assumptions::Crc c) {
    Slot r = Slot::Bad;
    PacketHeader h;
    std::vector<uint8_t> useful;
    if (bits && isFiller(bits, bytes)) r = Slot::Filler;
    else if (bits && parsePacket(bits, bytes, c, h, useful)) { r = Slot::Packet; take(h, useful, bytes, c); }
    if (cur_ && over(*cur_)) finish(cur_);
    if (alt_ && over(*alt_)) finish(alt_);
    slots_++;
    return r;
}

void Reassembler::gap() { finish(cur_); finish(alt_); }

void Reassembler::clear() {
    cur_.reset(); alt_.reset();
    messages_.clear(); fragments_.clear(); completed_.clear();
    rev_++;
}

void Reassembler::restore(std::vector<Received> messages, std::vector<Received> fragments) {
    clear();
    for (auto* l : {&messages, &fragments}) for (Received& m : *l) {
        const bool whole = l == &messages;
        const int end = whole ? m.count : kPacketsMax + 1024;
        if (m.hasHead != whole || m.parts.empty() || m.packetBytes < 6 || m.packetBytes > 8192 || m.count < 0 || m.count > 2 * kPacketsMax || m.head.length > kFileMax) continue;
        if (m.parts.begin()->first < 0 || m.parts.rbegin()->first >= end) continue;
        if (std::any_of(m.parts.begin(), m.parts.end(), [&](const auto& p) { return p.second.size() > (size_t)m.packetBytes; })) continue;
        if (!m.id || find(m.id) || std::any_of(fragments_.begin(), fragments_.end(), [&](const Received& o) { return o.id == m.id; })) m.id = 0;
        m.held = 0;
        for (const auto& p : m.parts) m.held += p.second.size();
        m.complete = m.complete && whole && !m.missing();
        m.firstSlot = m.lastSlot = 0;
        lastId_ = std::max(lastId_, m.id);
        (whole ? messages_ : fragments_).push_back(std::move(m));
    }
    for (auto* l : {&messages_, &fragments_}) for (Received& m : *l) if (!m.id) m.id = ++lastId_;
    trim();
}

const Received* Reassembler::find(uint32_t id) const {
    for (const auto& m : messages_) if (m.id == id) return &m;
    return nullptr;
}

void Reassembler::take(const PacketHeader& h, std::vector<uint8_t>& useful, int bytes, Assumptions::Crc c) {
    if ((cur_ && cur_->m.packetBytes != bytes) || (alt_ && alt_->m.packetBytes != bytes)) gap();
    Run r;
    r.toggle = h.toggle; r.slot0 = slots_;
    r.m.packetBytes = bytes; r.m.firstId = h.id;
    r.m.firstSlot = r.m.lastSlot = slots_;
    if (h.first) {
        const int hb = parseHead(useful.data(), useful.size(), c, r.m.head);
        if (!hb) return;
        const MessageHead& m = r.m.head;
        // Does the number of packets fit the length? From a count without the head up to a head in a packet of its own
        const size_t room = (size_t)bytes - 4;
        if ((size_t)m.packets < (m.length + room - 1) / room || m.packets > packetCount((size_t)hb, bytes) + packetCount(m.length, bytes)) return;
        r.m.count = std::max(m.packets, (int)((m.length + (size_t)hb + room - 1) / room));
        if (h.last != (r.m.count == 1)) return;
        r.m.hasHead = true;
        useful.erase(useful.begin(), useful.begin() + hb);
        gap();
        r.m.held = useful.size();
        r.m.parts.emplace(0, std::move(useful));
        cur_ = std::move(r);
    } else {
        if (cur_ && add(*cur_, h, useful)) { alt_.reset(); return trim(); }
        if (alt_ && add(*alt_, h, useful)) { finish(cur_); cur_ = std::exchange(alt_, std::nullopt); return trim(); }
        r.m.ended = h.last;
        r.m.held = useful.size();
        r.m.parts.emplace(h.id, std::move(useful));
        (cur_ ? alt_ : cur_) = std::move(r);
    }
    rev_++;
    trim();
}

// The packet of the present slot, when its toggle bit and its ID are the ones that are due
bool Reassembler::add(Run& r, const PacketHeader& h, std::vector<uint8_t>& useful) {
    Received& m = r.m;
    const uint64_t at = slots_ - r.slot0;
    if (h.toggle != r.toggle || h.id != (int)(((uint64_t)m.firstId + at) & 1023) || at >= (uint64_t)(m.hasHead ? m.count : kPacketsMax)) return false;
    if (m.hasHead && h.last != ((int)at == m.count - 1)) return false;
    if (m.held + useful.size() > (m.hasHead ? (size_t)m.head.length : (size_t)kFileMax) + (size_t)m.packetBytes) return false;
    m.held += useful.size();
    m.parts.emplace((m.hasHead ? 0 : m.firstId) + (int)at, std::move(useful));
    m.ended = !m.hasHead && h.last;
    m.lastSlot = slots_;
    rev_++;
    return true;
}

// After this slot: nothing more to come. A fragment ends when its packet IDs have gone round unseen
bool Reassembler::over(const Run& r) const {
    return r.m.hasHead ? slots_ - r.slot0 + 1 >= (uint64_t)r.m.count : r.m.ended || slots_ - r.m.lastSlot >= 1023;
}

// ---------------------------------------------------------------- messages
void Reassembler::finish(std::optional<Run>& r) {
    if (!r) return;
    Received m = std::move(r->m);
    r.reset();
    if (m.hasHead) storeMessage(std::move(m)); else storeFragment(std::move(m));
    rev_++;
    trim();
}

void Reassembler::settle(Received& m) {
    if (m.complete || (int)m.parts.size() != m.count) return;
    // The length should be that of the file. Also taken: a length that counts the head too, and a last packet that is padded without the mark
    const size_t len = m.head.length, last = m.parts.rbegin()->second.size();
    if (m.held != len && m.held + (size_t)headBytes(m.head.mode) != len && (m.held < len || m.held - len > last)) return;
    m.complete = true;
    completed_.push_back(m.id);
    if (completed_.size() > lim_.maxMessages) completed_.erase(completed_.begin());
}

// Puts what m has into messages_[at], which then goes to the end
void Reassembler::merge(size_t at, Received& m, int shift) {
    Received& e = messages_[at];
    for (auto& [k, v] : m.parts) {
        const size_t n = v.size();
        if (e.parts.emplace(k + shift, std::move(v)).second) e.held += n;
    }
    e.heard += m.heard;
    e.lastSlot = std::max(e.lastSlot, m.lastSlot);
    if (m.hasHead) e.head.count = m.head.count;
    settle(e);
    std::rotate(messages_.begin() + (ptrdiff_t)at, messages_.begin() + (ptrdiff_t)at + 1, messages_.end());
}

void Reassembler::storeMessage(Received m) {
    std::vector<size_t> cand;
    for (size_t i = messages_.size(); i-- > 0;) if (sameHead(messages_[i], m) && fresh(messages_[i], m) >= 0) cand.push_back(i);
    // With several that agree (they differ among themselves) only one that has all of m, or that m has all of: anything else would be a guess
    if (cand.size() > 1) std::erase_if(cand, [&](size_t i) { return fresh(messages_[i], m) && fresh(m, messages_[i]); });
    if (!cand.empty()) merge(cand[0], m, 0);
    else {
        m.id = ++lastId_;
        settle(m);
        messages_.push_back(std::move(m));
    }
    tidy();
}

// Merges f into the one message it fits; false when there is none or more than one
bool Reassembler::place(Received& f) {
    int found = 0, shift = 0;
    size_t at = 0;
    for (size_t i = 0; i < messages_.size(); i++) for (int s : fits(messages_[i], f)) {
        found++; at = i; shift = s;
        if (!fresh(messages_[i], f, s)) { merge(i, f, s); return true; }   // nothing new in it
    }
    if (found != 1) return false;
    merge(at, f, shift);
    return true;
}

void Reassembler::storeFragment(Received f) {
    if (place(f)) return tidy();
    for (auto& o : fragments_) if (o.packetBytes == f.packetBytes && o.ended >= f.ended && !fresh(o, f)) { o.heard++; o.lastSlot = f.lastSlot; return; }
    std::erase_if(fragments_, [&](const Received& o) { return o.packetBytes == f.packetBytes && f.ended >= o.ended && !fresh(f, o); });
    f.id = ++lastId_;
    fragments_.push_back(std::move(f));
}

// The last message got something new: a fragment may fit now, and older entries of it may have nothing of their own any more
void Reassembler::tidy() {
    for (size_t i = 0; i < fragments_.size();) {
        if (!fits(messages_.back(), fragments_[i]).empty() && place(fragments_[i])) { fragments_.erase(fragments_.begin() + (ptrdiff_t)i); i = 0; }
        else i++;
    }
    const uint32_t keep = messages_.back().id;
    const Received* m = &messages_.back();
    std::vector<uint32_t> gone;
    for (const auto& o : messages_) if (o.id != keep && sameHead(o, *m) && !fresh(*m, o)) gone.push_back(o.id);
    std::erase_if(messages_, [&](const Received& o) { return std::find(gone.begin(), gone.end(), o.id) != gone.end(); });
}

// Keeps to the limits: fragments go first, then the messages not heard for the longest time
void Reassembler::trim() {
    while (fragments_.size() > lim_.maxFragments) fragments_.erase(fragments_.begin());
    while (messages_.size() > lim_.maxMessages) messages_.erase(messages_.begin());
    size_t used = (cur_ ? cost(cur_->m) : 0) + (alt_ ? cost(alt_->m) : 0);
    for (const auto* l : {&fragments_, &messages_}) for (const auto& m : *l) used += cost(m);
    for (auto* l : {&fragments_, &messages_}) while (used > lim_.maxBytes && !l->empty()) { used -= cost(l->front()); l->erase(l->begin()); }
    if (used > lim_.maxBytes) { cur_.reset(); alt_.reset(); }
}

} // namespace dect2::navdat
