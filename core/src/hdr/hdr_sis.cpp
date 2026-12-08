// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Station Information Service PDUs (SY_IDD_1020s). Bit 0 of a PDU comes first and every field is sent most significant bit first.
#include "dect2/hdr/hdr_sis.h"
#include <algorithm>
#include <cmath>

namespace dect2 { namespace hdr {
namespace {

enum MsgId { kStationId = 0, kShortName = 1, kLongName = 2, kLocation = 4, kMessage = 5, kService = 6, kParameter = 7, kNames = 8, kAlert = 9 };

// payload bits of each message, 0 for the reserved ones
int payloadBits(int id) {
    static const int n[10] = {32, 22, 58, 32, 27, 58, 27, 22, 58, 58};
    return id >= 0 && id < 10 ? n[id] : 0;
}

constexpr int kCrcAt = 68;

uint32_t get(const uint8_t* p, int at, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) v = v << 1 | (p[at + i] & 1);
    return v;
}
int getSigned(const uint8_t* p, int at, int n) {
    const int v = (int)get(p, at, n);
    return v >= 1 << (n - 1) ? v - (1 << n) : v;
}
void put(std::vector<uint8_t>& b, uint32_t v, int n) {
    for (int i = n - 1; i >= 0; i--) b.push_back((v >> i) & 1);
}

// x^12 + x^11 + x^3 + x + 1 over the PDU with bit 79 as the highest term and the CRC field zero (4.10)
uint32_t crc12(const uint8_t* bits) {
    uint32_t r = 0;
    for (int i = kCrcAt - 1; i >= 0; i--) {
        r = r << 1 | (bits[i] & 1);
        if (r & 0x1000) r ^= 0x180B;
    }
    return r;
}

const char kShortChars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ ?-*$";

void utf8Put(std::string& s, uint32_t c) {
    if (c < 0x80) s += (char)c;
    else if (c < 0x800) { s += (char)(0xC0 | c >> 6); s += (char)(0x80 | (c & 0x3F)); }
    else { s += (char)(0xE0 | c >> 12); s += (char)(0x80 | ((c >> 6) & 0x3F)); s += (char)(0x80 | (c & 0x3F)); }
}

// encoding 0: ISO 8859-1, 4: UCS-2 little endian; anything else is reserved
std::string decodeText(const std::vector<uint8_t>& b, int encoding) {
    std::string s;
    const int width = encoding == 4 ? 2 : 1;
    if (encoding != 0 && encoding != 4) return s;
    for (size_t i = 0; i + (size_t)width <= b.size(); i += (size_t)width) {
        const uint32_t c = width == 2 ? (uint32_t)(b[i] | b[i + 1] << 8) : b[i];
        if (!c) break;
        utf8Put(s, c);
    }
    return s;
}

// UTF-8 to the narrowest of the two encodings, cut to maxBytes
std::vector<uint8_t> encodeText(const std::string& s, size_t maxBytes, int& encoding) {
    std::vector<uint32_t> cp;
    for (size_t i = 0; i < s.size();) {
        const uint8_t c = (uint8_t)s[i++];
        int more = c >= 0xE0 ? 2 : c >= 0xC0 ? 1 : 0;
        uint32_t v = more == 2 ? c & 0x0F : more == 1 ? c & 0x1F : c;
        while (more-- > 0 && i < s.size()) v = v << 6 | ((uint8_t)s[i++] & 0x3F);
        cp.push_back(v);
    }
    encoding = std::any_of(cp.begin(), cp.end(), [](uint32_t c) { return c > 0xFF; }) ? 4 : 0;
    std::vector<uint8_t> out;
    for (uint32_t c : cp) {
        if (out.size() + (encoding ? 2 : 1) > maxBytes) break;
        out.push_back((uint8_t)c);
        if (encoding) out.push_back((uint8_t)(c >> 8));
    }
    return out;
}

// the station message checksum (figure 4-7)
int messageSum(const std::vector<uint8_t>& b) {
    uint32_t s = 0;
    for (uint8_t c : b) s += c;
    s &= 0xFFFF;
    return (int)((((s >> 8) & 0x7F) + (s & 0xFF)) & 0x7F);
}

// ---- emergency alert: a message of control data followed by the text

constexpr size_t kAlertMaxBytes = 3 + 63 * 6;   // what the 6-bit fragment number can carry
constexpr int kAlertQuiet = 16;                 // PDUs without a fragment that end an alert
constexpr int kAlertSpacing = 12;               // the encoder repeats the alert at least this often
constexpr int kControlMin = 7, kControlMax = 63, kLocationsAt = 56, kMaxLocations = 31;
constexpr int kFullBits[3] = {20, 17, 17}, kShortBits[3] = {14, 10, 10};   // SAME, FIPS, ZIP

// CRC-7, x^7 + x^3 + 1, preset 0x42. The bytes go in from last to first, 7 bits each; bit 7 of a byte is added to bit 0
// of the byte after it, so bit 7 of the last byte is not covered.
int crc7(const std::vector<uint8_t>& m) {
    unsigned r = 0x42;
    auto step = [&r](unsigned bit) {
        r = r << 1 | bit;
        if (r & 0x80) r ^= 0x89;
    };
    for (size_t i = m.size(); i-- > 0;) {
        for (int b = 6; b > 0; b--) step((m[i] >> b) & 1u);
        step((m[i] & 1u) ^ (i ? m[i - 1] >> 7 : 0u));
    }
    for (int i = 0; i < 7; i++) step(0);
    return (int)r;
}

// control data fields: bit k is bit k % 8 of byte k / 8, least significant first
uint32_t lsbGet(const std::vector<uint8_t>& b, int at, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) v |= (uint32_t)((b[(size_t)((at + i) / 8)] >> ((at + i) % 8)) & 1) << i;
    return v;
}
void lsbPut(std::vector<uint8_t>& b, int& at, uint32_t v, int n) {
    for (int i = 0; i < n; i++, at++) {
        if ((size_t)(at / 8) >= b.size()) b.resize((size_t)(at / 8) + 1, 0);
        b[(size_t)(at / 8)] |= (uint8_t)(((v >> i) & 1) << (at % 8));
    }
}

std::vector<uint8_t> alertControl(const SisConfig& c) {
    std::vector<uint8_t> b(kControlMin, 0);
    int at = 28;
    lsbPut(b, at, (uint32_t)c.alertCategory1, 5);
    lsbPut(b, at, (uint32_t)c.alertCategory2, 5);
    int count = 0;
    if (c.alertFormat >= 0 && c.alertFormat < 3) {
        const int width = kFullBits[c.alertFormat];
        at = kLocationsAt;
        for (int v : c.alertLocations) {
            if (v < 0 || v >= 1 << width) continue;
            if (count == kMaxLocations || at + width + 1 > 8 * kControlMax) break;
            if (count++) lsbPut(b, at, 1, 1);   // a full-width value follows
            lsbPut(b, at, (uint32_t)v, width);
        }
        at = 47;
        lsbPut(b, at, count ? (uint32_t)c.alertFormat : 0u, 3);
        lsbPut(b, at, (uint32_t)count, 5);
    }
    if (b.size() % 2 == 0) b.push_back(0);
    return b;
}

// false when the format is undefined or the list runs past the control data
bool alertAreas(const std::vector<uint8_t>& control, int format, int count, std::vector<int>& out) {
    if (format > 2) return false;
    const int end = 8 * (int)control.size();
    int at = kLocationsAt, previous = 0;
    for (int i = 0; i < count; i++) {
        bool full = true;
        if (i) {
            if (at >= end) return false;
            full = lsbGet(control, at++, 1) != 0;
        }
        const int width = full ? kFullBits[format] : kShortBits[format];
        if (at + width > end) return false;
        int v = (int)lsbGet(control, at, width);
        at += width;
        // a short value gives the last three digits and those above the fifth; the two between stay
        if (!full) v = previous % 100000 / 1000 * 1000 + v % 1000 + v / 1000 * 100000;
        out.push_back(previous = v);
    }
    return true;
}

// text coding 0: ISO 8859-1; 1 (or 4, as the other SIS texts number it): UCS-2, little endian unless a byte order mark says otherwise
std::string alertText(std::vector<uint8_t> b, int coding) {
    if (coding == 0) return decodeText(b, 0);
    if (coding != 1 && coding != 4) return {};
    if (b.size() >= 2 && ((b[0] == 0xFF && b[1] == 0xFE) || (b[0] == 0xFE && b[1] == 0xFF))) {
        const bool big = b[0] == 0xFE;
        b.erase(b.begin(), b.begin() + 2);
        if (big) for (size_t i = 0; i + 1 < b.size(); i += 2) std::swap(b[i], b[i + 1]);
    }
    return decodeText(b, 4);
}

std::vector<uint8_t> readBytes(const uint8_t* p, int at, int n) {
    std::vector<uint8_t> v((size_t)n);
    for (int i = 0; i < n; i++) v[(size_t)i] = (uint8_t)get(p, at + 8 * i, 8);
    return v;
}

// n bytes of a text from `at`, zero filled past the end
void putBytes(std::vector<uint8_t>& b, const std::vector<uint8_t>& text, size_t& at, int n) {
    for (int i = 0; i < n; i++, at++) put(b, at < text.size() ? text[at] : 0, 8);
}

// frames needed when frame 0 holds `first` bytes and each later one `step`
int frameCount(size_t length, int first, int step) {
    return length <= (size_t)first ? 1 : 1 + (int)((length - (size_t)first + (size_t)step - 1) / (size_t)step);
}

} // namespace

// ---------------------------------------------------------------- encoder

SisEncoder::SisEncoder(const SisConfig& c) {
    auto add = [this](int id) -> std::vector<uint8_t>& {
        msgs_.push_back({id, {}});
        return msgs_.back().bits;
    };
    if (c.country.size() == 2) {
        auto& b = add(kStationId);
        for (char ch : c.country) put(b, (uint32_t)(ch - 'A') & 31, 5);
        put(b, 0, 3);
        put(b, (uint32_t)c.facilityId, 19);
    }
    if (!c.callSign.empty()) {
        auto& b = add(kShortName);
        for (size_t i = 0; i < 4; i++) {
            const char ch = i < c.callSign.size() ? c.callSign[i] : ' ';
            const size_t v = std::string(kShortChars).find(ch);
            put(b, v == std::string::npos ? 27 : (uint32_t)v, 5);
        }
        put(b, c.fmSuffix ? 1 : 0, 2);
    }
    for (const auto& a : c.audio) {
        auto& b = add(kService);
        put(b, 0, 2); put(b, (uint32_t)a.access, 1); put(b, (uint32_t)a.program, 6); put(b, (uint32_t)a.type, 8);
        put(b, 0, 5); put(b, (uint32_t)a.soundExp, 5);
    }
    for (const auto& d : c.data) {
        auto& b = add(kService);
        put(b, 1, 2); put(b, (uint32_t)d.access, 1); put(b, (uint32_t)d.type, 9); put(b, 0, 3); put(b, (uint32_t)d.mime, 12);
    }
    if (c.location) {
        const int alt = std::min(255, std::max(0, (int)std::lround(c.altM / 16.0)));
        for (int high = 1; high >= 0; high--) {
            auto& b = add(kLocation);
            put(b, (uint32_t)high, 1);
            put(b, (uint32_t)std::lround((high ? c.lat : c.lon) * 8192.0), 22);
            put(b, (uint32_t)(high ? alt >> 4 : alt), 4);
        }
    }
    for (const auto& p : c.params) {
        auto& b = add(kParameter);
        put(b, (uint32_t)p.first, 6);
        put(b, (uint32_t)p.second, 16);
    }
    int enc = 0;
    if (!c.name.empty()) {
        const std::vector<uint8_t> t = encodeText(c.name, 12, enc);
        const int frames = t.size() > 6 ? 2 : 1;
        size_t at = 0;
        for (int f = 0; f < frames; f++) {
            auto& b = add(kNames);
            put(b, 0, 1); put(b, (uint32_t)f, 4);
            if (f == 0) { put(b, (uint32_t)enc, 3); put(b, c.fmSuffix ? 1 : 0, 1); put(b, frames == 2 ? 1 : 0, 1); }
            else put(b, 0, 5);
            putBytes(b, t, at, 6);
        }
    }
    if (!c.slogan.empty()) {
        const std::vector<uint8_t> t = encodeText(c.slogan, 95, enc);
        const int frames = frameCount(t.size(), 5, 6);
        size_t at = 0;
        for (int f = 0; f < frames; f++) {
            auto& b = add(kNames);
            put(b, 1, 1); put(b, (uint32_t)f, 4);
            if (f == 0) { put(b, (uint32_t)enc, 3); put(b, 0, 3); put(b, (uint32_t)t.size(), 7); }
            else put(b, 0, 5);
            putBytes(b, t, at, f == 0 ? 5 : 6);
        }
    }
    if (!c.longName.empty()) {
        const std::string t = c.longName.substr(0, 56);
        const int frames = frameCount(t.size(), 7, 7);
        for (int f = 0; f < frames; f++) {
            auto& b = add(kLongName);
            put(b, (uint32_t)(frames - 1), 3); put(b, (uint32_t)f, 3);
            for (int i = 0; i < 7; i++) {
                const size_t at = (size_t)(f * 7 + i);
                put(b, at < t.size() ? (uint32_t)t[at] & 0x7F : 0, 7);
            }
            put(b, 0, 3);
        }
    }
    if (!c.message.empty()) {
        const std::vector<uint8_t> t = encodeText(c.message, 190, enc);
        const int frames = frameCount(t.size(), 4, 6);
        size_t at = 0;
        for (int f = 0; f < frames; f++) {
            auto& b = add(kMessage);
            put(b, (uint32_t)f, 5); put(b, 0, 2);
            if (f == 0) { put(b, 0, 1); put(b, (uint32_t)enc, 3); put(b, (uint32_t)t.size(), 8); put(b, (uint32_t)messageSum(t), 7); }
            else put(b, 0, 3);
            putBytes(b, t, at, f == 0 ? 4 : 6);
        }
    }
    if (!c.alert.empty()) {
        std::vector<uint8_t> t = alertControl(c);
        const int pairs = (int)t.size() / 2;   // control data is 2 * pairs + 1 bytes
        const std::vector<uint8_t> text = encodeText(c.alert, std::min<size_t>(400, kAlertMaxBytes - t.size()), enc);
        t.insert(t.end(), text.begin(), text.end());
        const int frames = frameCount(t.size(), 3, 6);
        std::vector<Msg> alert;
        size_t at = 0;
        for (int f = 0; f < frames; f++) {
            Msg m{kAlert, {}};
            auto& b = m.bits;
            put(b, (uint32_t)f, 6); put(b, 1, 2); put(b, 0, 2);   // fragment, sequence number, unused
            if (f == 0) { put(b, enc ? 1 : 0, 3); put(b, (uint32_t)t.size(), 9); put(b, (uint32_t)crc7(t), 7); put(b, (uint32_t)pairs, 5); }
            putBytes(b, t, at, f == 0 ? 3 : 6);
            alert.push_back(std::move(m));
        }
        // receivers drop an alert that pauses, so a long cycle carries it more than once
        std::vector<Msg> cycle = alert;
        for (size_t i = 0; i < msgs_.size(); i++) {
            if (i && i % kAlertSpacing == 0) cycle.insert(cycle.end(), alert.begin(), alert.end());
            cycle.push_back(std::move(msgs_[i]));
        }
        msgs_ = std::move(cycle);
    }
}

void SisEncoder::next(uint8_t* bits80) {
    std::vector<uint8_t> b;
    put(b, 0, 2);   // type 0, extension flag
    if (!msgs_.empty()) {
        const Msg& a = msgs_[pos_];
        pos_ = (pos_ + 1) % msgs_.size();
        put(b, (uint32_t)a.id, 4);
        b.insert(b.end(), a.bits.begin(), a.bits.end());
        const Msg& second = msgs_[pos_];
        if (msgs_.size() > 1 && a.bits.size() + second.bits.size() <= 54) {
            b[1] = 1;
            put(b, (uint32_t)second.id, 4);
            b.insert(b.end(), second.bits.begin(), second.bits.end());
            pos_ = (pos_ + 1) % msgs_.size();
        }
    }
    b.resize(kSisBits, 0);   // reserved, time lock and frame number bits stay zero
    const uint32_t crc = crc12(b.data());
    for (int i = 0; i < 12; i++) b[(size_t)(kCrcAt + i)] = (crc >> (11 - i)) & 1;
    std::copy(b.begin(), b.end(), bits80);
}

// ---------------------------------------------------------------- decoder

// A frame that contradicts what is held means the text changed, so the old frames go
void SisDecoder::Parts::put(int frame, int seq, std::vector<uint8_t> bytes) {
    const auto it = frames.find(frame);
    if (seq != sequence || (it != frames.end() && it->second != bytes)) frames.clear();
    sequence = seq;
    frames[frame] = std::move(bytes);
}

bool SisDecoder::Parts::join(size_t length, std::vector<uint8_t>& out) const {
    out.clear();
    for (int f = 0; out.size() < length; f++) {
        const auto it = frames.find(f);
        if (it == frames.end()) return false;
        out.insert(out.end(), it->second.begin(), it->second.end());
    }
    out.resize(length);
    return length > 0;
}

bool SisDecoder::push(const uint8_t* bits) {
    if (get(bits, kCrcAt, 12) != crc12(bits)) return false;
    if (bits[0]) return true;                       // type 1 is reserved
    ++sinceAlert_;   // an alert fragment in this PDU sets it back to 0
    const int count = bits[1] ? 2 : 1;
    int at = 2;
    for (int i = 0; i < count && at + 4 <= 64; i++) {
        const int id = (int)get(bits, at, 4), n = payloadBits(id);
        at += 4;
        if (!n || at + n > 64) break;
        // the zero filling after a single message reads as an all-zero station ID
        if (i == 0 || id != kStationId || get(bits, at, 32)) message(id, bits + at);
        at += n;
    }
    // an alert that is no longer repeated is over
    if (sinceAlert_ >= kAlertQuiet && !st_.alert.empty()) dropAlert();
    return true;
}

void SisDecoder::message(int id, const uint8_t* p) {
    switch (id) {
    case kStationId: {
        const int a = (int)get(p, 0, 5), b = (int)get(p, 5, 5);
        if (a < 26 && b < 26) st_.countryCode = {(char)('A' + a), (char)('A' + b)};
        st_.facilityId = (int)get(p, 13, 19);
        break;
    }
    case kShortName: {
        std::string s;
        for (int i = 0; i < 4; i++) {
            const uint32_t v = get(p, 5 * i, 5);
            if (v < 31) s += kShortChars[v];
        }
        while (!s.empty() && s.back() == ' ') s.pop_back();
        if (get(p, 20, 2) == 1) s += "-FM";
        st_.callSign = s;
        break;
    }
    case kLongName: longNameFrame(p); break;
    case kLocation: {
        const bool high = p[0] != 0;
        const double v = getSigned(p, 1, 22) / 8192.0;
        if (std::fabs(v) > (high ? 90.0 : 180.0)) break;
        if (high) { st_.latitude = v; altHi_ = (int)get(p, 23, 4); haveLat_ = true; }
        else { st_.longitude = v; altLo_ = (int)get(p, 23, 4); haveLon_ = true; }
        st_.haveLocation = haveLat_ && haveLon_;
        st_.altitudeM = (altHi_ << 4 | altLo_) * 16;
        break;
    }
    case kMessage: textMessage(p); break;
    case kService: {
        const uint32_t category = get(p, 0, 2);
        const int access = p[2];
        if (category == 0) {
            const int program = (int)get(p, 3, 6);
            if (program < 8) audio_[program] = {program, (int)get(p, 9, 8), access, (int)get(p, 22, 5)};
        } else if (category == 1) {
            const SisConfig::Dsd d{(int)get(p, 3, 9), (int)get(p, 15, 12), access};
            const bool known = std::any_of(data_.begin(), data_.end(), [&](const SisConfig::Dsd& e) { return e.type == d.type && e.mime == d.mime; });
            if (!known && data_.size() < 64) data_.push_back(d);
        }
        break;
    }
    case kParameter: {
        const uint32_t index = get(p, 0, 6);
        if (index == 0) {
            st_.haveLeapSeconds = true;
            st_.leapSecondsPending = getSigned(p, 6, 8);
            st_.leapSecondsCurrent = getSigned(p, 14, 8);
        } else if (index == 3) {
            st_.haveLocalTime = true;
            st_.tzOffsetMin = getSigned(p, 6, 11);
            st_.dstSchedule = (int)get(p, 17, 3);
            st_.dstLocal = p[20] != 0;
            st_.dstRegional = p[21] != 0;
        }
        break;
    }
    case kNames: nameOrSlogan(p); break;
    case kAlert: alertFrame(p); break;
    default: break;
    }
}

void SisDecoder::textMessage(const uint8_t* p) {
    const int frame = (int)get(p, 0, 5), seq = (int)get(p, 5, 2);
    if (frame == 0) {
        msgEnc_ = (int)get(p, 8, 3);
        msgLen_ = (int)get(p, 11, 8);
        msgSum_ = (int)get(p, 19, 7);
        msg_.put(0, seq, readBytes(p, 26, 4));
    } else msg_.put(frame, seq, readBytes(p, 10, 6));
    std::vector<uint8_t> t;
    if (msg_.join((size_t)msgLen_, t) && messageSum(t) == msgSum_) st_.message = decodeText(t, msgEnc_);
}

void SisDecoder::nameOrSlogan(const uint8_t* p) {
    const bool slogan = p[0] != 0;
    const int frame = (int)get(p, 1, 4);
    std::vector<uint8_t> t;
    if (slogan) {
        if (frame == 0) {
            sloganEnc_ = (int)get(p, 5, 3);
            sloganLen_ = (int)get(p, 11, 7);
            slogan_.put(0, 0, readBytes(p, 18, 5));
        } else slogan_.put(frame, 0, readBytes(p, 10, 6));
        if (slogan_.join((size_t)sloganLen_, t)) st_.slogan = decodeText(t, sloganEnc_);
        return;
    }
    if (frame > 1) return;
    if (frame == 0) {
        unameEnc_ = (int)get(p, 5, 3);
        unameFm_ = p[8] != 0;
        unameFrames_ = p[9] ? 2 : 1;
    }
    uname_.put(frame, 0, readBytes(p, 10, 6));
    if (unameFrames_ && uname_.join((size_t)unameFrames_ * 6, t)) st_.stationName = decodeText(t, unameEnc_) + (unameFm_ ? "-FM" : "");
}

void SisDecoder::longNameFrame(const uint8_t* p) {
    const int last = (int)get(p, 0, 3), frame = (int)get(p, 3, 3), seq = (int)get(p, 55, 3);
    std::vector<uint8_t> chars(7);
    for (int i = 0; i < 7; i++) chars[(size_t)i] = (uint8_t)get(p, 6 + 7 * i, 7);
    if (last != longLast_) long_.frames.clear();
    longLast_ = last;
    long_.put(frame, seq, chars);
    std::vector<uint8_t> t;
    if (long_.join((size_t)(last + 1) * 7, t)) st_.longName = decodeText(t, 0);
}

void SisDecoder::alertFrame(const uint8_t* p) {
    const int frame = (int)get(p, 0, 6), seq = (int)get(p, 6, 2);
    sinceAlert_ = 0;
    if (frame == 0) {
        alertEnc_ = (int)get(p, 10, 3);
        alertLen_ = (int)get(p, 13, 9);
        alertCrc_ = (int)get(p, 22, 7);
        alertCnt_ = (int)get(p, 29, 5);
        alert_.put(0, seq, readBytes(p, 34, 3));
    } else alert_.put(frame, seq, readBytes(p, 10, 6));
    std::vector<uint8_t> t;
    const size_t control = (size_t)alertCnt_ * 2 + 1;
    // without fragment 0 of this sequence number the length and CRC held are not this message's
    if (!alert_.frames.count(0) || !alert_.join((size_t)alertLen_, t)) return;
    if (control < kControlMin || control > t.size() || crc7(t) != alertCrc_) return;
    const std::string text = alertText(std::vector<uint8_t>(t.begin() + (std::ptrdiff_t)control, t.end()), alertEnc_);
    if (text.empty()) return;
    t.resize(control);
    const int category1 = (int)lsbGet(t, 28, 5), category2 = (int)lsbGet(t, 33, 5);
    const int format = (int)lsbGet(t, 47, 3), count = (int)lsbGet(t, 50, 5);
    st_.alert = text;
    st_.alertCategory1 = category1 ? category1 : -1;
    st_.alertCategory2 = category2 ? category2 : -1;
    std::vector<int> areas;
    const bool listed = count && alertAreas(t, format, count, areas);
    st_.alertLocationFormat = listed ? format : -1;
    st_.alertLocations = listed ? areas : std::vector<int>();
}

void SisDecoder::dropAlert() {
    st_.alert.clear();
    st_.alertCategory1 = st_.alertCategory2 = st_.alertLocationFormat = -1;
    st_.alertLocations.clear();
    alert_.frames.clear();
}

void SisDecoder::fill(HdrTelemetry& t) const {
    t.callSign = st_.callSign; t.stationName = st_.stationName; t.longName = st_.longName;
    t.slogan = st_.slogan; t.message = st_.message; t.alert = st_.alert;
    t.alertCategory1 = st_.alertCategory1; t.alertCategory2 = st_.alertCategory2;
    t.alertLocationFormat = st_.alertLocationFormat; t.alertLocations = st_.alertLocations;
    t.countryCode = st_.countryCode; t.facilityId = st_.facilityId;
    t.haveLocation = st_.haveLocation; t.latitude = st_.latitude; t.longitude = st_.longitude; t.altitudeM = st_.altitudeM;
    t.haveLocalTime = st_.haveLocalTime; t.tzOffsetMin = st_.tzOffsetMin; t.dstSchedule = st_.dstSchedule;
    t.dstLocal = st_.dstLocal; t.dstRegional = st_.dstRegional;
    t.haveLeapSeconds = st_.haveLeapSeconds; t.leapSecondsCurrent = st_.leapSecondsCurrent; t.leapSecondsPending = st_.leapSecondsPending;
}

}}
