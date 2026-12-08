// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GW FSK (Globe Wireless HF network): 100 Bd, 200 Hz shift bursts. A burst is cut out whole, then read by its length: channel marker,
// packet or acknowledgement.
#include "x40_fsk2.h"
#include <cstdint>

namespace dect2::x40 {
namespace {

constexpr double kBaud = 100, kShift = 200;

const struct { uint8_t code; const char* name; } kStations[] = {
    {0xCC, "LFI, Rogaland, Norway & 9MG, Georgetown, Malaysia"}, {0xB8, "HLF Seoul, South Korea"}, {0x9C, "VCS Halifax, Canada"},
    {0xAE, "KEJ Honolulu, Hawaii"}, {0x5E, "CPK Santa Cruz, Bolivia"}, {0xBE, "A9M Hamala, Bahrain"}, {0x63, "9HD Malta"},
    {0xF0, "XSV Tianjin, China"}, {0xC9, "ZLA Awanui, New Zealand"}, {0xD2, "ZSC Capetown, RSA"}, {0xFA, "KPH San Francisco, USA"},
    {0xC6, "WNU Slidell Radio, USA"}, {0xF6, "KHF Agana, Guam"}, {0xCE, "KFS Palo Alto, USA"}, {0xEE, "LSD836 Buenos Aires, Argentina"},
    {0xDE, "SAB Goeteborg, Sweden"}, {0xE3, "8PO Bridgetown, Barbados"}};

const char* stationName(uint8_t c) {
    for (const auto& s : kStations) if (s.code == c) return s.name;
    return "Unknown";
}

const struct { uint8_t code; char c; } kChars[] = {
    {0x60, '0'}, {0x20, '1'}, {0x40, '2'}, {0x00, '3'}, {0x70, '4'}, {0x30, '5'}, {0x50, '6'}, {0x10, '7'}, {0x68, '8'}, {0x28, '9'},
    {0x78, '<'}, {0x3E, '<'}, {0x4E, '<'}, {0xF8, '<'}, {0x2E, ','}, {0x7C, ','}, {0x5C, '.'}, {0x74, '$'}, {0x4C, '*'}, {0x27, 'A'},
    {0x47, 'B'}, {0x3F, 'B'}, {0x37, 'E'}, {0x07, 'E'}, {0x17, 'G'}, {0x7F, 'L'}, {0x63, 'L'}, {0x5F, 'N'}, {0x1F, 'O'}, {0x43, 'O'},
    {0x13, 'W'}};

std::string textOf(const uint8_t* d) {
    std::string s;
    for (int i = 0; i < 6; i++) {
        char c = 0;
        for (const auto& e : kChars) if (e.code == d[i]) c = e.c;
        if (c) s += c; else s += fmt("[0x%02X]", d[i]);
    }
    return s;
}

// twelve digits, two per byte, low half first; one other bit chooses between two readings of some values
std::string digitsOf(const uint8_t* d, bool shore) {
    static const char* const ship[2] = {"37152604", "37952684"};
    static const char* const land[2] = {"73596248", "73516240"};
    const char* const* t = shore ? land : ship;
    std::string s;
    for (int i = 0; i < 6; i++) {
        const int altLow = i < 5 ? d[i + 1] >> 7 : 0, altHigh = (d[i] >> 3) & 1;
        s += t[altLow][d[i] & 7];
        s += t[altHigh][(d[i] >> 4) & 7];
    }
    return s;
}

int field(const std::string& bits, size_t at, int n) {
    int v = 0;
    for (size_t i = at; i < at + (size_t)n; i++) v = (v << 1) | (i < bits.size() && bits[i] == '1');
    return v;
}

bool known(int type, int sub) {
    return (type == 5 && (sub == 102 || sub == 86 || sub == 118 || sub == 54 || sub == 41 || sub == 63)) || (type == 2 && (sub == 106 || sub == 101));
}

// inside a burst one tone may be sent alone for most of its length, so either of the pair keeps it open
bool eitherTone(const cf32* x, size_t n, double rate, double lo) {
    hf::Spectrum s; s.make(x, n, 512, rate);
    const double fl = std::max(1.4 * s.floorLevel(), 1e-20), b = s.binHz;
    const int half = std::max(2, (int)std::lround(47.0 / b));
    auto band = [&](double f) { double v = 0; for (int k = -half; k <= half; k++) v += std::max(0.0, s.at(f + k * b) - fl); return v; };
    const double a = band(lo), c = band(lo + kShift);
    double all = 0;
    for (double f = lo - 300; f <= lo + kShift + 300; f += b) all += std::max(0.0, s.at(f) - fl);
    return std::max(a, c) >= 2.0 * (2 * half + 1) * fl && a + c > 0.5 * all;
}

std::string inverted(std::string s) {
    for (char& c : s) c = c == '1' ? '0' : '1';
    return s;
}

class GwReceiver : public Decoder {
public:
    bool configure(double fs) override {
        if (!front_.configure(fs)) return false;
        reset();
        return true;
    }
    void reset() override {
        front_.dec.reset(); buf_.clear(); fresh_ = 0; active_ = false; misses_ = 0;
        packets_ = markers_ = bursts_ = unknown_ = 0; station_ = -1; shore_ = false; fragments_.clear(); haveTones_ = false;
    }
    void feed(const cf32* x, size_t n) override {
        front_.dec.process(x, n, [&](cf32 a) {
            buf_.push_back(a);
            if (++fresh_ >= kHop) { fresh_ = 0; look(); }
        });
    }
    void fill(X40Telemetry& t) const override {
        if (packets_ || markers_) t.headline = fmt("GW FSK: %d packets, %d channel markers", packets_, markers_);
        else t.headline = "listening for GW FSK bursts";
        if (haveTones_) t.facts.emplace_back("tones (last burst)", fmt("%.0f / %.0f Hz from the dial", lo_, lo_ + kShift));
        if (station_ >= 0) t.facts.emplace_back("last shore station", fmt("0x%02X (%s)", station_, stationName((uint8_t)station_)));
        if (bursts_) t.facts.emplace_back("bursts", fmt("%d analysed, %d not understood", bursts_, unknown_));
    }
private:
    static constexpr size_t kHop = 400, kWindow = 1024;

    // every 50 ms: is the tone pair there? A burst is read once it has ended.
    void look() {
        if (buf_.size() < kWindow) return;
        const cf32* last = buf_.data() + buf_.size() - kWindow;
        const hf::Pair p = hf::findPair(last, kWindow, front_.rate, kShift);
        const bool both = p.ok && p.conc > 0.5;
        if (both) tracked_ = p.lo;
        if (both || (active_ && eitherTone(last, kWindow, front_.rate, tracked_))) { active_ = true; misses_ = 0; out->energy(); }
        else if (active_) misses_++;
        if (active_ && (misses_ >= 3 || buf_.size() > (size_t)(30 * front_.rate))) {
            burst();
            active_ = false; misses_ = 0; buf_.clear();
        } else if (!active_) {
            const size_t keep = kWindow + (size_t)(0.2 * front_.rate);
            if (buf_.size() > keep) buf_.erase(buf_.begin(), buf_.end() - (long)keep);
        }
    }
    void burst() {
        const hf::Pair p = hf::findPair(buf_.data(), buf_.size(), front_.rate, kShift);
        if (!p.ok || p.conc < 0.5) return;
        hf::Demod d; d.configure(front_.rate, kBaud, p.lo, p.lo + kShift);
        const double L = d.symbolSamples();
        std::vector<hf::Soft> s;
        for (const cf32& a : buf_) s.push_back(d.push(a));
        std::vector<float> amp;
        for (const auto& v : s) amp.push_back(v.lo + v.hi);
        std::vector<float> sorted = amp;
        std::nth_element(sorted.begin(), sorted.begin() + (long)(sorted.size() * 95 / 100), sorted.end());
        const float thr = 0.5f * sorted[sorted.size() * 95 / 100];
        // first and last stretch of half a symbol above the threshold
        const size_t need = (size_t)(L / 2);
        size_t rise = 0, fall = 0, run = 0;
        bool found = false;
        for (size_t i = 0; i < amp.size(); i++) {
            run = amp[i] > thr ? run + 1 : 0;
            if (run >= need) { if (!found) { rise = i + 1 - run; found = true; } fall = i + 1; }
        }
        if (!found) return;
        const long n = std::lround((double)(fall - rise) / L);
        if (n < 8) return;
        // symbol clock from the tone changes
        double cr = 0, ci = 0;
        for (size_t i = rise + 1; i < fall; i++)
            if ((s[i].d > 0) != (s[i - 1].d > 0)) {
                const double a = 2 * kPi * (double)(i - rise) / L;
                cr += std::cos(a); ci += std::sin(a);
            }
        const double shift = std::atan2(ci, cr) / (2 * kPi) * L;
        std::string bits;
        double quality = 0;
        hf::SnrMeter m;
        bool first = true;
        for (long k = 0; k < n; k++) {
            const long at = std::lround((double)rise + shift + ((double)k + 0.5) * L) - 1;
            const hf::Soft& v = s[(size_t)std::min<long>(std::max<long>(at, 0), (long)s.size() - 1)];
            bits += v.d > 0 ? '1' : '0';          // the lower tone is 1
            quality += std::abs(v.d);
            if (first) { m.s = (double)v.amp() * v.amp(); m.n = (double)std::min(v.lo, v.hi) * std::min(v.lo, v.hi); first = false; }
            m.add(v);
        }
        if (quality / (double)n < 0.7) return;
        lo_ = p.lo; haveTones_ = true; bursts_++;
        read(bits, m.db(kBaud));
    }
    void read(const std::string& bits, float db) {
        const size_t n = bits.size();
        if (n > 144 && marker(bits, db)) return;
        if (n >= 63 && n <= 95 && packet(bits, db)) return;
        if (n >= 8 && n <= 11) {
            bool alternating = true;
            for (int i = 1; i < 6; i++) alternating = alternating && bits[(size_t)i] != bits[(size_t)i - 1];
            if (alternating) { out->row("ACK", "", "GW ACK", db); out->good(db, lo_ + kShift / 2); return; }
        }
        unknown_++;
        out->bad();
        out->row("Unknown", fmt("%zu bits", n), n > 200 ? bits.substr(0, 200) + "..." : bits, db);
    }
    bool marker(const std::string& heard, float db) {
        const std::string pattern = "0011100010100011";
        for (int sense = 0; sense < 2; sense++) {
            const std::string bits = sense ? inverted(heard) : heard;
            for (size_t at = bits.find(pattern); at != std::string::npos; at = bits.find(pattern, at + 1)) {
                uint8_t b[18];
                for (int i = 0; i < 18; i++) {
                    const long pos = (long)at - 8 + 8 * i;
                    b[i] = pos < 0 ? 0 : (uint8_t)field(bits, (size_t)pos, 8);
                }
                int code = 0, votes = 0;
                for (int i = 11; i < 17; i++) {
                    const int c = (int)std::count(b + 11, b + 17, b[i]);
                    if (c > votes) { votes = c; code = b[i]; }
                }
                if (votes < 4 || std::count(b + 8, b + 11, (uint8_t)0xF2) < 2) continue;
                std::string text = fmt("free channel marker from station 0x%02X (%s) |", code, stationName((uint8_t)code));
                for (uint8_t v : b) text += fmt(" %02X", v);
                markers_++; station_ = code; shore_ = true;
                out->row("Channel marker", fmt("0x%02X", code), text, db);
                out->good(db, lo_ + kShift / 2);
                return true;
            }
        }
        return false;
    }
    bool packet(const std::string& heard, float db) {
        for (int sense = 0; sense < 2; sense++) {
            const std::string base = sense ? inverted(heard) : heard;
            // as heard, with an extra leading bit, with a lost one
            for (const std::string& bits : {base, base.substr(1), "1" + base}) {
                if (bits.size() < 62 || bits.compare(0, 2, "10")) continue;
                const int type = field(bits, 2, 4), sub = field(bits, 7, 7);
                if (!known(type, sub)) continue;
                uint8_t d[6];
                for (int i = 0; i < 6; i++) d[i] = (uint8_t)field(bits, 14 + 8 * (size_t)i, 8);
                report(bits, type, field(bits, 6, 1), sub, d, db);
                return true;
            }
        }
        return false;
    }
    void report(const std::string& bits, int type, int count, int sub, const uint8_t* d, float db) {
        packets_++;
        std::string text = fmt("Type=%d Count=%d Subtype=%d (%s) (0x%02X,0x%02X,0x%02X,0x%02X,0x%02X,0x%02X)", type, count, sub,
                               bits.substr(0, 14).c_str(), d[0], d[1], d[2], d[3], d[4], d[5]);
        std::string position;
        if (type == 2 && sub == 106) text += " | " + textOf(d);
        else if (type == 2 && sub == 101) {
            static const uint8_t kShore[6] = {0xE2, 0x72, 0xFF, 0xFF, 0xE7, 0xE6};
            shore_ = std::equal(d, d + 6, kShore);
            const std::string n = digitsOf(d, shore_);
            if (shore_) text += " | " + n.substr(0, 9) + " | Command=" + n.substr(9);
            else text += " | MMSI : " + n.substr(0, 9);
        } else if (type == 5 && sub == 41) {
            const std::string n = digitsOf(d, shore_);
            text += std::string(" | Traffic for : ") + (shore_ ? "MMSI " : "") + n.substr(0, 9) + " | Command=" + n.substr(9);
        } else if (type == 5 && sub == 102) fragments_.clear();
        else if (type == 5 && sub == 86) {
            const std::string f = textOf(d);
            shore_ = false;
            text += " | " + f;
            if (f[0] == '$') fragments_.clear();
            if ((fragments_.empty() || fragments_.back() != f) && fragments_.size() < 64) fragments_.push_back(f);
        } else if (type == 5 && (sub == 118 || sub == 54)) {
            const std::string f = textOf(d);
            text += " | " + f;
            if (fragments_.size() < 10) position = fmt("position report incomplete: %zu fragments", fragments_.size());
            else {
                if (fragments_.back() != f) fragments_.push_back(f);
                for (const auto& part : fragments_) position += part;
            }
            fragments_.clear();
        }
        out->row("Packet", fmt("%d/%d", type, sub), text, db);
        if (!position.empty()) out->row("Position", "", position, db);
        out->good(db, lo_ + kShift / 2);
    }

    hf::Front front_;
    std::vector<cf32> buf_;
    std::vector<std::string> fragments_;
    size_t fresh_ = 0;
    bool active_ = false, shore_ = false, haveTones_ = false;
    int misses_ = 0, packets_ = 0, markers_ = 0, bursts_ = 0, unknown_ = 0, station_ = -1;
    double lo_ = 0, tracked_ = 0;
};

} // namespace

std::unique_ptr<Decoder> makeGw() { return std::make_unique<GwReceiver>(); }

} // namespace dect2::x40
