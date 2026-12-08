// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FSK200/1000 (F06 figure groups and F06a files): 200 Bd synchronous, 1000 Hz shift, 288-bit blocks, as in the priyom.org protocol pages.
// The unpublished parity code is not used; the CRC repairs a single bit.
#include "x40_fsk2.h"
#include <cstdint>
#include <map>

namespace dect2::x40 {
namespace {

constexpr double kBaud = 200, kShift = 1000;
constexpr uint32_t kSync = 0x7D12B0E6u;
constexpr int kBody = 256, kBlock = 288;

uint16_t crcX25(const uint8_t* p, size_t n) {
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) c = (uint16_t)((c & 1) ? (c >> 1) ^ 0x8408 : c >> 1);
    }
    return (uint16_t)~c;
}

int ones(uint32_t v) { int n = 0; for (; v; v &= v - 1) n++; return n; }

// 144 sent bits: four words, taken four bits at a time in turn -> 18 bytes
void deinterleave(const uint8_t* bits, uint8_t* out18) {
    std::fill(out18, out18 + 18, (uint8_t)0);
    for (int i = 0; i < 144; i++) {
        const int chunk = i / 4, word = chunk % 4, at = word * 36 + (chunk / 4) * 4 + i % 4;
        if (bits[i]) out18[at / 8] |= (uint8_t)(0x80 >> (at % 8));
    }
}
bool crcHolds(const uint8_t* b) { return crcX25(b, 16) == (uint16_t)((b[16] << 8) | b[17]); }

// twelve 10-bit values and two 4-bit digits; false when a 10-bit value is no three-figure number
bool figures(const uint8_t* d, std::string& s) {
    auto take = [&](int at, int n) { int v = 0; for (int i = at; i < at + n; i++) v = (v << 1) | ((d[i / 8] >> (7 - i % 8)) & 1); return v; };
    bool ok = true;
    for (int i = 0; i < 12; i++) {
        const int v = take(10 * i, 10);
        if (v > 999) { ok = false; s += "???"; } else s += fmt("%03d", v);
    }
    for (int i = 0; i < 2; i++) { const int v = take(120 + 4 * i, 4); if (v <= 9) s += (char)('0' + v); }
    return ok;
}

std::string fileText(const uint8_t* d, int n, bool checked) {
    std::string s;
    int odd = 0;
    bool hex = false;
    for (int i = 0; i < n; i++) {
        const uint8_t c = d[i];
        if (hex) { s += fmt("%02X ", c); continue; }
        if (c == 0) { s += "<EOF>"; break; }
        if (c == '\r') s += "<CR>";
        else if (c == '\n') s += "<LF>";
        else if (c >= 32 && c < 127) s += (char)c;
        else { s += fmt("[0x%02x]", c); if (++odd > 10 && checked) hex = true; }
    }
    return s;
}

enum Traffic { Figures, Ascii, File };

class F06Receiver : public Decoder {
public:
    bool configure(double fs) override {
        if (!front_.configure(fs)) return false;
        reset();
        return true;
    }
    void reset() override {
        front_.dec.reset(); buf_.clear(); fresh_ = 0; locked_ = false;
        good_ = errors_ = corrected_ = 0; traffic_ = Figures; shown_.clear(); starts_ = {1}; snr_ = hf::SnrMeter();
    }
    void feed(const cf32* x, size_t n) override {
        front_.dec.process(x, n, [&](cf32 a) {
            if (locked_) { step(demod_.push(a)); return; }
            buf_.push_back(a);
            if (++fresh_ >= (size_t)(front_.rate / 2)) { fresh_ = 0; search(); }
        });
    }
    void fill(X40Telemetry& t) const override {
        const char* kind = traffic_ == Ascii ? "ASCII" : traffic_ == File ? "F06a file" : "F06 figure groups";
        const int total = good_ + errors_;
        if (total && locked_) t.headline = fmt("FSK200/1000 %s: %d blocks, %d with a CRC error", kind, total, errors_);
        else if (total) t.headline = fmt("FSK200/1000: %d blocks so far, searching", total);
        else if (locked_) t.headline = fmt("FSK200/1000 tones found (offset %+.0f Hz), waiting for a block", lo_ + kShift / 2);
        else t.headline = "searching for FSK200/1000 tones";
        if (!locked_ && !total) return;
        t.facts.emplace_back("traffic", kind);
        t.facts.emplace_back("tones", fmt("%.0f / %.0f Hz from the dial%s", lo_, lo_ + kShift, reversed_ ? " (reversed)" : ""));
        t.facts.emplace_back("signal to noise (3 kHz)", fmt("%.0f dB", snr_.db(kBaud)));
        t.facts.emplace_back("blocks", fmt("%d good (%d corrected), %d CRC errors", good_, corrected_, errors_));
    }
private:
    void search() {
        const size_t keep = (size_t)(6 * front_.rate);
        if (buf_.size() > keep) buf_.erase(buf_.begin(), buf_.end() - (long)keep);
        if (buf_.size() < (size_t)(1.5 * front_.rate)) return;
        const size_t look = std::min(buf_.size(), (size_t)(3 * front_.rate));
        const hf::Pair p = hf::findPair(buf_.data() + buf_.size() - look, look, front_.rate, kShift);
        if (!p.ok) return;
        lo_ = p.lo; locked_ = true;
        demod_.configure(front_.rate, kBaud, lo_, lo_ + kShift);
        phase_ = 0; prev_ = 0; level_ = 0; reg_ = 0; need_ = 0; count_ = 0; lastSync_ = 0; lastAt_ = -1; lastIdx_ = -1;
        std::vector<cf32> old; old.swap(buf_);
        for (const cf32& a : old) { if (!locked_) break; step(demod_.push(a)); }
    }
    // bit clock: a tone change crosses zero half a symbol before the filters hold one whole symbol
    void step(const hf::Soft& s) {
        const double inc = 1.0 / demod_.symbolSamples();
        level_ += 0.002f * (s.amp() - level_);
        if ((s.d > 0) != (prev_ > 0)) phase_ -= 0.15 * std::min(1.0, (double)(s.amp() / (level_ + 1e-12f))) * (phase_ - 0.5);
        prev_ = s.d;
        phase_ += inc;
        if (phase_ < 1) return;
        phase_ -= 1;
        snr_.add(s);
        bit(s.d < 0);          // the upper tone is 1
    }
    void bit(bool b) {
        count_++;
        if (need_ > 0) {
            body_.push_back((uint8_t)(b ^ reversed_));
            if (--need_ == 0) block();
        }
        reg_ = (reg_ << 1) | (b ? 1u : 0u);
        if (need_ == 0 && count_ >= 32) {
            const int e = ones(reg_ ^ kSync);
            if (e <= 3 || e >= 29) {
                reversed_ = e >= 29; syncErrors_ = std::min(e, 32 - e); need_ = kBody; body_.clear();
                at_ = count_;
            }
        }
        if (count_ - lastSync_ > 5 * (long)kBlock / 2 + 200) { locked_ = false; buf_.clear(); fresh_ = 0; }
    }
    void block() {
        const uint8_t* bits = body_.data();
        int set = 0;
        for (int i = 0; i < kBody; i++) set += bits[i];
        int index = 0;
        for (int i = 0; i < 11; i++) index = (index << 1) | bits[i];
        if (set <= 8) {
            if (syncErrors_ > 1) return;
            lastSync_ = count_; lastAt_ = at_; lastIdx_ = -1;
            out->energy();
            out->row("Divider", "", "divider block", snr_.db(kBaud));
            return;
        }
        uint8_t data[18];
        uint8_t payload[144];
        std::copy(bits + 16, bits + 160, payload);
        deinterleave(payload, data);
        bool ok = crcHolds(data), fixed = false;
        for (int i = 0; i < 144 && !ok; i++) {
            payload[i] ^= 1; deinterleave(payload, data);
            ok = fixed = crcHolds(data);
            payload[i] ^= 1;
        }
        if (!ok) { deinterleave(payload, data); if (syncErrors_ > 1) return; }
        // the block number carries no CRC: directly after another block it must be one more
        bool borrowed = false;
        if (lastAt_ >= 0 && std::labs(at_ - lastAt_ - kBlock) <= 2) {
            const int want = lastIdx_ + 1, diff = ones((uint32_t)(index ^ want));
            if (index != want && diff <= 2) { index = want; borrowed = true; }
        }
        lastSync_ = count_; lastAt_ = at_; lastIdx_ = index;
        out->energy();
        const float db = snr_.db(kBaud);
        if (ok) { good_++; if (fixed) corrected_++; out->good(db, lo_ + kShift / 2); }
        else { errors_++; out->bad(); }
        if (ok) {
            const std::string key((const char*)data, 16);
            const auto it = shown_.find(index);
            if (it != shown_.end() && it->second == key) return;
            shown_[index] = key;
        }
        const std::string status = !ok ? "CRC error" : borrowed ? "CRC OK (block number from the one before)" : fixed ? "CRC OK (one bit corrected)" : "CRC OK";
        report(index, data, ok, status, db);
    }
    void report(int index, const uint8_t* d, bool ok, const std::string& status, float db) {
        const std::string id = fmt("#%d", index);
        auto emit = [&](const char* kind, const std::string& text) { out->row(kind, id, text + " | " + status, db); };
        if (index % 16 == 0) {
            const int w0 = (d[0] << 8) | d[1], blocks = w0 >> 5, messages = w0 & 31;
            std::string text = fmt("%d blocks, %d message(s) | ", blocks, messages) + status;
            if (ok && messages <= 7) {
                starts_.clear();
                for (int m = 1; m <= messages; m++) {
                    const int start = ((d[2 * m] << 8) | d[2 * m + 1]) >> 5;
                    starts_.push_back(start);
                    text += fmt("%sMessage %d at block #%d", m == 1 ? " | " : ", ", m, start);
                }
            }
            out->row("Header", id, text, db);
            return;
        }
        const bool start = std::find(starts_.begin(), starts_.end(), index) != starts_.end();
        const bool second = std::find(starts_.begin(), starts_.end(), index - 1) != starts_.end();
        std::string digits;
        const bool numeric = figures(d, digits);
        if (ok && start) {
            if (d[0] == 0x34 && d[1] == 0x36) traffic_ = Ascii;
            else if (d[0] == 0 && d[1] == 0) traffic_ = File;
            else traffic_ = Figures;
        } else if (ok && !numeric && traffic_ == Figures) traffic_ = File;

        if (traffic_ == File && start) {
            const uint32_t size = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
            std::string name;
            for (int i = 4; i < 16; i++) if (d[i] >= 32 && d[i] < 127) name += (char)d[i];
            emit("File", fmt("file named %s, size %u bytes", name.c_str(), size));
        } else if (traffic_ == File && second) {
            emit("File", fmt("CRC of the file contents 0x%02x%02x%02x%02x", d[0], d[1], d[2], d[3]));
            emit("Block", fileText(d + 4, 12, ok));
        } else if (traffic_ == File) emit("Block", fileText(d, 16, ok));
        else if (traffic_ == Ascii) {
            std::string s;
            for (int i = 0; i < 16; i++) s += d[i] >= 32 && d[i] < 127 ? (char)d[i] : '.';
            emit("Block", s);
        } else emit("Block", digits);
    }

    hf::Front front_;
    hf::Demod demod_;
    hf::SnrMeter snr_;
    std::vector<cf32> buf_;
    std::vector<uint8_t> body_;
    std::vector<int> starts_{1};
    std::map<int, std::string> shown_;
    size_t fresh_ = 0;
    bool locked_ = false, reversed_ = false;
    double lo_ = 0, phase_ = 0;
    float prev_ = 0, level_ = 0;
    uint32_t reg_ = 0;
    long count_ = 0, lastSync_ = 0, lastAt_ = -1, at_ = 0;
    int need_ = 0, syncErrors_ = 0, lastIdx_ = -1, good_ = 0, errors_ = 0, corrected_ = 0;
    Traffic traffic_ = Figures;
};

} // namespace

std::unique_ptr<Decoder> makeF06() { return std::make_unique<F06Receiver>(); }

} // namespace dect2::x40
