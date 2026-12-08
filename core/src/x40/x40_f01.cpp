// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FSK200/500 (F01): 200 Bd, 500 Hz shift, ITA2 figure case with start and stop bits (priyom.org protocol description, ITU-T S.1).
// Text is shown as sent; the lower tone is mark, and the opposite sense is recognised by which one frames properly.
#include "x40_fsk2.h"

namespace dect2::x40 {
namespace {

constexpr double kBaud = 200, kShift = 500;

// ITA2 figure case by code value, first bit sent = lowest; "" prints nothing
const char* const kFigs[32] = {"", "3", "\n", "-", " ", "'", "8", "7", "\n", "", "4", "", ",", "!", ":", "(",
                               "5", "+", ")", "2", "#", "6", "0", "1", "9", "?", "&", "", ".", "/", "=", ""};
bool usual(int code) { const char c = kFigs[code][0]; return c && ((c >= '0' && c <= '9') || c == '=' || c == '(' || c == ')' || c == '+' || c == ' ' || c == '\n'); }

struct Char { int code; bool stopOk; float q, amp; hf::Soft last; };

// Start-stop framing on the soft stream. mark = d * sign > 0.
struct Uart {
    double len = 40, t = 0;
    int bit = -1, code = 0;
    float sign = 1, prev = 0, q = 0, amp = 0;
    bool push(const hf::Soft& s, Char& c) {
        const float v = s.d * sign;
        bool done = false;
        if (bit < 0) {
            if (prev > 0 && v <= 0) { bit = 0; t = 0.5 * len; code = 0; q = 0; amp = 0; }
        } else if ((t -= 1) <= 0) {
            q += std::abs(v); amp += s.amp();
            if (bit == 0 && v > 0) bit = -1;                       // not a start bit
            else if (bit < 6) { if (bit >= 1 && v > 0) code |= 1 << (bit - 1); bit++; t += len; }
            else { c = {code, v > 0, q / 7, amp / 7, s}; bit = -1; done = true; }
        }
        prev = v;
        return done;
    }
};

class F01Receiver : public Decoder {
public:
    bool configure(double fs) override {
        if (!front_.configure(fs)) return false;
        reset();
        return true;
    }
    void reset() override { front_.dec.reset(); buf_.clear(); fresh_ = 0; locked_ = false; line_.clear(); chars_ = errors_ = 0; snr_ = hf::SnrMeter(); }
    void feed(const cf32* x, size_t n) override {
        front_.dec.process(x, n, [&](cf32 a) {
            if (locked_) { step(demod_.push(a)); return; }
            buf_.push_back(a);
            if (++fresh_ >= (size_t)(front_.rate / 2)) { fresh_ = 0; search(); }
        });
    }
    void fill(X40Telemetry& t) const override {
        if (locked_ && chars_) t.headline = fmt("FSK200/500: %d characters", chars_);
        else if (locked_) t.headline = fmt("FSK200/500 tones found (offset %+.0f Hz), reading", lo_ + kShift / 2);
        else if (chars_) t.headline = fmt("FSK200/500: %d characters so far, searching", chars_);
        else t.headline = "searching for FSK200/500 tones";
        if (!locked_ && !chars_) return;
        t.facts.emplace_back("tones", fmt("%.0f / %.0f Hz from the dial (%s)", lo_, lo_ + kShift, reversed_ ? "high tone is mark: reversed" : "low tone is mark"));
        t.facts.emplace_back("signal to noise (3 kHz)", fmt("%.0f dB", snr_.db(kBaud)));
        t.facts.emplace_back("characters", fmt("%d (%d framing errors)", chars_, errors_));
    }
private:
    // try both senses on what is buffered; take the one that clearly frames as figure traffic
    void search() {
        const size_t keep = (size_t)(12 * front_.rate);
        if (buf_.size() > keep) buf_.erase(buf_.begin(), buf_.end() - (long)keep);
        if (buf_.size() < (size_t)front_.rate) return;
        const size_t look = std::min(buf_.size(), (size_t)(3 * front_.rate));
        const hf::Pair p = hf::findPair(buf_.data() + buf_.size() - look, look, front_.rate, kShift);
        if (!p.ok) return;
        hf::Demod d; d.configure(front_.rate, kBaud, p.lo, p.lo + kShift);
        Uart u[2]; u[0].len = u[1].len = d.symbolSamples(); u[1].sign = -1;
        int good[2] = {0, 0};
        std::vector<float> amps[2];
        for (const cf32& a : buf_) {
            const hf::Soft s = d.push(a);
            Char c;
            for (int i = 0; i < 2; i++)
                if (u[i].push(s, c) && c.stopOk && c.q > 0.7f && usual(c.code)) { good[i]++; amps[i].push_back(c.amp); }
        }
        const int w = good[1] > good[0] ? 1 : 0;
        if (good[w] < 8 || 2 * good[w] < 3 * good[1 - w]) return;
        std::nth_element(amps[w].begin(), amps[w].begin() + (long)(amps[w].size() / 2), amps[w].end());
        level_ = amps[w][amps[w].size() / 2];
        lo_ = p.lo; reversed_ = w == 1; locked_ = true;
        uart_ = Uart(); uart_.len = d.symbolSamples(); uart_.sign = reversed_ ? -1.f : 1.f;
        demod_.configure(front_.rate, kBaud, lo_, lo_ + kShift);
        line_.clear(); started_ = false; bad_ = 0;
        out->energy();
        std::vector<cf32> old; old.swap(buf_);
        for (const cf32& a : old) { if (!locked_) break; step(demod_.push(a)); }
    }
    void step(const hf::Soft& s) {
        Char c;
        if (!uart_.push(s, c)) return;
        const bool present = c.amp > 0.4f * level_ && c.q > 0.55f;
        if (!present) {
            if (!started_) return;                          // the noise before the signal in the replayed buffer
            if (++bad_ >= 3) { flush(); locked_ = false; buf_.clear(); fresh_ = 0; }
            return;
        }
        started_ = true; bad_ = 0;
        level_ += 0.05f * (c.amp - level_);
        snr_.add(c.last);
        out->energy();
        if (!c.stopOk) {
            errors_++;
            if (line_.size() < 3) line_.clear(); else line_ += '?';
            return;
        }
        chars_++;
        const char* g = kFigs[c.code];
        if (g[0] == '\n') flush();
        else { line_ += g; if (line_.size() >= 80) flush(); }
    }
    void flush() {
        size_t a = line_.find_first_not_of(' '), b = line_.find_last_not_of(' ');
        if (a != std::string::npos && b - a + 1 >= 4) {
            out->row("Text", "FSK200/500", line_.substr(a, b - a + 1), snr_.db(kBaud));
            out->good(snr_.db(kBaud), lo_ + kShift / 2);
        }
        line_.clear();
    }

    hf::Front front_;
    hf::Demod demod_;
    Uart uart_;
    hf::SnrMeter snr_;
    std::vector<cf32> buf_;
    std::string line_;
    size_t fresh_ = 0;
    bool locked_ = false, reversed_ = false, started_ = false;
    double lo_ = 0;
    float level_ = 0;
    int chars_ = 0, errors_ = 0, bad_ = 0;
};

} // namespace

std::unique_ptr<Decoder> makeF01() { return std::make_unique<F01Receiver>(); }

} // namespace dect2::x40
