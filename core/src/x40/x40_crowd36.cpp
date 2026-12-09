// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CROWD36: 40 Bd MFSK, tones 40 Hz apart (hoka.it system description). An alternating pair of tones synchronises; its higher tone is tone 24,
// which fixes the numbering. Characters are shown as sent; nothing is deciphered.
#include "x40_hf.h"

namespace dect2::x40 {
namespace {

constexpr double kSpacing = 40, kLowest = -3400, kToneZeroHz = 1410;
constexpr int kComb = 171, kSyncRun = 6;
constexpr float kGate = 14.f;
constexpr int kFigs = 14, kLineEnd = 18, kLtrs = 26;

// tone 0 - 33, letters and figures; nullptr marks an unassigned position
const char* const kLetters[34] = {"Q", "X", "W", "V", "E", "K", " ", "B", "R", "J", nullptr, "G", "T", "F", "", "M", "Y", "C", "", "Z", "U", "L",
                                  nullptr, "D", "I", "H", "", "S", "O", "N", nullptr, "A", "P", nullptr};
const char* const kFigures[34] = {"1", "Щ", "2", "=", "3", "(", " ", "?", "4", "Ю", nullptr, "8", "5", "Э", "", ".", "6", ":", "", "+", "7", ")",
                                  nullptr, " ", "8", "щ", "", "", "9", ",", nullptr, "-", "0", nullptr};

// two tones alternating, at least three apart, over the last kSyncRun symbols
bool alternating(const int* m) {
    if (std::abs(m[0] - m[1]) < 3) return false;
    for (int i = 2; i < kSyncRun; i++) if (m[i] != m[i - 2]) return false;
    return true;
}

class CrowdReceiver : public Decoder {
public:
    bool configure(double fs) override {
        if (!front_.configure(fs)) return false;
        rx_.configure(front_.rate, 40.0, kSpacing, kLowest, kLowest + kSpacing, kComb, 5.0, 4);
        reset();
        return true;
    }
    void reset() override {
        front_.dec.reset(); rx_.reset();
        locked_ = false; synced_ = false; pend_.clear(); line_.clear(); chars_ = 0; lineChars_ = 0; quiet_ = 0; snr_ = 0; pairA_ = pairB_ = -1;
    }
    void feed(const cf32* x, size_t n) override {
        front_.dec.process(x, n, [&](cf32 a) {
            rx_.push(a);
            if (!locked_) { if (rx_.due()) search(); return; }
            hf::Sym s;
            while (locked_ && rx_.next(s, true)) take(s, true);
        });
    }
    void fill(X40Telemetry& t) const override {
        if (!locked_ && chars_) t.headline = fmt("CROWD36: %d characters so far, searching", chars_);
        else if (!locked_) t.headline = "searching for CROWD36 tones";
        else if (!chars_) t.headline = synced_ ? "CROWD36: 0 characters" : "CROWD36 tones found, waiting for sync";
        else t.headline = fmt("CROWD36: %d characters", chars_);
        if (!synced_ && !chars_) return;
        t.facts.emplace_back("tone offset", fmt("%+.0f Hz", offset_));
        t.facts.emplace_back("sync tones", fmt("24 and %d (high tone taken as tone 24)", syncLow_));
        t.facts.emplace_back("signal to noise (3 kHz)", fmt("%.0f dB", hf::snrDbOf(snr_)));
        t.facts.emplace_back("characters", fmt("%d", chars_));
    }
private:
    void search() {
        const std::vector<hf::Sym> syms = rx_.acquire();
        // lock only on a sync pair: nothing else may print
        bool found = false;
        int m[kSyncRun];
        for (size_t i = 0; i + kSyncRun <= syms.size() && !found; i++) {
            bool strong = true;
            for (int j = 0; j < kSyncRun; j++) { m[j] = syms[i + j].tone; strong = strong && syms[i + j].q >= kGate; }
            found = strong && alternating(m);
        }
        if (!found) return;
        locked_ = true; synced_ = false; quiet_ = 0; pend_.clear(); pairA_ = pairB_ = -1;
        for (const auto& s : syms) take(s, false);
        if (quiet_ >= 12) unlock();
    }
    void take(const hf::Sym& s, bool live) {
        if (s.q < kGate) {
            if (++quiet_ != 12) return;
            while (!pend_.empty()) pop();
            endLine();
            synced_ = false; pairA_ = pairB_ = -1;
            if (live) unlock();
            return;
        }
        quiet_ = 0;
        snr_ = snr_ > 0 ? snr_ + 0.05 * (s.snr - snr_) : s.snr;
        out->energy();
        // the sync goes on: swallow it
        if (pairA_ >= 0) {
            if (s.tone == pairA_) { std::swap(pairA_, pairB_); return; }
            pairA_ = pairB_ = -1;
        }
        pend_.push_back(s.tone);
        if ((int)pend_.size() < kSyncRun) return;
        if (alternating(pend_.data() + pend_.size() - kSyncRun)) {
            const int otherTone = pend_[pend_.size() - 2];
            pend_.resize(pend_.size() - kSyncRun);
            while (!pend_.empty()) pop();
            endLine();
            const int last = s.tone, other = otherTone;
            base_ = std::max(last, other) - 24;
            pairA_ = other; pairB_ = last;
            syncLow_ = std::min(last, other) - base_;
            offset_ = rx_.f0() + base_ * kSpacing - kToneZeroHz;
            if (!synced_) out->row("Sync", "CROWD36", fmt("sync tones 24 / %d, offset %+.0f Hz", syncLow_, offset_), hf::snrDbOf(snr_));
            synced_ = true; figures_ = false;
            return;
        }
        if ((int)pend_.size() > kSyncRun - 1) pop();
    }
    void pop() {
        const int m = pend_.front();
        pend_.erase(pend_.begin());
        if (!synced_) return;
        const int k = m - base_;
        if (k == kFigs) { figures_ = true; return; }
        if (k == kLtrs) { figures_ = false; return; }
        if (k == kLineEnd) { endLine(); figures_ = false; return; }
        if (k < 0 || k >= 34) line_ += "?";
        else {
            const char* c = (figures_ ? kFigures : kLetters)[k];
            line_ += c ? std::string(c) : fmt("<*%d>", k);
        }
        chars_++;
        if (++lineChars_ >= 80) endLine();
    }
    void endLine() {
        const size_t a = line_.find_first_not_of(' '), b = line_.find_last_not_of(' ');
        if (a != std::string::npos && b - a + 1 >= 3) {
            out->row("Text", "CROWD36", line_.substr(a, b - a + 1), hf::snrDbOf(snr_));
            out->good(hf::snrDbOf(snr_), offset_);
        }
        line_.clear(); lineChars_ = 0;
    }
    void unlock() { locked_ = false; rx_.drop(); }

    hf::Front front_;
    hf::Tones rx_;
    std::vector<int> pend_;     // symbols held back so that sync tones never reach the text
    std::string line_;
    bool locked_ = false, synced_ = false, figures_ = false;
    int base_ = 0, chars_ = 0, lineChars_ = 0, quiet_ = 0, pairA_ = -1, pairB_ = -1, syncLow_ = 0;
    double snr_ = 0, offset_ = 0;
};

} // namespace

std::unique_ptr<Decoder> makeCrowd36() { return std::make_unique<CrowdReceiver>(); }

} // namespace dect2::x40
