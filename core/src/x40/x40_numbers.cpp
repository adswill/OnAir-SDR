// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// XPA and XPA2: MFSK five-figure group senders. Tone meanings and framing from the public descriptions (numbers-stations.com, priyom.org,
// sigidwiki.com). Speed, sideband and tone numbering are settled by which reading gives well-formed groups.
#include "x40_hf.h"

namespace dect2::x40 {
namespace {

enum Mean : int { StartLo = 10, StartHi, SyncLo, SyncHi, Space, End, MsgStart, Repeat, Unknown };   // 0 - 9 are the digits

// Turns tone meanings into rows. The same code scores the candidate readings and prints the chosen one.
struct Reader {
    bool xpa2 = false;
    std::vector<std::pair<const char*, std::string>> rows;
    std::string line;
    int groups = 0, wrong = 0;
    int prev = -1;
    char lastChar = 0;
    bool started = false, msgStarted = false;
    int hist[4] = {-1, -1, -1, -1};
    std::string digits;      // the latest digits, for the marker strings

    // tone number -> meaning; tone 15 of XPA and tones 4 / 5 of XPA2 depend on the tone before
    int meaning(int k) const {
        const bool afterSync = prev == SyncLo;
        if (xpa2) {
            if (k == 0) return Space;
            if (k == 2) return SyncLo;
            if (k == 3) return End;
            if (k == 4 || k == 5) return afterSync ? SyncHi : Repeat;
            return k >= 6 && k <= 15 ? k - 6 : Unknown;
        }
        if (k == 15 && afterSync) return SyncHi;
        if (k >= 6 && k <= 15) return k - 6;
        switch (k) {
        case 0: return StartLo;
        case 2: return SyncLo;
        case 4: return Space;
        case 5: return End;
        case 16: return MsgStart;
        case 17: return Repeat;
        case 19: return StartHi;
        default: return Unknown;
        }
    }
    void closeToken() {
        if (line.empty() || line.back() == ' ') return;
        const size_t sp = line.rfind(' ');
        const std::string tok = line.substr(sp == std::string::npos ? 0 : sp + 1);
        if (tok.size() == 5 && tok.find('?') == std::string::npos) groups++; else wrong++;
        line += ' ';
        if (std::count(line.begin(), line.end(), ' ') >= 10) flush();
    }
    void flush() {
        while (!line.empty() && line.back() == ' ') line.pop_back();
        // a line is traffic when it holds at least one five-figure group
        for (size_t a = 0; a < line.size();) {
            size_t b = line.find(' ', a); if (b == std::string::npos) b = line.size();
            if (b - a == 5) { rows.emplace_back("Groups", line); break; }
            a = b + 1;
        }
        line.clear();
    }
    void finish() { closeToken(); flush(); }
    void marker(const char* mark, const char* kind) {
        const size_t n = std::string(mark).size();
        if (digits.size() < n || digits.compare(digits.size() - n, n, mark)) return;
        for (size_t left = n; left && !line.empty(); line.pop_back()) if (line.back() != ' ') left--;
        while (!line.empty() && line.back() == ' ') line.pop_back();
        if (!line.empty()) line += ' ';
        rows.emplace_back(kind, mark);
        digits.clear();
    }
    void add(char c) {
        line += c; lastChar = c;
        if (c != '?') { digits += c; if (digits.size() > 16) digits.erase(0, 1); marker("6666622662626", "Block sync"); marker("4444444444", "Break"); }
        if (line.size() > 160) line.clear();
    }
    void tone(int k) {
        const int m = meaning(k);
        for (int i = 0; i < 3; i++) hist[i] = hist[i + 1];
        hist[3] = m;
        const bool pattern = xpa2 ? hist[0] == Space && hist[1] == Space && hist[2] == 9 && hist[3] == 9
                                  : hist[0] == StartLo && hist[1] == StartLo && hist[2] == StartHi && hist[3] == StartHi;
        if (pattern && !started) { rows.emplace_back("Start", "start tones"); started = true; }
        if (m < 10) add((char)('0' + m));
        else if (m == Space) closeToken();
        else if (m == SyncHi) { line.clear(); digits.clear(); lastChar = 0; msgStarted = false; }
        else if (m == Repeat) {
            if (prev == End) { rows.emplace_back("End", "message complete"); started = msgStarted = false; }
            else if (lastChar && !line.empty() && line.back() != ' ') add(lastChar);
        } else if (m == End) finish();
        else if (m == MsgStart) { if (!msgStarted) { finish(); rows.emplace_back("Message start", "message start"); msgStarted = true; } }
        else if (m == Unknown) add('?');
        prev = m;
    }
};

constexpr int kMargin = 6;      // tones searched beyond each end of the set, so a wrongly placed set can be renumbered

class Numbers : public Decoder {
public:
    explicit Numbers(bool xpa2) : xpa2_(xpa2), nTones_(xpa2 ? 16 : 20) {}
    bool configure(double fs) override {
        if (!front_.configure(fs)) return false;
        const double spacing = xpa2_ ? 15.625 : 40.0;
        const int k = nTones_ + 2 * kMargin;
        ways_.clear();
        if (xpa2_) ways_.push_back({7.8125, {}});
        else ways_ = {{10.0, {}}, {20.0, {}}};
        for (auto& w : ways_) w.rx.configure(front_.rate, w.baud, spacing, -3450 - kMargin * spacing, 3450 - (nTones_ - 1 + kMargin) * spacing, k, 18.0, 8);
        reset();
        return true;
    }
    void reset() override {
        front_.dec.reset();
        for (auto& w : ways_) w.rx.reset();
        lock_ = -1; reader_ = Reader(); reader_.xpa2 = xpa2_; total_ = 0; quiet_ = 0; snr_ = 0;
    }
    void feed(const cf32* x, size_t n) override {
        front_.dec.process(x, n, [&](cf32 a) {
            if (lock_ >= 0) {
                Way& w = ways_[(size_t)lock_];
                w.rx.push(a);
                hf::Sym s;
                while (lock_ >= 0 && w.rx.next(s, true)) take(w, s, true);
            } else {
                for (size_t i = 0; i < ways_.size() && lock_ < 0; i++) {
                    ways_[i].rx.push(a);
                    if (ways_[i].rx.due()) search((int)i);
                }
            }
        });
    }
    void fill(X40Telemetry& t) const override {
        const char* name = xpa2_ ? "XPA2" : "XPA";
        const std::string speed = lock_ < 0 ? lastSpeed_ : fmt("%g Bd", ways_[(size_t)lock_].baud);
        if (total_ > 0 && lock_ < 0) t.headline = fmt("%s: %d groups so far, searching", name, total_);
        else if (lock_ < 0) t.headline = fmt("searching for %s tones", name);
        else if (total_ == 0) t.headline = fmt("%s tones found (offset %+.0f Hz), reading", name, offset_);
        else t.headline = fmt("%s %s: %d groups", name, speed.c_str(), total_);
        if (lock_ < 0 && !total_) return;
        t.facts.emplace_back("speed", speed);
        t.facts.emplace_back("sideband", lsb_ ? "lower (tones reversed)" : "upper");
        t.facts.emplace_back("tone numbering", moved_ ? fmt("moved by %+d tones", moved_) : std::string("as found"));
        t.facts.emplace_back("tone offset", fmt("%+.0f Hz", offset_));
        t.facts.emplace_back("signal to noise (3 kHz)", fmt("%.0f dB", hf::snrDbOf(snr_)));
        t.facts.emplace_back("groups", fmt("%d", total_));
    }
private:
    struct Way { double baud; hf::Tones rx; };
    static constexpr float kGate = 9.f;

    int toneNumber(const Way& w, int idx) const { return (lsb_ ? w.rx.tones() - 1 - idx : idx) - base_; }

    void search(int which) {
        Way& w = ways_[(size_t)which];
        const std::vector<hf::Sym> syms = w.rx.acquire();
        int strong = 0;
        for (const auto& s : syms) strong += s.q >= kGate;
        if (strong < 16) return;
        // every sideband and numbering: the one with clearly the most well-formed groups
        double best = 0, second = 0; int bestBase = 0; bool bestLsb = false;
        for (int lsb = 0; lsb < 2; lsb++)
            for (int base = -2; base <= w.rx.tones() - nTones_ + 2; base++) {
                Reader r; r.xpa2 = xpa2_;
                for (const auto& s : syms) if (s.q >= kGate) r.tone((lsb ? w.rx.tones() - 1 - s.tone : s.tone) - base);
                const double score = r.groups - 0.5 * r.wrong;
                if (r.groups >= 3 && score > best) { second = best; best = score; bestBase = base; bestLsb = lsb != 0; }
                else second = std::max(second, score);
            }
        if (best < 2.5 || best < second + 2) return;
        out->energy();
        lock_ = which; base_ = bestBase; lsb_ = bestLsb; quiet_ = 0;
        lastSpeed_ = fmt("%g Bd", w.baud);
        // tone offset: where tone 0 was heard against where it is sent
        const double spacing = xpa2_ ? 15.625 : 40.0, nominal = xpa2_ ? 978.0 : 520.0;
        const int idx0 = lsb_ ? w.rx.tones() - 1 - base_ : base_;
        offset_ = lsb_ ? w.rx.f0() + idx0 * spacing + nominal : w.rx.f0() + idx0 * spacing - nominal;
        moved_ = base_ - kMargin;
        reader_ = Reader(); reader_.xpa2 = xpa2_; counted_ = 0;
        for (const auto& s : syms) take(w, s, false);
        if (quiet_ >= 12) unlock(w);
    }
    // live: a long silence ends the lock; in the replay of the buffer it only ends the line
    void take(Way& w, const hf::Sym& s, bool live) {
        if (s.q >= kGate) {
            quiet_ = 0;
            snr_ = snr_ > 0 ? snr_ + 0.05 * (s.snr - snr_) : s.snr;
            out->energy();
            reader_.tone(toneNumber(w, s.tone));
        } else if (++quiet_ == 12) {
            reader_.finish();
            drain();
            if (live) unlock(w);
            return;
        } else if (quiet_ <= 2) {
            // a fade inside a message: the strongest tone is usually right, while a dropped symbol always shortens its group
            reader_.tone(toneNumber(w, s.tone));
        }
        drain();
    }
    void unlock(Way& w) {
        lock_ = -1;
        w.rx.drop();
        for (auto& other : ways_) if (&other != &w) other.rx.reset();
    }
    void drain() {
        const std::string id = fmt("%s %s", xpa2_ ? "XPA2" : "XPA", lastSpeed_.c_str());
        const int fresh = reader_.groups - counted_;
        total_ += fresh; counted_ = reader_.groups;
        for (const auto& r : reader_.rows) {
            out->row(r.first, id, r.second, hf::snrDbOf(snr_));
            if (std::string(r.first) == "Groups") out->good(hf::snrDbOf(snr_), offset_);
        }
        reader_.rows.clear();
    }

    bool xpa2_;
    int nTones_;
    hf::Front front_;
    std::vector<Way> ways_;
    Reader reader_;
    std::string lastSpeed_;
    int lock_ = -1, base_ = kMargin, moved_ = 0, total_ = 0, counted_ = 0, quiet_ = 0;
    bool lsb_ = false;
    double offset_ = 0, snr_ = 0;
};

} // namespace

std::unique_ptr<Decoder> makeXpa() { return std::make_unique<Numbers>(false); }
std::unique_ptr<Decoder> makeXpa2() { return std::make_unique<Numbers>(true); }

} // namespace dect2::x40
