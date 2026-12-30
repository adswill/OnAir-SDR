// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Has a multiplex sent all of its service list? A table says how many sections it has, so "complete" is counted, not guessed from names
// that are still missing: a service without a name (data, an update channel) is as finished as any other. The channel scan leaves on it.
#pragma once
#include <bitset>
#include <cstdint>
#include <set>

namespace dect2 {

struct TsTables {
    bool pat = false;        // every section of the PAT
    bool pmt = false;        // the PMT of every programme (ISDB-T one-seg without a PAT: the PMTs that came)
    bool names = false;      // every section of the SDT of this transport stream, or of the ATSC channel table
    double seconds = 0;      // stream time since the first packet
    double cleanSeconds = 0; // stream time since the last lost packet
    bool complete() const { return pmt && names; }
};

// The sections of one table: a new version (or another table id extension) starts over, a "next" table does not count
class SectionWatch {
public:
    // s: a whole long-syntax section with a good CRC. True when the table is a new one
    bool add(const uint8_t* s, int len) {
        if (len < 12 || !(s[5] & 1)) return false;
        const int64_t key = (int64_t)s[0] << 24 | s[3] << 16 | s[4] << 8 | (s[5] >> 1 & 31);
        const bool fresh = key != key_ || s[7] != last_;
        if (fresh) { got_.reset(); key_ = key; last_ = s[7]; }
        got_.set(s[6]);
        return fresh;
    }
    bool whole() const {
        if (key_ < 0) return false;
        for (int i = 0; i <= last_; i++) if (!got_[(size_t)i]) return false;
        return true;
    }
private:
    std::bitset<256> got_;
    int64_t key_ = -1;
    int last_ = 0;
};

class TableWatch {
public:
    void section(const uint8_t* s, int len) {
        if (len < 12) return;
        const int tid = s[0], ext = s[3] << 8 | s[4];
        if (tid == 0x00) {
            if (!(s[5] & 1)) return;
            if (pat_.add(s, len)) programs_.clear();
            for (int i = 8; i + 4 <= len - 4; i += 4) if (const int prog = s[i] << 8 | s[i + 1]) programs_.insert(prog);
        } else if (tid == 0x02) { if (s[5] & 1) pmts_.insert(ext); }
        else if (tid == 0x42) sdt_.add(s, len);
        else if (tid == 0xC8 || tid == 0xC9) vct_.add(s, len);
    }
    TsTables state() const {
        TsTables t;
        t.pat = pat_.whole();
        t.pmt = t.pat;
        for (int p : programs_) t.pmt = t.pmt && pmts_.count(p);
        t.names = sdt_.whole() || vct_.whole();
        return t;
    }
    bool anyPmt() const { return !pmts_.empty(); }
private:
    SectionWatch pat_, sdt_, vct_;
    std::set<int> programs_, pmts_;
};

} // namespace dect2
