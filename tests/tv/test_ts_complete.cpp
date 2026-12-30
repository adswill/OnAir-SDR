// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// TsSnapshot::tables: complete exactly when the last missing section arrives, never before it.
#include "dect2/tv/ts.h"
#include <cstdio>
#include <vector>

using namespace dect2;
using B = std::vector<uint8_t>;

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

static B table(int tid, int ext, int version, int sec, int last, const B& body, bool current = true) {
    B s = {(uint8_t)tid, 0, 0, (uint8_t)(ext >> 8), (uint8_t)ext, (uint8_t)(0xC0 | version << 1 | (current ? 1 : 0)), (uint8_t)sec, (uint8_t)last};
    s.insert(s.end(), body.begin(), body.end());
    const int len = (int)s.size() - 3 + 4;
    s[1] = (uint8_t)(0xB0 | len >> 8); s[2] = (uint8_t)len;
    const uint32_t c = mpegCrc32(s.data(), (int)s.size());
    for (int k = 24; k >= 0; k -= 8) s.push_back((uint8_t)(c >> k));
    return s;
}
static B pat(std::vector<int> progs, int tsid = 1, int version = 0, int sec = 0, int last = 0) {
    B b;
    for (int p : progs) { const int pid = p ? 0x100 + p : 0x10; b.insert(b.end(), {(uint8_t)(p >> 8), (uint8_t)p, (uint8_t)(0xE0 | pid >> 8), (uint8_t)pid}); }
    return table(0x00, tsid, version, sec, last, b);
}
static B pmt(int prog) { return table(0x02, prog, 0, 0, 0, {0xE1, 0xFF, 0xF0, 0x00, 0x1B, 0xE1, 0xFF, 0xF0, 0x00}); }
static B sdt(std::vector<std::pair<int, std::string>> sv, int version = 0, int sec = 0, int last = 0, int tsid = 1, int tid = 0x42) {
    B b = {0x00, 0x09, 0xFF};
    for (auto& [id, name] : sv) {
        B d;
        if (!name.empty()) { d = {0x48, (uint8_t)(3 + name.size()), 1, 0, (uint8_t)name.size()}; d.insert(d.end(), name.begin(), name.end()); }
        b.insert(b.end(), {(uint8_t)(id >> 8), (uint8_t)id, 0xFC, 0x80, (uint8_t)d.size()});
        b.insert(b.end(), d.begin(), d.end());
    }
    return table(tid, tsid, version, sec, last, b);
}
static B vct(std::vector<int> progs) {
    B b = {0, (uint8_t)progs.size()};
    for (int p : progs) {
        B e(32, 0);
        e[1] = 'K'; e[14] = 0xF0; e[15] = 0x04; e[16] = 0x01; e[17] = 4; e[24] = (uint8_t)(p >> 8); e[25] = (uint8_t)p; e[27] = 2; e[29] = 1; e[30] = 0xFC;
        b.insert(b.end(), e.begin(), e.end());
    }
    b.insert(b.end(), {0xFC, 0x00});
    return table(0xC8, 1, 0, 0, 0, b);
}

struct Feed {
    TsDemux d;
    int cc[8192] = {};
    void send(int pid, const B& s) {
        for (size_t o = 0; o < s.size() || o == 0;) {
            uint8_t p[188]; std::fill(p, p + 188, 0xFF);
            const bool first = o == 0;
            p[0] = 0x47; p[1] = (uint8_t)((first ? 0x40 : 0) | pid >> 8); p[2] = (uint8_t)pid; p[3] = (uint8_t)(0x10 | (cc[pid]++ & 15));
            size_t at = 4;
            if (first) p[at++] = 0;
            while (at < 188 && o < s.size()) p[at++] = s[o++];
            d.feed(p);
        }
    }
    TsTables t() const { return d.snapshot().tables; }
};

int main() {
    {
        Feed f;
        CHECK(!f.t().complete(), "nothing received");
        f.send(0x11, sdt({{1, "One"}, {2, "Two"}}, 0, 0, 1));
        f.send(0, pat({0, 1, 2, 3}));
        f.send(0x101, pmt(1)); f.send(0x102, pmt(2));
        CHECK(f.t().pat && !f.t().pmt && !f.t().names, "a PMT and half of the SDT are missing");
        f.send(0x103, pmt(3));
        CHECK(f.t().pmt && !f.t().complete(), "the second section of the SDT is missing");
        f.send(0x11, sdt({{3, ""}}, 0, 1, 1));
        CHECK(f.t().complete(), "complete although one service has no name and no network table came");
        f.send(0x11, sdt({{9, "Other"}}, 0, 0, 0, 7, 0x46));
        CHECK(f.t().complete(), "the table of another transport stream changes nothing");
        f.send(0x11, sdt({{1, "One"}, {2, "Two"}}, 1, 0, 1));
        CHECK(!f.t().names, "a new version starts over");
        f.send(0x11, sdt({{3, ""}}, 1, 1, 1));
        CHECK(f.t().complete(), "and is complete again");
        f.send(0, pat({5}, 2));
        CHECK(!f.t().pmt && !f.t().names, "another multiplex starts over");
        f.send(0x105, pmt(5)); f.send(0x11, sdt({{5, "Five"}}, 0, 0, 0, 2));
        CHECK(f.t().complete(), "and is complete on its own tables");
    }
    {
        Feed f;
        f.send(0, pat({1}, 1, 0, 0, 1)); f.send(0x101, pmt(1)); f.send(0x11, sdt({{1, "One"}}));
        CHECK(!f.t().complete(), "half of the PAT is no list of programmes");
        f.send(0, pat({2}, 1, 0, 1, 1));
        CHECK(!f.t().complete(), "the PMT of the programme it added is missing");
        f.send(0x102, pmt(2));
        CHECK(f.t().complete(), "both halves");
    }
    {
        Feed f;   // ATSC: the channel table, with an entry that has no programme
        f.send(0, pat({3})); f.send(0x103, pmt(3));
        CHECK(!f.t().complete(), "no channel table yet");
        f.send(0x1FFB, vct({3, 0xFFFF}));
        CHECK(f.t().complete() && f.d.snapshot().services.size() == 1, "ATSC is complete without a network name");
    }
    {
        Feed f;   // ISDB-T one-seg: no PAT in the layer that is received
        f.send(0x1FC8, pmt(0x5D8));
        CHECK(f.t().pmt && !f.t().complete(), "one-seg without a PAT");
        f.send(0x11, sdt({{0x5D8, "Mobile"}}));
        CHECK(f.t().complete(), "one-seg complete");
    }
    {
        Feed f;   // every fifth section lost: never early
        B secs[4] = {pat({1, 2}), pmt(1), pmt(2), sdt({{1, "One"}, {2, "Two"}})};
        const int pids[4] = {0, 0x101, 0x102, 0x11};
        bool got[4] = {}, early = false, late = false;
        for (int i = 0; i < 40; i++) {
            const int k = (i * 7) % 4;
            f.d.advance(0.1);
            if (i % 5 == 3 || (k == 3 && i < 20)) { f.cc[pids[k]]++; continue; }
            f.send(pids[k], secs[k]);
            if (k == 0 || got[0]) got[k] = true;   // a PMT before the PAT has no known PID
            const bool all = (got[0] && got[1] && got[2]) && f.d.snapshot().services.size() == 2 && i >= 20 && got[3];
            if (f.t().complete() && !all) early = true;
            if (!f.t().complete() && all) late = true;
        }
        CHECK(!early && !late && f.t().complete(), "with lost sections: complete at the right one");
        CHECK(f.t().seconds > 3 && f.t().cleanSeconds < f.t().seconds, "the stream clock, and the time since the last loss");
    }
    printf(fails ? "ts complete: FAILED\n" : "ts complete: ok\n");
    return fails ? 1 : 0;
}
