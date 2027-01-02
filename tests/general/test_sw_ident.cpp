// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shortwave station identification: schedule parser, language scoring, the interval signal detector (a repeating melody yes, noise and speech-like audio no), and matching a taught melody.
#include "dect2/general/sw_ident.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "dect2/channels/sw_schedules.h"
#include <cstdlib>
#include <cstring>

using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static std::vector<float> melody(const std::vector<double>& notes, double noteSec, double totalSec, int rate, double noiseAmp, unsigned seed) {
    std::mt19937 r(seed); std::normal_distribution<float> g(0, 1);
    const size_t n = (size_t)(totalSec * rate);
    std::vector<float> x(n);
    const size_t noteLen = (size_t)(noteSec * rate);
    double ph = 0;
    for (size_t i = 0; i < n; i++) {
        const size_t idx = (i / noteLen) % notes.size();
        ph += 2 * M_PI * notes[idx] / rate;
        const double e = std::min(1.0, 8.0 * (double)(i % noteLen) / (double)noteLen);
        x[i] = (float)(0.4 * e * std::sin(ph) + 0.15 * e * std::sin(2 * ph)) + (float)noiseAmp * g(r);
    }
    return x;
}

static IntervalDetector run(const std::vector<float>& x, int rate) { IntervalDetector d; d.configure(rate); for (size_t i = 0; i < x.size(); i += 4800) d.push(x.data() + i, std::min<size_t>(4800, x.size() - i)); return d; }

int main() {
    const int rate = 48000;
    const std::vector<double> m1 = {523, 659, 784, 1047, 784, 659, 587, 523}, m2 = {440, 349, 262, 330, 415, 494, 392, 294};
    // detection over noise levels and tempos
    for (double noise : {0.0, 0.05, 0.15}) for (double noteSec : {0.35, 0.5}) {
        auto x = melody(m1, noteSec, 40, rate, noise, 11);
        IntervalDetector d = run(x, rate);
        printf("melody noise %.2f note %.2f s: repeating %d strength %.2f period %.2f s (true %.2f)\n", noise, noteSec, d.repeating(), d.strength(), d.periodSec(), noteSec * 8);
        CHECK(d.repeating(), "melody not found at noise %.2f", noise);
        CHECK(std::fabs(d.periodSec() - noteSec * 8) < 0.5, "period %.2f, wanted %.2f", d.periodSec(), noteSec * 8);
    }
    {   // noise alone and speech-like audio are not interval signals
        std::mt19937 r(5); std::normal_distribution<float> g(0, 1);
        std::vector<float> noise((size_t)(40 * rate));
        float lp = 0; for (auto& v : noise) { lp += (g(r) - lp) * 0.2f; v = lp; }
        IntervalDetector d = run(noise, rate);
        printf("noise: strength %.2f\n", d.strength());
        CHECK(!d.repeating(), "noise reads as an interval signal (%.2f)", d.strength());
        std::vector<float> speech((size_t)(40 * rate));
        double ph = 0; double f = 180; lp = 0; int hold = 0;
        for (size_t i = 0; i < speech.size(); i++) {
            if (--hold <= 0) { hold = 4000 + (int)(r() % 12000); f = 120 + (r() % 1000); }
            ph += 2 * M_PI * f / rate;
            speech[i] = (float)(0.3 * std::sin(ph) * (0.5 + 0.5 * std::sin(2 * M_PI * 4.0 * (double)i / rate))) + 0.05f * g(r);
        }
        IntervalDetector e = run(speech, rate);
        printf("speech-like: strength %.2f\n", e.strength());
        CHECK(!e.repeating(), "speech-like audio reads as an interval signal (%.2f)", e.strength());
    }
    // teach and recognise; another melody does not match
    {
        auto a = melody(m1, 0.5, 40, rate, 0.05, 1), b = melody(m1, 0.5, 40, rate, 0.15, 2), c = melody(m2, 0.5, 40, rate, 0.05, 3);
        IntervalDetector da = run(a, rate), db = run(b, rate), dc = run(c, rate);
        const float same = IntervalDetector::match(da.fingerprint(), db.fingerprint()), other = IntervalDetector::match(da.fingerprint(), dc.fingerprint());
        printf("match: same melody %.2f, another melody %.2f\n", same, other);
        CHECK(same > 0.85f, "same melody %.2f", same);
        CHECK(other < 0.75f, "another melody %.2f", other);
        SwIdent id;
        id.teachInterval("Example Radio", da.fingerprint());
        SwIdentInput in; in.khz = 9650; in.utcMinute = 600; in.intervalSignal = true; in.intervalPrint = db.fingerprint();
        auto g = id.guess(in);
        CHECK(!g.empty() && g[0].station == "Example Radio" && g[0].estimated, "taught signal");
    }
    {   // the schedule file and the language
        const std::string f = "kHz:75;Time(UTC):93;Days:59;ITU:49;Station:201;Lng:49;Target:62;Remarks:135;P:35;Start:60;Stop:60;\n"
                              "9650;0900-1000;;CHN;Radio One;E;Eu;;;;;\n9650;0930-1030;Sa,Su;KOR;Radio Two;K;As;;;;;\n9650;2200-0100;;USA;Night Radio;E;Am;;;;;\n";
        auto e = parseEibi(f);
        CHECK(e.size() == 3, "parsed %zu", e.size());
        CHECK(e[1].days == 0x60, "days %02X", e[1].days);
        CHECK(e[0].lang == "en", "lang %s", e[0].lang.c_str());
        SwIdent id; id.addSchedule(e);
        SwIdentInput in; in.khz = 9650; in.utcMinute = 9 * 60 + 40; in.weekdayMon0 = 5; in.language = "ko"; in.languageProb = 0.9f;
        auto g = id.guess(in);
        CHECK(g.size() >= 2 && g[0].station == "Radio Two" && g[0].score > 0.7f, "language decides between two scheduled stations ('%s')", g.empty() ? "" : g[0].station.c_str());
        in.language = ""; in.utcMinute = 23 * 60 + 30;
        g = id.guess(in);
        CHECK(g.size() == 1 && g[0].station == "Night Radio", "past midnight");
        SwIdent none; SwIdentInput q; q.khz = 7000; q.language = "de";
        g = none.guess(q);
        CHECK(g.size() == 1 && g[0].score < 0.5f, "language alone");
    }
    printf(fails ? "FAILED %d\n" : "ok\n", fails);
    {   // the published lists: season, addresses, parsers (made-up lines in the real layouts) and "on the air now"
        auto need = [](bool ok, const char* what) { if (!ok) { std::fprintf(stderr, "FAIL schedules: %s\n", what); std::exit(1); } };
        need(swSeason(2026, 3, 28) == "b25" && swSeason(2026, 3, 29) == "a26" && swSeason(2026, 10, 24) == "a26" && swSeason(2026, 10, 25) == "b26" && swSeason(2027, 1, 2) == "b26", "season");
        need(swListUrl(SwList::Eibi, "b26") == "http://www.eibispace.de/dx/sked-b26.csv" && swListUrl(SwList::Hfcc, "b26") == "https://new.hfcc.org/data/b26/b26allx2.zip", "url");
        need(swAokiLink("<a href=\"https://www1.m2.mediacat.ne.jp/x/xzb26.zip\">", "b26") == "https://www1.m2.mediacat.ne.jp/x/xzb26.zip" && swAokiLink("<a href=\"https://example.org/xzb26.zip\">", "b26").empty(), "aoki link");
        const auto e = parseSwList(SwList::Eibi, "kHz:75;Time\n9999;2300-0100;Mo;XX;Radio Invent\xe9;E;Eu;note;6;0101;0201;\n", "b26");
        need(e.size() == 1 && e[0].station == "Radio Invent\xc3\xa9" && e[0].fromDate == 20270101 && e[0].toDate == 20270102, "eibi");
        std::string date;
        std::string h = "; B26 ALL 02-jan-2027\n";
        std::string row(150, ' ');
        auto put = [&](size_t at, const char* x) { row.replace(at, std::strlen(x), x); };
        put(1, "9999"); put(6, "1000"); put(11, "1100"); put(16, "27,28"); put(72, "1"); put(80, "251026"); put(87, "270327"); put(102, "Eng"); put(117, "ZZZ");
        const auto hf = parseSwList(SwList::Hfcc, h + row + "\n", "b26", &date);
        need(hf.size() == 1 && date == "02-jan-2027" && hf[0].days == 0x40 && hf[0].lang == "en" && hf[0].station == "ZZZ" && hf[0].fromDate == 20261025, "hfcc");
        std::string a(140, ' ');
        auto pa = [&](size_t at, const char* x) { a.replace(at, std::strlen(x), x); };
        pa(1, "9999"); pa(6, "Radio Invented"); pa(38, "2300-0100"); pa(48, " 2"); pa(56, "English"); pa(77, "100");
        const auto ao = parseSwList(SwList::Aoki, a + "\n      Daily changes\n" + a + "\n", "b26");
        need(ao.size() == 1 && ao[0].days == 0x01 && ao[0].lang == "en" && ao[0].power == "100", "aoki");
        SwIdent id; id.addSchedule(ao);
        need(id.onAirNow(9999, 30, 1, 0).size() == 1 && id.onAirNow(9999, 30, 0, 0).empty() && id.onAirNow(9999, 23 * 60 + 30, 0, 0).size() == 1, "past midnight keeps the starting day");
        const auto q = swToFreqEntries(ao);
        need(q.size() == 1 && q[0].hz == 9999000 && q[0].notes.find("lang English") != std::string::npos, "rows");
    }
    return fails ? 1 : 0;
}
