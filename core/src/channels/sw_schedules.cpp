// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/channels/sw_schedules.h"
#include "dect2/common/inflate.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>

namespace dect2 {
namespace {

std::string trim(const std::string& s) {
    const size_t a = s.find_first_not_of(" \t\r"), b = s.find_last_not_of(" \t\r");
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}
std::string col(const std::string& l, size_t from, size_t to) { return from < l.size() ? trim(l.substr(from, to - from)) : ""; }
std::string latin1(const std::string& s) {   // the three lists are single-byte (Latin-1)
    std::string o;
    for (unsigned char c : s) { if (c < 0x80) o += (char)c; else { o += (char)(0xC0 | (c >> 6)); o += (char)(0x80 | (c & 0x3F)); } }
    return o;
}
uint32_t le(const std::string& s, size_t at, int n) { uint32_t v = 0; for (int i = 0; i < n && at + i < s.size(); i++) v |= (uint32_t)(unsigned char)s[at + i] << (8 * i); return v; }

// the files of a zip, by lower-case name (through its central directory)
std::map<std::string, std::string> unzip(const std::string& z) {
    std::map<std::string, std::string> out;
    for (size_t p = z.find("PK\x01\x02"); p != std::string::npos && p + 46 <= z.size() && z.compare(p, 4, "PK\x01\x02") == 0;) {
        const uint32_t method = le(z, p + 10, 2), csize = le(z, p + 20, 4), nameLen = le(z, p + 28, 2), local = le(z, p + 42, 4);
        std::string name = z.substr(p + 46, nameLen);
        for (char& c : name) c = (char)std::tolower((unsigned char)c);
        p += 46 + nameLen + le(z, p + 30, 2) + le(z, p + 32, 2);
        const size_t data = (size_t)local + 30 + le(z, (size_t)local + 26, 2) + le(z, (size_t)local + 28, 2);
        if (data > z.size() || csize > z.size() - data || name.size() < 4 || name.compare(name.size() - 4, 4, ".txt") != 0) continue;
        if (method == 0) out[name] = z.substr(data, csize);
        else if (method == 8) { std::vector<uint8_t> u; if (inflateRaw((const uint8_t*)z.data() + data, csize, u)) out[name].assign(u.begin(), u.end()); }
    }
    return out;
}

int minutes(int hhmm) { return hhmm / 100 * 60 + hhmm % 100; }
uint8_t sundayFirstDays(const std::string& s) {   // "1234567", 1 = Sunday -> bit 0 = Monday
    uint8_t m = 0;
    for (char c : s) if (c >= '1' && c <= '7') m |= (uint8_t)(1 << ((c - '1' + 6) % 7));
    return m ? m : 0x7F;
}
// the ISO 639-1 code the speech model uses, from a language name or ISO 639-3 code ("English", "Eng")
std::string iso(const std::string& s) {
    static const char* m[][3] = {{"ara", "arabic", "ar"}, {"eng", "english", "en"}, {"fra", "french", "fr"}, {"deu", "german", "de"}, {"ita", "italian", "it"}, {"jpn", "japanese", "ja"},
        {"kor", "korean", "ko"}, {"cmn", "chinese", "zh"}, {"zho", "mandarin", "zh"}, {"por", "portuguese", "pt"}, {"rus", "russian", "ru"}, {"spa", "spanish", "es"}, {"tha", "thai", "th"},
        {"tur", "turkish", "tr"}, {"ron", "romanian", "ro"}, {"pol", "polish", "pl"}, {"ces", "czech", "cs"}, {"hin", "hindi", "hi"}};
    std::string k = s.substr(0, s.find_first_of("/,"));
    for (char& c : k) c = (char)std::tolower((unsigned char)c);
    for (const auto& r : m) if (k == r[0] || k == r[1]) return r[2];
    return s;
}
// an HFCC reference table: "CODE Name ...", the name cut at `width`
std::map<std::string, std::string> refTable(const std::string& text, size_t codeLen, size_t width) {
    std::map<std::string, std::string> m;
    std::istringstream in(text);
    for (std::string l; std::getline(in, l);) if (l.size() > codeLen + 1 && l[0] != ';' && l[codeLen] == ' ') m[trim(l.substr(0, codeLen))] = col(l, codeLen + 1, codeLen + 1 + width);
    return m;
}

void eibi(const std::string& text, const std::string& season, std::vector<SwSchedEntry>& out, size_t& lines) {
    std::istringstream in(text);
    const int year = season.size() == 3 ? 2000 + std::atoi(season.c_str() + 1) : 0;
    for (std::string l; std::getline(in, l);) {
        if (l.compare(0, 3, "kHz") == 0 || trim(l).empty()) continue;
        lines++;
        auto one = parseEibi(l);
        if (one.empty()) continue;
        SwSchedEntry e = one[0];
        std::vector<std::string> f; std::stringstream s(l); for (std::string x; std::getline(s, x, ';');) f.push_back(trim(x));
        f.resize(11);
        e.station = latin1(e.station);
        e.langName = latin1(f[5]);   // EiBi's own language code, as its README explains it
        e.notes = latin1(f[7]);
        if (!f[2].empty() && !(f[2][0] >= '0' && f[2][0] <= '9')) e.notes += (e.notes.empty() ? "" : "; ") + ("days " + latin1(f[2]));
        e.power = "";
        // persistence code 6: valid only between two dates, written DDMM; the winter season runs into the next year
        if (f[8] == "6" && year) {
            auto date = [&](const std::string& d) { if (d.size() != 4) return 0; const int v = std::atoi(d.c_str()), mm = v % 100, dd = v / 100; return mm < 1 || mm > 12 ? 0 : (year + (season[0] == 'b' && mm < 6)) * 10000 + mm * 100 + dd; };
            e.fromDate = date(f[9]); e.toDate = date(f[10]);
        }
        out.push_back(std::move(e));
    }
}

void hfcc(const std::string& text, const std::map<std::string, std::string>& files, std::vector<SwSchedEntry>& out, std::string& date, size_t& lines) {
    auto ref = [&](const char* name, size_t codeLen, size_t width) { auto it = files.find(name); return it == files.end() ? std::map<std::string, std::string>() : refTable(it->second, codeLen, width); };
    const auto who = ref("broadcas.txt", 3, 60), site = ref("site.txt", 3, 30), lang = ref("language.txt", 3, 40);
    auto name = [](const std::map<std::string, std::string>& m, const std::string& code) { auto it = m.find(code); return it == m.end() || it->second.empty() ? code : it->second; };
    std::istringstream in(text);
    for (std::string l; std::getline(in, l);) {
        if (!l.empty() && l[0] == ';') { if (date.empty() && l.find(" ALL ") != std::string::npos) date = trim(l.substr(l.find(" ALL ") + 5)); continue; }
        if (trim(l).empty()) continue;
        lines++;
        SwSchedEntry e;
        e.khz = std::atof(col(l, 0, 5).c_str());
        const std::string a = col(l, 6, 10), b = col(l, 11, 15);
        if (e.khz <= 0 || a.size() != 4 || b.size() != 4) continue;
        e.startMin = minutes(std::atoi(a.c_str())); e.endMin = minutes(std::atoi(b.c_str()));
        e.days = sundayFirstDays(col(l, 72, 79));
        auto ymd = [](const std::string& d) { const int v = std::atoi(d.c_str()); return d.size() == 6 ? (2000 + v % 100) * 10000 + (v / 100 % 100) * 100 + v / 10000 : 0; };
        e.fromDate = ymd(col(l, 80, 86)); e.toDate = ymd(col(l, 87, 93));
        e.station = latin1(name(who, col(l, 117, 120)));
        const std::string lc = col(l, 102, 112);
        e.lang = iso(lc); e.langName = name(lang, lc);
        e.itu = col(l, 113, 116);
        e.target = col(l, 16, 46);   // CIRAF zones
        if (!e.target.empty()) e.target = "CIRAF " + e.target;
        e.site = latin1(name(site, col(l, 47, 50)));
        e.power = col(l, 51, 55); e.azimuth = col(l, 56, 63);
        auto add = [&](const char* label, const std::string& x) { if (!x.empty()) e.notes += (e.notes.empty() ? "" : "; ") + std::string(label) + latin1(x); };
        add("slew ", col(l, 64, 67)); add("antenna ", col(l, 68, 71)); add("mode ", col(l, 94, 95)); add("also kHz ", col(l, 96, 101));
        add("organisation ", col(l, 121, 124)); add("request ", col(l, 125, 130)); add("", col(l, 131, l.size()));
        out.push_back(std::move(e));
    }
}

void aoki(const std::string& text, std::vector<SwSchedEntry>& out, std::string& date, size_t& lines) {
    std::istringstream in(text);
    for (std::string l; std::getline(in, l);) {
        if (!l.empty() && l.back() == '\r') l.pop_back();
        if (l.find("Daily changes") != std::string::npos) break;   // the legend at the end
        const size_t head = l.find("Frequecy List");               // (the publisher's spelling)
        if (head != std::string::npos) { date = trim(l.substr(head + 13, l.find(',') == std::string::npos ? std::string::npos : l.find(',') - head - 13)); continue; }
        if (l.compare(0, 3, "FRE") == 0 || trim(l).empty()) continue;
        lines++;
        SwSchedEntry e;
        e.khz = std::atof(col(l, 0, 5).c_str());   // column 5 is a one-letter flag
        int a = 0, b = 0;
        if (e.khz <= 0 || std::sscanf(col(l, 38, 47).c_str(), "%d-%d", &a, &b) != 2) continue;
        e.startMin = minutes(a); e.endMin = minutes(b);
        e.station = latin1(col(l, 6, 38));
        e.days = sundayFirstDays(col(l, 48, 55));
        e.langName = latin1(col(l, 56, 76)); e.lang = iso(e.langName);
        e.power = col(l, 76, 80); e.azimuth = col(l, 80, 85);
        e.site = latin1(col(l, 85, 109));
        e.itu = col(l, 109, 113);
        const std::string at = col(l, 113, 129);
        if (!at.empty()) e.notes = "at " + at;
        const std::string rem = col(l, 129, l.size());
        if (!rem.empty()) e.notes += (e.notes.empty() ? "" : "; ") + latin1(rem);
        out.push_back(std::move(e));
    }
}

}  // namespace

const char* swListName(SwList l) { return l == SwList::Eibi ? "EiBi" : l == SwList::Hfcc ? "HFCC" : "AOKI"; }
const char* swListCredit(SwList l) { return l == SwList::Eibi ? "EiBi, Eike Bierwirth (eibispace.de)" : l == SwList::Hfcc ? "HFCC (hfcc.org)" : "AOKI list, Nagoya DXers Circle / Bi Newsletter"; }

std::string swSeason(int y, int m, int d) {
    auto lastSunday = [y](int month) {   // March and October both have 31 days
        static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
        const int dow = (y + y / 4 - y / 100 + y / 400 + t[month - 1] + 31) % 7;   // 0 = Sunday
        return 31 - dow;
    };
    const int md = m * 100 + d;
    const bool a = md >= 300 + lastSunday(3) && md < 1000 + lastSunday(10);
    const int yy = (a || md >= 1000 ? y : y - 1) % 100;
    char s[8]; std::snprintf(s, sizeof s, "%c%02d", a ? 'a' : 'b', yy);
    return s;
}

std::string swListUrl(SwList l, const std::string& season) {
    if (l == SwList::Eibi) return "http://www.eibispace.de/dx/sked-" + season + ".csv";
    if (l == SwList::Hfcc) return "https://new.hfcc.org/data/" + season + "/" + season + "allx2.zip";
    return "https://www1.s2.starcat.ne.jp/ndxc/nnk.htm";
}

std::string swAokiLink(const std::string& page, const std::string& season) {
    const std::string tail = season + ".zip\"";
    for (size_t p = page.find(tail); p != std::string::npos; p = page.find(tail, p + 1)) {
        const size_t q = page.rfind('"', p);
        if (q == std::string::npos) continue;
        const std::string u = page.substr(q + 1, p + tail.size() - q - 2);
        // only the publisher's own two hosts
        if (u.compare(0, 31, "https://www1.s2.starcat.ne.jp/n") == 0 || u.compare(0, 31, "https://www1.m2.mediacat.ne.jp/") == 0) return u;
    }
    return "";
}

std::vector<SwSchedEntry> parseSwList(SwList l, const std::string& file, const std::string& season, std::string* listDate, size_t* dataLines) {
    std::vector<SwSchedEntry> out;
    std::string date;
    size_t lines = 0;
    std::map<std::string, std::string> files;
    const std::string* text = &file;
    if (file.compare(0, 2, "PK") == 0) {
        files = unzip(file);
        static const std::string none;
        text = &none;
        for (const auto& f : files) {   // HFCC: b26all00.txt; AOKI: xzb26.txt (not userlist1.txt, which has fewer fields)
            const bool want = l == SwList::Hfcc ? f.first.find("all") != std::string::npos : f.first.find(season + ".txt") != std::string::npos;
            if (want) text = &f.second;
        }
    }
    if (l == SwList::Eibi) eibi(*text, season, out, lines);
    else if (l == SwList::Hfcc) hfcc(*text, files, out, date, lines);
    else aoki(*text, out, date, lines);
    for (auto& e : out) e.source = swListCredit(l);
    if (listDate) *listDate = date;
    if (dataLines) *dataLines = lines;
    return out;
}

std::vector<FreqEntry> swToFreqEntries(const std::vector<SwSchedEntry>& v) {
    std::vector<FreqEntry> out;
    out.reserve(v.size());
    for (const auto& s : v) {
        FreqEntry e;
        e.hz = (uint64_t)std::llround(s.khz * 1000.0);
        e.mode = "general"; e.category = "broadcast"; e.bwHz = 10000;
        e.region = s.itu;
        e.name = s.station.empty() ? "(unnamed broadcast)" : s.station;
        char t[64]; std::snprintf(t, sizeof t, "%02d%02d-%02d%02d UTC", s.startMin / 60, s.startMin % 60, s.endMin / 60, s.endMin % 60);
        e.notes = t;
        if (s.days != 0x7F) { static const char* d[7] = {"Mo", "Tu", "We", "Th", "Fr", "Sa", "Su"}; e.notes += "; "; for (int i = 0; i < 7; i++) if (s.days >> i & 1) e.notes += d[i]; }
        auto add = [&](const char* label, const std::string& x) { if (!x.empty()) e.notes += "; " + std::string(label) + x; };
        add("lang ", s.langName.empty() ? s.lang : s.langName); add("target ", s.target); add("site ", s.site);
        add("power kW ", s.power); add("azimuth ", s.azimuth); add("", s.notes);
        if (s.fromDate) add("from ", std::to_string(s.fromDate));
        if (s.toDate) add("until ", std::to_string(s.toDate));
        e.source = s.source;
        out.push_back(std::move(e));
    }
    return out;
}

} // namespace dect2
