// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Frequenzplan of the Bundesnetzagentur (Germany) as a band plan, read from the PDF the user downloaded from the Bundesnetzagentur. OnAir
// ships none of the plan: the user's own copy is turned into a plan on their computer. Every entry ("Frequenzteilplan: n Eintrag: m") has
// labelled lines: Frequenzbereich, Funkdienst, Nutzung (ziv / mil), Frequenznutzung (the use) and Frequenzteilbereich(e) (the ranges of that use).
#include "dect2/bandplan/bandplan.h"
#include "dect2/common/pdf_text.h"
#include "dect2/common/str.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace dect2::bandplan {
namespace {

bool startsWith(const std::string& s, const char* p) { return s.compare(0, std::char_traits<char>::length(p), p) == 0; }
bool isDigit(char c) { return c >= '0' && c <= '9'; }

// "9 - 11,3 kHz", "27,5 - 10000 MHz", "1 - 2 GHz": every range in the text, in Hz (German number format: a comma for the decimals)
std::vector<std::pair<double, double>> ranges(const std::string& t) {
    std::vector<std::pair<double, double>> out;
    auto number = [&](size_t& i, double& v) {
        if (i >= t.size() || !isDigit(t[i])) return false;
        std::string s;
        while (i < t.size() && (isDigit(t[i]) || t[i] == '.' || t[i] == ',')) s += t[i++];
        while (!s.empty() && (s.back() == '.' || s.back() == ',')) s.pop_back();
        std::string c;
        for (char ch : s) if (ch == ',') c += '.'; else if (ch != '.') c += ch;
        v = std::atof(c.c_str());
        return true;
    };
    auto spaces = [&](size_t& i) { while (i < t.size() && t[i] == ' ') i++; };
    auto unit = [&](size_t& i, double& u) {
        static const std::pair<const char*, double> units[] = {{"kHz", 1e3}, {"MHz", 1e6}, {"GHz", 1e9}, {"THz", 1e12}};
        for (const auto& x : units) if (t.compare(i, 3, x.first) == 0) { i += 3; u = x.second; return true; }
        return false;
    };
    for (size_t i = 0; i < t.size();) {
        if (!isDigit(t[i]) || (i > 0 && (isDigit(t[i - 1]) || t[i - 1] == ',' || t[i - 1] == '.'))) { i++; continue; }
        size_t j = i;
        double a = 0, b = 0, ua = 0, ub = 0;
        if (!number(j, a)) { i++; continue; }
        spaces(j);
        const bool hasUa = unit(j, ua);
        spaces(j);
        if (t.compare(j, 1, "-") == 0) j += 1;
        else if (t.compare(j, 3, "\xE2\x80\x93") == 0) j += 3;   // an en dash
        else { i = j > i ? j : i + 1; continue; }
        spaces(j);
        if (!number(j, b)) { i = j; continue; }
        spaces(j);
        if (!unit(j, ub)) { i = j; continue; }
        out.push_back({std::round(a * (hasUa ? ua : ub)), std::round(b * ub)});
        i = j;
    }
    return out;
}

// "D146: Fester Funkdienst" -> "Fester Funkdienst"; "WETTERHILFENFUNKDIENST D54A" -> "WETTERHILFENFUNKDIENST"; "MOBILER SEEFUNKDIENST 3" -> "MOBILER SEEFUNKDIENST"
bool footnoteWord(const std::string& w) {
    size_t i = 0;
    if (i < w.size() && w[i] == 'D') i++;
    const size_t d0 = i;
    while (i < w.size() && isDigit(w[i])) i++;
    if (i == d0) return false;
    while (i < w.size() && w[i] >= 'A' && w[i] <= 'Z') i++;
    return i == w.size();
}
std::string withoutFootnotes(std::string s) {
    s = str::trimChars(s, " \t");
    const size_t colon = s.find(": ");
    if (colon != std::string::npos && colon < 12 && footnoteWord(s.substr(0, colon))) s = str::trimChars(s.substr(colon + 2), " \t");
    for (;;) {
        const size_t sp = s.find_last_of(' ');
        if (sp == std::string::npos || !footnoteWord(s.substr(sp + 1))) break;
        s = str::trimChars(s.substr(0, sp), " \t");
    }
    return s;
}

// "MOBILER SEEFUNKDIENST ÜBER SATELLITEN" -> "Mobiler Seefunkdienst über Satelliten": a word in capitals of four letters or more keeps its
// first capital (German nouns), the small words go to lower case; short ones (R, OR, SRD) are abbreviations and stay as they are
std::string sentenceCase(const std::string& s) {
    static const char* const small[] = {"über", "außer", "und", "oder", "für", "mit", "von", "der", "die", "das", "des", "dem", "den", "im", "in", "an", "auf", "zu", "zur", "zum", "bei"};
    std::string out;
    size_t i = 0;
    while (i < s.size()) {
        size_t j = i;
        while (j < s.size() && s[j] != ' ') j++;
        std::string w = s.substr(i, j - i);
        int letters = 0;
        bool lower = false;
        for (size_t k = 0; k < w.size(); k++) {
            const unsigned char c = (unsigned char)w[k];
            if (c >= 'a' && c <= 'z') lower = true;
            if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z')) letters++;
            if (c == 0xC3 && k + 1 < w.size()) { const unsigned char n = (unsigned char)w[k + 1]; if (n >= 0xA0) lower = true; letters++; k++; }
        }
        if (!lower && letters >= 4) {
            std::string l;   // all in lower case (Ä Ö Ü too)
            for (size_t k = 0; k < w.size(); k++) {
                unsigned char c = (unsigned char)w[k];
                if (c == 0xC3 && k + 1 < w.size()) {
                    unsigned char n = (unsigned char)w[k + 1];
                    if (n == 0x84 || n == 0x96 || n == 0x9C) n = (unsigned char)(n + 0x20);
                    l += (char)c; l += (char)n; k++;
                    continue;
                }
                if (c >= 'A' && c <= 'Z') c = (unsigned char)(c + 32);
                l += (char)c;
            }
            bool isSmall = false;
            for (const char* x : small) if (l == x) isSmall = true;
            if (!isSmall || out.empty()) {   // the first letter back to a capital
                size_t k = 0;
                while (k < l.size() && !((l[k] >= 'a' && l[k] <= 'z') || (unsigned char)l[k] == 0xC3)) k++;
                if (k < l.size()) {
                    if (l[k] >= 'a' && l[k] <= 'z') l[k] = (char)(l[k] - 32);
                    else if (k + 1 < l.size()) { const unsigned char n = (unsigned char)l[k + 1]; if (n == 0xA4 || n == 0xB6 || n == 0xBC) l[k + 1] = (char)(n - 0x20); }
                }
            }
            w = l;
        }
        if (!out.empty()) out += ' ';
        out += w;
        i = j;
        while (i < s.size() && s[i] == ' ') i++;
    }
    return out;
}

std::string lowerAscii(std::string s) { for (char& c : s) if (c >= 'A' && c <= 'Z') c = (char)(c + 32); return s; }

// the OnAir service of a band: by the words of its use and radio service, broadcasting by where it lies
std::string serviceOf(const std::string& name, const std::string& svc, double lo) {
    const std::string t = lowerAscii(name + " " + svc);
    auto has = [&](const char* w) { return t.find(w) != std::string::npos; };
    if (has("amateurfunk")) return "ham";
    if (has("seefunk") || has("seenot") || has("binnenschiff")) return "marine";
    if (has("flugfunk") || has("flugnavigation")) return "air";
    if (has("rundfunk") || has("fernseh")) {
        if (has("fernseh") || lo >= 470e6) return "tv";
        if (lo >= 87e6 && lo < 108e6) return "fm";
        if (lo >= 174e6 && lo < 240e6) return "dab";
        if (lo < 30e6) return "am";
        return "other";
    }
    if (has("geringer reichweite") || has("ism") || has("srd")) return "ism";
    if (has("pmr")) return "pmr";
    return "other";
}

std::string useWords(const std::string& nutz) {
    const std::string n = lowerAscii(nutz);
    const bool ziv = n.find("ziv") != std::string::npos, mil = n.find("mil") != std::string::npos;
    return ziv && mil ? "zivil und militärisch" : ziv ? "zivil" : mil ? "militärisch" : "";
}

// at most n bytes, cut between characters (UTF-8)
std::string cut(const std::string& s, size_t n) {
    if (s.size() <= n) return s;
    size_t k = n - 3;
    while (k > 0 && ((unsigned char)s[k] & 0xC0) == 0x80) k--;
    return s.substr(0, k) + "...";
}

struct Entry { std::string id, range, svc, nutz, use, sub; };

} // namespace

bool parseFrequenzplanLines(const std::vector<std::vector<std::string>>& pages, Plan& out, std::string& err) {
    static const std::pair<const char*, const char*> labels[] = {
        {"Frequenzteilplan:", "plan"}, {"Frequenzbereich:", "range"}, {"Nutzungsbestimmung(en):", "nb"}, {"Funkdienst:", "svc"}, {"Nutzung:", "nutz"},
        {"Frequenznutzung:", "use"}, {"Frequenzteilbereich(e):", "sub"}, {"Frequenznutzungs-", "cond"}, {"bedingungen:", "cond"}};
    std::vector<Entry> ents;
    std::string field, edition;
    for (size_t pi = 0; pi < pages.size(); pi++) {
        for (const std::string& line : pages[pi]) {
            if (edition.empty() && pi < 3 && startsWith(line, "Stand:")) edition = str::trimChars(line.substr(6), " \t");
            if (startsWith(line, "\xC2\xA9")) continue;   // the page header "(c) Bundesnetzagentur Frequenzplan"
            const char* f = nullptr;
            std::string v;
            for (const auto& l : labels) if (startsWith(line, l.first)) { f = l.second; v = str::trimChars(line.substr(std::char_traits<char>::length(l.first)), " \t"); break; }
            if (f) {
                field = f;
                if (field == "plan") {
                    Entry e;
                    const size_t k = v.find("Eintrag:");
                    if (k != std::string::npos) { size_t i = k + 8; while (i < v.size() && v[i] == ' ') i++; while (i < v.size() && isDigit(v[i])) e.id += v[i++]; }
                    ents.push_back(e);
                    continue;
                }
                if (ents.empty() || field == "cond" || field == "nb" || v.empty()) continue;
                Entry& e = ents.back();
                std::string* dst = field == "range" ? &e.range : field == "svc" ? &e.svc : field == "nutz" ? &e.nutz : field == "use" ? &e.use : &e.sub;
                *dst += (dst->empty() ? "" : " ") + v;
            } else if (!ents.empty() && (field == "use" || field == "sub" || field == "svc")) {
                bool pageNumber = true;   // "- 12 -" or "12" at the foot of a page
                for (char c : line) if (!isDigit(c) && c != ' ' && c != '-') pageNumber = false;
                if (pageNumber) continue;
                Entry& e = ents.back();
                std::string& dst = field == "use" ? e.use : field == "svc" ? e.svc : e.sub;
                dst += (dst.empty() ? "" : " ") + line;
            }
        }
    }
    if (ents.size() < 3) { err = "this PDF is not the Frequenzplan of the Bundesnetzagentur (no \"Frequenzteilplan: ... Eintrag:\" entries); a band plan can only be read from that PDF"; return false; }
    // one band per range and use; the radio services and civil / military use of the entries that share it go into its note
    std::map<std::tuple<double, double, std::string>, std::pair<std::string, std::set<std::string>>> bands;   // -> (service, note parts)
    size_t used = 0;
    for (const Entry& e : ents) {
        const std::string use = withoutFootnotes(e.use);
        const std::string svc = sentenceCase(withoutFootnotes(e.svc));
        if (use.empty() && (svc.empty() || svc.find("nicht zugewiesen") != std::string::npos)) continue;
        const std::string name = cut(use.empty() ? svc : use, 120);
        std::vector<std::pair<double, double>> rs = ranges(e.sub);
        if (rs.empty()) rs = ranges(e.range);
        bool any = false;
        for (auto r : rs) {
            if (r.first <= 0 || r.second <= r.first || r.first >= 3e11) continue;
            r.second = std::min(r.second, 3e11);
            auto& b = bands[std::make_tuple(r.first, r.second, name)];
            if (b.first.empty()) b.first = serviceOf(name, svc, r.first);
            const std::string w = useWords(e.nutz);
            std::string part = svc.empty() ? w : w.empty() ? svc : svc + " (" + w + ")";
            if (!part.empty()) b.second.insert(part);
            any = true;
        }
        if (any) used++;
    }
    if (bands.empty()) { err = "no frequency ranges were found in the Frequenzplan"; return false; }
    out = Plan();
    out.name = "Germany - Frequenzplan (Bundesnetzagentur)";
    out.region = "Europe";
    out.ituRegion = 1;
    out.countries = {"DE"};
    out.source = "Bundesnetzagentur Frequenzplan" + (edition.empty() ? std::string() : ", Stand " + edition) + ", imported from your copy of the PDF (" +
                 std::to_string(used) + " entries)";
    out.note = "Every Frequenzteilbereich of the plan with its use, in German as in the plan. Only the Bundesnetzagentur's own Frequenzplan is binding.";
    for (const auto& kv : bands) {
        Band b;
        b.startHz = std::get<0>(kv.first);
        b.endHz = std::get<1>(kv.first);
        b.name = std::get<2>(kv.first);
        b.service = kv.second.first;
        std::string note;
        for (const std::string& p : kv.second.second) note += (note.empty() ? "" : "; ") + p;
        b.note = cut(note, 300);
        b.source = "Bundesnetzagentur Frequenzplan";
        out.bands.push_back(b);
    }
    return validate(out, err);
}

bool parseFrequenzplanPdf(const std::string& pdfBytes, Plan& out, std::string& err) {
    std::vector<std::vector<std::string>> pages;
    if (!pdf::textLines(pdfBytes, pages, err)) return false;
    return parseFrequenzplanLines(pages, out, err);
}

} // namespace dect2::bandplan
