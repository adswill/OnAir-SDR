// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sensors/subghz_flex.h"
#include "dect2/sensors/subghz_check.h"
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <memory>

namespace dect2::subghz {

namespace {
constexpr size_t kMaxText = 31, kMaxGetters = 12, kMaxMap = 16;
constexpr unsigned kMaxPatternBits = 1024, kMaxSymbolBits = 27, kMaxValueBits = 64;

struct Getter {
    std::string name, format;          // format is already checked and rewritten for a 64 bit argument
    char conversion = 0;
    unsigned offset = 0, width = 0;
    Row mask;                          // empty = every bit of the width
    std::vector<std::pair<uint64_t, std::string>> map;
};

struct Flex {
    std::string name;
    unsigned minBits = 0, maxBits = 0, minRows = 0, maxRows = 0, minRepeats = 0;   // 0 = no limit
    bool invert = false, reflect = false, unique = false, countOnly = false, dm = false, mc = false;
    Row match, preamble, zero, one, sync;
    int uart = 0;                      // 1 = 8n1, 2 = 8n2, 3 = 8o1
    std::vector<Getter> getters;
};

std::string trim(const std::string& s) {
    const size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

std::string lower(std::string s) {
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}

int digitValue(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// unsigned integer in C notation (decimal, 0x hex, leading 0 octal), the whole text
bool parseInt(const std::string& s, uint64_t& out) {
    size_t i = 0;
    unsigned base = 10;
    if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) { base = 16; i = 2; }
    else if (s.size() > 1 && s[0] == '0') { base = 8; i = 1; }
    if (i >= s.size()) return false;
    uint64_t v = 0;
    for (; i < s.size(); i++) {
        const int d = digitValue(s[i]);
        if (d < 0 || (unsigned)d >= base || v > (UINT64_MAX - (unsigned)d) / base) return false;
        v = v * base + (unsigned)d;
    }
    out = v;
    return true;
}

bool parseCount(const std::string& s, unsigned& out) {
    uint64_t v;
    if (!parseInt(s, v) || v > 1000000) return false;
    out = (unsigned)v;
    return true;
}

// a non negative decimal number with a '.' separator, whatever the locale
bool parseTime(const std::string& s, float& out) {
    double v = 0, scale = 1;
    bool digits = false, point = false;
    for (const char c : s) {
        if (c == '.' && !point) { point = true; continue; }
        if (c < '0' || c > '9') return false;
        digits = true;
        v = v * 10 + (c - '0');
        if (point) scale *= 10;
    }
    if (!digits || v / scale > 1e9) return false;
    out = (float)(v / scale);
    return true;
}

bool parsePattern(const std::string& s, unsigned maxBits, Row& out) {
    BitRows rows;
    if (!BitRows::parse(s, rows) || rows.size() != 1 || rows[0].empty() || rows[0].size() > maxBits) return false;
    out = rows[0];
    return true;
}

// At most one numeric conversion; no '*', no strings, no writes. Field width and precision are limited to two digits.
bool checkFormat(const std::string& in, Getter& g) {
    std::string out;
    int conversions = 0;
    for (size_t i = 0; i < in.size(); i++) {
        out += in[i];
        if (in[i] != '%') continue;
        if (++i >= in.size()) return false;
        if (in[i] == '%') { out += '%'; continue; }
        auto digits = [&] {
            for (int n = 0; i < in.size() && std::isdigit((unsigned char)in[i]); n++) {
                if (n == 2) return false;
                out += in[i++];
            }
            return true;
        };
        while (i < in.size() && std::string("-+ #0").find(in[i]) != std::string::npos) out += in[i++];
        if (!digits()) return false;
        if (i < in.size() && in[i] == '.') {
            out += in[i++];
            if (!digits()) return false;
        }
        while (i < in.size() && std::string("hlzjt").find(in[i]) != std::string::npos) i++;   // length is ours to set
        if (i >= in.size() || ++conversions > 1) return false;
        const char c = in[i];
        if (std::string("diouxX").find(c) != std::string::npos) out += "ll";
        else if (std::string("fFeEgG").find(c) == std::string::npos) return false;
        out += c;
        g.conversion = c;
    }
    g.format = out;
    return true;
}

bool parseMap(const std::string& s, Getter& g) {
    if (s.size() < 2 || s.back() != ']') return false;
    size_t i = 1;
    const size_t end = s.size() - 1;
    while (i < end) {
        if (s[i] == ' ') { i++; continue; }
        const size_t colon = s.find(':', i);
        if (colon == std::string::npos || colon >= end) return false;
        uint64_t key;
        if (!parseInt(trim(s.substr(i, colon - i)), key)) return false;
        size_t stop = s.find(' ', colon + 1);
        if (stop == std::string::npos || stop > end) stop = end;
        if (g.map.size() >= kMaxMap) return false;
        g.map.emplace_back(key, s.substr(colon + 1, std::min(stop - colon - 1, kMaxText)));
        i = stop;
    }
    return true;
}

bool parseMask(const std::string& hex, unsigned width, Getter& g) {
    BitRows rows;
    if (!BitRows::parse(hex, rows) || rows.size() != 1 || rows[0].empty()) return false;
    g.mask = rows[0];
    if (width) g.mask.resize(width);
    g.width = g.mask.size();
    return true;
}

bool parseGetter(const std::string& text, Getter& g) {
    std::vector<std::string> parts(1);
    int depth = 0;
    for (const char c : text) {
        if (c == '[') depth++;
        if (c == ']') depth--;
        if (c == ':' && depth <= 0) parts.emplace_back();
        else parts.back() += c;
    }
    for (const std::string& raw : parts) {
        const std::string p = trim(raw);
        if (p.empty()) continue;
        if (p[0] == '@') {
            uint64_t v;
            if (!parseInt(p.substr(1), v) || v > kMaxRowBits) return false;
            g.offset = (unsigned)v;
        } else if (p[0] == '{') {
            const size_t close = p.find('}');
            uint64_t w;
            if (close == std::string::npos || !parseInt(p.substr(1, close - 1), w) || w < 1 || w > kMaxPatternBits) return false;
            g.width = (unsigned)w;
            const std::string rest = trim(p.substr(close + 1));
            if (!rest.empty() && !parseMask(rest, g.width, g)) return false;
        } else if (p.size() > 2 && p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
            if (!parseMask(p, 0, g)) return false;
        } else if (p[0] == '%') {
            if (p.size() > kMaxText || !checkFormat(p, g)) return false;
        } else if (p[0] == '[') {
            if (!parseMap(p, g)) return false;
        } else {
            g.name = p;
        }
    }
    unsigned taken = g.width;
    if (!g.mask.empty()) {
        taken = 0;
        for (unsigned i = 0; i < g.mask.size(); i++) taken += (unsigned)g.mask.bit(i);
    }
    return !g.name.empty() && taken >= 1 && taken <= kMaxValueBits;
}

Value getValue(const Getter& g, const Row& row) {
    uint64_t v = 0;
    for (unsigned i = 0; i < g.width; i++)
        if (g.mask.empty() || g.mask.bit(i)) v = v << 1 | (unsigned)row.bit(g.offset + i);
    for (const auto& m : g.map)
        if (m.first == v) return Value(m.second);
    if (g.format.empty()) return Value((long long)v);
    char buf[256];
    if (std::string("fFeEgG").find(g.conversion) != std::string::npos && g.conversion) {
        std::snprintf(buf, sizeof buf, g.format.c_str(), (double)v);
        std::replace(buf, buf + std::char_traits<char>::length(buf), ',', '.');   // a format cannot hold a comma, so it is the locale's
    } else {
        std::snprintf(buf, sizeof buf, g.format.c_str(), (unsigned long long)v);
    }
    return Value(std::string(buf));
}

void addRowFields(const Flex& f, const Row& row, Value& to) {
    to.add("len", row.size()).add("data", row.hex());
    for (const Getter& g : f.getters) to.add(g.name, getValue(g, row));
}

Row fromBytes(const std::vector<uint8_t>& bytes) {
    Row r;
    for (const uint8_t b : bytes) r.pushBits(b, 8);
    return r;
}

int decodeFlex(const Flex& f, BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows.size() < f.minRows || (f.maxRows && rows.size() > f.maxRows)) return kRejectLength;
    std::vector<char> ok(rows.size());
    for (unsigned i = 0; i < rows.size(); i++) ok[i] = rows[i].size() >= f.minBits && (!f.maxBits || rows[i].size() <= f.maxBits);
    auto none = [&] { return std::find(ok.begin(), ok.end(), 1) == ok.end(); };
    if (none()) return kRejectLength;
    int repeated = -1;
    if (f.minRepeats) {
        repeated = rows.findRepeated(f.minRepeats, f.minBits);
        if (repeated < 0) return kRejectLength;
    }
    if (f.invert) rows.invert();
    if (f.reflect)
        for (unsigned i = 0; i < rows.size(); i++) rows[i].reflectBytes();
    if (!f.match.empty())
        for (unsigned i = 0; i < rows.size(); i++)
            if (rows[i].find(f.match) >= rows[i].size()) ok[i] = 0;
    if (!f.preamble.empty())
        for (unsigned i = 0; i < rows.size(); i++) {
            Row& r = rows[i];
            const unsigned at = r.find(f.preamble);
            if (at >= r.size()) { ok[i] = 0; continue; }
            const unsigned from = at + f.preamble.size();
            Row cut;
            for (unsigned k = from; k < r.size(); k++) cut.push(r.bit(k));
            r = std::move(cut);
        }
    if (none()) return kRejectNotMine;
    for (unsigned i = 0; i < rows.size(); i++) {
        Row& r = rows[i];
        if (!f.zero.empty()) r = symbolDecode(r, f.zero, f.one, f.sync);
        if (f.uart) r = fromBytes(f.uart == 1 ? uart8n1(r) : f.uart == 2 ? uart8n2(r) : uart8o1(r));
        if (f.dm) { Row out; r.diffManchesterDecode(0, out); r = std::move(out); }
        if (f.mc) { Row out; r.manchesterDecode(0, out); r = std::move(out); }
    }

    Record rec;
    rec.add("model", f.name).add("count", (unsigned)std::count(ok.begin(), ok.end(), 1));
    if (!f.countOnly) {
        rec.add("num_rows", rows.size());
        if (f.unique) {
            const unsigned pick = repeated >= 0 && ok[(unsigned)repeated] ? (unsigned)repeated : (unsigned)(std::find(ok.begin(), ok.end(), 1) - ok.begin());
            addRowFields(f, rows[pick], rec);
        } else {
            Value list = Value::array(), codes = Value::array();
            for (unsigned i = 0; i < rows.size(); i++) {
                Value one;
                addRowFields(f, rows[i], one);
                list.push(std::move(one));
                codes.push(rows[i].code());
            }
            rec.add("rows", std::move(list)).add("codes", std::move(codes));
        }
    }
    sink(rec);
    return 1;
}

struct CodingName { const char* name; Coding coding; };
const CodingName kCodings[] = {
    {"ook_mc_zerobit", Coding::OokMcZerobit}, {"ook_pcm", Coding::OokPcm}, {"ook_rz", Coding::OokPcm}, {"ook_ppm", Coding::OokPpm},
    {"ook_pwm", Coding::OokPwm}, {"ook_dmc", Coding::OokDmc}, {"ook_piwm_raw", Coding::OokPiwmRaw}, {"ook_piwm_dc", Coding::OokPiwmDc},
    {"ook_mc_osv1", Coding::OokMcOsv1}, {"fsk_pcm", Coding::FskPcm}, {"fsk_pwm", Coding::FskPwm}, {"fsk_mc_zerobit", Coding::FskMcZerobit}};
}

bool makeFlex(const std::string& spec, Device& out, std::string* error) {
    auto fail = [&](const std::string& why) {
        if (error) *error = why;
        return false;
    };
    const std::string whole = lower(trim(spec));
    if (whole.empty() || whole == "help" || whole == "?") return fail("expected key=value items separated by commas");

    auto flex = std::make_shared<Flex>();
    Flex& f = *flex;
    Device d;
    bool haveCoding = false, haveShort = false, haveLong = false, haveReset = false;
    for (size_t from = 0; from <= spec.size();) {
        size_t to = spec.find(',', from);
        if (to == std::string::npos) to = spec.size();
        const std::string item = trim(spec.substr(from, to - from));
        from = to + 1;
        if (item.empty()) continue;
        const size_t eq = item.find('=');
        std::string key;
        for (const char c : item.substr(0, eq))
            if (!std::isspace((unsigned char)c)) key += (char)std::tolower((unsigned char)c);
        const std::string value = eq == std::string::npos ? std::string() : trim(item.substr(eq + 1));
        const std::string bad = "bad value in '" + item + "'";
        char op = '=';
        if (!key.empty() && (key.back() == '<' || key.back() == '>')) {
            op = key.back();
            key.pop_back();
            if (eq == std::string::npos || (key != "bits" && key != "rows" && key != "repeats")) return fail("unknown key in '" + item + "'");
        }

        auto time = [&](float& t) { return parseTime(value, t); };
        auto flag = [&](bool& on) {
            unsigned v = 1;
            if (eq != std::string::npos && !parseCount(value, v)) return false;
            on = v != 0;
            return true;
        };
        auto limit = [&](unsigned& lo, unsigned* hi) {
            unsigned v;
            if (!parseCount(value, v)) return false;
            if (op != '<') lo = v;
            if (op != '>' && hi) *hi = v;
            return true;
        };

        bool good = true;
        if (key == "name" || key == "n") {
            f.name = value.substr(0, kMaxText);
        } else if (key == "modulation" || key == "m") {
            good = false;
            for (const CodingName& c : kCodings)
                if (lower(value) == c.name) { d.coding = c.coding; haveCoding = good = true; }
        } else if (key == "short" || key == "s") good = haveShort = time(d.timing.shortUs);
        else if (key == "long" || key == "l") good = haveLong = time(d.timing.longUs);
        else if (key == "reset" || key == "r") good = haveReset = time(d.timing.resetUs);
        else if (key == "sync" || key == "y") good = time(d.timing.syncUs);
        else if (key == "gap" || key == "g") good = time(d.timing.gapUs);
        else if (key == "tolerance" || key == "t") good = time(d.timing.toleranceUs);
        else if (key == "priority" || key == "prio") good = parseCount(value, d.priority);
        else if (key == "bits") good = limit(f.minBits, &f.maxBits);
        else if (key == "rows") good = limit(f.minRows, &f.maxRows);
        else if (key == "repeats") good = limit(f.minRepeats, nullptr);
        else if (key == "invert") good = flag(f.invert);
        else if (key == "reflect") good = flag(f.reflect);
        else if (key == "unique") good = flag(f.unique);
        else if (key == "countonly") good = flag(f.countOnly);
        else if (key == "decode_dm") good = flag(f.dm);
        else if (key == "decode_mc") good = flag(f.mc);
        else if (key == "match") good = parsePattern(value, kMaxPatternBits, f.match);
        else if (key == "preamble") good = parsePattern(value, kMaxPatternBits, f.preamble);
        else if (key == "symbol_zero") good = parsePattern(value, kMaxSymbolBits, f.zero);
        else if (key == "symbol_one") good = parsePattern(value, kMaxSymbolBits, f.one);
        else if (key == "symbol_sync") good = parsePattern(value, kMaxSymbolBits, f.sync);
        else if (key == "decode_uart") {
            f.uart = lower(value) == "8n1" ? 1 : lower(value) == "8n2" ? 2 : lower(value) == "8o1" ? 3 : 0;
            good = f.uart != 0;
        } else if (key == "get") {
            Getter g;
            if (f.getters.size() >= kMaxGetters) return fail("more than 12 get items");
            good = parseGetter(value, g);
            if (good) f.getters.push_back(std::move(g));
        } else {
            return fail("unknown key in '" + item + "'");
        }
        if (!good) return fail(bad);
    }

    const bool manchester = d.coding == Coding::OokMcZerobit || d.coding == Coding::FskMcZerobit;
    const bool needsTolerance = d.coding == Coding::OokDmc || d.coding == Coding::OokPiwmRaw || d.coding == Coding::OokPiwmDc;
    if (f.name.empty()) return fail("name is missing");
    if (!haveCoding) return fail("modulation is missing");
    if (!haveShort || d.timing.shortUs <= 0) return fail("short is missing");
    if (!manchester && (!haveLong || d.timing.longUs <= 0)) return fail("long is missing");
    if (!haveReset || d.timing.resetUs <= 0) return fail("reset is missing");
    if (needsTolerance && d.timing.toleranceUs <= 0) return fail("tolerance is missing");
    if (f.zero.empty() != f.one.empty()) return fail("symbol_zero and symbol_one go together");
    f.minBits = std::max(f.minBits, f.match.size());
    if (f.minBits) f.minRepeats = std::max(f.minRepeats, 1u);

    d.name = f.name;
    d.fields = "model,count,num_rows,rows,codes,len,data";
    for (const Getter& g : f.getters) d.fields += "," + g.name;
    d.decode = [flex](BitRows& rows, const RecordSink& sink) { return decodeFlex(*flex, rows, sink); };
    out = std::move(d);
    return true;
}

}  // namespace dect2::subghz
