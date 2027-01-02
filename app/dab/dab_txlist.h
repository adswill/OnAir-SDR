// DAB transmitter lists (the Map tab, dab_tii_ui.cpp): one transmitter per line, found by (ensemble id, TII MainId, SubId).
//   eid,main,sub,lat,lon,site,power_kw,channel_mhz[,anything else]      eid in hex, a line starting with # is a comment, a TSV works too
// The format is described in docs/dab-transmitters.md. Pure functions, no UI (tests/app/test_dab_txlist.cpp).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <utility>
#include <sstream>
#include <string>
#include <vector>

namespace dabtx {

struct Row { int eid = 0, mainId = 0, subId = 0; double lat = 0, lon = 0, powerKw = 0, channelMhz = 0; std::string site; };

inline uint64_t key(int eid, int mainId, int subId) { return ((uint64_t)(eid & 0xFFFF) << 16) | ((uint64_t)(mainId & 0xFF) << 8) | (uint64_t)(subId & 0xFF); }

// commas (or tabs, when the line has one); a field in double quotes may hold the separator; spaces around a field are dropped
inline std::vector<std::string> splitCsv(const std::string& line) {
    std::vector<std::string> f;
    const char sep = line.find('\t') != std::string::npos ? '\t' : ',';
    std::string cur;
    bool q = false;
    for (char c : line) {
        if (c == '"') q = !q;
        else if (c == sep && !q) { f.push_back(cur); cur.clear(); }
        else cur += c;
    }
    f.push_back(cur);
    for (auto& s : f) { while (!s.empty() && (s.back() == ' ' || s.back() == '\r')) s.pop_back(); while (!s.empty() && s.front() == ' ') s.erase(0, 1); }
    return f;
}

enum class Line { Skip, Bad, NoPosition, Ok };   // Skip: empty, a comment or the header

// One line of a list. NoPosition: the ids are fine but latitude or longitude is missing (a row of an export or a submission still to fill in).
inline Line parse(const std::string& line, Row& r) {
    if (line.size() >= 3 && line.compare(0, 3, "\xEF\xBB\xBF") == 0) return parse(line.substr(3), r);   // the byte order mark a spreadsheet writes
    size_t b = 0;
    while (b < line.size() && (line[b] == ' ' || line[b] == '\t' || line[b] == '\r')) b++;
    if (b == line.size() || line[b] == '#') return Line::Skip;
    const auto f = splitCsv(line);
    if (!f.empty() && (f[0] == "eid" || f[0] == "EId")) return Line::Skip;
    if (f.size() < 5) return Line::Bad;
    char* e = nullptr;
    const long eid = std::strtol(f[0].c_str(), &e, 16);
    if (f[0].empty() || *e || eid < 0 || eid > 0xFFFF) return Line::Bad;
    char* em = nullptr; char* es = nullptr;
    const long m = std::strtol(f[1].c_str(), &em, 10), sb = std::strtol(f[2].c_str(), &es, 10);
    if (f[1].empty() || f[2].empty() || *em || *es || m < 0 || m > 69 || sb < 0 || sb > 23) return Line::Bad;
    r = Row();
    r.eid = (int)eid; r.mainId = (int)m; r.subId = (int)sb;
    if (f.size() > 5) r.site = f[5];
    if (f.size() > 6) r.powerKw = std::atof(f[6].c_str());
    if (f.size() > 7) r.channelMhz = std::atof(f[7].c_str());
    if (f[3].empty() || f[4].empty()) return Line::NoPosition;
    char* ea = nullptr; char* eo = nullptr;
    r.lat = std::strtod(f[3].c_str(), &ea); r.lon = std::strtod(f[4].c_str(), &eo);
    if (*ea || *eo || !std::isfinite(r.lat) || !std::isfinite(r.lon) || std::fabs(r.lat) > 90 || std::fabs(r.lon) > 180) return Line::Bad;
    return Line::Ok;
}

// a row as a line of the list (the site in quotes when it holds a comma; quotes inside it are dropped)
inline std::string format(const Row& r) {
    std::string site;
    for (char c : r.site) if (c != '"' && c != '\n' && c != '\r') site += c;
    if (site.find(',') != std::string::npos) site = "\"" + site + "\"";
    char b[160];
    snprintf(b, sizeof b, "%04X,%d,%d,%.5f,%.5f,", r.eid & 0xFFFF, r.mainId, r.subId, r.lat, r.lon);
    std::string s = b + site + ",";
    if (r.powerKw > 0) { snprintf(b, sizeof b, "%g", r.powerKw); s += b; }
    s += ",";
    if (r.channelMhz > 0) { snprintf(b, sizeof b, "%.3f", r.channelMhz); s += b; }
    return s;
}

struct MergeStats { int added = 0, replaced = 0, noPosition = 0, bad = 0; };

// The own list after importing another (a friend's export filled in, a regional list): every transmitter of the import with a position goes in;
// one the own list already has is replaced where it stands, the others are added at the end. The own file's other lines, comments and
// transmitters stay as they were. Rows without a position and lines not understood are counted, never written.
inline std::string merge(const std::string& own, const std::string& import, MergeStats& st) {
    st = MergeStats();
    std::vector<Row> rows;
    std::map<uint64_t, size_t> at;   // key -> index in rows (the last one wins inside the import)
    {
        std::istringstream in(import);
        std::string line;
        while (std::getline(in, line)) {
            Row r;
            const Line t = parse(line, r);
            if (t == Line::Bad) st.bad++;
            else if (t == Line::NoPosition) st.noPosition++;
            else if (t == Line::Ok) {
                const uint64_t k = key(r.eid, r.mainId, r.subId);
                auto it = at.find(k);
                if (it != at.end()) rows[it->second] = r;
                else { at[k] = rows.size(); rows.push_back(r); }
            }
        }
    }
    std::vector<bool> used(rows.size(), false);
    std::string out;
    bool header = false;
    {
        std::istringstream in(own);
        std::string line;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            Row r;
            const Line t = parse(line, r);
            if (t == Line::Skip && line.find("eid") != std::string::npos && line.find('#') == std::string::npos) header = true;
            if (t == Line::Ok || t == Line::NoPosition) {
                auto it = at.find(key(r.eid, r.mainId, r.subId));
                if (it != at.end() && !used[it->second]) { out += format(rows[it->second]) + "\n"; used[it->second] = true; st.replaced++; continue; }
                if (it != at.end()) continue;   // a second line for the same transmitter in the own file: the imported one stands already
            }
            out += line + "\n";
        }
    }
    if (!header) out = "eid,main,sub,lat,lon,site,power_kw,channel_mhz\n" + out;
    for (size_t i = 0; i < rows.size(); i++) if (!used[i]) { out += format(rows[i]) + "\n"; st.added++; }
    return out;
}

// ---- where a heard transmitter stands, from every source (the Map tab: dab_tii_ui.cpp)
// Own: the user's file; Shared: OnAir-channels; External: qt-dab's list; Air: the ensemble's FIG 0/22 position of this sub identifier;
// AirMain: only its main identifier's FIG 0/22 reference point is known (approximate)
enum class Src { Own, Shared, External, Air, AirMain };
struct Site { double lat = 0, lon = 0, powerKw = 0, channelMhz = 0; std::string name; Src src = Src::Shared; int mainRef = 0; };

// The lists (own, shared and qt-dab's, merged with the strongest winning) first, then the ensemble's own FIG 0/22 positions: the sub
// identifier's, else its main identifier's reference point (key with SubId 0). Null when nothing knows it. Keys: key(eid, main, sub).
inline const Site* resolve(const std::map<uint64_t, Site>& lists, const std::map<uint64_t, Site>& air, int eid, int mainId, int subId) {
    auto it = lists.find(key(eid, mainId, subId));
    if (it != lists.end()) return &it->second;
    auto b = air.find(key(eid, mainId, subId));
    if (b == air.end()) b = air.find(key(eid, mainId, 0));
    return b != air.end() ? &b->second : nullptr;
}

// ---- qt-dab's transmitter list (the .txdata.tii file in the home folder; helpers/tiiFile.zip of the qt-dab repository unzips to it).
// The data comes from FMLIST, which allows it for personal use only: OnAir reads a copy the user has, in place, and never ships, merges into
// the own file, exports or submits it. The format (qt-dab sources/support/tii-reader.cpp, GPL-2.0-or-later; read here, not copied): the first
// byte is a key; every other byte up to a newline is the text byte minus the key (XOR 0xAA when the key is 0xAA). A line has 15 or more
// fields, each ended by ';':
//   0 -, 1 country, 2 channel, 3 ensemble, 4 EId (hex), 5 TII (MainId * 100 + SubId), 6 site, 7 latitude, 8 longitude, 9 altitude,
//   10 height, 11 polarisation, 12 frequency, 13 power, 14 direction
// A plain-text file with the same lines (no key byte) is read as well. Rows with MainId or SubId 0, no ensemble, or no position are skipped
// (qt-dab skips the same ones but the position).
struct QtDabStats { int rows = 0, skipped = 0; bool scrambled = false; };

inline std::vector<std::string> splitSemi(const std::string& line) {
    std::vector<std::string> f;
    std::string cur;
    for (char c : line) { if (c == ';') { f.push_back(cur); cur.clear(); } else if (c != '\r') cur += c; }
    for (auto& x : f) { while (!x.empty() && x.back() == ' ') x.pop_back(); while (!x.empty() && x.front() == ' ') x.erase(0, 1); }
    return f;   // the text after the last ';' is not a field (qt-dab counts separators)
}

inline bool qtDabRow(const std::string& line, Row& r) {
    const auto f = splitSemi(line);
    if (f.size() < 15) return false;
    char* e = nullptr;
    const long eid = std::strtol(f[4].c_str(), &e, 16);
    if (f[4].empty() || *e || eid <= 0 || eid > 0xFFFF) return false;
    char* et = nullptr;
    const long tii = std::strtol(f[5].c_str(), &et, 10);
    if (f[5].empty() || *et || tii < 0) return false;
    const int m = (int)(tii / 100), sb = (int)(tii % 100);
    if (m < 1 || m > 69 || sb < 1 || sb > 23 || f[3].empty()) return false;
    char* ea = nullptr; char* eo = nullptr;
    const double la = std::strtod(f[7].c_str(), &ea), lo = std::strtod(f[8].c_str(), &eo);
    if (f[7].empty() || f[8].empty() || *ea || *eo || !std::isfinite(la) || !std::isfinite(lo) || std::fabs(la) > 90 || std::fabs(lo) > 180 ||
        (std::fabs(la) < 1e-9 && std::fabs(lo) < 1e-9)) return false;
    r = Row();
    r.eid = (int)eid; r.mainId = m; r.subId = sb; r.lat = la; r.lon = lo; r.site = f[6];
    const double mhz = std::atof(f[12].c_str());
    if (mhz > 170 && mhz < 250) r.channelMhz = mhz;   // Band III; anything else is not a DAB frequency in MHz
    return true;
}

// the lines of a qt-dab list (bytes as read from the file); false when the file is not one
inline bool readQtDab(const std::string& bytes, std::vector<Row>& out, QtDabStats& st) {
    st = QtDabStats();
    out.clear();
    auto rows = [&](const std::string& text) {
        std::vector<Row> v; int bad = 0, ok = 0;
        std::istringstream in(text);
        std::string line;
        while (std::getline(in, line)) {
            if (line.find(';') == std::string::npos) continue;
            Row r;
            if (qtDabRow(line, r)) { v.push_back(r); ok++; } else bad++;
        }
        return std::make_pair(v, std::make_pair(ok, bad));
    };
    if (bytes.size() >= 2) {   // the scrambled file: the key, then the text
        const unsigned char key = (unsigned char)bytes[0];
        std::string t;
        t.reserve(bytes.size());
        for (size_t i = 1; i < bytes.size(); i++) {
            const unsigned char c = (unsigned char)bytes[i];
            if (c == '\n') t += '\n';
            else t += (char)(key == 0xAA ? (c ^ 0xAA) : (unsigned char)(c - key));
        }
        auto a = rows(t);
        if (a.second.first > 0) { out = a.first; st.rows = a.second.first; st.skipped = a.second.second; st.scrambled = true; return true; }
    }
    auto b = rows(bytes);
    if (b.second.first > 0) { out = b.first; st.rows = b.second.first; st.skipped = b.second.second; return true; }
    return false;
}

// ---- grouping co-located transmitters on the DAB Map tab (#1072) ----
// A broadcast tower commonly carries several DAB ensembles on different frequencies at the same (or nearly identical) coordinates.
// Grouping co-located pins prevents labels from printing on top of each other and lets hover/click list every channel at that site.
struct MapPin {
    size_t rowIndex = 0;
    double lat = 0, lon = 0, mhz = 0;
    float levelDb = 0;
    bool live = false, approx = false;
    bool namedSite = false;
    std::string labelName;
};

struct MapCluster {
    double lat = 0, lon = 0;
    float maxLevelDb = -1e9f;
    float primaryLevelDb = -1e9f;
    bool anyLive = false, approx = true;   // precision belongs to the displayed position
    bool namedSite = false;
    size_t primaryRow = 0, positionRow = 0;
    std::string labelName;
    std::vector<size_t> channels;   // one representative per frequency for the picker
    std::vector<size_t> rows;   // indices into the caller's row list, sorted by frequency, live first, then by signal level
};

inline long long freqKeyKhz(double mhz) { return std::llround(mhz * 1000.0); }

inline std::vector<MapCluster> clusterMapPins(const std::vector<MapPin>& pins, double epsDeg = 0.001) {
    std::vector<MapCluster> out;
    struct Member { const MapPin* pin; long long khz; };
    std::vector<std::vector<Member>> members;
    for (const MapPin& p : pins) {
        size_t hit = out.size();
        for (size_t i = 0; i < out.size(); i++) {
            if (std::fabs(out[i].lat - p.lat) <= epsDeg && std::fabs(out[i].lon - p.lon) <= epsDeg) {
                hit = i;
                break;
            }
        }
        const long long khz = freqKeyKhz(p.mhz);
        if (hit == out.size()) {
            MapCluster c;
            c.lat = p.lat; c.lon = p.lon; c.maxLevelDb = p.levelDb; c.primaryLevelDb = p.levelDb;
            c.anyLive = p.live;
            c.primaryRow = p.rowIndex;
            out.push_back(std::move(c));
            members.push_back({{&p, khz}});
        } else {
            MapCluster& c = out[hit];
            const bool better = (p.live != c.anyLive) ? p.live : (p.levelDb > c.primaryLevelDb);
            if (p.live) c.anyLive = true;
            if (p.levelDb > c.maxLevelDb) c.maxLevelDb = p.levelDb;
            if (better) { c.primaryRow = p.rowIndex; c.primaryLevelDb = p.levelDb; }
            members[hit].push_back({&p, khz});
        }
    }
    for (size_t i = 0; i < out.size(); i++) {
        auto& ms = members[i];
        // Prefer a live position, then an exact one. A historical tower must
        // not turn a live MainId reference into a confirmed reception line.
        const MapPin* pos = ms.front().pin;
        for (const auto& m : ms) {
            if (m.pin->live != out[i].anyLive) continue;
            if (pos->live != m.pin->live || (pos->approx && !m.pin->approx) ||
                (pos->approx == m.pin->approx && m.pin->levelDb > pos->levelDb)) pos = m.pin;
        }
        out[i].approx = pos->approx;
        // A site name belongs to its coordinates, not the grouping anchor.
        const MapPin* label = pos;
        if (!pos->approx && !pos->namedSite) {
            const auto named = std::find_if(ms.begin(), ms.end(), [pos](const Member& m) {
                return m.pin->namedSite && m.pin->lat == pos->lat && m.pin->lon == pos->lon;
            });
            if (named != ms.end()) label = named->pin;
        }
        out[i].namedSite = label->namedSite;
        out[i].labelName = label->labelName;
        if (out[i].labelName.empty()) {
            const auto other = std::find_if(ms.begin(), ms.end(), [pos](const Member& m) {
                return m.pin->live == pos->live && !m.pin->namedSite && !m.pin->labelName.empty();
            });
            if (other != ms.end()) out[i].labelName = other->pin->labelName;
        }
        out[i].lat = pos->lat;
        out[i].lon = pos->lon;
        out[i].positionRow = pos->rowIndex;
        std::sort(ms.begin(), ms.end(), [](const Member& a, const Member& b) {
            if (a.khz != b.khz) return a.khz < b.khz;
            if (a.pin->live != b.pin->live) return a.pin->live;
            if (a.pin->levelDb != b.pin->levelDb) return a.pin->levelDb > b.pin->levelDb;
            return a.pin->rowIndex < b.pin->rowIndex;
        });
        out[i].rows.reserve(ms.size());
        long long lastKhz = 0;
        for (const Member& m : ms) {
            out[i].rows.push_back(m.pin->rowIndex);
            if (out[i].channels.empty() || m.khz != lastKhz) out[i].channels.push_back(m.pin->rowIndex);
            lastKhz = m.khz;
        }
    }
    return out;
}

} // namespace dabtx
