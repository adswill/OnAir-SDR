// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/atsc3/atsc3_esg.h"
#include "dect2/common/inflate.h"
#include "dect2/common/xmlmini.h"
#include "dect2/tv/epg.h"
#include <algorithm>
#include <cctype>
#include <cstdlib>

namespace dect2 {
namespace atsc3 {
namespace {

constexpr size_t kMaxObject = 16u << 20;
constexpr int64_t kNtpToUnix = 2208988800LL;
constexpr size_t kMaxDescriptors = 256;

uint32_t be(const uint8_t* p, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) v = v << 8 | p[i];
    return v;
}

// 32-bit NTP seconds to Unix time; values with the top bit clear are in the era that starts in 2036.
int64_t unixTime(const std::string& ntp) {
    const uint64_t v = std::strtoull(ntp.c_str(), nullptr, 10);
    if (!v || v > 0xFFFFFFFFull) return 0;
    return (int64_t)(v < 0x80000000ull ? v + (1ull << 32) : v) - kNtpToUnix;
}

std::shared_ptr<XmlNode> deep(const std::shared_ptr<XmlNode>& n, const char* name, int level = 0) {
    if (n->local() == name) return n;
    if (level < 8)
        for (const auto& c : n->children)
            if (auto r = deep(c, name, level + 1)) return r;
    return nullptr;
}

// A localisable string: the element's content, or its text attribute.
std::string textOf(const std::shared_ptr<XmlNode>& n) {
    if (!n) return std::string();
    const std::string a = n->attr("text");
    const std::string& s = a.empty() ? n->text : a;
    const size_t from = s.find_first_not_of(" \t\r\n");
    return from == std::string::npos ? std::string() : s.substr(from, s.find_last_not_of(" \t\r\n") - from + 1);
}

int number(const std::shared_ptr<XmlNode>& root, const char* name) {
    const auto n = deep(root, name);
    return n ? std::atoi(textOf(n).c_str()) : 0;
}

bool newer(uint32_t a, uint32_t b) { return (int32_t)(a - b) > 0; }   // versions wrap

// A language tag of xml:lang ("es", "es-MX", "spa") as the key the guide's preferred language is held in.
std::string languageKey(const std::string& tag) {
    static const char* const kTwo[][2] = {
        {"ar", "ara"}, {"bg", "bul"}, {"ca", "cat"}, {"cs", "ces"}, {"cy", "cym"}, {"da", "dan"}, {"de", "deu"}, {"el", "ell"}, {"en", "eng"},
        {"es", "spa"}, {"et", "est"}, {"eu", "eus"}, {"fa", "fas"}, {"fi", "fin"}, {"fr", "fra"}, {"ga", "gle"}, {"he", "heb"}, {"hi", "hin"},
        {"hr", "hrv"}, {"hu", "hun"}, {"hy", "hye"}, {"id", "ind"}, {"is", "isl"}, {"it", "ita"}, {"ja", "jpn"}, {"ka", "kat"}, {"ko", "kor"},
        {"lt", "lit"}, {"lv", "lav"}, {"mk", "mkd"}, {"ms", "msa"}, {"nb", "nor"}, {"nl", "nld"}, {"nn", "nor"}, {"no", "nor"}, {"pl", "pol"},
        {"pt", "por"}, {"ro", "ron"}, {"ru", "rus"}, {"sk", "slk"}, {"sl", "slv"}, {"sq", "sqi"}, {"sr", "srp"}, {"sv", "swe"}, {"th", "tha"},
        {"tl", "tgl"}, {"tr", "tur"}, {"uk", "ukr"}, {"ur", "urd"}, {"vi", "vie"}, {"zh", "zho"}};
    std::string primary = tag.substr(0, tag.find_first_of("-_"));
    for (char& c : primary) c = (char)std::tolower((unsigned char)c);
    for (const auto& t : kTwo)
        if (primary == t[0]) return t[1];
    return epgLanguageKey(primary);
}

}  // namespace

bool parseSgdu(const uint8_t* data, size_t size, std::vector<SgFragment>& out) {
    out.clear();
    if (size < 9) return false;
    const uint32_t extension = be(data, 4);
    const size_t count = be(data + 6, 3);
    if (count > (size - 9) / 12) return false;
    const size_t payload = 9 + 12 * count;
    if (extension > size - payload) return false;
    const size_t end = extension ? extension : size - payload;   // offsets count from the start of the payload
    for (size_t i = 0; i < count; i++) {
        const uint8_t* e = data + 9 + 12 * i;
        const size_t from = be(e + 8, 4);
        const size_t to = i + 1 < count ? be(e + 20, 4) : end;
        if (from >= to || to > end) { out.clear(); return false; }
        const uint8_t* body = data + payload + from;
        const size_t len = to - from;
        SgFragment f;
        f.transportId = be(e, 4);
        f.version = be(e + 4, 4);
        f.encoding = body[0];
        if (f.encoding == 0) {
            if (len < 2) { out.clear(); return false; }
            f.type = body[1];
            f.xml.assign((const char*)body + 2, len - 2);
        } else {
            f.xml.assign((const char*)body + 1, len - 1);
        }
        out.push_back(std::move(f));
    }
    return true;
}

bool EsgStore::takeFragment(const SgFragment& f) {
    if (f.encoding != 0) return false;
    const auto root = parseXml(f.xml);
    if (!root) return false;
    const std::string id = root->attr("id"), kind = root->local();
    if (id.empty()) return false;
    const bool full = channels_.size() + programmes_.size() + listings_.size() >= kMaxFragments;
    const Version version{f.version, (uint32_t)std::strtoul(root->attr("version", "0").c_str(), nullptr, 10)};
    auto wanted = [&](const auto& map) {
        const auto it = map.find(id);
        if (it == map.end()) return !full;
        const Version& held = it->second.version;
        return version.unit == held.unit ? newer(version.xml, held.xml) : newer(version.unit, held.unit);
    };
    if (kind == "Service") {
        if (!wanted(channels_)) return false;
        Channel c;
        c.version = version;
        c.globalId = root->attr("globalServiceID");
        c.major = number(root, "MajorChannelNum");   // in the ATSC extension of the fragment
        c.minor = number(root, "MinorChannelNum");
        channels_[id] = std::move(c);
    } else if (kind == "Content") {
        if (!wanted(programmes_)) return false;
        Programme p;
        p.version = version;
        for (const auto& n : root->all("Name")) p.titles.push_back({n->attr("lang"), textOf(n)});
        for (const auto& n : root->all("Description")) p.texts.push_back({n->attr("lang"), textOf(n)});
        programmes_[id] = std::move(p);
    } else if (kind == "Schedule") {
        if (!wanted(listings_)) return false;
        Listing l;
        l.version = version;
        if (const auto s = root->first("ServiceReference")) l.channelId = s->attr("idRef");
        for (const auto& ref : root->all("ContentReference"))
            for (const auto& w : ref->all("PresentationWindow")) {
                Airing a{ref->attr("idRef"), unixTime(w->attr("startTime")), unixTime(w->attr("endTime"))};
                if (a.start && a.end > a.start && a.end - a.start <= 7 * 86400 && l.airings.size() < kMaxFragments) l.airings.push_back(std::move(a));
            }
        listings_[id] = std::move(l);
    } else {
        return false;
    }
    return true;
}

size_t EsgStore::pushObject(const std::vector<uint8_t>& data) {
    std::vector<uint8_t> plain;
    const bool zipped = data.size() > 2 && data[0] == 0x1F && data[1] == 0x8B;
    if (zipped && !gunzip(data.data(), data.size(), plain, kMaxObject)) return 0;
    const std::vector<uint8_t>& d = zipped ? plain : data;
    if (d.empty() || d.size() > kMaxObject) return 0;

    size_t at = d.size() >= 3 && d[0] == 0xEF && d[1] == 0xBB && d[2] == 0xBF ? 3 : 0;
    while (at < d.size() && (d[at] == ' ' || d[at] == '\t' || d[at] == '\r' || d[at] == '\n')) at++;
    if (at < d.size() && d[at] == '<') {   // XML: only a delivery descriptor is of interest
        const auto root = parseXml(std::string(d.begin() + (long)at, d.end()));
        if (!root || root->local() != "ServiceGuideDeliveryDescriptor") return 0;
        std::vector<std::string> ids;
        for (const auto& entry : root->all("DescriptorEntry"))
            for (const auto& unit : entry->all("ServiceGuideDeliveryUnit"))
                for (const auto& f : unit->all("Fragment")) {
                    const int encoding = std::atoi(f->attr("fragmentEncoding", "0").c_str()), type = std::atoi(f->attr("fragmentType").c_str());
                    if (encoding == 0 && type >= 1 && type <= 3 && ids.size() < kMaxFragments) ids.push_back(f->attr("id"));
                }
        std::lock_guard<std::mutex> lk(mu_);
        const std::string id = root->attr("id");
        if (listed_.count(id) || listed_.size() < kMaxDescriptors) listed_[id] = std::move(ids);
        return 0;
    }

    std::vector<SgFragment> fragments;
    if (!parseSgdu(d.data(), d.size(), fragments)) return 0;
    std::lock_guard<std::mutex> lk(mu_);
    size_t taken = 0;
    for (const SgFragment& f : fragments) taken += takeFragment(f);
    return taken;
}

std::map<int, std::vector<EpgEvent>> EsgStore::events(const std::vector<SltService>& slt) const {
    std::lock_guard<std::mutex> lk(mu_);
    std::map<int, std::vector<EpgEvent>> out;
    const std::string want = epgPreferredLanguage();
    auto pick = [&want](const std::vector<Localised>& all) {
        if (!want.empty())
            for (const Localised& l : all)
                if (languageKey(l.lang) == want) return l;
        return all.empty() ? Localised() : all.front();
    };
    for (const auto& l : listings_) {
        const auto c = channels_.find(l.second.channelId);
        if (c == channels_.end()) continue;
        const SltService* match = nullptr;
        for (const SltService& s : slt)
            if (!c->second.globalId.empty() && s.globalId == c->second.globalId) { match = &s; break; }
        if (!match && c->second.major)
            for (const SltService& s : slt)
                if (s.majorChannel == c->second.major && s.minorChannel == c->second.minor) { match = &s; break; }
        if (!match) continue;
        for (const Airing& a : l.second.airings) {
            const auto p = programmes_.find(a.programmeId);
            if (p == programmes_.end()) continue;
            EpgEvent e;
            uint32_t hash = 2166136261u;   // FNV-1a: an id that stays the same between receptions
            for (unsigned char ch : a.programmeId + "@" + std::to_string(a.start)) hash = (hash ^ ch) * 16777619u;
            e.eventId = (int)(hash & 0x7FFFFFFF);
            e.start = a.start;
            e.duration = (int)(a.end - a.start);
            const Localised title = pick(p->second.titles);
            e.title = title.value;
            e.text = pick(p->second.texts).value;
            e.lang = title.lang;
            out[match->serviceId].push_back(std::move(e));
        }
    }
    for (auto& s : out) {
        auto& v = s.second;
        std::sort(v.begin(), v.end(), [](const EpgEvent& a, const EpgEvent& b) { return a.start != b.start ? a.start < b.start : a.eventId < b.eventId; });
        v.erase(std::unique(v.begin(), v.end(), [](const EpgEvent& a, const EpgEvent& b) { return a.start == b.start && a.eventId == b.eventId; }), v.end());
    }
    return out;
}

bool EsgStore::complete() const {
    std::lock_guard<std::mutex> lk(mu_);
    if (listed_.empty()) return false;
    for (const auto& d : listed_)
        for (const std::string& id : d.second)
            if (!channels_.count(id) && !programmes_.count(id) && !listings_.count(id)) return false;
    return true;
}

size_t EsgStore::fragments() const {
    std::lock_guard<std::mutex> lk(mu_);
    return channels_.size() + programmes_.size() + listings_.size();
}

void EsgStore::clear() {
    std::lock_guard<std::mutex> lk(mu_);
    channels_.clear();
    programmes_.clear();
    listings_.clear();
    listed_.clear();
}

} // namespace atsc3
} // namespace dect2
