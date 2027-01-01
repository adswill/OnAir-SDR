// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM data services: packet reassembly -> MSC data groups -> MOT objects (slide show, broadcast website, EPG) and TPEG frames, see drm_data.h.
#include "dect2/drm/drm_data.h"
#include "dect2/dab/dab.h"
#include "dect2/dab/dab_pad.h"
#include "dect2/drm/drm_proto.h"
#include "dect2/common/diag.h"
#include <atomic>
#include <mutex>
#include <set>
#include <algorithm>
#include <cctype>
#include <cstdio>

namespace dect2 {

// The application names, the text helpers and the data group payload are drm_proto (Rust).
const char* drmAppName(int domain, int app) {
    static std::mutex mu;
    static std::set<std::string> names;   // a stable pointer for each distinct name
    const std::string s = drmp::appName(domain, app);
    std::lock_guard<std::mutex> lk(mu);
    return names.insert(s).first->c_str();
}

namespace {
const size_t kMaxObjects = 96;

// Revisions must also change across retunes and replacement of a service.
uint64_t nextWebRevision() {
    static std::atomic<uint64_t> next{1};
    return next.fetch_add(1, std::memory_order_relaxed);
}

std::string displayText(const std::vector<uint8_t>& b) { return drmp::displayText(b.data(), b.size()); }

bool looksText(const std::vector<uint8_t>& b) { return drmp::looksText(b.data(), b.size()); }

bool endsWith(const std::string& s, const char* e) {
    const std::string x(e);
    if (s.size() < x.size()) return false;
    for (size_t i = 0; i < x.size(); i++) if (std::tolower((unsigned char)s[s.size() - x.size() + i]) != x[i]) return false;
    return true;
}

bool eqNoCase(const std::string& s, const char* e) {
    const std::string x(e);
    if (s.size() != x.size()) return false;
    for (size_t i = 0; i < x.size(); i++) if (std::tolower((unsigned char)s[i]) != x[i]) return false;
    return true;
}

bool isHtmlName(const std::string& name) { return endsWith(name, ".html") || endsWith(name, ".htm"); }

bool isHomeHtmlName(const std::string& name) { return eqNoCase(name, "index.html") || eqNoCase(name, "index.htm"); }

bool isValidWebPath(const std::string& name) {
    if (name.empty() || name.size() > 512) return false;
    for (size_t i = 0; i < name.size(); ++i) {
        const unsigned char c = (unsigned char)name[i];
        if (c < 0x20 || c == 0x7F) return false;
        if (c == 0xC2 && i + 1 < name.size()) {
            const unsigned char c1 = (unsigned char)name[i + 1];
            if (c1 >= 0x80 && c1 <= 0x9F) return false;
        }
        if (c == '\\' || c == ':' || c == '?' || c == '#' || c == '%') return false;
    }
    size_t pos = 0;
    while (pos <= name.size()) {
        const size_t slash = name.find('/', pos);
        const size_t segLen = (slash == std::string::npos ? name.size() : slash) - pos;
        if (segLen == 0) return false;
        if (segLen == 1 && name[pos] == '.') return false;
        if (segLen == 2 && name[pos] == '.' && name[pos + 1] == '.') return false;
        if (slash == std::string::npos) break;
        pos = slash + 1;
    }
    return true;
}

bool isValidUtf8(const uint8_t* s, size_t n) {
    size_t i = 0;
    while (i < n) {
        const uint8_t c = s[i];
        size_t need = 0;
        if (c < 0x80) need = 1;
        else if (c >= 0xC2 && c <= 0xDF) need = 2;
        else if (c >= 0xE0 && c <= 0xEF) need = 3;
        else if (c >= 0xF0 && c <= 0xF4) need = 4;
        else return false;
        if (i + need > n) return false;
        for (size_t j = 1; j < need; ++j) if ((s[i + j] & 0xC0) != 0x80) return false;
        if (need == 3) {
            const uint8_t b1 = s[i + 1];
            if ((c == 0xE0 && b1 < 0xA0) || (c == 0xED && b1 >= 0xA0)) return false;
        } else if (need == 4) {
            const uint8_t b1 = s[i + 1];
            if ((c == 0xF0 && b1 < 0x90) || (c == 0xF4 && b1 >= 0x90)) return false;
        }
        i += need;
    }
    return true;
}

std::string normalizeWebHtml(const uint8_t* data, size_t len) {
    constexpr size_t kMaxInput = 1u << 20;
    size_t n = std::min(len, kMaxInput);
    size_t start = 0;
    if (n >= 3 && data[0] == 0xEF && data[1] == 0xBB && data[2] == 0xBF) start = 3;
    const uint8_t* src = data + start;
    const size_t srcLen = n - start;
    const bool utf8 = isValidUtf8(src, srcLen);
    std::string out;
    out.reserve(utf8 ? srcLen : srcLen + srcLen / 8);
    for (size_t i = 0; i < srcLen; ++i) {
        const uint8_t c = src[i];
        if (c == '\r') continue;
        if (c < 0x20 && c != '\n' && c != '\t') { out.push_back(' '); continue; }
        if (c >= 0x80 && !utf8) {
            out.push_back((char)(0xC0 | (c >> 6)));
            out.push_back((char)(0x80 | (c & 0x3F)));
            continue;
        }
        out.push_back((char)c);
    }
    return out;
}

uint64_t fnv(const std::vector<uint8_t>& b) {
    uint64_t h = 1469598103934665603ull;
    for (uint8_t c : b) h = (h ^ c) * 1099511628211ull;
    return h | 1;
}

// The payload of an MSC data group (EN 300 401 clause 5.3.3.1): after the headers, before the CRC; nullptr when the group is damaged
const uint8_t* groupPayload(const uint8_t* d, size_t n, size_t& len) {
    size_t off = 0;
    if (!drmp::groupPayload(d, n, off, len)) return nullptr;
    return d + off;
}
} // namespace

DrmDataService::DrmDataService() : mot_(24, 1u << 20) {
    mot_.setSink([this](const MotObject& m) { motObject(m); });
}

void DrmDataService::configure(const drm::SdcApp& a) {
    const int app = a.dabUserApp();
    if (view_.seq && view_.shortId == a.shortId && view_.streamId == a.streamId &&
        view_.packetId == a.packetId && view_.packet == a.packet && view_.dataUnit == a.dataUnit &&
        view_.packetLen == a.packetLen && view_.domain == a.domain && view_.userApp == app) return;
    const uint64_t seq = view_.seq + 1;
    view_ = DrmDataView();
    view_.seq = seq;
    mot_.reset();
    if (a.domain == drm::kAppDomainDab && app == 0x007) spi_ = std::make_unique<DabSpiDecoder>(true);
    else spi_.reset();
    demux_ = DrmPacketDemux();
    nextOrder_ = 1; slideHash_ = 0; fresh_.clear();
    DrmDataView& v = view_;
    v.shortId = a.shortId; v.domain = a.domain; v.userApp = app;
    v.appName = drmAppName(a.domain, app);
    v.packet = a.packet; v.dataUnit = a.dataUnit; v.streamId = a.streamId; v.packetId = a.packetId; v.packetLen = a.packetLen;
    v.journaline = a.domain == drm::kAppDomainDab && app == 0x44A;
    char b[160];
    if (!a.packet) {
        v.modeText = "stream mode data, not decoded";
    } else {
        snprintf(b, sizeof b, "packet mode, %s, packet id %d, %d byte packets", a.dataUnit ? "data units" : "single packets", a.packetId, a.packetLen);
        v.modeText = b;
        if (a.packetLen > 0) demux_.configure(a.packetLen, a.packetId);
    }
    const bool mot = a.domain == drm::kAppDomainDab && (app == 0x002 || app == 0x003 || app == 0x007);
    const bool tpeg = a.domain == drm::kAppDomainDab && app == 0x004;
    v.decoded = a.packet && a.dataUnit && a.packetLen > 0 && (mot || tpeg || v.journaline);
    if (a.packet && !a.dataUnit && (mot || tpeg)) v.modeText += " (single packets: not decoded)";
}

void DrmDataService::feed(const uint8_t* d, size_t n) {
    if (!view_.packet || !view_.dataUnit || view_.packetLen <= 0 || view_.journaline) return;
    const int app = view_.userApp;
    if (view_.domain != drm::kAppDomainDab || (app != 0x002 && app != 0x003 && app != 0x007 && app != 0x004)) return;
    demux_.feed(d, n, [this](const uint8_t* g, size_t m) { unit(g, m); });
    view_.seq++;
}

void DrmDataService::unit(const uint8_t* g, size_t n) {
    view_.unitBytes += n;
    if (view_.userApp == 0x004) {                                // TPEG: transport frames (ISO/TS 18234-2): sync word FF 0F, 16 bit field length, 16 bit header CRC, 8 bit frame type, the service frame
        size_t len = 0;
        const uint8_t* p = groupPayload(g, n, len);
        if (!p) { DIAG_DEBUG_EVERY(808699, 10, "A DRM TPEG data group is damaged (its headers or CRC do not match), so it is dropped."); view_.mot.groupsBad++; return; }
        view_.mot.groups++;
        view_.tpegBytes += len;
        for (size_t i = 0; i + 7 <= len;) {
            if (p[i] != 0xFF || p[i + 1] != 0x0F) { i++; continue; }
            const size_t fl = ((size_t)p[i + 2] << 8) | p[i + 3];
            if (i + 7 + fl > len || fl == 0) { i++; continue; }
            view_.tpegFrames++;
            i += 7 + fl;
        }
        return;
    }
    const auto directories = mot_.stats().directories;
    mot_.dataGroup(g, (int)n);
    if (view_.userApp == 0x003 && mot_.stats().directories != directories) {
        auto& site = view_.website;
        const size_t count = site.files.size();
        std::erase_if(site.files, [&](const DrmWebFile& file) { return !mot_.receivedInDirectory(file.tid); });
        if (site.files.size() != count || site.expected != mot_.directory().size()) {
            site.expected = mot_.directory().size();
            site.revision = nextWebRevision();
        }
    }
}

bool DrmWebsite::hasHtmlPage() const {
    return std::any_of(files.begin(), files.end(), [](const DrmWebFile& f) {
        return isValidWebPath(f.name) && isHtmlName(f.name);
    });
}

namespace {
std::string decodeHtmlEntities(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    for (size_t i = 0; i < in.size();) {
        if (in[i] == '&') {
            if (in.compare(i, 5, "&amp;") == 0) { out.push_back('&'); i += 5; continue; }
            if (in.compare(i, 6, "&nbsp;") == 0) { out.push_back(' '); i += 6; continue; }
            if (in.compare(i, 4, "&lt;") == 0) { out.push_back('<'); i += 4; continue; }
            if (in.compare(i, 4, "&gt;") == 0) { out.push_back('>'); i += 4; continue; }
            if (in.compare(i, 6, "&quot;") == 0) { out.push_back('"'); i += 6; continue; }
            if (in.compare(i, 5, "&#39;") == 0 || in.compare(i, 6, "&apos;") == 0) {
                out.push_back('\'');
                i += (in[i + 1] == '#') ? 5 : 6;
                continue;
            }
        }
        out.push_back(in[i++]);
    }
    return out;
}

std::string extractHtmlAttr(const std::string& attrs, const char* wantName) {
    const size_t wantLen = std::char_traits<char>::length(wantName);
    size_t i = 0;
    while (i < attrs.size()) {
        while (i < attrs.size() && std::isspace((unsigned char)attrs[i])) ++i;
        if (i >= attrs.size()) break;
        if (attrs[i] == '/') { ++i; continue; }
        const size_t nameStart = i;
        while (i < attrs.size() && !std::isspace((unsigned char)attrs[i]) && attrs[i] != '=' && attrs[i] != '/' && attrs[i] != '>') ++i;
        const size_t nameLen = i - nameStart;
        while (i < attrs.size() && std::isspace((unsigned char)attrs[i])) ++i;
        std::string val;
        if (i < attrs.size() && attrs[i] == '=') {
            ++i;
            while (i < attrs.size() && std::isspace((unsigned char)attrs[i])) ++i;
            if (i < attrs.size() && (attrs[i] == '"' || attrs[i] == '\'')) {
                const char q = attrs[i++];
                const size_t vs = i;
                while (i < attrs.size() && attrs[i] != q) ++i;
                val = attrs.substr(vs, i - vs);
                if (i < attrs.size()) ++i;
            } else {
                const size_t vs = i;
                while (i < attrs.size() && !std::isspace((unsigned char)attrs[i]) && attrs[i] != '>') ++i;
                val = attrs.substr(vs, i - vs);
            }
        }
        if (nameLen == wantLen) {
            bool match = true;
            for (size_t k = 0; k < wantLen; ++k) {
                if (std::tolower((unsigned char)attrs[nameStart + k]) != wantName[k]) { match = false; break; }
            }
            if (match) return decodeHtmlEntities(val);
        }
    }
    return {};
}

std::string resolveWebImagePath(const std::string& basePage, const std::string& rawSrc) {
    const size_t first = rawSrc.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    const size_t last = rawSrc.find_last_not_of(" \t\r\n");
    const size_t trimmedLen = last - first + 1;
    if (trimmedLen > 512) return {};
    std::string s = rawSrc.substr(first, trimmedLen);
    // Strip query / fragment
    const size_t qpos = s.find_first_of("?#");
    if (qpos != std::string::npos) s.resize(qpos);
    if (s.empty()) return {};
    // Reject protocol-relative, schemes, backslashes, or percent-encoding escapes
    if (s.rfind("//", 0) == 0) return {};
    if (s.find(':') != std::string::npos || s.find('\\') != std::string::npos || s.find('%') != std::string::npos) return {};

    std::vector<std::string> segs;
    if (!s.empty() && s[0] == '/') {
        s.erase(s.begin());
    } else if (!basePage.empty()) {
        const size_t slash = basePage.rfind('/');
        if (slash != std::string::npos) {
            const std::string dir = basePage.substr(0, slash);
            size_t pos = 0;
            while (pos < dir.size()) {
                const size_t next = dir.find('/', pos);
                const std::string part = dir.substr(pos, next == std::string::npos ? dir.size() - pos : next - pos);
                if (!part.empty() && part != ".") segs.push_back(part);
                if (next == std::string::npos) break;
                pos = next + 1;
            }
        }
    }

    size_t pos = 0;
    while (pos < s.size()) {
        const size_t next = s.find('/', pos);
        const std::string part = s.substr(pos, next == std::string::npos ? s.size() - pos : next - pos);
        if (part.empty() || part == ".") {
            // skip
        } else if (part == "..") {
            if (segs.empty()) return {};   // escapes root
            segs.pop_back();
        } else {
            segs.push_back(part);
        }
        if (next == std::string::npos) break;
        pos = next + 1;
    }

    std::string out;
    for (size_t i = 0; i < segs.size(); ++i) {
        if (i) out.push_back('/');
        out += segs[i];
    }
    return isValidWebPath(out) ? out : std::string();
}

std::vector<DrmWebBlock> parseWebPage(const uint8_t* data, size_t len, const std::string& basePage, bool wantImages) {
    std::vector<DrmWebBlock> blocks;
    if (!data || len == 0) return blocks;
    constexpr size_t kMaxOutput = 256u << 10;
    constexpr size_t kMaxImages = 32;
    const std::string html = normalizeWebHtml(data, len);
    std::string out, hidden;
    size_t totalText = 0;
    size_t imageCount = 0;
    bool inHead = false;
    bool space = false;
    auto flushText = [&]() {
        // Trim leading/trailing blank lines around an image block
        size_t a = 0, b = out.size();
        while (a < b && (out[a] == '\n' || out[a] == ' ')) ++a;
        while (b > a && (out[b - 1] == '\n' || out[b - 1] == ' ')) --b;
        if (a < b) blocks.push_back({DrmWebBlock::Text, out.substr(a, b - a), {}});
        out.clear();
        space = false;
    };
    auto appendChar = [&](char c) {
        if (totalText < kMaxOutput) { out.push_back(c); ++totalText; }
    };
    auto emitNewline = [&]() {
        if (!out.empty() && out.back() != '\n') appendChar('\n');
        space = false;
    };
    for (size_t i = 0; i < html.size() && totalText < kMaxOutput;) {
        if (!hidden.empty()) {
            const size_t lt = html.find('<', i);
            if (lt == std::string::npos) break;
            const size_t namePos = lt + 1;
            const size_t nameEnd = namePos + hidden.size();
            if (nameEnd <= html.size()) {
                bool match = true;
                for (size_t k = 0; k < hidden.size(); ++k) {
                    if (std::tolower((unsigned char)html[namePos + k]) != hidden[k]) { match = false; break; }
                }
                if (match && (nameEnd == html.size() || html[nameEnd] == '>' || html[nameEnd] == '/' ||
                              html[nameEnd] == ' ' || html[nameEnd] == '\t' || html[nameEnd] == '\r' || html[nameEnd] == '\n')) {
                    const size_t gt = html.find('>', nameEnd);
                    i = gt == std::string::npos ? html.size() : gt + 1;
                    hidden.clear();
                    continue;
                }
            }
            i = lt + 1;
            continue;
        }
        if (html[i] == '<') {
            if (html.compare(i, 4, "<!--") == 0) {
                const size_t commentEnd = html.find("-->", i + 4);
                i = commentEnd == std::string::npos ? html.size() : commentEnd + 3;
                continue;
            }
            const size_t end = html.find('>', i + 1);
            if (end == std::string::npos) break;
            const std::string inner = html.substr(i + 1, end - i - 1);
            i = end + 1;
            const size_t stop = inner.find_first_of(" \t\r\n");
            std::string tag = stop == std::string::npos ? inner : inner.substr(0, stop);
            std::string attrs = stop == std::string::npos ? std::string() : inner.substr(stop);
            // Handle self-closing tags with no space before '/' (e.g. <img/> or <br/>) while preserving closing tags (</head>).
            if (tag.size() > 1 && tag[0] != '/') {
                const size_t slash = tag.find('/');
                if (slash != std::string::npos) {
                    attrs = tag.substr(slash) + attrs;
                    tag.resize(slash);
                }
            }
            for (char& c : tag) c = (char)std::tolower((unsigned char)c);
            if (tag == "script" || tag == "style") {
                hidden = "/" + tag;
            } else if (tag == "head") {
                inHead = true;
            } else if (tag == "/head" || tag == "body" || tag == "/html") {
                inHead = false;
            } else if (tag == "img") {
                if (wantImages && !inHead && imageCount < kMaxImages) {
                    const std::string src = resolveWebImagePath(basePage, extractHtmlAttr(attrs, "src"));
                    if (!src.empty()) {
                        flushText();
                        std::string alt = extractHtmlAttr(attrs, "alt");
                        if (alt.size() > 256) alt.resize(256);
                        blocks.push_back({DrmWebBlock::Image, std::move(alt), std::move(src)});
                        ++imageCount;
                    }
                }
            } else if (tag == "br" || tag == "li" || tag == "tr" || tag == "div" ||
                       tag == "p" || tag == "nav" || tag == "footer" || tag == "header" ||
                       tag == "main" || tag == "article" || tag == "section" || tag == "table" ||
                       tag == "ul" || tag == "ol" ||
                       tag == "h1" || tag == "h2" || tag == "h3" || tag == "h4" || tag == "h5" || tag == "h6") {
                inHead = false;
                emitNewline();
                if (tag == "li") {
                    for (char c : std::string("\xE2\x80\xA2 ")) appendChar(c);
                }
            } else if (tag == "/td" || tag == "/th" || tag == "/a" || tag == "/span") {
                space = true;
            }
            continue;
        }
        const char ch = html[i++];
        if (inHead) continue;
        if (std::isspace((unsigned char)ch)) { space = true; continue; }
        if (space && !out.empty() && out.back() != '\n') appendChar(' ');
        space = false;
        if (ch == '&') {
            if (html.compare(i, 4, "amp;") == 0) { appendChar('&'); i += 4; continue; }
            if (html.compare(i, 5, "nbsp;") == 0) { appendChar(' '); i += 5; continue; }
            if (html.compare(i, 3, "lt;") == 0) { appendChar('<'); i += 3; continue; }
            if (html.compare(i, 3, "gt;") == 0) { appendChar('>'); i += 3; continue; }
            if (html.compare(i, 5, "quot;") == 0) { appendChar('"'); i += 5; continue; }
        }
        appendChar(ch);
    }
    if (!out.empty()) {
        if (wantImages) flushText();
        else blocks.push_back({DrmWebBlock::Text, std::move(out), {}});
    }
    return blocks;
}
} // namespace

std::string drmWebPageText(const uint8_t* data, size_t len) {
    auto blocks = parseWebPage(data, len, {}, false);
    return blocks.empty() ? std::string() : std::move(blocks.front().text);
}

std::vector<DrmWebBlock> drmWebPageBlocks(const uint8_t* data, size_t len, const std::string& basePage) {
    return parseWebPage(data, len, basePage, true);
}

int drmWebImageSubtype(const std::string& name, const uint8_t* data, size_t len) {
    if (data && len >= 8) {
        if (data[0] == 0x89 && data[1] == 'P' && data[2] == 'N' && data[3] == 'G' &&
            data[4] == 0x0D && data[5] == 0x0A && data[6] == 0x1A && data[7] == 0x0A) return 3;
        if (data[0] == 0xFF && data[1] == 0xD8) return 1;
        if (data[0] == 'G' && data[1] == 'I' && data[2] == 'F' && data[3] == '8' &&
            (data[4] == '7' || data[4] == '9') && data[5] == 'a') return 0;
        if (data[0] == 'B' && data[1] == 'M') return 2;
    }
    if (endsWith(name, ".png")) return 3;
    if (endsWith(name, ".jpg") || endsWith(name, ".jpeg")) return 1;
    if (endsWith(name, ".gif")) return 0;
    if (endsWith(name, ".bmp")) return 2;
    return -1;
}

void DrmDataService::webFile(const MotObject& m) {
    if (m.name.empty() || m.name.size() > 512 || m.body.empty()) return;
    auto& site = view_.website;
    auto& files = site.files;
    auto old = std::find_if(files.begin(), files.end(), [&](const DrmWebFile& f) { return f.name == m.name; });
    if (old != files.end() && old->tid == m.tid && *old->bytes == m.body) return;

    // Limit storage even in header mode, where a carousel can keep announcing new names.
    constexpr size_t budget = 4u << 20;
    if (m.body.size() > budget) {
        if (old != files.end()) {
            files.erase(old);
            site.revision = nextWebRevision();
        }
        return;
    }

    // Plan evictions before erasing anything so a non-HTML file that still cannot fit
    // never discards existing stylesheets or images.
    std::vector<bool> drop(files.size(), false);
    size_t keptCount = 0;
    size_t plannedTotal = m.body.size();
    const size_t oldIdx = old != files.end() ? (size_t)(old - files.begin()) : files.size();
    for (size_t i = 0; i < files.size(); ++i) {
        if (i == oldIdx) { drop[i] = true; continue; }
        keptCount++;
        plannedTotal += files[i].bytes->size();
    }

    const bool incomingHtml = isHtmlName(m.name);
    while (keptCount >= kMaxObjects || plannedTotal > budget) {
        size_t victim = files.size();
        for (size_t i = 0; i < files.size(); ++i) {
            if (!drop[i] && !isHtmlName(files[i].name)) { victim = i; break; }
        }
        if (victim == files.size()) {
            if (!incomingHtml) break;
            for (size_t i = 0; i < files.size(); ++i) {
                if (!drop[i] && !isHomeHtmlName(files[i].name)) { victim = i; break; }
            }
            if (victim == files.size()) {
                for (size_t i = 0; i < files.size(); ++i) {
                    if (!drop[i]) { victim = i; break; }
                }
            }
            if (victim == files.size()) break;
        }
        drop[victim] = true;
        keptCount--;
        plannedTotal -= files[victim].bytes->size();
    }

    if (keptCount >= kMaxObjects || plannedTotal > budget) {
        if (old != files.end()) {
            files.erase(old);
            site.revision = nextWebRevision();
        }
        return;
    }

    size_t write = 0;
    for (size_t i = 0; i < files.size(); ++i) {
        if (!drop[i]) {
            if (write != i) files[write] = std::move(files[i]);
            write++;
        }
    }
    files.resize(write);
    files.push_back({m.tid, m.name, std::make_shared<const std::vector<uint8_t>>(m.body)});
    site.revision = nextWebRevision();
}

void DrmDataService::motObject(const MotObject& m) {
    if (view_.userApp == 0x003) webFile(m);
    DrmDataView& v = view_;
    if (spi_) spi_->motObject(m);
    char nb[64];
    DrmObjectInfo o;
    o.tid = m.tid;
    snprintf(nb, sizeof nb, "object %u", (unsigned)m.tid);
    o.name = m.name.empty() ? nb : m.name;
    o.type = motContentTypeName(m.contentType, m.subtype);
    o.size = m.body.size();
    o.received = 1;
    const bool xml = m.body.size() > 5 && std::string((const char*)m.body.data(), 5) == "<?xml";
    o.text = m.contentType == 1 || (m.contentType != 2 && looksText(m.body)) ||
             endsWith(o.name, ".html") || endsWith(o.name, ".htm") || endsWith(o.name, ".txt") || endsWith(o.name, ".css") || endsWith(o.name, ".xml");
    if (o.text) o.content = displayText(m.body);
    if (v.userApp == 0x007) {
        if (xml) o.note = "XML in the clear";
        else if (!m.body.empty()) o.note = m.contentType == 7 ? "binary SPI" : "binary coded, not decoded";
    }
    if (v.userApp == 0x002 || m.contentType == 2) {
        if (!m.category.empty()) o.note += (o.note.empty() ? "" : ", ") + std::string("category ") + m.category;
        if (m.hasTrigger) o.note += (o.note.empty() ? "" : ", ") + std::string("trigger ") + motTimeText(m.trigger);
    }
    // the same name again is the carousel round: count it, replace the content when it changed
    for (DrmObjectInfo& e : v.objects) {
        if (e.name == o.name && e.type == o.type) {
            e.received++; e.tid = o.tid;
            if (e.size != o.size || e.content != o.content) { e.size = o.size; e.content = o.content; e.note = o.note; e.order = nextOrder_++; }
            goto picture;
        }
    }
    o.order = nextOrder_++;
    if (v.objects.size() >= kMaxObjects) v.objects.erase(v.objects.begin());
    v.objects.push_back(std::move(o));
picture:
    if (m.contentType == 2 && (v.userApp == 0x002 || v.userApp == 0x003)) {
        const uint64_t h = fnv(m.body) ^ (uint64_t)m.slideId;
        if (v.userApp == 0x002) {
            if (h == slideHash_) return;                           // the same picture again under a new transport id
            DrmSlide s;
            if (!decodeSlideImage(m.body.data(), m.body.size(), m.subtype, s.w, s.h, s.rgba)) {
                DIAG_DEBUG_EVERY(504125, 10, "A DRM slideshow picture (%s, %zu bytes) could not be decoded as an image, so it is skipped.", m.name.c_str(), m.body.size());
                return;
            }
            slideHash_ = h;
            s.seq = v.slide.seq + 1;
            s.name = m.name; s.caption = m.caption; s.category = m.category; s.clickUrl = m.clickUrl; s.altUrl = m.altUrl;
            s.categoryId = m.categoryId; s.slideId = m.slideId;
            s.type = motContentTypeName(m.contentType, m.subtype);
            s.bytes = m.body.size();
            s.file = std::make_shared<const std::vector<uint8_t>>(m.body.begin(), m.body.end());
            s.trigger = m.hasTrigger ? motTimeText(m.trigger) : "";
            v.slide = s;
            if (fresh_.size() >= 16) fresh_.pop_front();
            fresh_.push_back(std::move(s));
        }
    }
}

bool DrmDataService::takeSlide(DrmSlide& out) {
    if (fresh_.empty()) return false;
    out = std::move(fresh_.front());
    fresh_.pop_front();
    return true;
}

void DrmDataService::fill(DrmDataView& v) const {
    v = view_;
    v.packets = demux_.packets; v.badPackets = demux_.badPackets; v.lostPackets = demux_.lostPackets; v.orphanPackets = demux_.orphanPackets;
    v.emptyPackets = demux_.emptyPackets; v.otherIdPackets = demux_.otherIdPackets; v.unitsOk = demux_.unitsOk; v.unitsDropped = demux_.unitsDropped;
    const MotStats& s = mot_.stats();
    if (view_.userApp != 0x004) v.mot = s;
    v.directory = mot_.directory();
    for (MotObject& m : v.directory) m.body.clear();
}

bool DrmDataService::fillEpg(uint32_t sid, DrmEpgView& out) const {
    if (!spi_) return false;
    out = DrmEpgView();
    const SpiSnapshot snap = spi_->store().snapshot();
    for (const SpiEvent& event : snap.events) {
        if (event.sid != sid) continue;
        const auto programme = snap.programmes.find(event.progKey);
        if (programme != snap.programmes.end()) {
            const SpiProgramme& p = programme->second;
            out.programmes.push_back({event.start, event.duration, p.title(), p.description()});
        }
    }
    out.expectedObjects = (int)mot_.directory().size();
    out.receivedObjects = (int)mot_.receivedInDirectory();
    const auto service = snap.services.find(sid);
    // #1123: a service list that identifies no service at all (ids of the broadcaster's own) still names its stations: list them
    if (snap.services.empty())
        for (const std::string& name : snap.unkeyedNames) out.serviceName += (out.serviceName.empty() ? "" : "\n") + name;
    if (service == snap.services.end()) return true;
    out.serviceName = service->second.display();
    int best = -1;
    for (const SpiMedia& media : service->second.media) {
        // Prefer the square logo intended for station lists; accept smaller images while the carousel fills.
        const int size = std::min<int>(512, std::max(0, std::min(media.w, media.h)));
        const int score = (media.w == 128 && media.h == 128 ? 1024 : 0) + size;
        if (score <= best || !spi_->image(media.url, out.logoSubtype, out.logo)) continue;
        best = score;
    }
    if (!out.logo.empty()) out.logoHash = fnv(out.logo);
    return true;
}

} // namespace dect2
