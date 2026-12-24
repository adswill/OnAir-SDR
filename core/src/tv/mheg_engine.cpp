// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tv/mheg_engine.h"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <set>
#include "dect2/common/diag.h"

namespace dect2 {
namespace {

int64_t berInt(const std::vector<uint8_t>& v) {
    if (v.empty()) return 0;
    uint64_t r = (v[0] & 0x80) ? ~0ull : 0;
    for (size_t i = 0; i < v.size() && i < 8; i++) r = (r << 8) | v[i];
    return (int64_t)r;
}
const MhegNode* kid(const MhegNode& n, uint32_t tag) {
    for (const auto& k : n.kids) if (k.cls == 2 && k.tag == tag) return &k;
    return nullptr;
}
bool cleanRelPath(const std::string& raw, std::string& out) {
    std::vector<std::string> parts;
    size_t i = 0;
    while (i < raw.size()) {
        size_t j = raw.find('/', i);
        if (j == std::string::npos) j = raw.size();
        const std::string seg = raw.substr(i, j - i);
        if (seg == "..") {
            if (parts.empty()) return false;
            parts.pop_back();
        } else if (!seg.empty() && seg != ".") {
            parts.push_back(seg);
        }
        i = j + 1;
    }
    out.clear();
    for (size_t k = 0; k < parts.size(); ++k) {
        if (k) out.push_back('/');
        out += parts[k];
    }
    return true;
}
bool resolveGroupPath(std::string s, const std::string& baseGroupId, std::string& out) {
    if (s.rfind("DSM:", 0) == 0) s.erase(0, 4);
    bool fromRoot = false;
    bool relSlash = false;
    if (s.rfind("~//", 0) == 0) { s.erase(0, 3); fromRoot = true; }
    else if (s.rfind("//", 0) == 0) { s.erase(0, 2); fromRoot = true; }
    else if (s.rfind("~/", 0) == 0) { s.erase(0, 2); relSlash = true; }
    else if (!s.empty() && s[0] == '~') { s.erase(0, 1); fromRoot = true; }
    else if (!s.empty() && s[0] == '/') { s.erase(0, 1); relSlash = true; }
    if (!fromRoot && relSlash && !baseGroupId.empty()) {
        const size_t slash = baseGroupId.rfind('/');
        if (slash != std::string::npos) s = baseGroupId.substr(0, slash + 1) + s;
    }
    return cleanRelPath(s, out) && !out.empty();
}
std::string normId(std::string s) {
    std::string out;
    return resolveGroupPath(std::move(s), std::string(), out) ? out : std::string();
}
bool parseStrictLcn(const std::string& s, int& out) {
    if (s.empty() || s[0] == '0') return false;
    int64_t v = 0;
    for (char c : s) {
        if (c < '0' || c > '9') return false;
        v = v * 10 + (c - '0');
        if (v > 999999) return false;
    }
    out = (int)v;
    return true;
}
uint32_t colourOf(const MhegNode* c, uint32_t dflt) {
    if (!c) return dflt;
    for (const auto& k : c->kids)
        if (k.cls == 0 && k.tag == 4 && k.value.size() >= 3) {
            uint32_t a = k.value.size() >= 4 ? 255u - k.value[3] : 255u;
            return ((uint32_t)k.value[0] << 24) | ((uint32_t)k.value[1] << 16) | ((uint32_t)k.value[2] << 8) | a;
        }
    return dflt;
}
bool pair2(const MhegNode* n, int& a, int& b) {
    if (!n || n->kids.size() < 2) return false;
    a = (int)berInt(n->kids[0].value);
    b = (int)berInt(n->kids[1].value);
    return true;
}

struct Val {
    enum K { None, Int, Bool, Str, Obj, Ref } k = None;
    int64_t i = 0;
    std::string s;       // Str, Ref; for Obj the group id
    int n = 0;           // Obj: object number
};
struct Object {
    int num = 0, tag = 0;
    const MhegNode* node = nullptr;
    bool active = false;
    int x = 0, y = 0, w = 0, h = 0;
    uint32_t fill = 0, line = 0, tcol = 0xFFFFFFFFu;
    std::string text, ref;
    bool contentFired = false;
    uint32_t contentGen = 0;
    Val v;
};
struct Group {
    uint64_t gid = 0;
    std::string id;
    bool isScene = false;
    MhegParse parse;
    std::map<int, Object> objs;
    std::vector<int> order, links;
    std::map<int, uint64_t> timers;
    int inputReg = 0;
    int focus = 0;   // highlighted Hotspot/PushButton (object number), 0 none
};
struct Event { uint64_t gid = 0; int obj = 0, type = 0; int dk = 0; int64_t di = 0; std::string ds; uint32_t contentGen = 0; };   // dk: 0 no data, 1 integer, 2 string, 3 boolean
struct Res { Group* g = nullptr; Object* o = nullptr; };
enum { evContentAvailable = 2, evRunning = 4, evStopped = 5, evUserInput = 6, evTimer = 8, evHighlightOn = 17, evHighlightOff = 18, evSelected = 21, evTestEvent = 23 };
bool interactible(const Object& o) { return o.active && (o.tag == 26 || o.tag == 28); }   // Hotspot, PushButton

size_t utf8PrefixLen(const char* s, size_t n, size_t maxBytes) {
    size_t k = std::min(n, maxBytes);
    if (k == 0) return 0;
    // Trim any incomplete trailing UTF-8 sequence (works whether truncated here or upstream).
    size_t back = 0;
    while (back < 3 && k > back && ((unsigned char)s[k - 1 - back] & 0xC0) == 0x80) back++;
    if (k > back) {
        const size_t leadPos = k - 1 - back;
        const unsigned char lead = (unsigned char)s[leadPos];
        const size_t need = (lead >= 0xF0 && lead < 0xF5) ? 4 : (lead >= 0xE0 && lead < 0xF0) ? 3 : (lead >= 0xC2 && lead < 0xE0) ? 2 : 1;
        if (need > 1 && leadPos + need > k) k = leadPos;
    }
    return k;
}

bool parseHexPart(const std::string& s, int& out) {
    if (s.empty() || s.size() > 4) return false;
    int v = 0;
    for (char c : s) {
        int d = (c >= '0' && c <= '9') ? c - '0' : (c >= 'a' && c <= 'f') ? 10 + c - 'a' : (c >= 'A' && c <= 'F') ? 10 + c - 'A' : -1;
        if (d < 0) return false;
        v = (v << 4) | d;
    }
    out = v;
    return true;
}

bool parseDvbUrl(const std::string& url, bool& hasOnid, int& onid, bool& hasTsid, int& tsid, bool& hasSid, int& sid) {
    hasOnid = hasTsid = hasSid = false;
    if (url.rfind("dvb://", 0) != 0) return false;
    std::string rest = url.substr(6);
    const size_t slash = rest.find_first_of("/;?#");
    if (slash != std::string::npos) rest.resize(slash);
    const size_t d1 = rest.find('.');
    if (d1 == std::string::npos) return false;
    const size_t d2 = rest.find('.', d1 + 1);
    if (d2 == std::string::npos) return false;
    const std::string sOnid = rest.substr(0, d1);
    const std::string sTsid = rest.substr(d1 + 1, d2 - d1 - 1);
    const std::string sSid = rest.substr(d2 + 1);
    if (!sOnid.empty()) { if (!parseHexPart(sOnid, onid)) return false; hasOnid = true; }
    if (!sTsid.empty()) { if (!parseHexPart(sTsid, tsid)) return false; hasTsid = true; }
    if (!sSid.empty()) { if (!parseHexPart(sSid, sid)) return false; hasSid = true; }
    return hasOnid && hasSid;
}

} // namespace

struct MhegEngine::Impl {
    Fetch fetch;
    MhegLimits lim;
    std::unique_ptr<Group> app, sc;
    std::deque<Event> q;
    std::vector<std::unique_ptr<Group>> dead;   // replaced groups live until the event that replaced them is finished
    std::vector<int> keys;
    std::vector<std::pair<int, int>> clicks;   // scene coordinates
    uint64_t now = 0, nextGid = 1;
    bool run = false;
    int actionsLeft = 0, eventsLeft = 0, transLeft = 0;
    size_t stepBytesLeft = 0;
    uint32_t rng = 12345;
    MhegStats st;
    std::vector<std::string> logv;
    std::set<int> warned;
    std::set<std::string> warnedProgs;
    std::vector<MhegServiceInfo> services;
    int currentService = -1;
    bool needContentCheck = false;
    int lockCount = 0;
    mutable bool haveLockedFrame = false;
    mutable MhegRender lockedFrame;
    mutable std::map<std::string, std::shared_ptr<const std::vector<uint8_t>>> files;
    mutable std::set<std::string> missingFiles;

    void note(const std::string& s) { if (logv.size() < 200) logv.push_back(s); }

    bool takeStepBytes(size_t n) {
        if (n > stepBytesLeft) { note("step byte budget exceeded, stopped"); run = false; return false; }
        stepBytesLeft -= n;
        return true;
    }

    std::shared_ptr<const std::vector<uint8_t>> getFileRef(const std::string& path) const {
        auto it = files.find(path);
        if (it != files.end()) return it->second;
        if (!fetch) return nullptr;
        std::vector<uint8_t> d;
        if (!fetch(path, d) || d.size() > lim.fileBytes) return nullptr;
        auto sp = std::make_shared<const std::vector<uint8_t>>(std::move(d));
        if (files.size() < 256) files[path] = sp;
        return sp;
    }

    bool fileExists(const std::string& path) const {
        return files.find(path) != files.end() || getFileRef(path) != nullptr;
    }

    bool getFile(const std::string& path, std::vector<uint8_t>& out) const {
        auto sp = getFileRef(path);
        if (!sp) return false;
        out = *sp;
        return true;
    }

    // ---- groups
    std::unique_ptr<Group> loadGroup(const std::string& path, bool scene) {
        std::string gid;
        if (path.empty() || !cleanRelPath(path, gid) || gid.empty()) return nullptr;
        std::vector<uint8_t> d;
        if (!getFile(gid, d)) { st.fetchFailures++; DIAG_DEBUG(923238, "The MHEG-5 file %s could not be fetched from the carousel, so the application cannot use it.", gid.c_str()); note("missing file " + gid); return nullptr; }
        auto g = std::make_unique<Group>();
        g->parse = mhegParse(d.data(), d.size());
        if (!g->parse.error.empty() || g->parse.roots.size() != 1) { DIAG_DEBUG(801978, "The MHEG-5 file %s is damaged (%s), so the application cannot use it.", gid.c_str(), g->parse.error.c_str()); note("damaged file " + gid + ": " + g->parse.error); return nullptr; }
        const MhegNode& root = g->parse.roots[0];
        if (root.cls != 2 || root.tag != (scene ? 1u : 0u)) { note("wrong object type in " + gid); return nullptr; }
        g->gid = nextGid++;
        g->id = gid;
        g->isScene = scene;
        Object go; go.num = 0; go.tag = (int)root.tag; go.node = &root; go.active = true;
        g->objs[0] = go;
        if (const MhegNode* r = kid(root, 51)) g->inputReg = (int)berInt(r->value);
        const MhegNode* items = kid(root, 8);
        if (items) for (const auto& it : items->kids) {
            if (it.cls != 2 || it.tag < 9 || it.tag > 34 || it.kids.empty()) continue;
            if (g->objs.size() >= lim.objects) { note("too many objects"); break; }
            const MhegNode& rc = it.kids[0];
            int num = -1;
            if (rc.cls == 0 && rc.tag == 16 && rc.kids.size() >= 2) num = (int)berInt(rc.kids[1].value);
            else if (rc.cls == 0 && rc.tag == 2) num = (int)berInt(rc.value);
            if (num <= 0 || g->objs.count(num)) continue;
            Object o; o.num = num; o.tag = (int)it.tag; o.node = &it;
            const MhegNode* ia = kid(it, 56);
            bool presentable = it.tag == 22 || it.tag == 25 || it.tag == 29 || it.tag == 21 || it.tag == 23 || it.tag == 24 || (it.tag >= 26 && it.tag <= 34);
            const bool initActive = !(ia && !ia->value.empty() && ia->value[0] == 0);
            o.active = (presentable || it.tag == 20) ? initActive : true;
            pair2(kid(it, 76), o.w, o.h);
            pair2(kid(it, 77), o.x, o.y);
            o.fill = colourOf(kid(it, 85), 0);
            o.line = colourOf(kid(it, 84), 0);
            o.tcol = colourOf(kid(it, 41), 0xFFFFFFFFu);
            if (const MhegNode* c = kid(it, 58))
                for (const auto& k : c->kids) {
                    if (k.cls == 0 && k.tag == 4) o.text.assign(k.value.begin(), k.value.end());
                    else if (k.cls == 0 && k.tag == 16 && !k.kids.empty()) o.ref.assign(k.kids[0].value.begin(), k.kids[0].value.end());
                }
            if (o.text.size() > lim.stringBytes) o.text.resize(utf8PrefixLen(o.text.data(), o.text.size(), lim.stringBytes));
            if (it.tag >= 15 && it.tag <= 19)
                if (const MhegNode* ov = kid(it, 67); ov && !ov->kids.empty()) {
                    const MhegNode& k = ov->kids[0];
                    if (k.cls == 0 && k.tag == 2) { o.v.k = Val::Int; o.v.i = berInt(k.value); }
                    else if (k.cls == 0 && k.tag == 1) { o.v.k = Val::Bool; o.v.i = !k.value.empty() && k.value[0]; }
                    else if (k.cls == 0 && k.tag == 4) {
                        const size_t take = std::min(k.value.size(), lim.stringBytes);
                        o.v.k = Val::Str;
                        o.v.s.assign(k.value.begin(), k.value.begin() + (ptrdiff_t)take);
                    }
                    else if (k.cls == 2 && k.tag == 68 && !k.kids.empty()) {
                        const MhegNode& r = k.kids[0];
                        const std::string& initBase = (scene && app) ? app->id : g->id;
                        if (r.cls == 0 && r.tag == 2) { o.v.k = Val::Obj; o.v.s = g->id; o.v.n = (int)berInt(r.value); }
                        else if (r.cls == 0 && r.tag == 16 && r.kids.size() >= 2) {
                            std::string p;
                            if (resolveGroupPath(std::string(r.kids[0].value.begin(), r.kids[0].value.end()), initBase, p)) {
                                o.v.k = Val::Obj;
                                o.v.s = std::move(p);
                                o.v.n = (int)berInt(r.kids[1].value);
                            }
                        }
                    } else if (k.cls == 0 && k.tag == 16 && k.kids.size() >= 2) {
                        const std::string& initBase = (scene && app) ? app->id : g->id;
                        std::string p;
                        if (resolveGroupPath(std::string(k.kids[0].value.begin(), k.kids[0].value.end()), initBase, p)) {
                            o.v.k = Val::Obj;
                            o.v.s = std::move(p);
                            o.v.n = (int)berInt(k.kids[1].value);
                        }
                    }
                }
            if (it.tag == 20) g->links.push_back(num);
            g->order.push_back(num);
            g->objs[num] = std::move(o);
        }
        return g;
    }
    std::string baseId(const Group* ctx) const { return app ? app->id : (ctx ? ctx->id : std::string()); }
    Group* byGid(uint64_t gid) { if (app && app->gid == gid) return app.get(); if (sc && sc->gid == gid) return sc.get(); return nullptr; }
    Group* byId(const std::string& id) { if (id.empty()) return nullptr; if (app && app->id == id) return app.get(); if (sc && sc->id == id) return sc.get(); return nullptr; }

    void post(const Group& g, int obj, int type, int dk = 0, int64_t di = 0, const std::string& ds = std::string()) {
        if (q.size() >= lim.queue) { note("event queue full, event dropped"); return; }
        Event e; e.gid = g.gid; e.obj = obj; e.type = type; e.dk = dk; e.di = di; e.ds = ds;
        q.push_back(std::move(e));
    }
    void checkContentAvailable(Group& g, Object& o) {
        if ((o.tag != 22 && o.tag != 29) || !o.active || o.ref.empty() || o.contentFired) return;
        std::string p;
        if (!resolveGroupPath(o.ref, baseId(&g), p)) return;
        if (fileExists(p)) {
            o.contentFired = true;
            if (q.size() >= lim.queue) { note("event queue full, event dropped"); return; }
            Event e; e.gid = g.gid; e.obj = o.num; e.type = evContentAvailable; e.contentGen = o.contentGen;
            q.push_back(std::move(e));
        } else {
            needContentCheck = true;
        }
    }
    void checkAllPendingContent() {
        if (!needContentCheck) return;
        needContentCheck = false;
        for (Group* g : {app.get(), sc.get()}) {
            if (!g) continue;
            for (int n : g->order) checkContentAvailable(*g, g->objs[n]);
        }
    }
    void startGroup(Group& g) {
        post(g, 0, evRunning);
        for (int n : g.order) {
            Object& o = g.objs[n];
            if (o.active) {
                post(g, n, evRunning);
                checkContentAvailable(g, o);
            }
        }
        if (const MhegNode* a = kid(g.parse.roots[0], 5)) execList(*a, &g);
    }

    // ---- references and values
    Res resolve(const MhegNode& n, Group* ctx) {
        Res r;
        if (n.cls == 0 && n.tag == 2) { r.g = ctx; }
        else if (n.cls == 0 && n.tag == 16 && n.kids.size() >= 2) {
            std::string p;
            if (resolveGroupPath(std::string(n.kids[0].value.begin(), n.kids[0].value.end()), baseId(ctx), p)) r.g = byId(p);
            if (r.g) { auto it = r.g->objs.find((int)berInt(n.kids[1].value)); r.o = it == r.g->objs.end() ? nullptr : &it->second; }
            return r;
        } else if (n.cls == 2 && n.tag == 236 && !n.kids.empty()) {
            Res v = resolve(n.kids[0], ctx);
            if (v.o && v.o->v.k == Val::Obj) {
                r.g = byId(v.o->v.s);
                if (r.g) { auto it = r.g->objs.find(v.o->v.n); r.o = it == r.g->objs.end() ? nullptr : &it->second; }
            }
            return r;
        }
        if (r.g) { auto it = r.g->objs.find((int)berInt(n.value)); r.o = it == r.g->objs.end() ? nullptr : &it->second; }
        return r;
    }
    Res resolveVar(const MhegNode& n, Group* ctx) {
        if (n.cls == 2 && n.tag == 236 && !n.kids.empty()) return resolve(n.kids[0], ctx);
        return resolve(n, ctx);
    }
    const MhegNode& unwrapParam(const MhegNode& n) {
        if (n.cls == 2 && n.tag >= 225 && n.tag <= 229 && !n.kids.empty()) return n.kids[0];
        return n;
    }
bool parseMhegInt(const std::string& s, int64_t& out) {
    const char* p = s.c_str();
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
    if (!*p) { out = 0; return true; }
    char* end = nullptr;
    errno = 0;
    long long v = std::strtoll(p, &end, 10);
    if (end == p || errno == ERANGE) return false;
    out = (int64_t)v;
    return true;
}

bool getInt(const MhegNode& n, Group* ctx, int64_t& out) {
        const MhegNode& u = unwrapParam(n);
        if (u.cls == 0 && u.tag == 2) { out = berInt(u.value); return true; }
        if (u.cls == 0 && u.tag == 4) { return parseMhegInt(std::string(u.value.begin(), u.value.end()), out); }
        if (u.cls == 2 && u.tag == 236) {
            Res r = resolveVar(u, ctx);
            if (!r.o) return false;
            if (r.o->v.k == Val::Int) { out = r.o->v.i; return true; }
            if (r.o->v.k == Val::Str) return parseMhegInt(r.o->v.s, out);
        }
        return false;
    }
    bool getStr(const MhegNode& n, Group* ctx, std::string& out) {
        const MhegNode& u = unwrapParam(n);
        if (u.cls == 0 && u.tag == 4) { out.assign(u.value.begin(), u.value.end()); return true; }
        if (u.cls == 0 && u.tag == 2) { out = std::to_string(berInt(u.value)); return true; }
        if (u.cls == 2 && u.tag == 236) {
            Res r = resolveVar(u, ctx);
            if (!r.o) return false;
            if (r.o->v.k == Val::Str) { out = r.o->v.s; return true; }
            if (r.o->v.k == Val::Int) { out = std::to_string(r.o->v.i); return true; }
        }
        return false;
    }
    bool getBool(const MhegNode& n, Group* ctx, bool& out) {
        const MhegNode& u = unwrapParam(n);
        if (u.cls == 0 && u.tag == 1) { out = !u.value.empty() && u.value[0]; return true; }
        if (u.cls == 2 && u.tag == 236) { Res r = resolveVar(u, ctx); if (r.o && r.o->v.k == Val::Bool) { out = r.o->v.i != 0; return true; } }
        return false;
    }
    bool decodeObjRef(const MhegNode& n, Group* ctx, std::string& outGroup, int& outNum) {
        const MhegNode& u = unwrapParam(n);
        if (u.cls == 2 && u.tag == 68 && !u.kids.empty()) return decodeObjRef(u.kids[0], ctx, outGroup, outNum);
        if (u.cls == 2 && u.tag == 236) {
            Res r = resolveVar(u, ctx);
            if (r.o && r.o->v.k == Val::Obj) { outGroup = r.o->v.s; outNum = r.o->v.n; return true; }
            return false;
        }
        if (u.cls == 0 && u.tag == 2 && ctx) { outGroup = ctx->id; outNum = (int)berInt(u.value); return true; }
        if (u.cls == 0 && u.tag == 16 && u.kids.size() >= 2) {
            std::string p;
            if (!resolveGroupPath(std::string(u.kids[0].value.begin(), u.kids[0].value.end()), baseId(ctx), p)) return false;
            outGroup = std::move(p);
            outNum = (int)berInt(u.kids[1].value);
            return true;
        }
        return false;
    }
    bool getIntStrict(const MhegNode& n, Group* ctx, int64_t& out) {
        const MhegNode& u = unwrapParam(n);
        if (u.cls == 0 && u.tag == 2) { out = berInt(u.value); return true; }
        if (u.cls == 2 && u.tag == 236) { Res r = resolveVar(u, ctx); if (r.o && r.o->v.k == Val::Int) { out = r.o->v.i; return true; } }
        return false;
    }
    bool getStrStrict(const MhegNode& n, Group* ctx, std::string& out) {
        const MhegNode& u = unwrapParam(n);
        if (u.cls == 0 && u.tag == 4) { out.assign(u.value.begin(), u.value.end()); return true; }
        if (u.cls == 2 && u.tag == 236) { Res r = resolveVar(u, ctx); if (r.o && r.o->v.k == Val::Str) { out = r.o->v.s; return true; } }
        return false;
    }
    std::string targetGroupId(const MhegNode& n, Group* ctx) {
        const MhegNode& u = unwrapParam(n);
        if (u.cls == 0 && u.tag == 16 && !u.kids.empty()) {
            std::string p;
            return resolveGroupPath(std::string(u.kids[0].value.begin(), u.kids[0].value.end()), baseId(ctx), p) ? p : std::string();
        }
        if (u.cls == 2 && u.tag == 236) {
            Res r = resolveVar(u, ctx);
            if (r.o && r.o->v.k == Val::Obj) return r.o->v.s;
        }
        return std::string();
    }

    // ---- actions
    void activate(Group* g, Object* o, bool on) {
        if (!g || !o || o->num == 0 || o->active == on) return;
        o->active = on;
        post(*g, o->num, on ? evRunning : evStopped);
        if (on) checkContentAvailable(*g, *o);
    }
    void reorder(Group* g, int num, bool front) {
        auto it = std::find(g->order.begin(), g->order.end(), num);
        if (it == g->order.end()) return;
        g->order.erase(it);
        if (front) g->order.push_back(num); else g->order.insert(g->order.begin(), num);
    }
    void colourAction(const MhegNode& a, Group* ctx, uint32_t Object::*field) {
        if (a.kids.size() < 2) return;
        Res t = resolve(a.kids[0], ctx);
        if (!t.o) return;
        const MhegNode& c = a.kids[1];
        if (c.cls == 2 && c.tag == 231 && !c.kids.empty()) {
            std::string s;
            if (getStr(c.kids[0], ctx, s) && s.size() >= 3) t.o->*field = ((uint32_t)(uint8_t)s[0] << 24) | ((uint32_t)(uint8_t)s[1] << 16) | ((uint32_t)(uint8_t)s[2] << 8) | (s.size() >= 4 ? 255u - (uint8_t)s[3] : 255u);
        }
    }
    void transition(const std::string& resolvedPath) {
        if (++st.transitions, --transLeft < 0) { note("too many scene changes in one step, stopped"); run = false; return; }
        auto g = loadGroup(resolvedPath, true);
        if (!g) return;
        if (sc) dead.push_back(std::move(sc));
        sc = std::move(g);
        startGroup(*sc);
    }
    void launch(const std::string& resolvedPath) {
        if (++st.transitions, --transLeft < 0) { note("too many scene changes in one step, stopped"); run = false; return; }
        auto g = loadGroup(resolvedPath, false);
        if (!g) return;
        if (sc) dead.push_back(std::move(sc));
        if (app) dead.push_back(std::move(app));
        q.clear();
        lockCount = 0;
        haveLockedFrame = false;
        app = std::move(g);
        startGroup(*app);
    }
    struct WorkItem { const MhegNode* action = nullptr; Group* ctx = nullptr; uint64_t gid = 0; };
    void runWork(std::vector<WorkItem>& work) {
        while (run && !work.empty()) {
            WorkItem item = work.back();
            work.pop_back();
            if (!byGid(item.gid)) continue;
            if (--actionsLeft < 0) { note("too many actions in one step, application stopped"); run = false; return; }
            st.actions++;
            execOne(*item.action, item.ctx, work);
        }
    }
    void execList(const MhegNode& list, Group* ctx) {
        if (!ctx) return;
        const size_t cap = (size_t)std::max(1, lim.actionsPerStep);
        if (list.kids.size() > cap) { note("too many actions in one step, application stopped"); run = false; return; }
        std::vector<WorkItem> work;
        work.reserve(list.kids.size());
        const uint64_t gid = ctx->gid;
        for (size_t i = list.kids.size(); i-- > 0;) work.push_back({&list.kids[i], ctx, gid});
        runWork(work);
    }
    void collectMatchingEffects(const Event& e, std::vector<WorkItem>& work) {
        Group* src = byGid(e.gid);
        if (!src) return;
        const size_t cap = (size_t)std::max(1, lim.actionsPerStep);
        std::vector<WorkItem> matched;
        for (Group* g : {app.get(), sc.get()}) {
            if (!g) continue;
            const uint64_t gid = g->gid;
            for (int ln : g->links) {
                auto it = g->objs.find(ln);
                if (it == g->objs.end() || !it->second.active) continue;
                const MhegNode* cond = kid(*it->second.node, 62);
                const MhegNode* eff = kid(*it->second.node, 63);
                if (!cond || !eff || cond->kids.size() < 2) continue;
                if ((int)berInt(cond->kids[1].value) != e.type) continue;
                Res s = resolve(cond->kids[0], g);
                if (s.g != src || !s.o || s.o->num != e.obj) continue;
                if (cond->kids.size() >= 3) {
                    const MhegNode& d = cond->kids[2];
                    bool match = (d.tag == 2 && e.dk == 1 && berInt(d.value) == e.di) ||
                                 (d.tag == 1 && e.dk == 3 && (!d.value.empty() && d.value[0]) == (e.di != 0)) ||
                                 (d.tag == 4 && e.dk == 2 && std::string(d.value.begin(), d.value.end()) == e.ds);
                    if (!match) continue;
                }
                st.linksFired++;
                for (const auto& act : eff->kids) {
                    if (work.size() + matched.size() >= cap) {
                        note("too many actions in one step, application stopped");
                        run = false;
                        work.clear();
                        return;
                    }
                    matched.push_back({&act, g, gid});
                }
            }
        }
        // Push in reverse so matched actions run in order BEFORE the caller's next action.
        for (size_t i = matched.size(); i-- > 0;) work.push_back(matched[i]);
    }
    static std::string refName(const MhegNode& n) {
        if (n.cls == 0 && n.tag == 16 && !n.kids.empty()) return std::string(n.kids[0].value.begin(), n.kids[0].value.end());
        return std::string();
    }
    void execOne(const MhegNode& a, Group* ctx, std::vector<WorkItem>& work) {
        if (a.cls != 2) return;
        auto K = [&](size_t i) -> const MhegNode* { return i < a.kids.size() ? &a.kids[i] : nullptr; };
        switch (a.tag) {
        case 115: case 178: if (K(0)) { Res t = resolve(*K(0), ctx); activate(t.g, t.o, true); } break;     // Activate, Run
        case 125: case 216: if (K(0)) { Res t = resolve(*K(0), ctx); activate(t.g, t.o, false); } break;   // Deactivate, Stop
        case 212: {   // SetVariable (coerce between Integer and OctetString per ISO/IEC 13522-5)
            if (!K(1) || !K(0)) break;
            Res t = resolve(*K(0), ctx);
            if (!t.o) break;
            const MhegNode& nv = *K(1);
            if (nv.kids.empty()) break;
            int64_t i; bool b; std::string s;
            if (nv.tag == 226 && getInt(nv.kids[0], ctx, i)) {
                if (t.o->tag == 17) { t.o->v.k = Val::Str; t.o->v.s = std::to_string(i); }
                else { t.o->v.k = Val::Int; t.o->v.i = i; }
            } else if (nv.tag == 225 && getBool(nv.kids[0], ctx, b)) {
                t.o->v.k = Val::Bool; t.o->v.i = b;
            } else if (nv.tag == 227 && getStr(nv.kids[0], ctx, s)) {
                if (t.o->tag == 16) {
                    if (parseMhegInt(s, i)) { t.o->v.k = Val::Int; t.o->v.i = i; }
                } else {
                    const size_t take = std::min(s.size(), lim.stringBytes);
                    if (!takeStepBytes(take)) break;
                    t.o->v.k = Val::Str;
                    t.o->v.s.assign(s.data(), take);
                }
            } else if (nv.tag == 228) {
                std::string rg; int rn = 0;
                if (decodeObjRef(nv.kids[0], ctx, rg, rn)) { t.o->v.k = Val::Obj; t.o->v.s = std::move(rg); t.o->v.n = rn; }
            }
            break;
        }
        case 116: case 218: case 171: case 129: case 168: {   // Add, Subtract, Multiply, Divide, Modulo
            if (!K(0) || !K(1)) break;
            Res t = resolve(*K(0), ctx);
            int64_t v;
            if (!t.o || t.o->v.k != Val::Int || !getInt(*K(1), ctx, v)) break;
            int64_t& x = t.o->v.i;
            if (a.tag == 116) x += v; else if (a.tag == 218) x -= v; else if (a.tag == 171) x *= v;
            else if (v == 0) note("division by zero ignored"); else if (a.tag == 129) x /= v; else x %= v;
            break;
        }
        case 118: {   // Append
            if (!K(0) || !K(1)) break;
            Res t = resolve(*K(0), ctx); std::string s;
            if (t.o && t.o->v.k == Val::Str && getStr(*K(1), ctx, s) &&
                t.o->v.s.size() <= lim.stringBytes && s.size() <= lim.stringBytes - t.o->v.s.size()) {
                if (!takeStepBytes(s.size())) break;
                t.o->v.s += s;
            }
            break;
        }
        case 210: {   // SetTimer on a group: id, optional {ms}
            if (!K(0) || !K(1)) break;
            Res t = resolve(*K(0), ctx); int64_t id, ms;
            if (!t.g || !getInt(*K(1), ctx, id)) break;
            if (K(2) && !K(2)->kids.empty() && getInt(K(2)->kids[0], ctx, ms)) { if (t.g->timers.size() < 64) t.g->timers[(int)id] = now + (uint64_t)std::max<int64_t>(0, ms); }
            else t.g->timers.erase((int)id);
            break;
        }
        case 193: {   // SetData
            if (!K(0) || !K(1)) break;
            Res t = resolve(*K(0), ctx); std::string s;
            if (!t.g || !t.o) break;
            const MhegNode& nc = *K(1);
            if (getStr(nc, ctx, s)) {
                const size_t take = utf8PrefixLen(s.data(), s.size(), lim.stringBytes);
                if (!takeStepBytes(take)) break;
                t.o->text.assign(s.data(), take); t.o->ref.clear(); t.o->contentFired = false; t.o->contentGen++;
            }
            else if (nc.cls == 0 && nc.tag == 16 && !nc.kids.empty()) {
                const MhegNode& k0 = nc.kids[0];
                std::string newRef;
                if (k0.cls == 2 && k0.tag == 69) {
                    if (k0.constructed && !k0.kids.empty()) newRef.assign(k0.kids[0].value.begin(), k0.kids[0].value.end());
                    else newRef.assign(k0.value.begin(), k0.value.end());
                } else if (getStr(k0, ctx, s)) {
                    newRef = std::move(s);
                } else {
                    newRef = refName(nc);
                }
                const size_t take = std::min(newRef.size(), lim.stringBytes);
                if (!takeStepBytes(take)) break;
                t.o->ref.assign(newRef.data(), take);
                t.o->text.clear();
                t.o->contentFired = false;
                t.o->contentGen++;
                checkContentAvailable(*t.g, *t.o);
            }
            break;
        }
        case 163: {   // GetTextData (target Text, out OctetStringVariable)
            if (!K(0) || !K(1)) break;
            Res src = resolve(*K(0), ctx);
            Res out = resolveVar(*K(1), ctx);
            if (!src.o || !out.o) break;
            std::string s = src.o->text;
            if (s.empty() && !src.o->ref.empty()) {
                std::string p;
                if (resolveGroupPath(src.o->ref, baseId(src.g), p)) {
                    if (stepBytesLeft == 0) { note("step byte budget exceeded, stopped"); run = false; break; }
                    if (auto d = getFileRef(p)) {
                        const size_t take = std::min(d->size(), lim.stringBytes);
                        if (take > 0 && !takeStepBytes(take)) break;
                        s.assign(d->begin(), d->begin() + (ptrdiff_t)take);
                    }
                }
            } else {
                const size_t take = std::min(s.size(), lim.stringBytes);
                if (take > 0 && !takeStepBytes(take)) break;
                if (take < s.size()) s.assign(src.o->text.data(), take);
            }
            out.o->v.k = Val::Str;
            out.o->v.s = std::move(s);
            break;
        }
        case 167: {   // LockScreen: snapshot the last visible frame until matching UnlockScreen
            if (lockCount == 0) {
                size_t used = 0;
                const size_t budget = std::min(lim.frameBytes, stepBytesLeft);
                lockedFrame = renderRaw(budget, used);
                stepBytesLeft -= std::min(used, stepBytesLeft);
                haveLockedFrame = true;
            }
            if (lockCount < 1024) lockCount++;
            break;
        }
        case 224:   // UnlockScreen
            if (lockCount > 0 && --lockCount == 0) haveLockedFrame = false;
            break;
        case 219: {   // TestVariable (target Var, operator Int, comparisonValue) — synchronous TestEvent per ES 202 184 §11.13.3
            if (!K(0) || !K(1) || !K(2)) break;
            Res t = resolve(*K(0), ctx);
            int64_t op = 0;
            if (!t.g || !t.o || !getInt(*K(1), ctx, op)) break;
            bool res = false;
            const Val& v = t.o->v;
            if (v.k == Val::Int) {
                int64_t rhs = 0;
                if (getInt(*K(2), ctx, rhs)) {
                    res = op == 1 ? v.i == rhs : op == 2 ? v.i != rhs : op == 3 ? v.i < rhs : op == 4 ? v.i <= rhs : op == 5 ? v.i > rhs : op == 6 ? v.i >= rhs : false;
                }
            } else if (v.k == Val::Bool) {
                bool rhs = false;
                if (getBool(*K(2), ctx, rhs)) {
                    res = op == 1 ? (v.i != 0) == rhs : op == 2 ? (v.i != 0) != rhs : false;
                }
            } else if (v.k == Val::Str) {
                std::string rhs;
                if (getStr(*K(2), ctx, rhs)) {
                    if (!takeStepBytes(rhs.size())) break;
                    const int cmp = v.s.compare(rhs);
                    res = op == 1 ? cmp == 0 : op == 2 ? cmp != 0 : op == 3 ? cmp < 0 : op == 4 ? cmp <= 0 : op == 5 ? cmp > 0 : op == 6 ? cmp >= 0 : false;
                }
            } else if (v.k == Val::Obj) {
                std::string rg;
                int rn = 0;
                if (decodeObjRef(*K(2), ctx, rg, rn)) {
                    const bool eq = v.s == rg && v.n == rn;
                    res = op == 1 ? eq : op == 2 ? !eq : false;
                }
            }
            if (--eventsLeft < 0) { note("runaway: too many events in one step, application stopped"); run = false; break; }
            Event ev; ev.gid = t.g->gid; ev.obj = t.o->num; ev.type = evTestEvent; ev.dk = 3; ev.di = res ? 1 : 0;
            st.events++;
            collectMatchingEffects(ev, work);
            break;
        }
        case 207: case 186: {   // SetPosition, SetBoxSize
            if (!K(0) || !K(1) || !K(2)) break;
            Res t = resolve(*K(0), ctx); int64_t x, y;
            if (t.o && getInt(*K(1), ctx, x) && getInt(*K(2), ctx, y)) { if (a.tag == 207) { t.o->x = (int)x; t.o->y = (int)y; } else { t.o->w = (int)std::max<int64_t>(0, x); t.o->h = (int)std::max<int64_t>(0, y); } }
            break;
        }
        case 195: colourAction(a, ctx, &Object::fill); break;
        case 201: colourAction(a, ctx, &Object::line); break;
        case 240: colourAction(a, ctx, &Object::tcol); break;
        case 119: case 185: if (K(0)) { Res t = resolve(*K(0), ctx); if (t.g && t.o) reorder(t.g, t.o->num, a.tag == 119); } break;
        case 184: {   // SendEvent
            if (!K(1) || !K(2)) break;
            Res src = resolve(*K(1), ctx);
            if (!src.g || !src.o) break;
            Event e; e.gid = src.g->gid; e.obj = src.o->num; e.type = (int)berInt(K(2)->value);
            if (K(3)) {
                int64_t i; bool b; std::string s;
                if (getIntStrict(*K(3), ctx, i)) { e.dk = 1; e.di = i; }
                else if (getBool(*K(3), ctx, b)) { e.dk = 3; e.di = b; }
                else if (getStrStrict(*K(3), ctx, s)) {
                    const size_t take = std::min(s.size(), lim.stringBytes);
                    if (!takeStepBytes(take)) break;
                    e.dk = 2; e.ds.assign(s.data(), take);
                }
            }
            if (q.size() < lim.queue) q.push_back(std::move(e));
            break;
        }
        case 222: case 214: if (K(0)) { const std::string p = targetGroupId(*K(0), ctx); if (!p.empty()) transition(p); } break;   // TransitionTo, Spawn (a Scene change; Application spawning is not supported)
        case 166: if (K(0)) {   // Launch another Application
            const std::string p = targetGroupId(*K(0), ctx);
            if (!p.empty()) launch(p);
            break;
        }
        case 176: run = false; break;   // Quit
        case 120: {   // Call a resident program
            if (!K(0)) break;
            Res t = resolve(*K(0), ctx);
            if (!t.o || t.o->tag != 9) break;
            const MhegNode* nm = kid(*t.o->node, 64);
            std::string name = nm ? std::string(nm->value.begin(), nm->value.end()) : std::string();
            const MhegNode* params = nullptr;
            for (size_t i = 2; i < a.kids.size(); i++) if (a.kids[i].cls == 0 && a.kids[i].tag == 16) params = &a.kids[i];
            auto callInt = [&](const MhegNode& p, int64_t& out) -> bool {
                if (p.cls == 2 && p.tag >= 225 && p.tag <= 229 && p.tag != 226) return false;
                return getIntStrict(p, ctx, out);
            };
            auto callStr = [&](const MhegNode& p, std::string& out) -> bool {
                if (p.cls == 2 && p.tag >= 225 && p.tag <= 229 && p.tag != 227) return false;
                return getStrStrict(p, ctx, out);
            };
            auto outVar = [&](size_t idx, int expectedVarTag, uint32_t expectedParamTag) -> Res {
                if (!params || idx >= params->kids.size()) return {};
                const MhegNode& p = params->kids[idx];
                if (p.cls == 2 && p.tag >= 225 && p.tag <= 229 && p.tag != expectedParamTag) return {};
                const MhegNode& u = unwrapParam(p);
                if (u.cls != 2 || u.tag != 236) return {};
                Res r = resolveVar(u, ctx);
                if (!r.o || (expectedVarTag && r.o->tag != expectedVarTag)) return {};
                return r;
            };
            bool ok = false;
            if (name == "Rnd" && params && params->kids.size() >= 2) {
                int64_t mx;
                Res out = outVar(1, 16, 226);
                if (callInt(params->kids[0], mx) && out.o && mx > 0) {
                    rng = rng * 1664525u + 1013904223u;
                    out.o->v.k = Val::Int; out.o->v.i = 1 + (int64_t)(rng >> 8) % mx; ok = true;
                }
            } else if (name == "GSI" && params && params->kids.size() >= 2) {
                std::string ref;
                Res out = outVar(1, 16, 226);
                if (callStr(params->kids[0], ref) && out.o) {
                    ok = true;   // valid call per ES 202 184 §11.10.13.3 even when service is not found (-1)
                    int idx = -1;
                    if (ref == "rec://svc/cur" || ref == "rec://svc/def") {
                        if (!services.empty() && currentService >= 0 && (size_t)currentService < services.size()) {
                            idx = currentService + 1;
                        }
                    } else if (ref.rfind("rec://svc/lcn/", 0) == 0) {
                        int wantLcn = 0;
                        if (parseStrictLcn(ref.substr(14), wantLcn)) {
                            for (size_t i = 0; i < services.size(); ++i) {
                                if (services[i].lcn == wantLcn) { idx = (int)i + 1; break; }
                            }
                        }
                    } else {
                        bool hO = false, hT = false, hS = false;
                        int onid = 0, tsid = 0, sid = 0;
                        if (parseDvbUrl(ref, hO, onid, hT, tsid, hS, sid)) {
                            for (size_t i = 0; i < services.size(); ++i) {
                                const auto& sv = services[i];
                                if ((!hO || sv.onid == onid) && (!hT || sv.tsid == tsid) && (!hS || sv.sid == sid)) {
                                    idx = (int)i + 1;
                                    break;
                                }
                            }
                        }
                    }
                    out.o->v.k = Val::Int;
                    out.o->v.i = idx;
                }
            } else if (name == "BSI" && params && params->kids.size() >= 5) {
                // ES 202 184 §11.10.8.3: BSI(serviceIndex, networkId, origNetworkId, transportStreamId, serviceId)
                int64_t idx = 0;
                Res oNid = outVar(1, 16, 226), oOnid = outVar(2, 16, 226), oTsid = outVar(3, 16, 226), oSid = outVar(4, 16, 226);
                if (callInt(params->kids[0], idx) && oNid.o && oOnid.o && oTsid.o && oSid.o) {
                    ok = true;
                    if (idx >= 1 && (size_t)(idx - 1) < services.size()) {
                        const auto& sv = services[(size_t)(idx - 1)];
                        oNid.o->v.k = Val::Int;  oNid.o->v.i = sv.nid ? sv.nid : sv.onid;
                        oOnid.o->v.k = Val::Int; oOnid.o->v.i = sv.onid;
                        oTsid.o->v.k = Val::Int; oTsid.o->v.i = sv.tsid;
                        oSid.o->v.k = Val::Int;  oSid.o->v.i = sv.sid;
                    } else {
                        oNid.o->v.k = Val::Int;  oNid.o->v.i = -1;
                        oOnid.o->v.k = Val::Int; oOnid.o->v.i = -1;
                        oTsid.o->v.k = Val::Int; oTsid.o->v.i = -1;
                        oSid.o->v.k = Val::Int;  oSid.o->v.i = -1;
                    }
                }
            } else if (name == "SES" && params && params->kids.size() >= 5) {
                // ES 202 184 §11.10.7.5: SES(string, startIndex, searchString, stringResult, stringPosition)
                std::string input, sep;
                int64_t startIdx = 0;
                Res oStr = outVar(3, 17, 227), oPos = outVar(4, 16, 226);
                if (callStr(params->kids[0], input) && callInt(params->kids[1], startIdx) &&
                    callStr(params->kids[2], sep) && sep.size() <= 256 && oStr.o && oPos.o) {
                    if (!takeStepBytes(input.size() + sep.size())) break;
                    ok = true;
                    if (input.empty()) {
                        oStr.o->v.k = Val::Str; oStr.o->v.s.clear();
                        oPos.o->v.k = Val::Int; oPos.o->v.i = -1;
                    } else {
                        const int64_t clamped = std::max<int64_t>(1, std::min<int64_t>(startIdx, (int64_t)input.size()));
                        if (sep.empty()) {
                            oStr.o->v.k = Val::Str; oStr.o->v.s.clear();
                            oPos.o->v.k = Val::Int; oPos.o->v.i = clamped;
                        } else {
                            const size_t start0 = (size_t)(clamped - 1);
                            const size_t pos = input.find(sep, start0);
                            if (pos != std::string::npos) {
                                std::string part = input.substr(start0, pos - start0);
                                if (part.size() > lim.stringBytes) part.resize(lim.stringBytes);
                                oStr.o->v.k = Val::Str; oStr.o->v.s = std::move(part);
                                oPos.o->v.k = Val::Int; oPos.o->v.i = (int64_t)(pos + sep.size() + 1);
                            } else {
                                oStr.o->v.k = Val::Str; oStr.o->v.s.clear();
                                oPos.o->v.k = Val::Int; oPos.o->v.i = -1;
                            }
                        }
                    }
                }
            } else if (name == "CTO" && params && params->kids.size() >= 3) {
                std::string gid, p;
                int64_t objNum = 0;
                Res out = outVar(2, 18, 228);
                if (callStr(params->kids[0], gid) && callInt(params->kids[1], objNum) && out.o && resolveGroupPath(gid, baseId(ctx), p)) {
                    out.o->v.k = Val::Obj;
                    out.o->v.s = std::move(p);
                    out.o->v.n = (int)objNum;
                    ok = true;
                }
            }
            const bool known = (name == "Rnd" || name == "GSI" || name == "BSI" || name == "SES" || name == "CTO");
            if (!known && !warnedProgs.count(name)) { warnedProgs.insert(name); note("resident program not supported: " + name); st.unsupported++; }
            if (K(1)) { Res sres = resolve(*K(1), ctx); if (sres.o) { sres.o->v.k = Val::Bool; sres.o->v.i = ok; } }
            break;
        }
        case 142: {   // GetEngineSupport: only the features this engine really has are answered "yes"
            if (!K(0) || !K(1)) break;
            std::string f; Res out = resolve(*K(1), ctx);
            if (!getStr(*K(0), ctx, f) || !out.o) break;
            static const char* yes[] = {"UKEngineProfile", "DSMCC", "MHEGProfile"};
            bool s = false;
            for (const char* y : yes) if (f.find(y) != std::string::npos) s = true;
            out.o->v.k = Val::Bool; out.o->v.i = s;
            break;
        }
        default:
            st.unsupported++;
            if (!warned.count((int)a.tag)) { warned.insert((int)a.tag); char b[64]; snprintf(b, sizeof b, "action %u not supported", a.tag); note(b); }
        }
    }

    // ---- events
    void dispatch(const Event& e) {
        Group* src = byGid(e.gid);
        if (!src) return;
        if (e.type == evContentAvailable) {
            auto it = src->objs.find(e.obj);
            if (it == src->objs.end() || it->second.contentGen != e.contentGen) return;
        }
        std::vector<WorkItem> work;
        collectMatchingEffects(e, work);
        if (run) runWork(work);
    }
    // ---- Hotspot / PushButton: arrow keys move a highlight to the nearest item in that direction, Select raises IsSelected on it, a click selects the item under the pointer
    void setFocus(Group& g, int num) {
        if (g.focus == num) return;
        if (g.focus) post(g, g.focus, evHighlightOff);
        g.focus = num;
        if (num) post(g, num, evHighlightOn);
    }
    void interact(Group& g, int key) {
        std::vector<int> items;
        for (int n : g.order) if (interactible(g.objs[n])) items.push_back(n);
        if (items.empty()) { g.focus = 0; return; }
        auto cur = g.objs.find(g.focus);
        if (cur == g.objs.end() || !interactible(cur->second)) g.focus = 0;
        if (key == MhegKeys::Select) { if (g.focus) post(g, g.focus, evSelected); return; }
        if (key < MhegKeys::Up || key > MhegKeys::Right) return;
        if (!g.focus) { setFocus(g, items[0]); return; }
        const Object& c = g.objs[g.focus];
        const double cx = c.x + c.w / 2.0, cy = c.y + c.h / 2.0;
        int best = 0; double bd = 1e18;
        for (int n : items) {
            if (n == g.focus) continue;
            const Object& o = g.objs[n];
            const double dx = o.x + o.w / 2.0 - cx, dy = o.y + o.h / 2.0 - cy;
            const bool ok = key == MhegKeys::Up ? dy < 0 && -dy >= std::abs(dx) / 2 : key == MhegKeys::Down ? dy > 0 && dy >= std::abs(dx) / 2 :
                            key == MhegKeys::Left ? dx < 0 && -dx >= std::abs(dy) / 2 : dx > 0 && dx >= std::abs(dy) / 2;
            const double d = dx * dx + dy * dy;
            if (ok && d < bd) { bd = d; best = n; }
        }
        if (best) setFocus(g, best);
    }
    void click(Group& g, int x, int y) {
        int hit = 0;
        for (int n : g.order) { const Object& o = g.objs[n]; if (interactible(o) && x >= o.x && x < o.x + o.w && y >= o.y && y < o.y + o.h) hit = n; }   // topmost wins
        if (hit) { setFocus(g, hit); post(g, hit, evSelected); }
    }
    MhegRender renderRaw() const {
        size_t used = 0;
        return renderRaw(lim.frameBytes, used);
    }
    MhegRender renderRaw(size_t frameBudget, size_t& usedBytes) const {
        MhegRender r;
        usedBytes = 0;
        if (sc) {
            int a, b;
            if (pair2(kid(*sc->objs.at(0).node, 52), a, b) && a > 0 && b > 0 && a <= 4096 && b <= 4096) { r.width = a; r.height = b; }
        }
        if (sc && sc->focus) { auto f = sc->objs.find(sc->focus); if (f != sc->objs.end() && interactible(f->second)) { r.focus = f->first; r.focusX = f->second.x; r.focusY = f->second.y; r.focusW = f->second.w; r.focusH = f->second.h; } }
        for (Group* g : {app.get(), sc.get()}) {
            if (!g) continue;
            for (int n : g->order) {
                const Object& o = g->objs.at(n);
                if (interactible(o)) r.interactive++;
                if (o.tag == 20) r.links++;
                if (o.tag >= 9 && o.tag <= 11) r.programs++;
                if (!o.active || (o.tag != 22 && o.tag != 25 && o.tag != 29)) continue;
                if (o.w <= 0 || o.h <= 0) continue;   // hidden 0x0 data objects must not consume visible frame budget
                MhegDrawOp op;
                op.object = n; op.x = o.x; op.y = o.y; op.w = o.w; op.h = o.h;
                if (o.tag == 25) {
                    op.kind = MhegDrawOp::Rectangle; op.fill = o.fill; op.line = o.line;
                    if (const MhegNode* lw = kid(*o.node, 82)) op.lineWidth = (int)berInt(lw->value);
                } else if (o.tag == 29) {
                    op.kind = MhegDrawOp::Text; op.textColour = o.tcol;
                    if (!o.ref.empty()) {
                        if (o.ref.size() <= frameBudget - usedBytes) {
                            op.ref = o.ref;
                            usedBytes += o.ref.size();
                        } else {
                            op.missing = true;
                        }
                    }
                    if (!op.missing && !o.text.empty()) {
                        const size_t take = utf8PrefixLen(o.text.data(), o.text.size(), lim.stringBytes);
                        if (take <= frameBudget - usedBytes) {
                            op.text.assign(o.text.data(), take);
                            usedBytes += take;
                        } else {
                            op.missing = true;
                        }
                    } else if (!op.missing && !o.ref.empty()) {
                        std::string p;
                        if (usedBytes < frameBudget && resolveGroupPath(o.ref, baseId(g), p)) {
                            if (auto d = getFileRef(p)) {
                                const size_t take = utf8PrefixLen(reinterpret_cast<const char*>(d->data()), d->size(), lim.stringBytes);
                                if (take <= frameBudget - usedBytes) {
                                    op.text.assign(d->begin(), d->begin() + (ptrdiff_t)take);
                                    usedBytes += take;
                                } else {
                                    op.missing = true;
                                }
                            } else {
                                op.missing = true;
                            }
                        } else {
                            op.missing = true;
                        }
                    }
                    if (const MhegNode* j = kid(*o.node, 87)) op.hJust = (int)berInt(j->value);
                    if (const MhegNode* j = kid(*o.node, 88)) op.vJust = (int)berInt(j->value);
                    if (const MhegNode* w = kid(*o.node, 91)) op.wrap = !w->value.empty() && w->value[0];
                    if (const MhegNode* f = kid(*o.node, 43)) { std::string fs(f->value.begin(), f->value.end()); size_t d = fs.find('.'); if (d != std::string::npos) op.fontSize = atoi(fs.c_str() + d + 1); }
                } else {
                    op.kind = MhegDrawOp::Bitmap;
                    std::string p;
                    if (!o.ref.empty()) {
                        if (o.ref.size() <= frameBudget - usedBytes) {
                            op.ref = o.ref;
                            usedBytes += o.ref.size();
                        } else {
                            op.missing = true;
                        }
                    }
                    if (!op.missing && !o.ref.empty()) {
                        if (usedBytes < frameBudget && resolveGroupPath(o.ref, baseId(g), p)) {
                            if (auto d = getFileRef(p); d && d->size() <= frameBudget - usedBytes) {
                                op.image = *d;
                                usedBytes += d->size();
                            } else {
                                op.missing = true;
                            }
                        } else {
                            op.missing = true;
                        }
                    }
                }
                r.ops.push_back(std::move(op));
            }
        }
        return r;
    }
    void step(uint64_t t) {
        now = t;
        actionsLeft = lim.actionsPerStep; eventsLeft = lim.eventsPerStep; transLeft = lim.transitionsPerStep; stepBytesLeft = lim.stepBytes;
        if (!run) return;
        checkAllPendingContent();
        for (Group* g : {app.get(), sc.get()}) {
            if (!g) continue;
            std::vector<int> due;
            for (auto& kv : g->timers) if (kv.second <= now) due.push_back(kv.first);
            std::sort(due.begin(), due.end());
            for (int id : due) { g->timers.erase(id); post(*g, 0, evTimer, 1, id); }
        }
        for (int k : keys) { if (sc) interact(*sc, k); if (sc && sc->inputReg != 0) post(*sc, 0, evUserInput, 1, k); }
        keys.clear();
        for (auto& c : clicks) if (sc) click(*sc, c.first, c.second);
        clicks.clear();
        while (run && !q.empty()) {
            if (--eventsLeft < 0) { note("runaway: too many events in one step, application stopped"); run = false; break; }
            Event e = std::move(q.front());
            q.pop_front();
            st.events++;
            dispatch(e);
            dead.clear();
        }
        if (!run) q.clear();
    }
};

MhegEngine::MhegEngine(Fetch fetch, MhegLimits lim) : p_(new Impl) { p_->fetch = std::move(fetch); p_->lim = lim; }
MhegEngine::~MhegEngine() = default;

void MhegEngine::setServices(std::vector<MhegServiceInfo> services, int currentIndex) {
    p_->services = std::move(services);
    p_->currentService = currentIndex;
}

bool MhegEngine::start(const std::string& entry, uint64_t nowMs) {
    Impl& s = *p_;
    s.app.reset(); s.sc.reset(); s.q.clear(); s.keys.clear(); s.clicks.clear(); s.run = false; s.now = nowMs;
    s.needContentCheck = false; s.lockCount = 0; s.haveLockedFrame = false;
    auto g = s.loadGroup(normId(entry), false);
    if (!g) return false;
    s.app = std::move(g);
    s.run = true;
    s.actionsLeft = s.lim.actionsPerStep; s.eventsLeft = s.lim.eventsPerStep; s.transLeft = s.lim.transitionsPerStep; s.stepBytesLeft = s.lim.stepBytes;
    s.startGroup(*s.app);
    step(nowMs);
    return true;
}
void MhegEngine::key(int code) { if (p_->run && p_->keys.size() < 64) p_->keys.push_back(code); }
void MhegEngine::click(int x, int y) { if (p_->run && p_->clicks.size() < 16) p_->clicks.push_back({x, y}); }
void MhegEngine::invalidateFiles() { p_->files.clear(); p_->needContentCheck = true; }
void MhegEngine::step(uint64_t nowMs) { p_->step(nowMs); }
bool MhegEngine::running() const { return p_->run; }
std::string MhegEngine::scene() const { return p_->sc ? p_->sc->id : std::string(); }
const MhegStats& MhegEngine::stats() const { return p_->st; }
const std::vector<std::string>& MhegEngine::log() const { return p_->logv; }

std::string MhegEngine::variableText(const std::string& group, int object) const {
    Impl& s = *p_;
    Group* g = s.byId(normId(group));
    if (!g) return std::string();
    auto it = g->objs.find(object);
    if (it == g->objs.end()) return std::string();
    const Val& v = it->second.v;
    if (v.k == Val::Int) return std::to_string(v.i);
    if (v.k == Val::Bool) return v.i ? "true" : "false";
    if (v.k == Val::Str) return v.s;
    return std::string();
}

MhegRender MhegEngine::render() const {
    if (p_->lockCount > 0 && p_->haveLockedFrame) return p_->lockedFrame;
    return p_->renderRaw();
}

} // namespace dect2
