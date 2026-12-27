// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The stations of a DAB ensemble as JSON and back (dect2/dab/dab_remote.h)
#include "dect2/dab/dab_remote.h"
#include "dect2/net/api_policy.h"
#include "dect2/results/web_import.h"
#include <cmath>

namespace dect2 {

namespace {

using webimport::JN;

constexpr size_t kMaxSubs = 64, kMaxServices = 256, kMaxComps = 16, kMaxLabels = 16, kMaxText = 1024;

std::string num(long long v) { return std::to_string(v); }
const char* tf(bool b) { return b ? "true" : "false"; }

long long intOf(const JN* j, long long def) {
    if (!j || j->k != JN::Num || !std::isfinite(j->num)) return def;
    return j->isInt ? j->i : (long long)j->num;
}
bool boolOf(const JN* j, bool def) { return j && j->k == JN::Bool ? j->b : def; }
std::string textOf(const JN* j) { return j && j->k == JN::Str ? j->str.substr(0, kMaxText) : std::string(); }
int inRange(long long v, long long lo, long long hi, int def) { return v < lo || v > hi ? def : (int)v; }

}  // namespace

std::string dabStationsJson(const DabEnsemble& e, int selected) {
    std::string o = std::string("{\"valid\":") + tf(e.valid) + ",\"eid\":" + num(e.eid) + ",\"label\":" + apipol::jsonString(e.label) + ",\"utc\":" + num(e.utc) +
                    ",\"selected\":" + num(selected) + ",\"subs\":[";
    bool first = true;
    for (const auto& kv : e.subs) {
        const DabSubchannel& s = kv.second;
        const auto fec = e.subFec.find(kv.first);
        o += std::string(first ? "" : ",") + "{\"id\":" + num(s.id) + ",\"start\":" + num(s.start) + ",\"size\":" + num(s.size) + ",\"eep\":" + tf(s.eep) + ",\"option\":" + num(s.option) +
             ",\"level\":" + num(s.level) + ",\"uepIndex\":" + num(s.uepIndex) + ",\"bitrate\":" + num(s.bitrate) + ",\"fec\":" + num(fec == e.subFec.end() ? -1 : fec->second) + "}";
        first = false;
    }
    o += "],\"services\":[";
    first = true;
    for (const auto& kv : e.services) {
        const DabService& s = kv.second;
        o += std::string(first ? "" : ",") + "{\"sid\":" + num(s.sid) + ",\"label\":" + apipol::jsonString(s.label) + ",\"caId\":" + num(s.caId) + ",\"pty\":" + num(s.pty) +
             ",\"ptyDynamic\":" + tf(s.ptyDynamic) + ",\"language\":" + num(s.language) + ",\"userApp\":" + num(s.userApp) + ",\"dmbProfile\":" + num(s.dmbProfile) +
             ",\"dls\":" + apipol::jsonString(s.dls) + ",\"comps\":[";
        first = false;
        bool fc = true;
        for (const DabComponent& c : s.comps) {
            o += std::string(fc ? "" : ",") + "{\"tmid\":" + num(c.tmid) + ",\"ascty\":" + num(c.ascty) + ",\"dscty\":" + num(c.dscty) + ",\"sub\":" + num(c.subId) + ",\"scid\":" + num(c.scid) +
                 ",\"primary\":" + tf(c.primary) + ",\"ca\":" + tf(c.ca) + "}";
            fc = false;
        }
        o += "],\"compLabels\":[";
        fc = true;
        for (const auto& l : s.compLabels) {
            o += std::string(fc ? "" : ",") + "{\"scids\":" + num(l.first) + ",\"label\":" + apipol::jsonString(l.second) + "}";
            fc = false;
        }
        o += "]}";
    }
    return o + "]}";
}

bool dabStationsParse(const std::string& json, DabEnsemble& out, int& selected) {
    JN j;
    if (!webimport::parse(json, j) || j.k != JN::Obj) return false;
    const JN* valid = j.get("valid");
    const JN* subs = j.get("subs");
    const JN* svcs = j.get("services");
    if (!valid || valid->k != JN::Bool || !subs || subs->k != JN::Arr || !svcs || svcs->k != JN::Arr) return false;
    DabEnsemble e;
    e.valid = valid->b;
    e.eid = (uint16_t)inRange(intOf(j.get("eid"), 0), 0, 0xFFFF, 0);
    e.label = textOf(j.get("label"));
    e.utc = intOf(j.get("utc"), 0);
    for (size_t i = 0; i < subs->a.size() && i < kMaxSubs; i++) {
        const JN& x = subs->a[i];
        if (x.k != JN::Obj) continue;
        const int id = inRange(intOf(x.get("id"), -1), 0, 63, -1);
        if (id < 0) continue;
        DabSubchannel s;
        s.id = id;
        s.start = inRange(intOf(x.get("start"), 0), 0, 863, 0);
        s.size = inRange(intOf(x.get("size"), 0), 0, 864, 0);
        s.eep = boolOf(x.get("eep"), true);
        s.option = inRange(intOf(x.get("option"), 0), 0, 7, 0);
        s.level = inRange(intOf(x.get("level"), 0), 0, 4, 0);
        s.uepIndex = inRange(intOf(x.get("uepIndex"), 0), 0, 63, 0);
        s.bitrate = inRange(intOf(x.get("bitrate"), 0), 0, 2000, 0);
        e.subs[id] = s;
        const int fec = inRange(intOf(x.get("fec"), -1), 0, 3, -1);
        if (fec >= 0) e.subFec[id] = fec;
    }
    for (size_t i = 0; i < svcs->a.size() && i < kMaxServices; i++) {
        const JN& x = svcs->a[i];
        if (x.k != JN::Obj) continue;
        const long long sid = intOf(x.get("sid"), -1);
        if (sid < 0 || sid > 0xFFFFFFFFll) continue;
        DabService s;
        s.sid = (uint32_t)sid;
        s.label = textOf(x.get("label"));
        s.caId = inRange(intOf(x.get("caId"), 0), 0, 7, 0);
        s.pty = inRange(intOf(x.get("pty"), -1), 0, 31, -1);
        s.ptyDynamic = boolOf(x.get("ptyDynamic"), false);
        s.language = inRange(intOf(x.get("language"), -1), 0, 255, -1);
        s.userApp = inRange(intOf(x.get("userApp"), -1), 0, 0x7FF, -1);
        s.dmbProfile = inRange(intOf(x.get("dmbProfile"), 0), 0, 255, 0);
        s.dls = textOf(x.get("dls"));
        const JN* comps = x.get("comps");
        if (comps && comps->k == JN::Arr)
            for (size_t k = 0; k < comps->a.size() && k < kMaxComps; k++) {
                const JN& y = comps->a[k];
                if (y.k != JN::Obj) continue;
                DabComponent c;
                c.tmid = inRange(intOf(y.get("tmid"), 0), 0, 3, 0);
                c.ascty = inRange(intOf(y.get("ascty"), -1), 0, 63, -1);
                c.dscty = inRange(intOf(y.get("dscty"), -1), 0, 63, -1);
                c.subId = inRange(intOf(y.get("sub"), -1), 0, 63, -1);
                c.scid = inRange(intOf(y.get("scid"), -1), 0, 4095, -1);
                c.primary = boolOf(y.get("primary"), true);
                c.ca = boolOf(y.get("ca"), false);
                s.comps.push_back(c);
            }
        const JN* labels = x.get("compLabels");
        if (labels && labels->k == JN::Arr)
            for (size_t k = 0; k < labels->a.size() && k < kMaxLabels; k++) {
                const JN& y = labels->a[k];
                if (y.k != JN::Obj) continue;
                const int scids = inRange(intOf(y.get("scids"), -1), 0, 15, -1);
                if (scids >= 0) s.compLabels[scids] = textOf(y.get("label"));
            }
        e.services[s.sid] = std::move(s);
    }
    out = std::move(e);
    selected = inRange(intOf(j.get("selected"), -1), -2, 63, -1);
    return true;
}

}  // namespace dect2
