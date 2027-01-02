// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/source/radio_settings.h"
#include "dect2/mcp/mcp.h"
#include "dect2/source/converter.h"
#include "dect2/source/if_receiver.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace dect2 {
namespace {

bool number(const std::string& s, double& v) {
    char* e = nullptr;
    v = std::strtod(s.c_str(), &e);
    return e && e != s.c_str() && *e == 0 && std::isfinite(v);
}
std::string text(double v) { char b[48]; std::snprintf(b, sizeof b, "%.10g", v); return b; }
bool isExtra(const std::string& k) { return k == "decim" || k == convKeyPreset() || k == convKeyLo() || k == convKeyMode() || k == convKeyPpm() || k == convKeyInvert() ||
                                            k == convKeyIf() || k == convKeyControl() || k == convKeyAddress() || k == convKeyRig() || k == convKeyShown(); }
const char* typeName(RadioSetting::Type t) { return t == RadioSetting::Bool ? "bool" : t == RadioSetting::Choice ? "choice" : t == RadioSetting::Number ? "number" : "text"; }

bool checkExtra(const std::string& k, const std::string& v, RadioChange& out, std::string& err) {
    double x = 0;
    if (k == "decim") {
        if (!v.empty() && v != "1" && v != "2" && v != "4" && v != "8" && v != "16") { err = "decim must be 1, 2, 4, 8 or 16"; return false; }
        out.restart = true;
        out.value = v == "1" ? "" : v;
        return true;
    }
    if (v.empty()) return true;
    if (k == convKeyAddress() || k == convKeyRig()) {   // where this computer connects to: not for a client to choose
        err = k + " is set on the server";
        return false;
    }
    if (k == convKeyControl() && v != "net" && v != "rig" && v != "hand") { err = k + " must be net, rig or hand"; return false; }
    if ((k == convKeyIf() || k == convKeyShown()) && (!number(v, x) || !(x > 0))) { err = k + " must be a number above 0"; return false; }
    if (k == convKeyPreset() && !findConverterPreset(v)) { err = "no such converter: " + v; return false; }
    if (k == convKeyMode() && v != "add" && v != "sub" && v != "high") { err = std::string(convKeyMode()) + " must be add, sub or high"; return false; }
    if (k == convKeyInvert() && v != "0" && v != "1") { err = std::string(convKeyInvert()) + " must be 0 or 1"; return false; }
    if ((k == convKeyLo() || k == convKeyPpm()) && (!number(v, x) || (k == convKeyLo() && x < 0))) { err = k + " must be a number"; return false; }
    return true;
}

}   // namespace

bool knownRadioKey(const std::vector<RadioSetting>& settings, const std::string& key) {
    for (const RadioSetting& s : settings) if (s.key == key) return true;
    return isExtra(key);
}

bool checkRadioSetting(const DeviceInfo& d, const std::string& key, const std::string& value, RadioChange& out, std::string& err) {
    out = RadioChange();
    out.key = key;
    out.value = value;
    if (key == radioBiasKey()) {
        if (!d.hasBiasTee) { err = "this radio has no bias tee"; return false; }
        if (!value.empty() && value != "0" && value != "1") { err = "bias_tee must be true or false"; return false; }
        if (value.empty()) out.value = "0";
        return true;
    }
    if (isExtra(key)) return checkExtra(key, value, out, err);
    for (const RadioSetting& r : d.settings) {
        if (r.key != key) continue;
        out.restart = r.restart;
        if (r.secret) { err = key + " is a password: it is set on the server"; return false; }
        if (value.empty()) { out.value = r.def; return true; }
        double v = 0;
        switch (r.type) {
        case RadioSetting::Bool:
            if (value != "0" && value != "1") { err = key + " must be 0 or 1"; return false; }
            return true;
        case RadioSetting::Choice: {
            std::string all;
            for (const std::string& c : r.values) { if (c == value) return true; all += (all.empty() ? "" : ", ") + c; }
            err = key + " must be one of: " + all;
            return false;
        }
        case RadioSetting::Number:
            if (!number(value, v)) { err = key + " must be a number"; return false; }
            if (r.maxV > r.minV && (v < r.minV || v > r.maxV)) { err = key + " must be from " + text(r.minV) + " to " + text(r.maxV) + (r.unit.empty() ? "" : " " + r.unit); return false; }
            out.value = text(v);
            return true;
        case RadioSetting::Text:
            if (value.size() > 200 || value.find_first_of("\r\n") != std::string::npos) { err = key + " must be one line of at most 200 characters"; return false; }
            return true;
        }
    }
    err = "this radio has no setting \"" + key + "\"";
    return false;
}

std::string radioInfoJson(const RadioInfo& r, uint64_t seq) {
    using mcp::Json;
    Json o = Json::object();
    o.setNum("seq", (double)seq).setNum("deviceIndex", r.deviceIndex).setStr("device", r.device).setBool("hasBiasTee", r.hasBiasTee).setBool("biasTee", r.biasTee);
    Json list = Json::array(), devs = Json::array(), extra = Json::object();
    for (const RadioSetting& s : r.settings) {
        Json j = Json::object();
        j.setStr("key", s.key).setStr("type", typeName(s.type)).setStr("label", s.label).setStr("help", s.help).setStr("def", s.def).setBool("restart", s.restart);
        const auto it = r.values.find(s.key);
        if (s.secret) j.setBool("secret", true).setBool("set", it != r.values.end());   // a password stays on the server
        else j.setStr("value", it != r.values.end() ? it->second : s.def);
        if (s.type == RadioSetting::Choice) {
            Json v = Json::array(), n = Json::array();
            for (const std::string& x : s.values) v.push(Json::string(x));
            for (const std::string& x : s.names) n.push(Json::string(x));
            j.set("values", v); j.set("names", n);
        }
        if (s.type == RadioSetting::Number) j.setNum("min", s.minV).setNum("max", s.maxV).setNum("step", s.step).setStr("unit", s.unit);
        list.push(j);
    }
    for (const auto& kv : r.values) if (isExtra(kv.first)) extra.setStr(kv.first, kv.second);
    for (const auto& d : r.devices) devs.push(Json::object().setNum("index", d.first).setStr("name", d.second));
    o.set("settings", list); o.set("extra", extra); o.set("devices", devs);
    return o.dump();
}

bool parseRadioInfo(const std::string& json, RadioInfo& out) {
    using mcp::Json;
    out = RadioInfo();
    Json o;
    std::string err;
    if (!mcp::parseJson(json, o, err) || !o.isObj()) return false;
    const Json* list = o.get("settings");
    if (!list || !list->isArr()) return false;
    out.deviceIndex = (int)std::max(-1.0, std::min(1e6, o.numOr("deviceIndex", -1)));
    out.device = o.strOr("device");
    out.hasBiasTee = o.boolOr("hasBiasTee", false);
    out.biasTee = o.boolOr("biasTee", false);
    for (const Json& j : list->arr) {
        RadioSetting s;
        s.key = j.strOr("key");
        if (s.key.empty()) continue;
        const std::string t = j.strOr("type");
        s.type = t == "choice" ? RadioSetting::Choice : t == "number" ? RadioSetting::Number : t == "text" ? RadioSetting::Text : RadioSetting::Bool;
        s.label = j.strOr("label", s.key); s.help = j.strOr("help"); s.def = j.strOr("def"); s.unit = j.strOr("unit");
        s.restart = j.boolOr("restart", false); s.secret = j.boolOr("secret", false);
        s.minV = j.numOr("min", 0); s.maxV = j.numOr("max", 0); s.step = j.numOr("step", 0);
        if (const Json* v = j.get("values")) for (const Json& x : v->arr) s.values.push_back(x.str);
        if (const Json* n = j.get("names")) for (const Json& x : n->arr) s.names.push_back(x.str);
        s.names.resize(s.values.size());   // the rows read both lists by the same number
        if (s.type == RadioSetting::Choice && s.values.empty()) continue;
        const std::string v = j.strOr("value", s.def);
        if (!s.secret && v != s.def) out.values[s.key] = v;
        out.settings.push_back(s);
    }
    if (const Json* e = o.get("extra")) for (const auto& kv : e->obj) if (isExtra(kv.first) && kv.second.isStr() && !kv.second.str.empty()) out.values[kv.first] = kv.second.str;
    if (const Json* d = o.get("devices")) for (const Json& j : d->arr) out.devices.push_back({(int)std::max(-1.0, std::min(1e6, j.numOr("index", -1))), j.strOr("name")});
    out.valid = true;
    return true;
}

}   // namespace dect2
