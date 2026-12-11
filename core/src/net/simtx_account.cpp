// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See dect2/net/simtx_account.h. JSON over https through httpsOnce (WinHTTP on Windows, the curl program elsewhere).
#include "dect2/net/simtx_account.h"
#include "dect2/automation/json_mini.h"
#include "dect2/net/https_once.h"
#include <algorithm>
#include <chrono>
#include <cstdlib>

#ifndef ONAIR_VERSION
#define ONAIR_VERSION "dev"
#endif

namespace dect2::simtx {

namespace json = dect2::automation::json;

namespace {
long long nowMs() { return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

std::string q(const std::string& s) { return "\"" + json::escape(s) + "\""; }

// the service's error words, or the HTTP status
std::string why(int status, const std::string& reply) {
    json::Value v;
    std::string e;
    if (json::parse(reply, v, e)) {
        const std::string m = v.str("message"), c = v.str("code");
        if (!m.empty()) return m;
        if (!c.empty()) return c;
    }
    return status ? "HTTP " + std::to_string(status) : "no answer from the SimTX account service";
}
std::string code(const std::string& reply) {
    json::Value v; std::string e;
    return json::parse(reply, v, e) ? v.str("code") : std::string();
}
} // namespace

std::string uuidBytes(const std::string& t) {
    std::string out;
    int hi = -1;
    for (char c : t) {
        if (c == '-') continue;
        int d = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
        if (d < 0) return {};
        if (hi < 0) hi = d; else { out += (char)(hi * 16 + d); hi = -1; }
    }
    return out.size() == 16 && hi < 0 ? out : std::string();
}

bool Account::call(const std::string& method, const std::string& path, const std::string& body, bool auth, int& status, std::string& reply, std::string& err) {
    HttpsOnceRequest r;
    r.method = method;
    r.url = base + path;
    r.body = body;
    r.contentType = body.empty() ? "" : "application/json";
    r.userAgent = std::string("OnAir-SDR/") + ONAIR_VERSION;
    r.headers.push_back("Accept: application/json");
    r.maxReply = 1 << 20;
    r.plainLoopback = base.compare(0, 17, "http://127.0.0.1:") == 0;
    if (auth) {
        std::string tok;
        if (!access(tok, err)) return false;
        r.headers.push_back("Authorization: Bearer " + tok);
    }
    HttpsOnceReply a = httpsOnce(r);
    if (auth && a.status == 401 && code(a.body) == "credential_invalid") {   // refresh once and repeat
        std::string tok;
        { std::lock_guard<std::mutex> lk(mu_); accessUntilMs_ = 0; }
        if (!access(tok, err)) return false;
        r.headers.back() = "Authorization: Bearer " + tok;
        a = httpsOnce(r);
    }
    status = a.status;
    reply = a.body;
    if (a.status == 0) { err = "no answer from the SimTX account service" + (a.detail.empty() ? std::string() : " (" + a.detail + ")"); return false; }
    return true;
}

bool Account::startLogin(DeviceAuth& out, std::string& err) {
    int st = 0; std::string rep;
    if (!call("POST", "/api/v1/device/authorizations", "{\"clientName\":" + q(clientName) + ",\"scope\":\"game.transmit\"}", false, st, rep, err)) return false;
    json::Value v; std::string e;
    if (st != 201 || !json::parse(rep, v, e)) { err = "sign-in could not start: " + why(st, rep); return false; }
    out.deviceCode = v.str("deviceCode");
    out.userCode = v.str("userCode");
    out.uri = v.str("verificationUri");
    out.uriComplete = v.str("verificationUriComplete", out.uri);
    out.intervalSec = std::max(5, (int)v.num("interval", 5));
    out.expiresInSec = (int)v.num("expiresIn", 600);
    if (out.deviceCode.empty() || out.userCode.empty()) { err = "sign-in could not start: the answer had no code"; return false; }
    return true;
}

int Account::pollLogin(DeviceAuth& a, std::string& err) {
    int st = 0; std::string rep;
    if (!call("POST", "/api/v1/device/token", "{\"deviceCode\":" + q(a.deviceCode) + "}", false, st, rep, err)) return 0;   // the network: try again
    json::Value v; std::string e;
    json::parse(rep, v, e);
    if (st == 200) {
        std::lock_guard<std::mutex> lk(mu_);
        access_ = v.str("accessCredential");
        refresh_ = v.str("refreshCredential");
        accessUntilMs_ = nowMs() + (long long)(v.num("expiresIn", 600) - 30) * 1000;
        loaded_ = true;
        if (saveRefresh) saveRefresh(refresh_);
        return access_.empty() ? -1 : 1;
    }
    const std::string c = v.str("code");
    if (const json::Value* fe = v.get("fieldErrors")) { const int iv = atoi(fe->str("interval").c_str()); if (iv > 0) a.intervalSec = iv; }
    if (c == "authorization_pending" || c == "slow_down") return 0;
    err = c == "expired_token" ? "the sign-in code expired: start again" : c == "access_denied" ? "sign-in was denied" : "sign-in failed: " + why(st, rep);
    return -1;
}

bool Account::refreshLocked(std::string& err) {
    if (!loaded_) { loaded_ = true; if (loadRefresh && refresh_.empty()) refresh_ = loadRefresh(); }
    if (refresh_.empty()) { err = "not signed in to SimTX"; return false; }
    HttpsOnceRequest r;
    r.method = "POST";
    r.url = base + "/api/v1/device/refresh";
    r.body = "{\"refreshCredential\":" + q(refresh_) + "}";
    r.contentType = "application/json";
    r.userAgent = std::string("OnAir-SDR/") + ONAIR_VERSION;
    r.plainLoopback = base.compare(0, 17, "http://127.0.0.1:") == 0;
    const HttpsOnceReply a = httpsOnce(r);
    json::Value v; std::string e;
    if (a.status == 200 && json::parse(a.body, v, e) && !v.str("accessCredential").empty()) {
        access_ = v.str("accessCredential");
        refresh_ = v.str("refreshCredential", refresh_);   // it rotates: keep the new one at once
        accessUntilMs_ = nowMs() + (long long)(v.num("expiresIn", 600) - 30) * 1000;
        if (saveRefresh) saveRefresh(refresh_);
        return true;
    }
    if (a.status == 401) {   // revoked, expired or reused: sign in again
        refresh_.clear(); access_.clear();
        if (saveRefresh) saveRefresh("");
        err = "the SimTX sign-in has expired: sign in again";
    } else err = a.status ? "SimTX sign-in refresh failed: " + why(a.status, a.body) : "no answer from the SimTX account service";
    return false;
}

bool Account::access(std::string& token, std::string& err) {
    std::lock_guard<std::mutex> lk(mu_);   // one refresh at a time: two with the same refresh credential revoke the session
    if (access_.empty() || nowMs() >= accessUntilMs_) { if (!refreshLocked(err)) return false; }
    token = access_;
    return true;
}

bool Account::signedIn() {
    std::lock_guard<std::mutex> lk(mu_);
    if (!loaded_) { loaded_ = true; if (loadRefresh && refresh_.empty()) refresh_ = loadRefresh(); }
    return !refresh_.empty();
}

void Account::signOut() {
    std::lock_guard<std::mutex> lk(mu_);
    access_.clear(); refresh_.clear(); accessUntilMs_ = 0; loaded_ = true;
    if (saveRefresh) saveRefresh("");
}

bool Account::servers(std::vector<ServerEntry>& out, std::string& err) {
    int st = 0; std::string rep;
    if (!call("GET", "/api/v1/servers?include=features", "", true, st, rep, err)) return false;
    json::Value v; std::string e;
    if (st != 200 || !json::parse(rep, v, e)) { err = "no server list: " + why(st, rep); return false; }
    out.clear();
    if (const json::Value* a = v.get("servers"))
        for (const auto& s : a->a) {
            ServerEntry x;
            x.id = s.str("serverId"); x.name = s.str("displayName", x.id); x.host = s.str("host"); x.port = (int)s.num("port");
            x.description = s.str("description");
            if (const json::Value* f = s.get("features")) for (const auto& n : f->a) if (n.s == "stations.v1") x.stations = true;
            if (!x.host.empty() && x.port > 0) out.push_back(std::move(x));
        }
    return true;
}

bool Account::stations(std::vector<StationEntry>& out, std::string& err) {
    int st = 0; std::string rep;
    if (!call("GET", "/api/v1/stations", "", true, st, rep, err)) return false;
    json::Value v; std::string e;
    if (st != 200 || !json::parse(rep, v, e)) { err = "no station list: " + why(st, rep); return false; }
    out.clear();
    if (const json::Value* a = v.get("stations"))
        for (const auto& s : a->a) {
            StationEntry x;
            x.id = s.str("stationId"); x.name = s.str("name"); x.callsign = s.str("callsign"); x.kind = s.str("kind");
            if (const json::Value* l = s.get("location")) { x.latDeg = l->num("latitudeDeg"); x.lonDeg = l->num("longitudeDeg"); }
            if (const json::Value* an = s.get("antennas"))
                for (const auto& n : an->a) x.antennas.push_back({n.str("antennaId"), n.str("name"), n.str("type"), n.num("heightMeters")});
            if (!x.id.empty() && s.str("state", "ACTIVE") != "DEORBITED") out.push_back(std::move(x));
        }
    return true;
}

bool Account::gameTicket(const std::string& serverId, const std::string& role, const std::string& stationId, const std::string& antennaId,
                         std::string& ticket, std::string& err) {
    std::string body = "{\"serverId\":" + q(serverId) + ",\"role\":" + q(role);
    if (!stationId.empty()) body += ",\"stationId\":" + q(stationId);
    if (!antennaId.empty()) body += ",\"antennaId\":" + q(antennaId);
    body += "}";
    int st = 0; std::string rep;
    if (!call("POST", "/api/v1/game-tickets", body, true, st, rep, err)) return false;
    json::Value v; std::string e;
    if (st != 201 || !json::parse(rep, v, e) || v.str("ticket").empty()) { err = "no game ticket: " + why(st, rep); return false; }
    ticket = v.str("ticket");
    return true;
}

} // namespace dect2::simtx
