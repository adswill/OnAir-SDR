// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "hbbtv_logic.h"
#include <algorithm>
#include <vector>

namespace hbbtv {
namespace {
constexpr int kHbbTv = 0x0010;

bool digits(const std::string& s) { return !s.empty() && std::all_of(s.begin(), s.end(), [](char c) { return c >= '0' && c <= '9'; }); }

bool publicIpv4(const std::vector<std::string>& part) {
    if (part.size() != 4) return false;
    int v[4];
    for (int i = 0; i < 4; i++) {
        if (!digits(part[i]) || part[i].size() > 3 || (part[i].size() > 1 && part[i][0] == '0')) return false;   // 010 is octal to a browser
        v[i] = std::stoi(part[i]);
        if (v[i] > 255) return false;
    }
    const int a = v[0], b = v[1], c = v[2];
    if (a == 0 || a == 10 || a == 127 || a >= 224) return false;                                  // this network, private, loopback, multicast and reserved
    if ((a == 100 && b >= 64 && b < 128) || (a == 169 && b == 254)) return false;                 // carrier NAT, link-local
    if ((a == 172 && b >= 16 && b < 32) || (a == 192 && b == 168)) return false;                  // private
    if ((a == 192 && b == 0 && (c == 0 || c == 2)) || (a == 192 && b == 88 && c == 99)) return false;   // protocol assignments, documentation, 6to4 relay
    if ((a == 198 && (b == 18 || b == 19)) || (a == 198 && b == 51 && c == 100) || (a == 203 && b == 0 && c == 113)) return false;   // benchmarks, documentation
    return true;
}

// names that are only ever answered by the local network (RFC 6761, 6762, 8375 and what routers use)
constexpr const char* kLocalNames[] = {"localhost", "local", "localdomain", "internal", "intranet", "lan", "home", "corp", "private", "home.arpa"};

bool publicHost(std::string h) {
    if (!h.empty() && h.back() == '.') h.pop_back();   // "localhost." is localhost
    if (h.empty() || h.size() > 253) return false;
    std::vector<std::string> part(1);
    for (char c : h) {
        if (c == '.') { part.emplace_back(); continue; }
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_')) return false;   // also '%', '[', '\\', and anything a browser would map to another letter
        part.back() += c;
    }
    for (const std::string& p : part) if (p.empty() || p.size() > 63) return false;
    const std::string& last = part.back();
    if (digits(last) || last.compare(0, 2, "0x") == 0) return publicIpv4(part);   // a browser reads a host that ends in a number as an address
    if (part.size() < 2) return false;
    for (const std::string l : kLocalNames) if (h == l || (h.size() > l.size() && h.compare(h.size() - l.size() - 1, std::string::npos, "." + l) == 0)) return false;
    return true;
}

const dect2::TsService* service(const dect2::TsSnapshot& ts, int id) {
    for (const auto& s : ts.services) if (s.id == id) return &s;
    return nullptr;
}

// f(table) for every HbbTV table on the service's AIT PIDs
template <class F> void hbbTvTables(const dect2::TsSnapshot& ts, const dect2::TsService& s, F f) {
    if (!ts.data) return;
    for (const auto& t : ts.data->ait)
        if (t.appType == kHbbTv && std::any_of(s.interactive.begin(), s.interactive.end(), [&](const dect2::PmtData& d) { return d.ait && d.esPid == t.pid; })) f(t);
}

bool offered(const dect2::AitApplication& a) { return a.controlCode == 1 || a.controlCode == 2; }   // autostart, present
}  // namespace

bool publicWebAddress(const std::string& url) {
    for (unsigned char c : url) if (c <= 0x20 || c == 0x7F) return false;   // a browser drops some of these, so the host would be another one
    std::string low = url.substr(0, url.find("://") == std::string::npos ? 0 : url.find("://") + 3);
    for (char& c : low) if (c >= 'A' && c <= 'Z') c += 32;
    if (low != "http://" && low != "https://") return false;
    std::string host = url.substr(low.size(), url.find_first_of("/?#", low.size()) - low.size());
    for (char& c : host) if (c >= 'A' && c <= 'Z') c += 32;
    const size_t colon = host.find(':');   // "user:password@" fails as a port, "user@" as a host
    if (colon != std::string::npos) {
        const std::string port = host.substr(colon + 1);
        if (!digits(port) || port.size() > 5) return false;
        host.resize(colon);
    }
    return publicHost(host);
}

std::string contentRules() {
    // after "scheme://", up to the ':' or '/' that ends the host. WebKit's filters know no '|' and no {n}
    const std::string n = "[0-9]+", dn = "\\\\." + n;
    std::vector<std::string> hosts = {"[^./:]+\\\\.?", "\\\\[.*\\\\]"};   // a name without a dot, IPv6 literals
    for (const std::string l : kLocalNames) {
        std::string e;
        for (char c : l) e += c == '.' ? std::string("\\\\.") : std::string(1, c);
        hosts.push_back("([^/:]*\\\\.)?" + e + "\\\\.?");
    }
    for (const char* a : {"0", "10", "127", "22[4-9]", "2[3-5][0-9]"}) hosts.push_back(a + dn + dn + dn);
    for (const char* ab : {"100\\\\.6[4-9]", "100\\\\.[7-9][0-9]", "100\\\\.1[01][0-9]", "100\\\\.12[0-7]", "169\\\\.254", "172\\\\.1[6-9]", "172\\\\.2[0-9]", "172\\\\.3[01]",
                           "192\\\\.168", "198\\\\.1[89]"}) hosts.push_back(ab + dn + dn);
    for (const char* abc : {"192\\\\.0\\\\.0", "192\\\\.0\\\\.2", "192\\\\.88\\\\.99", "198\\\\.51\\\\.100", "203\\\\.0\\\\.113"}) hosts.push_back(abc + dn);
    std::string o = "[";
    for (const std::string& h : hosts) o += (o.size() > 1 ? "," : "") + ("{\"trigger\":{\"url-filter\":\"^[a-z]+://([^/]*@)?" + h + "[:/]\"},\"action\":{\"type\":\"block\"}}");
    return o + "]";
}

bool chooseApp(const dect2::TsSnapshot& ts, int serviceId, App& out) {
    const dect2::TsService* s = service(ts, serviceId);
    if (!s) return false;
    const dect2::AitApplication* best = nullptr;
    hbbTvTables(ts, *s, [&](const dect2::AitTable& t) {
        for (const auto& a : t.apps) {
            const std::string url = dect2::aitLaunchUrl(a);
            if (!offered(a) || !dect2::aitUrlIsWeb(url) || !publicWebAddress(url)) continue;
            if (!best || a.controlCode < best->controlCode || (a.controlCode == best->controlCode && a.priority > best->priority)) best = &a;
        }
    });
    if (!best) return false;
    out = {best->orgId, best->appId, best->name, dect2::aitLaunchUrl(*best), best->controlCode == 1};
    return true;
}

bool withdrawn(const dect2::TsSnapshot& ts, int serviceId, const App& app) {
    const dect2::TsService* s = service(ts, serviceId);
    if (!s || !s->havePmt) return false;
    if (std::none_of(s->interactive.begin(), s->interactive.end(), [](const dect2::PmtData& d) { return d.ait; })) return true;
    bool known = false, there = false;
    hbbTvTables(ts, *s, [&](const dect2::AitTable& t) {
        known = true;
        for (const auto& a : t.apps) there = there || (a.orgId == app.orgId && a.appId == app.appId && offered(a));
    });
    return known && !there;
}

bool Session::open(const Context& c, const App& app, const std::string& channel) {
    close();
    if (!c.running || !publicWebAddress(app.url)) return false;
    viewer_.open(app.url, channel);
    at_ = c;
    app_ = app;
    open_ = viewer_.isOpen();
    return open_;
}

void Session::update(const Context& now, const dect2::TsSnapshot& ts) {
    if (!open_) return;
    if (!viewer_.isOpen()) { open_ = false; return; }   // the page closed itself
    if (now != at_ || withdrawn(ts, at_.serviceId, app_)) close();
}

void Session::close() {
    if (open_) viewer_.close();
    open_ = false;
}

}  // namespace hbbtv
