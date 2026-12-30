// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The HbbTV application of a TV service, without any window or system code: which application to offer, which addresses it may load, and when
// an open one has to close. The address comes from the air, so it is untrusted: only public http and https hosts pass, never this computer or
// its network.
#pragma once
#include "dect2/tv/ts.h"
#include <cstdint>
#include <string>

namespace hbbtv {

// http or https, and a host that can only be a public one: a name with a dot that is not reserved for local use, or a plain public IPv4 address.
// Refused: user info, IPv6 literals of any kind, and an IPv4 address spelled any other way than four decimal numbers.
// A public name whose DNS entry is a local address passes: names are not looked up here.
bool publicWebAddress(const std::string& url);

// The rules of a WKContentRuleList (JSON) that keep whatever a page loads (pictures, scripts, fetch, web sockets) off this computer and its
// network. They match the address after WebKit has normalised it, so odd spellings are plain numbers by then.
std::string contentRules();

struct App {
    uint32_t orgId = 0;
    int appId = 0;
    std::string name, url;
    bool autostart = false;
};

// The application to offer for a service: HbbTV (type 0x10) on the AIT PIDs of its PMT, with a public web address; autostart before present,
// then the higher priority, then the order of the table. False: there is none.
bool chooseApp(const dect2::TsSnapshot& ts, int serviceId, App& out);

// An application is withdrawn when the service's AIT was received and no longer offers it (gone, or destroy / kill / disabled), or when the
// service no longer has an AIT. While nothing is known (no PMT or AIT received yet) it is not.
bool withdrawn(const dect2::TsSnapshot& ts, int serviceId, const App& app);

// What the picture under the page belongs to. Any difference closes the page. frequencyHz is the tuned channel, not one a loop corrects.
struct Context {
    int receiver = 0;
    std::string modeFamily;
    int serviceId = -1;
    int64_t frequencyHz = 0;
    bool running = false;
    bool operator==(const Context&) const = default;
};

struct Viewer {
    virtual ~Viewer() = default;
    virtual void open(const std::string& url, const std::string& channel) = 0;
    virtual bool isOpen() const = 0;
    virtual void close() = 0;
};

class Session {
public:
    explicit Session(Viewer& v) : viewer_(v) {}
    bool open(const Context& c, const App& app, const std::string& channel);   // false: not running, not a public address, or no page came up
    void update(const Context& now, const dect2::TsSnapshot& ts);              // every frame
    void close();
    bool isOpen() const { return open_ && viewer_.isOpen(); }
    const App& app() const { return app_; }

private:
    Viewer& viewer_;
    bool open_ = false;
    Context at_;
    App app_;
};

// The viewer of this system (hbbtv_view.h)
Viewer& systemViewer();

}  // namespace hbbtv
