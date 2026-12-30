// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HbbTV applications (app/tv/hbbtv_logic): which one a service offers, which addresses may be loaded (never this computer or its network), the
// same for what a page loads (the content rules, tried with std::regex), and when an open page closes. No page is opened.
#include "tv/hbbtv_logic.h"
#include "tv/hbbtv_screen.h"
#include <regex>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static AitApplication app(int id, int control, int priority, const std::string& base = "https://tv.example.com/", const std::string& path = "a") {
    AitApplication a;
    a.orgId = 0x17; a.appId = id; a.controlCode = control; a.priority = priority; a.baseUrl = base; a.initialPath = path;
    return a;
}
static TsSnapshot snapshot(std::vector<AitTable> tables) {
    TsSnapshot ts;
    TsService s;
    s.id = 100; s.havePmt = true;
    PmtData d;
    d.esPid = 0x300; d.ait = true;
    s.interactive.push_back(d);
    ts.services.push_back(s);
    auto data = std::make_shared<TsDataSnapshot>();
    data->ait = std::move(tables);
    ts.data = data;
    return ts;
}
static AitTable table(int pid, int type, std::vector<AitApplication> apps) { AitTable t; t.pid = pid; t.appType = type; t.apps = std::move(apps); return t; }

struct FakeViewer : hbbtv::Viewer {
    std::string url, channel;
    bool shown = false, works = true;
    int closes = 0;
    void open(const std::string& u, const std::string& c) override { url = u; channel = c; shown = works; }
    bool isOpen() const override { return shown; }
    void close() override { shown = false; closes++; }
};

int main() {
    using hbbtv::publicWebAddress;
    // ---- addresses
    for (const char* ok : {"http://hbbtv.example.com/", "https://tv.example.com:8443/a?b=http://127.0.0.1/#c", "HTTPS://TV.Example.COM", "http://example.com?x@y", "http://8.8.8.8/", "http://100.63.0.1/", "http://100.128.0.1/",
                           "http://172.15.0.1/", "http://172.32.0.1/", "http://10.example.com/", "http://mylocal.tv/", "http://a.example.com./"})
        CHECK(publicWebAddress(ok), "a public address passes: %s", ok);
    for (const char* bad : {
             "", "http://", "https:///x", "http:/example.com/", "ftp://example.com/", "file:///etc/passwd", "javascript:alert(1)", "data:text/html,x", "about:blank", "ws://example.com/", "example.com",
             "http://localhost/", "http://LOCALHOST:8080/", "http://localhost./", "http://a.localhost/", "http://router/", "http://router./", "http://printer.local/", "http://printer.LOCAL./", "http://nas.lan/", "http://x.home.arpa/", "http://x.internal/",
             "http://127.0.0.1/", "http://127.9.9.9:80/", "http://0.0.0.0/", "http://10.0.0.1/", "http://172.16.0.1/", "http://172.31.255.255/", "http://192.168.1.1/", "http://169.254.169.254/", "http://100.64.0.1/", "http://100.127.255.255/",
             "http://224.0.0.1/", "http://239.255.255.250/", "http://255.255.255.255/", "http://198.18.0.1/", "http://192.0.0.1/", "http://127.0.0.1./",
             "http://2130706433/", "http://0x7f000001/", "http://0x7f.0.0.1/", "http://0177.0.0.1/", "http://127.1/", "http://127.0.1/", "http://8.8.8.010/", "http://8.8.8.0x8/", "http://8.8.8/", "http://8.8.8.8.8/", "http://8.8.8.256/", "http://example.1/", "http://x.0x/",
             "http://[::1]/", "http://[fd00::1]/", "http://[fe80::1]/", "http://[::ffff:127.0.0.1]/", "http://[::ffff:7f00:1]/", "http://[2606:4700::1111]/", "http://[::]/",
             "http://example.com@127.0.0.1/", "http://user:pw@example.com/", "http://user@example.com/", "http://example.com:80@127.0.0.1/", "http://example.com\\@127.0.0.1/", "http://127.0.0.1\\.example.com/",
             "http://example.com:/", "http://example.com:8a/", "http://a..com/", "http://.example.com/", "http://exam%70le.com/", "http://127%2e0.0.1/", "http://\xE2\x91\xA0.example.com/", "http://127\xE3\x80\x82""0.0.1/", "http://exa\tmple.com/", " http://example.com/", "http://example.com/\n"})
        CHECK(!publicWebAddress(bad), "refused: %s", bad);

    // ---- the content rules: the same split for addresses as WebKit normalises them (lower case, plain numbers, always with a '/')
    std::vector<std::regex> rules;
    const std::string json = hbbtv::contentRules(), key = "\"url-filter\":\"";
    for (size_t p = json.find(key); p != std::string::npos; p = json.find(key, p + 1)) {
        std::string f;
        for (size_t i = p + key.size(); json[i] != '"'; i++) { if (json[i] == '\\') i++; f += json[i]; }
        rules.emplace_back(f);
    }
    auto blocked = [&](const std::string& u) { for (const auto& r : rules) if (std::regex_search(u, r)) return true; return false; };
    CHECK(rules.size() > 20, "the rules are read (%zu)", rules.size());
    for (const char* u : {"http://localhost/", "ws://localhost:8073/ws", "https://a.localhost/", "http://router/x", "http://printer.local:631/", "http://printer.local./", "http://x.home.arpa/", "http://127.0.0.1/", "http://127.0.0.1:8080/", "http://10.1.2.3/",
                          "http://172.16.0.1/", "http://172.29.0.1/", "http://172.31.0.1/", "http://192.168.0.1/", "http://169.254.1.1/", "http://100.64.0.1/", "http://100.99.0.1/", "http://100.119.0.1/", "http://100.127.0.1/", "http://0.0.0.0/",
                          "http://224.0.0.1/", "http://239.1.1.1/", "http://255.255.255.255/", "http://[::1]/", "http://[fd00::1]:80/", "http://u:p@127.0.0.1/", "http://u@192.168.0.1/", "http://203.0.113.9/", "http://198.19.0.1/"})
        CHECK(blocked(u), "blocked for the page: %s", u);
    for (const char* u : {"http://hbbtv.example.com/", "https://tv.example.com:8443/a?b=http://127.0.0.1/", "http://example.com/http://localhost/", "http://8.8.8.8/", "http://100.63.0.1/", "http://100.128.0.1/", "http://172.15.0.1/", "http://172.32.0.1/",
                          "http://10.example.com/", "http://10.1.2.3.example.com/", "http://mylocal.tv/", "http://223.1.1.1/", "http://localhost.example.com/"})
        CHECK(!blocked(u), "the page may load: %s", u);

    // ---- which application
    hbbtv::App a;
    auto chosen = [&](std::vector<AitTable> t) { a = {}; return hbbtv::chooseApp(snapshot(std::move(t)), 100, a) ? a.appId : -1; };
    CHECK(chosen({table(0x300, 0x10, {app(1, 2, 9), app(2, 1, 1), app(3, 1, 5), app(4, 1, 5), app(5, 7, 99)})}) == 3 && a.autostart && a.url == "https://tv.example.com/a" && a.orgId == 0x17, "autostart before present, then the priority, then the order (%d)", a.appId);
    CHECK(chosen({table(0x300, 0x10, {app(1, 2, 1), app(2, 2, 9), app(3, 4, 99)})}) == 2 && !a.autostart, "present by priority when none starts by itself");
    CHECK(chosen({table(0x301, 0x10, {app(1, 1, 1)}), table(0x300, 0x01, {app(2, 1, 1)})}) == -1, "another service's AIT and other types do not count");
    CHECK(chosen({table(0x300, 0x10, {app(1, 1, 9, "http://192.168.1.1/"), app(2, 1, 8, "", "startup"), app(3, 1, 7, "https://x.example.com", "@127.0.0.1/"), app(4, 2, 1)})}) == 4, "local, carousel and disguised addresses are passed over");
    CHECK(!hbbtv::chooseApp(snapshot({table(0x300, 0x10, {app(1, 1, 1)})}), 101, a) && !hbbtv::chooseApp(TsSnapshot(), 100, a), "no such service, nothing received");

    // ---- when an open page closes
    const TsSnapshot on = snapshot({table(0x300, 0x10, {app(1, 1, 1), app(2, 2, 1)})});
    const hbbtv::Context here = {1, "DVB-T", 100, 474000000, true};
    FakeViewer v;
    hbbtv::Session s(v);
    auto start = [&] { hbbtv::App x; return hbbtv::chooseApp(on, 100, x) && s.open(here, x, "One"); };
    auto closesOn = [&](const hbbtv::Context& c, const TsSnapshot& ts) { if (!start()) return false; const int n = v.closes; s.update(c, ts); return !s.isOpen() && !v.shown && v.closes == n + 1; };
    CHECK(start() && v.url == "https://tv.example.com/a" && v.channel == "One" && s.app().appId == 1, "a page opens");
    s.update(here, on); s.update(here, on);
    CHECK(s.isOpen(), "it stays open while nothing changes");
    hbbtv::Context c = here; c.receiver = 2; CHECK(closesOn(c, on), "another receiver closes it");
    c = here; c.modeFamily = "DVB-T2"; CHECK(closesOn(c, on), "another mode closes it");
    c = here; c.serviceId = 101; CHECK(closesOn(c, on), "another service closes it");
    c = here; c.frequencyHz = 482000000; CHECK(closesOn(c, on), "another frequency closes it");
    c = here; c.running = false; CHECK(closesOn(c, on), "stopping closes it");
    CHECK(closesOn(here, snapshot({table(0x300, 0x10, {})})), "an empty AIT withdraws it");
    CHECK(closesOn(here, snapshot({table(0x300, 0x10, {app(2, 1, 1)})})), "an AIT without it withdraws it");
    CHECK(closesOn(here, snapshot({table(0x300, 0x10, {app(1, 4, 1)})})), "the kill code withdraws it");
    TsSnapshot noAit = on; noAit.services[0].interactive.clear();
    CHECK(closesOn(here, noAit), "a PMT without an AIT withdraws it");
    start();
    s.update(here, TsSnapshot()); s.update(here, snapshot({})); s.update(here, snapshot({table(0x300, 0x10, {app(1, 2, 1)})}));
    CHECK(s.isOpen(), "tables not received yet, or autostart turned into present, do not");
    const int before = v.closes;
    v.shown = false; s.update(here, on);
    CHECK(!s.isOpen() && v.closes == before, "a page that closed itself");
    c = here; c.running = false;
    hbbtv::App local; local.url = "http://127.0.0.1/";
    v.url.clear();
    CHECK(!s.open(here, local, "") && !s.open(c, a, "") && v.url.empty(), "a local address, or a stopped receiver, never reaches the viewer");
    v.works = false;
    CHECK(!start() && !s.isOpen(), "no page came up");

    // the page over the picture: where it goes, when it has to hide
    {
        using hbbtv::Rect;
        const Rect wide = hbbtv::screenIn({10, 20, 1000, 450}), tall = hbbtv::screenIn({10, 20, 320, 400}), none = hbbtv::screenIn({0, 0, 100, -5});
        CHECK(wide.w == 800 && wide.h == 450 && wide.x == 110 && wide.y == 20, "a wide box: 16:9 in its middle (%.0f %.0f %.0f %.0f)", wide.x, wide.y, wide.w, wide.h);
        CHECK(tall.w == 320 && tall.h == 180 && tall.x == 10 && tall.y == 130, "a tall box: 16:9 in its middle (%.0f %.0f %.0f %.0f)", tall.x, tall.y, tall.w, tall.h);
        CHECK(!hbbtv::inView(none, {0, 0, 1000, 1000}), "no room, no page");
        CHECK(hbbtv::shared(wide, {900, 460, 200, 200}) > 0 && hbbtv::shared(wide, {300, 100, 5, 5}) > 0, "a window over a corner or inside covers the page");
        CHECK(hbbtv::shared(wide, {910, 20, 100, 450}) == 0 && hbbtv::shared(wide, {110, 470, 800, 50}) == 0, "a window beside or below it does not");
        CHECK(hbbtv::inView(wide, {110, 20, 800, 450}) && hbbtv::inView({8, 8, 1280, 720}, {4, 4, 1276, 716}), "on view, also with the padding of the full-screen window");
        CHECK(!hbbtv::inView(wide, {110, 20, 800, 300}) && !hbbtv::inView(wide, {2000, 20, 800, 450}), "scrolled out of its panel, partly or whole: hidden");
    }
    return testSummary("hbbtv");
}
