// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The extension interface with the test module compiled in: every hook reaches it, and private things do not.
#include "module/seen.h"
#include "dect2/adsb/adsb_manoeuvre.h"
#include "dect2/automation/engine.h"
#include "dect2/common/file_done.h"
#include "dect2/ext/extension.h"
#include "dect2/ham/ham_log.h"
#include "dect2/source/iq_record.h"
#include "server/ext/ext_server.h"
#include "core/src/net/netcompat.h"
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>

static int gFail = 0;
#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); gFail++; } } while (0)

// A server on this computer: takes one request, keeps it and answers with `reply`.
struct OneShot {
    dect2::sock_t ls = dect2::kBadSock;
    int port = 0;
    std::string request, reply;
    std::atomic<bool> hit{false}, quit{false};
    std::thread th;
    explicit OneShot(std::string answer) : reply(std::move(answer)) {
        dect2::netInit();
        ls = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t n = sizeof a;
        if (bind(ls, (sockaddr*)&a, sizeof a) == 0 && listen(ls, 1) == 0 && getsockname(ls, (sockaddr*)&a, &n) == 0) port = ntohs(a.sin_port);
        th = std::thread([this] {
            while (!quit) {
                if (dect2::sockWait(ls, false, 50) <= 0) continue;
                const dect2::sock_t c = accept(ls, nullptr, nullptr);
                hit = true;
                char b[4096];
                size_t want = std::string::npos;
                while (request.size() < want) {
                    const int got = (int)dect2::sockRecv(c, b, sizeof b);
                    if (got <= 0) break;
                    request.append(b, (size_t)got);
                    const size_t end = request.find("\r\n\r\n"), len = request.find("Content-Length: ");
                    if (end != std::string::npos) want = end + 4 + (len < end ? (size_t)std::atoi(request.c_str() + len + 16) : 0);
                }
                dect2::sockSend(c, reply.data(), reply.size());
                dect2::sockClose(c);
                return;
            }
        });
    }
    void stop() { quit = true; if (th.joinable()) th.join(); }
    ~OneShot() { stop(); dect2::sockClose(ls); }
    std::string url() const { return "http://127.0.0.1:" + std::to_string(port) + "/"; }
};

static void testHttps() {
    const std::string body = std::string("password=hunter2\0\r\n@tail", 24);
    OneShot other("HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
    OneShot first("HTTP/1.1 307 Temporary Redirect\r\nLocation: " + other.url() + "\r\nContent-Length: 4\r\nConnection: close\r\n\r\nmove");
    const auto r = onair_ext::httpsRequest("POST", first.url(), body, "application/octet-stream", {"Authorization: Bearer token123"}, "test", 10, 1000, true);
    first.stop();
    other.stop();
    CHECK(r.status == 307 && r.location == other.url() && r.body == "move");
    CHECK(!other.hit);
    CHECK(first.request.find("Authorization: Bearer token123\r\n") != std::string::npos);
    CHECK(first.request.size() > body.size() && first.request.compare(first.request.size() - body.size(), body.size(), body) == 0);
    // plain http is refused outside tests
    CHECK(onair_ext::httpsRequest("GET", other.url(), "", "", {}, "test", 5, 100).status == 0);

#ifndef _WIN32
    // a stand-in curl that notes its arguments: neither the body nor a header may be among them
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "onair-test-ext-curl";
    fs::create_directories(dir);
    std::ofstream(dir / "curl") << "#!/bin/sh\nprintf '%s\\n' \"$@\" > \"$(dirname \"$0\")/args\"\ncat >/dev/null\ncat <&3 >/dev/null\nprintf 'HTTP/1.1 204 No Content\\r\\n\\r\\n'\n";
    fs::permissions(dir / "curl", fs::perms::owner_all);
    const std::string path = std::getenv("PATH") ? std::getenv("PATH") : "";
    setenv("PATH", (dir.string() + ":" + path).c_str(), 1);
    const auto f = onair_ext::httpsRequest("POST", "https://example.invalid/", "password=hunter2", "", {"Authorization: Bearer token123"}, "test", 10, 100);
    setenv("PATH", path.c_str(), 1);
    std::ifstream in(dir / "args");
    const std::string args((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    CHECK(f.status == 204);
    CHECK(!args.empty() && args.find("hunter2") == std::string::npos && args.find("token123") == std::string::npos);
    CHECK(args.find("-L\n") == std::string::npos);
    fs::remove_all(dir);
#endif
}

int main() {
    auto& e = onair_ext::extension();
    onair_ext::Host h;
    e.start(h);
    e.tick();
    e.topBar();
    e.settingsPanel();
    e.pictureSaved({"p.png", "SSTV", "picture"});
    e.exportWritten({"a.csv", "ADS-B", "adsb"});
    onair_ext::UpdateNotice n;
    CHECK(e.updateNotice(n) && n.text == "test notice");
    e.shutdown();

    // the top bar: nothing to show counts as no widget at all; a module without the question always shows
    CHECK(onair_ext::topBarShown(e));
    extSeen()["hideTopBar"] = 1;
    CHECK(!onair_ext::topBarShown(e));
    onair_ext::Extension plain;
    CHECK(!onair_ext::topBarShown(plain));
    plain.topBar = [] {};
    CHECK(onair_ext::topBarShown(plain));
    for (const char* k : {"start", "tick", "topBar", "settingsPanel", "pictureSaved", "exportWritten", "updateNotice", "shutdown"}) CHECK(extSeen()[k] == 1);

    // exports: message and call lists are never shareable, unknown names neither
    CHECK(onair_ext::exportShareable("sonde"));
    for (const char* k : {"dmr_msgs", "dmr_calls", "aprs-messages", "kaws-chat", "aero_messages", "acars", "lbj", "mesh-packets", "csv", "unknown"}) CHECK(!onair_ext::exportShareable(k));

    // watchlist hits: no summary, nothing from message or word lists
    dect2::watchlist::Hit hit;
    hit.kind = "aircraft"; hit.type = "adsb.aircraft"; hit.ident = "ABC123"; hit.summary = "secret text";
    onair_ext::EventNote note;
    CHECK(onair_ext::noteOfHit(hit, note) && note.label == "aircraft ABC123");
    hit.kind = "words";
    CHECK(!onair_ext::noteOfHit(hit, note));
    hit.kind = "frequency"; hit.type = "pager.message";
    CHECK(!onair_ext::noteOfHit(hit, note));

    // events from the automation engine
    namespace au = dect2::automation;
    au::global().setListener([&](const au::Event& ev) { onair_ext::EventNote x; if (onair_ext::noteOfEvent(ev, x)) e.event(x); },
                             au::familyBit(au::FSignal) | au::familyBit(au::FDsc) | au::familyBit(au::FImage) | au::familyBit(au::FMsg));
    CHECK(au::wants(au::FImage));
    au::Event pic("image.done");
    pic.str("satellite", "NOAA 19");
    au::emit(std::move(pic));
    CHECK(extSeen()["event"] == 1 && extLast() == "NOAA 19");
    au::Event msg("msg.navtex");
    msg.str("text", "secret text");
    au::emit(std::move(msg));
    au::emit(au::Event("image.done"));   // not from a satellite
    CHECK(extSeen()["event"] == 1);
    au::emit(au::Event("dsc.incident"));
    CHECK(extSeen()["event"] == 2);
    au::global().setListener({}, 0);

    // an aircraft emergency keeps its squawk, taken from the text the detector really writes
    for (int squawk : {7500, 7600, 7700, 0}) {
        dect2::AdsbManoeuvreWatch watch;
        dect2::AdsbManState st;
        st.hex = "4CA123"; st.t = 1; st.squawk = squawk; st.emergency = squawk ? 0 : 2;
        std::vector<dect2::AdsbManAlert> alerts;
        watch.add(st, alerts);
        CHECK(alerts.size() == 1);
        au::Event em("insight.adsb_emergency");
        em.str("key", st.hex).str("text", alerts.empty() ? std::string() : alerts[0].text);
        onair_ext::EventNote x;
        CHECK(onair_ext::noteOfEvent(em, x) && x.label == "aircraft 4CA123" && x.code == (squawk ? std::to_string(squawk) : std::string()));
    }

    // onair-server: the subcommand hand-off, start (with secret storage) and stop
    const std::string dir = (std::filesystem::temp_directory_path() / "onair-test-ext").string();
    std::filesystem::create_directories(dir);
    char a0[] = "onair-server", a1[] = "ext-test", a2[] = "--port";
    char* own[] = {a0, a1};
    char* other[] = {a0, a2};
    CHECK(serverext::command(2, own, dir, "test") == 0);
    CHECK(serverext::command(2, other, dir, "test") == -1);
    CHECK(serverext::limitedWanted(dir, "test"));
    serverext::limitedReady(5, "p");
    CHECK(extSeen()["limitedWanted"] == 1 && extSeen()["limitedReady"] == 1 && extLast() == "5 p");
    serverext::start(dir, "test");
    // finished files: a real writer reports its file; audio is kept back by the server
    std::string err;
    const std::string adi = dir + "/log.adi";
    CHECK(dect2::ham::Logbook().save(adi, err));
    CHECK(extSeen()["fileCompleted"] == 1 && extLast() == "logbook " + adi);
    dect2::filedone::done("a.wav", "audio");
    CHECK(extSeen()["fileCompleted"] == 1);
    CHECK(onair_ext::broadcastMode(dect2::recordingModeId(23)) && onair_ext::broadcastMode("fm") && !onair_ext::broadcastMode("p25") && !onair_ext::broadcastMode("dvb"));
    serverext::stop();
    dect2::filedone::done("b.sigmf-data", "iq");
    CHECK(extSeen()["fileCompleted"] == 1);
    for (const char* k : {"command", "serverStart", "host", "serverStop"}) CHECK(extSeen()[k] == 1);
    std::filesystem::remove_all(dir);

    testHttps();

    printf(gFail ? "%d failed\n" : "ok\n", gFail);
    return gFail ? 1 : 0;
}
