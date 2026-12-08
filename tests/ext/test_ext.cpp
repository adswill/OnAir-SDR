// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The extension interface with the test module compiled in: every hook reaches it, and private things do not.
#include "module/seen.h"
#include "dect2/automation/engine.h"
#include "dect2/ext/extension.h"
#include "server/ext/ext_server.h"
#include <cstdio>
#include <filesystem>

static int gFail = 0;
#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); gFail++; } } while (0)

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

    // onair-server: the subcommand hand-off, start (with secret storage) and stop
    const std::string dir = (std::filesystem::temp_directory_path() / "onair-test-ext").string();
    std::filesystem::create_directories(dir);
    char a0[] = "onair-server", a1[] = "ext-test", a2[] = "--port";
    char* own[] = {a0, a1};
    char* other[] = {a0, a2};
    CHECK(serverext::command(2, own, dir, "test") == 0);
    CHECK(serverext::command(2, other, dir, "test") == -1);
    serverext::start(dir, "test");
    serverext::stop();
    for (const char* k : {"command", "serverStart", "host", "serverStop"}) CHECK(extSeen()[k] == 1);
    std::filesystem::remove_all(dir);

    printf(gFail ? "%d failed\n" : "ok\n", gFail);
    return gFail ? 1 : 0;
}
