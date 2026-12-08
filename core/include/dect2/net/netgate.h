// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The one gate for network use in incognito mode. Off (the default): everything passes, nothing changes.
// On: only this computer and private LAN addresses (radios) are reachable, and TCP servers listen on this computer only.
// Sockets reach it through netcompat.h (netgate::connect, bind, resolve, sockSendTo); tools/gate/netgate_check.py fails on a raw call.
#pragma once
#include <string>

namespace dect2::netgate {
bool active();
void set(bool incognito);                       // the app sets it once, before anything starts; tests switch it back
bool nameAllowed(const std::string& host);      // may this name be looked up at all (a public name would go to a DNS server)
bool hostAllowed(const std::string& host);      // for libraries that connect by themselves: every address of host is local or private
bool uriAllowed(const std::string& uri);        // "ip:192.168.2.1", "tcp://host:port", "usb:" (no network)
bool argsAllowed(const std::string& args);      // driver arguments "driver=remote,remote=tcp://host": every address in them
bool urlAllowed(const std::string& url);        // HTTP helpers (curl, NSURLSession, WinHTTP): this computer only, so no redirect can leave it
// Another program (browser, helper, plugin, notification) is outside the gate, so incognito starts none. False in incognito, and counted
// so the window can say so instead of doing nothing.
bool programAllowed();
unsigned refusedPrograms();
inline constexpr const char* kNoProgram = "Opening other programs and web links is off in incognito.";
}
