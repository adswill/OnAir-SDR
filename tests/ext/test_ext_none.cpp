// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Without an extension module every hook is empty: nothing is shown, nothing is taken over. Links against nothing.
#include "app/ext/extension.h"
#include "server/ext/ext_server.h"
#include <cstdio>

#ifdef ONAIR_HAS_EXT
#error this test is built without a module
#endif

int main() {
    char a0[] = "onair-server", a1[] = "ext-test";
    char* argv[] = {a0, a1};
    const bool ok = !ext::hasTopBar() && !ext::settingsTitle() && serverext::command(2, argv, ".", "test") == -1 && !serverext::limitedWanted(".", "test");
    ext::shutdown();
    ext::topBar();
    ext::settingsPanel();
    ext::pictureSaved("p", "s");
    ext::exportWritten("p", "adsb");
    ext::updateNotice();
    serverext::limitedReady(1, "p");
    serverext::start(".", "test");
    serverext::stop();
    puts(ok ? "ok" : "FAIL");
    return ok ? 0 : 1;
}
