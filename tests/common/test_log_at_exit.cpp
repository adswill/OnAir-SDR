// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A line logged while the program exits (a helper thread that is still looking for radio libraries, here a static destructor that runs after
// every function-local static is gone) must not end it: on macOS a destroyed mutex throws, and the process was aborted after its work was done.
#include "dect2/common/verbose_log.h"

struct Late { ~Late() { dect2::diagLog("logged at exit"); } };
static Late late;   // made before the log's own statics, so destroyed after them

int main() {
    dect2::diagLog("logged while running");
    return 0;
}
