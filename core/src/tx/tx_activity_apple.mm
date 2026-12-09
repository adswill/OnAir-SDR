// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tx/tx_activity.h"
#import <Foundation/Foundation.h>
#include <mutex>

namespace dect2 {

namespace {
std::mutex gMu;
int gCount = 0;
id gActivity = nil;
}

// A signal being sent is user-visible work that has no slack: no App Nap, no hard timer coalescing, and the machine does not sleep under it.
void txActivityBegin() {
    std::lock_guard<std::mutex> lk(gMu);
    if (gCount++ > 0) return;
    const NSActivityOptions o = NSActivityUserInitiated | NSActivityLatencyCritical | NSActivityIdleSystemSleepDisabled;
    gActivity = [[NSProcessInfo processInfo] beginActivityWithOptions:o reason:@"OnAir is sending a signal"];
}
void txActivityEnd() {
    std::lock_guard<std::mutex> lk(gMu);
    if (gCount == 0 || --gCount > 0) return;
    if (gActivity) [[NSProcessInfo processInfo] endActivity:gActivity];
    gActivity = nil;
}

}  // namespace dect2
