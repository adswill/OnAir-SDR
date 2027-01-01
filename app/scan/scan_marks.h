// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The Lockout and Priority marks of the memory scan live in the memory itself (scan_plan.h keys): read into the scan list, written back on a tick.
#pragma once
#include "dect2/channels/memory_bank.h"
#include "scan_plan.h"

namespace scanmarks {

inline void read(const dect2::Memory& m, bool& lockout, bool& priority) {
    scanplan::Row r;
    scanplan::readRow(m.options, r);
    lockout = r.lockout; priority = r.priority;
}
// One priority memory at a time: setting it clears the others. True when a memory changed (the caller saves the bank).
inline bool write(dect2::MemoryBank& b, uint64_t id, bool lockout, bool priority) {
    bool changed = false;
    if (!b.find(id)) return false;
    for (const dect2::Memory& c : b.all()) {
        if (c.id != id && !priority) continue;
        dect2::Memory* m = b.find(c.id);
        scanplan::Row r;
        scanplan::readRow(m->options, r);
        const bool lk = c.id == id ? lockout : r.lockout, pr = c.id == id && priority;
        if (lk == r.lockout && pr == r.priority) continue;
        r.lockout = lk; r.priority = pr;
        scanplan::writeRow(m->options, r);
        changed = true;
    }
    return changed;
}

}  // namespace scanmarks
