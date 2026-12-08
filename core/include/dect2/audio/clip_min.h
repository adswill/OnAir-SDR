// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Delete clips shorter than N s": the one rule every writer of per-transmission audio clips asks. 0 (the default) is off.
// A clip's length is that of the transmission, without a pre-roll or a hang. Only a file the writer has just made may be
// dropped; a recording the user started and stopped by hand is never asked.
#pragma once
#include <atomic>

namespace dect2::clipmin {

inline std::atomic<double>& value() { static std::atomic<double> v{0.0}; return v; }
inline void setSeconds(double s) { value().store(s > 0 ? s : 0.0); }   // also takes NaN as off
inline double seconds() { return value().load(); }
// true: drop a clip of this length. A clip of exactly the limit is kept.
inline bool tooShort(double clipSec) { const double m = seconds(); return m > 0 && clipSec < m - 1e-6; }

}  // namespace dect2::clipmin
