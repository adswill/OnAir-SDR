// A test or a benchmark that plays a file as fast as the receiver takes it (DECT2_NOPACE).
//
// Decoders that search on their own thread take the next block only when the last one is done. At a radio's speed that is right: the radio
// does not wait, and a slow computer searches less often. A file played many times faster would lose most of its signal that way, so there
// the feeding thread waits for the search instead, and every run sees the same blocks.
#pragma once
#include <cstdlib>

namespace dect2 {
inline bool benchRun() {
    static const bool on = std::getenv("DECT2_NOPACE") != nullptr;
    return on;
}
} // namespace dect2
