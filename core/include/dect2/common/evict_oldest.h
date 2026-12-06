// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A size cap for maps keyed by values taken from the air (device ids, addresses): when a map is over `cap`, the entries with the oldest
// timestamp are removed down to 7/8 of the cap, so an unauthenticated or corrupt stream cannot grow it without limit.
#pragma once
#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

namespace dect2 {

// lastOf(value) gives the entry's last-seen time; onErase(key) (optional) is called for each removed key so side tables can follow.
template <class Map, class LastOf, class OnErase>
void evictOldest(Map& m, size_t cap, LastOf lastOf, OnErase onErase) {
    if (m.size() <= cap) return;
    using Key = typename Map::key_type;
    std::vector<std::pair<double, Key>> v;
    v.reserve(m.size());
    for (const auto& kv : m) v.emplace_back((double)lastOf(kv.second), kv.first);
    const size_t drop = m.size() - cap + cap / 8;
    std::nth_element(v.begin(), v.begin() + (std::ptrdiff_t)std::min(drop, v.size() - 1), v.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });
    for (size_t i = 0; i < drop && i < v.size(); i++) { onErase(v[i].second); m.erase(v[i].second); }
}
template <class Map, class LastOf>
void evictOldest(Map& m, size_t cap, LastOf lastOf) { evictOldest(m, cap, lastOf, [](const typename Map::key_type&) {}); }

} // namespace dect2
