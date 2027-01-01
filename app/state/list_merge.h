// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A list that every receiver shares in the preferences, each holding its own copy.
#pragma once
#include <algorithm>
#include <cstddef>
#include <vector>

// `seen` is this receiver's list as last loaded or saved, `mine` is it now: only what changed here is applied to the saved list, so the
// other receivers' entries stay. `key` names an entry; `same` says whether it was left as it was. A renamed entry keeps its place.
template <class T, class Key, class Same>
std::vector<T> mergeShared(std::vector<T> shared, const std::vector<T>& seen, const std::vector<T>& mine, Key key, Same same) {
    auto find = [&](const std::vector<T>& v, const T& r) {
        size_t i = 0;
        while (i < v.size() && !(key(v[i]) == key(r))) i++;
        return i;
    };
    for (size_t k = 0; k < seen.size(); k++) {
        if (find(mine, seen[k]) < mine.size()) continue;   // still here
        const size_t i = find(shared, seen[k]);
        if (i == shared.size()) continue;
        const bool renamed = mine.size() == seen.size() && find(seen, mine[k]) == seen.size() && find(shared, mine[k]) == shared.size();
        if (renamed) shared[i] = mine[k];
        else shared.erase(shared.begin() + (std::ptrdiff_t)i);
    }
    for (const T& r : mine) {
        const size_t s = find(seen, r);
        if (s < seen.size() && same(seen[s], r)) continue;   // not changed here
        const size_t i = find(shared, r);
        if (i < shared.size()) shared[i] = r;
        else shared.push_back(r);
    }
    return shared;
}
