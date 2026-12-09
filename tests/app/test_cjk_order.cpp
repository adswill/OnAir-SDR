// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Order of the merged CJK fonts by interface language (app/platform/cjk_order.h).
#include "../../app/platform/cjk_order.h"
#include <cstdio>

namespace {
int failures = 0;
using List = std::vector<std::string>;
void expect(const char* lang, const List& want) {
    const List got = plat::cjkFontOrder(lang, {"ja1", "ja2"}, {"zh1"}, {"ko1"});
    if (got != want) { std::printf("FAIL: order for \"%s\"\n", lang); failures++; }
}
}

int main() {
    const List ja = {"ja1", "ja2", "zh1", "ko1"};
    const List zh = {"zh1", "ja1", "ja2", "ko1"};
    const List other = {"ko1", "zh1", "ja1", "ja2"};
    for (const char* l : {"ja", "ja-JP", "ja_JP.UTF-8"}) expect(l, ja);
    expect("zh-Hans", zh);
    for (const char* l : {"ko", "en", "", "j"}) expect(l, other);
    if (failures) return 1;
    std::printf("cjk_order: all passed\n");
    return 0;
}
