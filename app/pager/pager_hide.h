// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Which pages the Pagers lists hide, shared by the table, Copy and the side list. Tests: tests/pager/test_pager_hide.cpp.
#pragma once

namespace pagerhide {

enum class Why { Shown, Protocol, Ignored };

// The POCSAG / FLEX boxes and the ignore list. A five-tone call has no protocol box and no address, so neither applies.
inline Why byAddress(bool selcall, bool protocolShown, bool ignored, bool showIgnored) {
    if (selcall) return Why::Shown;
    if (!protocolShown) return Why::Protocol;
    return ignored && !showIgnored ? Why::Ignored : Why::Shown;
}

// "Decoded only" and "Hide automatic pages"
inline bool byContent(bool selcall, bool decodedOnly, bool decoded, bool hideAuto, bool automatic) {
    return (decodedOnly && !decoded) || (hideAuto && !selcall && automatic);
}

}   // namespace pagerhide
