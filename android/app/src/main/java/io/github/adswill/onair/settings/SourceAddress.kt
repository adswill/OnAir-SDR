// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.settings

import io.github.adswill.onair.model.SourceKind
import io.github.adswill.onair.netradio.NetworkRadioList

/** Where a network source of [kind] connects to with [s]; "" for the other sources. */
fun sourceAddress(s: Settings, kind: SourceKind): String = when (kind) {
    SourceKind.RTL_TCP -> s.rtlHost + ":" + s.rtlPort
    SourceKind.SPYSERVER -> s.spyHost + ":" + s.spyPort
    SourceKind.NETWORK -> NetworkRadioList.decode(s.netRadios).let { it.getOrNull(s.netSelected) ?: it.firstOrNull() }?.spec.orEmpty()
    else -> ""
}

/** Whether a session started with [old] would be on the wrong radio now that [kind] with [new] is wanted. */
fun sourceMoved(old: Settings, new: Settings, kind: SourceKind): Boolean = old.source != kind || sourceAddress(old, kind) != sourceAddress(new, kind)
