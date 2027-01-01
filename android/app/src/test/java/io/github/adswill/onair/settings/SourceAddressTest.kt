// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.settings

import io.github.adswill.onair.model.SourceKind
import io.github.adswill.onair.netradio.NetRadioType
import io.github.adswill.onair.netradio.NetworkRadio
import io.github.adswill.onair.netradio.NetworkRadioList
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** Picking another radio of the same kind must count as a move: the session on the old one has to stop. */
class SourceAddressTest {
    @Test fun anotherRadioOfTheSameKindMoves() {
        val rtl = Settings(source = SourceKind.RTL_TCP, rtlHost = "a", rtlPort = 1234)
        assertTrue(sourceMoved(rtl, rtl.copy(rtlHost = "b"), SourceKind.RTL_TCP))
        assertTrue(sourceMoved(rtl, rtl.copy(rtlPort = 1235), SourceKind.RTL_TCP))
        assertFalse(sourceMoved(rtl, rtl.copy(spyHost = "b"), SourceKind.RTL_TCP))
        val list = NetworkRadioList.encode(listOf(NetworkRadio(NetRadioType.HERMES_LITE2, "a", 1024), NetworkRadio(NetRadioType.HERMES_LITE2, "b", 1024)))
        val net = Settings(source = SourceKind.NETWORK, netRadios = list, netSelected = 0)
        assertTrue(sourceMoved(net, net.copy(netSelected = 1), SourceKind.NETWORK))
        assertFalse(sourceMoved(net, net, SourceKind.NETWORK))
        assertTrue(sourceMoved(net, net, SourceKind.RTL_TCP))
    }
}
