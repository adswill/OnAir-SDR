// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.model

import io.github.adswill.onair.settings.Settings
import org.junit.Assert.assertEquals
import org.junit.Test

class DeviceCapsTest {
    @Test fun spyRatesIncludeAutoAndResolveLegacyRequests() {
        val caps = DeviceCaps.none.copy(sampleRates = listOf(192e3, 384e3, 768e3), gainIndex = 5)
        assertEquals(0, caps.rateIndex(0.0))
        assertEquals(1, caps.rateIndex(96e3))
        assertEquals(2, caps.rateIndex(384e3))
        assertEquals(3, caps.rateIndex(500e3))
        assertEquals(3, caps.rateIndex(10e6))
        assertEquals(0, DeviceCaps.none.rateIndex(500e3))
    }

    @Test fun spyServerKeepsAllTenRatesAt1475Ksps() {
        val rates = (9 downTo 0).map { 1475000.0 / (1 shl it) }
        val caps = DeviceCaps.none.copy(sampleRates = rates, gainIndex = 8)
        rates.forEachIndexed { i, rate -> assertEquals(i + 1, caps.rateIndex(rate)) }
        assertEquals(9, caps.rateIndex(500e3))
        assertEquals(10, caps.rateIndex(1e6))
    }

    @Test fun usbHfUsesTheDriverList() {
        val caps = DeviceCaps.none.copy(sampleRates = listOf(192e3, 256e3, 384e3, 512e3, 650e3, 768e3, 1024e3, 1475e3))
        assertEquals(3, caps.rateIndex(384e3))
        assertEquals(4, caps.rateIndex(500e3))
        assertEquals(0, caps.copy(sampleRates = emptyList()).rateIndex(500e3))
    }

    @Test fun usbAndSpyServerKeepTheirOwnRateAndGain() {
        val usb = Settings(source = SourceKind.USB, gainDb = 42.0, rateHz = 512e3, spyGainIndex = 7, spyRateHz = 384e3)
        val spy = usb.copy(source = SourceKind.SPYSERVER)
        assertEquals(7.0, spy.requestedGain, 0.0)
        assertEquals(384e3, spy.requestedRate, 0.0)
        assertEquals(42.0, usb.requestedGain, 0.0)
        assertEquals(512e3, usb.requestedRate, 0.0)
    }
}
