// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import io.github.adswill.onair.Modes
import io.github.adswill.onair.data.ReceiverState
import io.github.adswill.onair.model.ResultTable
import io.github.adswill.onair.model.DabInfo
import io.github.adswill.onair.engine.DrmEpg
import io.github.adswill.onair.engine.DrmProgramme
import io.github.adswill.onair.ui.DabArtKey
import io.github.adswill.onair.ui.DabArtwork
import io.github.adswill.onair.ui.DabThumbnail
import org.junit.Assert.*
import org.junit.Test

class DabStationsTest {
    private val table = ResultTable("Services", listOf("Id", "Type", "Service", "kbit/s", "Subch", "Now playing"),
        listOf(
            listOf("A001", "DAB+", "Radio", "64", "0", "First song"),
            listOf("A002", "DAB+", "Radio", "96", "1", "Second song"),
            listOf("FFFF0001", "DAB+", "", "80", "63"),
            listOf("4", "DAB", "MP2", "128", "3"),
            listOf("5", "Scrambled", "CA", "64", "4"),
            listOf("6", "data", "SPI"),
            listOf("7", "DMB", "TV"),
            listOf("8", "DAB+", "No subchannel"),
            listOf("9", "DAB+", "Incomplete", "", "5"),
            listOf("invalid", "DAB+", "Bad ID", "80", "6"),
        ))

    @Test fun audioOpensTheStationPickerBeforeSignalOnlyForDab() {
        val contexts = Modes.shown.map { PanelContext.of(ReceiverState(modeIndex = it.index)) }
        val dab = contexts.first { it.standard == Std.DAB }
        val panels = ModePanels.forMode(dab)
        val listen = panels.filter { it.place == PanelPlace.LISTEN }
        assertSame(DabStationsPanel, listen.first())
        assertEquals(listOf(DabStationsPanel, SignalPanel, DabNowPlayingPanel), listen)
        assertEquals(listOf("dab.stations", "signal", "dab.now", "tables"), panels.map { it.id })
        assertEquals(listOf("tables"), panels.filter { it.place == PanelPlace.FOUND }.map { it.id })
        for (ctx in contexts) {
            val ids = ModePanels.forMode(ctx).map { it.id }
            assertEquals("mode " + ctx.modeIndex, ctx.standard == Std.DAB, "dab.now" in ids)
            assertEquals("mode " + ctx.modeIndex, ctx.standard == Std.DAB, "dab.stations" in ids)
        }
    }

    @Test fun artworkIsScopedBoundedAndPrefersLogos() {
        val art = DabArtwork<String>(capacity = 2)
        val first = DabArtKey(192.352, 0x5001, 0x5201)
        val second = first.copy(service = 0x5202)
        art.put(first, "slide", false)
        assertEquals(DabThumbnail("slide", false), art[first])
        assertNull(art[second])
        assertNull(art[first.copy(ensemble = 0x5002)])
        assertNull(art[first.copy(frequency = 200.0)])
        art.put(first, "logo", true)
        art.put(first, "later slide", false)
        assertEquals(DabThumbnail("logo", true), art[first])
        art.put(second, "one", false)
        art.put(second, "two", false)
        art.put(first.copy(service = 0x5203), "three", false)
        assertNull(art[first])
        assertEquals(DabThumbnail("two", false), art[second])
        art.clear()
        assertNull(art[second])
    }

    @Test fun selectedBySubchannelAndSwitchedByServiceId() {
        val rows = dabStations(listOf(table), 0)
        assertEquals(7, rows.size)
        assertEquals(0xA001, rows.single { it.selected }.id)
        assertEquals("First song", rows.single { it.selected }.text)
        assertEquals(0xA002, dabStations(listOf(table), 1).single { it.selected }.id)
        assertEquals(listOf(0xA001, 0xA002, 0xFFFF0001.toInt()), rows.filter { it.playable }.map { it.id })
        assertEquals("FFFF0001", rows[2].name)
    }

    @Test fun noPhantomSelectionOrForeignRows() {
        assertFalse(dabStations(listOf(table), -1).any { it.selected })
        assertFalse(dabStations(listOf(table), 4).any { it.selected })
        assertTrue(dabStations(emptyList(), 0).isEmpty())
        assertTrue(dabStations(listOf(table.copy(name = "Other")), 0).isEmpty())
    }

    @Test fun guideUsesTheRecordingClockWhenPresent() {
        val programmes = listOf(DrmProgramme(500L, 100, "First", ""), DrmProgramme(600L, 100, "Second", ""))
        val guide = DrmEpg("Radio", 0, 0, programmes, 0L, byteArrayOf())
        val dab = DabInfo(107, 550L, 0)
        assertEquals(programmes[0] to programmes[1], guide.nowNext(dab.guideTime(650L)))
        assertEquals(programmes[1] to null, guide.nowNext(dab.copy(utc = 0L).guideTime(650L)))
    }
}
