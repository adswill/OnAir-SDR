// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui

import io.github.adswill.onair.engine.DrmTextEntry
import io.github.adswill.onair.engine.DrmTextState
import io.github.adswill.onair.ui.panels.acceptDrmTextSnapshot
import io.github.adswill.onair.ui.panels.formatDrmTextTimestamp
import io.github.adswill.onair.ui.panels.reconcileChosenService
import java.time.ZoneOffset
import java.time.format.DateTimeFormatter
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class DrmTextHistoryTest {
    @Test fun parsesAtomicV1SnapshotAndEscapes() {
        val raw = "v1\t1\t1193046\tNow\\nPlaying\\tA\\\\B\n1700000100\tOlder\\r\\nLine\n1700000050\tFirst"
        val state = DrmTextState.parse(raw)
        assertEquals(1, state.shortId)
        assertEquals(0x123456, state.serviceId)
        assertEquals("Now\nPlaying\tA\\B", state.current)
        assertEquals(
            listOf(
                DrmTextEntry(1700000100L, "Older\r\nLine"),
                DrmTextEntry(1700000050L, "First"),
            ),
            state.previous,
        )
    }

    @Test fun handlesClearedCurrentMessageAndEmptyInputs() {
        assertTrue(DrmTextState.parse("").isEmpty)
        assertTrue(DrmTextState.parse("v1\t0\t1234\t").isEmpty)

        val cleared = DrmTextState.parse("v1\t0\t1234\t\n1700000001\tPrevious only")
        assertEquals("", cleared.current)
        assertEquals(listOf(DrmTextEntry(1700000001L, "Previous only")), cleared.previous)

        val legacy = DrmTextState.parse("  Plain text  ")
        assertEquals(-1, legacy.shortId)
        assertEquals("Plain text", legacy.current)
        assertTrue(legacy.previous.isEmpty())
    }

    @Test fun rejectsMismatchedServiceAndReconcilesDisappearedService() {
        val svc0 = DrmTextState(shortId = 0, serviceId = 0x111111, current = "Service 0 text")
        val svc1 = DrmTextState(shortId = 1, serviceId = 0x222222, current = "Service 1 text")

        assertEquals(svc0, acceptDrmTextSnapshot(svc0, -1))
        assertTrue(acceptDrmTextSnapshot(svc0, 1, listOf(0, 1)).isEmpty)
        assertEquals(svc1, acceptDrmTextSnapshot(svc1, 1, listOf(0, 1)))

        // Selected service 1 disappears leaving only service 0: fallback reconciles to -1 and accepts service 0.
        assertEquals(-1, reconcileChosenService(1, listOf(0)))
        assertEquals(1, reconcileChosenService(1, listOf(0, 1)))
        assertEquals(svc0, acceptDrmTextSnapshot(svc0, 1, listOf(0)))

        // Unknown/failed service poll (null) preserves chosenService filter; authoritative empty list reconciles to -1.
        assertEquals(1, reconcileChosenService(1, null))
        assertTrue(acceptDrmTextSnapshot(svc0, 1, null).isEmpty)

        // Transition [0, 1] -> [] -> [0, 1]: empty audio list resets chosenService so stale selection cannot survive.
        val afterEmpty = reconcileChosenService(1, emptyList())
        assertEquals(-1, afterEmpty)
        assertEquals(-1, reconcileChosenService(afterEmpty, listOf(0, 1)))
        assertEquals(svc0, acceptDrmTextSnapshot(svc0, afterEmpty, listOf(0, 1)))
    }

    @Test fun sanitizesAndSafelyFormatsOutOfRangeTimestamps() {
        val raw = "v1\t0\t10\tCurrent\n${Long.MAX_VALUE}\tHuge\n-5\tNegative\n1700000000\tValid"
        val parsed = DrmTextState.parse(raw)
        assertEquals(
            listOf(
                DrmTextEntry(0L, "Huge"),
                DrmTextEntry(0L, "Negative"),
                DrmTextEntry(1700000000L, "Valid"),
            ),
            parsed.previous,
        )

        val fmt = DateTimeFormatter.ofPattern("HH:mm:ss").withZone(ZoneOffset.UTC)
        assertEquals("", formatDrmTextTimestamp(Long.MAX_VALUE, fmt))
        assertEquals("", formatDrmTextTimestamp(0L, fmt))
        assertEquals("", formatDrmTextTimestamp(-100L, fmt))
        assertEquals("22:13:20", formatDrmTextTimestamp(1700000000L, fmt))
    }
}
