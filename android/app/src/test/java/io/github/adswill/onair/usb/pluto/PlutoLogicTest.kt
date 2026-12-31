// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.usb.pluto

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import kotlin.concurrent.thread

class PlutoLogicTest {
    private fun raw(vararg values: Int) = ByteArray(values.size * 2) { (values[it / 2] shr (8 * (it % 2))).toByte() }

    private fun convert(decimation: Int, vararg chunks: ByteArray): ShortArray {
        val out = ArrayList<Short>()
        val iq = IqOut { samples, count -> for (i in 0 until count) out.add(samples[i]) }
        iq.configure(decimation, 4096)
        for (chunk in chunks) iq.push(chunk, 0, chunk.size)
        iq.flush()
        return out.toShortArray()
    }

    @Test fun twelveBitsBecomeFullScaleSixteen() {
        val bytes = raw(-2048, 2047, 1, -1, 0, 100)
        val want = shortArrayOf(-32768, 32752, 16, -16, 0, 1600)
        assertArrayEquals(want, convert(1, bytes))
        assertArrayEquals(want, convert(1, bytes.copyOfRange(0, 5), bytes.copyOfRange(5, 6), bytes.copyOfRange(6, 12)))   // a frame split over USB reads
    }

    @Test fun decimationKeepsTheScaleAndClips() {
        fun steady(i: Int, q: Int) = convert(4, raw(*IntArray(800) { if (it % 2 == 0) i else q })).also { assertEquals(200, it.size) }.takeLast(2).map { it.toInt() }
        assertEquals(listOf(16000, -32768), steady(1000, -2048))
        assertEquals(listOf(8, -8), steady(1, -1).map { it / 2 })
        assertEquals(listOf(32767, -32768), steady(2100, -2100))
    }

    @Test fun rangeComesFromTheBoardElseFromItsChip() {
        assertEquals(70_000_000L..6_000_000_000L, tuneRange("[70000000 1 6000000000]\n", "ad9363a"))
        assertEquals(325_000_000L..3_800_000_000L, tuneRange("[325000000 1 3800000000]", "ad9364"))
        for (none in listOf(null, "", "[1 2]", "[0 1 0]")) {
            assertEquals(325_000_000L..3_800_000_000L, tuneRange(none, "ad9363a"))
            assertEquals(70_000_000L..6_000_000_000L, tuneRange(none, "ad9364"))
        }
        assertEquals(-3.0 to 71.0, parseRange("[-3 1 71]"))
        assertNull(parseRange("-3 71"))
    }

    @Test fun aRefusedFrequencyGoesBackToTheOneReceived() {
        // 100 MHz asked for, the radio stayed at 433.92 MHz
        assertEquals(433.92, PlutoNotice.NotTuned(100_000_000, 325_000_000, 3_800_000_000, 433_920_000).shownAfterRefusal(100.0), 0.0)
        // a converter 9750 MHz down and a mode that tunes the radio 250 kHz above the dial: 10000 MHz asked for, 10489.55 MHz received
        assertEquals(10489.55, PlutoNotice.NotTuned(250_250_000, 325_000_000, 3_800_000_000, 739_800_000).shownAfterRefusal(10000.0), 0.0)
    }

    @Test fun onlyTheLastStatusLineHasACause() {
        assertEquals("READBUF: timed out (-110)", plutoStopCause("PlutoSDR stopped: READBUF: timed out (-110)"))
        assertEquals("the Pluto's USB service is not answering", plutoStopCause(PLUTO_STOPPED + "the Pluto's USB service is not answering."))
        assertNull(plutoStopCause("PlutoSDR · AD9363A · 433.920 MHz"))
        assertNull(plutoStopCause("PlutoSDR · initialising"))
    }

    @Test fun statusIsLoggedWhenItsTextChanges() {
        val log = PlutoStatusLog()
        val lines = listOf(
            "PlutoSDR · initialising", "PlutoSDR · AD9363A · 433.920 MHz", "PlutoSDR · AD9363A · 433.920 MHz",
            "PlutoSDR · AD9363A · 868.300 MHz", "PlutoSDR stopped: READBUF: timed out (-110)",
        )
        assertEquals(listOf(lines[0], lines[1], lines[4]), lines.filter { log.isNew(it) })
        assertTrue(PlutoStatusLog().isNew(lines[4]))   // the next session has its own
    }

    @Test fun gainAttribute() {
        assertEquals(71.0, parseGain("71.000000 dB")!!, 0.0)
        assertEquals(-3.0, parseGain(" -3.000000 dB\n")!!, 0.0)
        assertNull(parseGain(null))
        assertNull(parseGain("dB"))
    }

    @Test fun lateUsbPumpEndsWithItsOwnSession() {
        val entered = CountDownLatch(1)
        val release = CountDownLatch(1)
        val oldTurns = AtomicInteger()
        val old = PlutoPump("old") { oldTurns.incrementAndGet(); entered.countDown(); release.await(); true }
        assertTrue(entered.await(5, TimeUnit.SECONDS))
        old.stop(20)   // it is still inside its turn
        val newTurns = AtomicInteger()
        val next = PlutoPump("next") { newTurns.incrementAndGet(); Thread.sleep(1); true }
        release.countDown()
        old.stop(5000)
        val seen = newTurns.get()
        Thread.sleep(100)
        assertEquals("the old pump went on in the next session", 1, oldTurns.get())
        assertTrue("the next pump stopped with the old one", newTurns.get() > seen)
        next.stop(5000)
        val end = newTurns.get()
        Thread.sleep(50)
        assertEquals(end, newTurns.get())
    }

    /** What the check says over [seconds] of blocks that arrive every 20 ms. */
    private fun told(check: RateCheck, seconds: Int, fromMs: Long = 0, perSecond: (Long) -> Int): List<Int> =
        (0..seconds * 50L).map { check.add(perSecond(fromMs + it * 20) / 50, fromMs + it * 20) }.filter { it > 0 }

    @Test fun shortfallIsToldOnceAfterTwoWindows() {
        assertEquals(emptyList<Int>(), told(RateCheck(6_000_000), 30) { 5_900_000 })
        assertEquals(emptyList<Int>(), told(RateCheck(6_000_000), 3) { 4_000_000 })
        assertEquals(listOf(4_000_000), told(RateCheck(6_000_000), 30) { 4_000_000 })
        // one slow window, then a good one: a hiccup
        assertEquals(emptyList<Int>(), told(RateCheck(6_000_000), 30) { if (it % 4000 in 1..2000) 4_000_000 else 6_000_000 })
        val check = RateCheck(6_000_000)
        told(check, 3) { 4_000_000 }
        check.restart()
        assertEquals(emptyList<Int>(), told(check, 3, 60_000) { 4_000_000 })
        assertEquals(1, told(check, 30, 70_000) { 4_000_000 }.size)
    }

    /** How long [work] goes on after the stop request, in ms. */
    private fun afterStop(stop: PlutoStop, work: () -> Unit): Long {
        val started = CountDownLatch(1)
        var ended = 0L
        val worker = thread { started.countDown(); work(); ended = PlutoStop.nowMs() }
        started.await()
        Thread.sleep(100)
        val asked = PlutoStop.nowMs()
        stop.request()
        worker.join(10_000)
        return ended - asked
    }

    @Test fun stopWakesWaitsSleepsAndWrites() {
        val lock = Object()
        val waiting = PlutoStop().apply { waiters = listOf(lock) }
        var answer = true
        val wait = afterStop(waiting) { synchronized(lock) { answer = waiting.await(lock, 5000) { false } } }
        assertTrue("wait $wait ms", wait in 100..800)   // the grace, not the 5 s
        assertFalse(answer)
        assertTrue(waiting.overdue)

        val sleeping = PlutoStop()
        val sleep = afterStop(sleeping) { answer = sleeping.sleep(5000) }
        assertTrue("sleep $sleep ms", sleep in 0..500)
        assertFalse(answer)

        val writing = PlutoStop()
        var sent = 0
        val write = afterStop(writing) { sent = writing.send(5000) { turn -> Thread.sleep(turn.toLong()); -1 } }
        assertTrue("write $write ms", write in 0..800)
        assertEquals(-1, sent)
    }

    @Test fun writeRepeatsAfterATimeoutButNotAfterAnError() {
        var turns = 0
        assertEquals(12, PlutoStop().send(5000) { turn -> if (++turns < 3) { Thread.sleep(turn.toLong()); -1 } else 12 })
        assertEquals(3, turns)
        turns = 0
        assertEquals(-1, PlutoStop().send(5000) { turns++; -1 })
        assertEquals(1, turns)
    }
}
