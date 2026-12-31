// SPDX-License-Identifier: GPL-3.0-only
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Copyright (C) RocketGod (RocketGod-git), Mayhem Mobile
// Copyright (C) Chang Yuhao
// The parts of PlutoSdr.kt that need no Android class, so that plain unit tests run them. IqOut and the range parsing are
// adapted from the same source as that file: SDR Pro's bench-tested implementation (https://github.com/chang2005/SDRPro,
// GPL-3.0), an extract of Mayhem Mobile's PlutoSdr.kt (https://github.com/RocketGod-git/mayhem-mobile, GPL-3.0,
// commit f456455 / v0.9.105) by RocketGod (RocketGod-git), ported to OnAir by Chang Yuhao.

package io.github.adswill.onair.usb.pluto

import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.roundToInt
import kotlin.math.roundToLong
import kotlin.math.sin

/** What the receiver's user has to be told while the PlutoSDR driver runs. */
sealed interface PlutoNotice {
    /**
     * The board does not tune to [wantHz]; it covers [minHz] to [maxHz]. The radio stayed at [radioHz] and receives there;
     * 0: it was the first frequency, and the driver has stopped.
     */
    data class NotTuned(val wantHz: Long, val minHz: Long, val maxHz: Long, val radioHz: Long) : PlutoNotice

    /** USB brings only [gotHz] samples a second of the [wantHz] asked for: reception has gaps. Told once for a rate. */
    data class TooSlow(val wantHz: Int, val gotHz: Int) : PlutoNotice
}

/**
 * The frequency to show again, MHz, when [shownMhz] made the receiver ask for the refused one. Both of the notice's frequencies
 * contain the converter's shift and the mode's tuning offset, so their difference is what the shown one moves by.
 */
internal fun PlutoNotice.NotTuned.shownAfterRefusal(shownMhz: Double): Double =
    (shownMhz * 1e6 + (radioHz - wantHz)).roundToLong() / 1e6

/** How the driver's last status line begins when it ended by itself; the cause follows. */
internal const val PLUTO_STOPPED = "PlutoSDR stopped: "

/** The cause in such a status line; null for every other line. */
internal fun plutoStopCause(status: String): String? =
    if (status.startsWith(PLUTO_STOPPED)) status.removePrefix(PLUTO_STOPPED).trim().trimEnd('.') else null

/**
 * Which of a session's status lines are worth a line in the log: those whose text is another one than before. The numbers in it run
 * (every tuning step has its own frequency) and do not count. Called on several threads.
 */
internal class PlutoStatusLog {
    private var last = ""

    @Synchronized fun isNew(status: String): Boolean {
        val text = NUMBER.replace(status, "#")
        return (text != last).also { last = text }
    }

    private companion object {
        val NUMBER = Regex("""\d+(\.\d+)?""")
    }
}

/** The gain in an IIO "71.000000 dB" attribute. */
internal fun parseGain(value: String?): Double? = value?.trim()?.substringBefore(' ')?.toDoubleOrNull()?.takeIf { it.isFinite() }

private val RANGE3 = Regex("""^\[\s*(-?[\d.]+)\s+[-\d.]+\s+(-?[\d.]+)\s*]$""")

/** The first and last value of an IIO "[min step max]" attribute. */
internal fun parseRange(value: String?): Pair<Double, Double>? {
    val match = RANGE3.find(value?.trim().orEmpty()) ?: return null
    return (match.groupValues[1].toDoubleOrNull() ?: return null) to (match.groupValues[2].toDoubleOrNull() ?: return null)
}

/** The frequencies a board tunes: as its oscillator's frequency_available says, else as its chip [model] is specified. */
internal fun tuneRange(available: String?, model: String): LongRange {
    parseRange(available)?.let { (low, high) -> if (low > 0 && high > low) return low.roundToLong()..high.roundToLong() }
    val wide = model.contains("9361") || model.contains("9364")
    return if (wide) 70_000_000L..6_000_000_000L else 325_000_000L..3_800_000_000L
}

/** Compares the samples that arrive with the rate asked for; two windows in a row that fall short are one report. */
internal class RateCheck(val rateHz: Int) {
    private var since = -1L
    private var frames = 0L
    private var short = 0
    private var told = false

    /** The stream starts (again): what came before does not count. */
    fun restart() {
        since = -1
        short = 0
    }

    /** [count] frames arrived at [nowMs]. Returns the rate that really arrives when that has to be told, else 0. */
    fun add(count: Int, nowMs: Long): Int {
        if (since < 0) {   // the first block opens the window: the time it took is not known
            since = nowMs
            frames = 0
            return 0
        }
        frames += count
        val took = nowMs - since
        if (took < WINDOW_MS) return 0
        val got = (frames * 1000.0 / took).roundToInt()
        since = nowMs
        frames = 0
        short = if (got < rateHz * ENOUGH) short + 1 else 0
        if (short < 2 || told) return 0
        told = true
        return got
    }

    private companion object {
        const val WINDOW_MS = 2000L
        const val ENOUGH = 0.95   // a window ends on a whole USB buffer, about 1 % of it
    }
}

/**
 * The driver's stop request. It wakes every wait of the driver: a pause ends at once, a wait for the radio may go on for
 * [GRACE_MS], so that a healthy stream still ends in order.
 */
internal class PlutoStop {
    private val own = Object()
    @Volatile private var at = NEVER
    /** The locks that threads wait on inside [await]. */
    @Volatile var waiters: List<Any> = emptyList()

    val requested: Boolean get() = at != NEVER
    val overdue: Boolean get() = nowMs() >= limit(NEVER)

    fun clear() {
        at = NEVER
        waiters = emptyList()
    }

    fun request() {
        synchronized(own) {
            if (at == NEVER) at = nowMs()
            own.notifyAll()
        }
        for (lock in waiters) synchronized(lock) { (lock as Object).notifyAll() }
    }

    /** The time at which something that may last until [end] has to be over. */
    fun limit(end: Long, graceMs: Long = GRACE_MS): Long = at.let { if (it == NEVER) end else minOf(end, it + graceMs) }

    /** Waits on [lock], which the caller holds and which is one of [waiters], until [done]; false when the time is up. */
    fun await(lock: Any, timeoutMs: Long, done: () -> Boolean): Boolean {
        val end = nowMs() + timeoutMs
        while (!done()) {
            val left = limit(end) - nowMs()
            if (left <= 0) return false
            (lock as Object).wait(left)
        }
        return true
    }

    /** Sleeps; false when the stop request ended it. */
    fun sleep(timeoutMs: Long): Boolean = synchronized(own) {
        val end = nowMs() + timeoutMs
        while (!requested) {
            val left = end - nowMs()
            if (left <= 0) break
            own.wait(left)
        }
        !requested
    }

    /**
     * A blocking USB write in short turns, because nothing interrupts one. [transfer] gets the turn's timeout in ms and returns
     * the bytes sent or a negative value. Only for data of one USB packet: that is sent whole or not at all, so a turn
     * that timed out can be repeated.
     */
    fun send(timeoutMs: Long, transfer: (Int) -> Int): Int {
        val end = nowMs() + timeoutMs
        while (true) {
            val from = nowMs()
            val turn = minOf(TURN_MS, limit(end) - from)
            if (turn <= 0) return -1
            val sent = transfer(turn.toInt())
            if (sent >= 0 || nowMs() - from < turn / 2) return sent   // failed at once: an error, not a timeout
        }
    }

    companion object {
        const val GRACE_MS = 150L
        private const val TURN_MS = 100L
        private const val NEVER = Long.MAX_VALUE
        fun nowMs(): Long = System.nanoTime() / 1_000_000
    }
}

/**
 * The thread that repeats [turn] for one session, until [stop] or until [turn] returns false. One that is late to end sees its own
 * stop only: the next session's pump has a flag of its own.
 */
internal class PlutoPump(name: String, private val turn: () -> Boolean) {
    @Volatile private var on = true
    private val thread = Thread({ while (on && turn()) Unit }, name).apply {
        isDaemon = true
        priority = Thread.MAX_PRIORITY
        start()
    }

    /** Asks it to end and waits up to [timeoutMs] for that. */
    fun stop(timeoutMs: Long) {
        on = false
        runCatching { thread.join(timeoutMs) }
    }
}

/**
 * The board's samples (little-endian 16-bit I and Q holding 12 bits, sign-extended) as full-scale 16-bit I and Q, of which one in
 * `decimation` is kept, behind a low-pass filter. [emit] gets the values and how many there are.
 */
internal class IqOut(private val emit: (ShortArray, Int) -> Unit) {
    private var decimation = 1
    private var taps = FloatArray(1)
    private var hi = FloatArray(2)
    private var hq = FloatArray(2)
    private var position = 0
    private var phase = 0
    private val carry = ByteArray(4)
    private var carryCount = 0
    private var output = ShortArray(0)
    private var outputCount = 0

    fun configure(decimation: Int, blockValues: Int) {
        this.decimation = decimation
        carryCount = 0
        outputCount = 0
        position = 0
        phase = 0
        output = ShortArray(blockValues and 1.inv())
        if (decimation > 1) {
            val count = 12 * decimation + 1
            val cutoff = 0.44 / decimation
            val middle = (count - 1) / 2.0
            val filter = FloatArray(count)
            var sum = 0.0
            for (index in 0 until count) {
                val x = index - middle
                val sinc = if (x == 0.0) 2 * cutoff else sin(2 * PI * cutoff * x) / (PI * x)
                val window = 0.42 - 0.5 * cos(2 * PI * index / (count - 1)) + 0.08 * cos(4 * PI * index / (count - 1))
                filter[index] = (sinc * window).toFloat()
                sum += filter[index]
            }
            for (index in 0 until count) filter[index] = (filter[index] * 16 / sum).toFloat()
            taps = filter
            hi = FloatArray(2 * count)
            hq = FloatArray(2 * count)
        }
    }

    fun push(bytes: ByteArray, from: Int, length: Int): Int {
        var made = 0
        var index = from
        val stop = from + length
        if (carryCount > 0) {
            while (carryCount < 4 && index < stop) carry[carryCount++] = bytes[index++]
            if (carryCount < 4) return 0
            made += sample(carry, 0)
            carryCount = 0
        }
        val end = index + ((stop - index) and 3.inv())
        if (decimation == 1) {
            var out = outputCount
            val destination = output
            var source = index
            while (source < end) {
                destination[out++] = (shortAt(bytes, source) shl 4).toShort()
                if (out == destination.size) {
                    outputCount = out
                    flush()
                    out = 0
                }
                source += 2
            }
            outputCount = out
            made += (end - index) shr 2
        } else {
            var source = index
            while (source < end) {
                made += sample(bytes, source)
                source += 4
            }
        }
        for (tail in end until stop) carry[carryCount++] = bytes[tail]
        return made
    }

    private fun shortAt(bytes: ByteArray, index: Int): Int =
        ((bytes[index].toInt() and 0xff) or (bytes[index + 1].toInt() shl 8)).toShort().toInt()

    private fun clip(value: Float): Short = value.roundToInt().coerceIn(-32768, 32767).toShort()

    private fun sample(bytes: ByteArray, index: Int): Int {
        val iv = shortAt(bytes, index)
        val qv = shortAt(bytes, index + 2)
        if (decimation == 1) {
            output[outputCount++] = (iv shl 4).toShort()
            output[outputCount++] = (qv shl 4).toShort()
            if (outputCount == output.size) flush()
            return 1
        }
        val count = taps.size
        val slot = position
        hi[slot] = iv.toFloat()
        hi[slot + count] = iv.toFloat()
        hq[slot] = qv.toFloat()
        hq[slot + count] = qv.toFloat()
        position = if (slot + 1 == count) 0 else slot + 1
        if (++phase < decimation) return 0
        phase = 0
        val base = slot + 1
        var ai = 0f
        var aq = 0f
        for (tap in 0 until count) {
            val coefficient = taps[tap]
            ai += coefficient * hi[base + tap]
            aq += coefficient * hq[base + tap]
        }
        output[outputCount++] = clip(ai)
        output[outputCount++] = clip(aq)
        if (outputCount == output.size) flush()
        return 1
    }

    fun resync() {
        carryCount = 0
    }

    fun flush() {
        if (outputCount == 0) return
        emit(output, outputCount)
        outputCount = 0
    }
}
