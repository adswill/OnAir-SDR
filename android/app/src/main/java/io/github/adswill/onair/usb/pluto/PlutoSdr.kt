// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// PlutoSDR USB-IIO receiver adapted from SDR Pro's bench-tested implementation
// (https://github.com/chang2005/SDRPro, GPL-3.0). SDR Pro's PlutoSdr.kt is an
// extract of Mayhem Mobile's PlutoSdr.kt (https://github.com/RocketGod-git/mayhem-mobile,
// GPL-3.0, commit f456455 / v0.9.105) by RocketGod (RocketGod-git); this file is the
// receive-only port to OnAir's USB and JNI pipeline by Chang Yuhao.

package io.github.adswill.onair.usb.pluto

import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbRequest
import io.github.adswill.onair.diag.AppLog
import io.github.adswill.onair.usb.RadioNative
import java.io.IOException
import java.nio.ByteBuffer
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors
import java.util.concurrent.RejectedExecutionException
import java.util.concurrent.TimeUnit
import java.util.concurrent.TimeoutException
import kotlin.math.PI
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.roundToInt
import kotlin.math.roundToLong
import kotlin.math.sin

/**
 * Receive-only ADALM-Pluto driver over the IIO daemon's text protocol and USB bulk pipes. The radio remains owned by
 * OnAir's USB layer; this class claims the IIO interface only for the lifetime of a receive session.
 */
object PlutoSdr {
    const val VID = 0x0456
    const val PID = 0xb673
    private const val PIPE_RESET = 0
    private const val PIPE_OPEN = 1
    private const val PIPE_CLOSE = 2
    private const val CLEAN_RATE = 6_000_000
    private const val BURST_BUDGET = 4_000_000

    private val RANGE3 = Regex("""^\[\s*(-?[\d.]+)\s+[-\d.]+\s+(-?[\d.]+)\s*]$""")
    private val HEX_LINE = Regex("^[0-9a-fA-F]+$")
    private val INT_LINE = Regex("^-?\\d+$")
    private val ERRNO = mapOf(
        1 to "not permitted", 2 to "no such attribute", 5 to "I/O error", 16 to "busy", 19 to "no such device",
        22 to "invalid value", 32 to "broken pipe", 110 to "timed out",
    )

    fun isPluto(d: UsbDevice): Boolean = d.vendorId == VID && d.productId == PID

    @Volatile var running = false
        private set
    @Volatile private var stop = false
    @Volatile var blocksOut = 0L
        private set
    @Volatile private var targetFreqHz = 100_000_000L
    @Volatile private var targetRateHz = 2_400_000
    @Volatile private var targetGainDb = 30
    @Volatile private var hwAgc = false
    @Volatile private var minHz = 70_000_000L
    @Volatile private var maxHz = 6_000_000_000L
    @Volatile private var gainMin = 0
    @Volatile private var gainMax = 73
    @Volatile private var hwMin = 2_083_334
    @Volatile private var hwMax = 61_440_000
    @Volatile private var appliedRate = 0
    @Volatile private var appliedFreq = 0L
    @Volatile private var label = "PlutoSDR"

    fun abort() {
        stop = true
    }

    fun awaitStreaming(timeoutMs: Long): Boolean {
        val deadline = System.currentTimeMillis() + timeoutMs
        while (running && blocksOut == 0L && System.currentTimeMillis() < deadline) Thread.sleep(25)
        return running && blocksOut > 0L
    }

    fun awaitStopped(timeoutMs: Long) {
        val deadline = System.currentTimeMillis() + timeoutMs
        while (running && System.currentTimeMillis() < deadline) Thread.sleep(20)
    }

    fun start(connection: UsbDeviceConnection, device: UsbDevice, onStatus: (String) -> Unit): Boolean {
        if (running) return false
        running = true
        stop = false
        blocksOut = 0
        appliedRate = 0
        appliedFreq = 0
        Thread({ run(connection, device, onStatus) }, "onair-pluto-rx").apply {
            isDaemon = true
            priority = Thread.MAX_PRIORITY
            start()
        }
        return true
    }

    private class IioRefused(message: String) : Exception(message)

    private fun iioErr(what: String, n: Int): IioRefused = IioRefused("$what: ${ERRNO[-n] ?: "error"} ($n)")

    private inline fun <T> optional(block: () -> T): T? = try {
        block()
    } catch (_: IioRefused) {
        null
    }

    private fun range3(value: String?): Pair<Double, Double>? {
        val match = RANGE3.find(value?.trim().orEmpty()) ?: return null
        return (match.groupValues[1].toDoubleOrNull() ?: return null) to
            (match.groupValues[2].toDoubleOrNull() ?: return null)
    }

    private fun log(message: String) = AppLog.i("pluto", message)

    private class Pipe(
        private val connection: UsbDeviceConnection,
        val id: Int,
        val epIn: UsbEndpoint,
        val epOut: UsbEndpoint,
        private val depth: Int,
        private val readSize: Int,
    ) {
        private class Chunk(val bytes: ByteArray, val length: Int)
        private class Read(val request: UsbRequest, val buffer: ByteBuffer) {
            var size = 0
            var discard = false
        }

        private val lock = Object()
        private val chunks = ArrayDeque<Chunk>()
        private var head = 0
        private var available = 0
        private var sequence = 0L
        private var error: String? = null
        private val live = HashMap<UsbRequest, Read>()
        private val idle = ArrayDeque<Read>()
        private var inFlightBytes = 0
        @Volatile private var draining = false
        @Volatile var lastAt = 0L
            private set
        @Volatile var stalls = 0
            private set

        fun start() = synchronized(lock) {
            draining = true
            error = null
            lastAt = System.currentTimeMillis()
            if (live.isEmpty()) issue(readSize)
        }

        fun halt() = synchronized(lock) {
            draining = false
            for (read in live.values) {
                read.discard = true
                runCatching { read.request.cancel() }
            }
        }

        fun liveRequests(): List<UsbRequest> = synchronized(lock) {
            while (idle.isNotEmpty()) runCatching { idle.removeFirst().request.close() }
            live.keys.toList().also {
                live.clear()
                inFlightBytes = 0
            }
        }

        fun clear() = synchronized(lock) {
            chunks.clear()
            head = 0
            available = 0
        }

        fun fail(message: String) = synchronized(lock) {
            if (error == null) error = message
            sequence++
            lock.notifyAll()
        }

        private fun issue(size: Int) {
            val read = idle.removeFirstOrNull() ?: run {
                val request = UsbRequest()
                if (!request.initialize(connection, epIn)) {
                    request.close()
                    error = error ?: "IIO pipe $id: could not set up a read"
                    return
                }
                request.clientData = this
                Read(request, ByteBuffer.allocateDirect(readSize))
            }
            read.size = size
            read.discard = false
            read.buffer.clear()
            read.buffer.limit(size)
            live[read.request] = read
            inFlightBytes += size
            if (!read.request.queue(read.buffer)) {
                live.remove(read.request)
                inFlightBytes -= size
                runCatching { read.request.close() }
                error = error ?: "the Pluto may have been unplugged (USB reads stopped)"
            }
        }

        private fun ask(want: Int) {
            if (want <= 0) {
                if (live.isEmpty()) issue(512)
                return
            }
            var missing = want - available - inFlightBytes
            while (missing > 0 && live.size < depth) {
                val size = minOf(readSize, (missing + 511) / 512 * 512)
                issue(size)
                missing -= size
                if (error != null) return
            }
        }

        fun done(request: UsbRequest) {
            synchronized(lock) {
                val read = live.remove(request) ?: return
                inFlightBytes -= read.size
                val count = read.buffer.position()
                if (count > 0 && !read.discard) {
                    val bytes = ByteArray(count)
                    read.buffer.rewind()
                    read.buffer.get(bytes, 0, count)
                    lastAt = System.currentTimeMillis()
                    chunks.addLast(Chunk(bytes, count))
                    available += count
                } else if (count == 0 && !read.discard) {
                    stalls++
                    runCatching { connection.controlTransfer(0x02, 0x01, 0x00, epIn.address, null, 0, 200) }
                }
                if (read.discard) runCatching { read.request.close() } else idle.addLast(read)
                if (draining && error == null && live.isEmpty()) issue(readSize)
                sequence++
                lock.notifyAll()
            }
        }

        private fun waitMore(milliseconds: Int) {
            error?.let { throw IOException(it) }
            val seen = sequence
            val end = System.currentTimeMillis() + milliseconds
            while (sequence == seen) {
                val left = end - System.currentTimeMillis()
                if (left <= 0) throw IOException("IIO pipe $id: no reply in $milliseconds ms")
                lock.wait(left)
            }
            error?.let { throw IOException(it) }
        }

        private fun need(count: Int, milliseconds: Int) {
            while (available < count) {
                ask(count)
                waitMore(milliseconds)
            }
        }

        private fun advance(initial: Int) {
            var count = initial
            available -= count
            while (count > 0) {
                val chunk = chunks.first()
                val left = chunk.length - head
                if (count < left) {
                    head += count
                    return
                }
                count -= left
                chunks.removeFirst()
                head = 0
            }
        }

        private fun byteAt(initial: Int): Int {
            var index = initial
            var offset = head
            for (chunk in chunks) {
                if (index < chunk.length - offset) return chunk.bytes[offset + index].toInt() and 0xff
                index -= chunk.length - offset
                offset = 0
            }
            return -1
        }

        private fun takeExact(count: Int): ByteArray {
            val output = ByteArray(count)
            var offset = 0
            while (offset < count) {
                val chunk = chunks.first()
                val take = minOf(count - offset, chunk.length - head)
                System.arraycopy(chunk.bytes, head, output, offset, take)
                offset += take
                advance(take)
            }
            return output
        }

        fun line(milliseconds: Int = 5000): String = synchronized(lock) {
            while (true) {
                var index = 0
                while (index < available) {
                    if (byteAt(index) == 10) break
                    index++
                }
                if (index < available) {
                    val bytes = takeExact(index + 1)
                    val end = if (index > 0 && bytes[index - 1].toInt() == 13) index - 1 else index
                    return@synchronized String(bytes, 0, end, Charsets.UTF_8)
                }
                if (available > 4096) throw IOException("IIO pipe $id: reply line too long")
                ask(0)
                waitMore(milliseconds)
            }
            @Suppress("UNREACHABLE_CODE")
            ""
        }

        fun int(milliseconds: Int = 5000): Int {
            val before = peekHex()
            val value = line(milliseconds).trim()
            if (!INT_LINE.matches(value)) throw IOException("IIO pipe $id: unexpected reply (bytes $before)")
            return value.toInt()
        }

        fun exact(count: Int, milliseconds: Int = 5000): ByteArray = synchronized(lock) {
            need(count, milliseconds)
            takeExact(count)
        }

        fun takeMask(words: Int, milliseconds: Int = 5000): String? = synchronized(lock) {
            val length = words * 8 + 1
            while (available < length) {
                ask(0)
                waitMore(milliseconds)
            }
            for (index in 0 until length - 1) {
                val byte = byteAt(index)
                if (!((byte in 48..57) || (byte in 97..102) || (byte in 65..70))) return@synchronized null
            }
            if (byteAt(length - 1) != 10) return@synchronized null
            String(takeExact(length), Charsets.US_ASCII).trim()
        }

        class Count(val n: Int, val masks: Int, val slipped: Boolean)

        fun count(words: Int, expected: Int = 0, milliseconds: Int = 5000): Count {
            var masks = 0
            var slipped = false
            val maskWidth = words * 8
            val expectedText = if (expected > 0) expected.toString() else ""
            while (true) {
                val before = peekHex()
                val value = line(milliseconds).trim()
                if (value.isEmpty()) continue
                if (value.length == maskWidth && HEX_LINE.matches(value)) {
                    masks++
                    continue
                }
                if (INT_LINE.matches(value)) return Count(value.toInt(), masks, slipped)
                if (expectedText.isNotEmpty()) {
                    if (value.endsWith(expectedText)) return Count(expected, masks, true)
                    if (value.length >= maskWidth && HEX_LINE.matches(value.takeLast(maskWidth))) {
                        masks++
                        slipped = true
                        continue
                    }
                    if (seek("$expectedText\n".toByteArray(Charsets.US_ASCII), 8 shl 20, milliseconds)) return Count(expected, masks, true)
                }
                throw IOException("IIO pipe $id: unexpected reply (bytes $before)")
            }
        }

        fun seek(pattern: ByteArray, max: Int, milliseconds: Int = 5000): Boolean = synchronized(lock) {
            var dropped = 0
            while (true) {
                var index = 0
                while (index + pattern.size <= available) {
                    var matched = 0
                    while (matched < pattern.size && byteAt(index + matched) == (pattern[matched].toInt() and 0xff)) matched++
                    if (matched == pattern.size) {
                        advance(index + pattern.size)
                        return@synchronized true
                    }
                    index++
                }
                val keep = minOf(available, pattern.size - 1)
                val drop = available - keep
                advance(drop)
                dropped += drop
                if (dropped > max) return@synchronized false
                ask(0)
                waitMore(milliseconds)
            }
            @Suppress("UNREACHABLE_CODE")
            false
        }

        fun peekHex(count: Int = 24): String = synchronized(lock) {
            (0 until minOf(count, available)).joinToString(" ") { "%02x".format(byteAt(it)) }
        }

        fun consume(initial: Int, milliseconds: Int = 5000, use: (ByteArray, Int, Int) -> Unit) {
            var count = initial
            while (count > 0) {
                val chunk: Chunk
                val offset: Int
                val take: Int
                synchronized(lock) {
                    while (available == 0) {
                        ask(count)
                        waitMore(milliseconds)
                    }
                    chunk = chunks.first()
                    offset = head
                    take = minOf(count, chunk.length - head)
                }
                use(chunk.bytes, offset, take)
                synchronized(lock) { advance(take) }
                count -= take
            }
        }

        fun write(bytes: ByteArray, milliseconds: Int = 5000) {
            val sent = connection.bulkTransfer(epOut, bytes, bytes.size, milliseconds)
            if (sent != bytes.size) throw IOException("IIO pipe $id: write not taken in $milliseconds ms ($sent)")
        }

        fun write(text: String, milliseconds: Int = 5000) = write(text.toByteArray(Charsets.US_ASCII), milliseconds)
    }

    private class IqOut(private val emit: (ByteArray, Int) -> Unit) {
        private var decimation = 1
        private var taps = FloatArray(1)
        private var hi = FloatArray(2)
        private var hq = FloatArray(2)
        private var position = 0
        private var phase = 0
        private val carry = ByteArray(4)
        private var carryCount = 0
        private var output = ByteArray(0)
        private var outputCount = 0

        fun configure(decimation: Int, blockBytes: Int) {
            this.decimation = decimation
            carryCount = 0
            outputCount = 0
            position = 0
            phase = 0
            output = ByteArray(blockBytes and 1.inv())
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
                for (index in 0 until count) filter[index] = (filter[index] / (sum * 16)).toFloat()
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
                    val value = ((bytes[source].toInt() and 0xff) or (bytes[source + 1].toInt() shl 8)).toShort().toInt() shr 4
                    destination[out++] = (value + 128).toByte()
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

        private fun clip(value: Float): Int = when {
            value > 127f -> 127
            value < -128f -> -128
            else -> value.roundToInt()
        }

        private fun sample(bytes: ByteArray, index: Int): Int {
            val iv = shortAt(bytes, index)
            val qv = shortAt(bytes, index + 2)
            if (decimation == 1) {
                output[outputCount++] = ((iv shr 4) + 128).toByte()
                output[outputCount++] = ((qv shr 4) + 128).toByte()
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
            output[outputCount++] = (clip(ai) + 128).toByte()
            output[outputCount++] = (clip(aq) + 128).toByte()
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

    private data class Applied(val freqHz: Long, val gainDb: Int, val hwAgc: Boolean)

    private lateinit var connection: UsbDeviceConnection
    private var pipes: List<Pipe> = emptyList()
    private var controlPipe: Pipe? = null
    private var streamPipe: Pipe? = null
    private var streamPipeIndex = 1
    private var streamOpen = false
    private var interfaceIndex = 0
    private var phyId = "ad9361-phy"
    private var rxId = "cf-ad9361-lpc"
    private var maskHex = "00000003"
    private var maskWords = 1
    private var maskSeen = ""
    private var extraMasks = 0
    private var hwRate = 0
    private var lastBufferSamples = 1
    private var resyncs = 0
    private var lastResyncLog = 0L
    @Volatile private var applied: Applied? = null
    @Volatile private var burstNow = false
    private val controlBusy = java.util.concurrent.atomic.AtomicBoolean(false)
    @Volatile private var controlFatal: String? = null
    private var controlSaid: String? = null
    private val controlLock = Any()
    private var controlExecutor: ExecutorService? = null
    @Volatile private var pumpOn = false
    private var pumpThread: Thread? = null
    private var debugBuffers = 0

    private val converter = IqOut { bytes, length ->
        if (debugBuffers < 3) firstLook(bytes, length)
        blocksOut++
        runCatching { RadioNative.nativePlutoPush(bytes, length) }
    }

    private fun run(connection: UsbDeviceConnection, device: UsbDevice, onStatus: (String) -> Unit) {
        this.connection = connection
        applied = null
        appliedRate = 0
        appliedFreq = 0
        extraMasks = 0
        maskSeen = ""
        controlBusy.set(false)
        controlFatal = null
        controlSaid = null
        streamOpen = false
        burstNow = false
        resyncs = 0
        lastResyncLog = 0
        debugBuffers = 0
        label = "PlutoSDR"
        gainMin = 0
        gainMax = 73
        hwMin = 2_083_334
        hwMax = 61_440_000
        var claimed: UsbInterface? = null
        val executor = Executors.newSingleThreadExecutor { thread -> Thread(thread, "onair-pluto-ctl").apply { isDaemon = true } }
        controlExecutor = executor
        try {
            runCatching {
                syncControl()
                claimed = claim(connection, device)
                startPump(connection)
                onStatus("PlutoSDR · initialising")
                try {
                    bringUp()
                } catch (error: IOException) {
                    val message = error.message.orEmpty()
                    if (stop || !(message.contains("unexpected reply") || message.contains("no reply") || message.contains("write not taken"))) throw error
                    log("bring-up out of step ($message), retrying")
                    streamOpen = false
                    Thread.sleep(500)
                    bringUp()
                }
                val slips = ArrayDeque<Long>()
                while (!stop) {
                    syncControl()
                    setRate(targetRateHz)
                    applyRx(true, onStatus)
                    val ending = try {
                        stream(onStatus)
                    } catch (error: IOException) {
                        if (stop || !error.message.orEmpty().contains("unexpected reply")) throw error
                        val now = System.currentTimeMillis()
                        slips.addLast(now)
                        while (slips.isNotEmpty() && now - slips.first() > 60_000) slips.removeFirst()
                        if (slips.size > 3) throw error
                        log("stream out of step (${error.message}), resetting pipes")
                        recoverPipes()
                        continue
                    }
                    if (ending == Ending.STOP) break
                }
            }.onFailure { error ->
                if (!stop) {
                    log("PlutoSDR stopped: ${error.message ?: error.javaClass.simpleName}")
                    onStatus("PlutoSDR stopped: ${error.message ?: error.javaClass.simpleName}")
                }
            }
        } finally {
            executor.shutdown()
            runCatching { executor.awaitTermination(3, TimeUnit.SECONDS) }
            controlExecutor = null
            for (pipe in pipes) pipe.halt()
            if (streamOpen) runCatching { pipeCommand(PIPE_CLOSE, streamPipeIndex) }
            runCatching { pipeCommand(PIPE_RESET, 0) }
            stopPump()
            drainAndClose(connection, pipes.flatMap { it.liveRequests() })
            pipes = emptyList()
            controlPipe = null
            streamPipe = null
            claimed?.let { runCatching { connection.releaseInterface(it) } }
            running = false
            log("receive loop stopped")
        }
    }

    private fun claim(connection: UsbDeviceConnection, device: UsbDevice): UsbInterface {
        fun bulk(intf: UsbInterface) = (0 until intf.endpointCount).map { intf.getEndpoint(it) }
            .filter { it.type == UsbConstants.USB_ENDPOINT_XFER_BULK }
        fun paired(intf: UsbInterface): Boolean {
            val endpoints = bulk(intf)
            return endpoints.size >= 4 && endpoints.size % 2 == 0 &&
                endpoints.withIndex().all { (index, endpoint) ->
                    endpoint.direction == if (index % 2 == 1) UsbConstants.USB_DIR_OUT else UsbConstants.USB_DIR_IN
                }
        }
        val interfaces = (0 until device.interfaceCount).map { device.getInterface(it) }
        val named = interfaces.firstOrNull { it.name == "IIO" }
        val intf = named ?: interfaces.firstOrNull(::paired)
            ?: throw IOException("no IIO interface on this Pluto (firmware older than v0.30 has none)")
        interfaceIndex = intf.id
        if (!connection.claimInterface(intf, true)) throw IOException("could not claim the Pluto's IIO interface ${intf.id}; another app may have it")
        val endpoints = bulk(intf)
        val count = endpoints.size / 2
        if (count < 2) throw IOException("the IIO interface has $count pipe(s); it needs two")
        val largeReads = android.os.Build.VERSION.SDK_INT >= 28
        pipes = List(count) { index ->
            val input = endpoints[2 * index]
            val output = endpoints[2 * index + 1]
            if (input.direction != UsbConstants.USB_DIR_IN || output.direction != UsbConstants.USB_DIR_OUT) {
                throw IOException("the IIO interface endpoints are not in IN/OUT pairs")
            }
            val stream = index == count - 1
            Pipe(
                connection, index, input, output,
                if (stream) (if (largeReads) 8 else 64) else 1,
                if (stream) (if (largeReads) 131_072 else 16_384) else (if (largeReads) 65_536 else 16_384),
            )
        }
        streamPipeIndex = count - 1
        controlPipe = pipes[0]
        streamPipe = pipes.last()
        log("IIO interface $interfaceIndex, $count pipes, stream pipe $streamPipeIndex")
        return intf
    }

    private fun startPump(connection: UsbDeviceConnection) {
        pumpOn = true
        pumpThread = Thread({
            var failures = 0
            while (pumpOn) {
                val outcome = runCatching { connection.requestWait(100L) }
                val error = outcome.exceptionOrNull()
                if (error is TimeoutException) continue
                if (error != null) {
                    pipes.forEach { it.fail("USB reads failed: ${error.message}") }
                    break
                }
                val request = outcome.getOrNull()
                if (request == null) {
                    if (++failures >= 100) {
                        pipes.forEach { it.fail("USB reads keep failing; the Pluto may have been unplugged") }
                        break
                    }
                    runCatching { Thread.sleep(2) }
                    continue
                }
                failures = 0
                (request.clientData as? Pipe)?.done(request)
            }
        }, "onair-pluto-usb").apply {
            isDaemon = true
            priority = Thread.MAX_PRIORITY
            start()
        }
    }

    private fun stopPump() {
        pumpOn = false
        runCatching { pumpThread?.join(1000) }
        pumpThread = null
    }

    private fun bringUp() {
        val control = controlPipe!!
        for (pipe in pipes) {
            pipe.clear()
            pipe.start()
        }
        val start = System.currentTimeMillis()
        while (System.currentTimeMillis() - start < 3000 && pipes.any { System.currentTimeMillis() - it.lastAt < 300 }) Thread.sleep(50)
        Thread.sleep(150)
        for (pipe in pipes) {
            pipe.halt()
            pipe.clear()
        }
        pipeCommand(PIPE_RESET, 0)
        pipeCommand(PIPE_OPEN, 0)
        control.clear()
        val version = runCatching {
            command { pipe ->
                pipe.write("VERSION\r\n", 2500)
                pipe.line(2500)
            }
        }.getOrElse { error ->
            throw IOException("the Pluto's USB service is not answering (${error.message})")
        }
        val xml = command { pipe ->
            pipe.write("PRINT\r\n")
            val count = pipe.int()
            if (count < 0) throw iioErr("PRINT", count)
            String(pipe.exact(count + 1, 10_000), 0, count, Charsets.UTF_8)
        }
        readContext(xml)
        log("iiod ${version.trim()}, ${hwModel.ifEmpty { "model unknown" }}, firmware ${firmware.ifEmpty { "?" }}")
        var low = 70_000_000L
        var high = 6_000_000_000L
        range3(optional { attr("OUTPUT", "altvoltage0", "frequency_available") })?.let { (first, last) ->
            low = first.roundToLong()
            high = last.roundToLong()
        }
        range3(optional { attr("INPUT", "voltage0", "sampling_frequency_available") })?.let { (first, last) ->
            hwMin = ceil(first).toInt()
            hwMax = last.toInt()
        }
        minHz = low
        maxHz = high
        readGainRange()
        label = "PlutoSDR · ${model.ifEmpty { "AD936x" }.uppercase()}"
        log("tunes ${"%.0f".format(minHz / 1e6)} MHz to ${"%.2f".format(maxHz / 1e9)} GHz, samples ${"%.3f".format(hwMin / 1e6)} to ${"%.2f".format(hwMax / 1e6)} Msps, gain $gainMin to $gainMax dB")
        optional { write("OUTPUT", "altvoltage0", "powerdown", "0") }
        optional {
            command { pipe ->
                pipe.write("SET $rxId BUFFERS_COUNT 8\r\n")
                val result = pipe.int()
                if (result < 0) throw iioErr("BUFFERS_COUNT", result)
            }
        }
        pipeCommand(PIPE_OPEN, streamPipeIndex)
        streamOpen = true
        val receive = streamPipe!!
        receive.clear()
        receive.write("TIMEOUT 4000\r\n")
        val timeout = receive.count(maskWords).n
        if (timeout < 0) log("stream timeout not set ($timeout)")
    }

    private fun recoverPipes() {
        for (index in 0 until 120) {
            if (!controlBusy.get()) break
            Thread.sleep(50)
        }
        streamOpen = false
        pipeCommand(PIPE_RESET, 0)
        for (pipe in pipes) pipe.start()
        val start = System.currentTimeMillis()
        while (System.currentTimeMillis() - start < 2000 && pipes.any { System.currentTimeMillis() - it.lastAt < 200 }) Thread.sleep(40)
        Thread.sleep(100)
        for (pipe in pipes) {
            pipe.halt()
            pipe.clear()
        }
        pipeCommand(PIPE_OPEN, 0)
        pipeCommand(PIPE_OPEN, streamPipeIndex)
        streamOpen = true
        val receive = streamPipe!!
        receive.write("TIMEOUT 4000\r\n")
        runCatching { receive.count(maskWords) }
        applied = null
    }

    private var hwModel = ""
    private var firmware = ""
    private var model = ""

    private fun readContext(xml: String) {
        val parser = android.util.Xml.newPullParser()
        parser.setInput(java.io.StringReader(xml))
        val context = HashMap<String, String>()
        val devices = HashMap<String, String>()
        var currentDevice: String? = null
        var channelId: String? = null
        var channelType: String? = null
        var receiveChannels = 0
        val receiveIndex = HashMap<String, Int>()
        var event = parser.eventType
        while (event != org.xmlpull.v1.XmlPullParser.END_DOCUMENT) {
            if (event == org.xmlpull.v1.XmlPullParser.START_TAG) {
                fun attribute(name: String): String? = parser.getAttributeValue(null, name)
                when (parser.name) {
                    "context-attribute" -> attribute("name")?.let { context[it] = attribute("value").orEmpty() }
                    "device" -> {
                        currentDevice = attribute("name")
                        val id = attribute("id")
                        if (currentDevice != null && id != null && currentDevice !in devices) devices[currentDevice!!] = id
                    }
                    "channel" -> {
                        if (currentDevice == "cf-ad9361-lpc") receiveChannels++
                        channelId = attribute("id")
                        channelType = attribute("type")
                    }
                    "scan-element" -> {
                        val id = channelId
                        val index = attribute("index")?.toIntOrNull()
                        if (id != null && index != null && currentDevice == "cf-ad9361-lpc" && channelType == "input" && id !in receiveIndex) {
                            receiveIndex[id] = index
                        }
                    }
                }
            } else if (event == org.xmlpull.v1.XmlPullParser.END_TAG) {
                when (parser.name) {
                    "device" -> currentDevice = null
                    "channel" -> {
                        channelId = null
                        channelType = null
                    }
                }
            }
            event = parser.next()
        }
        hwModel = context["hw_model"].orEmpty()
        firmware = context["fw_version"].orEmpty()
        model = context["ad9361-phy,model"].orEmpty().ifEmpty {
            Regex("AD936\\d", RegexOption.IGNORE_CASE).find(hwModel)?.value.orEmpty()
        }
        phyId = devices["ad9361-phy"] ?: throw IOException("this IIO context has no AD936x")
        rxId = devices["cf-ad9361-lpc"] ?: throw IOException("this IIO context has no AD936x")
        val words = maxOf(1, (receiveChannels + 31) / 32)
        val mask = IntArray(words)
        for ((id, fallback) in listOf("voltage0" to 0, "voltage1" to 1)) {
            val index = receiveIndex[id] ?: fallback
            mask[index shr 5] = mask[index shr 5] or (1 shl (index and 31))
        }
        maskHex = (words - 1 downTo 0).joinToString("") { "%08x".format(mask[it]) }
        maskWords = words
    }

    private enum class Ending { STOP, RATE }

    private fun bufferSamples(): Int =
        minOf(262_144, maxOf(32_768, (hwRate * 0.025 / 32_768).roundToInt() * 32_768))

    private fun clampRate(want: Int): Int = maxOf(200_000, minOf(hwMax, want))

    private fun stream(onStatus: (String) -> Unit): Ending {
        val pipe = streamPipe!!
        val samples = bufferSamples()
        val bytes = samples * 4
        val decimation = hwRate / appliedRate
        pipe.write("OPEN $rxId $samples $maskHex\r\n")
        val status = pipe.count(maskWords).n
        if (status < 0) throw iioErr("OPEN", status)
        val outputRate = appliedRate
        converter.configure(decimation, maxOf(4096, minOf(65_536, (outputRate * 2 * 0.02).roundToInt())))
        lastBufferSamples = samples / decimation
        val clean = CLEAN_RATE
        var tokens = samples.toDouble()
        var lastToken = System.nanoTime()
        var outstanding = false
        var remaining = 0
        var fresh = false
        var ending: Ending? = null
        fun ask() {
            if (ending != null || outstanding) return
            if (outputRate > clean) {
                while (true) {
                    val now = System.nanoTime()
                    tokens = minOf(samples.toDouble(), tokens + (now - lastToken) / 1e9 * minOf(BURST_BUDGET, clean))
                    lastToken = now
                    if (tokens >= samples || stop || clampRate(targetRateHz) != appliedRate) break
                    Thread.sleep(4)
                }
                tokens -= samples
            }
            pipe.write("READBUF $rxId $bytes\r\n")
            outstanding = true
            remaining = bytes
            fresh = true
        }
        ask()
        var lastStatus = 0L
        log("streaming ${"%.3f".format(appliedFreq / 1e6)} MHz at ${"%.3f".format(outputRate / 1e6)} Msps, ${samples} samples/buffer")
        while (outstanding) {
            val got = pipe.count(maskWords, bytes)
            val count = got.n
            if (got.masks > 0) extraMasks += got.masks
            if (got.slipped) {
                converter.resync()
                resyncs++
                val now = System.currentTimeMillis()
                if (now - lastResyncLog > 10_000) {
                    lastResyncLog = now
                    log("stream back in step ($resyncs times): a few samples dropped")
                }
            }
            if (count < 0) throw iioErr("READBUF", count)
            if (count == 0) {
                outstanding = false
                ask()
                continue
            }
            if (fresh) {
                fresh = false
                val reported = pipe.takeMask(maskWords)
                if (reported != null && reported != maskSeen) {
                    maskSeen = reported
                    if (reported != maskHex) log("daemon reports channel mask $reported (asked $maskHex)")
                }
            }
            pipe.consume(count) { buffer, offset, length -> converter.push(buffer, offset, length) }
            converter.flush()
            remaining -= count
            if (remaining <= 0) outstanding = false
            controlFatal?.let { throw IOException(it) }
            syncControl()
            kickControl(onStatus)
            if (ending == null) {
                if (stop) ending = Ending.STOP
                else if (clampRate(targetRateHz) != appliedRate) ending = Ending.RATE
            }
            ask()
            val now = System.currentTimeMillis()
            if (now - lastStatus > 1000) {
                lastStatus = now
                onStatus("$label · ${"%.3f".format((applied?.freqHz ?: targetFreqHz) / 1e6)} MHz")
            }
        }
        pipe.write("CLOSE $rxId\r\n")
        val closed = runCatching { pipe.count(maskWords).n }.getOrDefault(-5)
        if (closed < 0) log("CLOSE $closed")
        if (extraMasks > 0) {
            log("stepped over $extraMasks repeated mask line(s)")
            extraMasks = 0
        }
        return ending ?: Ending.STOP
    }

    private fun firstLook(bytes: ByteArray, length: Int) {
        debugBuffers++
        var nonZero = 0
        var minimum = 127
        var maximum = -128
        for (index in 0 until length) {
            val value = (bytes[index].toInt() and 0xff) - 128
            if (value != 0) nonZero++
            if (value < minimum) minimum = value
            if (value > maximum) maximum = value
        }
        log("raw IQ: $length bytes, $nonZero non-zero, range $minimum..$maximum")
        if (nonZero == 0) log("all-zero samples: check the antenna on the RX port")
    }

    private fun syncControl() {
        val fields = runCatching { RadioNative.nativePlutoControl().split('\t') }.getOrNull() ?: return
        if (fields.size < 4) return
        fields[0].toDoubleOrNull()?.takeIf { it > 0 }?.let { targetFreqHz = it.roundToLong() }
        fields[1].toDoubleOrNull()?.takeIf { it > 0 }?.let { targetRateHz = it.roundToInt() }
        fields[2].toDoubleOrNull()?.let { targetGainDb = it.roundToInt() }
        hwAgc = fields[3] == "1"
    }

    private fun snapshot() = Applied(targetFreqHz, targetGainDb, hwAgc)

    private fun pending(): Boolean = applied != snapshot()

    private fun kickControl(onStatus: (String) -> Unit) {
        if (controlBusy.get() || !pending()) return
        val executor = controlExecutor ?: return
        if (!controlBusy.compareAndSet(false, true)) return
        try {
            executor.execute {
                try {
                    runCatching { applyRx(false, onStatus) }
                        .onSuccess { controlSaid = null }
                        .onFailure { error ->
                            if (error is IioRefused) {
                                if (error.message != controlSaid) log("control refused: ${error.message}")
                                controlSaid = error.message
                            } else {
                                controlFatal = "control failed: ${error.message}"
                            }
                        }
                } finally {
                    controlBusy.set(false)
                }
            }
        } catch (_: RejectedExecutionException) {
            controlBusy.set(false)
        }
    }

    private fun applyRx(all: Boolean, onStatus: (String) -> Unit) {
        val want = snapshot()
        val had = if (all) null else applied
        var retuned = false
        if (had == null || had.freqHz != want.freqHz) {
            val frequency = want.freqHz.coerceIn(minHz, maxHz)
            write("OUTPUT", "altvoltage0", "frequency", frequency.toString())
            appliedFreq = want.freqHz
            readGainRange()
            retuned = true
            onStatus("$label · ${"%.3f".format(want.freqHz / 1e6)} MHz")
        }
        if (retuned || had == null || had.gainDb != want.gainDb || had.hwAgc != want.hwAgc) {
            if (had == null || had.hwAgc != want.hwAgc) {
                write("INPUT", "voltage0", "gain_control_mode", if (want.hwAgc) "slow_attack" else "manual")
            }
            if (!want.hwAgc) {
                write("INPUT", "voltage0", "hardwaregain", want.gainDb.coerceIn(gainMin, gainMax).toString())
            }
        }
        applied = want
    }

    private fun readGainRange() {
        range3(optional { attr("INPUT", "voltage0", "hardwaregain_available") })?.let { (first, last) ->
            gainMin = floor(first).toInt()
            gainMax = floor(last).toInt()
        }
    }

    private fun setRate(want: Int) {
        val rate = clampRate(want)
        val decimation = if (rate >= hwMin) 1 else ceil(hwMin.toDouble() / rate).toInt()
        val chipRate = rate * decimation
        write("INPUT", "voltage0", "sampling_frequency", chipRate.toString())
        val bandwidth = range3(optional { attr("INPUT", "voltage0", "rf_bandwidth_available") })
        val bandwidthHz = maxOf(bandwidth?.first?.toInt() ?: 200_000, minOf(bandwidth?.second?.toInt() ?: 56_000_000, rate))
        optional { write("INPUT", "voltage0", "rf_bandwidth", bandwidthHz.toString()) }
        hwRate = chipRate
        appliedRate = rate
    }

    private fun <T> command(block: (Pipe) -> T): T = synchronized(controlLock) { block(controlPipe!!) }

    private fun attr(direction: String, channel: String, name: String): String = command { pipe ->
        pipe.write("READ $phyId $direction $channel $name\r\n")
        val count = pipe.int()
        if (count < 0) throw iioErr("READ $channel $name", count)
        String(pipe.exact(count + 1), 0, count, Charsets.UTF_8).trimEnd('\u0000').trim()
    }

    private fun write(direction: String, channel: String, name: String, value: String) = command { pipe ->
        val bytes = (value + "\u0000").toByteArray(Charsets.US_ASCII)
        pipe.write("WRITE $phyId $direction $channel $name ${bytes.size}\r\n")
        pipe.write(bytes)
        val result = pipe.int()
        if (result < 0) throw iioErr("WRITE $channel $name=$value", result)
    }

    private fun pipeCommand(request: Int, pipe: Int) {
        val result = connection.controlTransfer(0x41, request, pipe, interfaceIndex, null, 0, 1000)
        if (result < 0) throw IOException("IIO pipe control $request/$pipe failed ($result)")
        if (request == PIPE_RESET) Thread.sleep(20)
    }

    private fun drainAndClose(connection: UsbDeviceConnection, requests: List<UsbRequest>) {
        if (requests.isEmpty()) return
        requests.forEach { runCatching { it.cancel() } }
        val left = requests.toMutableSet()
        val deadline = System.currentTimeMillis() + 500
        while (left.isNotEmpty() && System.currentTimeMillis() < deadline) {
            val request = try {
                connection.requestWait(50L)
            } catch (_: TimeoutException) {
                null
            } catch (_: IllegalStateException) {
                break
            }
            if (request != null) left.remove(request)
        }
        requests.forEach { if (it !in left) runCatching { it.close() } }
    }
}
