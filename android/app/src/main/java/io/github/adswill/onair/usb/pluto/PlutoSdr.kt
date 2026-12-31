// SPDX-License-Identifier: GPL-3.0-only
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Copyright (C) RocketGod (RocketGod-git), Mayhem Mobile
// Copyright (C) Chang Yuhao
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
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.roundToInt
import kotlin.math.roundToLong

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
    const val MIN_RATE = 200_000
    private const val PIPE_TIMEOUT_MS = 500
    private const val CLEAN_UP_MS = 650L   // from the stop request to the released interface, also when the board is silent

    private val HEX_LINE = Regex("^[0-9a-fA-F]+$")
    private val INT_LINE = Regex("^-?\\d+$")
    private val ERRNO = mapOf(
        1 to "not permitted", 2 to "no such attribute", 5 to "I/O error", 16 to "busy", 19 to "no such device",
        22 to "invalid value", 32 to "broken pipe", 110 to "timed out",
    )

    fun isPluto(d: UsbDevice): Boolean = d.vendorId == VID && d.productId == PID

    @Volatile var running = false
        private set
    private val stopping = PlutoStop()
    @Volatile var blocksOut = 0L
        private set
    @Volatile private var targetFreqHz = 100_000_000L
    @Volatile private var targetRateHz = 2_400_000
    @Volatile private var targetGainDb = 30
    @Volatile private var hwAgc = false
    /** The gain the board's own AGC holds, dB, read once a second while it is on; NaN while it is not known. */
    @Volatile var agcGainDb = Double.NaN
        private set
    @Volatile private var tuneHz = tuneRange(null, "")
    @Volatile private var refusedHz = 0L   // the last frequency asked for that the board does not tune; it stays at appliedFreq
    @Volatile private var onNotice: (PlutoNotice) -> Unit = {}
    @Volatile private var gainMin = 0
    @Volatile private var gainMax = 73
    @Volatile private var hwMin = 2_083_334
    @Volatile private var hwMax = 61_440_000
    @Volatile private var appliedRate = 0
    @Volatile private var appliedFreq = 0L
    @Volatile private var label = "PlutoSDR"

    /** Asks the driver to stop; it does so within [CLEAN_UP_MS], see [awaitStopped]. Does not wait. */
    fun abort() = stopping.request()

    fun awaitStreaming(timeoutMs: Long): Boolean {
        val deadline = System.currentTimeMillis() + timeoutMs
        while (running && blocksOut == 0L && System.currentTimeMillis() < deadline) Thread.sleep(25)
        return running && blocksOut > 0L
    }

    fun awaitStopped(timeoutMs: Long) {
        val deadline = System.currentTimeMillis() + timeoutMs
        while (running && System.currentTimeMillis() < deadline) Thread.sleep(20)
    }

    /**
     * Starts receiving on threads of its own; false while an earlier session still runs. [onStatus] gets lines for the log,
     * [onNotice] what the user has to be told. Both are called on the driver's threads and must not block.
     */
    fun start(connection: UsbDeviceConnection, device: UsbDevice, onStatus: (String) -> Unit, onNotice: (PlutoNotice) -> Unit = {}): Boolean {
        if (running) return false
        running = true
        stopping.clear()
        this.onNotice = onNotice
        blocksOut = 0
        agcGainDb = Double.NaN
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

        val lock = Object()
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
                    runCatching { connection.controlTransfer(0x02, 0x01, 0x00, epIn.address, null, 0, 100) }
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
            if (!stopping.await(lock, milliseconds.toLong()) { sequence != seen }) throw IOException("IIO pipe $id: no reply in $milliseconds ms")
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

        /** Sends a command or an attribute's value: always less than one USB packet, as [PlutoStop.send] needs. */
        fun write(bytes: ByteArray, milliseconds: Int = 5000) {
            val sent = stopping.send(milliseconds.toLong()) { turn -> connection.bulkTransfer(epOut, bytes, bytes.size, turn) }
            if (sent != bytes.size) throw IOException("IIO pipe $id: write not taken in $milliseconds ms ($sent)")
        }

        fun write(text: String, milliseconds: Int = 5000) = write(text.toByteArray(Charsets.US_ASCII), milliseconds)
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
    private var rateCheck = RateCheck(0)
    private var resyncs = 0
    private var lastResyncLog = 0L
    @Volatile private var applied: Applied? = null
    private val controlBusy = java.util.concurrent.atomic.AtomicBoolean(false)
    @Volatile private var controlFatal: String? = null
    private var controlSaid: String? = null
    private val controlLock = Any()
    private var controlExecutor: ExecutorService? = null
    private var pump: PlutoPump? = null
    private var debugBuffers = 0

    private val converter = IqOut { samples, length ->
        if (debugBuffers < 3) firstLook(samples, length)
        blocksOut++
        runCatching { RadioNative.nativePlutoPush(samples, length) }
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
        resyncs = 0
        lastResyncLog = 0
        debugBuffers = 0
        refusedHz = 0
        rateCheck = RateCheck(0)
        var reported = false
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
                val intf = findInterface(device)
                if (!connection.claimInterface(intf, true)) throw IOException("could not claim the Pluto's IIO interface ${intf.id}; another app may have it")
                claimed = intf   // from here on the clean-up below releases it
                openPipes(connection, intf)
                startPump(connection)
                onStatus("PlutoSDR · initialising")
                try {
                    bringUp()
                } catch (error: IOException) {
                    val message = error.message.orEmpty()
                    if (stopping.requested || !(message.contains("unexpected reply") || message.contains("no reply") || message.contains("write not taken"))) throw error
                    log("bring-up out of step ($message), retrying")
                    streamOpen = false
                    pause(500)
                    bringUp()
                }
                val slips = ArrayDeque<Long>()
                while (!stopping.requested) {
                    syncControl()
                    setRate(targetRateHz)
                    applyRx(true, onStatus)
                    if (!reported) {
                        reported = true
                        // the native side knows the radio by the name it was attached with, the device's
                        RadioNative.nativePlutoReport(device.deviceName, tuneHz.first.toDouble(), tuneHz.last.toDouble(), hwMax.toDouble(), gainMin.toDouble(), gainMax.toDouble())
                    }
                    val ending = try {
                        stream(onStatus)
                    } catch (error: IOException) {
                        if (stopping.requested || !error.message.orEmpty().contains("unexpected reply")) throw error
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
                if (!stopping.requested) {
                    log("$PLUTO_STOPPED${error.message ?: error.javaClass.simpleName}")
                    onStatus("$PLUTO_STOPPED${error.message ?: error.javaClass.simpleName}")
                }
            }
        } finally {
            stopping.request()   // also after an error: the control thread may still wait for the radio
            val end = stopping.limit(Long.MAX_VALUE, CLEAN_UP_MS)
            fun within(milliseconds: Long): Long = (end - PlutoStop.nowMs()).coerceIn(20, milliseconds)
            runCatching {
                executor.shutdown()
                runCatching { executor.awaitTermination(within(250), TimeUnit.MILLISECONDS) }
                controlExecutor = null
                for (pipe in pipes) pipe.halt()
                if (streamOpen) pipeRequest(PIPE_CLOSE, streamPipeIndex, within(100).toInt())
                pipeRequest(PIPE_RESET, 0, within(100).toInt())
                pump?.stop(within(200))
                pump = null
                drainAndClose(connection, pipes.flatMap { it.liveRequests() }, within(100))
            }.onFailure { error -> log("clean-up: ${error.message ?: error.javaClass.simpleName}") }
            pipes = emptyList()
            controlPipe = null
            streamPipe = null
            claimed?.let { runCatching { connection.releaseInterface(it) } }
            running = false
            log("receive loop stopped")
        }
    }

    /** Sleeps, and ends the driver's work when it is asked to stop. */
    private fun pause(milliseconds: Long) {
        if (!stopping.sleep(milliseconds)) throw IOException("stopped")
    }

    private fun bulkEndpoints(intf: UsbInterface): List<UsbEndpoint> =
        (0 until intf.endpointCount).map { intf.getEndpoint(it) }.filter { it.type == UsbConstants.USB_ENDPOINT_XFER_BULK }

    private fun findInterface(device: UsbDevice): UsbInterface {
        fun paired(intf: UsbInterface): Boolean {
            val endpoints = bulkEndpoints(intf)
            return endpoints.size >= 4 && endpoints.size % 2 == 0 &&
                endpoints.withIndex().all { (index, endpoint) ->
                    endpoint.direction == if (index % 2 == 1) UsbConstants.USB_DIR_OUT else UsbConstants.USB_DIR_IN
                }
        }
        val interfaces = (0 until device.interfaceCount).map { device.getInterface(it) }
        return interfaces.firstOrNull { it.name == "IIO" } ?: interfaces.firstOrNull(::paired)
            ?: throw IOException("no IIO interface on this Pluto (firmware older than v0.30 has none)")
    }

    private fun openPipes(connection: UsbDeviceConnection, intf: UsbInterface) {
        interfaceIndex = intf.id
        val endpoints = bulkEndpoints(intf)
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
        stopping.waiters = pipes.map { it.lock }
        log("IIO interface $interfaceIndex, $count pipes, stream pipe $streamPipeIndex")
    }

    private fun startPump(connection: UsbDeviceConnection) {
        val own = pipes   // this session's: a pump that ends late must not fail the next one's
        var failures = 0
        pump = PlutoPump("onair-pluto-usb") {
            val outcome = runCatching { connection.requestWait(100L) }
            val error = outcome.exceptionOrNull()
            val request = outcome.getOrNull()
            when {
                error is TimeoutException -> true
                error != null -> {
                    own.forEach { it.fail("USB reads failed: ${error.message}") }
                    false
                }
                request != null -> {
                    failures = 0
                    (request.clientData as? Pipe)?.done(request)
                    true
                }
                ++failures >= 100 -> {
                    own.forEach { it.fail("USB reads keep failing; the Pluto may have been unplugged") }
                    false
                }
                else -> {
                    runCatching { Thread.sleep(2) }
                    true
                }
            }
        }
    }

    private fun bringUp() {
        val control = controlPipe!!
        for (pipe in pipes) {
            pipe.clear()
            pipe.start()
        }
        val start = System.currentTimeMillis()
        while (System.currentTimeMillis() - start < 3000 && pipes.any { System.currentTimeMillis() - it.lastAt < 300 }) pause(50)
        pause(150)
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
        tuneHz = tuneRange(optional { attr("OUTPUT", "altvoltage0", "frequency_available") }, model)
        parseRange(optional { attr("INPUT", "voltage0", "sampling_frequency_available") })?.let { (first, last) ->
            hwMin = ceil(first).toInt()
            hwMax = last.toInt()
        }
        readGainRange()
        label = "PlutoSDR · ${model.ifEmpty { "AD936x" }.uppercase()}"
        log("tunes ${"%.0f".format(tuneHz.first / 1e6)} MHz to ${"%.2f".format(tuneHz.last / 1e9)} GHz, samples ${"%.3f".format(hwMin / 1e6)} to ${"%.2f".format(hwMax / 1e6)} Msps, gain $gainMin to $gainMax dB")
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
            pause(50)
        }
        streamOpen = false
        pipeCommand(PIPE_RESET, 0)
        for (pipe in pipes) pipe.start()
        val start = System.currentTimeMillis()
        while (System.currentTimeMillis() - start < 2000 && pipes.any { System.currentTimeMillis() - it.lastAt < 200 }) pause(40)
        pause(100)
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

    private fun clampRate(want: Int): Int = maxOf(MIN_RATE, minOf(hwMax, want))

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
        if (rateCheck.rateHz != outputRate) rateCheck = RateCheck(outputRate) else rateCheck.restart()
        var outstanding = false
        var remaining = 0
        var fresh = false
        var ending: Ending? = null
        fun ask() {
            if (ending != null || outstanding) return
            pipe.write("READBUF $rxId $bytes\r\n")
            outstanding = true
            remaining = bytes
            fresh = true
        }
        ask()
        var lastGainRead = 0L
        log("streaming ${"%.3f".format(appliedFreq / 1e6)} MHz at ${"%.3f".format(outputRate / 1e6)} Msps, ${samples} samples/buffer")
        while (outstanding) {
            val reply = pipe.count(maskWords, bytes)
            val count = reply.n
            if (reply.masks > 0) extraMasks += reply.masks
            if (reply.slipped) {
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
            var made = 0
            pipe.consume(count) { buffer, offset, length -> made += converter.push(buffer, offset, length) }
            converter.flush()
            val got = rateCheck.add(made, PlutoStop.nowMs())
            if (got > 0) {
                log("only ${"%.3f".format(got / 1e6)} of ${"%.3f".format(outputRate / 1e6)} Msps arrive over USB")
                onNotice(PlutoNotice.TooSlow(outputRate, got))
            }
            remaining -= count
            if (remaining <= 0) outstanding = false
            controlFatal?.let { throw IOException(it) }
            syncControl()
            val now = System.currentTimeMillis()
            val gainDue = hwAgc && now - lastGainRead > 1000
            if (gainDue) lastGainRead = now
            kickControl(gainDue, onStatus)
            if (ending == null) {
                if (stopping.requested) ending = Ending.STOP
                else if (clampRate(targetRateHz) != appliedRate) ending = Ending.RATE
            }
            ask()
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

    private fun firstLook(samples: ShortArray, length: Int) {
        debugBuffers++
        var nonZero = 0
        var minimum = 32767
        var maximum = -32768
        for (index in 0 until length) {
            val value = samples[index].toInt()
            if (value != 0) nonZero++
            if (value < minimum) minimum = value
            if (value > maximum) maximum = value
        }
        log("raw IQ: $length values, $nonZero non-zero, range $minimum..$maximum")
        if (nonZero == 0) log("all-zero samples: check the antenna on the RX port")
    }

    private fun syncControl() {
        val fields = runCatching { RadioNative.nativePlutoControl().split('\t') }.getOrNull() ?: return
        if (fields.size < 4) return
        fields[0].toDoubleOrNull()?.takeIf { it > 0 }?.let { targetFreqHz = it.roundToLong() }
        if (targetFreqHz != refusedHz) refusedHz = 0
        fields[1].toDoubleOrNull()?.takeIf { it > 0 }?.let { targetRateHz = it.roundToInt() }
        fields[2].toDoubleOrNull()?.let { targetGainDb = it.roundToInt() }
        hwAgc = fields[3] == "1"
    }

    private fun pending(): Boolean {
        val target = targetFreqHz
        return applied != Applied(if (target == refusedHz) appliedFreq else target, targetGainDb, hwAgc)
    }

    /** The board does not tune to [want]: says so once, and returns the frequency it stays at. Without one there is nothing to receive. */
    private fun refuse(want: Long): Long {
        val stays = appliedFreq
        if (want != refusedHz) {
            refusedHz = want
            log("not tuned to ${"%.3f".format(want / 1e6)} MHz: this board covers ${"%.0f".format(tuneHz.first / 1e6)} to ${"%.0f".format(tuneHz.last / 1e6)} MHz")
            onNotice(PlutoNotice.NotTuned(want, tuneHz.first, tuneHz.last, stays))
        }
        if (stays == 0L) throw IOException("this board does not tune to ${"%.3f".format(want / 1e6)} MHz")
        return stays
    }

    /** Applies what the receiver asks for, and reads the AGC's gain when [readGain], on the control thread. */
    private fun kickControl(readGain: Boolean, onStatus: (String) -> Unit) {
        if (controlBusy.get() || !(readGain || pending())) return
        val executor = controlExecutor ?: return
        if (!controlBusy.compareAndSet(false, true)) return
        try {
            executor.execute {
                try {
                    runCatching {
                        if (pending()) applyRx(false, onStatus)
                        if (readGain && applied?.hwAgc == true) agcGainDb = parseGain(optional { attr("INPUT", "voltage0", "hardwaregain") }) ?: Double.NaN
                    }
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
        val target = targetFreqHz
        var want = Applied(if (target in tuneHz) target else refuse(target), targetGainDb, hwAgc)
        val had = if (all) null else applied
        var retuned = false
        if (had == null || had.freqHz != want.freqHz) {
            try {
                write("OUTPUT", "altvoltage0", "frequency", want.freqHz.toString())
            } catch (_: IioRefused) {
                want = want.copy(freqHz = refuse(want.freqHz))
            }
            appliedFreq = want.freqHz
            readGainRange()
            retuned = true
            onStatus("$label · ${"%.3f".format(want.freqHz / 1e6)} MHz")
        }
        if (retuned || had == null || had.gainDb != want.gainDb || had.hwAgc != want.hwAgc) {
            if (had == null || had.hwAgc != want.hwAgc) {
                write("INPUT", "voltage0", "gain_control_mode", if (want.hwAgc) "slow_attack" else "manual")
                agcGainDb = Double.NaN
            }
            if (!want.hwAgc) {
                write("INPUT", "voltage0", "hardwaregain", want.gainDb.coerceIn(gainMin, gainMax).toString())
            }
        }
        applied = want
    }

    private fun readGainRange() {
        parseRange(optional { attr("INPUT", "voltage0", "hardwaregain_available") })?.let { (first, last) ->
            gainMin = floor(first).toInt()
            gainMax = floor(last).toInt()
        }
    }

    private fun setRate(want: Int) {
        val rate = clampRate(want)
        val decimation = if (rate >= hwMin) 1 else ceil(hwMin.toDouble() / rate).toInt()
        val chipRate = rate * decimation
        write("INPUT", "voltage0", "sampling_frequency", chipRate.toString())
        val bandwidth = parseRange(optional { attr("INPUT", "voltage0", "rf_bandwidth_available") })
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

    private fun pipeRequest(request: Int, pipe: Int, timeoutMs: Int): Int =
        connection.controlTransfer(0x41, request, pipe, interfaceIndex, null, 0, timeoutMs)

    private fun pipeCommand(request: Int, pipe: Int) {
        var result = -1
        // nothing interrupts a control transfer: a reset, which may take longer, gets a second turn instead of a longer timeout
        for (turn in 0 until if (request == PIPE_RESET) 2 else 1) {
            if (stopping.overdue) throw IOException("stopped")
            result = pipeRequest(request, pipe, PIPE_TIMEOUT_MS)
            if (result >= 0) break
        }
        if (result < 0) throw IOException("IIO pipe control $request/$pipe failed ($result)")
        if (request == PIPE_RESET) pause(20)
    }

    private fun drainAndClose(connection: UsbDeviceConnection, requests: List<UsbRequest>, timeoutMs: Long) {
        if (requests.isEmpty()) return
        requests.forEach { runCatching { it.cancel() } }
        val left = requests.toMutableSet()
        val deadline = System.currentTimeMillis() + timeoutMs
        while (left.isNotEmpty() && System.currentTimeMillis() < deadline) {
            val request = try {
                connection.requestWait(20L)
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
