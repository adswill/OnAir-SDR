// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.tv

import io.github.adswill.onair.OnAirNative

/**
 * The TV part of libonair.so (native/src/jni_tv.cpp; tools/check_jni.py compares the two): the transport stream of the TV modes cut
 * down to the packets of one service, and the service list of the core's demultiplexer. No decoding happens in the library.
 *
 * THREADING: an exception to the "receiver thread only" rule (docs/ARCHITECTURE.md): these touch only the packet ring of jni_tv.cpp,
 * which has its own lock, and the engine's packet tap and service snapshot, which the engine guards itself. [TvPlayer]'s thread calls
 * them; nothing else in the app does.
 */
object TvNative {
    val loaded: Boolean get() = OnAirNative.loaded

    /** JSON: {"packets":N,"network":..,"services":[{"id","name","provider","type","pmt","pcr","ca","scrambled","caState","lcn","now","next","streams":[...]}]} */
    external fun nativeTvServices(): String
    /** Keep the packets of these PIDs ("256,257"); "" stops. True when at least one PID is kept. Empties the ring. */
    external fun nativeTvSelect(pids: String): Boolean
    /** Whole 188-byte packets into [buf], waiting up to [timeoutMs] for the first; the bytes copied, 0 none yet, -1 nothing selected. */
    external fun nativeTvRead(buf: ByteArray, timeoutMs: Int): Int
    /**
     * Play a transport stream file (also a T2-MI recording, cut down to one PLP) in place of the live multiplex (#498). [scratchDir] holds the rebuilt T2-MI
     * stream. JSON {"t2mi","pid","plp","plps":[..],"duration"}, or "" when the file could not be opened. Slow on a big file: not on the main thread.
     */
    external fun nativeTvFileOpen(path: String, scratchDir: String): String
    /** Stop the file; the live multiplex is the source again. */
    external fun nativeTvFileClose()
    /** A T2-MI file: play PLP [plp]. */
    external fun nativeTvFilePlp(plp: Int): Boolean
    /** "seen\tkept\tdropped\tqueued\tstreamSeconds" */
    external fun nativeTvStats(): String
    /** JSON: {"active":bool,"locked":bool,"selected":N,"ready":bool,"services":[{"id","major","minor","name","category","protocol","hidden"}]} */
    external fun nativeAtsc3Services(): String
    /** Select an ATSC 3.0 SLT service ID to receive its ROUTE/MMTP stream. */
    external fun nativeAtsc3Select(serviceId: Int)
    /** Select a DVB subtitling PID and composition/ancillary page IDs (pid -1 disables decoding). */
    external fun nativeTvSubSelect(pid: Int, compPage: Int, ancPage: Int)
    /** Composited DVB subtitle overlay at [clockSec]; meta (3) = {seq, width, height}. Returns 0 clear, 1 unchanged, -bytes grow, >1 bytes copied. */
    external fun nativeTvSubFrame(clockSec: Double, meta: DoubleArray, out: ByteArray): Int
    /**
     * The newest picture of an analogue TV mode ([AnalogSource]: 0 Analog TV, 1 MAC, 2 FPV video), made by the core's receiver as on the desktop.
     * meta (6): in meta[0] the picture number shown last; out {seq, width, height, colour, untuned, field rate}. RGBA (alpha 255) into [out].
     * The bytes copied, 0 when nothing is newer, -(bytes needed) when [out] is too small.
     */
    external fun nativeAnalogFrame(which: Int, meta: DoubleArray, out: ByteArray): Int

    // ---- the user-installed add-on (docs/CODECS.md): AVS+ video, AC-3 / E-AC-3 sound. Called from the player thread only.
    /** Is the add-on decoder there: "avsplus", "ac3" or "eac3". */
    external fun nativeAddonStatus(name: String): Boolean
    external fun nativeAvsOpen(): Boolean
    external fun nativeAvsClose()
    external fun nativeAvsFlush()
    /** One access unit (the first [size] bytes of [data]); false when the decoder refused it. */
    external fun nativeAvsSend(data: ByteArray, size: Int, ptsUs: Long, key: Boolean): Boolean
    /** The next picture as RGBA into [out]; meta (3) = {width, height, pts}. The bytes copied, 0 none ready, -(bytes needed) when [out] is too small. */
    external fun nativeAvsFrame(meta: LongArray, out: ByteArray): Int
    /** [name] is "ac3" or "eac3". */
    external fun nativeAudOpen(name: String): Boolean
    external fun nativeAudClose()
    /** One whole sync frame. */
    external fun nativeAudFeed(data: ByteArray, size: Int, ptsUs: Long): Boolean
    /** The next block of sound, interleaved stereo S16, into [out]; meta (2) = {sample rate, pts}. Samples copied, 0 none yet, -(needed) when too small. */
    external fun nativeAudRead(out: ShortArray, meta: LongArray): Int

    // ---- MHEG-5 Red Button interactive TV (core/src/tv/mheg_engine.cpp). Called from TvController's background scope.
    external fun nativeMhegStart(serviceId: Int, pids: String): Boolean
    external fun nativeMhegStop()
    external fun nativeMhegKey(code: Int)
    external fun nativeMhegClick(x: Int, y: Int)
    external fun nativeMhegStep(): String
    external fun nativeMhegBitmap(key: String): ByteArray
}
