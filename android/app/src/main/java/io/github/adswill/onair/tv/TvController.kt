// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.tv

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.view.Surface
import io.github.adswill.onair.diag.AppLog
import java.nio.ByteBuffer
import java.util.LinkedHashMap
import java.util.concurrent.atomic.AtomicLong
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import java.util.Locale

/** What the TV panel draws. */
data class TvUiState(
    val visible: Boolean = false,
    val libraryLoaded: Boolean = true,
    val mux: TvMux = TvMux.empty,
    val atsc3: Atsc3Mux = Atsc3Mux.empty,
    val services: List<TvService> = emptyList(),
    val selectedId: Int? = null,
    val audioPid: Int? = null,
    /** The subtitle track chosen (by the user, else the preferred language); null = Off. */
    val subtitleKey: String? = null,
    val subtitleBitmap: Bitmap? = null,
    val notes: List<String> = emptyList(),
    val playback: TvPlaybackStats = TvPlaybackStats(),
    /** A transport stream file plays instead of the live multiplex (#498). */
    val file: TvFileInfo? = null,
    val fileError: Boolean = false,
    val fileLoading: Boolean = false,
    val mhegOpen: Boolean = false,
    val mhegActivePid: Int? = null,
    val mhegFrame: MhegFrame = MhegFrame.empty,
    val mhegBitmaps: Map<String, Bitmap> = emptyMap(),
    val mhegUnavailable: Boolean = false,
) {
    val selected: TvService? get() = services.firstOrNull { it.id == selectedId }
}

/**
 * The TV screen's state, one per process (AppGraph.tv): polls the core's service list while the TV panel is on screen, picks the
 * service and sound track ([pickService], [pickAudio]), and runs the [TvPlayer] on the panel's Surface. Leaving the panel stops the
 * picture and the sound (TV in the background is not offered: it would cost the battery a phone cannot spare).
 */
class TvController(val catalog: DecoderCatalog = AndroidDecoderCatalog(), private val subPrefs: SubtitlePrefs = SubtitlePrefs.Memory()) {
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default + kotlinx.coroutines.CoroutineName("onair-tv-ui"))
    private val _state = MutableStateFlow(TvUiState(libraryLoaded = TvNative.loaded))
    val state: StateFlow<TvUiState> = _state.asStateFlow()

    private data class SubStream(val pid: Int, val page: Int, val anc: Int)

    private val player = TvPlayer(catalog) { st -> _state.update { it.copy(playback = st) } }
    private var poll: Job? = null
    private var subPoll: Job? = null
    private var mhegPoll: Job? = null
    private val mhegSession = AtomicLong(0L)
    private val mhegOpLock = Mutex()
    @Volatile private var mhegActiveSid: Int? = null
    @Volatile private var mhegActivePid: Int? = null
    @Volatile private var mhegActiveFromService: Boolean = false
    @Volatile private var mhegForeground: Boolean = true
    private val mhegBitmapCache = LinkedHashMap<String, Bitmap>(32, 0.75f, true)
    private var mhegCacheBytes = 0L
    private val mhegMu = Any()
    private var surface: Surface? = null
    private var userPickedId: Int? = null
    private var userAudioPid: Int? = null
    /** null: the user has not chosen on this service; "": Off; else a [SubtitleTrack.key]. */
    private var userSubKey: String? = null
    @Volatile private var activeSubStream: SubStream? = null
    private var playing: TvPlayer.Selection? = null
    private var missingSince = 0L

    /** The languages for the sound track, from the phone's settings (ISO 639-2: "eng", "deu" ...). */
    private val languages: List<String> = try {
        listOfNotNull(Locale.getDefault().isO3Language.takeIf { it.isNotBlank() }, "eng")
    } catch (_: Exception) { listOf("eng") }

    fun setVisible(on: Boolean) {
        _state.update { it.copy(visible = on) }
        if (on) {
            if (poll?.isActive != true) {
                poll = scope.launch {
                    while (isActive) {
                        refresh()
                        delay(1000)
                    }
                }
            }
            if (subPoll?.isActive != true) {
                subPoll = scope.launch { runSubtitleLoop() }
            }
        } else {
            poll?.cancel(); poll = null
            subPoll?.cancel(); subPoll = null
            stopMheg()
            selectSubStream(null)
            stopPlayback()
            closeFile()   // a file does not keep playing behind the other panels
        }
    }

    /**
     * Plays the transport stream file at [path] (a /proc/self/fd path of the picked document is fine; [scratchDir] holds the rebuilt PLP stream of
     * a T2-MI recording) instead of the live multiplex. Reads the whole file once, so it runs off the main thread.
     */
    fun openFile(name: String, path: String, scratchDir: String, onDone: (Boolean) -> Unit = {}) {
        if (!TvNative.loaded) { _state.update { it.copy(libraryLoaded = false, fileError = true) }; onDone(false); return }
        _state.update { it.copy(fileLoading = true, fileError = false) }
        scope.launch {
            stopMheg()
            stopPlayback()
            userPickedId = null; userAudioPid = null; userSubKey = null
            val info = try { TvFileInfo.parse(name, TvNative.nativeTvFileOpen(path, scratchDir)) } catch (e: Throwable) { AppLog.e("tv", "file open failed", e); null }
            _state.update { it.copy(file = info, fileError = info == null, fileLoading = false) }
            onDone(info != null)
            refresh()
        }
    }

    /** Back to the live multiplex. */
    fun closeFile() {
        if (_state.value.file == null) return
        scope.launch {
            stopMheg()
            stopPlayback()
            userPickedId = null; userAudioPid = null; userSubKey = null
            try { TvNative.nativeTvFileClose() } catch (e: Throwable) { AppLog.e("tv", "file close failed", e) }
            _state.update { it.copy(file = null, services = emptyList(), mux = TvMux.empty, selectedId = null, mhegUnavailable = false) }
        }
    }

    /** A T2-MI file: another PLP's transport stream. */
    fun selectFilePlp(plp: Int) {
        val f = _state.value.file ?: return
        scope.launch {
            stopMheg()
            stopPlayback()
            userPickedId = null; userAudioPid = null; userSubKey = null
            val ok = try { TvNative.nativeTvFilePlp(plp) } catch (e: Throwable) { false }
            if (ok) _state.update { it.copy(file = f.copy(plp = plp)) }
            refresh()
        }
    }

    fun selectService(id: Int) {
        if (userPickedId != id) stopMheg()
        userPickedId = id; userAudioPid = null; userSubKey = null
        scope.launch { refresh() }
    }

    /** Switch to an ATSC 3.0 SLT service so its ROUTE/MMTP streams replace the current transport output. */
    fun selectAtsc3Service(id: Int) {
        stopMheg()
        if (TvNative.loaded) {
            try { TvNative.nativeAtsc3Select(id) } catch (e: UnsatisfiedLinkError) { AppLog.e("tv", "atsc3 select failed", e) }
        }
        userPickedId = null; userAudioPid = null; userSubKey = null; missingSince = 0
        stopPlayback()
        scope.launch { refresh() }
    }

    /** Pauses or resumes the MHEG-5 polling loop with the TV panel's STARTED lifecycle. */
    fun setMhegForeground(on: Boolean) {
        mhegForeground = on
        if (!on) {
            mhegPoll?.cancel(); mhegPoll = null
        } else if (_state.value.mhegOpen && mhegPoll?.isActive != true) {
            startMhegPoll(mhegSession.get(), immediate = true)
        }
    }

    private fun startMhegPoll(sess: Long, immediate: Boolean) {
        mhegPoll?.cancel()
        mhegPoll = scope.launch {
            var first = true
            while (isActive && mhegForeground && mhegSession.get() == sess) {
                if (!first || !immediate) delay(150)
                first = false
                if (!mhegForeground || mhegSession.get() != sess) break
                val ok = mhegOpLock.withLock {
                    if (mhegSession.get() != sess) return@withLock false
                    stepMhegLocked(sess)
                }
                if (!ok) break
            }
        }
    }

    private fun clearMhegBitmapCache() {
        synchronized(mhegMu) {
            mhegBitmapCache.clear()
            mhegCacheBytes = 0L
        }
    }

    private fun putMhegBitmapCache(key: String, bmp: Bitmap, bytes: Long) {
        if (bytes > MHEG_MAX_CACHE_BYTES) return
        synchronized(mhegMu) {
            mhegBitmapCache.put(key, bmp)?.let { prev ->
                mhegCacheBytes = (mhegCacheBytes - prev.allocationByteCount.toLong()).coerceAtLeast(0L)
            }
            mhegCacheBytes += bytes
            val it = mhegBitmapCache.entries.iterator()
            while ((mhegCacheBytes > MHEG_MAX_CACHE_BYTES || mhegBitmapCache.size > MHEG_MAX_CACHE_ENTRIES) && it.hasNext()) {
                val entry = it.next()
                mhegCacheBytes = (mhegCacheBytes - entry.value.allocationByteCount.toLong()).coerceAtLeast(0L)
                it.remove()
            }
        }
    }

    private fun decodeMhegBitmap(bytes: ByteArray, remainingFrameBytes: Long): Pair<Bitmap, Long>? {
        if (bytes.isEmpty() || remainingFrameBytes <= 0L) return null
        val probe = BitmapFactory.Options().apply { inJustDecodeBounds = true }
        try { BitmapFactory.decodeByteArray(bytes, 0, bytes.size, probe) } catch (_: IllegalArgumentException) { return null } catch (_: OutOfMemoryError) { return null }
        val est = mhegBitmapDecodeBytes(probe.outWidth, probe.outHeight) ?: return null
        if (est > remainingFrameBytes) return null
        val opts = BitmapFactory.Options().apply {
            inPreferredConfig = Bitmap.Config.ARGB_8888
            inScaled = false
        }
        val bmp = try { BitmapFactory.decodeByteArray(bytes, 0, bytes.size, opts) } catch (_: IllegalArgumentException) { return null } catch (_: OutOfMemoryError) { return null } ?: return null
        val actual = bmp.allocationByteCount.toLong().coerceAtLeast(est)
        if (actual > remainingFrameBytes) {
            bmp.recycle()
            return null
        }
        return bmp to actual
    }

    /** Starts the MHEG-5 Red Button app for [carouselPid] (or the service's first carousel PID when null). */
    fun startMheg(carouselPid: Int? = null) {
        if (!TvNative.loaded) { _state.update { it.copy(libraryLoaded = false, mhegUnavailable = true) }; return }
        val st = _state.value
        val sid = st.selectedId
        val chosenPid = carouselPid ?: st.selected?.interactive?.firstOrNull()?.pid
        if (chosenPid == null) {
            _state.update { it.copy(mhegOpen = false, mhegActivePid = null, mhegUnavailable = true) }
            return
        }
        val fromService = st.selected?.interactive?.any { it.pid == chosenPid } == true
        val pids = chosenPid.toString()
        val sess = mhegSession.incrementAndGet()
        mhegActiveSid = sid
        mhegActivePid = chosenPid
        mhegActiveFromService = fromService
        mhegPoll?.cancel(); mhegPoll = null
        clearMhegBitmapCache()
        _state.update { it.copy(mhegUnavailable = false) }
        scope.launch {
            val started = mhegOpLock.withLock {
                if (mhegSession.get() != sess) return@withLock false
                val ok = try { TvNative.nativeMhegStart(sid ?: -1, pids) } catch (e: UnsatisfiedLinkError) { AppLog.e("tv", "mheg start failed", e); false }
                if (mhegSession.get() != sess) return@withLock false
                if (!ok) {
                    mhegActiveSid = null; mhegActivePid = null; mhegActiveFromService = false
                    _state.update { it.copy(mhegOpen = false, mhegActivePid = null, mhegFrame = MhegFrame.empty, mhegBitmaps = emptyMap(), mhegUnavailable = true) }
                    return@withLock false
                }
                _state.update { it.copy(mhegOpen = true, mhegActivePid = chosenPid, mhegUnavailable = false) }
                stepMhegLocked(sess)
            }
            if (started && mhegSession.get() == sess && mhegForeground) {
                startMhegPoll(sess, immediate = false)
            }
        }
    }

    /** Stops any active MHEG-5 Red Button app and clears decoded overlay bitmaps. */
    fun stopMheg() {
        val stopSess = mhegSession.incrementAndGet()
        mhegActiveSid = null
        mhegActivePid = null
        mhegActiveFromService = false
        mhegPoll?.cancel(); mhegPoll = null
        clearMhegBitmapCache()
        _state.update {
            if (!it.mhegOpen && it.mhegActivePid == null && it.mhegFrame.ops.isEmpty() && it.mhegBitmaps.isEmpty() && !it.mhegUnavailable) it
            else it.copy(mhegOpen = false, mhegActivePid = null, mhegFrame = MhegFrame.empty, mhegBitmaps = emptyMap(), mhegUnavailable = false)
        }
        if (TvNative.loaded) {
            scope.launch {
                mhegOpLock.withLock {
                    if (mhegSession.get() == stopSess) {
                        try { TvNative.nativeMhegStop() } catch (e: UnsatisfiedLinkError) { AppLog.e("tv", "mheg stop failed", e) }
                    }
                }
            }
        }
    }

    fun mhegKey(code: Int) {
        val sess = mhegSession.get()
        if (!_state.value.mhegOpen || !TvNative.loaded) return
        scope.launch {
            mhegOpLock.withLock {
                if (mhegSession.get() != sess) return@withLock
                try { TvNative.nativeMhegKey(code) } catch (e: UnsatisfiedLinkError) { AppLog.e("tv", "mheg key failed", e); return@withLock }
                stepMhegLocked(sess)
            }
        }
    }

    fun mhegClick(x: Int, y: Int) {
        val sess = mhegSession.get()
        if (!_state.value.mhegOpen || !TvNative.loaded) return
        scope.launch {
            mhegOpLock.withLock {
                if (mhegSession.get() != sess) return@withLock
                try { TvNative.nativeMhegClick(x, y) } catch (e: UnsatisfiedLinkError) { AppLog.e("tv", "mheg click failed", e); return@withLock }
                stepMhegLocked(sess)
            }
        }
    }

    /** Caller must hold [mhegOpLock] for the full step -> bitmap fetch -> state publish transaction. */
    private fun stepMhegLocked(sess: Long): Boolean {
        if (mhegSession.get() != sess || !TvNative.loaded) return false
        val json = try { TvNative.nativeMhegStep() } catch (e: UnsatisfiedLinkError) { AppLog.e("tv", "mheg step failed", e); "" }
        if (mhegSession.get() != sess) return false
        val frame = MhegFrame.parse(json)
        if (!frame.running) {
            if (mhegSession.get() == sess) {
                mhegActiveSid = null; mhegActivePid = null; mhegActiveFromService = false
                mhegPoll?.cancel(); mhegPoll = null
                clearMhegBitmapCache()
                _state.update { it.copy(mhegOpen = false, mhegActivePid = null, mhegFrame = MhegFrame.empty, mhegBitmaps = emptyMap()) }
            }
            return false
        }
        val neededKeys = frame.ops.asSequence().filter { it.kind == MhegOpKind.BITMAP && it.bitmapKey.isNotEmpty() }.map { it.bitmapKey }.distinct().toList()
        val prevBitmaps = _state.value.mhegBitmaps
        val frameBitmaps = HashMap<String, Bitmap>(neededKeys.size)
        var frameBytes = 0L
        for (key in neededKeys) {
            val reused = synchronized(mhegMu) { mhegBitmapCache[key] } ?: prevBitmaps[key]
            if (reused != null) {
                val b = reused.allocationByteCount.toLong()
                if (frameBytes + b <= MHEG_MAX_FRAME_BYTES) {
                    frameBitmaps[key] = reused
                    frameBytes += b
                }
            } else {
                val remaining = MHEG_MAX_FRAME_BYTES - frameBytes
                if (remaining > 0L) {
                    if (mhegSession.get() != sess) return false
                    val bytes = try { TvNative.nativeMhegBitmap(key) } catch (e: UnsatisfiedLinkError) { AppLog.e("tv", "mheg bitmap failed", e); ByteArray(0) }
                    val decoded = decodeMhegBitmap(bytes, remaining)
                    if (decoded != null) {
                        val (bmp, decodedBytes) = decoded
                        putMhegBitmapCache(key, bmp, decodedBytes)
                        frameBitmaps[key] = bmp
                        frameBytes += decodedBytes
                    }
                }
            }
        }
        if (mhegSession.get() != sess) return false
        val activePid = mhegActivePid
        _state.update { it.copy(mhegOpen = true, mhegActivePid = activePid, mhegFrame = frame, mhegBitmaps = frameBitmaps) }
        return true
    }

    fun selectAudio(pid: Int) {
        userAudioPid = pid
        scope.launch { refresh() }
    }

    /** A subtitle track by [SubtitleTrack.key], or "" for Off. The language is remembered and chosen again on the next channel that has it. */
    fun selectSubtitle(key: String, lang: String) {
        userSubKey = key
        subPrefs.preferred = if (key.isEmpty()) "-" else lang   // "-": Off is remembered too
        scope.launch { refresh() }
    }

    /** From the panel's SurfaceHolder callbacks (main thread); a null surface returns once the player let go of the old one. */
    fun setSurface(s: Surface?) {
        surface = s
        player.setSurface(s)
    }

    /**
     * A SurfaceView going away. Only the one in use lets the player go: when the picture moves between the panel and full screen, the new
     * Surface may arrive before the old one is destroyed.
     */
    fun releaseSurface(s: Surface?) { if (s == null || s === surface) setSurface(null) }

    fun setVolume(v: Float, mute: Boolean) { player.volume = v.coerceIn(0f, 1f); player.muted = mute }

    private fun clearSubtitleBitmap() {
        if (_state.value.subtitleBitmap != null) _state.update { it.copy(subtitleBitmap = null) }
    }

    private fun drawSubtitleFrame(bitmaps: Array<Bitmap?>, turn: Int, buf: ByteArray, width: Int, height: Int): Int {
        val bmp = bitmaps[turn]?.takeIf { it.width == width && it.height == height }
            ?: Bitmap.createBitmap(width, height, Bitmap.Config.ARGB_8888).also { bitmaps[turn] = it }
        bmp.copyPixelsFromBuffer(ByteBuffer.wrap(buf, 0, width * height * 4))
        _state.update { it.copy(subtitleBitmap = bmp) }
        return 1 - turn
    }

    private fun selectSubStream(next: SubStream?) {
        if (next == activeSubStream) return
        activeSubStream = next
        if (TvNative.loaded) {
            try {
                if (next == null) TvNative.nativeTvSubSelect(-1, 0, 0)
                else TvNative.nativeTvSubSelect(next.pid, next.page, next.anc)
            } catch (e: UnsatisfiedLinkError) { AppLog.e("tv", "subtitle select failed", e) }
        }
        if (next == null) clearSubtitleBitmap()
    }

    private suspend fun CoroutineScope.runSubtitleLoop() {
        val meta = DoubleArray(3)
        var buf = ByteArray(720 * 576 * 4)
        val bitmaps = arrayOfNulls<Bitmap>(2)
        var turn = 0
        var lastStream: SubStream? = null
        while (isActive) {
            val stream = activeSubStream
            if (stream != lastStream) {
                lastStream = stream
                meta[0] = 0.0
            }
            val clockSec = if (TvNative.loaded && stream != null) player.currentPtsSec() else -1.0
            if (clockSec < 0.0) {
                meta[0] = 0.0
                clearSubtitleBitmap()
                delay(if (stream == null) 150 else 100)
                continue
            }
            val n = try { TvNative.nativeTvSubFrame(clockSec, meta, buf) } catch (e: UnsatisfiedLinkError) {
                AppLog.e("tv", "subtitle frame failed", e); 0
            }
            if (n < 0) {
                buf = ByteArray(-n)
                meta[0] = 0.0
                continue
            }
            if (n == 0) {
                meta[0] = 0.0
                clearSubtitleBitmap()
            } else if (n > 1) {
                val w = meta[1].toInt()
                val h = meta[2].toInt()
                if (w > 0 && h > 0 && n >= w * h * 4 && activeSubStream == stream) {
                    turn = drawSubtitleFrame(bitmaps, turn, buf, w, h)
                }
            }
            delay(100)
        }
    }

    private fun stopPlayback() {
        playing = null
        selectSubStream(null)
        player.stop()
        _state.update { it.copy(playback = TvPlaybackStats(), subtitleBitmap = null) }
    }

    private fun refresh() {
        if (!TvNative.loaded) { _state.update { it.copy(libraryLoaded = false) }; return }
        val mux = try { TvMux.parse(TvNative.nativeTvServices()) } catch (e: Throwable) { AppLog.e("tv", "service list failed", e); return }
        val atsc3 = try { Atsc3Mux.parse(TvNative.nativeAtsc3Services()) } catch (e: UnsatisfiedLinkError) { AppLog.e("tv", "atsc3 service list failed", e); Atsc3Mux.empty }
        val list = listedServices(mux)
        val chosen = pickService(list, userPickedId ?: playing?.service?.id, catalog)
        if (_state.value.mhegOpen || mhegActiveSid != null || mhegActivePid != null) {
            val curPids = chosen?.interactive?.map { it.pid }?.toSet() ?: emptySet()
            val unassocPids = mux.carousels.map { it.pid }.filter { pid -> list.none { s -> s.interactive.any { it.pid == pid } } }.toSet()
            val pidOk = mhegActivePid != null && if (mhegActiveFromService) mhegActivePid in curPids else mhegActivePid in unassocPids
            if (chosen?.id != mhegActiveSid || !pidOk) stopMheg()
        }
        val audio = chosen?.let { pickAudio(it, catalog, languages, userAudioPid) }
        val notes = chosen?.let { playabilityNotes(it, audio, catalog) } ?: emptyList()
        val subPref = subPrefs.preferred
        val sub = chosen?.let { pickSubtitle(it.subtitleTracks, if (subPref == "-" || subPref.isBlank()) emptyList() else listOf(subPref), userSubKey) }
        val nextSub = sub?.takeIf { it.supported }?.let { SubStream(it.pid, it.entry.page, it.entry.ancPage) }
        selectSubStream(nextSub)
        _state.update { it.copy(mux = mux, atsc3 = atsc3, services = list, selectedId = chosen?.id, audioPid = audio?.pid, subtitleKey = sub?.key, notes = notes) }
        if (!_state.value.visible) return
        if (chosen == null) {
            // the service went away (another channel tuned, the receiver stopped): stop after a few seconds, not at the first gap
            if (playing != null) {
                val now = System.currentTimeMillis()
                if (missingSince == 0L) missingSince = now else if (now - missingSince > 4000) { stopPlayback(); missingSince = 0 }
            }
            return
        }
        missingSince = 0
        val sel = TvPlayer.Selection(chosen, audio)
        val p = playing
        if (p == null || p.service.id != chosen.id || p.audio?.pid != audio?.pid || streamsChanged(p.service, chosen)) {
            playing = sel
            player.start(sel, surface)
        }
    }

    /** The PMT changed the PIDs or codecs of the picture: start again with the new ones. */
    private fun streamsChanged(a: TvService, b: TvService): Boolean =
        a.video?.pid != b.video?.pid || a.video?.streamType != b.video?.streamType || a.pcrPid != b.pcrPid
}

/** Where the preferred subtitle language (ISO 639-2, "-" for Off, "" for no choice yet) is kept. */
interface SubtitlePrefs {
    var preferred: String
    class Memory : SubtitlePrefs { override var preferred: String = "" }
}

/** [SubtitlePrefs] in the app's SharedPreferences. */
class SharedSubtitlePrefs(private val sp: android.content.SharedPreferences) : SubtitlePrefs {
    override var preferred: String
        get() = try { sp.getString("subtitle_lang", "") ?: "" } catch (_: Exception) { "" }
        set(v) { try { sp.edit().putString("subtitle_lang", v).apply() } catch (_: Exception) { } }
}
