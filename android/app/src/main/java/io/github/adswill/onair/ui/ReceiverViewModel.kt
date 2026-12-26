// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui

import androidx.compose.runtime.mutableFloatStateOf
import android.graphics.RectF
import android.graphics.Rect
import android.graphics.Paint
import kotlinx.coroutines.flow.stateIn
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.flow.SharingStarted
import android.app.Application
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.graphics.Bitmap
import android.net.Uri
import android.os.PowerManager
import android.os.SystemClock
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableLongStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.core.content.ContextCompat
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import io.github.adswill.onair.AppGraph
import io.github.adswill.onair.Colormaps
import io.github.adswill.onair.Modes
import io.github.adswill.onair.data.ReceiverState
import io.github.adswill.onair.diag.AppLog
import io.github.adswill.onair.model.Demod
import io.github.adswill.onair.model.SourceKind
import io.github.adswill.onair.model.SpectrumFrame
import io.github.adswill.onair.model.Telemetry
import io.github.adswill.onair.settings.Settings
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.distinctUntilChangedBy
import kotlinx.coroutines.launch

internal data class DabArtKey(val frequency: Double, val ensemble: Int, val service: Int)
internal data class DabThumbnail<T>(val image: T, val isLogo: Boolean)

/** Keep small pictures across tab and station changes. A slide must never displace an identified logo. */
internal class DabArtwork<T>(private val capacity: Int = 64) {
    private var entries by mutableStateOf<Map<DabArtKey, DabThumbnail<T>>>(emptyMap())

    operator fun get(key: DabArtKey) = entries[key]

    fun clear() { entries = emptyMap() }

    fun put(key: DabArtKey, image: T, isLogo: Boolean) {
        if (!isLogo && entries[key]?.isLogo == true) return
        val next = LinkedHashMap(entries)
        next.remove(key)
        next[key] = DabThumbnail(image, isLogo)
        if (next.size > capacity) next.remove(next.keys.first())
        entries = next
    }
}

/** The level readings under the spectrum, refreshed a few times a second (not per frame: no recomposition storm). */
data class Meters(
    /** Estimated noise floor of the visible capture, dB (20th percentile of the spectrum bins). */
    val noiseFloorDb: Float = Float.NaN,
    /** Input level at the ADC, dBFS (the engine's RMS). */
    val adcDb: Float = Float.NaN,
    /** Fraction of clipped samples (0..1), from the engine. */
    val clip: Float = 0f,
)

/**
 * The UI's view of the receiver. State comes from the repository as StateFlows (collect them with collectAsStateWithLifecycle);
 * user actions go back as the intent functions below. Composables keep nothing but UI state (open dialogs, text being typed, zoom).
 * Survives rotation; there is one per activity.
 *
 * Contracts kept from the 0.3.0 architecture: [state], [settings], [telemetry], [agcGain], [log], [frame] and [waterfall] are the
 * way out; every function below returns at once. New in the UI rework: [ui] (interface preferences), [specVersion] and
 * [Waterfall.version] (what the spectrum and waterfall draws read), [meters], [viewSettings] and the deep-link entry.
 */
class ReceiverViewModel(app: Application) : AndroidViewModel(app) {
    private val repo = AppGraph.repository
    private val uiStore = UiGraph.prefs

    val state: StateFlow<ReceiverState> = repo.state
    val settings: StateFlow<Settings> = repo.settings
    /** [settings] without the remembered frequencies, which change with every tuning step: what the receiver screen reads, so tuning redraws the readout only. */
    val viewSettings: StateFlow<Settings> = repo.settings.map { it.copy(freqMhz = emptyMap()) }.stateIn(viewModelScope, SharingStarted.Eagerly, repo.settings.value.copy(freqMhz = emptyMap()))
    val telemetry: StateFlow<Telemetry?> = repo.telemetry
    val agcGain: StateFlow<Double> = repo.agcGain
    val log: StateFlow<List<AppLog.Entry>> = AppLog.entries
    val ui: StateFlow<UiPrefs> = uiStore.prefs
    val uiLoaded: StateFlow<Boolean> = uiStore.loaded

    /** The waterfall bitmap: written on the main thread only (here), drawn by SpectrumWaterfall. */
    val waterfall = Waterfall(SpectrumFrame.BINS, 256)
    private val _frame = MutableStateFlow(SpectrumFrame.empty)
    /** The newest spectrum line, after it went into [waterfall]: the spectrum view redraws on every new value. */
    val frame: StateFlow<SpectrumFrame> = _frame.asStateFlow()
    private val _specVersion = MutableStateFlow(0L)
    /** Bumped with every published frame; the spectrum draw reads it (with [Waterfall.version]) so each new line redraws. */
    val specVersion: StateFlow<Long> = _specVersion.asStateFlow()
    private val _meters = MutableStateFlow(Meters())
    val meters: StateFlow<Meters> = _meters.asStateFlow()

    private var lut = Colormaps.lut(settings.value.colormap)
    private var askedNotifications = false
    private val scratch = FloatArray(SpectrumFrame.BINS)
    private var lastMetersMs = 0L

    private val power = object : BroadcastReceiver() {
        override fun onReceive(c: Context?, i: Intent?) = updatePowerSaving()
    }

    internal val dabArtwork = DabArtwork<Bitmap>()

    init {
        viewModelScope.launch {
            state.distinctUntilChangedBy { it.running }.collect { if (!it.running) dabArtwork.clear() }
        }
        viewModelScope.launch { settings.distinctUntilChangedBy { it.colormap }.collect { lut = Colormaps.lut(it.colormap) } }
        viewModelScope.launch {
            var last = -1L
            repo.spectrum.collect { f ->
                if (f.seq == last || f.seq == 0L) return@collect
                last = f.seq
                waterfall.push(f.db, f.wfFloorDb, f.wfCeilDb, lut)
                val now = SystemClock.uptimeMillis()
                if (now - lastMetersMs >= 250) { lastMetersMs = now; _meters.value = measure(f) }
                waterfall.commit()
                _frame.value = f
                _specVersion.value = f.seq
            }
        }
        try {
            val f = IntentFilter().apply {
                addAction(PowerManager.ACTION_POWER_SAVE_MODE_CHANGED)
            }
            ContextCompat.registerReceiver(app, power, f, ContextCompat.RECEIVER_NOT_EXPORTED)
        } catch (e: Exception) { AppLog.w("app", "power state not followed", e) }
        updatePowerSaving()
    }

    override fun onCleared() {
        try { getApplication<Application>().unregisterReceiver(power) } catch (_: Exception) {}
    }

    /** The phone's power saver halves the spectrum rate in the engine (evenly, where dropping lines here made the waterfall jerk). */
    private fun updatePowerSaving() {
        val pm = getApplication<Application>().getSystemService(Context.POWER_SERVICE) as? PowerManager
        repo.setPowerSaving(pm?.isPowerSaveMode == true)
    }

    /** Noise floor as the 20th percentile of the bins (sorted copy into a reused array: no allocation per frame). */
    private fun measure(f: SpectrumFrame): Meters {
        val n = minOf(scratch.size, f.db.size)
        if (n == 0) return Meters()
        System.arraycopy(f.db, 0, scratch, 0, n)
        java.util.Arrays.sort(scratch, 0, n)
        return Meters(scratch[n / 5], f.rmsDb.toFloat(), f.clip.toFloat().coerceIn(0f, 1f))
    }

    /** True once per process: the first start asks for the notification permission (the foreground service shows one). */
    fun shouldAskNotifications(): Boolean = !askedNotifications.also { askedNotifications = true }

    // receive session
    fun toggle() = repo.toggle()
    fun selectMode(idx: Int) = repo.selectMode(idx)
    /** A mode picked in the list: selected, and receiving starts when [UiPrefs.autoStart] is on (one tap from the list to a running decoder). */
    fun pickMode(idx: Int) { repo.selectMode(idx); if (ui.value.autoStart) repo.startIfIdle() }
    fun startIfIdle() = repo.startIfIdle()

    // IQ recording (the record button)
    val rec: StateFlow<io.github.adswill.onair.data.IqRecording> = repo.rec
    fun startRecording() = repo.startRecording()
    fun stopRecording() = repo.stopRecording()
    fun recordingCapMb(): Int = repo.recordingCapMb()
    fun recordingAutoSave(): Boolean = repo.recordingAutoSave()
    fun setRecordingAutoSave(on: Boolean) = repo.setRecordingAutoSave(on)
    fun setRecordingCapMb(mb: Int) = repo.setRecordingCapMb(mb)
    fun lastRecording(): java.io.File? = repo.lastRecording()
    fun clearRecordingNote() = repo.clearRecordingNote()
    fun setAutoStart(on: Boolean) { uiStore.update { it.copy(autoStart = on) } }
    fun markBatteryHintShown() { uiStore.update { it.copy(batteryHintShown = true) } }
    fun tune(mhz: Double) = repo.tune(mhz)
    fun clearError() = repo.clearError()
    fun clearResults() = repo.clearResults()
    fun setUiVisible(v: Boolean) = repo.setUiVisible(v)

    /** Mode and frequency together (deep links, bookmarks): the frequency is stored for the mode first, so the switch lands on it. */
    fun tuneTo(savedIdx: Int?, mhz: Double?) {
        val st = state.value
        val modeIdx = savedIdx?.let { Modes.live(it) }?.takeIf { it >= 0 } ?: savedIdx   // a bookmark of a removed type row opens its receiver
        if (modeIdx == null || modeIdx == st.modeIndex || modeIdx !in Modes.all.indices) { if (mhz != null && mhz > 0) tune(mhz); return }
        if (mhz != null && mhz > 0) repo.updateSettings { it.copy(freqMhz = it.freqMhz + (modeIdx to mhz)) }
        repo.selectMode(modeIdx)
    }

    // source and tuner
    fun chooseSource(kind: SourceKind) = repo.chooseSource(kind)
    fun setEndpoint(kind: SourceKind, host: String, port: Int) = repo.setEndpoint(kind, host, port)
    fun refreshCaps() = repo.refreshCaps()
    suspend fun probeSpyServer(host: String, port: Int): String {
        val radio = io.github.adswill.onair.netradio.NetworkRadio(io.github.adswill.onair.netradio.NetRadioType.SPYSERVER, host, port)
        val error = repo.radios.probe(radio)
        if (error.isEmpty()) repo.refreshCaps()
        return error
    }
    fun openFile(uri: Uri) = repo.openFile(uri)
    /** DTMB channel width (0 automatic, 6, 8 MHz); takes effect at the next start. */
    fun setDtmbWidth(mhz: Int) = repo.updateSettings { it.copy(dtmbBwMhz = mhz) }
    fun setFileFormat(code: Int) = repo.updateSettings { it.copy(fileFormat = io.github.adswill.onair.model.FileFormat.of(code)) }
    fun setFileRate(hz: Double) = repo.updateSettings { it.copy(fileRateHz = hz) }
    fun converterKey(s: Settings): String = repo.converterKey(s)
    fun converterShift(s: Settings): Double = repo.shiftHz(s)
    fun setConverterShift(hz: Double) = repo.setConverterShift(hz)
    fun setRate(hz: Double) = repo.setRate(hz)
    fun setGain(db: Double, agc: Boolean) = repo.setGain(db, agc)
    fun setBiasTee(on: Boolean) = repo.setBiasTee(on)
    fun setRadioSetting(key: String, value: String) = repo.setRadioSetting(key, value)

    /** Use a saved network radio: its kind becomes the source and its address the endpoint. */
    fun useNetworkRadio(r: NetworkRadio) {
        if (r.kind == SourceKind.NETWORK) {   // a type of the core's network list (SDR++ server): the list holds it, the source is "network"
            val t = io.github.adswill.onair.netradio.NetRadioType.ofKey(r.netKey) ?: return
            repo.radios.addNetworkRadio(io.github.adswill.onair.netradio.AddNetworkRadioForm(t, r.host, r.port.toString(), label = r.name))
            if (settings.value.source != SourceKind.NETWORK) repo.chooseSource(SourceKind.NETWORK) else repo.refreshCaps()
            return
        }
        val old = settings.value
        val changedSpy = r.kind == SourceKind.SPYSERVER && (r.host != old.spyHost || r.port != old.spyPort)
        repo.setEndpoint(r.kind, r.host, r.port)
        if (old.source != r.kind || changedSpy) repo.chooseSource(r.kind) else repo.refreshCaps()
    }
    fun addNetworkRadio(r: NetworkRadio) = uiStore.update { u -> u.copy(networkRadios = u.networkRadios.filter { it.id != r.id } + r) }
    fun removeNetworkRadio(r: NetworkRadio) = uiStore.update { u -> u.copy(networkRadios = u.networkRadios.filter { it.id != r.id }) }

    // sound, general receiver
    fun setSound(volume: Float, muted: Boolean) = repo.setSound(volume, muted)
    val codecs get() = repo.codecs
    fun importCodec(uri: Uri) = repo.importCodec(uri)
    val codecList get() = repo.codecList
    val codecImport get() = repo.codecImport
    fun refreshCodecList() = repo.refreshCodecList()
    fun confirmCodecImport() = repo.confirmCodecImport()
    fun cancelCodecImport() = repo.cancelCodecImport()
    fun removeCodecFile(file: String) = repo.removeCodecFile(file)
    fun dabListen(serviceId: Int) = repo.dabListen(serviceId)
    suspend fun dabMedia(id: Int, hash: Long, logoSeq: Long, slideSeq: Long) =
        repo.dabMedia(id, hash, logoSeq, slideSeq)
    fun cdrListen(serviceId: Int) = repo.cdrListen(serviceId)
    fun hdrProgram(program: Int) = repo.hdrProgram(program)
    suspend fun hdrImage(port: Int, lot: Int) = repo.hdrImage(port, lot)
    suspend fun drmSlide(lastSeq: Long) = repo.drmSlide(lastSeq)
    suspend fun drmWebsite(previous: io.github.adswill.onair.engine.DrmWebsite?) = repo.drmWebsite(previous)
    suspend fun drmEpg(lastLogoHash: Long) = repo.drmEpg(lastLogoHash)
    suspend fun drmJournaline(id: Int) = repo.drmJournaline(id)
    suspend fun drmServices() = repo.drmServices()
    suspend fun drmAlert() = repo.drmAlert()
    suspend fun drmText() = repo.drmText()
    suspend fun drmSelect(id: Int) = repo.drmSelect(id)
    fun setGeneral(demod: Demod, squelch: Boolean, squelchAuto: Boolean, squelchDb: Float) = repo.setGeneral(demod, squelch, squelchAuto, squelchDb)

    // display
    fun setColormap(i: Int) = repo.updateSettings { it.copy(colormap = i) }
    fun setRange(lo: Float, hi: Float) = repo.updateSettings { it.copy(minDb = lo, maxDb = hi) }
    fun autoRange() = repo.autoRange()
    fun setPeakHold(on: Boolean) = repo.setPeakHold(on)
    fun setVerbose(on: Boolean) = repo.setVerbose(on)
    fun setSheetFraction(f: Float) = repo.updateSettings { it.copy(sheetFraction = f) }
    fun setMapConsent(v: Int) = repo.updateSettings { it.copy(mapConsent = v) }

    // interface preferences
    fun toggleFavourite(idx: Int) = uiStore.update { u -> u.copy(favourites = if (idx in u.favourites) u.favourites - idx else u.favourites + idx) }
    fun setHidden(idx: Int, hidden: Boolean) = uiStore.update { u -> u.copy(hidden = if (hidden) u.hidden + idx else u.hidden - idx) }
    fun setHideUnused(on: Boolean) = uiStore.update { it.copy(hideUnused = on) }
    fun setGroupOpen(group: Int, open: Boolean) = uiStore.update { u -> u.copy(openGroups = if (open) u.openGroups + group else u.openGroups - group) }
    fun setOnlyCapable(on: Boolean) = uiStore.update { it.copy(onlyCapable = on) }
    fun setCentreTuning(on: Boolean) = uiStore.update { it.copy(centreTuning = on) }
    fun setTapSteps(on: Boolean) = uiStore.update { it.copy(tapSteps = on) }
    fun setLandscapeSplit(f: Float) = uiStore.update { it.copy(landscapeSplit = f.coerceIn(0.3f, 0.8f)) }
    fun setStepHz(hz: Double) = uiStore.update { it.copy(stepHz = hz) }
    fun setDiscovery(on: Boolean) = uiStore.update { it.copy(discoveryOptIn = on) }
    fun setReduceMotion(on: Boolean) = uiStore.update { it.copy(reduceMotion = on) }
    fun setSpeakDecodes(on: Boolean) = uiStore.update { it.copy(speakDecodes = on) }
    fun setHighContrast(on: Boolean) = uiStore.update { it.copy(highContrast = on) }
    fun finishOnboarding() = uiStore.update { it.copy(onboardingDone = true) }
    fun restartOnboarding() = uiStore.update { it.copy(onboardingDone = false) }

    fun clearLog() = AppLog.clear()
}

/**
 * The waterfall: a ring of rows in a stack of small bitmaps, newest row first. Main thread only. Each line writes one row into one strip
 * ([Bitmap.setPixels] from a reused IntArray): nothing is allocated per frame, and only that strip goes to the GPU again instead of the
 * whole picture. [version] and [lineSec] are snapshot state: a committed row redraws the picture, a changed pace the time axis.
 */
class Waterfall(val w: Int = 1024, val h: Int = 256) {
    private val strips = Array((h + STRIP - 1) / STRIP) { Bitmap.createBitmap(w, STRIP, Bitmap.Config.ARGB_8888).also { b -> b.eraseColor(0xFF000000.toInt()); b.setHasAlpha(false) } }
    private var top = 0
    /** Seconds per row, smoothed, published when it moved by 5 %: the time axis of the waterfall. */
    var lineSec by mutableFloatStateOf(0.1f)
        private set
    private var pace = 0.1f
    var version by mutableLongStateOf(0L)
        private set
    private val row = IntArray(w)
    private var lastNs = 0L
    private val src = Rect()
    private val dst = RectF()
    private val paint = Paint(Paint.FILTER_BITMAP_FLAG)

    fun push(db: FloatArray, minDb: Float, maxDb: Float, lut: IntArray) {
        val inv = 255f / maxOf(1f, maxDb - minDb)
        for (x in 0 until minOf(w, db.size)) {
            val v = (db[x] - minDb) * inv
            row[x] = lut[if (v <= 0f) 0 else if (v >= 255f) 255 else v.toInt()]
        }
        val now = System.nanoTime()
        if (lastNs != 0L) { val d = (now - lastNs) / 1e9f; if (d in 0.001f..5f) pace += (d - pace) * 0.1f }
        lastNs = now
        if (kotlin.math.abs(pace - lineSec) > lineSec * 0.05f) lineSec = pace
        top = (top - 1 + h) % h
        strips[top / STRIP].setPixels(row, 0, w, 0, top % STRIP, w, 1)
    }

    /** Makes the rows pushed so far visible: bumps [version], which the draw reads. Called once per published frame. */
    fun commit() { version++ }

    /** Draws columns [x0] until [x1] over the whole [width] x [height], the newest row at the top. */
    fun draw(canvas: android.graphics.Canvas, x0: Int, x1: Int, width: Float, height: Float) {
        val k = height / h
        var done = 0
        while (done < h) {
            val at = (top + done) % h
            val y = at % STRIP
            val n = minOf(STRIP - y, h - at, h - done)
            src.set(x0, y, x1, y + n)
            dst.set(0f, done * k, width, (done + n) * k)
            canvas.drawBitmap(strips[at / STRIP], src, dst, paint)
            done += n
        }
    }

    private companion object { const val STRIP = 32 }
}
