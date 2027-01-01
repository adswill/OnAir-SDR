// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.data

import android.content.Context
import android.net.Uri
import android.os.Build
import android.os.ParcelFileDescriptor
import android.provider.OpenableColumns
import io.github.adswill.onair.ModeDef
import io.github.adswill.onair.Modes
import io.github.adswill.onair.R
import io.github.adswill.onair.OnAirNative
import io.github.adswill.onair.diag.AppLog
import io.github.adswill.onair.diag.CrashLog
import io.github.adswill.onair.engine.CodecStatus
import io.github.adswill.onair.engine.DrmServices
import io.github.adswill.onair.engine.ReceiverEngine
import io.github.adswill.onair.model.DeviceCaps
import io.github.adswill.onair.model.Demod
import io.github.adswill.onair.model.FileFormat
import io.github.adswill.onair.model.ModeTable
import io.github.adswill.onair.model.SourceKind
import io.github.adswill.onair.model.SpectrumFrame
import io.github.adswill.onair.model.StartConfig
import io.github.adswill.onair.model.Telemetry
import io.github.adswill.onair.model.Tuning
import io.github.adswill.onair.service.ReceiverService
import io.github.adswill.onair.settings.Converter
import io.github.adswill.onair.settings.Settings
import io.github.adswill.onair.settings.sourceMoved
import io.github.adswill.onair.settings.SettingsStore
import io.github.adswill.onair.usb.RadioNative
import io.github.adswill.onair.usb.pluto.PlutoNotice
import io.github.adswill.onair.usb.pluto.PlutoSdr
import io.github.adswill.onair.usb.pluto.PlutoStatusLog
import io.github.adswill.onair.usb.pluto.plutoStopCause
import io.github.adswill.onair.usb.pluto.shownAfterRefusal
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import java.io.File
import kotlin.math.roundToLong

/** Where the receiver is in its life. Only the repository changes it. */
enum class Phase { IDLE, STARTING, RUNNING, STOPPING }

/** A recording picked with the system picker; the engine reads it through [path] = /proc/self/fd/N while the fd is open. */
/** A picked recording; [wav]: what its header says when it is a WAV (#940). */
data class PickedFile(val name: String, val path: String, val wav: io.github.adswill.onair.model.WavInfo? = null)

/** The receiver's state: one immutable value, the single source of truth for the UI, the service and the notification. */
data class ReceiverState(
    val libraryLoaded: Boolean = false,
    val initialised: Boolean = false,
    val phase: Phase = Phase.IDLE,
    /** The last problem, in words for the user ("" = none). */
    val error: String = "",
    val modeIndex: Int = 0,
    val tuning: Tuning? = null,
    val freqMhz: Double = 100.0,
    val caps: DeviceCaps = DeviceCaps.none,
    val modeTable: ModeTable = ModeTable.empty,
    val file: PickedFile? = null,
    val coreVersion: String = "",
) {
    val running: Boolean get() = phase == Phase.RUNNING
    /** Starting, running or stopping: the play button shows "stop" and the foreground service stays. */
    val active: Boolean get() = phase != Phase.IDLE
    val mode: ModeDef get() = Modes.all[modeIndex]

    /** The engine's tuning of a mode of the list (its protocol's own entry first). */
    fun tuningFor(m: ModeDef): Tuning? = (m.subId?.let { modeTable.bySub[it] }) ?: modeTable.byStd[stdOf(m.family)]

    /** True when the mode needs a higher sample rate than [source] gives (the note in the mode list). */
    fun needsWideRadio(m: ModeDef, source: SourceKind): Boolean {
        val limit = caps.sampleRates?.lastOrNull() ?: source.maxRateHz
        return (tuningFor(m)?.minRate ?: 0.0) > limit
    }

    /** The tuned channel's width in Hz, for the band on the spectrum; 0 when the mode has none worth drawing. */
    fun channelHz(m: ModeDef = mode, maxMhz: Double = 1e9): Double =
        if (m.family == 5) 220e3 else (tuningFor(m)?.bwMhz ?: 0.0).let { if (it > 0.0 && it <= maxMhz) it * 1e6 else 0.0 }

    companion object {
        /** The engine's standard code of a desktop family number (app_state.cpp engineStd). */
        fun stdOf(f: Int) = when { f >= 6 -> f + 2; f == 1 -> 3; f == 2 -> 4; f == 3 -> 5; f == 4 -> 6; f == 5 -> 7; else -> 0 }
        /** The number the receiver reports in Telemetry.standard, one below the engine's code (panels and the mode's exporter go by this one). */
        fun telemetryStdOf(f: Int) = if (f <= 0) 0 else f + 1
    }
}

/**
 * The repository around the JNI API: owns the [ReceiverEngine] (the receiver thread), the settings in memory and the receive session.
 * One per process (AppGraph); it outlives activities, so rotation and screen-off change nothing.
 *
 * Rules:
 *  - [state], [settings], [spectrum], [telemetry] are the only way out. The UI never calls the engine or JNI.
 *  - Intents (the public functions) may be called from the main thread; they never block. Multi-step operations (start, stop, mode
 *    change, source change) run one after another under [ops]; single native calls are queued on the engine as they come.
 *  - Settings live in [settings] (memory, authoritative while the process runs) and are written to DataStore in the background.
 */
class ReceiverRepository(private val ctx: Context, private val store: SettingsStore) {
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
    private val ops = Mutex()

    private val _state = MutableStateFlow(ReceiverState())
    val state: StateFlow<ReceiverState> = _state.asStateFlow()

    private val _settings = MutableStateFlow(Settings())
    val settings: StateFlow<Settings> = _settings.asStateFlow()
    @Volatile private var settingsLoaded = false
    private val persist = Channel<Unit>(Channel.CONFLATED)

    private val engine = ReceiverEngine(
        onFailure = { where, t ->
            CrashLog.record(ctx, where, t)
            _state.update { it.copy(error = ctx.getString(R.string.engine_call_failed, where, t.message ?: t.javaClass.simpleName)) }
        },
        onEngineStopped = { note ->
            PlutoSdr.abort()
            _state.update { if (it.phase == Phase.RUNNING) it.copy(phase = Phase.IDLE, error = note) else it }
        },
    )
    val spectrum: StateFlow<SpectrumFrame> = engine.frames
    val telemetry: StateFlow<Telemetry?> = engine.telemetry
    /** The gain the AGC chose (NaN when unknown or AGC is off). */
    val agcGain: StateFlow<Double> = engine.gainNow

    private var fileFd: ParcelFileDescriptor? = null

    // ---- IQ recording (only when the user presses Record IQ; nothing is uploaded) ------------------------------------------------
    private val _rec = MutableStateFlow(IqRecording.idle)
    /** The IQ recorder: running state, size and time so far, the last finished file, a warning near the cap. */
    val rec: StateFlow<IqRecording> = _rec.asStateFlow()
    private val recPrefs = ctx.getSharedPreferences("iq_recording", Context.MODE_PRIVATE)
    private var recJob: kotlinx.coroutines.Job? = null

    /** Copy a finished recording to Downloads/OnAir by itself (#546). On by default; the app-private file stays the source. */
    fun recordingAutoSave(): Boolean = recPrefs.getBoolean("autoSave", true)
    fun setRecordingAutoSave(on: Boolean) { recPrefs.edit().putBoolean("autoSave", on).apply() }
    fun recordingCapMb(): Int = recPrefs.getInt("capMb", IqRecording.DEFAULT_CAP_MB)
    fun setRecordingCapMb(mb: Int) { recPrefs.edit().putInt("capMb", mb).apply(); _rec.update { it.copy(capBytes = mb * 1048576L) } }

    /** Starts recording the radio's raw IQ (CS8 + SigMF metadata) into the app's own folder (scoped storage, no permission). */
    fun startRecording() {
        if (_rec.value.active || _state.value.phase != Phase.RUNNING) return
        val dir = IqFiles.dir(ctx)
        val cap = recordingCapMb() * 1048576L
        val st = _state.value
        val hw = ctx.getString(R.string.app_name) + " Android, " + _settings.value.source.name.lowercase().replace('_', ' ')
        scope.launch {
            val r = try { engine.call("recStart") { it.recStart(dir.absolutePath, hw, false, 0.0, 0.0, cap) } } catch (e: Throwable) { Result.failure(e) }
            r.onSuccess { path ->
                AppLog.i("iq", "recording to $path (cap ${cap / 1048576} MB)")
                _rec.value = IqRecording(true, 0.0, 0L, cap, false, "", File(path), _rec.value.last)
                recJob?.cancel()
                recJob = scope.launch { watchRecording() }
            }.onFailure { e ->
                AppLog.w("iq", "recording not started: ${e.message}")
                _state.update { it.copy(error = ctx.getString(R.string.iq_not_started, e.message ?: "")) }
            }
        }
    }

    private suspend fun watchRecording() {
        while (_rec.value.active) {
            kotlinx.coroutines.delay(500)
            val s = try { engine.call("recStats") { it.recStats() } } catch (_: Throwable) { break }
            val capped = s.capReached
            _rec.update { it.copy(seconds = s.seconds, bytes = s.bytes, nearCap = s.bytes >= it.capBytes * 9 / 10, error = s.error) }
            if (!s.active || s.error.isNotEmpty()) { finishRecording(if (capped) ctx.getString(R.string.iq_cap_reached) else s.error); break }
        }
    }

    private suspend fun finishRecording(note: String) {
        try { engine.call("recStop") { it.recStop() } } catch (_: Throwable) {}
        val cur = _rec.value
        val f = cur.file
        val done = if (f != null && f.exists()) f else null
        AppLog.i("iq", "recording finished: ${done?.name} ${cur.bytes} bytes")
        _rec.value = IqRecording.idle.copy(capBytes = cur.capBytes, last = done, error = note)
        if (done != null && recordingAutoSave() && Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            val ok = kotlinx.coroutines.withContext(kotlinx.coroutines.Dispatchers.IO) { IqFiles.saveToDownloads(ctx, done) }
            AppLog.i("iq", "auto-save of ${done.name}: ${if (ok) "done" else "failed"}")
            val msg = ctx.getString(if (ok) R.string.iq_saved else R.string.iq_save_failed)
            _rec.update { it.copy(error = if (it.error.isEmpty()) msg else it.error + "\n" + msg) }
        }
    }

    fun stopRecording() { if (_rec.value.active) scope.launch { finishRecording("") } }
    fun clearRecordingNote() { _rec.update { it.copy(error = "") } }

    /** The most recent recording (data file), also after a restart of the app. */
    fun lastRecording(): File? = _rec.value.last ?: IqFiles.newest(ctx)

    /** USB radios, network radios, the sound-card input (data/RadioRepository.kt, docs/USB.md). */
    val radios: RadioRepository = RadioRepository(
        ctx, scope,
        object : EngineExec { override suspend fun <T> call(name: String, block: () -> T): T = engine.call(name) { block() } },
        settings, ::updateSettings,
        onRadioLost = { msg -> stopBecause(msg) },
        onRadiosChanged = { if (_settings.value.source == SourceKind.USB) refreshCaps() },
        // a radio plugged in while the app still shows the test signal: use it, nothing else to set up
        onRadioReady = { r -> if (!_state.value.active && _settings.value.source == SourceKind.TEST_SIGNAL) { radios.selectUsb(r); chooseSource(SourceKind.USB); AppLog.i("usb", "using ${r.label}") } },
    )

    init {
        io.github.adswill.onair.ui.UiHooks.usb = io.github.adswill.onair.usb.UsbRadiosBridge(ctx, radios, settings, scope) { chooseSource(SourceKind.USB) }
        scope.launch { for (u in persist) try { store.update { _settings.value } } catch (e: Exception) { AppLog.e("settings", "write failed", e) } }
        scope.launch { ops.withLock { initialise() } }
    }

    private suspend fun initialise() {
        _settings.value = try { store.data.first() } catch (e: Exception) { AppLog.e("settings", "read failed", e); Settings() }
        settingsLoaded = true
        val s = _settings.value
        engine.peakHold = s.peakHold
        engine.agc = s.agc
        if (s.verboseLog) { if (OnAirNative.loaded) OnAirNative.nativeSetVerbose(true); io.github.adswill.onair.diag.FrameStats.set(true) }
        val loaded = engine.libraryLoaded
        _state.update { it.copy(libraryLoaded = loaded) }
        if (!loaded) {
            AppLog.e("engine", "libonair.so did not load")
            _state.update { it.copy(error = ctx.getString(R.string.native_missing)) }
            return
        }
        try {
            val dir = ctx.filesDir.absolutePath + "/results"
            val (table, version) = engine.call("init") { core -> check(core.init(dir)) { "nativeInit returned false" }; core.onlyTuned(s.onlyTuned); core.modeTable() to core.version() }
            engine.ready = true
            refreshCodecs()
            refreshCodecList()
            _state.update { it.copy(initialised = true, modeTable = table, coreVersion = version) }
            AppLog.i("engine", "core $version, ${table.byStd.size} modes, ${table.bySub.size} protocols")
        } catch (e: Throwable) {
            _state.update { it.copy(error = ctx.getString(R.string.engine_init_failed, e.message ?: e.javaClass.simpleName)) }
            return
        }
        if (CrashLog.hasUnseen(ctx)) _state.update { it.copy(error = ctx.getString(R.string.previous_crash, CrashLog.file(ctx).absolutePath)) }
        val saved = s.modeIndex
        val idx = Modes.live(saved).takeIf { it >= 0 } ?: Modes.all.indexOfFirst { it.family == 5 }.coerceAtLeast(0)   // a removed type row opens its receiver
        applyMode(idx)
        radios.start()
        refreshCaps(s)
    }

    // ---- settings -------------------------------------------------------------------------------------------------------------
    /** Changes the settings in memory now and on disk soon. Ignored until the stored settings were read. */
    fun updateSettings(block: (Settings) -> Settings) {
        if (!settingsLoaded) return
        _settings.update(block)
        persist.trySend(Unit)
    }

    // ---- receive session ------------------------------------------------------------------------------------------------------
    fun toggle() { if (_state.value.active) stop() else start() }

    /** Starts when nothing is running; queued behind a mode change made just before. */
    fun startIfIdle() { if (_state.value.phase == Phase.IDLE) start() }

    fun start() {
        val st = _state.value
        if (!st.initialised || st.phase != Phase.IDLE) return
        _state.update { it.copy(phase = Phase.STARTING, error = "") }
        ReceiverService.start(ctx)
        scope.launch { ops.withLock { doStart() } }
    }

    fun stop() {
        if (_state.value.phase == Phase.IDLE) return
        _state.update { it.copy(phase = Phase.STOPPING) }
        PlutoSdr.abort()   // a start that still waits for the board holds the lock
        scope.launch { ops.withLock { doStop(); _state.update { it.copy(phase = Phase.IDLE) } } }
    }

    private suspend fun doStart() {
        if (_state.value.phase != Phase.STARTING) return          // stop was pressed before the start got its turn
        val s = _settings.value
        val st = _state.value
        // the radio-access sources: which radio, and why not when there is none
        val problem = when (s.source) {
            SourceKind.USB -> radios.usbProblem(s)
            SourceKind.NETWORK -> if (radios.networkFor(s) == null) "Add a network radio first (its address and port)." else ""
            SourceKind.SOUND_CARD -> radios.startSoundCard()
            else -> ""
        }
        if (problem.isNotEmpty()) {
            AppLog.w("engine", "not started: $problem")
            radios.activeUsbKey = ""   // still set when the engine ended the last session by itself
            _state.update { it.copy(phase = Phase.IDLE, error = problem) }
            return
        }
        val (host, port) = endpoint(s)
        radios.activeUsbKey = if (s.source == SourceKind.USB) host else ""
        val shift = shiftHz(s)
        engine.shiftHz = shift
        val pluto = if (s.source == SourceKind.USB) radios.plutoFor(s) else null
        engine.boardGain = if (pluto != null) ({ PlutoSdr.agcGainDb }) else null
        if (pluto != null) {
            val hardware = radios.usbHardware(pluto)
            if (hardware == null) {
                plutoNotStarted(ctx.getString(R.string.pluto_usb_lost))
                return
            }

            val center = Converter.radioHz(st.freqMhz * 1e6, shift)
            val rate = (s.requestedRate.takeIf { it > 0 } ?: 2.4e6)
                .toInt()
                .coerceIn(200_000, 61_440_000)

            RadioNative.nativePlutoConfigure(rate, center, s.gainDb, s.agc)

            val session = PlutoSession()
            plutoSession = session
            val statusLog = PlutoStatusLog()
            val status: (String) -> Unit = { message ->
                if (statusLog.isNew(message)) AppLog.i("pluto", message)
                plutoStopCause(message)?.let { cause -> scope.launch { plutoFailed(session, cause) } }
            }
            val notice: (PlutoNotice) -> Unit = { n ->
                if (n is PlutoNotice.NotTuned && n.radioHz == 0L) session.refused = plutoNoticeText(n)   // read below, once the driver has stopped
                else scope.launch { plutoNoticed(session, n) }
            }
            if (!PlutoSdr.start(hardware.second, hardware.first, status, notice)) {
                PlutoSdr.abort()
                withContext(Dispatchers.IO) { PlutoSdr.awaitStopped(PLUTO_STOP_MS) }
                if (!PlutoSdr.start(hardware.second, hardware.first, status, notice)) {
                    plutoNotStarted(ctx.getString(R.string.pluto_stopping))
                    return
                }
            }
            if (_state.value.phase != Phase.STARTING) PlutoSdr.abort()   // stop() was faster than the start above, which forgets its request

            val ready = withContext(Dispatchers.IO) { PlutoSdr.awaitStreaming(8000) }
            if (!ready || _state.value.phase != Phase.STARTING) {
                stopPluto()
                plutoNotStarted(session.refused.ifEmpty { ctx.getString(R.string.pluto_not_streaming) })
                return
            }
            // the board has reported its own ranges by now
            radios.plutoOpened()
            refreshCaps(s)
        }
        val cfg = StartConfig(
            s.source, host, port, st.file?.path ?: "", s.fileFormat, s.fileRateHz, Converter.radioHz(st.freqMhz * 1e6, shift), s.requestedRate, s.requestedGain, s.agc, s.biasTee,
            s.radioFor(s.source),
        )
        AppLog.i("engine", "start ${s.source} ${"%.6f".format(st.freqMhz)} MHz${if (shift != 0.0) " (converter ${"%+.6f".format(shift / 1e6)} MHz)" else ""}, mode ${st.modeIndex}")
        val err = try { engine.call("start") { it.dtmbWidth(s.dtmbBwMhz); it.start(cfg) } } catch (e: Throwable) { "Start failed: ${e.message ?: e.javaClass.simpleName}" }
        val running = err.isEmpty() && try { engine.call("running") { it.running() } } catch (_: Throwable) { false }
        if (running) {
            if (s.source == SourceKind.SPYSERVER) refreshCaps(s)
            if (telemetry.value?.dab != null) engine.clearTelemetry()
            engine.agc = s.agc
            engine.polling = true
            applySound(s)
            applyGeneral(s)
            // a SpyServer tells its radio's gain steps and rates only once connected: until then it is listed as an Airspy R2
            // (21 gain steps, 10 Msps), so the gain slider stopped at 21 for an Airspy HF+ server (#962). Ask again now.
            if (s.source == SourceKind.SPYSERVER) refreshCaps(s)
            // a stop pressed during the start keeps STOPPING: its operation is queued behind this one and stops the engine
            _state.update { if (it.phase == Phase.STARTING) it.copy(phase = Phase.RUNNING) else it }
        } else {
            val why = err.ifEmpty { try { engine.call("note") { it.note() } } catch (_: Throwable) { "" } }
            AppLog.w("engine", "start failed: $why")
            if (err.isNotEmpty()) CrashLog.recordNative(ctx, "start", err)
            radios.activeUsbKey = ""
            radios.stopSoundCard()
            if (pluto != null) stopPluto()
            _state.update { it.copy(phase = Phase.IDLE, error = why) }
        }
    }

    private suspend fun doStop() {
        if (_rec.value.active) finishRecording("")   // the file is closed and its metadata completed before the radio goes
        engine.polling = false
        stopPluto()
        try { engine.call("stop") { it.stop() } } catch (_: Throwable) {}
        radios.activeUsbKey = ""
        radios.stopSoundCard()
        AppLog.i("engine", "stopped")
    }

    // ---- PlutoSDR: its driver runs in the app (usb/pluto/PlutoSdr.kt) and calls back on its own threads --------------------------
    /** One run of the driver: what it says counts only while it is [plutoSession]. */
    private class PlutoSession {
        /** Why the board did not take the first frequency, for the user; the driver has then stopped. "" = it did. */
        @Volatile var refused = ""
    }
    /** The run that belongs to the receive session; changed under [ops]. */
    @Volatile private var plutoSession: PlutoSession? = null

    private suspend fun stopPluto() {
        plutoSession = null
        PlutoSdr.abort()
        withContext(Dispatchers.IO) { PlutoSdr.awaitStopped(PLUTO_STOP_MS) }
    }

    /** A start that ended before the engine ran. After a stop pressed meanwhile it is no error: that operation is next. */
    private fun plutoNotStarted(why: String) {
        plutoSession = null
        radios.activeUsbKey = ""
        if (_state.value.phase == Phase.STARTING) AppLog.w("pluto", why)
        _state.update { if (it.phase == Phase.STARTING) it.copy(phase = Phase.IDLE, error = why) else it }
    }

    private fun plutoNoticeText(n: PlutoNotice): String = when (n) {
        is PlutoNotice.NotTuned -> ctx.getString(R.string.pluto_not_tuned, "%.0f".format(n.minHz / 1e6), "%.0f".format(n.maxHz / 1e6))
        is PlutoNotice.TooSlow -> ctx.getString(R.string.pluto_too_slow, "%.2f".format(n.gotHz / 1e6), "%.2f".format(n.wantHz / 1e6))
    }

    /** The driver goes on receiving but the user has to know something. */
    private suspend fun plutoNoticed(session: PlutoSession, n: PlutoNotice) = ops.withLock {
        if (plutoSession !== session || _state.value.phase != Phase.RUNNING) return@withLock
        if (n is PlutoNotice.NotTuned) {
            // on the receiver thread, after the tuning steps queued before: is the refused frequency still the wanted one?
            val wanted = try {
                engine.call("plutoControl") { if (pendingTune.get() == null) RadioNative.nativePlutoControl().substringBefore('\t').toDoubleOrNull() else null }
            } catch (_: Throwable) { null }
            if (wanted?.roundToLong() != n.wantHz) return@withLock   // tuned on meanwhile
            tune(n.shownAfterRefusal(_state.value.freqMhz))
        }
        _state.update { it.copy(error = plutoNoticeText(n)) }
    }

    /** The driver gave up during reception: end the session, and say why. One that fails during its start is told by doStart. */
    private suspend fun plutoFailed(session: PlutoSession, cause: String) = ops.withLock {
        val phase = _state.value.phase
        if (plutoSession !== session || phase == Phase.STARTING || phase == Phase.STOPPING) return@withLock   // over, or the user's next operation is queued
        doStop()
        _state.update { if (it.phase == phase) it.copy(phase = Phase.IDLE, error = ctx.getString(R.string.pluto_stopped, cause)) else it }
    }

    /** The radio in use went away (USB unplugged): stop, and say why. Returns once the engine let go of it. */
    private suspend fun stopBecause(message: String) {
        ops.withLock {
            if (_state.value.phase != Phase.IDLE) doStop()
            _state.update { it.copy(phase = Phase.IDLE, error = message) }
        }
        AppLog.w("usb", message)
    }

    /** Stop, change, start again (when it ran): keeps the phase STARTING meanwhile, so the foreground service does not end. */
    private suspend fun restartAround(block: suspend () -> Unit) {
        val was = _state.value.phase == Phase.RUNNING || _state.value.phase == Phase.STARTING
        if (was) { _state.update { it.copy(phase = Phase.STARTING) }; doStop() }
        block()
        if (was && _state.value.phase == Phase.STARTING) doStart()
    }

    // ---- mode and source ------------------------------------------------------------------------------------------------------
    fun selectMode(idx: Int) {
        if (idx !in Modes.all.indices) return
        scope.launch { ops.withLock { restartAround { applyMode(idx) } } }
    }

    private suspend fun applyMode(idx: Int) {
        val m = Modes.all[idx]
        _state.update { it.copy(modeIndex = idx) }
        updateSettings { it.copy(modeIndex = idx) }
        if (!engine.ready) return
        pendingTune.set(null)   // a tuning step of the old mode
        val t = try { engine.call("setMode") { it.setMode(m.family, m.subId) } } catch (_: Throwable) { return }
        val f = Converter.limit(_settings.value.freqFor(idx, t.defMhz), shiftHz()) { t.clamp(it) }
        engine.clearTelemetry()
        _state.update { it.copy(tuning = t, freqMhz = f) }
        applyGeneral(_settings.value)
    }

    fun chooseSource(kind: SourceKind) {
        scope.launch {
            ops.withLock {
                if (_state.value.active) { doStop(); _state.update { it.copy(phase = Phase.IDLE) } }
                updateSettings { it.copy(source = kind) }
                refreshCaps(_settings.value)
            }
        }
    }

    /** Network endpoint changed (host or port typed): stored now; a session on the old address stops, so it does not keep playing. */
    fun setEndpoint(kind: SourceKind, host: String, port: Int) {
        val old = _settings.value
        storeEndpoint(kind, host, port)
        if (old.source == kind && sourceMoved(old, _settings.value, kind)) stop()
    }

    private fun storeEndpoint(kind: SourceKind, host: String, port: Int) =
        updateSettings { if (kind == SourceKind.SPYSERVER) it.copy(spyHost = host, spyPort = port) else it.copy(rtlHost = host, rtlPort = port) }

    /** A saved network radio was picked. Another kind or address stops the session ([chooseSource]). */
    fun useEndpoint(kind: SourceKind, host: String, port: Int) = switchSource(kind) { storeEndpoint(kind, host, port) }

    /** [change] sets which radio [kind] means. */
    fun switchSource(kind: SourceKind, change: () -> Unit) {
        val old = _settings.value
        change()
        if (sourceMoved(old, _settings.value, kind)) chooseSource(kind) else refreshCaps()
    }

    fun refreshCaps() { scope.launch { refreshCaps(_settings.value) } }

    private suspend fun refreshCaps(s: Settings) {
        if (!engine.ready) return
        val (h, p) = endpoint(s)
        val caps = try { engine.call("deviceInfo") { it.deviceInfo(s.source, h, p) } } catch (_: Throwable) { DeviceCaps.none }
        val current = _settings.value
        if (s.source == current.source && endpoint(current) == (h to p)) _state.update { it.copy(caps = caps) }
    }

    private fun endpoint(s: Settings): Pair<String, Int> = when (s.source) {
        SourceKind.RTL_TCP -> s.rtlHost to s.rtlPort
        SourceKind.SPYSERVER -> s.spyHost to s.spyPort
        SourceKind.USB -> (radios.usbFor(s)?.key ?: "") to 0          // the descriptor's registry name
        SourceKind.NETWORK -> (radios.networkFor(s)?.spec ?: "") to 0 // the core's text form of the radio
        else -> "" to 0
    }

    // ---- tuning and radio -----------------------------------------------------------------------------------------------------
    private val pendingTune = java.util.concurrent.atomic.AtomicReference<Double?>(null)

    fun tune(mhz: Double) {
        val st = _state.value
        val v = Converter.limit(mhz, if (st.active) engine.shiftHz else shiftHz()) { st.tuning?.clamp(it) ?: it }
        // Do not attach the previous station's pictures or schedule to the new frequency.
        if (v != st.freqMhz && telemetry.value?.dab != null) engine.clearTelemetry()
        _state.update { it.copy(freqMhz = v) }
        val idx = st.modeIndex
        updateSettings { it.copy(freqMhz = it.freqMhz + (idx to v)) }
        // a drag gives many frequencies a second: only the newest is sent, so the radio never works off a queue of old ones
        if (engine.ready && pendingTune.getAndSet(v) == null) engine.post("retune") { core -> pendingTune.getAndSet(null)?.let { if (core.running()) core.retune(Converter.radioHz(it * 1e6, engine.shiftHz)) } }
    }

    /** The key the radio in use keeps its converter shift under (#992); "" for files, the test signal and the sound input. */
    fun converterKey(s: Settings = _settings.value): String = Converter.key(s.source, when (s.source) {
        SourceKind.USB -> radios.usbFor(s)?.let { RadioRepository.prefOf(it) } ?: ""
        SourceKind.NETWORK -> radios.networkFor(s)?.spec ?: ""
        SourceKind.RTL_TCP -> "${s.rtlHost}:${s.rtlPort}"
        SourceKind.SPYSERVER -> "${s.spyHost}:${s.spyPort}"
        else -> ""
    })

    /** The converter shift of the radio in use, Hz (radio frequency = shown + shift). */
    fun shiftHz(s: Settings = _settings.value): Double = converterKey(s).let { if (it.isEmpty()) 0.0 else s.converters[it] ?: 0.0 }

    /** A new converter shift for the radio in use: the shown frequency stays, the radio moves. */
    fun setConverterShift(hz: Double) {
        val key = converterKey()
        if (key.isEmpty()) return
        updateSettings { it.copy(converters = if (hz == 0.0) it.converters - key else it.converters + (key to hz)) }
        if (_state.value.active) engine.shiftHz = hz
        tune(_state.value.freqMhz)
    }

    fun setGain(db: Double, agc: Boolean) {
        updateSettings {
            if (it.source == SourceKind.SPYSERVER) it.copy(spyGainIndex = db.toInt(), agc = agc)
            else it.copy(gainDb = db, agc = agc)
        }
        val pluto = _settings.value.let { it.source == SourceKind.USB && radios.plutoFor(it) != null }
        engine.agc = agc
        if (engine.ready) engine.post("setGain") {
            if (it.running()) it.setGain(db, agc)
            if (pluto) RadioNative.nativePlutoAgc(agc)   // after the gain: when the AGC goes off, the board gets the gain it held (db), not an older one
        }
    }

    fun setBiasTee(on: Boolean) {
        updateSettings { it.copy(biasTee = on) }
        val s = _settings.value
        if (engine.ready) engine.post("setRadio") { if (it.running()) it.setRadio(s.radioFor(s.source).encoded, on) }
    }

    fun setOnlyTuned(on: Boolean) {
        updateSettings { it.copy(onlyTuned = on) }
        if (engine.ready) engine.post("onlyTuned") { it.onlyTuned(on) }
    }

    fun setRadioSetting(key: String, value: String) {
        val kind = _settings.value.source
        updateSettings { it.copy(radio = it.radio + (kind to it.radioFor(kind).with(key, value))) }
        val s = _settings.value
        if (engine.ready) engine.post("setRadio") { if (it.running()) it.setRadio(s.radioFor(kind).encoded, s.biasTee) }
    }

    fun setRate(hz: Double) = updateSettings {
        if (it.source == SourceKind.SPYSERVER) it.copy(spyRateHz = hz) else it.copy(rateHz = hz)
    }

    // ---- sound, general receiver, display -------------------------------------------------------------------------------------
    fun setSound(volume: Float, muted: Boolean) {
        updateSettings { it.copy(volume = volume, muted = muted) }
        applySound(_settings.value)
    }

    private fun applySound(s: Settings) { if (engine.ready) engine.post("setVolume") { it.setVolume(s.volume, s.muted) } }

    fun setGeneral(demod: Demod, squelch: Boolean, squelchAuto: Boolean, squelchDb: Float) {
        updateSettings { it.copy(genDemod = demod, genSquelch = squelch, genSquelchAuto = squelchAuto, genSquelchDb = squelchDb) }
        applyGeneral(_settings.value)
    }

    private fun applyGeneral(s: Settings) {
        if (!engine.ready) return
        engine.post("general") { it.general(s.genDemod, 0.0, s.genSquelch, s.genSquelchAuto, s.genSquelchDb); it.setVolume(s.volume, s.muted) }
    }

    /** Verbose logging: the core writes the extra lines, this app logs the switch itself and the frame times of its own UI are in the same log. */
    fun setVerbose(on: Boolean) {
        if (OnAirNative.loaded) OnAirNative.nativeSetVerbose(on)
        io.github.adswill.onair.diag.FrameStats.set(on)
        AppLog.i("app", if (on) "verbose logging on" else "verbose logging off")
        updateSettings { it.copy(verboseLog = on) }
    }

    fun setPeakHold(on: Boolean) { engine.peakHold = on; updateSettings { it.copy(peakHold = on) } }

    /** Colour range from the last spectrum line: floor at the 20 % quantile. */
    fun autoRange() {
        val s = spectrum.value.db.copyOf().also { it.sort() }
        if (s.isEmpty()) return
        val floor = s[s.size / 5]
        updateSettings { it.copy(minDb = floor - 8f, maxDb = maxOf(s[s.size - 1] + 6f, floor + 30f)) }
    }

    fun clearResults() { if (engine.ready) engine.post("clearResults") { it.clearResults() } }

    // ---- misc -----------------------------------------------------------------------------------------------------------------
    /** An activity is visible (onStart/onStop): spectrum lines are only read while one is. */
    private var powerSaving = false
    fun setUiVisible(visible: Boolean) { engine.uiVisible = visible; pushPower() }
    fun setPowerSaving(on: Boolean) { if (on != powerSaving) { powerSaving = on; pushPower() } }
    private fun pushPower() { val s = powerSaving; val h = !engine.uiVisible; if (engine.libraryLoaded) engine.post("setPower") { it.setPower(s, h) } }

    fun clearError() {
        if (CrashLog.hasUnseen(ctx)) CrashLog.markSeen(ctx)
        _state.update { it.copy(error = "") }
    }

    /** A recording chosen with the system picker (no storage permission): the fd stays open until the next pick. */
    // ---- user-installed codec add-ons (docs/CODECS.md; #463: CDR sound needs the DRA+ add-on) ---------------------------------
    private val _codecs = MutableStateFlow(CodecStatus.none)
    /** The DRA+ add-on as the core sees it after the last look. */
    val codecs: StateFlow<CodecStatus> = _codecs.asStateFlow()
    /** The app's own codecs folder: add-ons the user imported are copied here (the phone's shared storage cannot hold code that runs). */
    fun codecDir(): File = File(ctx.filesDir, "codecs")

    private fun refreshCodecs() {
        if (!engine.ready) return
        val dir = codecDir().apply { mkdirs() }.absolutePath
        engine.post("codecs") { core ->
            val st = core.codecs(dir)
            _codecs.value = st
            AppLog.i("app", when {
                st.found -> "DRA+ add-on loaded: ${st.path}"
                st.problem.isNotEmpty() -> "DRA+ add-on cannot be used: ${st.problem}"
                else -> "DRA+ add-on not installed (CDR sound stays silent; Import it on the CDR panel)"
            })
        }
    }

    private val _codecList = MutableStateFlow<List<CodecEntry>>(emptyList())
    /** Every importable codec with the file installed in [codecDir] (Settings > Codecs). */
    val codecList: StateFlow<List<CodecEntry>> = _codecList.asStateFlow()
    private val _codecImport = MutableStateFlow(CodecImportState.none)
    /** Files the user picked: waiting for a yes, or refused with the reason. */
    val codecImport: StateFlow<CodecImportState> = _codecImport.asStateFlow()

    /** Looks at the codecs folder again (the list on the Codecs screen, and the DRA+ state). */
    fun refreshCodecList() {
        scope.launch(Dispatchers.IO) {
            try { _codecList.value = CodecEntry.parseList(OnAirNative.nativeCodecList(codecDir().apply { mkdirs() }.absolutePath)) }
            catch (e: Throwable) { AppLog.w("app", "codec list failed", e) }
        }
    }

    /** Step 1: the picked .so or .zip is copied to the cache and checked; nothing goes into the codecs folder yet. */
    fun importCodec(uri: Uri) {
        scope.launch(Dispatchers.IO) {
            try {
                val st = CodecImport.stage(ctx, uri)
                _codecImport.value = st
                AppLog.i("app", "codec import: ${st.pending.size} ok, ${st.refused.size} refused")
            } catch (e: Exception) {
                AppLog.e("app", "codec import failed", e)
                _codecImport.value = CodecImportState(refused = listOf("" to (e.message ?: e.javaClass.simpleName)))
            }
        }
    }

    /** Step 2: the user saw the SHA-256 and the warning and said yes. */
    fun confirmCodecImport() {
        val pending = _codecImport.value.pending
        scope.launch(Dispatchers.IO) {
            try {
                val r = CodecImport.install(ctx, pending)
                AppLog.i("app", "codec libraries installed: ${r.installed.joinToString()}; refused after the copy: ${r.failed.joinToString { it.first + ": " + it.second }}")
                _codecImport.value = CodecImportState(refused = r.failed, message = r.installed.joinToString())
                refreshCodecs()
                refreshCodecList()
            } catch (e: Exception) {
                AppLog.e("app", "codec install failed", e)
                _codecImport.value = CodecImportState(refused = listOf("" to (e.message ?: e.javaClass.simpleName)))
            }
        }
    }

    fun cancelCodecImport() { _codecImport.value = CodecImportState.none; scope.launch(Dispatchers.IO) { CodecImport.discard(ctx) } }

    /** Removes the installed library file of a codec. A library already loaded stays loaded until the app is closed (Android cannot unload it safely). */
    fun removeCodecFile(file: String) {
        scope.launch(Dispatchers.IO) {
            val f = File(codecDir(), CodecImport.baseName(file))
            f.setWritable(true); f.delete()
            AppLog.i("app", "codec library removed: ${f.name}")
            refreshCodecs()
            refreshCodecList()
        }
    }

    /** Select a DAB+ station by service ID. The receiver reports the playing sub-channel. */
    fun dabListen(serviceId: Int) { if (engine.ready) engine.post("dabListen") { it.dabListen(serviceId) } }
    suspend fun dabMedia(id: Int, hash: Long, logoSeq: Long, slideSeq: Long) =
        if (engine.ready) engine.call("dabMedia") { it.dabMedia(id, hash, logoSeq, slideSeq) } else null
    /** CDR: the service whose sound plays; -1 the first audio service. */
    fun cdrListen(serviceId: Int) { if (engine.ready) engine.post("cdrListen") { it.cdrListen(serviceId) } }
    fun hdrProgram(program: Int) { if (engine.ready) engine.post("hdrProgram") { it.hdrProgram(program) } }
    suspend fun hdrImage(port: Int, lot: Int): ByteArray? = if (engine.ready) engine.call("hdrImage") { it.hdrImage(port, lot) } else null

    /** DRM (#645): the newest slide show picture when newer than [lastSeq]; null when none or the engine is not ready. */
    suspend fun drmSlide(lastSeq: Long): io.github.adswill.onair.engine.DrmSlide? = if (engine.ready) engine.call("drmSlide") { it.drmSlide(lastSeq) } else null
    suspend fun drmWebsite(previous: io.github.adswill.onair.engine.DrmWebsite?) =
        if (engine.ready) engine.call("drmWebsite") { it.drmWebsite(previous) } else null
    suspend fun drmEpg(lastLogoHash: Long): io.github.adswill.onair.engine.DrmEpg? =
        if (engine.ready) engine.call("drmEpg") { it.drmEpg(lastLogoHash) } else null
    /** DRM (#645): one Journaline page; -1 is the root. */
    suspend fun drmServices(): DrmServices = if (engine.ready) engine.call("drmServices") { it.drmServices() } else DrmServices()
    suspend fun drmAlert(): String = if (engine.ready) engine.call("drmAlert") { it.drmAlert() } else ""
    suspend fun drmText(): io.github.adswill.onair.engine.DrmTextState =
        if (engine.ready) engine.call("drmText") { it.drmText() } else io.github.adswill.onair.engine.DrmTextState.empty
    suspend fun drmSelect(id: Int) { if (engine.ready) engine.call("drmSelect") { it.drmSelect(id) } }
    suspend fun drmJournaline(id: Int): io.github.adswill.onair.engine.JlPage? = if (engine.ready) engine.call("drmJournaline") { it.drmJournaline(id) } else null

    fun openFile(uri: Uri) {
        try {
            val cr = ctx.contentResolver
            val name = cr.query(uri, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)?.use { c -> if (c.moveToFirst()) c.getString(0) else null }
                ?: uri.lastPathSegment ?: "file"
            val pfd = cr.openFileDescriptor(uri, "r") ?: return
            val old = fileFd
            fileFd = pfd
            // a WAV carries its own format, rate and often its centre frequency (#940): read the header the engine will read
            val head = try { cr.openInputStream(uri)?.use { s -> io.github.adswill.onair.model.WavHeader.head(s) } } catch (_: Exception) { null }
            val wav = head?.let { io.github.adswill.onair.model.WavHeader.read(it, name) }
            _state.update { it.copy(file = PickedFile(name, "/proc/self/fd/${pfd.fd}", wav)) }
            if (old != null) { if (_state.value.active) stop(); scope.launch { ops.withLock { old.close() } } }   // after any running engine let go of it
            val fmt = wav?.format ?: FileFormat.guess(name)
            val rate = wav?.rateHz?.takeIf { it > 0 } ?: FileFormat.rateFromName(name)
            updateSettings { it.copy(fileFormat = fmt ?: it.fileFormat, fileRateHz = rate ?: it.fileRateHz) }
            if (wav != null && wav.centreHz > 0) tune(wav.centreHz / 1e6)
            AppLog.i("app", "file $name (${if (wav != null) "WAV ${wav.channels} ch ${wav.bits} bit " else ""}${fmt ?: "format unknown"})")
        } catch (e: Exception) {
            AppLog.e("app", "file open failed", e)
            _state.update { it.copy(error = ctx.getString(R.string.file_open_failed)) }
        }
    }

    private companion object {
        const val PLUTO_STOP_MS = 1000L   // the driver ends within 650 ms of a request
    }
}
