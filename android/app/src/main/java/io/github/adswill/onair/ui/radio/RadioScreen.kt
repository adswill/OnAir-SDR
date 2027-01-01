// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.radio

import android.content.ActivityNotFoundException
import android.content.Context
import android.content.Intent
import android.net.Uri
import android.widget.Toast
import androidx.compose.foundation.background
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Icon
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.derivedStateOf
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.res.stringArrayResource
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.BuildConfig
import io.github.adswill.onair.CheckRow
import io.github.adswill.onair.Colormaps
import io.github.adswill.onair.Dropdown
import io.github.adswill.onair.HeaderBar
import io.github.adswill.onair.Label
import io.github.adswill.onair.LinkRow
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.Mono
import io.github.adswill.onair.OnAirIcons
import io.github.adswill.onair.PanelButton
import io.github.adswill.onair.R
import io.github.adswill.onair.Sans
import io.github.adswill.onair.Section
import io.github.adswill.onair.SliderRow
import io.github.adswill.onair.TextBox
import io.github.adswill.onair.ToolRow
import io.github.adswill.onair.TypeScale
import io.github.adswill.onair.ValueRow
import io.github.adswill.onair.data.ReceiverState
import io.github.adswill.onair.model.Demod
import io.github.adswill.onair.model.RadioOptions
import io.github.adswill.onair.model.RadioSetting
import io.github.adswill.onair.model.SourceKind
import io.github.adswill.onair.netradio.NetRadioType
import io.github.adswill.onair.model.Telemetry
import io.github.adswill.onair.ruleBelow
import io.github.adswill.onair.settings.Converter
import io.github.adswill.onair.settings.Settings
import io.github.adswill.onair.ui.NetworkRadio
import io.github.adswill.onair.ui.ReceiverViewModel
import io.github.adswill.onair.ui.UiHooks
import io.github.adswill.onair.ui.receiver.stepText
import java.util.Locale
import kotlin.math.roundToInt
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch

const val DRIVER_PACKAGE = "marto.rtl_tcp_andro"

internal fun openUrl(ctx: Context, vararg urls: String) {
    for (u in urls) {
        try { ctx.startActivity(Intent(Intent.ACTION_VIEW, Uri.parse(u)).addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)); return } catch (_: ActivityNotFoundException) {}
    }
}

private fun openDriver(ctx: Context, port: Int): Boolean = try {
    ctx.startActivity(Intent(Intent.ACTION_VIEW, Uri.parse("iqsrc://-a 127.0.0.1 -p $port -n 1")).addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)); true
} catch (_: ActivityNotFoundException) { false }

private fun rateText(hz: Double): String {
    val kilo = hz < 1e6
    val divisor = if (kilo) 1e3 else 1e6
    val value = String.format(Locale.US, "%.6f", hz / divisor).trimEnd('0').trimEnd('.')
    return value + if (kilo) " ksps" else " Msps"
}

/** One entry of the Device list. */
private class Device(val label: String, val selected: Boolean, val use: () -> Unit)

/**
 * The Radio page, top to bottom: the device and its settings, the settings of the tuned mode, the display, the app. Each setting is
 * here and nowhere else.
 */
@Composable
fun RadioScreen(vm: ReceiverViewModel, pickFile: () -> Unit, onOpenSettings: () -> Unit, onOpenFoxHunt: () -> Unit, modifier: Modifier = Modifier) {
    val ui by vm.ui.collectAsStateWithLifecycle()
    var adding by remember { mutableStateOf(false) }
    Column(modifier.background(LocalPalette.current.window).verticalScroll(rememberScrollState())) {
        SourceSection(vm, pickFile) { adding = true }
        ModeSection(vm)
        DisplaySection(vm)
        HeaderBar(stringResource(R.string.section_app))
        Section {
            LinkRow(stringResource(R.string.tab_settings), onClick = onOpenSettings)
            LinkRow(stringResource(R.string.fox_title), onClick = onOpenFoxHunt)
        }
        Spacer(Modifier.height(24.dp))
    }
    if (adding) AddNetworkRadioDialog(
        discoveryOn = ui.discoveryOptIn, onDiscovery = vm::setDiscovery, onDismiss = { adding = false },
    ) { r -> vm.addNetworkRadio(r); vm.useNetworkRadio(r); adding = false }
}

@Composable
private fun SourceSection(vm: ReceiverViewModel, pickFile: () -> Unit, onAdd: () -> Unit) {
    val p = LocalPalette.current
    val st by vm.state.collectAsStateWithLifecycle()
    val s by vm.viewSettings.collectAsStateWithLifecycle()
    val ui by vm.ui.collectAsStateWithLifecycle()
    val usb = UiHooks.usb
    val usbDevices = usb?.devices?.collectAsState()?.value.orEmpty()
    LaunchedEffect(usb) { usb?.refresh() }
    val saved = ui.networkRadios.firstOrNull { isSelected(it, s) }

    HeaderBar(stringResource(R.string.section_source))
    Section {
        val ask = stringResource(R.string.usb_needs_permission)
        val devices = ArrayList<Device>()
        devices += Device(stringResource(R.string.source_synth), s.source == SourceKind.TEST_SIGNAL) { vm.chooseSource(SourceKind.TEST_SIGNAL) }
        for (d in usbDevices) devices += Device(if (d.permitted) d.name else d.name + ": " + ask, s.source == SourceKind.USB && d.selected) { if (d.permitted) usb?.select(d.id) else usb?.requestPermission(d.id) }
        for (r in ui.networkRadios) devices += Device(r.name.ifBlank { r.host + ":" + r.port }, r == saved) { vm.useNetworkRadio(r) }
        devices += Device(stringResource(R.string.source_file), s.source == SourceKind.IQ_FILE) { vm.chooseSource(SourceKind.IQ_FILE) }
        if (devices.none { it.selected }) {      // unplugged, or an address that was never saved
            val name = if (s.source.isNetwork) kindName(NetworkRadio(s.source, "", "", 0, selectedNetKey(s))) else stringResource(R.string.source_usb)
            devices.add(0, Device(name, true) { usb?.refresh() })
        }
        devices += Device(stringResource(R.string.add_network_radio), false) { onAdd() }
        Dropdown(devices.map { it.label }, devices.indexOfFirst { it.selected }, { devices[it].use() }, label = stringResource(R.string.device))
        if (usbDevices.isEmpty() && (s.source == SourceKind.TEST_SIGNAL || s.source == SourceKind.USB)) Label(stringResource(R.string.usb_none), Modifier.padding(vertical = 6.dp), size = TypeScale.CAPTION)

        when (s.source) {
            SourceKind.RTL_TCP -> {
                Endpoint(vm, SourceKind.RTL_TCP, s.rtlHost, s.rtlPort)
                if (s.rtlHost == "127.0.0.1" || s.rtlHost == "localhost") {      // the driver app on this phone serves the stick
                    Label(stringResource(R.string.rtltcp_hint), size = TypeScale.CAPTION)
                    DriverButtons(s.rtlPort)
                }
            }
            SourceKind.SPYSERVER -> if (st.active) {
                ValueRow(stringResource(R.string.host), "${s.spyHost}:${s.spyPort}")
            } else {
                Endpoint(vm, SourceKind.SPYSERVER, s.spyHost, s.spyPort)
            }
            SourceKind.IQ_FILE -> {
                ToolRow {
                    Text(st.file?.name ?: stringResource(R.string.no_file), Modifier.weight(1f), color = p.text, fontFamily = Mono, fontSize = TypeScale.SMALL.sp)
                    PanelButton(stringResource(R.string.choose_file)) { pickFile() }
                }
                val fmts = listOf(R.string.format_cs8, R.string.format_cu8, R.string.format_cf32, R.string.format_ci16, R.string.format_cu16)
                val wav = st.file?.wav
                fun mhz(v: Double) = String.format(Locale.US, "%.6f", v).trimEnd('0').trimEnd('.')
                if (wav != null) {   // #940: a WAV sets its own format and rate; the engine reads them from the header
                    val text = when {
                        wav.channels != 2 -> stringResource(R.string.wav_channels, wav.channels)
                        wav.format == null -> stringResource(R.string.wav_unsupported, wav.bits)
                        else -> stringResource(R.string.wav_info, stringResource(fmts[wav.format.code]), mhz(wav.rateHz / 1e6))
                    }
                    Label(text, Modifier.padding(vertical = 4.dp), color = p.text)
                    if (wav.centreHz > 0) Label(stringResource(R.string.wav_centre, mhz(wav.centreHz / 1e6)), size = TypeScale.CAPTION)
                } else {
                    Dropdown(fmts.map { stringResource(it) }, s.fileFormat.code, { vm.setFileFormat(it) }, label = stringResource(R.string.file_format))
                    var rateStr by remember(s.fileRateHz) { mutableStateOf(String.format(Locale.US, "%.4f", s.fileRateHz / 1e6).trimEnd('0').trimEnd('.')) }
                    TextBox(rateStr, { rateStr = it; it.replace(',', '.').toDoubleOrNull()?.let { v -> if (v > 0) vm.setFileRate(v * 1e6) } }, numeric = true, label = stringResource(R.string.file_rate))
                }
                Label(stringResource(R.string.file_hint), Modifier.padding(bottom = 6.dp), size = TypeScale.CAPTION)
            }
            else -> {}
        }
        if (saved != null) PanelButton(stringResource(R.string.cd_remove_radio, saved.name.ifBlank { saved.host }), modifier = Modifier.padding(vertical = 6.dp)) { vm.removeNetworkRadio(saved) }
        if (s.source != SourceKind.IQ_FILE) TunerRows(vm, s)
        if (vm.converterKey(s).isNotEmpty()) ConverterRows(vm, s, st.freqMhz)
        if (st.running) InputLevel(vm)
    }
}

/** #992: an up- or down-converter in front of the radio in use, kept for this radio only (settings/Converter.kt). */
@Composable
private fun ConverterRows(vm: ReceiverViewModel, s: Settings, freqMhz: Double) {
    val key = vm.converterKey(s)
    val shift = vm.converterShift(s)
    fun mhz(v: Double) = String.format(Locale.US, "%.6f", v).trimEnd('0').trimEnd('.')
    var kind by remember(key) { mutableIntStateOf(Converter.kindOf(shift)) }
    var loText by remember(key) { mutableStateOf(if (shift == 0.0) "" else mhz(kotlin.math.abs(shift) / 1e6)) }
    fun lo(): Double = loText.replace(',', '.').toDoubleOrNull()?.takeIf { it > 0 } ?: 0.0
    val kinds = listOf(stringResource(R.string.converter_none), stringResource(R.string.converter_up), stringResource(R.string.converter_down))
    Dropdown(kinds, kind, { k -> kind = k; vm.setConverterShift(Converter.shiftOf(k, lo())) }, label = stringResource(R.string.converter))
    if (kind != Converter.NONE) {
        TextBox(loText, { loText = it; vm.setConverterShift(Converter.shiftOf(kind, lo())) }, numeric = true, label = stringResource(R.string.converter_lo))
        if (shift != 0.0) Label(stringResource(R.string.converter_radio_at, mhz(Converter.radioHz(freqMhz * 1e6, shift) / 1e6)), size = TypeScale.CAPTION)
    }
    Label(stringResource(R.string.converter_hint), Modifier.padding(bottom = 6.dp), size = TypeScale.CAPTION)
}

@Composable
private fun TunerRows(vm: ReceiverViewModel, s: Settings) {
    val st by vm.state.collectAsStateWithLifecycle()
    // A running server can hand control to another listener. Only read the local cache.
    if (s.source == SourceKind.SPYSERVER && st.running) LaunchedEffect(s.spyHost, s.spyPort) {
        while (true) {
            vm.refreshCaps()
            delay(1500)
        }
    }
    RateRow(vm, s, st)
    GainRows(vm, s, st)
    if (st.caps.biasTee) CheckRow(stringResource(R.string.bias_tee), s.biasTee, { vm.setBiasTee(it) })
    CheckRow(stringResource(R.string.only_tuned), s.onlyTuned, { vm.setOnlyTuned(it) }, help = stringResource(R.string.only_tuned_help))
    val radio = s.radioFor(s.source)
    for (rs in st.caps.settings) SettingRow(vm, s.source, radio, rs)
}

@Composable
private fun SpyServerQuery(vm: ReceiverViewModel, host: String, port: Int, ready: Boolean) {
    val scope = rememberCoroutineScope()
    var probing by remember(host, port) { mutableStateOf(false) }
    var error by remember(host, port) { mutableStateOf("") }
    PanelButton(stringResource(R.string.spy_query), enabled = ready && !probing) {
        probing = true
        scope.launch {
            error = vm.probeSpyServer(host, port)
            probing = false
        }
    }
    if (ready && error.isNotEmpty()) Label(error)
}

@Composable
private fun RateRow(vm: ReceiverViewModel, s: Settings, st: ReceiverState) {
    val spy = s.source == SourceKind.SPYSERVER
    val rates = remember(s.source, st.caps.sampleRates) {
        when {
            spy -> st.caps.sampleRates.orEmpty()
            s.source == SourceKind.USB && st.caps.sampleRates != null -> st.caps.sampleRates
            s.source == SourceKind.RTL_TCP -> listOf(0.25e6, 0.9e6, 1.024e6, 1.4e6, 1.8e6, 2.048e6, 2.4e6, 2.56e6)
            else -> listOf(0.5e6, 1e6, 2e6, 2.4e6, 4e6, 8e6, 10e6, 20e6)
        }
    }
    if (rates.isEmpty()) return
    val label = when {
        spy && st.running -> R.string.spy_rate_next
        spy -> R.string.spy_rate
        st.running -> R.string.rate_next
        else -> R.string.rate
    }
    val sel = if (st.caps.sampleRates == null) rates.indexOf(s.requestedRate) + 1 else st.caps.rateIndex(s.requestedRate)
    Dropdown(listOf(stringResource(R.string.rate_auto)) + rates.map { rateText(it) }, sel,
        { i -> vm.setRate(if (i == 0) 0.0 else rates[i - 1]) }, label = stringResource(label))
    if (st.running) {
        val frame = vm.frame.collectAsStateWithLifecycle()
        val actual by remember(frame) { derivedStateOf { frame.value.spanHz } }
        if (actual > 0) ValueRow(stringResource(if (spy) R.string.spy_rate_actual else R.string.rate_actual), rateText(actual))
    }
}

@Composable
private fun GainRows(vm: ReceiverViewModel, s: Settings, st: ReceiverState) {
    val caps = st.caps
    val spy = s.source == SourceKind.SPYSERVER
    if (spy) {
        val index = caps.gainIndex ?: return
        if (!caps.canControl || caps.gainMax <= 0) {
            ValueRow(stringResource(R.string.spy_gain), stringResource(R.string.spy_read_only, index))
            return
        }
    }
    val agcGain by vm.agcGain.collectAsStateWithLifecycle()
    val gmax = if (caps.gainMax > 0) caps.gainMax.toFloat() else 50f
    val shown = if (s.agc && !agcGain.isNaN()) agcGain else s.requestedGain
    var gain by remember(shown, gmax, s.source) { mutableFloatStateOf(shown.toFloat().coerceIn(0f, gmax)) }
    SliderRow(
        stringResource(if (spy) R.string.spy_gain else R.string.gain), gain, 0f..gmax,
        if (spy) "${gain.roundToInt()} / ${gmax.roundToInt()}" else stringResource(R.string.gain_db, String.format(Locale.US, "%.0f", gain)),
        { gain = if (spy) it.roundToInt().toFloat() else it }, { vm.setGain(gain.toDouble(), s.agc) }, enabled = !s.agc,
    )
    CheckRow(stringResource(R.string.agc), s.agc, { vm.setGain(gain.toDouble(), it) })
}

/** How hard the radio's input is driven: the number to watch while setting the gain. A composable of its own, so its updates redraw one row. */
@Composable
private fun InputLevel(vm: ReceiverViewModel) {
    val p = LocalPalette.current
    val m by vm.meters.collectAsStateWithLifecycle()
    val over = m.clip > 0.001f
    val db = if (m.adcDb.isNaN()) "-" else String.format(Locale.US, "%.0f dBFS", m.adcDb)
    ValueRow(stringResource(R.string.input_level), if (over) db + "  " + stringResource(R.string.clipping) else db, color = if (over) p.warn else p.text)
}

/** What can be set about the tuned mode. */
@Composable
private fun ModeSection(vm: ReceiverViewModel) {
    val st by vm.state.collectAsStateWithLifecycle()
    val s by vm.viewSettings.collectAsStateWithLifecycle()
    val bw = st.channelHz()
    val general = ReceiverState.telemetryStdOf(st.mode.family) == Telemetry.STD_GENERAL
    val dtmb = st.tuning?.std == 9
    if (bw <= 0 && !general && !dtmb) return
    HeaderBar(stringArrayResource(R.array.mode_names).getOrElse(st.modeIndex) { "" })
    Section {
        if (bw > 0) ValueRow(stringResource(R.string.bandwidth), stepText(bw))
        if (general) {
            val names = listOf(R.string.demod_nfm, R.string.demod_wfm, R.string.demod_am, R.string.demod_usb, R.string.demod_lsb, R.string.demod_cw)
            Dropdown(names.map { stringResource(it) }, s.genDemod.ordinal, { vm.setGeneral(Demod.entries[it], s.genSquelch, s.genSquelchAuto, s.genSquelchDb) }, label = stringResource(R.string.general_demod))
        }
        if (dtmb) {   // DTMB (#785): automatic, 8 or 6 MHz (Cuba); applies at the next start
            val widths = listOf(0, 8, 6)
            Dropdown(listOf(stringResource(R.string.dtmb_width_auto), "8 MHz", "6 MHz"), widths.indexOf(s.dtmbBwMhz).coerceAtLeast(0), { vm.setDtmbWidth(widths[it]) }, label = stringResource(R.string.dtmb_width))
        }
    }
}

@Composable
private fun DisplaySection(vm: ReceiverViewModel) {
    val s by vm.viewSettings.collectAsStateWithLifecycle()
    val ui by vm.ui.collectAsStateWithLifecycle()
    HeaderBar(stringResource(R.string.section_display))
    Section {
        Dropdown(Colormaps.names, s.colormap, { vm.setColormap(it) }, label = stringResource(R.string.colours))
        var lo by remember(s.minDb) { mutableFloatStateOf(s.minDb) }
        var hi by remember(s.maxDb) { mutableFloatStateOf(s.maxDb) }
        SliderRow(stringResource(R.string.range_max), hi, -80f..10f, "${hi.toInt()} dB", { hi = it }, { vm.setRange(lo, hi) })
        SliderRow(stringResource(R.string.range_min), lo, -140f..-20f, "${lo.toInt()} dB", { lo = it }, { vm.setRange(lo, hi) })
        ToolRow { PanelButton(stringResource(R.string.auto_range)) { vm.autoRange() } }
        CheckRow(stringResource(R.string.peak_hold), s.peakHold, { vm.setPeakHold(it) })
        CheckRow(stringResource(R.string.tuning_centre_setting), ui.centreTuning, { vm.setCentreTuning(it) }, help = stringResource(R.string.tuning_centre_help))
        CheckRow(stringResource(R.string.tap_steps_setting), ui.tapSteps, { vm.setTapSteps(it) }, help = stringResource(R.string.tap_steps_help))
    }
}

/** Whether the saved radio is the one in use: rtl_tcp and SpyServer by their endpoint, a type of the core's list by the list's selected radio. */
private fun isSelected(r: NetworkRadio, s: Settings): Boolean {
    if (s.source != r.kind) return false
    if (r.kind != SourceKind.NETWORK) return endpointOf(s.source, s.rtlHost, s.rtlPort, s.spyHost, s.spyPort) == (r.host to r.port)
    val cur = selectedNetRadio(s) ?: return false
    return cur.type.key == r.netKey && cur.host == r.host && cur.portOrDefault == r.port
}

/** The radio of the core's network list in use, null when the list is empty. */
private fun selectedNetRadio(s: Settings): io.github.adswill.onair.netradio.NetworkRadio? {
    val list = io.github.adswill.onair.netradio.NetworkRadioList.decode(s.netRadios)
    return list.getOrNull(s.netSelected) ?: list.firstOrNull()
}

/** [NetworkRadio.netKey] of the source in use ("" for rtl_tcp and SpyServer). */
private fun selectedNetKey(s: Settings): String = if (s.source == SourceKind.NETWORK) selectedNetRadio(s)?.type?.key.orEmpty() else ""

private fun endpointOf(kind: SourceKind, rh: String, rp: Int, sh: String, sp: Int): Pair<String, Int> =
    if (kind == SourceKind.SPYSERVER) sh to sp else rh to rp

@Composable
private fun kindName(r: NetworkRadio): String = typeName(NetworkRadio.typeOf(r.kind, r.netKey) ?: NetRadioType.SDRPP)

/** The name of a network radio type; only "SDR++ server" has a translation, the others are product names. */
@Composable
private fun typeName(t: NetRadioType): String = if (t == NetRadioType.SDRPP) stringResource(R.string.source_sdrpp) else t.label

/** One selectable source: icon, name, a line of detail; the whole row is the target (radio-button semantics). */
@Composable
fun SourceRow(icon: ImageVector, title: String, detail: String, selected: Boolean, onClick: () -> Unit) {
    val p = LocalPalette.current
    Row(
        Modifier.fillMaxWidth().background(if (selected) p.selected else p.window).ruleBelow(p.rule)
            .selectable(selected, role = Role.RadioButton, onClick = onClick).heightIn(min = 56.dp).padding(horizontal = 10.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(icon, contentDescription = null, tint = if (selected) p.text else p.muted, modifier = Modifier.size(22.dp))
        Column(Modifier.weight(1f).padding(horizontal = 10.dp, vertical = 6.dp)) {
            Text(title, color = p.text, fontFamily = Sans, fontSize = TypeScale.BODY_LARGE.sp)
            Text(detail, color = p.muted, fontFamily = Sans, fontSize = TypeScale.SMALL.sp)
        }
    }
}

@Composable
private fun DriverButtons(port: Int) {
    val ctx = LocalContext.current
    val missing = stringResource(R.string.driver_missing)
    Row(Modifier.horizontalScroll(rememberScrollState()).padding(vertical = 6.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        PanelButton(stringResource(R.string.open_play_store)) { openUrl(ctx, "market://details?id=$DRIVER_PACKAGE", "https://play.google.com/store/apps/details?id=$DRIVER_PACKAGE") }
        PanelButton(stringResource(R.string.open_fdroid)) { openUrl(ctx, "https://f-droid.org/packages/$DRIVER_PACKAGE/") }
        PanelButton(stringResource(R.string.open_driver)) { if (!openDriver(ctx, port)) Toast.makeText(ctx, missing, Toast.LENGTH_SHORT).show() }
    }
}

/** Host and port of a network source. Typed text is UI state; it is stored (and the source asked again) a moment after typing stops. */
@Composable
private fun Endpoint(vm: ReceiverViewModel, kind: SourceKind, host: String, port: Int) {
    var h by remember(kind, host) { mutableStateOf(host) }
    var pt by remember(kind, port) { mutableStateOf(port.toString()) }
    LaunchedEffect(kind, h, pt) {
        val pn = pt.toIntOrNull() ?: return@LaunchedEffect
        if (h == host && pn == port) return@LaunchedEffect
        delay(600)
        vm.setEndpoint(kind, h.trim(), pn)
        vm.refreshCaps()
    }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        TextBox(h, { h = it }, Modifier.weight(2f), label = stringResource(R.string.host))
        TextBox(pt, { pt = it.filter(Char::isDigit).take(5) }, Modifier.weight(1f).widthIn(min = 72.dp), numeric = true, label = stringResource(R.string.port))
    }
    if (kind == SourceKind.SPYSERVER) {
        // Do not probe the previous server while the address edit is pending.
        val ready = host.isNotBlank() && h.trim() == host && pt.toIntOrNull() == port && port in 1..65535
        SpyServerQuery(vm, host, port, ready)
    }
}

@Composable
private fun SettingRow(vm: ReceiverViewModel, kind: SourceKind, radio: RadioOptions, s: RadioSetting) {
    when (s.type) {
        "bool" -> CheckRow(s.label, radio.value(s.key, s.def) == "1", { vm.setRadioSetting(s.key, if (it) "1" else "0") })
        "choice" -> {
            val cur = radio.value(s.key, s.def)
            Dropdown(s.names.ifEmpty { s.values }, s.values.indexOf(cur).coerceAtLeast(0), { vm.setRadioSetting(s.key, s.values[it]) }, label = s.label)
        }
        else -> {
            var text by remember(s.key, kind) { mutableStateOf(radio.value(s.key, s.def)) }
            TextBox(text, { text = it; val v = it.replace(',', '.'); if (v.toDoubleOrNull() != null) vm.setRadioSetting(s.key, v) }   /* comma keyboards */, numeric = true, label = s.label + if (s.unit.isNotEmpty()) " (" + s.unit + ")" else "")
        }
    }
}

/**
 * The desktop's "Add a network radio" dialog: kind, name, address, port. With the user's consent it also lists servers that announce
 * themselves on the local network (mDNS); tapping one fills the fields.
 */
@Composable
fun AddNetworkRadioDialog(discoveryOn: Boolean, onDiscovery: (Boolean) -> Unit, onDismiss: () -> Unit, onAdd: (NetworkRadio) -> Unit) {
    val p = LocalPalette.current
    var kind by remember { mutableStateOf(SourceKind.RTL_TCP) }
    var netKey by remember { mutableStateOf("") }   // the core's type key (kind NETWORK: "hl2", "sdrpp", ...), else ""
    var name by remember { mutableStateOf("") }
    var host by remember { mutableStateOf("") }
    var port by remember { mutableStateOf("1234") }
    var password by remember { mutableStateOf("") }
    val found by rememberDiscovery(discoveryOn)
    val portN = port.toIntOrNull()?.takeIf { it in 1..65535 }
    val ok = host.isNotBlank() && portN != null
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(stringResource(R.string.add_network_radio)) },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                val types = NetworkRadio.dialogTypes
                val type = NetworkRadio.typeOf(kind, netKey) ?: NetRadioType.RTL_TCP
                Dropdown(types.map { typeName(it) }, types.indexOf(type), {
                    val (k, key) = NetworkRadio.kindOf(types[it])
                    if (port.isEmpty() || port == type.defaultPort.toString()) port = types[it].defaultPort.toString()   // a port the user typed stays
                    kind = k; netKey = key
                }, label = stringResource(R.string.network_kind))
                when (type) {
                    NetRadioType.SDRPP -> Label(stringResource(R.string.sdrpp_hint), color = p.muted)
                    NetRadioType.HERMES_LITE2 -> Label(stringResource(R.string.hl2_hint), color = p.muted)
                    NetRadioType.TCI -> Label(stringResource(R.string.tci_hint), color = p.muted)
                    else -> {}
                }
                Spacer(Modifier.height(6.dp))
                TextBox(name, { name = it }, label = stringResource(R.string.network_name), placeholder = stringResource(R.string.network_name_hint))
                Spacer(Modifier.height(6.dp))
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    TextBox(host, { host = it.trim() }, Modifier.weight(2f), label = stringResource(R.string.host), placeholder = "192.168.1.20")
                    TextBox(port, { port = it.filter(Char::isDigit).take(5) }, Modifier.weight(1f), numeric = true, label = stringResource(R.string.port))
                }
                if (type.hasRemote) TextBox(password, { password = it.replace(";", "") }, label = stringResource(R.string.network_password), secret = true)   // ';' ends a radio in the core's list
                Spacer(Modifier.height(8.dp))
                CheckRow(stringResource(R.string.discovery_title), discoveryOn, onDiscovery, help = stringResource(R.string.discovery_help))
                if (discoveryOn) {
                    if (found.isEmpty()) Label(stringResource(R.string.discovery_searching))
                    for (r in found) SourceRow(OnAirIcons.Network, r.name, kindName(r) + "  " + r.host + ":" + r.port, r.host == host && portN == r.port) {
                        kind = r.kind; netKey = r.netKey; name = r.name; host = r.host; port = r.port.toString()
                    }
                }
                Label(stringResource(R.string.network_privacy), Modifier.padding(top = 6.dp), color = p.muted)
            }
        },
        confirmButton = { TextButton({ if (ok) onAdd(NetworkRadio(kind, name.trim(), host.trim(), portN!!, netKey, if (NetworkRadio.typeOf(kind, netKey)?.hasRemote == true) password else "")) }, enabled = ok) { Text(stringResource(R.string.add)) } },
        dismissButton = { TextButton(onDismiss) { Text(stringResource(R.string.cancel)) } },
    )
}

/** The build's version, for screens that show it. */
fun appVersion(core: String): String = core.ifEmpty { BuildConfig.VERSION_NAME }
