// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.repeatOnLifecycle
import io.github.adswill.onair.Label
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.Mono
import io.github.adswill.onair.PanelButton
import io.github.adswill.onair.R
import io.github.adswill.onair.SectionLabel
import io.github.adswill.onair.engine.DrmEpg
import io.github.adswill.onair.engine.DrmSlide
import io.github.adswill.onair.engine.DrmServices
import io.github.adswill.onair.engine.DrmTextState
import io.github.adswill.onair.engine.JlPage
import io.github.adswill.onair.ui.ReceiverViewModel
import java.time.Instant
import java.time.ZoneId
import java.time.format.DateTimeFormatter
import java.time.format.FormatStyle
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/**
 * DRM data services (#645), as the desktop shows them: the MOT slide show picture (an image card that follows the newest picture) and
 * Journaline (a menu of pages: tap a link to open it, Back goes up). Pictures are shown, never run or opened; Journaline pages are text.
 */
object DrmPanel : ModePanel {
    override val id = "drm.data"
    override val order = -1
    override val place = PanelPlace.LISTEN
    @Composable override fun title() = stringResource(R.string.panel_drm_data)
    override fun appliesTo(ctx: PanelContext) = ctx.standard == Std.DRM

    @Composable
    override fun Content(vm: ReceiverViewModel, ctx: PanelContext, modifier: Modifier) {
        val state by vm.state.collectAsStateWithLifecycle()
        var chosenService by remember(state.running, state.freqMhz) { mutableStateOf(-1) }
        Column(modifier.verticalScroll(rememberScrollState()).padding(12.dp)) {
            AlertLine(vm)
            ServiceList(vm, chosenService) { chosenService = it }
            TextMessage(vm, chosenService)
            BroadcastWebsite(vm)
            ProgrammeGuide(vm)
            Spacer(Modifier.height(12.dp))
            SectionLabel(stringResource(R.string.drm_slideshow))
            SlideCard(vm)
            Spacer(Modifier.height(12.dp))
            SectionLabel(stringResource(R.string.drm_journaline))
            JournalineView(vm)
        }
    }
}

private fun decodeStationLogo(data: ByteArray): Bitmap? {
    if (data.isEmpty()) return null
    val options = BitmapFactory.Options().apply { inJustDecodeBounds = true }
    BitmapFactory.decodeByteArray(data, 0, data.size, options)
    if (options.outWidth !in 1..8192 || options.outHeight !in 1..8192) return null
    options.inSampleSize = 1
    while (maxOf(options.outWidth, options.outHeight) / options.inSampleSize > 512) options.inSampleSize *= 2
    options.inJustDecodeBounds = false
    return BitmapFactory.decodeByteArray(data, 0, data.size, options)
}

@Composable
private fun ProgrammeGuide(vm: ReceiverViewModel) {
    var guide by remember { mutableStateOf<DrmEpg?>(null) }
    var logo by remember { mutableStateOf<Bitmap?>(null) }
    var expanded by remember { mutableStateOf(false) }
    var now by remember { mutableStateOf(System.currentTimeMillis() / 1000) }
    LaunchedEffect(vm) {
        while (true) {
            val lastLogoHash = guide?.logoHash ?: 0L
            val next = runCatching { vm.drmEpg(lastLogoHash) }.getOrNull()
            if (next == null || next.logoHash != lastLogoHash) {
                logo = next?.let { withContext(Dispatchers.Default) { decodeStationLogo(it.logo) } }
            }
            guide = next
            now = System.currentTimeMillis() / 1000
            delay(2000)
        }
    }
    val epg = guide ?: return
    val (current, next) = epg.nowNext(now)
    val formatter = remember {
        DateTimeFormatter.ofLocalizedDateTime(FormatStyle.SHORT).withZone(ZoneId.systemDefault())
    }
    val palette = LocalPalette.current
    Spacer(Modifier.height(12.dp))
    SectionLabel(stringResource(R.string.drm_epg))
    Column(Modifier.fillMaxWidth().background(palette.panel).padding(10.dp)) {
        logo?.let {
            Image(it.asImageBitmap(), null, Modifier.fillMaxWidth().heightIn(max = 88.dp), contentScale = ContentScale.Fit)
        }
        if (epg.serviceName.isNotEmpty()) Text(epg.serviceName, color = palette.accent)
        if (epg.expected > 0) Label(stringResource(R.string.drm_epg_progress, epg.received, epg.expected))
        if (epg.programmes.isEmpty()) {
            Label(stringResource(R.string.drm_epg_waiting))
        } else {
            current?.let { Label(stringResource(R.string.drm_epg_now, it.title)) }
            next?.let { Label(stringResource(R.string.drm_epg_next, it.title)) }
            PanelButton(stringResource(if (expanded) R.string.drm_epg_hide else R.string.drm_epg_show)) {
                expanded = !expanded
            }
            if (expanded) {
                for (programme in epg.programmes) {
                    val start = formatter.format(Instant.ofEpochSecond(programme.start))
                    Text("$start  ${programme.title}", Modifier.padding(top = 6.dp),
                        color = if (programme == current) palette.accent else palette.text)
                    if (programme.description.isNotEmpty()) Label(programme.description)
                }
            }
        }
    }
}

/** The alarm or announcement the broadcast signals (FAC alarm, SDC announcements), one line; nothing when there is none. */
@Composable
private fun AlertLine(vm: ReceiverViewModel) {
    var line by remember { mutableStateOf("") }
    LaunchedEffect(vm) { while (true) { line = runCatching { vm.drmAlert() }.getOrNull().orEmpty(); delay(2000) } }
    if (line.isEmpty()) return
    Text(line, Modifier.fillMaxWidth().padding(bottom = 10.dp), color = LocalPalette.current.bad, fontFamily = Mono, fontSize = 15.sp)
}

internal fun reconcileChosenService(chosenService: Int, availableAudioIds: List<Int>?): Int =
    if (chosenService >= 0 && availableAudioIds != null && chosenService !in availableAudioIds) -1 else chosenService

internal fun acceptDrmTextSnapshot(
    snapshot: DrmTextState,
    chosenService: Int,
    availableAudioIds: List<Int>? = null,
): DrmTextState {
    if (snapshot.isEmpty) return DrmTextState.empty
    val effectiveChosen = reconcileChosenService(chosenService, availableAudioIds)
    if (effectiveChosen >= 0 && snapshot.shortId >= 0 && snapshot.shortId != effectiveChosen) return DrmTextState.empty
    return snapshot
}

internal fun formatDrmTextTimestamp(timestamp: Long, formatter: DateTimeFormatter): String {
    if (timestamp <= 0L) return ""
    return runCatching { formatter.format(Instant.ofEpochSecond(timestamp)) }.getOrDefault("")
}

/** #904: the text message and previous messages of the service that plays, as on the desktop; nothing until the station sends one. */
@Composable
private fun TextMessage(vm: ReceiverViewModel, chosenService: Int) {
    val state by vm.state.collectAsStateWithLifecycle()
    val lifecycleOwner = LocalLifecycleOwner.current
    var textState by remember(state.running, state.freqMhz, chosenService) { mutableStateOf(DrmTextState.empty) }
    var expanded by remember(state.running, state.freqMhz, textState.shortId, textState.serviceId) { mutableStateOf(false) }
    val timeFormatter = remember { DateTimeFormatter.ofPattern("HH:mm:ss").withZone(ZoneId.systemDefault()) }
    LaunchedEffect(vm, lifecycleOwner, state.running, state.freqMhz, chosenService) {
        if (!state.running) {
            textState = DrmTextState.empty
            return@LaunchedEffect
        }
        lifecycleOwner.repeatOnLifecycle(Lifecycle.State.STARTED) {
            while (true) {
                try {
                    textState = acceptDrmTextSnapshot(vm.drmText(), chosenService)
                } catch (e: CancellationException) {
                    throw e
                } catch (_: Throwable) {
                    textState = DrmTextState.empty
                }
                delay(1000)
            }
        }
    }
    if (textState.isEmpty) return
    val p = LocalPalette.current
    Spacer(Modifier.height(12.dp))
    SectionLabel(stringResource(R.string.drm_text))
    if (textState.current.isNotEmpty()) {
        Text(textState.current, Modifier.fillMaxWidth().padding(vertical = 4.dp), color = p.text, fontFamily = Mono, fontSize = 15.sp)
    }
    if (textState.previous.isNotEmpty()) {
        val expandedDesc = stringResource(R.string.cd_expanded)
        val collapsedDesc = stringResource(R.string.cd_collapsed)
        PanelButton(
            stringResource(R.string.drm_text_history, textState.previous.size),
            on = expanded,
            modifier = Modifier.padding(top = 4.dp).semantics {
                stateDescription = if (expanded) expandedDesc else collapsedDesc
            },
        ) { expanded = !expanded }
        if (expanded) {
            Column(Modifier.fillMaxWidth().padding(top = 6.dp).background(p.panel).padding(10.dp)) {
                for (entry in textState.previous) {
                    val stamp = formatDrmTextTimestamp(entry.timestamp, timeFormatter)
                    val line = if (stamp.isNotEmpty()) "$stamp  ${entry.text}" else entry.text
                    Text(
                        line,
                        Modifier.fillMaxWidth().padding(vertical = 3.dp),
                        color = p.text,
                        fontFamily = Mono,
                        fontSize = 13.sp,
                    )
                }
            }
        }
    }
}

/** SDC applications belong to the multiplex, even when there is no audio service to choose. */
@Composable
private fun ServiceList(vm: ReceiverViewModel, chosen: Int, onChoose: (Int) -> Unit) {
    val p = LocalPalette.current
    val state by vm.state.collectAsStateWithLifecycle()
    if (!state.running) return
    var services by remember(state.freqMhz) { mutableStateOf<DrmServices?>(null) }
    LaunchedEffect(vm, state.freqMhz) {
        while (true) {
            try {
                services = vm.drmServices()
            } catch (e: CancellationException) {
                throw e
            } catch (_: Throwable) {
            }
            delay(2000)
        }
    }
    val current = services ?: return
    val list = current.audio
    val audioIds = list.map { it.id }
    LaunchedEffect(vm, chosen, audioIds) {
        val next = reconcileChosenService(chosen, audioIds)
        if (next != chosen) {
            onChoose(next)
            try {
                vm.drmSelect(next)
            } catch (e: CancellationException) {
                throw e
            } catch (_: Throwable) {
            }
        }
    }
    if (current.apps.isNotEmpty()) {
        val slides = stringResource(R.string.drm_slideshow)
        val names = current.apps.joinToString("   ● ") { if (it == "SLS") slides else it }
        Text(stringResource(R.string.drm_signalled, names), color = p.accent, modifier = Modifier.padding(bottom = 6.dp))
    }
    if (list.size < 2) return
    SectionLabel(stringResource(R.string.drm_services))
    Column(Modifier.fillMaxWidth().background(p.panel).padding(10.dp)) {
        val scope = rememberCoroutineScope()
        for (s in list) {
            val on = s.id == chosen || (chosen < 0 && s.id == list.first().id)
            Text(
                (if (on) "> " else "  ") + s.label.ifEmpty { "#" + s.id } + (if (s.codec.isEmpty()) "" else "  " + s.codec),
                Modifier.fillMaxWidth().clickable(role = Role.Button) {
                    onChoose(s.id)
                    scope.launch { vm.drmSelect(s.id) }
                }.heightIn(min = 44.dp).padding(vertical = 10.dp),
                color = if (on) p.accent else p.text, fontFamily = Mono, fontSize = 14.sp,
            )
        }
    }
}

@Composable
private fun SlideCard(vm: ReceiverViewModel) {
    val p = LocalPalette.current
    var slide by remember { mutableStateOf<DrmSlide?>(null) }
    var bitmap by remember { mutableStateOf<Bitmap?>(null) }
    LaunchedEffect(vm) {
        while (true) {
            val s = runCatching { vm.drmSlide(slide?.seq ?: 0L) }.getOrNull()
            if (s != null) { slide = s; bitmap = Bitmap.createBitmap(s.argb, s.w, s.h, Bitmap.Config.ARGB_8888) }
            delay(1000)
        }
    }
    Column(Modifier.fillMaxWidth().background(p.panel).padding(10.dp)) {
        val b = bitmap
        val s = slide
        if (b == null || s == null) Label(stringResource(R.string.drm_no_slide))
        else {
            Image(b.asImageBitmap(), s.caption.ifEmpty { stringResource(R.string.drm_slideshow) }, Modifier.fillMaxWidth().heightIn(max = 360.dp), contentScale = ContentScale.Fit)
            if (s.caption.isNotEmpty()) Text(s.caption, Modifier.padding(top = 6.dp), color = p.text, fontFamily = Mono, fontSize = 13.sp)
            Label(s.type.ifEmpty { "image" } + "  " + s.w + "x" + s.h, size = 11)
        }
    }
}

@Composable
private fun JournalineView(vm: ReceiverViewModel) {
    val p = LocalPalette.current
    // the path of object ids from the root to the page shown (-1 = the root); Back pops it
    var path by remember { mutableStateOf(listOf(-1)) }
    var page by remember { mutableStateOf<JlPage?>(null) }
    val current = path.last()
    LaunchedEffect(vm, current) {
        page = null
        while (true) {
            // pages keep arriving and change: ask again, a page that is not there yet shows the waiting text
            val pg = runCatching { vm.drmJournaline(current) }.getOrNull()
            if (pg != null) page = pg
            delay(1500)
        }
    }
    Column(Modifier.fillMaxWidth().background(p.panel).padding(10.dp)) {
        val pg = page
        if (path.size > 1) PanelButton(stringResource(R.string.drm_back)) { path = path.dropLast(1) }
        if (pg == null) Label(stringResource(R.string.drm_no_journaline))
        else {
            if (pg.title.isNotEmpty()) Text(pg.title, Modifier.padding(vertical = 4.dp), color = p.accent, fontFamily = Mono, fontSize = 15.sp)
            for ((id, text) in pg.links) {
                Text(
                    text.ifEmpty { "#$id" }, Modifier.fillMaxWidth().clickable(role = Role.Button) { path = path + id }.heightIn(min = 44.dp).padding(vertical = 10.dp),
                    color = p.text, fontFamily = Mono, fontSize = 14.sp,
                )
            }
            for (line in pg.lines) Text(line, Modifier.padding(vertical = 2.dp), color = p.text, fontFamily = Mono, fontSize = 14.sp)
        }
    }
}
