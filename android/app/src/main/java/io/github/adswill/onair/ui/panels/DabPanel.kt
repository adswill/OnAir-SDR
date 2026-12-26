// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import android.graphics.Bitmap
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.selection.selectable
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.KeyValue
import io.github.adswill.onair.Label
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.R
import io.github.adswill.onair.SectionLabel
import io.github.adswill.onair.engine.DrmEpg
import io.github.adswill.onair.engine.DrmSlide
import io.github.adswill.onair.model.Telemetry
import io.github.adswill.onair.ui.DabArtKey
import io.github.adswill.onair.ui.DabThumbnail
import io.github.adswill.onair.ui.ReceiverViewModel
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.withContext

private fun Telemetry?.activeDab(running: Boolean) =
    this?.takeIf { running && it.running && it.standard == Std.DAB }

private fun Telemetry?.stations(): List<DabStation> =
    this?.dab?.let { dabStations(tables, it.playingSubchannel) }.orEmpty()

/** Audio opens directly on the station list. Selection follows the decoder, not the last tap. */
object DabStationsPanel : ModePanel {
    override val id = "dab.stations"
    override val order = -1
    override val place = PanelPlace.LISTEN
    @Composable override fun title() = stringResource(R.string.general_audio)
    override fun appliesTo(ctx: PanelContext) = ctx.standard == Std.DAB

    @Composable
    override fun Content(vm: ReceiverViewModel, ctx: PanelContext, modifier: Modifier) {
        val state by vm.state.collectAsStateWithLifecycle()
        val telemetry by vm.telemetry.collectAsStateWithLifecycle()
        val report = telemetry.activeDab(state.running)
        val stations = report.stations()
        val ensemble = report?.dab?.ensemble
        val playing = stations.firstOrNull { it.selected }
        if (playing != null && ensemble != null) {
            rememberDabMedia(vm, DabArtKey(state.freqMhz, ensemble, playing.id))
        }
        LazyColumn(modifier, contentPadding = PaddingValues(horizontal = 12.dp, vertical = 8.dp)) {
            if (stations.isEmpty()) {
                item { Label(stringResource(if (!state.active) R.string.dab_start else R.string.dab_wait_stations)) }
            } else {
                if (stations.none { it.playable }) item { Label(stringResource(R.string.dab_unavailable)) }
                items(stations, key = { it.id }) { station ->
                    val art = ensemble?.let { vm.dabArtwork[DabArtKey(state.freqMhz, it, station.id)] }
                    DabStationRow(station, art) { vm.dabListen(station.id) }
                }
            }
        }
    }
}

object DabNowPlayingPanel : ModePanel {
    override val id = "dab.now"
    override val order = 1
    override val place = PanelPlace.LISTEN
    @Composable override fun title() = stringResource(R.string.panel_dab_now_playing)
    override fun appliesTo(ctx: PanelContext) = ctx.standard == Std.DAB

    @Composable
    override fun Content(vm: ReceiverViewModel, ctx: PanelContext, modifier: Modifier) {
        val state by vm.state.collectAsStateWithLifecycle()
        val telemetry by vm.telemetry.collectAsStateWithLifecycle()
        val report = telemetry.activeDab(state.running)
        val dab = report?.dab
        val stations = report.stations()
        val station = stations.firstOrNull { it.selected }
        val decoder = report?.cards?.firstOrNull { it.first == "Audio decoder" }?.second
        LazyColumn(modifier, contentPadding = PaddingValues(horizontal = 12.dp, vertical = 8.dp)) {
            if (station != null && dab != null) {
                item("dab-now-${state.freqMhz}-${dab.ensemble}-${station.id}") {
                    val media = rememberDabMedia(vm, DabArtKey(state.freqMhz, dab.ensemble, station.id))
                    DabNow(media, station, dab.guideTime(System.currentTimeMillis() / 1000))
                }
            } else {
                val hint = when {
                    !state.active -> R.string.dab_start
                    stations.isEmpty() -> R.string.dab_wait_stations
                    stations.none { it.playable } -> R.string.dab_unavailable
                    else -> R.string.dab_choose_station
                }
                item { Label(stringResource(hint)) }
            }
            if (!decoder.isNullOrBlank()) item { KeyValue(stringResource(R.string.dab_decoder), decoder) }
        }
    }
}

@Composable
private fun DabStationRow(station: DabStation, art: DabThumbnail<Bitmap>?, select: () -> Unit) {
    val p = LocalPalette.current
    val status = when {
        station.type == "Scrambled" -> stringResource(R.string.dab_scrambled)
        station.type == "DAB" -> stringResource(R.string.dab_unsupported)
        !station.playable -> stringResource(R.string.dab_pending)
        else -> "DAB+ · ${station.bitrate} kbit/s"
    }
    Row(
        Modifier.fillMaxWidth().heightIn(min = 48.dp)
            .then(if (station.selected) Modifier.background(p.panel) else Modifier)
            .selectable(station.selected, enabled = station.playable, role = Role.RadioButton, onClick = select)
            .padding(horizontal = 8.dp, vertical = 6.dp),
        verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Text(if (station.selected) "●" else "○", color = if (station.selected) p.accent else p.muted)
        Column(Modifier.weight(1f)) {
            Text(station.name, color = when {
                station.selected -> p.accent
                station.playable -> p.text
                else -> p.muted
            })
            Label("#" + station.id.toUInt().toString(16).uppercase() + " · " + status)
        }
        art?.let {
            Image(it.image.asImageBitmap(), stringResource(if (it.isLogo) R.string.dab_logo else R.string.drm_slideshow),
                Modifier.size(48.dp, 36.dp), contentScale = ContentScale.Fit)
        }
    }
}

private class Picture(val seq: Long, val bitmap: Bitmap)

private fun ByteArray.picture(): Picture? {
    val image = DrmSlide.parse(this) ?: return null
    return Picture(image.seq, Bitmap.createBitmap(image.argb, image.w, image.h, Bitmap.Config.ARGB_8888))
}

private class StationMedia(val guide: DrmEpg?, val logo: Bitmap?, val slide: Bitmap?)

private fun Bitmap.thumbnail(): Bitmap {
    val longest = maxOf(width, height)
    if (longest <= 144) return this
    return Bitmap.createScaledBitmap(this, maxOf(1, width * 144 / longest), maxOf(1, height * 144 / longest), true)
}

/** Only poll the playing service. A station change also resets the native picture sequence numbers. */
@Composable
private fun rememberDabMedia(vm: ReceiverViewModel, key: DabArtKey): StationMedia {
    var guide by remember(key) { mutableStateOf<DrmEpg?>(null) }
    var spiLogo by remember(key) { mutableStateOf<Bitmap?>(null) }
    var padLogo by remember(key) { mutableStateOf<Picture?>(null) }
    var slide by remember(key) { mutableStateOf<Picture?>(null) }
    LaunchedEffect(vm, key) {
        while (true) {
            val hash = guide?.logoHash ?: 0L
            val media = try {
                vm.dabMedia(key.service, hash, padLogo?.seq ?: 0L, slide?.seq ?: 0L)
            } catch (e: CancellationException) {
                throw e
            } catch (_: Exception) {
                null
            }
            val next = media?.guide
            if (next == null) {
                spiLogo = null
                padLogo = null
                slide = null
            } else {
                if (next.logoHash != hash) spiLogo = withContext(Dispatchers.Default) { decodeStationLogo(next.logo) }
                if (media.logo.isNotEmpty()) padLogo = withContext(Dispatchers.Default) { media.logo.picture() }
                if (media.slide.isNotEmpty()) slide = withContext(Dispatchers.Default) { media.slide.picture() }
            }
            guide = next
            delay(2000)
        }
    }
    val logo = spiLogo ?: padLogo?.bitmap
    val image = logo ?: slide?.bitmap
    LaunchedEffect(vm, key, image) {
        if (image != null) {
            val thumb = withContext(Dispatchers.Default) { image.thumbnail() }
            vm.dabArtwork.put(key, thumb, logo != null)
        }
    }
    return StationMedia(guide, logo, slide?.bitmap)
}

@Composable
private fun DabNow(media: StationMedia, station: DabStation, utc: Long) {
    val palette = LocalPalette.current
    val guide = media.guide
    val slide = media.slide
    var enlarged by remember { mutableStateOf(false) }
    Column(Modifier.fillMaxWidth().background(palette.panel).padding(10.dp)) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            val logo = media.logo
            logo?.let { Image(it.asImageBitmap(), stringResource(R.string.dab_logo), Modifier.size(56.dp), contentScale = ContentScale.Fit) }
            Column(Modifier.weight(1f)) {
                Text(guide?.serviceName?.ifBlank { station.name } ?: station.name, color = palette.accent)
                Label("DAB+ · ${station.bitrate} kbit/s")
                if (station.text.isNotBlank()) Text(station.text, color = palette.text)
                if (logo == null && slide == null) Label(stringResource(R.string.dab_waiting))
            }
            slide?.let {
                Image(it.asImageBitmap(), stringResource(R.string.drm_slideshow),
                    Modifier.size(80.dp, 60.dp).clickable(role = Role.Button) { enlarged = !enlarged },
                    contentScale = ContentScale.Fit)
            }
        }
        if (enlarged) slide?.let {
            Image(it.asImageBitmap(), stringResource(R.string.drm_slideshow),
                Modifier.fillMaxWidth().heightIn(max = 320.dp).clickable(role = Role.Button) { enlarged = false },
                contentScale = ContentScale.Fit)
        }
        SectionLabel(stringResource(R.string.drm_epg))
        when {
            guide == null -> Label(stringResource(R.string.drm_epg_waiting))
            guide.expected == 0 && guide.programmes.isEmpty() -> Label(stringResource(R.string.dab_no_guide))
            else -> RadioSchedule(guide, utc)
        }
    }
}
