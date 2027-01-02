// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels.walkdf

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.height
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clipToBounds
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.Palette
import io.github.adswill.onair.R
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/** The heat map on its own plate (no tiles): north up, scaled to the walk. */
@Composable
internal fun WalkPlate(samples: List<Sample>, fit: FitResult?, bearings: List<BearingLine>, marks: List<FoxMark>, curLat: Double, curLon: Double, modifier: Modifier) {
    val pal = LocalPalette.current
    val mapDesc = stringResource(R.string.a11y_fox_map, samples.size)
    Canvas(modifier.clipToBounds().semantics { contentDescription = mapDesc }) {
        if (samples.isEmpty()) return@Canvas
        val lat0 = samples.sumOf { it.lat } / samples.size
        val lon0 = samples.sumOf { it.lon } / samples.size
        val pts = samples.map { toLocal(it.lat, it.lon, lat0, lon0) }
        val est = fit?.let { toLocal(it.lat, it.lon, lat0, lon0) }
        var x0 = pts.minOf { it.x }; var x1 = pts.maxOf { it.x }; var y0 = pts.minOf { it.y }; var y1 = pts.maxOf { it.y }
        if (est != null && fit != null) {
            val r = fit.ellipse.semiMajorM.coerceAtMost(300.0)
            x0 = min(x0, est.x - r); x1 = max(x1, est.x + r); y0 = min(y0, est.y - r); y1 = max(y1, est.y + r)
        }
        val w = max(40.0, x1 - x0); val h = max(40.0, y1 - y0)
        val sc = (min(size.width / (w * 1.15), size.height / (h * 1.15))).toFloat()
        val cx = (x0 + x1) / 2; val cy = (y0 + y1) / 2
        val toScreen = { lat: Double, lon: Double ->
            val q = toLocal(lat, lon, lat0, lon0)
            Offset(size.width / 2 + ((q.x - cx) * sc).toFloat(), size.height / 2 - ((q.y - cy) * sc).toFloat())
        }
        drawWalk(pal, samples, fit, bearings, marks, curLat, curLon, toScreen)
        val target = size.width / 5f / sc
        val bar = listOf(5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000).lastOrNull { it <= target } ?: 5
        drawLine(pal.plotText, Offset(12f, size.height - 14f), Offset(12f + bar * sc, size.height - 14f), 3f)
    }
}

/** Draws the walk on any lat/lon -> screen mapping (own plate or the OSM tile map): bearing lines, track, heat dots, marks, position, estimate + ellipse. */
internal fun DrawScope.drawWalk(
    p: Palette, samples: List<Sample>, fit: FitResult?, bearings: List<BearingLine>, marks: List<FoxMark>, curLat: Double, curLon: Double,
    toScreen: (Double, Double) -> Offset,
) {
    if (samples.isEmpty()) return
    val (lo, hi) = levelSpan(samples.map { it.levelDb })
    // pixels per metre near the walk
    val a = samples.last()
    val o0 = toScreen(a.lat, a.lon)
    val (la1, lo1) = fromLocal(0.0, 100.0, a.lat, a.lon)
    val ppm = ((toScreen(la1, lo1) - o0).getDistance() / 100f).coerceAtLeast(1e-4f)
    for (b in bearings) {
        val s0 = toScreen(b.lat, b.lon)
        val t = b.bearingDeg * PI / 180.0
        val (la2, lo2) = fromLocal(2000.0 * sin(t), 2000.0 * cos(t), b.lat, b.lon)
        drawLine(p.ok.copy(alpha = 0.8f), s0, toScreen(la2, lo2), 3f)
    }
    for (i in 1 until samples.size) drawLine(p.grid, toScreen(samples[i - 1].lat, samples[i - 1].lon), toScreen(samples[i].lat, samples[i].lon), 2f)
    for (s in samples) {
        val f = if (hi > lo) (s.levelDb - lo) / (hi - lo) else 0.5
        drawCircle(Color(heatArgb(f)), 8f, toScreen(s.lat, s.lon))
    }
    for (m in marks) drawCircle(p.accent, 16f, toScreen(m.lat, m.lon), style = Stroke(4f))
    if (!curLat.isNaN()) drawCircle(p.bright, 11f, toScreen(curLat, curLon), style = Stroke(3f))
    if (fit != null) {
        val c = toScreen(fit.lat, fit.lon)
        val rw = (fit.ellipse.semiMajorM * ppm).toFloat(); val rh = (fit.ellipse.semiMinorM * ppm).toFloat()
        rotate(degrees = (fit.ellipse.majorAzimuthDeg - 90.0).toFloat(), pivot = c) {
            drawOval(p.accent.copy(alpha = 0.2f), Offset(c.x - rw, c.y - rh), Size(2 * rw, 2 * rh))
            drawOval(p.accent, Offset(c.x - rw, c.y - rh), Size(2 * rw, 2 * rh), style = Stroke(2f))
        }
        drawLine(p.accent, Offset(c.x - 14f, c.y), Offset(c.x + 14f, c.y), 4f)
        drawLine(p.accent, Offset(c.x, c.y - 14f), Offset(c.x, c.y + 14f), 4f)
    }
}
