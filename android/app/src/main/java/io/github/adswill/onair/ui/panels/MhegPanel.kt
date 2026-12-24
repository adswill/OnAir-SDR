// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import android.graphics.Bitmap
import android.graphics.Paint
import android.graphics.RectF
import android.text.Layout
import android.text.StaticLayout
import android.text.TextPaint
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.height
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.nativeCanvas
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.adswill.onair.Chip
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.Mono
import io.github.adswill.onair.R
import io.github.adswill.onair.tv.MhegFrame
import io.github.adswill.onair.tv.MhegKeys
import io.github.adswill.onair.tv.MhegOpKind
import io.github.adswill.onair.tv.mhegFitScene
import io.github.adswill.onair.tv.mhegNativeBitmapRect
import io.github.adswill.onair.tv.mhegRgbaToArgb
import io.github.adswill.onair.tv.mhegTouchToScene
import io.github.adswill.onair.tv.mhegVisibleOps

/**
 * Draws the active MHEG-5 Red Button scene fitted inside [modifier], using Android's native canvas and
 * StaticLayout so Traditional/Simplified Chinese system fonts render cleanly.
 */
@Composable
fun MhegOverlay(
    frame: MhegFrame,
    bitmaps: Map<String, Bitmap>,
    onTap: (Int, Int) -> Unit,
    modifier: Modifier = Modifier,
    onAnyTap: () -> Unit = {},
) {
    val latestOnTap by rememberUpdatedState(onTap)
    val latestOnAnyTap by rememberUpdatedState(onAnyTap)
    val textMissingLabel = stringResource(R.string.tv_mheg_text_missing)
    Canvas(
        modifier = modifier.pointerInput(frame.width, frame.height) {
            detectTapGestures { pos ->
                latestOnAnyTap()
                mhegTouchToScene(pos.x, pos.y, size.width.toFloat(), size.height.toFloat(), frame.width, frame.height)
                    ?.let { (sx, sy) -> latestOnTap(sx, sy) }
            }
        },
    ) {
        val fit = mhegFitScene(size.width, size.height, frame.width, frame.height) ?: return@Canvas
        val sc = fit.scale
        val ox = fit.offsetX
        val oy = fit.offsetY
        val canvas = drawContext.canvas.nativeCanvas
        val paint = Paint(Paint.ANTI_ALIAS_FLAG or Paint.FILTER_BITMAP_FLAG)
        val textPaint = TextPaint(Paint.ANTI_ALIAS_FLAG)
        val dst = RectF()

        canvas.save()
        canvas.clipRect(ox, oy, ox + frame.width * sc, oy + frame.height * sc)

        for (op in mhegVisibleOps(frame)) {
            val left = ox + op.x.toFloat() * sc
            val top = oy + op.y.toFloat() * sc
            val right = ox + (op.x.toLong() + op.w.toLong()).toFloat() * sc
            val bottom = oy + (op.y.toLong() + op.h.toLong()).toFloat() * sc
            when (op.kind) {
                MhegOpKind.RECT -> {
                    if ((op.fill and 0xFFL) != 0L && op.fill != 0L) {
                        paint.style = Paint.Style.FILL
                        paint.color = mhegRgbaToArgb(op.fill)
                        canvas.drawRect(left, top, right, bottom, paint)
                    }
                    if ((op.line and 0xFFL) != 0L && op.lineWidth > 0) {
                        paint.style = Paint.Style.STROKE
                        paint.strokeWidth = maxOf(1f, op.lineWidth * sc)
                        paint.color = mhegRgbaToArgb(op.line)
                        canvas.drawRect(left, top, right, bottom, paint)
                    }
                }
                MhegOpKind.BITMAP -> {
                    val bmp = if (op.bitmapKey.isNotEmpty()) bitmaps[op.bitmapKey] else null
                    canvas.save()
                    canvas.clipRect(left, top, right, bottom)
                    if (bmp != null) {
                        // ISO/IEC 13522-5: unscaled bitmaps render at native pixel dimensions anchored at Position, clipped to BoxSize.
                        val box = mhegNativeBitmapRect(op.x, op.y, op.w, op.h, bmp.width, bmp.height)
                        val drawRight = ox + (op.x + bmp.width) * sc
                        val drawBottom = oy + (op.y + bmp.height) * sc
                        if (box.right > box.left && box.bottom > box.top) {
                            dst.set(left, top, drawRight, drawBottom)
                            paint.style = Paint.Style.FILL
                            paint.color = 0xFFFFFFFF.toInt()
                            canvas.drawBitmap(bmp, null, dst, paint)
                        }
                    } else if (op.missing) {
                        paint.style = Paint.Style.STROKE
                        paint.strokeWidth = maxOf(1f, sc)
                        paint.color = 0xFFC8783C.toInt()
                        canvas.drawRect(left, top, right, bottom, paint)
                    }
                    canvas.restore()
                }
                MhegOpKind.TEXT -> {
                    canvas.save()
                    canvas.clipRect(left, top, right, bottom)
                    if ((op.bg and 0xFFL) != 0L) {
                        paint.style = Paint.Style.FILL
                        paint.color = mhegRgbaToArgb(op.bg)
                        canvas.drawRect(left, top, right, bottom, paint)
                    }
                    val fs = maxOf(8f, (if (op.fontSize > 0) op.fontSize.toFloat() else 24f) * sc)
                    textPaint.textSize = fs
                    if (op.missing) {
                        textPaint.color = 0xFFC8783C.toInt()
                        canvas.drawText(textMissingLabel, left, top - textPaint.fontMetrics.ascent, textPaint)
                    } else if (op.text.isNotEmpty()) {
                        textPaint.color = mhegRgbaToArgb(op.fg)
                        val boxW = (right - left).toInt().coerceAtLeast(1)
                        val fm = textPaint.fontMetrics
                        val lineH = (fm.descent - fm.ascent).coerceAtLeast(1f)
                        if (op.wrap) {
                            val align = when (op.hJust) {
                                2 -> Layout.Alignment.ALIGN_OPPOSITE
                                3 -> Layout.Alignment.ALIGN_CENTER
                                else -> Layout.Alignment.ALIGN_NORMAL
                            }
                            val builder = StaticLayout.Builder.obtain(op.text, 0, op.text.length, textPaint, boxW)
                                .setAlignment(align)
                                .setIncludePad(false)
                            if (op.vJust != 2 && op.vJust != 3) {
                                val maxLines = ((bottom - top) / lineH).coerceIn(1f, op.text.length.toFloat()).toInt() + 1
                                builder.setMaxLines(maxLines)
                            }
                            val layout = builder.build()
                            val ty = when (op.vJust) {
                                2 -> bottom - layout.height
                                3 -> top + ((bottom - top) - layout.height) * 0.5f
                                else -> top
                            }
                            canvas.translate(left, ty)
                            layout.draw(canvas)
                        } else {
                            val lines = op.text.split('\n')
                            val totalH = lineH * lines.size
                            var y = when (op.vJust) {
                                2 -> bottom - totalH
                                3 -> top + ((bottom - top) - totalH) * 0.5f
                                else -> top
                            }
                            for (line in lines) {
                                if (y >= bottom) break
                                if (y + lineH > top) {
                                    val tw = textPaint.measureText(line)
                                    val x = when (op.hJust) {
                                        2 -> right - tw
                                        3 -> left + ((right - left) - tw) * 0.5f
                                        else -> left
                                    }
                                    canvas.drawText(line, x, y - fm.ascent, textPaint)
                                }
                                y += lineH
                            }
                        }
                    }
                    canvas.restore()
                }
            }
        }

        if (frame.focus >= 0 && frame.focusW > 0 && frame.focusH > 0) {
            paint.style = Paint.Style.STROKE
            paint.strokeWidth = maxOf(2f, 2f * sc)
            paint.color = 0xFFFFDC3C.toInt()
            canvas.drawRect(
                ox + frame.focusX * sc,
                oy + frame.focusY * sc,
                ox + (frame.focusX + frame.focusW) * sc,
                oy + (frame.focusY + frame.focusH) * sc,
                paint,
            )
        }
        canvas.restore()
    }
}

/** Compact touch remote for the active MHEG-5 Red Button application. */
@OptIn(ExperimentalLayoutApi::class)
@Composable
fun MhegRemoteControls(frame: MhegFrame, onKey: (Int) -> Unit, onClose: () -> Unit) {
    val p = LocalPalette.current
    Column {
        Spacer(Modifier.height(6.dp))
        FlowRow(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Chip(stringResource(R.string.tv_mheg_red), color = Color(0xFFE05252)) { onKey(MhegKeys.RED) }
            Chip(stringResource(R.string.tv_mheg_green), color = Color(0xFF42B868)) { onKey(MhegKeys.GREEN) }
            Chip(stringResource(R.string.tv_mheg_yellow), color = Color(0xFFE0BE38)) { onKey(MhegKeys.YELLOW) }
            Chip(stringResource(R.string.tv_mheg_blue), color = Color(0xFF568AE0)) { onKey(MhegKeys.BLUE) }
            Chip(stringResource(R.string.tv_mheg_text)) { onKey(MhegKeys.TEXT) }
            Chip(stringResource(R.string.tv_mheg_stop), color = p.warn) { onClose() }
        }
        Spacer(Modifier.height(6.dp))
        FlowRow(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Chip(stringResource(R.string.tv_mheg_up)) { onKey(MhegKeys.UP) }
            Chip(stringResource(R.string.tv_mheg_down)) { onKey(MhegKeys.DOWN) }
            Chip(stringResource(R.string.tv_mheg_left)) { onKey(MhegKeys.LEFT) }
            Chip(stringResource(R.string.tv_mheg_right)) { onKey(MhegKeys.RIGHT) }
            Chip(stringResource(R.string.tv_mheg_ok), color = p.accent) { onKey(MhegKeys.SELECT) }
            Chip(stringResource(R.string.tv_mheg_back)) { onKey(MhegKeys.CANCEL) }
        }
        Spacer(Modifier.height(6.dp))
        FlowRow(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            for (d in 0..9) Chip(d.toString()) { onKey(MhegKeys.DIGIT_0 + d) }
        }
        Text(
            stringResource(
                R.string.tv_mheg_status,
                frame.scene.ifBlank { "-" },
                frame.files,
                frame.events,
                frame.links,
            ),
            color = p.muted,
            fontFamily = Mono,
            fontSize = 11.sp,
        )
    }
}
