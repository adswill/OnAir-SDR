// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.tv

import io.github.adswill.onair.update.UpdateLogic

/** UK / HK MHEG-5 profile user input codes (mirrors dect2::MhegKeys). */
object MhegKeys {
    const val UP = 1
    const val DOWN = 2
    const val LEFT = 3
    const val RIGHT = 4
    const val DIGIT_0 = 5
    const val DIGIT_1 = 6
    const val DIGIT_2 = 7
    const val DIGIT_3 = 8
    const val DIGIT_4 = 9
    const val DIGIT_5 = 10
    const val DIGIT_6 = 11
    const val DIGIT_7 = 12
    const val DIGIT_8 = 13
    const val DIGIT_9 = 14
    const val SELECT = 15
    const val CANCEL = 16
    const val RED = 100
    const val GREEN = 101
    const val YELLOW = 102
    const val BLUE = 103
    const val TEXT = 104
}

enum class MhegOpKind { RECT, BITMAP, TEXT }

data class MhegDrawOp(
    val kind: MhegOpKind,
    val obj: Int,
    val x: Int,
    val y: Int,
    val w: Int,
    val h: Int,
    val fill: Long = 0,
    val line: Long = 0,
    val lineWidth: Int = 0,
    val bitmapKey: String = "",
    val bg: Long = 0,
    val fg: Long = 0xFFFFFFFFL,
    val fontSize: Int = 0,
    val hJust: Int = 1,
    val vJust: Int = 1,
    val wrap: Boolean = false,
    val missing: Boolean = false,
    val text: String = "",
)

data class MhegFrame(
    val running: Boolean = false,
    val scene: String = "",
    val width: Int = 720,
    val height: Int = 576,
    val files: Int = 0,
    val events: Long = 0,
    val links: Long = 0,
    val unsupported: Long = 0,
    val focus: Int = -1,
    val focusX: Int = 0,
    val focusY: Int = 0,
    val focusW: Int = 0,
    val focusH: Int = 0,
    val ops: List<MhegDrawOp> = emptyList(),
) {
    companion object {
        val empty = MhegFrame()

        fun parse(json: String): MhegFrame {
            if (json.isBlank()) return empty
            val root = UpdateLogic.parseJson(json) as? Map<*, *> ?: return empty
            fun Map<*, *>.i(k: String, d: Int = 0) = (this[k] as? Double)?.toInt() ?: d
            fun Map<*, *>.l(k: String, d: Long = 0L) = (this[k] as? Double)?.toLong() ?: d
            fun Map<*, *>.s(k: String) = this[k] as? String ?: ""
            fun Map<*, *>.b(k: String) = this[k] as? Boolean ?: false
            val ops = (root["ops"] as? List<*>)?.mapNotNull { item ->
                val m = item as? Map<*, *> ?: return@mapNotNull null
                val kind = when (m.i("k")) {
                    0 -> MhegOpKind.RECT
                    1 -> MhegOpKind.TEXT
                    2 -> MhegOpKind.BITMAP
                    else -> return@mapNotNull null
                }
                MhegDrawOp(
                    kind = kind,
                    obj = m.i("obj"),
                    x = m.i("x"),
                    y = m.i("y"),
                    w = m.i("w"),
                    h = m.i("h"),
                    fill = m.l("fill"),
                    line = m.l("line"),
                    lineWidth = m.i("lw"),
                    bitmapKey = m.s("key"),
                    bg = m.l("bg"),
                    fg = m.l("fg", 0xFFFFFFFFL),
                    fontSize = m.i("fs"),
                    hJust = m.i("hj", 1),
                    vJust = m.i("vj", 1),
                    wrap = m.b("wrap"),
                    missing = m.b("missing"),
                    text = m.s("text"),
                )
            } ?: emptyList()
            val w = root.i("w", 720).let { if (it > 0) it else 720 }
            val h = root.i("h", 576).let { if (it > 0) it else 576 }
            return MhegFrame(
                running = root.b("running"),
                scene = root.s("scene"),
                width = w,
                height = h,
                files = root.i("files"),
                events = root.l("events"),
                links = root.l("links"),
                unsupported = root.l("unsupported"),
                focus = root.i("focus", -1),
                focusX = root.i("fx"),
                focusY = root.i("fy"),
                focusW = root.i("fw"),
                focusH = root.i("fh"),
                ops = ops,
            )
        }
    }
}

/** 0x0 objects are hidden data buffers (e.g. stock tables read by GetTextData). */
fun mhegVisibleOps(frame: MhegFrame): List<MhegDrawOp> = frame.ops.filter { it.w > 0 && it.h > 0 }

/** Converts OnAir 0xRRGGBBAA into Android Color ARGB (0xAARRGGBB). */
fun mhegRgbaToArgb(rgba: Long): Int =
    (((rgba and 0xFFL) shl 24) or ((rgba ushr 8) and 0xFFFFFFL)).toInt()

/** Scene-space draw bounds of an unscaled ISO/IEC 13522-5 bitmap anchored at (opX, opY), clipped to BoxSize. */
data class MhegBox(val left: Float, val top: Float, val right: Float, val bottom: Float)

fun mhegNativeBitmapRect(opX: Int, opY: Int, opW: Int, opH: Int, bmpW: Int, bmpH: Int): MhegBox {
    val drawW = if (bmpW > 0) minOf(bmpW, opW) else opW
    val drawH = if (bmpH > 0) minOf(bmpH, opH) else opH
    return MhegBox(opX.toFloat(), opY.toFloat(), (opX + drawW).toFloat(), (opY + drawH).toFloat())
}

/** Fitted scene rectangle (scale + letterboxed top-left) inside a view of size [viewW] x [viewH]. */
data class MhegFit(val scale: Float, val offsetX: Float, val offsetY: Float)

fun mhegFitScene(viewW: Float, viewH: Float, sceneW: Int, sceneH: Int): MhegFit? {
    if (viewW <= 0f || viewH <= 0f || sceneW <= 0 || sceneH <= 0) return null
    val sc = minOf(viewW / sceneW.toFloat(), viewH / sceneH.toFloat())
    val ox = (viewW - sceneW * sc) * 0.5f
    val oy = (viewH - sceneH * sc) * 0.5f
    return MhegFit(sc, ox, oy)
}

/** Maps a pointer tap inside [viewW] x [viewH] to scene coordinates, or null when outside the fitted scene. */
fun mhegTouchToScene(touchX: Float, touchY: Float, viewW: Float, viewH: Float, sceneW: Int, sceneH: Int): Pair<Int, Int>? {
    val fit = mhegFitScene(viewW, viewH, sceneW, sceneH) ?: return null
    val sx = (touchX - fit.offsetX) / fit.scale
    val sy = (touchY - fit.offsetY) / fit.scale
    if (sx < 0f || sy < 0f || sx >= sceneW.toFloat() || sy >= sceneH.toFloat()) return null
    return sx.toInt() to sy.toInt()
}

const val MHEG_MAX_BITMAP_DIM = 2048
const val MHEG_MAX_BITMAP_PIXELS = 2_073_600L // 1920x1080
const val MHEG_MAX_FRAME_BYTES = 24L * 1024L * 1024L
const val MHEG_MAX_CACHE_BYTES = 24L * 1024L * 1024L
const val MHEG_MAX_CACHE_ENTRIES = 64

/** Estimated ARGB_8888 decoded byte size, or null when dimensions exceed safety limits. */
fun mhegBitmapDecodeBytes(width: Int, height: Int): Long? {
    if (width !in 1..MHEG_MAX_BITMAP_DIM || height !in 1..MHEG_MAX_BITMAP_DIM) return null
    val pixels = width.toLong() * height.toLong()
    if (pixels > MHEG_MAX_BITMAP_PIXELS) return null
    return pixels * 4L
}
