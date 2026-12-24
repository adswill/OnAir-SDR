// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.tv

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class MhegModelTest {
    @Test fun parseFrameAndChineseText() {
        val json = """{"running":true,"scene":"s/100.m","w":720,"h":576,"files":42,"events":140,"links":17,"unsupported":0,"focus":5,"fx":10,"fy":20,"fw":100,"fh":40,"ops":[
            {"k":0,"obj":1,"x":0,"y":0,"w":720,"h":576,"fill":255,"line":4294967295,"lw":2},
            {"k":2,"obj":100,"x":453,"y":75,"w":250,"h":500,"key":"100:/s/png/100a.png:123","missing":false},
            {"k":1,"obj":301,"x":470,"y":198,"w":196,"h":50,"bg":0,"fg":4294967295,"fs":24,"hj":3,"vj":3,"wrap":true,"missing":false,"text":"滙豐控股"}
        ]}"""
        val f = MhegFrame.parse(json)
        assertTrue(f.running)
        assertEquals("s/100.m", f.scene)
        assertEquals(720, f.width)
        assertEquals(576, f.height)
        assertEquals(42, f.files)
        assertEquals(140L, f.events)
        assertEquals(17L, f.links)
        assertEquals(5, f.focus)
        assertEquals(3, f.ops.size)
        assertEquals(MhegOpKind.RECT, f.ops[0].kind)
        assertEquals(2, f.ops[0].lineWidth)
        assertEquals(MhegOpKind.BITMAP, f.ops[1].kind)
        assertEquals("100:/s/png/100a.png:123", f.ops[1].bitmapKey)
        assertEquals(MhegOpKind.TEXT, f.ops[2].kind)
        assertEquals("滙豐控股", f.ops[2].text)
        assertTrue(f.ops[2].wrap)
        assertEquals(3, f.ops[2].hJust)
        assertEquals(3, f.ops[2].vJust)
    }

    @Test fun parseMalformedOrEmptyReturnsStoppedFrame() {
        assertFalse(MhegFrame.parse("").running)
        assertFalse(MhegFrame.parse("{bad json").running)
        assertTrue(MhegFrame.parse("{bad json").ops.isEmpty())
    }

    @Test fun visibleOpsSkipsZeroSizedHiddenBuffers() {
        val f = MhegFrame(
            running = true,
            ops = listOf(
                MhegDrawOp(MhegOpKind.TEXT, 101, 0, 0, 0, 0, text = "@F1|長和|73.6"),
                MhegDrawOp(MhegOpKind.TEXT, 103, 540, 250, 100, 30, text = "168.2"),
                MhegDrawOp(MhegOpKind.BITMAP, 100, 0, 0, 140, 0),
            ),
        )
        val vis = mhegVisibleOps(f)
        assertEquals(listOf(103), vis.map { it.obj })
    }

    @Test fun rgbaToArgbPreservesChannelsAndAlpha() {
        assertEquals(0xFF112233.toInt(), mhegRgbaToArgb(0x112233FFL))
        assertEquals(0x80FFFFFF.toInt(), mhegRgbaToArgb(0xFFFFFF80L))
        assertEquals(0x00112233, mhegRgbaToArgb(0x11223300L))
        assertEquals(0xFF000000.toInt(), mhegRgbaToArgb(0x000000FFL))
    }

    @Test fun nativeBitmapRectKeepsIntrinsicSizeAndClipsToBox() {
        val unscaled = mhegNativeBitmapRect(453, 75, 300, 500, 234, 488)
        assertEquals(453f, unscaled.left, 0.01f)
        assertEquals(75f, unscaled.top, 0.01f)
        assertEquals(687f, unscaled.right, 0.01f)
        assertEquals(563f, unscaled.bottom, 0.01f)

        val clipped = mhegNativeBitmapRect(10, 20, 100, 80, 200, 160)
        assertEquals(110f, clipped.right, 0.01f)
        assertEquals(100f, clipped.bottom, 0.01f)
    }

    @Test fun touchToSceneHandlesLetterboxingAndRejectsOutside() {
        // 720x576 (5:4) fitted inside 1000x576 => scale 1.0, offsetX = 140, offsetY = 0
        assertNull(mhegTouchToScene(100f, 100f, 1000f, 576f, 720, 576))
        assertNull(mhegTouchToScene(865f, 100f, 1000f, 576f, 720, 576))
        val p = mhegTouchToScene(240f, 50f, 1000f, 576f, 720, 576)
        assertNotNull(p)
        assertEquals(100 to 50, p)

        // 720x576 inside 360x288 => scale 0.5, offset 0
        val p2 = mhegTouchToScene(180f, 144f, 360f, 288f, 720, 576)
        assertEquals(360 to 288, p2)
    }

    @Test fun bitmapDecodeBytesEnforcesDimensionAndPixelLimits() {
        assertEquals(720L * 576L * 4L, mhegBitmapDecodeBytes(720, 576))
        assertEquals(1920L * 1080L * 4L, mhegBitmapDecodeBytes(1920, 1080))
        assertNull(mhegBitmapDecodeBytes(0, 100))
        assertNull(mhegBitmapDecodeBytes(100, -1))
        assertNull(mhegBitmapDecodeBytes(2049, 100))
        assertNull(mhegBitmapDecodeBytes(100, 2049))
        assertNull(mhegBitmapDecodeBytes(2048, 2048))
    }
}
