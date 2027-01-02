// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair

import java.io.File
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** A Compose Canvas draws past its own edge unless it is clipped: every map must be, or its tiles and lines cover the page round it (#991, #1170). */
class MapClipTest {
    private fun src(name: String): String {
        val path = "src/main/java/io/github/adswill/onair/$name"
        return listOf(File(path), File("app/$path")).first { it.isFile }.readText()
    }

    @Test fun everyMapCanvasIsClipped() {
        for (file in listOf("AircraftMap.kt", "ui/panels/walkdf/WalkDrawing.kt")) {
            val canvases = Regex("""\bCanvas\((?:M|m)odifier.*""").findAll(src(file)).map { it.value }.toList()
            assertTrue(file, canvases.isNotEmpty())
            assertEquals(file, emptyList<String>(), canvases.filter { "clipToBounds()" !in it })
        }
    }
}
