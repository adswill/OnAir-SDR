// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair

import java.io.File
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Test

/** Keeps the "less on a phone" notes honest: they must not deny what the panels do (X2-1). */
class ModeNotesTest {
    private fun res(name: String): String =
        listOf(File("src/main/res/$name"), File("app/src/main/res/$name")).first { it.isFile }.readText()

    @Test fun tvModesCarryNoNoteBecauseThePicturePlays() {
        val tv = Modes.all.filter { !it.removed && it.group == 0 && it.subId == null }
        assertFalse(tv.isEmpty())
        for (m in tv) assertEquals("family ${m.family}", 0, m.note)
    }

    @Test fun noModeUsesTheRetiredPictureNote() {
        assertNull(ModeNotes.text(2))
        assertEquals(emptyList<Int>(), Modes.all.filter { it.note == 2 }.map { it.index })
    }

    @Test fun noteTextsDoNotDenyCodecImportOrVideo() {
        for (file in listOf("values/strings.xml", "values-zh/strings.xml")) {
            val t = res(file)
            assertFalse(file, t.contains("mode_note_picture"))
            val notes = Regex("""<string name="mode_note_(?:sound|voice|image)">(.*?)</string>""").findAll(t).map { it.groupValues[1] }.toList()
            assertEquals(3, notes.size)
            for (n in notes) for (bad in listOf("cannot load", "not in this build", "暂时无法加载", "不含视频解码器"))
                assertFalse("$file: $n", n.contains(bad))
        }
    }
}
