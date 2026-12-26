// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.engine

import java.nio.ByteBuffer
import java.nio.ByteOrder

/** DAB uses the same SPI programme records and RGBA slide format as DRM. */
class DabMedia(val guide: DrmEpg?, val logo: ByteArray, val slide: ByteArray)

data class DrmProgramme(val start: Long, val duration: Int, val title: String, val description: String)

data class DrmEpg(
    val serviceName: String,
    val received: Int,
    val expected: Int,
    val programmes: List<DrmProgramme>,
    val logoHash: Long,
    val logo: ByteArray,
) {
    fun nowNext(now: Long): Pair<DrmProgramme?, DrmProgramme?> {
        val nextIndex = programmes.indexOfFirst { it.start > now }.let { if (it < 0) programmes.size else it }
        val next = programmes.getOrNull(nextIndex)
        val current = programmes.getOrNull(nextIndex - 1)?.takeIf {
            if (it.duration == 0) next != null else now - it.start < it.duration
        }
        return current to next
    }

    companion object {
        /** The bounded little-endian snapshot produced by nativeDrmEpg. */
        fun parse(bytes: ByteArray): DrmEpg? {
            if (bytes.size < 20) return null
            val input = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN)
            fun u16() = input.short.toInt() and 0xffff
            fun text(): String? {
                if (input.remaining() < 2) return null
                val size = u16()
                if (size > 4096 || size > input.remaining()) return null
                return ByteArray(size).also { input.get(it) }.toString(Charsets.UTF_8)
            }
            val logoHash = input.long
            val logoSize = input.int
            val received = u16()
            val expected = u16()
            val count = u16()
            if (logoSize !in 0 until (2 shl 20) || count > 128 || received > expected) return null
            val station = text() ?: return null
            val programmes = ArrayList<DrmProgramme>(count)
            repeat(count) {
                if (input.remaining() < 12) return null
                val start = input.long
                val duration = input.int
                if (start !in -62_135_596_800L..253_402_300_799L || duration < 0) return null
                val title = text() ?: return null
                val description = text() ?: return null
                programmes.add(DrmProgramme(start, duration, title, description))
            }
            if (input.remaining() != logoSize) return null
            val logo = ByteArray(logoSize).also { input.get(it) }
            return DrmEpg(station, received, expected, programmes, logoHash, logo)
        }
    }
}
