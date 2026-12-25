// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.engine

import java.net.URI
import java.net.URISyntaxException
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.charset.CharacterCodingException
import java.nio.charset.Charset
import java.nio.charset.CodingErrorAction
import java.nio.charset.IllegalCharsetNameException

/** A snapshot of one MOT carousel. File names are paths within this snapshot only. */
class DrmWebsite private constructor(
    val revision: Long,
    val expected: Int,
    val received: Int,
    private val files: Map<String, ByteArray>,
) {
    class Resource(val mime: String, val encoding: String?, val bytes: ByteArray)

    val home = files.keys.filter { mime(it) == "text/html" }
        .minWithOrNull(compareBy({ !it.equals("index.html", true) }, { !it.equals("index.htm", true) }, { it }))

    val images: List<String> = files.keys.filter { mime(it)?.startsWith("image/") == true }.sorted()

    fun imageBytes(name: String): ByteArray? =
        if (mime(name)?.startsWith("image/") == true) files[name] else null

    fun resource(url: String): Resource? {
        val uri = try {
            URI(url)
        } catch (_: URISyntaxException) {
            return null
        }
        if (uri.scheme != "https" || uri.rawAuthority != HOST) return null
        val name = uri.path.removePrefix("/")
        val bytes = files[name] ?: return null
        return mime(name)?.let { Resource(it, encoding(it, bytes), bytes) }
    }

    companion object {
        const val HOST = "drm.invalid"
        private const val MAX_FILES = 96
        private const val MAX_NAME = 512
        private const val MAX_OBJECT = 1 shl 20
        private const val MAX_SNAPSHOT = (4 shl 20) + MAX_FILES * (MAX_NAME + 8) + 16
        private val CSS_CHARSET = Regex("""@charset\s+"([A-Za-z0-9._-]+)"""", RegexOption.IGNORE_CASE)
        private val HTML_CHARSET = Regex("""<meta\b[^>]*\bcharset\s*=\s*["']?\s*([A-Za-z0-9._-]+)""", RegexOption.IGNORE_CASE)

        fun url(name: String): String = URI("https", HOST, "/$name", null).toASCIIString()

        private fun mime(name: String) = when (name.substringAfterLast('.', "").lowercase()) {
            "html", "htm" -> "text/html"
            "css" -> "text/css"
            "png" -> "image/png"
            "jpg", "jpeg" -> "image/jpeg"
            "gif" -> "image/gif"
            "webp" -> "image/webp"
            else -> null
        }

        private fun isSupportedCharset(name: String): Boolean = try {
            Charset.isSupported(name)
        } catch (_: IllegalCharsetNameException) {
            false
        }

        private fun encoding(mime: String, bytes: ByteArray): String? {
            if (mime != "text/html" && mime != "text/css") return null
            if (bytes.size >= 3 && bytes[0] == 0xEF.toByte() && bytes[1] == 0xBB.toByte() && bytes[2] == 0xBF.toByte()) {
                return "utf-8"
            }
            if (bytes.size >= 2) {
                if (bytes[0] == 0xFF.toByte() && bytes[1] == 0xFE.toByte()) return "utf-16le"
                if (bytes[0] == 0xFE.toByte() && bytes[1] == 0xFF.toByte()) return "utf-16be"
            }
            val head = String(bytes, 0, minOf(bytes.size, 1024), Charsets.ISO_8859_1)
            val pattern = if (mime == "text/css") CSS_CHARSET else HTML_CHARSET
            val declared = pattern.find(head)?.groupValues?.get(1)
            if (declared != null && isSupportedCharset(declared)) return declared.lowercase()
            return try {
                Charsets.UTF_8.newDecoder()
                    .onMalformedInput(CodingErrorAction.REPORT)
                    .onUnmappableCharacter(CodingErrorAction.REPORT)
                    .decode(ByteBuffer.wrap(bytes))
                "utf-8"
            } catch (_: CharacterCodingException) {
                "windows-1252"
            }
        }

        private fun valid(name: String) = name.none { it.isISOControl() || it in "\\:?#%" } &&
            name.split('/').none { it.isEmpty() || it == "." || it == ".." }

        private fun readFile(input: ByteBuffer, files: MutableMap<String, ByteArray>): Boolean {
            if (input.remaining() < 2 * Int.SIZE_BYTES) return false
            val n = input.int
            val size = input.int
            if (n !in 1..MAX_NAME || size !in 1..MAX_OBJECT || n + size > input.remaining()) return false
            val name = ByteArray(n).also { input.get(it) }.toString(Charsets.UTF_8)
            if (valid(name) && mime(name) != null) {
                files[name] = ByteArray(size).also { input.get(it) }
            } else {
                input.position(input.position() + size)
            }
            return true
        }

        fun parse(bytes: ByteArray, previous: DrmWebsite?): DrmWebsite? {
            if (bytes.size !in Long.SIZE_BYTES..MAX_SNAPSHOT) return null
            val input = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN)
            val revision = input.long
            if (!input.hasRemaining()) return previous?.takeIf { it.revision == revision }
            if (input.remaining() < 2 * Int.SIZE_BYTES) return null
            val expected = input.int
            val count = input.int
            if (expected < 0 || count !in 0..MAX_FILES) return null
            val files = mutableMapOf<String, ByteArray>()
            repeat(count) { if (!readFile(input, files)) return null }
            return if (input.hasRemaining()) null else DrmWebsite(revision, expected, count, files)
        }
    }
}
