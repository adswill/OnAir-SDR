// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.webkit.WebResourceRequest
import android.webkit.WebResourceResponse
import android.webkit.WebSettings
import android.webkit.WebView
import android.webkit.WebViewClient
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Box
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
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
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.PanelButton
import io.github.adswill.onair.R
import io.github.adswill.onair.SectionLabel
import io.github.adswill.onair.engine.DrmWebsite
import io.github.adswill.onair.ui.ReceiverViewModel
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.withContext

private const val POLL_MS = 2000L
private const val ORIGIN = "https://" + DrmWebsite.HOST
private val headers = mapOf(
    "Cache-Control" to "no-store",
    "X-Content-Type-Options" to "nosniff",
    "Content-Security-Policy" to "default-src 'none'; img-src $ORIGIN; style-src $ORIGIN 'unsafe-inline'; " +
        "base-uri 'none'; form-action 'none'; frame-ancestors 'none'; sandbox",
)

// Never delegate a missing resource to the network. Only a user tap may change the main page.
private class BroadcastClient(@Volatile var site: DrmWebsite) : WebViewClient() {
    override fun shouldInterceptRequest(view: WebView, request: WebResourceRequest): WebResourceResponse {
        val file = site.resource(request.url.toString())
        if (file == null || request.method != "GET" || request.isForMainFrame && file.mime != "text/html") {
            return WebResourceResponse("text/plain", "utf-8", 404, "Not received", headers, null)
        }
        return WebResourceResponse(file.mime, file.encoding, 200, "OK", headers, file.bytes.inputStream())
    }

    override fun shouldOverrideUrlLoading(view: WebView, request: WebResourceRequest): Boolean =
        !request.isForMainFrame || !request.hasGesture() || request.method != "GET" ||
            site.resource(request.url.toString())?.mime != "text/html"
}

@Composable
internal fun BroadcastWebsite(vm: ReceiverViewModel) {
    var snapshot by remember(vm) { mutableStateOf<DrmWebsite?>(null) }
    var open by remember(vm) { mutableStateOf(false) }
    LaunchedEffect(vm) {
        while (true) {
            snapshot = vm.drmWebsite(snapshot)
            val s = snapshot
            if (s == null || (s.home == null && s.images.isEmpty())) open = false
            delay(POLL_MS)
        }
    }
    val site = snapshot ?: return
    Spacer(Modifier.height(12.dp))
    SectionLabel(stringResource(R.string.drm_bws))
    val status = if (site.expected > 0) stringResource(R.string.drm_epg_progress, site.received, site.expected)
        else stringResource(R.string.drm_bws_files, site.received)
    Text(status, color = LocalPalette.current.text)
    val home = site.home
    val canOpen = home != null || site.images.isNotEmpty()
    PanelButton(stringResource(if (!canOpen) R.string.drm_bws_waiting else R.string.drm_bws_open),
        enabled = canOpen) { open = true }
    if (open && canOpen) WebsiteDialog(site, home) { open = false }
}

private fun decodeWebsiteImage(bytes: ByteArray): Bitmap? {
    val opts = BitmapFactory.Options().apply { inJustDecodeBounds = true }
    BitmapFactory.decodeByteArray(bytes, 0, bytes.size, opts)
    val w = opts.outWidth
    val h = opts.outHeight
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096) return null
    var sample = 1
    while (w / sample > 1280 || h / sample > 1280) sample *= 2
    val decOpts = BitmapFactory.Options().apply {
        inSampleSize = sample
        inPreferredConfig = Bitmap.Config.ARGB_8888
    }
    return BitmapFactory.decodeByteArray(bytes, 0, bytes.size, decOpts)
}

@Composable
private fun WebsiteDialog(site: DrmWebsite, home: String?, close: () -> Unit) {
    val client = remember { BroadcastClient(site) }
    var browser by remember { mutableStateOf<WebView?>(null) }
    var selectedImage by remember { mutableStateOf<String?>(if (home == null) site.images.firstOrNull() else null) }
    val selectedImageBytes = selectedImage?.let { site.imageBytes(it) }
    var imageBitmap by remember { mutableStateOf<Bitmap?>(null) }
    LaunchedEffect(selectedImage, selectedImageBytes) {
        imageBitmap = if (selectedImageBytes == null) null
        else withContext(Dispatchers.Default) { decodeWebsiteImage(selectedImageBytes) }
    }
    Dialog(onDismissRequest = close, properties = DialogProperties(usePlatformDefaultWidth = false)) {
        Column(Modifier.fillMaxSize().background(LocalPalette.current.panel)) {
            Row(Modifier.padding(6.dp).horizontalScroll(rememberScrollState())) {
                PanelButton(stringResource(R.string.drm_back)) {
                    if (selectedImage != null && home != null) selectedImage = null
                    else browser?.let { if (it.canGoBack()) it.goBack() else close() } ?: close()
                }
                if (home != null) {
                    PanelButton(stringResource(R.string.drm_bws_home)) {
                        selectedImage = null
                        browser?.loadUrl(DrmWebsite.url(home))
                    }
                }
                for (name in site.images) {
                    val label = name.substringAfterLast('/')
                    PanelButton(label) { selectedImage = name }
                }
                PanelButton(stringResource(R.string.drm_bws_close), onClick = close)
            }
            Box(Modifier.fillMaxSize()) {
                // Keep the WebView mounted while overlaying a local image so page, scroll position, and history survive.
                if (home != null) {
                    AndroidView(
                        modifier = Modifier.fillMaxSize(),
                        factory = { context ->
                            WebView(context).apply {
                                settings.apply {
                                    javaScriptEnabled = false
                                    allowFileAccess = false
                                    allowContentAccess = false
                                    blockNetworkLoads = true
                                    cacheMode = WebSettings.LOAD_NO_CACHE
                                    setSupportMultipleWindows(false)
                                }
                                webViewClient = client
                                setDownloadListener { _, _, _, _, _ -> }
                                browser = this
                                loadUrl(DrmWebsite.url(home))
                            }
                        },
                        update = {
                            if (client.site !== site) {
                                client.site = site
                                if (it.url?.let(site::resource) != null) it.reload() else it.loadUrl(DrmWebsite.url(home))
                            }
                        },
                        onRelease = { browser = null; it.destroy() },
                    )
                }
                if (selectedImage != null) {
                    Box(
                        Modifier.fillMaxSize()
                            .background(LocalPalette.current.panel)
                            .pointerInput(Unit) {
                                awaitPointerEventScope {
                                    while (true) {
                                        awaitPointerEvent().changes.forEach { it.consume() }
                                    }
                                }
                            }
                            .padding(12.dp),
                        contentAlignment = Alignment.Center,
                    ) {
                        val bmp = imageBitmap
                        if (bmp != null) {
                            Image(
                                bitmap = bmp.asImageBitmap(),
                                contentDescription = selectedImage,
                                modifier = Modifier.fillMaxSize(),
                                contentScale = ContentScale.Fit,
                            )
                        } else {
                            Text(selectedImage.orEmpty(), color = LocalPalette.current.text)
                        }
                    }
                }
            }
        }
    }
}
