// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.usb

import androidx.compose.ui.semantics.Role
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import io.github.adswill.onair.R
import io.github.adswill.onair.model.RadioInfo
import java.util.Locale

/**
 * The USB device picker: the supported radios on the port, what each can do, and what to do when one is not ready (permission,
 * power, no driver in this build). Stateless: the caller passes the repository's flows (RadioRepository.usbRadios / usbInfo) and
 * the actions; the theme is the app's MaterialTheme (OnAirTheme), so it takes the OnAir look of the screen that opens it.
 *
 * Tapping a ready radio selects it; tapping one that is not ready asks Android for the permission again.
 */
@Composable
fun UsbDevicePicker(
    radios: List<UsbRadio>,
    info: Map<String, RadioInfo>,
    selectedKey: String?,
    hostSupported: Boolean,
    onSelect: (UsbRadio) -> Unit,
    onRequestPermission: (UsbRadio) -> Unit,
    onDismiss: () -> Unit,
) {
    AlertDialog(
        onDismissRequest = onDismiss,
        confirmButton = { TextButton(onClick = onDismiss) { Text(stringResource(R.string.close)) } },
        title = { Text(stringResource(R.string.source_usb)) },
        text = {
            when {
                !hostSupported -> Text(stringResource(R.string.usb_no_host))
                radios.isEmpty() -> Text(stringResource(R.string.usb_no_supported))
                else -> LazyColumn {
                    items(radios, key = { it.key }) { r ->
                        RadioRow(r, info[r.key], r.key == selectedKey) { if (r.ready) onSelect(r) else onRequestPermission(r) }
                        HorizontalDivider()
                    }
                }
            }
        },
    )
}

@Composable
private fun RadioRow(r: UsbRadio, i: RadioInfo?, selected: Boolean, onClick: () -> Unit) {
    val ctx = LocalContext.current
    Column(Modifier.fillMaxWidth().clickable(role = Role.Button, onClick = onClick).padding(vertical = 8.dp)) {
        Text((if (selected) "● " else "") + (i?.name?.takeIf { it.isNotBlank() } ?: r.label), style = MaterialTheme.typography.titleSmall)
        Text(statusText(r), style = MaterialTheme.typography.bodySmall, color = if (r.ready) MaterialTheme.colorScheme.primary else MaterialTheme.colorScheme.error)
        capsText(ctx, r, i)?.let { Text(it, style = MaterialTheme.typography.bodySmall, fontFamily = FontFamily.Monospace) }
        val warn = UsbText.radioDetail(ctx, r)
        if (warn.isNotEmpty()) { Spacer(Modifier.height(2.dp)); Text(warn, style = MaterialTheme.typography.bodySmall) }
    }
}

@Composable
private fun statusText(r: UsbRadio): String = when (r.status) {
    UsbRadioStatus.READY -> stringResource(R.string.usb_status_ready)
    UsbRadioStatus.NEEDS_PERMISSION -> stringResource(R.string.usb_status_needs_permission)
    UsbRadioStatus.ASKING -> stringResource(R.string.usb_status_asking)
    UsbRadioStatus.DENIED -> stringResource(R.string.usb_status_denied)
    UsbRadioStatus.FAILED -> stringResource(R.string.usb_status_failed)
    UsbRadioStatus.NO_DRIVER -> stringResource(R.string.usb_status_no_driver)
    UsbRadioStatus.PORTAPACK -> stringResource(R.string.usb_status_portapack)
    UsbRadioStatus.SWITCHING -> stringResource(R.string.usb_status_switching)
}

/** "24 - 1766 MHz · up to 2.4 Msps · bias tee" from the driver's report, else from the catalog. */
private fun capsText(ctx: android.content.Context, r: UsbRadio, i: RadioInfo?): String? {
    val lo = (i?.minFreqHz?.takeIf { it > 0 } ?: r.model.minFreqHz) / 1e6
    val hi = (i?.maxFreqHz?.takeIf { it > 0 } ?: r.model.maxFreqHz) / 1e6
    val rate = (i?.maxRateHz?.takeIf { it > 0 } ?: r.model.maxRateHz) / 1e6
    val bias = i?.biasTee ?: r.model.biasTee
    fun f(v: Double) = if (v >= 100) String.format(Locale.US, "%.0f", v) else String.format(Locale.US, "%.3g", v)
    val stages = i?.stages?.joinToString(" ") { "${it.name} ${f(it.minDb)}-${f(it.maxDb)}" }?.takeIf { it.isNotEmpty() }
    return listOfNotNull(
        "${f(lo)} - ${f(hi)} MHz",
        ctx.getString(R.string.usb_up_to_rate, f(rate)),
        if (bias) ctx.getString(R.string.usb_bias_tee) else null,
        stages,
    ).joinToString(" · ")
}
