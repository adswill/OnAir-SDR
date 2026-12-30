// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.usb

import android.content.Context
import io.github.adswill.onair.R

/** Turns the USB layer's stable English messages into the language selected for the app. */
object UsbText {
    fun radioDetail(ctx: Context, radio: UsbRadio): String =
        if (radio.ready) powerWarning(ctx, radio).ifEmpty { note(ctx, radio.model.notes) }
        else message(ctx, radio.message, radio.model.name)

    fun message(ctx: Context, text: String, modelName: String = ""): String = when (text) {
        UsbRadioController.MSG_DENIED -> ctx.getString(R.string.usb_msg_denied)
        UsbRadioController.MSG_CANNOT_ASK -> ctx.getString(R.string.usb_msg_cannot_ask)
        UsbRadioController.MSG_OPEN_FAILED -> ctx.getString(R.string.usb_msg_open_failed)
        UsbRadioController.MSG_CORE_REFUSED -> ctx.getString(R.string.usb_msg_core_refused)
        UsbRadioController.MSG_NO_DRIVER.format(modelName) -> ctx.getString(R.string.usb_msg_no_driver, modelName)
        UsbRadioController.MSG_UNPLUGGED -> ctx.getString(R.string.usb_msg_unplugged)
        UsbRadioController.MSG_PORTAPACK -> ctx.getString(R.string.usb_msg_portapack)
        UsbRadioController.MSG_SWITCHING -> ctx.getString(R.string.usb_msg_switching)
        UsbRadioController.MSG_NOT_SWITCHED -> ctx.getString(R.string.usb_msg_not_switched)
        else -> text
    }

    fun powerWarning(ctx: Context, radio: UsbRadio): String {
        val currentMa = if (radio.device.maxPowerMa > radio.model.typicalMa && radio.device.maxPowerMa >= 400) radio.device.maxPowerMa
        else radio.model.typicalMa
        return when {
            currentMa >= 400 -> ctx.getString(R.string.usb_power_high, radio.model.name, currentMa)
            currentMa >= 280 -> ctx.getString(R.string.usb_power_medium, radio.model.name, currentMa)
            else -> ""
        }
    }

    fun note(ctx: Context, text: String): String = when (text) {
        "The tuner chip is only known once the radio is opened" -> ctx.getString(R.string.usb_note_tuner_unknown)
        "Low-power V4: HF through its upconverter" -> ctx.getString(R.string.usb_note_v4l)
        "R828D tuner; HF through its built-in upconverter" -> ctx.getString(R.string.usb_note_v4)
        "HF (below 24 MHz) by direct sampling on the Q branch" -> ctx.getString(R.string.usb_note_v3)
        "One or Pro: the board says which once opened" -> ctx.getString(R.string.usb_note_hackrf)
        "R2 or Mini: the firmware says which once opened" -> ctx.getString(R.string.usb_note_airspy)
        "HF 9 kHz - 31 MHz and VHF 60 - 260 MHz" -> ctx.getString(R.string.usb_note_airspyhf)
        "Uses IIO over USB. Reads the board's AD9363 tuning and gain range once opened" -> ctx.getString(R.string.usb_note_pluto)
        "OnAir SDR's own driver, untested on hardware: please report whether it works (issue #503)" -> ctx.getString(R.string.usb_note_mirics_untested)
        "MSi2500 + MSi001 TV stick; OnAir SDR's own driver, untested on hardware" -> ctx.getString(R.string.usb_note_mirics_tv)
        else -> text
    }
}
