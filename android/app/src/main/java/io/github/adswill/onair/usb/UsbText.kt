// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.usb

import android.content.Context
import io.github.adswill.onair.R

/** Turns the USB layer's stable English messages into the language selected for the app. */
object UsbText {
    /** The picker's line under a radio: its message, else the power warning. */
    fun pickerDetail(ctx: Context, radio: UsbRadio): String =
        if (radio.message.isEmpty()) powerWarning(ctx, radio) else message(ctx, radio.message, radio.model)

    /** The source list's line under a radio: its message, else the model's notes when ready. */
    fun listDetail(ctx: Context, radio: UsbRadio): String = when {
        radio.message.isNotBlank() -> message(ctx, radio.message, radio.model)
        radio.ready -> note(ctx, radio.model.notes)
        else -> ""
    }

    fun message(ctx: Context, text: String, model: UsbCatalog.Model): String = when (text) {
        "" -> ""
        model.powerWarning -> warning(ctx, model.name, model.typicalMa)
        UsbRadioController.MSG_PORTAPACK -> ctx.getString(R.string.usb_msg_portapack)
        UsbRadioController.MSG_SWITCHING -> ctx.getString(R.string.usb_msg_switching)
        UsbRadioController.MSG_NOT_SWITCHED -> ctx.getString(R.string.usb_msg_not_switched)
        UsbRadioController.MSG_DENIED -> ctx.getString(R.string.usb_msg_denied)
        UsbRadioController.MSG_CANNOT_ASK -> ctx.getString(R.string.usb_msg_cannot_ask)
        UsbRadioController.MSG_OPEN_FAILED -> ctx.getString(R.string.usb_msg_open_failed)
        UsbRadioController.MSG_CORE_REFUSED -> ctx.getString(R.string.usb_msg_core_refused)
        UsbRadioController.MSG_NO_DRIVER.format(model.name) -> ctx.getString(R.string.usb_msg_no_driver, model.name)
        UsbRadioController.MSG_UNPLUGGED -> ctx.getString(R.string.usb_msg_unplugged)
        else -> text
    }

    /** UsbRadio.powerWarning in the app's language. */
    private fun powerWarning(ctx: Context, radio: UsbRadio): String {
        val drawn = radio.device.maxPowerMa
        return warning(ctx, radio.model.name, if (drawn > radio.model.typicalMa && drawn >= 400) drawn else radio.model.typicalMa)
    }

    private fun warning(ctx: Context, name: String, currentMa: Int): String = when {
        currentMa >= 400 -> ctx.getString(R.string.usb_power_high, name, currentMa)
        currentMa >= 280 -> ctx.getString(R.string.usb_power_medium, name, currentMa)
        else -> ""
    }

    fun note(ctx: Context, text: String): String = when (text) {
        "The tuner chip is only known once the radio is opened" -> ctx.getString(R.string.usb_note_tuner_unknown)
        "Low-power V4: HF through its upconverter" -> ctx.getString(R.string.usb_note_v4l)
        "R828D tuner; HF through its built-in upconverter" -> ctx.getString(R.string.usb_note_v4)
        "HF (below 24 MHz) by direct sampling on the Q branch" -> ctx.getString(R.string.usb_note_v3)
        "One or Pro: the board says which once opened" -> ctx.getString(R.string.usb_note_hackrf)
        "R2 or Mini: the firmware says which once opened" -> ctx.getString(R.string.usb_note_airspy)
        "HF 9 kHz - 31 MHz and VHF 60 - 260 MHz" -> ctx.getString(R.string.usb_note_airspyhf)
        "Tuning range and gain are read from the board once opened (USB IIO)" -> ctx.getString(R.string.usb_note_pluto)
        "OnAir SDR's own driver, untested on hardware: please report whether it works (issue #503)" -> ctx.getString(R.string.usb_note_mirics_untested)
        "MSi2500 + MSi001 TV stick; OnAir SDR's own driver, untested on hardware" -> ctx.getString(R.string.usb_note_mirics_tv)
        "A HackRF running its own screen: switch it to HackRF mode" -> ctx.getString(R.string.usb_note_portapack)
        "OnAir SDR's own driver, untested on hardware: please report whether it works (issue #1049)" -> ctx.getString(R.string.usb_note_mirics_rsp1a)
        else -> text
    }
}
