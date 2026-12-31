# ADALM-Pluto on Android: USB OTG and USB Ethernet (ECM)

OnAir for Android can receive from an ADALM-Pluto (AD936x) directly over USB OTG. This is the path OnAir uses: the app
claims the board's USB IIO interface, configures it with the IIO text protocol and reads IQ over the bulk endpoint. No
root access, no libiio, no USB Ethernet mode and no IP address are needed.

The first version of this driver, by its contributor Chang Yuhao, was verified on a Redmi K70E with an ADALM-Pluto Rev.B and
with a PlutoSDR Nano in AD9364 mode (70 MHz - 6 GHz). The driver has been changed a lot since (16-bit samples, start, stop,
gain, error messages) and **the present version is still to be confirmed on a board**.

This page also summarizes the alternative USB Ethernet (ECM) setup from the community tutorial for apps that talk to
the Pluto over TCP/IP, for example SDR++ for Android or `iio_info` on a computer.

## Which connection do I need?

| Path | Used by | Pluto configuration | Status |
| --- | --- | --- | --- |
| Direct USB OTG (USB IIO) | OnAir for Android | none; stock IIO-over-USB firmware (AD9364 mode optional, see below) | implemented, receive only; the contributor's first version was verified on a Redmi K70E with an ADALM-Pluto Rev.B and a PlutoSDR Nano, the present one is still to be confirmed on a board |
| USB Ethernet (ECM) | IP-based apps (SDR++ for Android, libiio clients) | `usb_ethernet_mode=ecm`, optionally a static `ipaddr` | not used by OnAir; setup summarized below, not verified on the test phone |

## 1. Direct USB OTG (recommended for OnAir)

### What you need

- A USB-C OTG adapter and a USB data cable (charge-only cables do not carry data).
- The phone is the USB host; connect the cable to the Pluto's USB data port.
- If the phone has an OTG switch in its settings, turn it on.
- An ADALM-Pluto or PlutoSDR Nano running firmware with the stock IIO USB interface (v0.30 or newer; v0.39 was tested with the first version).
  The app reads the tuning range, sample-rate range and gain range from the board when reception starts.

### Steps

1. Install the Android APK (arm64-v8a, Android 9 or newer).
2. Connect the Pluto to the phone through the OTG adapter. Android asks which app should open the device: allow
   OnAir and, if you want, tick "Always open for this device".
3. Open the Radio tab, select the ADALM-Pluto entry (USB ID `0456:b673`) and grant the USB permission.
4. Open the Mode tab, choose a mode (for example FM broadcast), then press Start.

The app drives the USB IIO interface directly and pushes the IQ stream into the core's `pluto-push` source, so the
same decoders run as with any other source. The board's 12-bit samples are passed on as 16-bit I/Q without loss. The path is **receive only**: there is no transmit support.

### AD9363 -> AD9364 mode (70 MHz - 6 GHz)

When reception starts, the app reads `out_altvoltage0_frequency_available` from the board and tunes only within the range
the board reports. Until then the radio list shows the range of the stock AD9363, 325 MHz - 3.8 GHz, which is also what
a Pluto in its stock mode reports. A PlutoSDR Nano (AD9363) can be switched to AD9364 mode; the board then reports 70 MHz - 6 GHz
and the app tunes the full range with no other change.

The switch is made on the Pluto (serial console or SSH), not in OnAir:

```sh
fw_setenv attr_name compatible
fw_setenv attr_val ad9364
reboot
```

To go back to the stock AD9363 mode:

```sh
fw_setenv attr_name
fw_setenv attr_val
reboot
```

Notes:

- OnAir never changes the Pluto's firmware or environment; it only uses the range the board reports.
- Check the result in the start-up log: with the board in AD9364 mode the app logs `tunes 70 MHz to 6.00 GHz, ...`.
  `iio_info` on a computer shows the same range in its `frequency_available` line.
- AD9364 mode is an unlocked mode of the AD9363. Analog Devices specifies the AD9363 for 325 MHz - 3.8 GHz, so RF
  performance over the wider 70 MHz - 6 GHz range is not guaranteed by its datasheet.

### Limits

- Receive only.
- Up to 6 Msps: at 16 bits for I and for Q, that is about what the board's USB 2 link carries. With the sample rate on
  automatic, every mode that works at 6 Msps or less runs at 6 Msps at most (ISDB-T at 6, DAB and FM below). A mode that
  needs more (DVB-T/T2, ATSC, ATSC 3.0) keeps its own rate of 8 to 10 Msps, so samples are lost and it may not decode.
- With AGC on, the board regulates the gain itself and the slider shows the gain it holds, read once a second. When you turn
  AGC off, the board stays at the gain shown.
- Tuning range: the range the board reports. It is 325 MHz - 3.8 GHz in the stock AD9363 mode, so FM broadcast, air band
  and DAB need the AD9364 mode (see above) or a converter.
- One Pluto at a time (the app runs one receiver session).
- The board is powered from the phone's USB port. If the Pluto resets or disconnects when a session starts, the OTG
  port cannot supply enough current: use a powered USB hub or an OTG Y-cable with external power.

### What the messages mean

- **The PlutoSDR cannot tune to the frequency you chose: this board covers ... MHz.** The frequency is outside the range
  the board reported. During reception the app goes back to the frequency it was receiving. If it was the first
  frequency, reception does not start: choose one inside the range and press Start. With a converter set, the range is
  that of the board, not of the frequency shown.
- **Only ... of ... million samples per second arrive from the PlutoSDR over USB.** Samples are lost on the way, so
  decoders see gaps. Choose a lower sample rate, or try another cable or adapter.
- **The PlutoSDR stopped: ...** Reception ended because the board or the USB connection failed; the text after the colon
  is the driver's reason. Check the cable and the power, then press Start.
- **The PlutoSDR sent no signal.** The board was opened but no samples came. The log has the details.

### Troubleshooting

- **The Pluto is not listed.** Check the OTG adapter and the cable (try another data cable), make sure OTG is enabled,
  and confirm the board's power LED is on. A powered hub is the quickest test if the board browns out.
- **Permission denied.** Unplug and reconnect, then accept the Android dialog. "Always open" is remembered per device
  and is forgotten when the app is reinstalled.
- **The board disconnects during start or after a few seconds.** Power: use a powered hub or a Y-cable.
- **The app only tunes 325 MHz - 3.8 GHz.** The board is reporting its stock AD9363 range. Enable AD9364 mode
  on the Pluto if the board supports it (see above).
- **No signal or no audio.** Check the antenna on RX, the selected mode and frequency, and the gain/AGC setting. Start
  with hardware AGC or a moderate manual gain.

### What was verified

All of this was done by the contributor with the first version of the driver. The present version has only been checked
without a board (unit tests of its logic); reception, retuning, gain, AGC, stop and restart are still to be confirmed on one.

Phone: Redmi K70E (`2311DRK48C`), Android 17 (API 37), HyperOS `V816`, not rooted.

| Radio | Firmware / mode | Tuning range | Verified |
| --- | --- | --- | --- |
| ADALM-Pluto Rev.B (Z7010-AD9364) | `v0.39-dirty`, stock IIO over USB | 70 MHz - 6 GHz (AD9364) | USB enumeration and permission, IIO start-up, 2.0 and 2.4 Msps continuous streaming, retuning from 162 MHz to 99.002706 MHz, FM demodulator lock (SNR about 24-26 dB), clean FM audio at 99.0 MHz, stop and restart, manual gain and AGC |
| PlutoSDR Nano (AD9363) | AD9364 mode enabled (`attr_name=compatible`, `attr_val=ad9364`) | 70 MHz - 6 GHz (read from the board) | USB OTG start-up, the 70 MHz - 6 GHz range reported by the board and shown by the app, reception |

- Not verified with either version: the ECM path below on this phone, Pluto boards other than the Rev.B and the Nano, sample rates above
  the tested range, transmit (not supported).

## 2. USB Ethernet (ECM): for IP-based apps

Some Android SDR apps do not talk to the Pluto's USB IIO interface; they reach it over TCP/IP through libiio (for
example SDR++ for Android, whose Android build includes the PlutoSDR source). Android phones usually do not use the
Pluto's default RNDIS USB network adapter. Switching the Pluto to CDC-ECM makes it appear as a USB Ethernet adapter
that Android can use. The steps below summarize Daniel Estevez's tutorial "Connecting the Pluto SDR to an Android
phone" and Analog Devices' note on changing the USB Ethernet compatibility mode.

These commands run on the Pluto (serial console or SSH), not on the phone.

1. Back up the current environment and keep the output:

   ```sh
   fw_printenv
   ```

2. Switch the USB network function to ECM and reboot:

   ```sh
   fw_setenv usb_ethernet_mode ecm
   reboot
   ```

   The board keeps its current IP address; the factory default is `192.168.2.1`.

3. Connect the Pluto's USB data port to the phone through the OTG adapter and wait for USB networking to come up.

4. Open `http://192.168.2.1/` in the phone's browser. If the Pluto information page appears, the phone and the board
   can reach each other.

5. In the IP-based app choose the PlutoSDR source and the address `192.168.2.1`. SDR++ for Android ships a fixed
   entry named "Default (192.168.2.1)"; its IP address cannot be edited in the app.

6. If the page does not open, use the phone's Ethernet tethering path:
   - On the phone, search Settings for "Ethernet tethering" and enable it for the connected USB device.
   - Look at the IPv4 address and subnet the phone assigned to that Ethernet interface.
   - Set the Pluto to a free address in that subnet and reboot. For example, only if the phone's interface is
     `192.168.89.0/24` and `.1` is free:

     ```sh
     fw_setenv ipaddr 192.168.89.1
     reboot
     ```

   - With a custom address the app must be able to discover the board or accept a custom IIO address of the form
     `ip:192.168.89.1`.

7. To go back to the default USB network mode for a desktop computer:

   ```sh
   fw_setenv usb_ethernet_mode rndis
   reboot
   ```

Notes:

- `192.168.89.1` in the tutorial is an example for that phone's tethering subnet. Always check the subnet the phone
  actually uses; an address outside it will not be reachable.
- After switching to ECM, Windows may no longer recognize the Pluto's USB network adapter; restore `rndis` as above.
- OnAir talks to the USB IIO interface, not to the USB network adapter, so these settings are not required for OnAir.
  The ECM path was not part of the first version's verification on the Redmi K70E.
- The original tutorial used an unrooted Xiaomi Mi 11 Lite. USB Ethernet behavior depends on the phone's ROM and
  Android version, so test it on your device.

## References

- Daniel Estevez, "Connecting the Pluto SDR to an Android phone":
  <https://destevez.net/2022/09/connecting-the-pluto-sdr-to-an-android-phone/>
- Analog Devices wiki, "Changing the USB Ethernet compatibility mode":
  <https://wiki.analog.com/university/tools/pluto/users/customizing#changing_the_usb_ethernet_compatibility_mode>
- SDR++ for Android build configuration:
  <https://github.com/AlexandreRouma/SDRPlusPlus/blob/master/android/app/build.gradle>
- SDR++ PlutoSDR source:
  <https://github.com/AlexandreRouma/SDRPlusPlus/blob/master/source_modules/plutosdr_source/src/main.cpp>
- PlutoSDR USB-IIO driver: Mayhem Mobile, <https://github.com/RocketGod-git/mayhem-mobile> (GPL-3.0);
  bench-tested copy in SDR Pro, <https://github.com/chang2005/SDRPro> (GPL-3.0). OnAir's files are `PlutoSdr.kt` and
  `PlutoLogic.kt` in `usb/pluto`.
