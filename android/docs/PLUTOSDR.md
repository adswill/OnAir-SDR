# ADALM-Pluto on Android: USB OTG and USB Ethernet (ECM)

OnAir for Android can receive from an ADALM-Pluto (AD936x) directly over USB OTG. This is the path OnAir uses: the app
claims the board's USB IIO interface, configures it with the IIO text protocol and reads IQ over the bulk endpoint. No
root access, no libiio, no USB Ethernet mode and no IP address are needed.

This page also summarizes the alternative USB Ethernet (ECM) setup from the community tutorial for apps that talk to
the Pluto over TCP/IP, for example SDR++ for Android or `iio_info` on a computer.

## Which connection do I need?

| Path | Used by | Pluto configuration | Status |
| --- | --- | --- | --- |
| Direct USB OTG (USB IIO) | OnAir for Android | none; stock IIO-over-USB firmware | implemented, receive only, verified on a phone |
| USB Ethernet (ECM) | IP-based apps (SDR++ for Android, libiio clients) | `usb_ethernet_mode=ecm`, optionally a static `ipaddr` | not used by OnAir; setup summarized below, not verified on the test phone |

## 1. Direct USB OTG (recommended for OnAir)

### What you need

- A USB-C OTG adapter and a USB data cable (charge-only cables do not carry data).
- The phone is the USB host; connect the cable to the Pluto's USB data port.
- If the phone has an OTG switch in its settings, turn it on.
- An ADALM-Pluto running firmware with the stock IIO USB interface (v0.30 or newer; v0.39 was tested). The app reads
  the tuning range, sample-rate range and gain range from the board.

### Steps

1. Install the Android APK (arm64-v8a, Android 9 or newer).
2. Connect the Pluto to the phone through the OTG adapter. Android asks which app should open the device: allow
   OnAir and, if you want, tick "Always open for this device".
3. Open the Radio tab, select the ADALM-Pluto entry (USB ID `0456:b673`) and grant the USB permission.
4. Open the Mode tab, choose a mode (for example FM broadcast), then press Start.

The app drives the USB IIO interface directly and pushes the IQ stream into the core's `pluto-push` source, so the
same decoders run as with any other source. The path is **receive only**: there is no transmit support.

### Limits

- Receive only.
- Up to 6 Msps continuously; short bursts above that rate are possible but not guaranteed. The board's own limits are
  read at start-up.
- One Pluto at a time (the app runs one receiver session).
- The board is powered from the phone's USB port. If the Pluto resets or disconnects when a session starts, the OTG
  port cannot supply enough current: use a powered USB hub or an OTG Y-cable with external power.

### Troubleshooting

- **The Pluto is not listed.** Check the OTG adapter and the cable (try another data cable), make sure OTG is enabled,
  and confirm the board's power LED is on. A powered hub is the quickest test if the board browns out.
- **Permission denied.** Unplug and reconnect, then accept the Android dialog. "Always open" is remembered per device
  and is forgotten when the app is reinstalled.
- **The board disconnects during start or after a few seconds.** Power: use a powered hub or a Y-cable.
- **No signal or no audio.** Check the antenna on RX, the selected mode and frequency, and the gain/AGC setting. Start
  with hardware AGC or a moderate manual gain.

### What was verified

- Phone: Redmi K70E (`2311DRK48C`), Android 17 (API 37), HyperOS `V816`, not rooted.
- Radio: ADALM-Pluto Rev.B (Z7010-AD9364), firmware `v0.39-dirty`, stock IIO over USB.
- Verified: USB enumeration and permission, IIO start-up, 2.0 and 2.4 Msps continuous streaming, retuning from
  162 MHz to 99.002706 MHz, FM demodulator lock (SNR about 24-26 dB), stop and restart, manual gain and AGC.
- Not verified: the ECM path below on this phone, other Pluto revisions or firmware, sample rates above the tested
  range, transmit (not supported).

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
  The ECM path was not part of the verification on the Redmi K70E.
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
