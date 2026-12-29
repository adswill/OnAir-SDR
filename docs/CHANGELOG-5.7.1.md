# OnAir 5.7.1

OnAir 5.7.1 is an Android update on top of 5.7. It adds direct ADALM-Pluto reception over USB OTG, completes the
Simplified and Traditional Chinese interface (including the mode catalog), and fixes the PlutoSDR FM audio and the
audio-focus problem found on phones.

## New

- **ADALM-Pluto over USB OTG (receive only).** OnAir drives the Pluto's USB IIO interface directly: it reads the
  tuning, sample-rate and gain ranges from the board, configures it with the IIO text protocol and streams IQ over
  the bulk endpoint into the core's `pluto-push` source. No root, libiio, vendor library or USB Ethernet (ECM) mode
  is needed. The board is listed on the Radio tab under USB ID `0456:b673`. Up to 6 Msps continuously (bursts above
  it); no transmit path. The tuning range is read from the board at start-up; a PlutoSDR Nano in AD9364 mode reports
  70 MHz - 6 GHz and the app tunes the full range.
- **Simplified and Traditional Chinese.** The Android interface and the complete mode catalog (groups, names,
  subtitles, descriptions and search keywords) follow the system language. `b+zh+Hans` and `b+zh+Hant` resources are
  selected by Android, with `values-zh` kept as the Simplified fallback. 520 UI strings and 496 modes per script;
  protocol, standard and model names stay in English. Search keeps the English keywords and adds the localized
  subtitle.

## Fixed

- **FM audio from a PlutoSDR.** The 8-bit USB IQ stream is unsigned offset binary with 128 as zero. The samples were
  read as signed and then had 128 subtracted, which mapped zero to -2.0 and broke the IQ phase: the spectrum still
  showed the station and the demodulator could still report lock, but the FM audio was missing or wrong. Samples are
  now converted to `uint8_t` before subtracting 128, with a C++ regression test (`test_iq_push`). On a real 99.0 MHz
  FM station the audio is clean, SNR is about 24-25 dB, the input is about -40 dBFS and the clipping warning is gone.
- **Audio pauses on phones that suspend media streams without audio focus.** The receive service now holds a media
  audio focus (`USAGE_MEDIA` / `CONTENT_TYPE_MUSIC`) for the session and releases it on stop. A temporary focus loss
  only mutes the native output and does not change the user's volume or mute setting. This fixes the periodic audio
  pauses of the receiving session; it is separate from the PlutoSDR IQ fix above.
- **Android build with MSYS2 host headers.** The host headers needed for a few USB/FFmpeg declarations are now
  searched after the NDK sysroot (`-idirafter`), so a host `iconv.h` can no longer shadow the Android one.

## Changed

- **Mode catalog generation.** `android/tools/gen_modes_zh.py` builds all three Chinese mode catalogs from
  `res/values/modes.xml` and the reviewed translation tables in `android/tools/modes_zh*.json`. Run
  `tools/gen_modes_zh.py --offline --check` after changing the mode table.
- **Documentation.** New `android/docs/PLUTOSDR.md` with the USB OTG connection guide, verified hardware (ADALM-Pluto
  Rev.B and PlutoSDR Nano), the AD9363 -> AD9364 mode for the 70 MHz - 6 GHz range, power and troubleshooting notes,
  and a summary of the alternative USB Ethernet (ECM) setup for IP-based apps (SDR++ for Android, libiio clients).
  `android/docs/USB.md`, `android/README.md` and `docs/INSTALL.md` list the PlutoSDR as a supported Android USB radio.

## Verification

- `assembleDebug` succeeds; the 222 JVM unit tests pass; the `test_iq_push` regression test was cross-compiled for
  arm64 and run on the phone, exit code 0.
- Phone: Redmi K70E (2311DRK48C), Android 17 (API 37), HyperOS V816, not rooted.
- Radios verified over USB OTG:
  - ADALM-Pluto Rev.B (Z7010-AD9364), firmware v0.39-dirty, stock IIO over USB.
  - PlutoSDR Nano (AD9363) in AD9364 mode (`attr_name=compatible`, `attr_val=ad9364`), 70 MHz - 6 GHz.
- Verified on the phone: IIO start-up, 2.0 and 2.4 Msps continuous streaming, retuning, FM demodulator lock (SNR
  about 24-26 dB), clean FM audio at 99.0 MHz, stop and restart, manual gain and AGC. The UI switches between
  Simplified and Traditional Chinese with the system or app language. The published APK
  (`5.7.1-debug`, version code 5070199) was installed over the previous build and launched on the phone.
- Verified on the PlutoSDR Nano: USB OTG start-up and reception; the board reports 70 MHz - 6 GHz
  (`out_altvoltage0_frequency_available`), which the app reads at start-up and allows in the tuning dial.
- Not verified: the USB Ethernet (ECM) path on this phone, Pluto boards other than the Rev.B and the Nano, sample rates
  above the tested range, transmit (not supported).
- `lintDebug` was not completed in the offline build environment (the AndroidTest dependency
  `androidx.collection:collection:1.4.0` was not cached). This is a verification limitation, not a code result.

## Download

- **Android APK (arm64-v8a):** [OnAir-5.7.1-android.apk](https://github.com/chang2005/OnAir-SDR/releases/download/v5.7.1/OnAir-5.7.1-android.apk)
  - Test build, debug-signed: application ID `io.github.adswill.onair.debug`, version name `5.7.1-debug`. It installs
    alongside the official OnAir app and is the build verified on the Redmi K70E.
- **All releases:** [chang2005/OnAir-SDR releases](https://github.com/chang2005/OnAir-SDR/releases)
- **Upstream base release:** [OnAir 5.7](https://github.com/adswill/OnAir-SDR/releases/tag/v5.7) -
  [OnAir-5.7-android.apk](https://github.com/adswill/OnAir-SDR/releases/download/v5.7/OnAir-5.7-android.apk)
