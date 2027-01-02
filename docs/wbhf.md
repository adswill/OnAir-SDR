# Wideband HF data (MIL-STD-188-110D Appendix D)

Shortwave data modem signals 3 to 48 kHz wide, 75 bit/s to 240 kbit/s. Receive only.

**Checked only with our own test signals.** No real transmission or recording has been decoded yet. The receiver and the test signals follow the same reading
of the standard, so a mistake in it would be in both. A recording is very welcome.

## What it does

* Finds the preamble in all twelve bandwidths at once: 3, 6, 9, 12, 15, 18, 21, 24, 30, 36, 42 and 48 kHz.
* Reads every waveform: Walsh, BPSK, QPSK, 8PSK and 16 to 256QAM, all code rates and interleavers, named in the preamble.
* Follows echoes, fading, frequency and clock errors.
* Lists each message with its settings and its bytes, as text and in hex. Save the bytes to a file.

The bytes are shown as they were sent. They may be encrypted or belong to a higher protocol; nothing is decrypted.

## Tuning

There is no fixed channel. Tune to the middle of the signal, at most 75 Hz off, or choose that the frequency is the dial of an upper or lower sideband radio.
The capture must be wider than the signal.

A transmission can only be read from its beginning: the preamble carries the settings.

## What is assumed

* The length of the preamble parts above 24 kHz is not in the standard. A value that fits the others is used.
* The standard has no check sum. A block is called doubtful when the decoder had to correct too much.
* The optional mark at the end of a transmission is not looked for.
