# HF utility station modes (families 370 - 375)

Receive only. Tune the dial frequency in upper sideband; the tones are found anywhere in the channel. Any input rate from 8 ksps.

| Mode | Signal | Shown | Source file |
|---|---|---|---|
| XPA | 20-tone MFSK, 10 or 20 Bd | five-figure groups, markers | core/src/x40/x40_numbers.cpp |
| XPA2 | 16-tone MFSK, 7.8125 Bd | five-figure groups | core/src/x40/x40_numbers.cpp |
| CROWD36 | 34-tone MFSK, 40 Bd | characters, nothing deciphered | core/src/x40/x40_crowd36.cpp |
| FSK200/500 (F01) | 200 Bd, 500 Hz shift, ITA2 figures | text lines | core/src/x40/x40_f01.cpp |
| FSK200/1000 (F06, F06a) | 200 Bd, 1000 Hz shift, 288-bit blocks | headers, blocks, files | core/src/x40/x40_f06.cpp |
| GW FSK | 100 Bd, 200 Hz shift bursts | markers, packets, positions, ACKs | core/src/x40/x40_gw.cpp |

The tests in tests/x40 use generated signals only; none of these decoders has been checked on an off-air recording.
