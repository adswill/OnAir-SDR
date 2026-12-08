# Chinese railway receivers: LBJ, KLW, TDCS

All three are receive only.

| Mode | Default MHz | Content |
|---|---|---|
| LBJ | 821.2375 | train approach warnings (POCSAG numeric pages, see docs/lbj.md) |
| KLW | 866.2375 | end-of-train device commands and brake pipe pressure |
| TDCS | 457.550 | dispatch frames: train, locomotive, position, consist |

## KLW and TDCS on the air

Narrowband FM (about 2.5 kHz deviation) with FFSK audio at 1200 bit/s: 1200 Hz is a 1, 1800 Hz a 0. A burst is an
alternating preamble, the sync word 0x0DD4259F, then 26-bit words: 16 data bits and 10 check bits (generator
x^10+x^8+x^7+x^5+x^4+x^3+1). Each word carries two frame bytes; an odd length is padded with one byte. Either polarity is
accepted. Up to two bits per word are corrected; where several corrections are possible the frame checks choose, and a
frame with two valid readings is dropped.

## Frame

| Byte | Value |
|---|---|
| 0 | 0x0C |
| 1 | frame length - 2 |
| 2 | TDCS 0x00, KLW 0x41 |
| 3-5 | 3F 1F 00 |
| 6 | TDCS 0x00, KLW 0x00 or 0x01 |
| 7-8 | 1F 8C |
| 9 | TDCS 0x30, KLW 0xA5 |
| 10 | payload length (TDCS 32; KLW 6, 11, 15 or 17) |
| last 2 | CRC-16/XMODEM, big endian |

KLW payloads carry the locomotive, a command, a parameter (the pressure in kPa for pressure commands), in most layouts the
tail unit ID, and in the 17-byte layout a clock. TDCS payloads carry signal and semaphore type, train number, locomotive,
kilometre post, speed, weight, length, cars, station, tracks and driver ID.

## Receiver

The input (192 kS/s or more) is mixed and resampled to 48 kHz. A wide channel filter (+-14 kHz) and seven narrow ones
(+-5.5 kHz, 3 kHz apart) each feed an FM discriminator and an FFSK decoder, so carrier errors to about +-10 kHz are
covered from the first burst. A burst decoded by several channels counts once.

## Code

- `core/src/railway/railway_proto.cpp`: code words and frame search; `railway_frame.cpp`: frame fields;
  `railway_locomotive.cpp`: locomotive codes.
- `core/src/railway/railway_modem.cpp`, `railway_rx.cpp`, `railway_gen.cpp`: demodulator, receivers, test signal.
- Tests: `tests/railway`. No off-air KLW or TDCS recordings are in the repository.

## Thanks

- frank-1225, [railair-terminal](https://github.com/frank-1225/railair-terminal): the starting point of these modes and the
  locomotive code facts.
- Alex L Manstein, CRRD (MIT): TDCS / KLW layouts; notice in [LICENSES/CRRD-MIT.txt](../LICENSES/CRRD-MIT.txt).
- [undef-i/LBJ_Console](https://github.com/undef-i/LBJ_Console) and
  [MisakaXing/RP2040-Based-LBJ-Receiver](https://github.com/MisakaXing/RP2040-Based-LBJ-Receiver): LBJ field layout.
