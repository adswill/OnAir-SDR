<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# KAAL-M music codec

KAAL-M is a layered transform codec for music and speech. It is original code (`core/src/kaalm`, header
`core/include/dect2/kaalm/music_codec.h`). Every 40 ms group is cut into fixed-size layer packets. A receiver
that has only the first packets decodes a coarser version of the same signal; a missing later packet never
breaks a group. All numbers below come from the code and from `tests/kaalm/test_kaalm_quality.cpp`.
Quality figures are objective (SNR on the test signals). No listening test was done.

## 1. Profiles and byte tables

One byte per 40 ms group is 0.2 kbit/s. Every layer packet has an exact size; the encoder pads with zero bytes.

| Layer | Std bytes/group | Std prefix kbit/s | Hi bytes/group | Hi prefix kbit/s | Std top band | Hi top band |
|---|---|---|---|---|---|---|
| 0 | 50 | 10 | 50 | 10 | 21 | 21 |
| 1 | 30 | 16 | 30 | 16 | 32 | 32 |
| 2 | 40 | 24 | 40 | 24 | 40 | 40 |
| 3 | 40 | 32 | 40 | 32 | 40 | 44 |
| 4 | - | - | 100 | 52 | - | 48 |
| 5 | - | - | 100 | 72 | - | 48 |

"Top band" is the number of bands (counted from 0) whose coefficients the layer may code; it is capped at the
band count of the internal rate (40 at 24 kHz, 48 at 32 kHz). Group size: Std 160 bytes (32 kbit/s), Hi 360 bytes
(72 kbit/s). Byte counts for a real file are printed by `kaalm_codec_cli encode`, for example an 8 kHz mono
speech file of 67 groups gives 3350 / 2010 / 2680 / 2680 bytes for layers 0..3.

## 2. Signal layout

- Input: ioRate 8 to 96 kHz, mono or stereo, resampled (windowed sinc, no delay) to the internal rate, 24 kHz
  (40 bands) or 32 kHz (48 bands). Both give 25 Hz per MDCT bin.
- Block: hop N = internalRate / 50 (480 or 640 bins, 20 ms). A group is two blocks. A block is long (N bins) or
  four short blocks of N/4 bins; the spectrum of a short block is interleaved, coefficient k of short j at 4k+j.
  Sine windows. A long block next to a short one uses a short slope on that side. Block type is one bit per
  block, sent in layer 0.
- Transient detector (encoder only): the middle part of each block in M is split in 8 segments; the block is short if
  a segment's first-difference energy exceeds 12 times the mean of the earlier segments plus a floor.
- Stereo: M = (L+R)/sqrt2, S = (L-R)/sqrt2, decoder inverts. Mono has one channel (M only).
- Band edges (bins): 48 bands in 6 groups of 8 with widths 4, 8, 12, 16, 20, 20. Edges end at 32, 96, 192,
  320, 480, 640. The 24 kHz profile uses the first 40 bands (to bin 480).
- Band energy: rms of the group's two blocks, e = round(2 log2(rms)) + 36 clamped to 0..40 (3 dB steps),
  step between neighbouring bands limited to +-10. Decoder rms = 2^((e-36)/2).
- Quantiser step for index q (6 bits, 0..63): 2^(q/4 - 10). Value m = floor(|x|/step + 0.35), sign kept.

## 3. Layers

Layer 0 (decodable alone, mono): 2 bits block types, M band energies, 6 bits q0, M coefficients of bands below the
layer's top band.

Layer 1 (stereo only): S band energies coded as the difference to M, then the stereo side information, then 6 bits
q1 and the S coefficients (bands below the layer's top band). Mono: layer 1 is a plain refinement of layer 0.

Stereo side information: below layer 0's top band, one predictor alpha per band (-8..8): S is predicted as
alpha/8 times the layer-0 M reconstruction and only the residual is coded. Above it, one correlation cue per
group of 4 bands (-4..4 meaning -1..1) controls how correlated the noise fill of S is with that of M. If the side
information alone would not fit the layer, the encoder drops detail in four steps (alpha to 0, smoother S
energies) until it fits.

Layers 2 and up: refine the residual left by the earlier layers of the same channel with a finer step. The
refinement chain: stereo M refines M (layer 2 refines layer 0, layer 3 refines layer 2, and so on); S refines S
(layer 2 refines layer 1, layer 3 refines layer 2). Mono: layer k refines layer k-1. A layer is used only if the
layer it refines arrived.

Gain search: per layer the encoder binary-searches q (0..63, 6 passes) for the smallest step whose range-coded
packet fits the byte budget.

## 4. Entropy coding

- Range coder: carry propagating, 32-bit range, byte renormalisation at 2^24, `range/total` quotient, totals up to
  65536. The tail is the shortest value inside the final interval and trailing zero bytes are dropped; the decoder
  reads zeros past the end.
- Adaptive model: frequency table, geometric prior ratio^|s-centre| scaled by 512 plus 1, increment 24 per symbol,
  all halved (rounded up) when the total passes 8192. A new set of models starts for every packet.
- Energies: first band 6 raw bits (S: value offset by 32), then step to the previous band with a 21-symbol model
  (centre 10) selected by the sign class of the previous step (down / zero / up).
- Predictor / cue: 17 symbols (centre 8), context is the sign class of the previous value.
- Coefficients, per band: context ec = clamp(floor(2 log2(sigma/step)) + 5, 0..7) where sigma = min(band rms,
  0.35 x the step of the layer being refined). One "band non-zero" flag (context: previous band's flag), then for
  each coefficient a magnitude symbol 0..15 with context min(5, (2a+b+1)/2) from the two previous magnitudes
  (a nearest), and one raw sign bit if non-zero. Magnitude 15 is an escape: 4 raw bits of length, then the low
  bits (Elias-gamma style, value m = 15 + u - 1). Priors for each (ec, context) are derived from the energy ratio:
  see `codeCoefs` in `music_codec.cpp`.

## 5. Decoder

1. Decode the packets present. Layer 0 missing: conceal (previous spectrum, random signs, x0.7 per lost group,
   x0.8 overall).
2. Per channel and band: spectrum = sum over used layers of q x step; for S below layer 0's top band add
   alpha/8 times the final M spectrum.
3. Noise fill: bands above the last layer that covered them get uniform noise at 0.6 x the coded energy; zero
   coefficients inside coded bands get noise with an amplitude of min(sqrt(missing energy / zero count), 0.3 x the
   last layer's step). S noise is beta x M's noise plus sqrt(1-beta^2) x fresh noise; beta from alpha and the energies
   below layer 0's top band, from the cue above it.
4. Inverse MDCT, windowed overlap-add, resample to ioRate. Stereo is rebuilt from M and S. If the stereo layer is
   missing the output is mono on both channels.

## 6. Operations per 40 ms group (encoder, measured)

From the quality test (4 s signals, per group, 48 kHz in, 24 kHz internal unless noted).

| Case | FFT butterflies | Range symbols | Layer encodes | Quantiser evals |
|---|---|---|---|---|
| Std stereo | 9523 | 13779 | 28 | 33544 |
| Std mono | 4761 | 6985 | 28 | 20104 |
| Std mono 44.1 / 32 kHz | 6349 | 7016 | 28 | 20104 |
| Hi stereo | 9523 | 28434 | 42 | 60424 |
| Hi mono | 4761 | 10693 | 42 | 33544 |

A butterfly is one complex multiply-add. The decoder needs the same FFTs once per block and one range-decoded
symbol per coded symbol, with no gain search, so it costs roughly the range-symbol column once over the layers
it reads.

## 7. Measured objective quality

SNR over the whole file, per layer prefix (test signals: decaying harmonic notes with bass and noise bursts, panned;
speech is `voice_listen/00_original.wav`, 8 kHz).

| Signal | Layers 1 / 2 / 3 / 4 / 5 / 6 (dB) | kbit/s |
|---|---|---|
| Std stereo | 5.6 / 12.0 / 12.7 / 13.2 | 10 / 16 / 24 / 32 |
| Std mono | 12.8 / 13.8 / 14.7 / 15.2 | 10 / 16 / 24 / 32 |
| Hi stereo | 5.6 / 12.0 / 12.7 / 13.2 / 14.1 / 14.4 | 10 / 16 / 24 / 32 / 52 / 72 |
| Hi mono | 12.7 / 13.5 / 14.6 / 15.1 / 16.0 / 16.3 | same |
| Std mono 44.1 kHz, internal 32 kHz | 12.4 / 13.6 / 14.6 / 15.2 | 10 / 16 / 24 / 32 |
| Speech, Std mono | 16.7 / 22.3 / 27.3 / 31.1 | 10 / 16 / 24 / 32 |

Stereo layer 1 is where most of the stereo gain appears (5.6 to 12.0 dB), because layer 0 is mono. The test
also checks that a panned tone keeps its level difference within 0.5 dB, that a dropped stereo layer gives
mono, that every prefix decodes, and that random loss does not crash.

## 8. Writing an encoder in plain Lua

Everything the encoder needs is integer or double arithmetic:

1. Resample (any good windowed-sinc design; the decoder does not depend on the exact filter).
2. Frame: two blocks per group, sine window, MDCT of hop N through a DCT-IV (orthonormal scaling, so that the
   energy formula in section 2 holds). A plain O(N^2) MDCT also works but costs far more than the FFT counts above.
3. Compute block types, M/S, energies (section 2), alpha and cues (section 3).
4. For each layer: quantise the current residual with `step(q)`, code with the models of section 4, binary-search q
   (6 steps) on the packet size, pad to the layer's byte count, subtract the dequantised values.
5. Output group by group: layer 0, layer 1, ... back to back. The stream format of `tools/kaalm_codec_cli.cpp` is a
   16-byte header (`KAM1`, profile, channels, internal rate / 1000, reserved, ioRate u32 LE, frames u32 LE) followed
   by the groups; use it as a test vector.

Only the range coder state, the adaptive-model update (increment 24, halve above 8192) and the context formulas must
match bit for bit; everything on the encoder side that chooses values (transient detector, rounding offset 0.35,
alpha search) is free to differ, since the decoder only reads the coded values.

## 9. Command line

```
cmake -S core/src/kaalm -B build-kaalm-codec && cmake --build build-kaalm-codec -j3
build-kaalm-codec/kaalm_codec_cli encode in.wav out.kam [--stereo] [--hi] [--internal 24000|32000]
build-kaalm-codec/kaalm_codec_cli decode out.kam back.wav [--drop-layers N]
```

`encode` prints bytes per layer. `--stereo` makes a stereo stream (a mono wav is duplicated; without it a stereo wav
is averaged to mono). `--drop-layers N` decodes with the last N layers removed from every group. Input and output
are 16-bit PCM wav.
