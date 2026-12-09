# KAAL-M music codec (KM2 work in progress)

Code: `core/include/dect2/kaalm/music_codec.h`, `core/src/kaalm/music_codec.cpp`, `music_dsp.cpp`, `range_coder.cpp`.
Test: `tests/kaalm/test_kaalm_quality.cpp` (objective numbers only; no listening test; test signals are generated synthetic
music-like and speech-like signals).

## Layer tables (bytes per 40 ms; 0.2 kbit/s per byte)

| table | layers (bytes) | kbit/s |
|---|---|---|
| Std | 50 / 30 / 40 / 40 | 32 |
| Hi | 50 / 30 / 40 / 40 / 100 / 100 | 72 |
| base28 (2x24, `applyLayeredBase28(cfg, 120)`) | 28 / 30 / 62 | 24 |
| base28, 96 B total (`applyLayeredBase28(cfg, 96)`) | 28 / 24 / 44 | 19.2 |

Layer 1 is the stereo (S) layer in stereo, the first refinement in mono; dropping it gives exact mono. Any other table: set
`Config::numLayersOverride`, `layerBytesOverride[]`, `layerHiBandOverride[]` (0 keeps the default). Default Config = Std/Hi as before.
The base28 table codes bands below 12 / 24 / 40 in layers 0 / 1 / 2; everything above the base layer's range is band-replicated.

## Changes so far

1. Context modelling: coefficient magnitudes and the band non-zero flag are coded with a context from the expected magnitude
   (coded band energy over the layer step, or over the previous layer's step for refinements) plus the two previous magnitudes;
   priors are set from the expected magnitude. Band-wise noise shaping (`kShape`) is in place but off: it gave no gain on the measures.
2. Band energies above the base layer's range are coded as one value per pair of bands (coarser envelope, fewer bytes).
3. Band replication: bands above the coded range copy the lower spectrum (cyclic copy from T/3 up to the top of the coded range),
   scaled to the coded envelope per block (`patchGain` 0.85 plus `patchNoise` 0.45). No extra bits.

## Measured (test_kaalm_quality, 48 kHz io, 24 kHz internal; before -> after; SNR dB / Bark SD dB, lower SD is better)

| signal, layers | before | after |
|---|---|---|
| speech-like mono, 10 kbit/s | 9.55 / 4.62 | 10.6 / 4.1 |
| speech-like mono, 32 kbit/s | 15.91 / 3.38 | 16.5 / 3.3 |
| music mono, 10 kbit/s | 12.62 / n.a. | 12.9 / 4.5 |
| music mono, 32 kbit/s | 14.99 / n.a. | 15.2 / 1.85 |
| music stereo, 32 kbit/s | 12.83 / 3.87 | 13.1 / 3.8 |

base28 table (32 kHz internal): mono 5.6 / 10.2 / 24 kbit/s: SNR 10.1 / 12.3 / 14.6 dB; stereo 4.8 / 9.8 / 12.2 dB.
CPU: encode about 6-18 ms, decode 3-7 ms per second of audio.

## Stereo layer (codec6, item 1)

Layer 1 now sends parametric stereo: one level difference (S band energy minus M band energy) and one M-to-S prediction
coefficient per group of 1, 2, 4, 8 or 16 bands, delta coded; S band energies follow from the M energies. The encoder takes the
finest grouping whose parameters use at most 70 % of the layer, the rest goes to S coefficients. The stereo image measure in
`test_kaalm_quality` (`STEREO` lines: ILD error in dB, inter-channel correlation error per band) compares before -> after:

| total, signal | SNR dB | ILD err dB | IC err |
|---|---|---|---|
| 12 kbit/s, music panned | -34.8 -> 10.6 | 6.26 -> 1.87 | 1.47 -> 0.19 |
| 12 kbit/s, ambience | -32.9 -> 4.8 | 3.20 -> 1.08 | 1.57 -> 0.08 |
| 12 kbit/s, band panned | -30.4 -> 8.6 | 8.25 -> 3.86 | 1.81 -> 0.17 |
| 24 kbit/s, band panned | 10.7 -> 10.8 | 4.91 -> 4.67 | 0.196 -> 0.199 |
| 32 kbit/s, band panned | 11.4 -> 11.5 | 3.85 -> 3.64 | 0.162 -> 0.142 |
| 72 kbit/s, band panned | 13.6 -> 13.4 | 3.67 -> 3.45 | 0.152 -> 0.143 |

(12 kbit/s stereo was broken before: the 8-byte stereo layer could not hold the S energies.)

## Not done yet

Noise-filling retune with per-band steps, parametric stereo (inter-channel level difference and coherence at low layers; today
S energies plus a per-band prediction from M do the job), window switching / temporal noise shaping improvements, a codec CLI.

## Narrow speech profiles

One slot, mono, three QPSK levels, band-limited codec, no pictures. The control block is 18 bytes (sync, profile, 24-bit superframe counter, one 8-byte metadata chunk, CRC-16); the station name and callsign travel as metadata items every other superframe.

| width | audio kbit/s | base level threshold, AWGN (band SNR) |
|-------|--------------|---------------------------------------|
| 4 kHz | 9.8 | 4 dB |
| 2.7 kHz | 6.8 | 6 dB |
| 2 kHz | 5.6 | 8 dB |
| 1.5 kHz | 4.0 | 6 dB |
| 1 kHz | 2.8 | 6 dB |
