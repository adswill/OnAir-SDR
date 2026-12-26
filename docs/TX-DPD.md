<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# TX digital predistortion (DPD)

A memory-polynomial predistorter in the transmit chain, trained from a second receiver that listens to the attenuated output of the power
amplifier. For DRM, HD Radio and DAB exciters driving a nonlinear PA. The design follows the indirect learning architecture (the same family
as GNU Radio's gr-dpd, used as a reference only; the code is original).

## Chain

`generator -> shape (trim, ramp, IQ swap) -> end fade -> DPD (x -> v) -> IQ correction -> soft limit -> radio`

The reference of the training is `x` (the wanted signal) and `v` (what the PA was driven with). With DPD off the chain is unchanged.

## Two observation configurations

| | Dual-device | Single full-duplex |
|---|---|---|
| TX | HackRF One / Pro (half duplex) | Radio with TX and RX at once |
| Observation | A second radio (RTL-SDR, Airspy, second HackRF), used for nothing else | The RX channel of the transmit radio; its normal RX monitoring is off |
| Setup | `ObsSetup::SecondRadio` + device | `ObsSetup::SameRadio` |

Full duplex goes through `TxSink::openObservation`, implemented for SoapySDR radios (`source_soapy.cpp`). A native PlutoSDR does not implement it yet:
it reports "this radio cannot receive through the transmitter's own open".

The observation radio is claimed under `kDpdClaimOwner`, so no receiver can open it at the same time (and the transmit radio cannot be chosen as its own observer).

## Alignment (automatic)

The observation is not synchronised to the transmitter: different clocks, USB latency, unknown gain and phase. Each training pass finds, in this order:

1. coarse delay (up to the history length, hundreds of ms) from the envelope power, immune to carrier offset and phase;
2. carrier offset (CFO), fine delay by the cross-spectrum phase slope, sample-clock drift in ppm (`sharedClock` fixes it to 0 when both radios use one 10 MHz reference, e.g. the HackRF Pro clock output);
3. complex gain and phase from the small-signal part of the capture.

A pass is rejected when the correlation is below `minCorrelation` (0.85). The observation rate may differ from the transmit rate (it is interpolated onto the TX grid).
When it is lower (e.g. 2.4 Msps observing a 4 Msps DAB transmit), the identification is done in the window the observation covers.

## Observation bandwidth

3rd order IMD is three times as wide as the signal and 5th order five times, so the observation must cover them or the fit cannot see them.

| Mode | Signal | Wanted observation |
|---|---|---|
| DRM | ~10 kHz | any rate (2.048 Msps is plenty) |
| HD Radio | ~400 kHz | 2.4 Msps covers 3rd and part of 5th order |
| DAB | 1.536 MHz | 2.4 Msps sees 3rd order only (narrow window): a warning is given, `Stats::warning` |

## Adaptation control

- `Burst`: a first training after about 1.5 s, then every `burstIntervalSec` (20 s). Tracks thermal drift at small CPU cost.
- `Continuous`: back-to-back passes with `pauseSec` between.
- `Frozen` / `freeze(true)`: the coefficients are kept as they are (`trainNow()` still trains once).
- `setBypass(true)`: the predistorter is crossfaded out (512 samples) and in; coefficients are kept.
- Algorithms: least squares (default, ridge-regularised, memory `lambda`), RLS, NLMS.

## Safety

A new set of coefficients is only applied when it beats the identity by at least 0.3 dB, does not expand the gain by more than `maxExpansionDb` (6 dB) over the used amplitudes,
and, once running, is rolled back if the measured error rises more than `rollbackDb` (1.5 dB) above the best seen.
A capture during which the observation ring dropped samples is thrown away. The soft limiter and IQ correction stay after the predistorter.

## Tuning

- The observation radio is tuned to the transmit frequency plus `obsOffsetHz`; a transverter or up-converter after the exciter needs an explicit `centerHz`.
- Keep the observation radio below clipping: an 8-bit RTL-SDR works (the fit tolerates the quantisation noise) but too much gain ruins it.
- While DPD runs the transmit frequency cannot be changed live (the observation radio is tuned to it); a gain change triggers a new training.
- Memory: the reference history is `(queue + captureSec + 0.6 s) * rate`, limited to `maxHistoryBytes` (128 MB).

## Which standards

DPD is not tied to a list of modes: it works on the baseband of whatever generator is running, for every mode that sends through a radio. Per mode the engine settles
three things by itself unless you set them:

- **Bandwidth:** from the advice table (DRM, HD Radio, DAB), else 0.8 times the standard's channel rate, else measured (99 % occupied bandwidth) on the first pass.
- **Memory taps** ("Auto"): 3 for a narrow signal up to 8 for one filling a large part of the sample rate (`suggestMemory`).
- **Whether it is worth it:** a signal with an almost constant envelope (PAPR below 1.5 dB: FM, FSK, GMSK, CW, ...) is refused with an explanation: an amplifier
  barely distorts it in a way a predistorter can see, and the alignment has no envelope to lock onto. Silence is refused too. The panel warns below 3 dB.

Good candidates are the OFDM and QAM standards (DVB-T/T2, DVB-C, ATSC, ISDB-T, DTMB, DAB, DRM, HD Radio, LTE/NR, Wi-Fi). A wide signal observed through a narrow receiver
(a DVB-T2 channel through an RTL-SDR) runs narrow-window: it improves the in-band error and the near shoulder, not the far products (the panel says so).
Modes that need a continuous signal for the alignment (bursty ones such as ADS-B) can be trained during their bursts, but this has not been tried.

## The panel (Transmit window)

- **Advanced > Predistortion (DPD):** on / off, the observation source (a second radio, the transmit radio's own receiver, or a *simulated amplifier* that needs no hardware and works with
  "Test (dry run, no RF)"), observation rate / gain / centre / known offset, shared 10 MHz clock, algorithm, burst or continuous adaptation, highest order, memory taps, signal bandwidth.
  The settings are saved as `tx.dpd.*`. If DPD is on and cannot be set up (no observation radio, the same radio chosen twice, ...) the transmission does not start.
- **Preview > Predistortion (DPD)**, while a transmission runs: spectra of the signal before the predistorter, after it (what the amplifier gets), the amplifier output and the
  amplifier output measured without DPD (the first training, or after Bypass); the **MER** now and without DPD; a table of RMS, peak, **PAPR** (also the 99.9 % value),
  occupied bandwidth and adjacent-channel power per trace; the alignment found (latency, drift, carrier offset, gain, SNR, error); and the controls
  Bypass, Freeze coefficients, Train now and Reset. The amplifier-output traces update with every training pass; the other two are live.
- MER is the error of the observed output against the wanted signal after the best complex gain, measured on the aligned window of the last pass (up to 32768 samples).
  The second figure is the same after a 17-tap linear filter: the roll-off of the amplifier, the cables and the observation receiver is not distortion a predistorter can fix,
  so what remains there is the nonlinear error and the noise. For a wide signal (DAB) the two can differ by many dB.

## Status

Verified by `tests/tx/test_tx_dpd.cpp` against a simulated PA (Rapp, AM/PM, memory) and a simulated unsynchronised radio (rate mismatch, fractional delay, 180 ms latency, ppm drift, CFO, 8-bit quantisation):
error about -27 dB to -51 dB and adjacent-channel power about -39 dB to -61 dBc in the offline scenarios, and a closed engine loop with freeze, bypass and reset.
**Not verified:** any real HackRF / RTL-SDR hardware, the SoapySDR full-duplex observation on a radio (it compiles against SoapySDR 0.8.1), the real DRM / HD Radio / DAB generators, and the DPD panel on screen (the app builds and starts on Linux x86-64; the panel was not exercised).
