# Weak-signal satellite reception (5.2)

For an L / S-band dish in Lithuania with a few dB of signal to spare. All figures are from generated signals with receiver faults added (tuning
error, drift, clock error and, for the picture links, phase noise). None has been checked against a recording from the air.

Es/N0 is the energy of one symbol over the noise density. PSNR says how close the received picture is to the one sent: about 20 dB is a noisy
picture in which clouds and coasts are plain, 30 dB is lightly grained, 40 dB and more looks clean.

## What can be received from Lithuania

| Satellite | Where | Signal | In OnAir |
|---|---|---|---|
| FengYun-2H | 79 E, about 11 degrees up | S-VISSR 1687.5 MHz, uncoded | FY-2 S-VISSR (improved here). FY-2G is the inactive one |
| EWS-G2 (the former GOES-15) | about 62 E, about 19 degrees up | GVAR 1685.7 MHz, uncoded | GOES GVAR (improved here) |
| EWS-G2 | | imager sensor data 1676 MHz, uncoded | **GOES SD (new)** |
| EWS-G2 | | data collection relay about 1694.45 MHz | GOES DCS, **EWS-G2 relay preset (new)** |
| Elektro-L | | DCP relay about 1697 MHz | not decoded: needs a recording |
| FengYun-2H | | LRIT 1690.5 MHz, 150 kbit/s | **not in OnAir** (not checked on the air) |
| FengYun-2H | | raw data 1681.6 MHz, 14 Mbit/s | **not in OnAir** |

S-band: nothing was added and the S-band modes are unchanged. Checked against one [beginners' guide to the
band](https://www.a-centauri.com/articoli/the-definitive-s-band-satellite-guide): OnAir's S-band modes (S-band CCSDS with its satellite table, Proba,
DMSP RTD) already cover every satellite it lists (Proba, Jason-3, Hinode, DMSP, UVSQSat-NG). Only Proba-V CC's 2221 MHz has no preset; tune it by
hand. The guide gives Jason-3 and Hinode as receivable worldwide and Proba and UVSQSat-NG in Europe; DMSP is unencrypted only over North America and
the poles. This is not a complete survey of the band.

## Picture links with no error correction

There is nothing to correct errors with, so no decoder can make a clean picture out of a weak signal. What can be done: find every line (the
long synchronisation codes are searched whole), read the line number through noise, and estimate each pixel from all its bits and from its
neighbours instead of deciding bit by bit. A weak signal then gives a noisy picture instead of none.

The floor is physics: at 3 dB Es/N0 about one bit in twenty arrives wrong, so one pixel in three has a wrong bit, whatever the receiver does.

Receiver faults in these figures: 11 kHz off, 30 Hz/s drift, 20 Hz phase noise, 25 ppm clock error.

### FY-2 S-VISSR (14 lines sent; infrared)

| Es/N0 | before: lines, PSNR | after: lines, PSNR |
|---|---|---|
| -4 dB | 0 | 6, 16 dB |
| -2 dB | 3, 12 dB | 10, 19 dB |
| 0 dB | 4, 14 dB | 13, 29 dB |
| 2 dB | 9, 17 dB | 13, 33 dB |
| 3 dB | 10, 19 dB | 14, 25 dB (*) |
| 5 dB | 14, 25 dB | 13, 40 dB |
| 8 dB | 13, 40 dB | 14, 55 dB |

(*) The other two test conditions give 13 lines at 35 dB at this level; a poor 14th line probably pulls this figure down.

The quality the old receiver reached at 5 dB now comes at about -1 dB, and what it reached at 8 dB comes at about 5 dB.
The SNR another program or meter shows is not necessarily Es/N0.

### GOES GVAR (5 scans sent; infrared and visible)

| Es/N0 | before: infrared; visible | after: infrared; visible |
|---|---|---|
| -2 dB | | 2 scans, 10 dB; 10 dB |
| 0 dB | | 2 scans, 18 dB; 15 dB |
| 2 dB | 2 scans, 9 dB; none | 5 scans, 30 dB; 37 dB |
| 3 dB | | 5 scans, 35 dB; 41 dB |
| 5 dB | 3 scans, 19 dB; none | 5 scans, 40 dB; 46 dB |
| 8 dB | 5 scans, 31 dB; none | 5 scans, 48 dB; 47 dB |

The visible channel gave nothing before, even at 12 dB.

### GOES sensor data (new; 2 scans sent)

| Es/N0 | infrared PSNR | visible PSNR |
|---|---|---|
| 0 dB | 10 dB | 10 dB |
| 2 dB | 26 dB | 34 dB |
| 3 dB | 31 dB | 39 dB |
| 5 dB | 40 dB | 45 dB |

It needs a dozen frame syncs before it believes them, so below about 2 dB there is no picture.

## Space-weather telemetry: Elektro-L / Arktika-M GGAK

Phase modulation with a residual carrier, 5000 bit/s, no error correction, every frame sent twice. The demodulator in 5.1 did not match this
modulation: on a signal made the right way it recovered no frame at any level. It is replaced by a carrier loop and a matched filter, and the two
copies of a frame are added when neither passes its check alone.

Frames recovered of 83 (17 kHz off, 15 Hz/s, 30 ppm, DC spike):

| C/N0 | before | after |
|---|---|---|
| 44 dBHz | 0 | 0 |
| 45 dBHz | 0 | 16 |
| 46 dBHz | 0 | 50 |
| 48 dBHz | 0 | 81 |
| 50 dBHz | 0 | 83 |

The format inside the frames is not worked out. "Log every frame to a file" in the Elektro-L panel collects what is needed for that.

## Links with error correction

These were already within a few tenths of a dB of what their codes allow. A frame that fails Reed-Solomon is now tried again with what is known
about it (the sync word, the parts that did pass, and the least certain bytes marked as erasures).

Es/N0 at which about half of the frames decode (three noise seeds, with tuning offset, drift and clock error):

| Link | before | after | textbook estimate for its code |
|---|---|---|---|
| GOES HRIT; the same receiver serves Elektro-L and GK-2A | -1.5 dB | -1.75 dB | -1.2 dB |
| Meteor-M LRPT | 1.7 dB | 1.55 dB | 1.8 dB |
| MetOp AHRPT | never (see below) | 4.2 dB | about 4.5 dB |
| FY-3 AHRPT | never (see below) | 4.5 dB | about 4.5 dB |

### MetOp and FY-3 AHRPT could not decode a real pass

Both are sent at code rate 3/4. OnAir decoded them at rate 1/2, and its own test signals were made the same wrong way, so the tests passed. Both
now use rate 3/4. The higher figures are what that code costs: about 2.5 dB more than rate 1/2. Confirmation needs a recording of a pass.

The FY-3 entry inside the HRPT / AHRPT mode still uses the old single-stream chain; use the FY-3 AHRPT mode.

### Noise no longer passes for frames

Meteor HRPT, NOAA GAC and GOES MDL reported frames from noise alone. They no longer do.

## Not changed

Elektro-L RDAS, FY-4, MSG Raw Data, AWS, the S-band modes (S-band CCSDS, Landsat 8/9, Proba), NOAA HRPT, GOES CDA and the X-band links keep the
figures of
[SENSITIVITY-4.1-ALL.md](SENSITIVITY-4.1-ALL.md) (GK-2A, GOES and Elektro-L xRIT gain the retry above).

## Processor load

Measured on the GitHub test machine (one core), over all the levels of the sweep:

| Receiver | CPU seconds per second of signal |
|---|---|
| FY-2 S-VISSR | 0.3 |
| GOES GVAR | 0.5 |
| GOES sensor data | 0.8 at 3 dB; 1.4 - 1.9 over a sweep that includes weaker levels |
| MetOp AHRPT | 0.5 - 0.8 |
| FY-3 AHRPT | 1.6 - 1.9 |

A figure above 1 means that machine could not keep up live. Most of the FY-3 cost is the input filtering, which this work did not change. If live
reception drops samples, record the signal and open the recording.

## Recordings that would settle the open points

Made with OnAir's recorder:

* FengYun-2H S-VISSR: 1687.5 MHz, 2.4 Msps, about 3 minutes.
* EWS-G2, whichever signal you receive: 6 Msps or more, about 1 minute, with the frequency it was on.
* Elektro-L GGAK: 1693 MHz, about 250 ksps, several hours, ideally across a solar event.
* Elektro-L DCP: 1697 MHz, 2 Msps, 10 minutes.
* A MetOp or FY-3 pass.
