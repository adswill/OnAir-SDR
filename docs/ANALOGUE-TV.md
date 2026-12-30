# Analogue TV

The mode **Analog TV** receives and transmits analogue television: broadcast systems from 1936 to the last ones on the air, amateur television, mechanical
and narrow band television, and pictures of any raster. **MAC TV** is a mode of its own (D-MAC and D2-MAC over FM). FPV video links: see `fpv.md`.

Everything below follows the published standards. Most of it was checked with OnAir's own transmitter and not on the air: there are few analogue stations left, and
for PALplus, MAC and the systems before 1950 no real recording was at hand. If you have one, please send it.

## Tuning

Tune the **centre of the channel**. A channel is 6, 7 or 8 MHz wide. From 8 Msps on you get picture, colour and sound. A slower radio, such as an RTL-SDR,
shows the picture in black and white from 2 Msps; colour and sound come with 6 to 8 Msps. If you tune the **vision carrier** itself (channel tables list it, for example 471.25 MHz for E21), that works too: when no carrier is
found away from the centre, a carrier at the very centre with a sound carrier next to it is taken. At 10 Msps the sound carrier is then beyond the edge of the band (the picture
still locks); 16 to 20 Msps gets the sound too. The 819-line system E is 14 MHz wide and needs about 20 Msps.

Everything else is found by itself: the system, the colour, the sound and, for FM video, its pre-emphasis. The picture also locks on signals that are not quite
standard, as game consoles, home computers and cheap cameras send them: a line rate up to 2 % off, a field sync without its small pulses, and
240 or 288 lines that repeat instead of interlacing.

## Systems

| System | Lines / pictures | Found by itself | Colour |
|---|---|---|---|
| B/G, H, I, D/K, K', L, L', C | 625 / 25 | yes | PAL, SECAM, NTSC |
| M, N | 525 / 29.97, 625 / 25 | yes | NTSC, PAL-M, PAL-N, SECAM |
| 60 Hz on a 625-line channel (recorders, players, consoles) | 525 / 29.97 | yes | PAL-60, NTSC 4.43 |
| A (UK until 1985) | 405 / 25 | yes | monochrome; the NTSC colour of the BBC's experiments when NTSC is chosen |
| E (France until 1984) | 819 / 25 | yes | monochrome |
| Germany 1937, Italy 1939; Eiffel tower 1943 | 441 / 25 | when chosen | monochrome |
| Eiffel tower 1937 | 455 / 25 | when chosen | monochrome |
| Germany 1936 | 375 / 25 | when chosen | monochrome |
| USA 1938; USA 1936; Moscow 1938 | 441 / 30; 343 / 30; 343 / 25 | when chosen | monochrome |
| Philips 1948 | 567 / 25 | when chosen | monochrome |

The system, the colour system and the sound carrier are found by themselves; the settings under **Decoder** only override that. Any colour system can be set
on any line standard. The systems before 1950 come from published histories; what those leave out (mostly pulse lengths) is scaled from the nearest system
that is known, so a genuine recording may differ from it.

## Picture formats

| Format | What it does |
|---|---|
| 4:3, 16:9 anamorphic | read from line 23 (WSS, 625 lines) or line 20 (CGMS-A, 525 lines); the player follows |
| Letterbox | how the picture sits in the window. Automatic: a 16:9 picture fills it, a 4:3 one keeps its bars; On: the shape is always kept, with bars where the window differs; Off: the window is filled |
| **PALplus** | the picture's missing lines come back out of the black bars: 16:9 with all 576 lines, and Colour Plus takes the false colours out of fine detail; film and camera mode. **PALplus** in the Decoder settings, on by default. Off: the letterbox an ordinary set shows |

In the TV player the box next to Deinterlace sets how the picture fills its window (also in the pop-out and full screen): **Fit** keeps the shape (black bars),
**Stretch 4:3 to 16:9** widens a 4:3 programme (a 16:9 picture is left alone), **Zoom (crop)** fills the window and cuts the edges, **Fill (stretch)** fills the
window whatever the shape. It is saved (`videoFit`). Test: `test_video_fit`.

## Sound

| System | What | Where |
|---|---|---|
| FM / AM mono | the sound carrier (4.5, 5.5, 6.0, 6.5 MHz FM; A, C, E, L AM) | all |
| A2 (Zweikanalton) | second FM carrier 242.1875 kHz above the first; pilot 54.6875 kHz: 117.5 Hz stereo, 274.1 Hz two languages | B/G, D/K |
| NICAM-728 | DQPSK 364 ksymbol/s, 5.85 MHz above the vision carrier (I: 6.552 MHz); stereo, two mono channels, mono and data; ETSI EN 300 163 | B/G, H, I, D/K, L |
| BTSC (MTS) | stereo, and the second programme (SAP), with the noise reduction undone by our own filters | M |
| EIAJ | stereo or two languages (Japan) | M |

The receiver looks for them by itself and uses them when they are valid; **Sound** in the Decoder settings can turn that off (FM / AM carrier only).
With two languages **Two languages** picks the first or the second.

## Data in the picture's blanking

Teletext with the station's name and clock (packet 8/30), wide screen signalling, VPS (programme codes for video recorders) on 625 lines; closed captions,
XDS (station and programme) and CGMS-A on 525 lines; the time code VITC on both. The Results list shows them.

## Any raster, amateur television

Under **Modulation** in the tuner:

- **FM video**: amateur television on 23 cm and above and FPV; sound subcarriers and CCIR 405 de-emphasis can be chosen.
- **NBTV / any raster** in AM, FM, USB, LSB and VSB: any line count and picture rate, from 24-line mechanical pictures to several MHz, in colour too. The line and
  picture sync, the polarity, the filter of each sideband and the carrier (BFO) can be set by hand.
  - **Carrier:** in AM, USB, LSB and VSB it is found by itself within 50 kHz of the centre and followed when it drifts; **Raster and sync** shows where it is
    and how well it is held.
  - **Sound:** a sound carrier beside the picture is played with it. *Automatic* looks just above the picture, where OnAir sends it, then for the nearest
    carrier there, and tells WFM from AM. The offset, the audio bandwidth and the deviation can be set under **Raster and sync**. The radio's bandwidth must
    reach it: 32 lines with WFM sound need about 150 kHz, 120 lines in colour about 700 kHz.

## No picture: snow

**Show snow when there is no picture** (Decoder settings, off by default): without a picture signal the noise of the channel is drawn on a free-running
raster, as a TV does with no station. A weak carrier shows up in it before the picture locks. The words "no signal" move to a corner.

## Transmit

Every system in the table above, with your own content: a camera, a capture card, a video file or the test card; a microphone, a file or a tone.
FM-ATV and any raster as well (Ham TV), and FPV video links (the FPV mode).

- **Picture format:** automatic, 4:3, 16:9 anamorphic, 4:3 cut or squeezed, PALplus.
- **Sound:** mono, A2, NICAM, BTSC, EIAJ, stereo or two languages, whichever the system has.
- **Data:** teletext pages or captions from your text, the station name and clock, VPS, VITC, the copy flag, test lines.
- **The transmitter itself:** Nyquist slope, colour delay correction, black level (America or Japan), SECAM identification by lines, by fields or both, sound level and deviation.

## MAC TV

D-MAC and D2-MAC over FM, as satellites sent them: picture (4:3 and 16:9), all sixteen sound formats with the choice of the channel's sounds, the service names, teletext and
the clock. The transmitter sends the same. A scrambled channel (EuroCrypt) is named as scrambled and not decoded.

## Not in

| What | Why |
|---|---|
| D- and D2-MAC in AM (cable), C-MAC, B-MAC | no signals to check with; C-MAC's data burst is wider than the supported radios sample, B-MAC's data format is not in a free standard |
| HD-MAC, MUSE | motion-compensated HD systems without a free full specification of the decoder, and no test signals |
| Colour on 819 lines | it was only tried in laboratories; there is no published signal description |
| Sound-in-Syncs | a studio link format, never on the air to viewers |
| ACTV, ClearVision | tried for a short time, no signals |
| Satellite transponders wider than the radio's bandwidth | a full analogue transponder is about 27 MHz; the picture is decoded as far as the radio's bandwidth holds it |

## Tests

All in `tests/atv` and `tests/mac`: every system and colour (`test_atv_systems`, `test_atv_std`, `test_atv_colour`, `test_atv_secam`), the picture formats (`test_atv_aspect`, `test_atv_palplus`),
sound (`test_atv_sound`, `test_atv_sound2`), data (`test_atv_vbi`), any raster (`test_atv_raster`), offsets, noise, echoes and sample rates (`test_atv_impair`,
`test_atv_radio_sweep`), MAC (`test_mac_*`).
