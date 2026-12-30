# OnAir 5.8

## New

- **PortaPack**: a HackRF with a PortaPack screen is recognised while it runs its own menu. One button (a tap on Android) switches it to HackRF mode, and OnAir uses it as a radio.
- **SDRplay RSP1A clones**: listed and driven by OnAir's own driver, also on Android. Not tested on the hardware yet: please tell us how it goes.
- **HD Radio FM between strong neighbours**: FM stations 200 kHz away on both sides are taken off the digital sidebands, so a station that was not received at all between them can now decode.
- **HD Radio FM through dropouts**: a gap of up to about half a second in every 1.5 seconds no longer costs any data, and the sound starts with the first partly received frame.
- **A new top of the window**: the frequency is large, with the menus and the controls beside it, and the signal meters use the space that was empty.
- **A large TV picture above the spectrum**: TV, camera and DAB video can fill the middle of the window with the spectrum and waterfall under it. The player's controls are in tidy rows.
- **New level meters and tabs**, and the empty lines and strips across the window are gone.
- **Interactive TV (HbbTV)**: when a channel has an app of its own (the red button of a TV set), the TV player has a button for it. On the Mac it opens over the picture with a remote control; on Windows and Linux it opens in the web browser. Nothing opens by itself.
- **DVB-T on RTL-SDR sticks**: the stick's own TV receiver decodes the channel, so whole 6, 7 and 8 MHz channels play on a stick that is too slow to send them to the computer, with little processor time. There is no spectrum meanwhile. Made for the R820T and R828D tuners (Blog V3 and V4); please tell us how it goes with yours. The radio settings switch it off.
- **A much faster TV scan**: the scanner looks at the whole band first and then decodes only the channels with a signal. Channels appear in the list while it runs, and a click on one stops the scan and tunes to it.
- **CDR transmit**: send your own station, with your own name, text and FM sound. Live digital sound needs a DRA+ encoder that you install yourself.
- **The update window opens by itself** when there is a new version, once for each version.

## Better reception

- **TV and digital radio with strong echoes**: DVB-T, DVB-T2, ISDB-T, ATSC, cable TV, DVB-SH, CMMB and DRM keep decoding when an echo is as strong as the signal, arrives early or late, or moves.
- **Analog TV finds everything by itself**: weak or misplaced sound carriers, the FM pre-emphasis, colour from 8 Msps on, and pictures from game consoles, home computers and cheap cameras whose timing is not quite standard.
- **FM radio needs about a third less processor time**, with the same sound and RDS.
- **HF data (MIL-STD-188-110 / STANAG 4539)**: a message whose start is lost in a fade is read from the next preamble on. Before, the rest of it could come out as garbage, or at a wrong data rate.
- **DMR echo equaliser** (Settings > Advanced): it no longer spoils calls that were readable without it, and finds more of a call with an echo of one symbol.
- **HFDL, DME and the signal identifier** need a fifth to a quarter less processor time.

## Fixed

- **Scan**: a carrier without a programme is no longer listed as an ATSC station, the name of the network is no longer missing, a radio that is unplugged ends the scan with a message, and a scan you stop early keeps the names it knew before.
- **Mac with Homebrew's SoapySDR modules**: the module that comes with OnAir (SoapyRemote) and the ones in your own module folder are loaded again.
- **Small windows:** buttons and boxes that ran off the edge of the side panel or of a result tab move to the next line, in about 50 modes. In a narrow window the list of carriers scrolls sideways, so its Listen buttons can be reached. Eleven windows no longer have an empty strip at the top.
- **Inmarsat, all carriers**: two voice calls at the same time, far apart in frequency, could close OnAir with an error. It was rare and depended on the moment.
- **HackRF pulled out while running**: OnAir no longer closes with an error; it says that the radio is gone.
- **The gain changes while you drag its slider**, not only when you let go.
- **The waterfall keeps its colours when you resize or zoom the window.** The noise used to get brighter or darker with the size.
- **TV channel width is found on signals with strong echoes**, where automatic used to pick a wrong width and never locked.
- **Much less memory**: the fonts for Chinese, Japanese and Korean are read from their file instead of being copied.
- TETRAPOL: the sound no longer breaks up when a call carries signalling between the speech, and no longer jumps to full loudness after a pause.
- Every mode: the sound comes back at the same level after a pause.
- The mouse wheel changes number boxes without a fixed range by a sensible step.
- **LMS6 weather balloons (1680 MHz)**: their position is shown now. It was read on the wrong scale and thrown away.
- **TETRA direct mode**: a call is heard from its first set-up message. Speech used to stay silent until the set-up came a second time.
- Gain warnings under the gain slider wrap onto a line of their own instead of being cut off. Thanks perseus68.
- TETRA: the SNR of a very weak carrier reads 0, not a negative figure.
- **JT4 D, E, F and G** use the tone spacing of WSJT-X now. They were a little too narrow, so contacts with WSJT-X stations in these sub-modes did not work. A, B and C were right.
- **Red Button TV:** a broken or hostile broadcast could stop the program with one special division. It is caught now.
- **HD Radio:** left and right are no longer swapped in the digital sound, both when you listen and when you transmit. You do not have to build the sound libraries again. Found by the nrsc5 project.
- **TV scan:** an empty channel is no longer listed as "signal present" after the radio dropped out for a moment, or after a short burst of interference.
- **ATSC:** after a change of the channel nothing of the station before is shown or passed on any more. In a scan, a bare carrier could be called ATSC because of it.
- **DVB-T, ISDB-T and DTMB:** the same after a change of the channel. In a scan on a slow computer, an empty channel or a mobile network could be listed as a TV channel with the figures of the last station.
- **Test signal:** changing the mode no longer waits until the test signal of the mode before is built. After ATSC 3.0 that could take many seconds on a slow computer.
- **HD Radio transmit:** every programme (HD2 to HD4) can have its own name, song and picture now, and the station its own logo. Before, only HD1 had a picture.
- **HD Radio through clicks:** power lines, ignition and switching noise on FM are taken out, and a symbol that was hit counts less. Clicks 20 to 30 dB above the station, which stopped the digital sound completely, no longer lose a frame. AM stations get the same protection.
- **PI4 beacons:** fixed. The mode had the wrong symbol time and tone spacing and could not read a real beacon; it now follows the published description, down to about -20 dB.
- **FSK441 meteor scatter:** pings are read without the wrong characters around them, longer signals stay in step, and pings about 3 dB weaker are found.
- **Yaesu Fusion:** the squelch code of a call is shown (its bit was read the wrong way round), and so is narrow deviation.
- **CP-16**: all speeds and tone spacings are read. At 1.5, 2 and 4 seconds a character, and at 1 second with 20 Hz, most letters were wrong.
- **FT2 and FT4**: far fewer false messages from noise.
- **JT6M**: fewer false messages from noise.
- **W1A**: clear speech is recognised with more voices.
