# OnAir 5.8

## New

- **PortaPack**: a HackRF with a PortaPack screen is recognised while it runs its own menu. One button (a tap on Android) switches it to HackRF mode, and OnAir uses it as a radio.
- **SDRplay RSP1A clones**: listed and driven by OnAir's own driver, also on Android. Not tested on the hardware yet: please tell us how it goes.
- **HD Radio FM between strong neighbours**: FM stations 200 kHz away on both sides are taken off the digital sidebands, so a station that was not received at all between them can now decode.
- **HD Radio FM through dropouts**: a gap of up to about half a second in every 1.5 seconds no longer costs any data, and the sound starts with the first partly received frame.
- **A new top of the window**: the frequency is large, with the menus and the controls beside it, and the signal meters use the space that was empty.
- **A large TV picture above the spectrum**: TV, camera and DAB video can fill the middle of the window with the spectrum and waterfall under it. The player's controls are in tidy rows.
- **New level meters and tabs**, and the empty lines and strips across the window are gone.

## Fixed

- **HackRF pulled out while running**: OnAir no longer closes with an error; it says that the radio is gone.
- **The gain changes while you drag its slider**, not only when you let go.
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
- **HD Radio transmit:** every programme (HD2 to HD4) can have its own name, song and picture now, and the station its own logo. Before, only HD1 had a picture.
- **HD Radio through clicks:** power lines, ignition and switching noise on FM are taken out, and a symbol that was hit counts less. Clicks 20 to 30 dB above the station, which stopped the digital sound completely, no longer lose a frame. AM stations get the same protection.
- **PI4 beacons:** fixed. The mode had the wrong symbol time and tone spacing and could not read a real beacon; it now follows the published description, down to about -20 dB.
- **FSK441 meteor scatter:** pings are read without the wrong characters around them, longer signals stay in step, and pings about 3 dB weaker are found.
- **Yaesu Fusion:** the squelch code of a call is shown (its bit was read the wrong way round), and so is narrow deviation.
