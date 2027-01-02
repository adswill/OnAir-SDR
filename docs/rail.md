# US train control: ATCS (900 MHz) and PTC (220 MHz)

Two modes in the group CELLULAR & RAIL, both receive only:

* **ATCS (US train control)**: the radio link between the signal equipment along the track (waysides) and the dispatcher. 4800 bit/s FSK.
* **PTC (positive train control)**: the train safety radio of waysides, base stations and locomotives. pi/4-DQPSK bursts of 8000 or 16000 symbols a second.

**Checked only with our own test signals.** No real transmission or recording has been decoded yet. The receiver and the test signals follow the same
description, so a mistake in it would be in both. A recording of either system is very welcome.

## Tuning

| Mode | Opens on | Other range | Sample rate |
| --- | --- | --- | --- |
| ATCS | 936.4375 MHz | 897.4375 MHz (button in the panel) | 2.4 Msps, 48 ksps or more |
| PTC | 220.9 MHz | 217.6 to 222 MHz | 2.4 Msps, 96 ksps or more |

Every channel inside the captured width is received at the same time.

## What you see

* **Packets**: time, channel, kind, addresses and the raw bytes. Click one for every field.
* **Waysides**: each one heard, with its last state. What the single bits mean differs from place to place and is not guessed.
* **Radios** (PTC): the radio identities heard.
* **Channels**: activity, signal to noise ratio, and how many packets passed or failed their check.

ATCS packets that fail their check are only counted, under Channels. PTC bursts that fail it, or were cut off, are listed and marked: of those only the type
and the length are known.

## What is assumed

ATCS:

* The frequency shift is measured on each packet.
* The source address follows the destination address without a gap.
* The number of bits in the time-stamped code-line layout.
* The check inside vital messages is not public, so it is not verified.

PTC:

* The pulse shape, the layout of short blocks and the bit order.
* The positions of the fields, and the 3 + 3 + 6 digit split of the wayside number.
* The last bytes of a message are an authentication code. It is shown, not verified.
