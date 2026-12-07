# Motorola DTR (900 MHz FHSS)

Receive-only hop follower for the license-free Motorola DTR / CLR business radios, 902 - 928 MHz (FCC Part 15.247).

What is public: 500 channels from 902.525 MHz in 50 kHz steps, in 10 hopsets of 50 channels; hopset k (1 to 10), channel n (0 to 49) is
902.525 + 0.050 (k - 1) + 0.5 n MHz. The modulation is said to be 8-level FSK in a 50 kHz channel.

What it does: cuts a wide capture (any centre and sample rate inside the band; 20 Msps shows about 20 MHz of it) into the grid channels, finds the
bursts on each channel, and tells per hopset whether it is active, the dwell, the hop rate (the period the burst starts fit), how many of the 50
channels were seen, and the order they were heard in. Hopsets heard at the same time are separate radios. The hop map plots time against channel.
The FSK level step is an estimate from the spread of the burst spectrum.

What it does not do: decode anything, and never voice. The hop order, dwell and frame format of real radios are not known, and the link from the
private ID (0000 to 9999) to the hop pattern is unverified (shown as unknown until recordings). It is tested on simulated signals only (core/include/dect2/dtr/dtr_gen.h,
an assumption, not the real format). Please send IQ recordings.
