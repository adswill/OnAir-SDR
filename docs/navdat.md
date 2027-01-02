# NAVDAT (maritime broadcast)

The digital successor of NAVTEX: a coast station sends texts and files to all ships, on 500 kHz and on shortwave (ITU-R M.2010-3 and M.2058-2). OFDM, 1, 3, 5
or 10 kHz wide. Receive only.

**Checked only with our own test signals.** No real transmission or recording has been decoded yet. The receiver and the test signals follow the same reading
of the standard, so a mistake in it would be in both. A recording is very welcome.

## Tuning

| Band | Channels |
| --- | --- |
| Medium wave | 500 kHz |
| Shortwave | 4226, 6337.5, 8443, 12663.5, 16909.5 and 22450.5 kHz |

The buttons in the panel go to each of them. Mode (A, B, C), width, modulation (4, 16 or 64-QAM) and code rate are found by themselves.

## What you see

* **Messages**: every message heard, complete or not. A message that lost packets is filled up when the station sends it again. Save the file, or read a text
  in the window.
* **On air now**: the message that is being received, with the text so far.
* **Signal**: what was found, signal to noise ratio, errors, constellation and the signal to noise ratio of every carrier.

Encrypted messages are listed as encrypted. Pictures and packed files are saved, not shown.

## What is assumed

The standard leaves some points open, for example how the check sums start, where the scrambling starts again and in which order the cells are filled. The
receiver tries the other possible readings by itself when the usual one does not fit, and says which one did. Switch this off under Advanced.

File names are made from the message number, because the standard sends none.
