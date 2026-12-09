# KAAL-M listening test

`kaalm_listen_cli` runs a song through the whole KAAL-M chain (layered music codec, OFDM transmitter, simulated HF channel with noise,
receiver) and writes what the listener would hear, plus a text report.

## Quick start

    tools/kaalm_listen.sh song.mp3 out_dir                # sweep 30,25,20,15,12,10,8,6 dB, 30 s of the song
    tools/kaalm_listen.sh song.mp3 out_dir --channel poor --profile 2x32

The script builds the tool (`cmake -S kaalm -B build-kaalm`), converts the input to WAV (`afconvert` on macOS, `ffmpeg` elsewhere)
and renders one file per SNR step. `out_dir/README.md` lists the result per step; `clean_codec.wav` is the codec output with no radio
link, for A/B comparison. Set `SECONDS_TO_RENDER=60` for a longer excerpt.

## Single run

    build-kaalm/kaalm_listen_cli --in song.wav --profile 2x24 --slot A --snr 12 --channel moderate --seconds 20 --out out.wav --ab

| Option | Meaning |
|---|---|
| `--in` | 16-bit or float WAV, mono or stereo, any rate (the script converts other formats) |
| `--profile` | `2x24`, `2x32`, `1x72`, `1x32`, `1x16` |
| `--slot` | `A` or `B` (the other slot of a two-slot profile carries a quiet tone) |
| `--snr` | band SNR in dB: mean signal power over the noise power inside the occupied bandwidth (the report adds the 2.5 kHz equivalent) |
| `--channel` | `awgn`, `moderate` (two paths, 1 ms, 0.5 Hz Doppler spread), `poor` (2 ms, 1 Hz) |
| `--seconds` | length of the excerpt |
| `--ab` | also write `<out>_clean.wav`, the codec output without the radio link |
| `--layers n` | the clean reference uses only the first n codec layers (the receiver plays whatever the channel lets through) |
| `--drift-ppm`, `--offset-hz` | sample clock drift and carrier offset |
| `--sweep dir`, `--snrs a,b,c` | one WAV and one report per SNR in `dir` |

Output is a 48 kHz stereo WAV. The report gives the profile, occupied bandwidth, bit rate, lock time, the levels and audio layers
received in every superframe, the share of concealed 40 ms groups, whether metadata and the test picture arrived, and the
correlation of the output with the clean codec output.

## What to expect

With the default 2x24 profile on AWGN, all layers arrive from about 18 dB; between roughly 14 and 17 dB only the base layer is
decoded (duller, narrower sound); below about 13 dB the base layer fails and the receiver conceals the groups. Fading channels need
several dB more.

`kaalm_listen_cli --selftest` (the `kaalm_listen` ctest) checks a synthetic signal: high SNR correlates above 0.9 with the codec
reference; a low SNR run completes and reports the dropped upper layers.
