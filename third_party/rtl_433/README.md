# onair-rtl433

The pulse detector, slicers and device decoders of [rtl_433](https://github.com/merbanan/rtl_433) (see `COPYING`) built as a
command line filter. It reads 8-bit unsigned IQ (cu8: interleaved I, Q) and writes one JSON object per line.

## From a shell

```
onair-rtl433 -s 250000 capture.cu8
rtl_sdr -f 433920000 -s 250000 - | onair-rtl433 -s 250000
onair-rtl433 -y "{36}6a80d62f0"
onair-rtl433 --list
```

| Option | Meaning |
| --- | --- |
| `-s rate` | sample rate in Hz (default 250000) |
| `-f hz` | the radio's centre frequency, used in the reports of `-A` |
| `-R n` | run only decoder `n` (may be repeated); numbers from `--list` |
| `-G` | also run the decoders that are off by default |
| `-X spec` | add a flex decoder (rtl_433 `-X` syntax); exit code 2 if the spec is bad |
| `-Y x` | `classic` (default), `minmax`, `auto`, `level=dB`, `minlevel=dB` or `autolevel` |
| `-A` | also report clear packages that no decoder took (`unknown` objects, below) |
| `-y code` | decode a `{N}hex` bit buffer instead of samples |
| `--list` | one object per decoder: `protocol`, `name`, `default`, `modulation` |

Each decoded message is printed as rtl_433 prints it, for example `{"model":"Nexus-TH","id":106,...}`.

## `--pipe`

For a program that changes settings while samples flow. stdin is a sequence of commands, one per line (`\n`).

| Command | Meaning |
| --- | --- |
| `data N` | followed by exactly `N` bytes of cu8 samples |
| `rate HZ`, `center HZ` | as `-s`, `-f` |
| `fsk 0\|1\|2` | classic, minmax, auto |
| `level DB`, `minlevel DB`, `autolevel 0\|1` | pulse detector levels |
| `decoders default\|all\|none` | choose the base set |
| `enable N`, `disable N` | one decoder |
| `flex SPEC`, `noflex` | add a flex decoder (answered with a `flex` object); drop them all |
| `analyse 0\|1` | report unknown packages |
| `code CODE` | as `-y` |
| `flush` | finish the package that is still open |
| `reset` | forget the signal state |
| `sync TOKEN` | answered with a `sync` object once everything before it is done |
| `quit` | leave (end of input does the same) |

Every output line is an object with a `type`:

| type | Fields |
| --- | --- |
| `message` | `name` (decoder), `protocol`, `rssi_db`, `snr_db` (not for `code`), `data` (the rtl_433 message) |
| `package` | one pulse package: `fsk`, `decoded`, `rssi_db`, `snr_db` |
| `unknown` | `hash` (of the widths), `fsk`, `pulses`, `duration_ms`, `rssi_db`, `snr_db`, `freq_mhz`, `modulation`, `guess`, `short_us`, `long_us`, `gap_limit_us`, `reset_us`, `bits`, `hex`, `widths`, `pulse_us`, `gap_us`, `flex` (a suggested decoder) |
| `flex` | `ok` |
| `sync` | `token`, `decoders` and `custom` (how many are running) |
| `error` | `text` |

Flags are 0 or 1. Doubles are written in full (17 significant digits) and always with a point or an exponent; integers have neither.
