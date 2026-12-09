#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# Render what the KAAL-M chain delivers for a song (mp3, flac, m4a, wav, ...) at several SNRs.
#   tools/kaalm_listen.sh song.mp3 [outdir] [extra kaalm_listen_cli arguments, e.g. --profile 2x32 --channel moderate]
# Builds the standalone tool once (build-kaalm), converts the input to 48 kHz stereo WAV (afconvert on macOS, ffmpeg elsewhere) and
# writes outdir/clean_codec.wav, outdir/snr_NNdB.wav, one report per file and a README.
set -euo pipefail
[ $# -ge 1 ] || { echo "usage: $0 song.(mp3|flac|wav|...) [outdir] [kaalm_listen_cli args]"; exit 2; }
root="$(cd "$(dirname "$0")/.." && pwd)"
in="$1"; shift
out="kaalm_listen_out"
if [ $# -gt 0 ]; then out="$1"; shift; fi
[ -f "$in" ] || { echo "no such file: $in"; exit 2; }
cmake -S "$root/kaalm" -B "$root/build-kaalm" -DCMAKE_BUILD_TYPE=Release >/dev/null
nice -n 10 cmake --build "$root/build-kaalm" -j3 --target kaalm_listen_cli >/dev/null
mkdir -p "$out"
wav="$out/input_48k.wav"
if command -v afconvert >/dev/null 2>&1; then
  afconvert -f WAVE -d LEI16@48000 -c 2 "$in" "$wav"
elif command -v ffmpeg >/dev/null 2>&1; then
  ffmpeg -loglevel error -y -i "$in" -ar 48000 -ac 2 -c:a pcm_s16le "$wav"
else
  echo "need afconvert (macOS) or ffmpeg to convert $in to WAV"; exit 2
fi
exec nice -n 10 "$root/build-kaalm/kaalm_listen_cli" --in "$wav" --sweep "$out" --seconds "${SECONDS_TO_RENDER:-30}" "$@"
