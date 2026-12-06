#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# Starts the OnAir.app of a macOS .dmg on a real Mac (GitHub runner): attaches the image, copies the app to a fresh folder, verifies the
# signature, checks every Mach-O file, starts the program twice (window shown, --mute --no-first-run --shot) and every bundled command-line
# program. Fails on a non-zero exit, a missing or small frame, a Rust panic, a crash report or a loader error.
# usage: mac_start_check.sh <dmg> <output dir> [signed]     "signed" (the signing secrets exist): also spctl and stapler must pass
set -u
DMG=$1; OUT=$2; SIGNED=${3:-}
HERE=$(cd "$(dirname "$0")/../.." && pwd)
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
REALHOME=$HOME
W=$(mktemp -d); MNT=$W/mnt; mkdir -p "$MNT" "$W/Applications"
cleanup() { hdiutil detach "$MNT" -force >/dev/null 2>&1; rm -rf "$W"; }
trap cleanup EXIT
fail=0
bad() { echo "FAILED: $*"; fail=1; }
hdiutil attach -nobrowse -readonly -mountpoint "$MNT" "$DMG" >/dev/null || { echo "FAILED: cannot attach $DMG"; exit 1; }
ls "$MNT"
[ -d "$MNT/OnAir.app" ] || { echo "FAILED: no OnAir.app in the disk image"; exit 1; }
ditto "$MNT/OnAir.app" "$W/Applications/OnAir.app"
APP=$W/Applications/OnAir.app
echo "== codesign"
codesign --verify --deep --strict --verbose=2 "$APP" 2>&1 | tail -8 || true
codesign --verify --deep --strict "$APP" 2>/dev/null || bad "codesign --verify --deep --strict failed"
if [ "$SIGNED" = signed ]; then
  codesign -dvv "$APP" 2>&1 | grep -q 'Authority=Developer ID Application' || bad "signing secrets exist but the app is not signed with a Developer ID (ad hoc?)"
  spctl -a -t exec -vv "$APP" 2>&1 || bad "spctl -a -t exec rejected the app"
  xcrun stapler validate "$DMG" 2>&1 || bad "xcrun stapler validate failed on the disk image"
else
  echo "no signing secrets: the app is ad hoc signed, spctl and stapler are not required"
fi
echo "== Mach-O files"
"$HERE/tools/package/check_binaries.sh" macos "$APP" || bad "check_binaries.sh macos"
echo "== command-line programs"
CLIS=$(find "$APP/Contents/MacOS" -maxdepth 1 -type f -perm -u+x ! -name OnAir)
# shellcheck disable=SC2086
"$HERE/tools/release/cli_start_check.sh" $CLIS 2>&1 | tee "$OUT/cli.txt"; [ "${PIPESTATUS[0]}" -eq 0 ] || bad "a bundled program did not start"
echo "== the app, twice (fresh settings, then the saved settings)"
export HOME=$W/home; mkdir -p "$HOME"
for run in 1 2; do
  P=$OUT/mac-run$run
  perl -e 'alarm 240; exec @ARGV or exit 127' -- "$APP/Contents/MacOS/OnAir" --mute --no-first-run --shot "$P.png" > "$P.stdout.txt" 2> "$P.stderr.txt" </dev/null
  rc=$?
  echo "== run $run: exit code $rc"; tail -25 "$P.stderr.txt"
  sz=$(stat -f %z "$P.png" 2>/dev/null || echo 0)
  b=""
  [ "$rc" -eq 0 ] || b="$b exit=$rc"
  [ "$sz" -gt 10000 ] || b="$b frame=${sz}B"
  grep -q 'panicked at' "$P.stderr.txt" && b="$b rust-panic"
  for c in "$HOME/Library/Logs/OnAir/crash.txt" "$REALHOME/Library/Logs/DiagnosticReports"/OnAir*; do
    if [ -f "$c" ]; then cat "$c" | head -60; cp "$c" "$P.$(basename "$c")"; rm -f "$c"; b="$b crash-report"; fi
  done
  ls "$HOME/Library/Logs/OnAir" 2>/dev/null && cp "$HOME/Library/Logs/OnAir/onair.log" "$P.onair.log" 2>/dev/null
  if [ -n "$b" ]; then bad "run $run:$b"; else echo "OK: run $run started, drew a frame and exited"; fi
done
exit $fail
