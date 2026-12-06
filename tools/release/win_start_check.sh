#!/usr/bin/env bash
# Starts a Windows OnAir.exe on a real Windows machine (Git Bash on a GitHub runner), window shown, software OpenGL from
# Mesa ($MESA_DIR/x64), draws one frame (--shot) and exits through the normal shutdown. Two runs: fresh settings, then
# the settings the first run saved. Fails on a non-zero exit, a missing or empty frame, a Rust panic or a crash report.
# usage: win_start_check.sh <path to OnAir.exe> <output dir> <label>     (#803: 5.1 shipped an OnAir.exe that never started)
set -u
EXE=$1; OUT=$2; LABEL=$3
mkdir -p "$OUT"
D=$(dirname "$EXE")
for f in opengl32.dll libgallium_wgl.dll libglapi.dll dxil.dll; do [ -f "$MESA_DIR/x64/$f" ] && cp "$MESA_DIR/x64/$f" "$D/"; done
export GALLIUM_DRIVER=llvmpipe MESA_GL_VERSION_OVERRIDE=3.3
rm -rf "$APPDATA/OnAir"
fail=0
for run in 1 2; do
  P="$OUT/$LABEL-run$run"
  timeout 240 "$EXE" --mute --no-first-run --shot "$(cygpath -w "$PWD/$P.png" 2>/dev/null || echo "$PWD/$P.png")" > "$P.stdout.txt" 2> "$P.stderr.txt"
  rc=$?
  echo "== $LABEL run $run: exit code $rc"
  tail -25 "$P.stderr.txt"
  [ -f "$APPDATA/OnAir/onair.log" ] && cp "$APPDATA/OnAir/onair.log" "$P.onair.log"
  sz=$(stat -c %s "$P.png" 2>/dev/null || echo 0)
  bad=""
  [ "$rc" -eq 0 ] || bad="$bad exit=$rc"
  [ "$sz" -gt 10000 ] || bad="$bad frame=${sz}B"
  grep -q 'panicked at' "$P.stderr.txt" && bad="$bad rust-panic"
  if [ -f "$APPDATA/OnAir/crash.txt" ]; then cat "$APPDATA/OnAir/crash.txt"; cp "$APPDATA/OnAir/crash.txt" "$P.crash.txt"; rm -f "$APPDATA/OnAir/crash.txt"; bad="$bad crash-report"; fi
  if [ -n "$bad" ]; then echo "FAILED: $LABEL run $run:$bad"; fail=1; else echo "OK: $LABEL run $run started, drew a frame and exited"; fi
done
exit $fail
