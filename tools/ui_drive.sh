#!/usr/bin/env bash
# The click-through test of the real app (docs/UI-DRIVE.md): starts it with a throw-away profile and lets its own driver
# (app/ui/ui_drive.cpp) work the interface. Fails on a crash, a hang, or something that does not work.
#
#   tools/ui_drive.sh <app program> <output folder> <run> [<run> ...]
#   <run> = scenario:interface[:k/n]    scenario: search | modes | buttons    interface: new | classic | touch
#
# Linux: run inside a display, for example xvfb-run. The settings, data and logs of every run are under <output folder>;
# nothing of the user's own is read or written, and web requests go nowhere.
set -u
[ $# -ge 3 ] || { sed -n 2,10p "$0"; exit 2; }
APP=$1; OUT=$2; shift 2
LIMIT=${UI_DRIVE_TIMEOUT:-3000}   # seconds per run; the buttons run has taken 2224 s on the Linux arm64 package
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
case "$(uname -s)" in MINGW*|MSYS*|CYGWIN*) native() { cygpath -w "$1"; } ;; *) native() { printf '%s' "$1"; } ;; esac
failed=""
for run in "$@"; do
  IFS=: read -r scenario ui shard <<< "$run"
  name="$scenario-$ui${shard:+-${shard//\//of}}"
  D="$OUT/$name"; H="$D/home"
  rm -rf "$D"; mkdir -p "$H/config" "$H/data" "$H/cache" "$H/appdata" "$H/localappdata" "$H/onair-data"
  log="$D/drive.log"; : > "$log"
  start=$(date +%s)
  env HOME="$(native "$H")" XDG_CONFIG_HOME="$H/config" XDG_DATA_HOME="$H/data" XDG_CACHE_HOME="$H/cache" \
      APPDATA="$(native "$H/appdata")" LOCALAPPDATA="$(native "$H/localappdata")" DECT2_DATA_DIR="$(native "$H/onair-data")" \
      DECT2_PREFS_SUITE="dev.on-air.uidrive.$$.$name" DECT2_NO_EXTERNAL=1 DECT2_SETUP=1 \
      http_proxy=http://127.0.0.1:9 https_proxy=http://127.0.0.1:9 HTTPS_PROXY=http://127.0.0.1:9 ALL_PROXY=http://127.0.0.1:9 no_proxy=localhost,127.0.0.1 \
      DECT2_UIDRIVE="$scenario" DECT2_UIDRIVE_UI="$ui" DECT2_UIDRIVE_SHARD="${shard:-1/1}" DECT2_UIDRIVE_LOG="$(native "$log")" \
      "$APP" > "$D/stdout.txt" 2> "$D/stderr.txt" &
  pid=$!
  ( s=0; while [ $s -lt "$LIMIT" ]; do sleep 5; s=$((s + 5)); kill -0 $pid 2>/dev/null || exit 0; done
    echo "ui-drive: TIMEOUT after $LIMIT s" >> "$log"; kill -9 $pid 2>/dev/null ) &
  guard=$!
  wait $pid; rc=$?
  kill $guard 2>/dev/null; wait $guard 2>/dev/null
  secs=$(( $(date +%s) - start ))
  crash=""
  for c in "$H/config/onair/crash.txt" "$H/appdata/OnAir/crash.txt" "$H/Library/Logs/OnAir/crash.txt"; do
    [ -f "$c" ] && { cp "$c" "$D/crash.txt"; crash="crash report"; }
  done
  bad=""
  [ "$rc" -eq 0 ] || bad="exit code $rc"
  grep -q '^ui-drive: PASS' "$log" || bad="$bad, did not finish with PASS"
  [ -z "$crash" ] || bad="$bad, $crash"
  grep -q 'panicked at' "$D/stderr.txt" && bad="$bad, Rust panic"
  summary=$(grep '^ui-drive: SUMMARY' "$log" | tail -1)
  if [ -z "$bad" ]; then
    echo "OK     $name (${secs} s) ${summary#ui-drive: SUMMARY }"
  else
    failed="$failed $name"
    echo "FAILED $name (${secs} s): $bad"
    echo "  ---- the last steps before it"; grep -v '^ui-drive: box ' "$log" | tail -25 | sed 's/^/  /'
    grep '^ui-drive: FAILURE\|^ui-drive: FAIL:' "$log" | sort -u | head -60 | sed 's/^/  /'
    [ -f "$D/crash.txt" ] && { echo "  ---- crash report"; head -60 "$D/crash.txt" | sed 's/^/  /'; }
    echo "  ---- standard error"; tail -25 "$D/stderr.txt" | sed 's/^/  /'
    for l in "$H/config/onair/onair.log" "$H/appdata/OnAir/onair.log" "$H/Library/Logs/OnAir/onair.log"; do
      [ -f "$l" ] && { echo "  ---- onair.log"; tail -25 "$l" | sed 's/^/  /'; cp "$l" "$D/onair.log"; }
    done
  fi
  rm -rf "$H"
  [ -n "${GITHUB_STEP_SUMMARY:-}" ] && echo "- ${bad:+FAILED }$name (${secs} s) ${bad:-${summary#ui-drive: SUMMARY }}" >> "$GITHUB_STEP_SUMMARY"
done
[ -z "$failed" ] || { echo "click-through test FAILED:$failed"; exit 1; }
echo "click-through test passed"
