#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# Runs INSIDE a clean distribution container (ubuntu:22.04, ubuntu:24.04, debian:12): only xvfb and Mesa software OpenGL are added, then one
# Linux package is installed or unpacked and started under xvfb (--mute --no-first-run --shot), with every command-line program of it.
#   linux_container_check.sh deb|portable|appimage <dist dir with the packages> <output dir> <repo dir>
# Fails on an install error, "not found" in ldd, a non-zero exit, a small frame, a Rust panic or a crash report.
set -u
KIND=$1; DIST=$2; OUT=$3; REPO=$4
export DEBIAN_FRONTEND=noninteractive
mkdir -p "$OUT"
for i in 1 2 3; do apt-get update -qq && break; sleep 10; done
# the system libraries a desktop always has (D-Bus client library, GL loader, Mesa software driver, X server for the test); nothing of OnAir's own libraries
PKGS="xvfb xauth libgl1-mesa-dri libgl1 libegl1 libdbus-1-3 ca-certificates file binutils perl"
for i in 1 2 3; do apt-get install -y -qq --no-install-recommends $PKGS >/dev/null && break; sleep 10; done || { echo "FAILED: cannot install $PKGS"; exit 1; }
cat /etc/os-release | head -2
fail=0
bad() { echo "FAILED: [$KIND] $*"; fail=1; }
CLIS=()
start_gui() { # <gui binary> <label>
  local exe=$1 label=$2 run rc sz b P
  for run in 1 2; do
    P=$OUT/$KIND-$label-run$run
    export HOME=$OUT/home-$KIND-$label; [ "$run" = 1 ] && { rm -rf "$HOME"; mkdir -p "$HOME"; }
    timeout 240 xvfb-run -a -s "-screen 0 1280x800x24" "$exe" --mute --no-first-run --shot "$P.png" > "$P.stdout.txt" 2> "$P.stderr.txt"
    rc=$?
    echo "== $KIND $label run $run: exit code $rc"; tail -20 "$P.stderr.txt"
    sz=$(stat -c %s "$P.png" 2>/dev/null || echo 0); b=""
    [ "$rc" -eq 0 ] || b="$b exit=$rc"
    [ "$sz" -gt 10000 ] || b="$b frame=${sz}B"
    grep -q 'panicked at' "$P.stderr.txt" && b="$b rust-panic"
    if [ -f "$HOME/.config/onair/crash.txt" ]; then head -60 "$HOME/.config/onair/crash.txt"; cp "$HOME/.config/onair/crash.txt" "$P.crash.txt"; b="$b crash-report"; fi
    [ -z "$b" ] && echo "OK: $KIND run $run started, drew a frame and exited" || bad "run $run:$b"
  done
}
case $KIND in
  deb)
    ls "$DIST"/onair_*.deb
    apt-get install -y --no-install-recommends "$DIST"/onair_*.deb > "$OUT/deb-install.txt" 2>&1 || { tail -30 "$OUT/deb-install.txt"; bad "apt-get install ./onair_*.deb failed"; exit 1; }
    tail -3 "$OUT/deb-install.txt"
    command -v onair >/dev/null || { bad "onair is not on the PATH after the install"; exit 1; }
    ldd /usr/bin/onair | grep 'not found' && bad "ldd /usr/bin/onair: not found"
    for f in $(dpkg -L onair | grep -E '^/usr/(bin|lib/onair)/[^/]+$'); do [ -f "$f" ] && [ -x "$f" ] && ! echo "$f" | grep -qE '/usr/bin/onair$' && file -b "$f" | grep -q ELF && CLIS+=("$f"); done
    start_gui "$(command -v onair)" installed
    ;;
  portable)
    mkdir -p /opt/p && tar xzf "$DIST"/onair-*-portable.tar.gz -C /opt/p
    D=$(ls -d /opt/p/onair-*-portable)
    "$REPO/tools/package/check_binaries.sh" linux "$D" || bad "check_binaries.sh linux"
    while IFS= read -r f; do CLIS+=("$f"); done < <(find "$D/bin" -type f -perm -u+x ! -name onair)
    start_gui "$D/bin/onair" portable
    ;;
  appimage)
    A=$(ls "$DIST"/OnAir-*.AppImage); cp "$A" /opt/OnAir.AppImage; A=/opt/OnAir.AppImage; chmod +x "$A"
    (cd /opt && "$A" --appimage-extract >/dev/null 2>&1) || bad "--appimage-extract failed"
    "$REPO/tools/package/check_binaries.sh" linux /opt/squashfs-root || bad "check_binaries.sh linux (AppImage contents)"
    while IFS= read -r f; do CLIS+=("$f"); done < <(find /opt/squashfs-root/bin -type f -perm -u+x ! -name onair 2>/dev/null)
    export APPIMAGE_EXTRACT_AND_RUN=1
    start_gui "$A" appimage
    ;;
  *) echo "unknown kind $KIND"; exit 2;;
esac
echo "== command-line programs: ${CLIS[*]:-none}"
[ ${#CLIS[@]} -gt 0 ] || bad "no command-line programs found to start"
"$REPO/tools/release/cli_start_check.sh" "${CLIS[@]}" 2>&1 | tee "$OUT/$KIND-cli.txt"; [ "${PIPESTATUS[0]}" -eq 0 ] || bad "a command-line program did not start"
exit $fail
