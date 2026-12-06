#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# Static sanity checks of a shipped package, the same rules on every platform (#803: 5.1 shipped an OnAir.exe that never started).
#   tools/package/check_binaries.sh windows <folder>      SizeOfImage >= 1 GB, .llvmbc/.llvmcmd, missing DLLs (check_win_dlls.sh)
#   tools/package/check_binaries.sh linux   <folder>      every ELF file: .llvmbc, absolute build/Homebrew paths in RPATH/RUNPATH, "not found" in ldd
#   tools/package/check_binaries.sh macos   <folder>      every Mach-O file: __LLVM bitcode, otool -L paths outside the system, absolute rpaths
# One PROBLEM line per finding; exit 1 if there is any. Build-machine paths inside strings are listed as NOTE only.
set -u
MODE=${1:?usage: check_binaries.sh windows|linux|macos <folder>}; DIR=${2:?folder}
[ -d "$DIR" ] || { echo "not a folder: $DIR"; exit 2; }
if [ "$MODE" = windows ]; then exec "$(dirname "$0")/check_win_dlls.sh" "$DIR"; fi
bad=0; n=0
problem() { echo "PROBLEM $*"; bad=$((bad+1)); }
# paths that exist only on the build machine
BUILDRE='/opt/homebrew|/usr/local/(Cellar|opt|lib)|/home/runner|/Users/runner|/github/workspace|/__w/|build-release|/ffmpeg/lib'
while IFS= read -r -d '' f; do
  rel=${f#"$DIR"/}
  case "$MODE" in
    linux)
      head -c 4 "$f" 2>/dev/null | grep -q 'ELF' || continue
      n=$((n+1))
      if readelf -S -W "$f" 2>/dev/null | grep -qE '\.llvmbc|\.llvmcmd'; then problem "$rel has an LLVM bitcode section (.llvmbc/.llvmcmd)"; fi
      rp=$(readelf -d "$f" 2>/dev/null | sed -n 's/.*\(RPATH\|RUNPATH\).*\[\(.*\)\]/\2/p')
      if [ -n "$rp" ] && echo "$rp" | tr ':' '\n' | grep -vE '^\$ORIGIN|^\$\{ORIGIN\}|^$' | grep -qE '^/'; then
        echo "$rp" | tr ':' '\n' | grep -E '^/' | grep -qE "$BUILDRE" && problem "$rel has an absolute build path in RPATH/RUNPATH: $rp"
      fi
      if file -b "$f" | grep -q 'LSB shared object\|LSB pie executable\|LSB executable'; then
        if LD_LIBRARY_PATH="$(dirname "$f"):$DIR/lib:$DIR/lib/ffmpeg:${LD_LIBRARY_PATH:-}" ldd "$f" 2>&1 | grep -q 'not found'; then
          problem "$rel: ldd reports a library that is not found: $(LD_LIBRARY_PATH="$(dirname "$f"):$DIR/lib:$DIR/lib/ffmpeg" ldd "$f" 2>&1 | grep 'not found' | head -3 | tr '\n' ' ')"
        fi
      fi
      m=$(strings -a "$f" 2>/dev/null | grep -E "^($BUILDRE)" | head -2 | tr '\n' ' ')
      [ -z "$m" ] || echo "NOTE $rel contains build-machine path strings: $m"
      ;;
    macos)
      file -b "$f" 2>/dev/null | grep -q 'Mach-O' || continue
      n=$((n+1))
      if otool -l "$f" 2>/dev/null | grep -qE 'segname __LLVM|sectname __bundle|sectname __cmdline'; then problem "$rel has an LLVM bitcode segment"; fi
      # first line of otool -L is the file itself; the rest are the libraries it loads
      otool -L "$f" 2>/dev/null | tail -n +2 | awk '{print $1}' | while read -r l; do
        case "$l" in
          /usr/lib/*|/System/Library/*|@rpath/*|@executable_path/*|@loader_path/*) ;;
          *) echo "PROBLEM $rel loads $l (an absolute path that is not part of macOS)";;
        esac
      done | tee /dev/stderr | grep -q PROBLEM && bad=$((bad+1)) || true
      otool -l "$f" 2>/dev/null | awk '/cmd LC_RPATH/{r=1} r&&/ path /{print $2; r=0}' | while read -r p; do
        case "$p" in /*) echo "$p" | grep -qE "$BUILDRE" && echo "PROBLEM $rel has the absolute rpath $p";; esac
      done | tee /dev/stderr | grep -q PROBLEM && bad=$((bad+1)) || true
      m=$(strings -a "$f" 2>/dev/null | grep -E "^($BUILDRE)" | head -2 | tr '\n' ' ')
      [ -z "$m" ] || echo "NOTE $rel contains build-machine path strings: $m"
      ;;
    *) echo "unknown mode $MODE"; exit 2;;
  esac
done < <(find "$DIR" -type f -print0)
[ "$n" -gt 0 ] || { echo "no $MODE binaries found in $DIR"; exit 2; }
if [ $bad -gt 0 ]; then echo "$bad problem(s) in $n binaries of $DIR"; exit 1; fi
echo "OK: $n $MODE binaries in $DIR, no bitcode sections, no build-machine library paths"
