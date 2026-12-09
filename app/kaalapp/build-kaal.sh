#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# One command: check the tools, build onair-kaal, run its tests, say where the program is, optionally package it.
#   ./build-kaal.sh              build + test
#   ./build-kaal.sh --package    ... and make dist-kaal/ (macOS: OnAir KAAL.app + zip, Linux: tar.gz, Windows: zip)
#   ./build-kaal.sh --clean      start from an empty build folder
#   ./build-kaal.sh --no-test    skip the tests
# Windows: run build-kaal.bat (it starts this script inside MSYS2).
set -u
cd "$(dirname "$0")"
ROOT="$(cd ../.. && pwd)"
BUILD="$ROOT/build-kaal"
DIST="$ROOT/dist-kaal"
PACKAGE=0; CLEAN=0; TEST=1
for a in "$@"; do
  case "$a" in
    --package) PACKAGE=1 ;; --clean) CLEAN=1 ;; --no-test) TEST=0 ;;
    -h|--help) sed -n 5,10p "$0"; exit 0 ;;
    *) echo "unknown option: $a (try --help)"; exit 2 ;;
  esac
done

case "$(uname -s)" in
  Darwin) OS=mac ;;
  Linux) OS=linux ;;
  MINGW*|MSYS*|CYGWIN*) OS=win ;;
  *) echo "unsupported system $(uname -s)"; exit 2 ;;
esac

# ---- 1. check what is installed, and say exactly what to install -------------------------------------------------
MISSING=()
need() { command -v "$1" >/dev/null 2>&1 || MISSING+=("$1"); }
need git; need cmake; need ninja; need pkg-config
if [ "$OS" = win ]; then need g++; else need c++; fi
if command -v pkg-config >/dev/null 2>&1; then
  for p in libavformat libavcodec libavutil libswresample glfw3; do
    pkg-config --exists "$p" 2>/dev/null || MISSING+=("$p")
  done
fi
if [ ${#MISSING[@]} -gt 0 ]; then
  echo "Missing: ${MISSING[*]}"
  echo "Install it with ONE of these commands, then run this script again:"
  case "$OS" in
    mac)
      echo "  xcode-select --install          # the compiler (skip if already installed)"
      echo "  brew install cmake ninja pkg-config ffmpeg glfw   # Homebrew: https://brew.sh" ;;
    linux)
      echo "  Debian/Ubuntu: sudo apt install -y build-essential git cmake ninja-build pkg-config libavformat-dev libavcodec-dev libavutil-dev libswresample-dev libglfw3-dev libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev libwayland-dev libxkbcommon-dev libasound2-dev"
      echo "  Fedora:        sudo dnf install -y gcc-c++ git cmake ninja-build pkgconf-pkg-config ffmpeg-free-devel glfw-devel mesa-libGL-devel libX11-devel libXrandr-devel libXinerama-devel libXcursor-devel libXi-devel wayland-devel libxkbcommon-devel alsa-lib-devel"
      echo "  Arch:          sudo pacman -S --needed base-devel git cmake ninja pkgconf ffmpeg glfw mesa alsa-lib" ;;
    win)
      echo "  pacman -S --needed --noconfirm git zip mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja mingw-w64-ucrt-x86_64-pkgconf mingw-w64-ucrt-x86_64-ffmpeg mingw-w64-ucrt-x86_64-glfw"
      echo "  (build-kaal.bat does this for you)" ;;
  esac
  exit 1
fi

# ---- 2. configure + build ------------------------------------------------------------------------------------------
if [ "$OS" = mac ]; then JOBS=$(sysctl -n hw.ncpu); else JOBS=$(nproc 2>/dev/null || echo 2); fi
[ "$CLEAN" = 1 ] && rm -rf "$BUILD"
mkdir -p "$BUILD"
T0=$(date +%s)
echo "== configure ($OS, $JOBS jobs)"
cmake -S "$ROOT/app/kaalapp" -B "$BUILD" -G Ninja -DCMAKE_BUILD_TYPE=Release > "$BUILD/configure.log" 2>&1 || { tail -30 "$BUILD/configure.log"; echo "configure failed, full log: $BUILD/configure.log"; exit 1; }
echo "== build"
cmake --build "$BUILD" -j "$JOBS" > "$BUILD/build.log" 2>&1 || { grep -nE 'error|undefined|FAILED' "$BUILD/build.log" | head -30; echo "build failed, full log: $BUILD/build.log"; exit 1; }
echo "built in $(( $(date +%s) - T0 )) s"
EXE="$BUILD/onair-kaal"; [ "$OS" = win ] && EXE="$BUILD/onair-kaal.exe"

# ---- 3. tests ----------------------------------------------------------------------------------------------------
if [ "$TEST" = 1 ]; then
  echo "== tests"
  ctest --test-dir "$BUILD" --output-on-failure -j "$JOBS" > "$BUILD/ctest.log" 2>&1; rc=$?
  tail -8 "$BUILD/ctest.log"
  [ "$rc" = 0 ] || { echo "tests failed"; exit 1; }
fi

# ---- 4. package ----------------------------------------------------------------------------------------------------
# libs_of FILE: the non-system shared libraries FILE needs, one path per line
libs_of() {
  case "$OS" in
    mac) otool -L "$1" | tail -n +2 | awk '{print $1}' | grep -E '^(/opt/homebrew|/usr/local)' ;;
    linux) ldd "$1" | awk '/=> \// {print $3}' | grep -E '/lib(av|sw|glfw|postproc|vpx|x26|opus|mp3lame|dav1d|aom|SvtAv1|rav1e|zimg|webp|openjp|jxl|bluray|xml2|va|vdpau|drm|numa|snappy|gme|ssh|mfx)' ;;
    win) ldd "$1" | awk '/=> \// {print $3}' | grep -iE '/(ucrt64|mingw64)/bin/' ;;
  esac
}
if [ "$PACKAGE" = 1 ]; then
  echo "== package"
  rm -rf "$DIST"; mkdir -p "$DIST"
  VER=$(sed -n 's/.*project(onair-kaal VERSION \([0-9.]*\).*/\1/p' "$ROOT/app/kaalapp/CMakeLists.txt" | head -1)
  case "$OS" in
    mac)
      APP="$DIST/OnAir KAAL.app"; mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Frameworks"
      cp "$EXE" "$APP/Contents/MacOS/onair-kaal"
      cat > "$APP/Contents/Info.plist" <<PL
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleIdentifier</key><string>com.onair.kaal</string>
<key>CFBundleName</key><string>OnAir KAAL</string>
<key>CFBundleDisplayName</key><string>OnAir KAAL</string>
<key>CFBundleExecutable</key><string>onair-kaal</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleShortVersionString</key><string>${VER:-5.2}</string>
<key>CFBundleVersion</key><string>${VER:-5.2}</string>
<key>LSMinimumSystemVersion</key><string>11.0</string>
<key>NSHighResolutionCapable</key><true/>
<key>NSMicrophoneUsageDescription</key><string>OnAir KAAL transmits speech from the microphone.</string>
</dict></plist>
PL
      # copy every Homebrew dylib the program needs (and theirs), point the program at the copies
      FW="$APP/Contents/Frameworks"; BIN="$APP/Contents/MacOS/onair-kaal"
      todo=("$BIN"); seen=" "
      while [ ${#todo[@]} -gt 0 ]; do
        f="${todo[0]}"; todo=("${todo[@]:1}")
        for l in $(libs_of "$f"); do
          b=$(basename "$l")
          case "$seen" in *" $b "*) ;; *) seen="$seen$b "; cp -L "$l" "$FW/$b"; chmod u+w "$FW/$b"; todo+=("$FW/$b") ;; esac
          if [ "$f" = "$BIN" ]; then install_name_tool -change "$l" "@executable_path/../Frameworks/$b" "$f"
          else install_name_tool -change "$l" "@loader_path/$b" "$f"; fi
        done
        if [ "$f" != "$BIN" ]; then install_name_tool -id "@loader_path/$(basename "$f")" "$f"; fi
      done 2>/dev/null
      for f in "$FW"/*.dylib "$BIN"; do codesign --force --sign - "$f" >/dev/null 2>&1; done
      codesign --force --sign - "$APP" >/dev/null 2>&1
      (cd "$DIST" && ditto -c -k --keepParent "OnAir KAAL.app" "onair-kaal-macos.zip")
      OUTP="$APP" ;;
    linux)
      D="$DIST/onair-kaal"; mkdir -p "$D/lib"
      cp "$EXE" "$D/onair-kaal.bin"
      for l in $(libs_of "$EXE"); do cp -L "$l" "$D/lib/"; done
      printf '#!/bin/sh\nd=$(dirname "$(readlink -f "$0")")\nLD_LIBRARY_PATH="$d/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" exec "$d/onair-kaal.bin" "$@"\n' > "$D/onair-kaal"
      chmod +x "$D/onair-kaal"
      cp "$ROOT/app/kaalapp/README.md" "$D/"
      (cd "$DIST" && tar czf onair-kaal-linux.tar.gz onair-kaal)
      OUTP="$D/onair-kaal" ;;
    win)
      D="$DIST/onair-kaal"; mkdir -p "$D"
      cp "$EXE" "$D/"
      for l in $(libs_of "$EXE"); do cp -L "$l" "$D/"; done
      for i in 1 2 3; do for f in "$D"/*.dll; do for l in $(libs_of "$f"); do cp -Ln "$l" "$D/" 2>/dev/null; done; done; done   # the DLLs those DLLs need
      cp "$ROOT/app/kaalapp/README.md" "$D/"
      (cd "$DIST" && zip -qr onair-kaal-windows.zip onair-kaal)
      OUTP="$D/onair-kaal.exe" ;;
  esac
  echo "packaged: $OUTP"
  ls "$DIST" | sed 's/^/  /'
fi

# ---- 5. how to run -----------------------------------------------------------------------------------------------
echo
echo "Done. The program: $EXE"
echo "Run it:  \"$EXE\""
echo "Quick self-check without a window or sound:  ONAIR_KAAL_CONFIG_DIR=/tmp/kaal-try \"$EXE\" --hidden --mute --quit-after 2"
[ "$PACKAGE" = 0 ] && echo "Make a package:  ./build-kaal.sh --package"
exit 0
