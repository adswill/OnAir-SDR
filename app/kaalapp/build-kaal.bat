@echo off
rem SPDX-License-Identifier: GPL-3.0-or-later
rem Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
rem One command on Windows: build-kaal.bat [--package] [--clean] [--no-test]
rem Installs the build tools through MSYS2 (the same toolchain the main app uses), then runs build-kaal.sh inside it.
setlocal
set "HERE=%~dp0"
set "MSYS=C:\msys64"
if not exist "%MSYS%\usr\bin\bash.exe" (
  echo MSYS2 is not installed. Install it with this one command, then run build-kaal.bat again:
  echo   winget install --id MSYS2.MSYS2 -e
  exit /b 1
)
set "MSYSTEM=UCRT64"
set "CHERE_INVOKING=1"
"%MSYS%\usr\bin\bash.exe" -lc "pacman -S --needed --noconfirm git zip mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja mingw-w64-ucrt-x86_64-pkgconf mingw-w64-ucrt-x86_64-ffmpeg mingw-w64-ucrt-x86_64-glfw && cd \"$(cygpath -u '%HERE%')\" && ./build-kaal.sh %*"
exit /b %errorlevel%
