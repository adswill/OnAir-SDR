# onair-kaal

A small program of its own that sends KAAL to SimTX and (with the receive panel) decodes it. English only.

## Quick start

Each script checks your tools (and prints the one command that installs what is missing), builds, runs the tests and prints where the program is. Add `--package` for a ready-to-share package in `dist-kaal/`, `--clean` for a fresh build.

### macOS

    brew install cmake ninja pkg-config ffmpeg glfw      # once; the compiler: xcode-select --install
    git clone https://github.com/adswill/OnAir-SDR && cd OnAir-SDR
    app/kaalapp/build-kaal.sh --package
    open "dist-kaal/OnAir KAAL.app"                       # bundle id com.onair.kaal

Only the macOS path is tested. The Linux and Windows steps below are written but have not been run: expect to fix them.

### Linux

    sudo apt install -y build-essential git cmake ninja-build pkg-config libavformat-dev libavcodec-dev libavutil-dev libswresample-dev libglfw3-dev libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev libwayland-dev libxkbcommon-dev libasound2-dev
    git clone https://github.com/adswill/OnAir-SDR && cd OnAir-SDR
    app/kaalapp/build-kaal.sh --package
    dist-kaal/onair-kaal/onair-kaal                       # or unpack dist-kaal/onair-kaal-linux.tar.gz anywhere

### Windows

    winget install --id MSYS2.MSYS2 -e                    # once; build-kaal.bat installs the rest through it
    git clone https://github.com/adswill/OnAir-SDR && cd OnAir-SDR
    app\kaalapp\build-kaal.bat --package
    dist-kaal\onair-kaal\onair-kaal.exe                   # the folder (or onair-kaal-windows.zip) has every DLL it needs

Settings live in `~/Library/Application Support/onair-kaal` (macOS), `~/.config/onair-kaal` (Linux), `%APPDATA%\onair-kaal` (Windows); `ONAIR_KAAL_CONFIG_DIR` moves them.

## By hand

Build and run (lean):

    cmake -S app/kaalapp -B build-kaal -G Ninja && cmake --build build-kaal -j3
    build-kaal/onair-kaal

Flags for tests: `--hidden`, `--shot file.png`, `--mute`, `--send`, `--quit-after N`. `ONAIR_KAAL_CONFIG_DIR` moves the settings folder.

How it reuses OnAir:

- Signal: `dect2::makeKaalTxGenerator` (core/src/kaal/kaal_txgen.cpp), fed through `TxRequest` with the `kaal.*` options the main KAAL panel uses.
- Speech: `dect2::AudioIn` (microphone, WAV / MP3 file, tone, silence), 48 kHz stereo.
- Link: `dect2::makeNetTxSink` with `toListener = true` (core/src/tx/tx_netsink.cpp): OnAir connects to SimTX's source "GNU Radio IQ" and sends bare float32 IQ. SimTX's Bandwidth must equal the sample rate.
- Window: app/gfx (Metal or OpenGL) and Dear ImGui.

Files in app/kaalapp: settings (pure model, tested in tests/kaalapp), tx_runner (the send loop), ui (tabs), rx_panel.h and rx_panel_stub.cpp (the receive worker replaces the stub), lean_stubs.cpp (the few TX-session symbols the shared code names), kaalapp.cmake.
