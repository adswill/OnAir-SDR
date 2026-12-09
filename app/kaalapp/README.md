# onair-kaal

A small program of its own that sends KAAL to SimTX and (with the receive panel) decodes it. English only.

Build and run (lean, about 10 s clean):

    cmake -S app/kaalapp -B build-kaal -G Ninja && cmake --build build-kaal -j3
    build-kaal/onair-kaal

Flags for tests: `--hidden`, `--shot file.png`, `--mute`, `--send`, `--quit-after N`. `ONAIR_KAAL_CONFIG_DIR` moves the settings folder.

How it reuses OnAir:

- Signal: `dect2::makeKaalTxGenerator` (core/src/kaal/kaal_txgen.cpp), fed through `TxRequest` with the `kaal.*` options the main KAAL panel uses.
- Speech: `dect2::AudioIn` (microphone, WAV / MP3 file, tone, silence), 48 kHz stereo.
- Link: `dect2::makeNetTxSink` with `toListener = true` (core/src/tx/tx_netsink.cpp): OnAir connects to SimTX's source "GNU Radio IQ" and sends bare float32 IQ. SimTX's Bandwidth must equal the sample rate.
- Window: app/gfx (Metal or OpenGL) and Dear ImGui.

Files in app/kaalapp: settings (pure model, tested in tests/kaalapp), tx_runner (the send loop), ui (tabs), rx_panel.h and rx_panel_stub.cpp (the receive worker replaces the stub), lean_stubs.cpp (the few TX-session symbols the shared code names), kaalapp.cmake.
