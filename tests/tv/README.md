# tests/tv

Tests of transport stream handling, recording, UDP output, concealment, HLS, subtitles, teletext and TV scan results.

Same topic folder as core/src/<topic>/; see ARCHITECTURE.md. Mode folders hold one decoder mode each.

`test_avsplus_recording multiplex.ts /path/to/avsplus-libraries` checks real AVS+
playback without starting OnAir or opening an audio device. Supply a short TS
with at least two AVS+ programs of different picture sizes and a compatible
patched FFmpeg add-on. It decodes each program, switches in both directions
twice, checks picture sizes and that repeated switching reuses the parked
contexts, and tests a size change within one decoder. No TV recording or add-on
binary is bundled. For CTest, set `ONAIR_AVSPLUS_TEST_TS` and `DECT2_AVSPLUS_DIR`;
without those inputs this optional test skips (77).

The regression is an HD/SD multiplex: flushing the add-on does not clear its
sequence dimensions, and reusing the HD context for SD used to return no pictures
(`Width/height changing in BAVS`). Contexts must be reused only for the same
decoder and AVS sequence format. `test_avsplus` remains the stock-FFmpeg loader
and API plumbing test.
