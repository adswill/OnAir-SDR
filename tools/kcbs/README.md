# Experimental KCBS packet audio on Windows

KCBS broadcasts reported on 3205 and 6140 kHz can identify themselves as
조선중앙제2라지오방송 and signal a packet data service. The DRM receiver
sees baseband IQ, so detection uses the numbered service label and the
single-stream packet layout. Standard audio takes precedence. No station
name is used as a path or a command argument.

## Opt in

Use a trusted local directory containing the files below. Set ONAIR_KCBS_DIR
to its absolute path in the environment of the OnAir process before starting
it. Leave it unset to keep the normal data-only behavior. To disable the
helper, remove the variable and restart OnAir. This is a Windows-only
experiment. The helper and its dependencies run with the user's privileges.

* Copy worker.py here. Put the absolute path of a Python 3.11+ interpreter
  with NumPy installed in python.txt (one line, UTF-8 without BOM, no quotes).
  The interpreter runs with -I -B. Check that NumPy is available in isolated mode.
* From [skgsara/kcbs-drm](https://github.com/skgsara/kcbs-drm/tree/b393e53601ac9f5af16fcfa2532d0928456cc7f0),
  place scripts/{group_key_audit,group_store,group_text_keys,keyed_listen}.py
  under scripts/ and models/kcbs-text-keys-v1.npz under models/.
* Supply EVS_dec.exe from the floating-point [3GPP TS 26.443 reference](https://www.etsi.org/deliver/etsi_ts/126400_126499/126443/19.00.00_60/ts_126443v190000p0.zip).
  Use the traced decoder built by the external project's group_key_audit.py
  (--build, with the reference source under work/ref/evs/src/c-code).
  The resulting executable must emit one TRACE record per frame with bfi
  and BER_detect. A stock executable without trace output will be rejected.
  With MinGW GCC the reference source needs the Unix fixed-width typedef
  branch (-D__unix__), -lws2_32 at link time, and a response file or separate
  compilation to avoid the Windows command length limit.
* The model, solver and codec are external dependencies. Check their terms
  before using them. None are fetched or bundled by OnAir.

Select DRM, tune the station and allow time for synchronization, three-phase
group acquisition, one group of lookahead and playout buffering. The helper
consumes 728-byte logical frames over stdin. Each reply is a single 255 byte
when no group is ready, or a count of accepted phases followed by 19200 signed
little-endian 16 kHz samples. Intermediate G.192 and PCM files are temporary.
Retuning discards queued work, including the final lookahead group.

## Limits and checks

Each 400 ms unit must pass four packet CRCs and a unit CRC. Two valid phases
are needed to attempt the Korean text-tail fit. The helper uses the external
solver's column margin threshold of 5 and checks EVS flags on role 0. Even
when those checks pass, the key is an estimate. Only one word in four is
fully unmasked with a correct estimate. Some role-1 speech parameters are
filled from the preceding word. The decoder conceals remaining losses.
Missing units are muted. Audio can be distorted or intermittent.

Run python tools/kcbs/test_worker.py for synthetic CRC and phase tests.
The DRM receiver test also checks label and stream selection. For a local
replay, compare with the variable unset and set. Standard audio and unrelated
data must not start a worker. Loss of sync should reset the helper.
