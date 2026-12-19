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
experiment. Incognito mode blocks the helper even when configured.
The helper and its dependencies run with the user's privileges.

* Copy worker.py here. Put the absolute path of a Python 3.11+ interpreter
  with NumPy installed in python.txt (one line, UTF-8 without BOM, no quotes).
  The interpreter runs with -I -B. Check that NumPy is available in isolated mode.
* From [skgsara/kcbs-drm](https://github.com/skgsara/kcbs-drm/tree/b393e53601ac9f5af16fcfa2532d0928456cc7f0),
  place scripts/{group_key_audit,group_store,group_text_keys,keyed_listen}.py
  under scripts/ and models/kcbs-text-keys-v1.npz under models/.
* Build _kcbs_evs.pyd using evs_module.c and the separately obtained
  floating-point [3GPP TS 26.443 reference source](https://www.etsi.org/deliver/etsi_ts/126400_126499/126443/19.00.00_60/ts_126443v190000p0.zip).
  Use the same 64-bit CPython installation for the build and the worker.
  Copy the resulting module next to worker.py.
* The model, solver and codec are external dependencies. Check their terms
  before using them. None are fetched or bundled by OnAir.

## Building the optional module

With UCRT64 GCC and CPython development headers installed, set $adapter to
the absolute path of tools/kcbs. Run the following in PowerShell from a
freshly extracted reference c-code directory containing lib_com, lib_dec
and lib_enc. The response file keeps the command within Windows limits.
The Unix typedef branch supplies fixed-width types to MinGW.

```powershell
$py = python -c "import sys; print(sys.base_prefix)"
$lib = python -c "import sys; print('python%d%d' % sys.version_info[:2])"
$sources = Get-ChildItem lib_com/*.c,lib_dec/*.c -Exclude decoder.c |
    ForEach-Object { $_.Directory.Name + '/' + $_.Name }
$sources | Set-Content evs-sources.rsp -Encoding ascii
gcc -shared -std=gnu99 -O2 -fno-strict-aliasing -D__unix__ -Ilib_com -Ilib_dec -Ilib_enc -I"$py/include" "$adapter/evs_module.c" '@evs-sources.rsp' -L"$py/libs" "-l$lib" -lws2_32 -o "$adapter/_kcbs_evs.pyd"
```

The adapter accepts packed 33-byte EVS words for one group or a warm-up
group plus the current one. Only the Python worker loads the native codec.
The worker neither spawns a decoder executable nor writes audio files.
Replacing an earlier test installation requires the new module and worker
together. The traced command-line decoder is no longer used.

## Operation

Select DRM, tune the station and allow time for synchronization, three-phase
group acquisition, one group of lookahead and playout buffering. The helper
consumes 728-byte logical frames over stdin. Each reply is a single 255 byte
when no group is ready, or a count of accepted phases followed by 19200 signed
little-endian 16 kHz samples.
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
When the module is present the same command also checks the native input contract.
The DRM receiver test also checks label and stream selection. For a local
replay, compare with the variable unset and set. Standard audio and unrelated
data must not start a worker. Loss of sync should reset the helper.
