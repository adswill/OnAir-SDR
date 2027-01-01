# Voice decryption keys

OnAir SDR can decrypt digital-voice calls **only with keys you import yourself** — for example to listen to friends on a private
encrypted channel you are authorised to monitor. There is no automatic decrypter.

> **Use only on channels you are authorised to listen to.** OnAir never recovers, guesses, searches for or cracks a key, never
> attacks a weak cipher, and never ships or downloads keys. It decrypts a call only when you have loaded a key that matches it.
> A first-use notice asks you to confirm this before any decryption is enabled.

## What is and is not supported

| Protocol | Ciphers OnAir can apply with your key | Notes |
|---|---|---|
| **P25** | ADP (RC4, 40-bit), DES-OFB, AES-256-OFB | Per TIA-102.AAAD. The message indicator (MI), algorithm id and key id come from the HDU / LDU2, so a key associated with that key id is selected automatically. The key stream covers the 88 data bits of each voice frame (before the error correction was added); each superframe uses the message indicator sent in the superframe before it, and a lost one is worked out from the last. A call joined in the middle starts with the superframe after the first complete one. Checked against key streams made with openssl and OnAir's own generated calls, not yet against a live recording. |
| **NXDN** | scrambler (15-bit LFSR) | The scrambler seed is your 15-bit key. The cipher type and key id come from the call. The scrambler covers the 49 vocoder bits of each voice frame (after error correction) and starts again with every superframe, so a lost frame or a late entry does no harm. Checked against OnAir's own generated calls, not yet against a live recording. DES and AES calls stay encrypted: their start value is not read from the call yet, and the status says *unsupported algorithm*. |
| **DMR** | **ARC4** (enhanced privacy, PI header algorithm 0x21: 5 byte key), AES-128 / AES-256 (ETSI TS 102 361-4 framing), **Hytera-BP** (Hytera Basic Privacy: 5, 16 or 32 byte key), **Hytera-Enhanced** (Hytera Enhanced Privacy: 5 byte key + message indicator), **Motorola-BP** (Motorola Basic Privacy: key number 1 to 255) | None of these DMR privacy schemes is an ETSI standard as deployed; the ARC4, Hytera and Motorola-BP key streams follow the open-source DSD-FME (ISC licence, credited in THIRD_PARTY.md and the in-app Credits). You enter your own key in hex; OnAir never searches for or recovers a key. **Status:** ARC4 calls are decrypted live (5.4): the PI header gives the key id and message indicator, the key stream is applied to the 49 vocoder bits of every frame after error correction, before the codec; a call whose PI header was missed starts from the message indicator the voice bursts carry (late entry). A key without a key id fits any call; when the call's key id is not known and several different keys fit, none is used. Checked against reference values of an independent RC4 with the DSD-FME structure, not yet against a live recording. AES and the two Hytera types are not yet applied to live DMR audio. **Motorola-BP** calls (privacy flag, manufacturer 0x10, no PI header) are decrypted live with the key number of your own radios. Enter it in decimal, or enter its 16 bit value as exactly 4 hex digits. Such a call never says which key it uses: a key bound to its talkgroup, radio or colour code is used first, and when several different keys fit none is used. A call joined in the middle starts after two voice superframes, once it is clear that it is not enhanced privacy. Checked against the values and method of open-source decoders and OnAir's own generated calls, not yet against a live recording. |
| **dPMR** | scrambler | The dPMR cipher field is not yet parsed by the receiver; detection/skip is unchanged for now. |

OnAir implements **only ciphers with public specifications and standard primitives** (RC4, DES per FIPS 46-3, AES per FIPS 197,
OFB per SP 800-38A, the published 15-bit scrambler). It **never** implements restricted or secret algorithms such as TETRA
TEA1-4. Where a vendor's framing is not public, that is stated above rather than reverse-engineered.

The cipher code is validated against public known-answer vectors (RC4, DES) and, for the per-call path, against OnAir's own
**synthetic** encrypted frames — never against captured traffic. See `tests/voicekeys/test_voice_keys.cpp`.

## The Keys window

Open **Decode > Voice keys** (or press **Add key...** next to "encrypted: add your key" in a voice panel). The first time, a notice asks you to confirm you only use channels you are authorised to listen to; nothing works before that. The window shows *keys locked / unlocked*, asks for the passphrase when the passphrase fallback is in use, shows keys masked (press Reveal to see one), imports from CSV with a preview, exports (plain CSV with a warning, or locked with a passphrase) and has a Clear all button with confirmation. Use it to add, edit, delete, enable/disable, import and export keys. Each key has:

- a **name** (shown in the status line, e.g. *decrypted with key "club net"*),
- a **protocol** (DMR / P25 / NXDN / dPMR, or *any*),
- an **algorithm** (RC4, DES-OFB, AES-128-OFB, AES-256-OFB, scrambler, Hytera-BP, Hytera-Enhanced, Motorola-BP),
- the **key** itself, entered as hex and validated for the algorithm's length (RC4 any length; DES 8 bytes; AES-128 16; AES-256 32; scrambler a 15-bit seed, so the first hex digit is 0–7; Motorola-BP is the key number in decimal, 1 to 255),
- optional **associations** — key id, algorithm id, talkgroup, unit id, NAC (P25), colour code (DMR) — used to pick the key for a call automatically. On DMR a key without a key id is used when no key names the id of the call; a call joined in the middle, or whose PI header was missed, starts as soon as its voice has carried the message indicator (about a second).

### How a key is chosen for a call

1. If the call carries a **key id** (P25/NXDN), only the enabled keys whose associations match it are used — normally exactly one.
2. If the call carries **no key id** (other than on DMR, where a key is used only when it is the one that fits), OnAir tries your **enabled list for that protocol, in the order you stored it**. This is the
   only "trying" OnAir ever does; it is your own small list, never the whole key space, and the window tells you it is happening.
3. Nothing is tried, and nothing is decrypted, until you accept the first-use legal notice.

**Wrong-key detection** is advisory only: if the decoded vocoder frames look like noise (frame-error / FEC / CRC sanity), the
status shows *key mismatch*. OnAir never responds to a mismatch by trying other keys against the traffic.

Per-call status text: **encrypted: add your key** / **decrypted with key *name*** / **key mismatch** / **clear**.

### Import / export (CSV)

Columns (a header row is optional; `#` lines are comments):

```
name,protocol,algorithm,key,keyid,algid,talkgroup,unit,nac,cc,enabled
club net,DMR,AES-256-OFB,00112233…ff,,,101,,,1,1
sar,P25,AES-256-OFB,00112233…ff,3,0x84,,,0x293,,1
works radios,DMR,Motorola-BP,17,,,101,,,1,1
```

## Storage and privacy

- Keys are stored **locally only**, encrypted at rest with AES-256-CTR and an HMAC-SHA256 integrity tag.
- The encryption (master) key comes from the **OS keychain** when a provider is installed — macOS Keychain, Windows DPAPI /
  Credential Manager, Linux libsecret — via `voicekeys::setSecretProvider()`. When no keychain is available, the store falls back
  to a file encrypted by a **passphrase you type** (PBKDF2-HMAC-SHA256, 200 000 rounds). A wrong passphrase or any tampering fails
  the integrity check with a clear error.
- Keys are **never** uploaded, and never written to logs, crash reports, bug-report zips, IQ metadata, the remote-control API or the
  web server. Web sessions never see or use keys. The key store is a process-global in `core`; the web and API layers do not read it.

## For developers

- `core/include/dect2/voicekeys/voice_keys.h` — the key model, the store (`voicekeys::store()`), matching and CSV.
- `core/include/dect2/voicekeys/voice_crypto.h` — RC4, DES, OFB, the 15-bit scrambler.
- `core/include/dect2/voicekeys/voice_decrypt.h` — the per-call `Decryptor` and `lookupForCall()`.
- `core/include/dect2/voicekeys/key_guard.h` — which file names count as key material (never zipped into a bug report).
- `app/keys/` — the Keys window; `app/platform/keychain_*` — the OS keychain providers (macOS Keychain, Windows Credential Manager, Linux libsecret).
- `core/include/dect2/voicekeys/key_persist.h` — encrypt-at-rest, the keychain provider hook, CSV-independent (de)serialization.

A receiver that has detected encryption looks up the user's key for the call and applies the key stream to the vocoder's data bits, never to the
coded bits on the air: P25 takes a superframe's key stream from `Decryptor::p25Superframe()` and applies it with `voicefec::imbeXor88()`; DMR and
NXDN use the `data49` hook of the AMBE decoder. With no matching key nothing is built and the call is reported and skipped.
See the P25 (`core/src/p25/p25_rx.cpp`) and NXDN (`core/src/nxdn/nxdn_rx.cpp`) receivers for the reference wiring.
