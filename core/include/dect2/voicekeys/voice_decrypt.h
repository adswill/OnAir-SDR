// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Per-call voice decryption with a user-supplied key. A receiver that has detected encryption (the DMR privacy flag, the P25/NXDN cipher
// fields) builds a Decryptor for the call from the key the store matched, then hands each voice frame's bits through decryptFrame() before
// the vocoder. When no key matches, nothing is built and nothing is decrypted — the call is still only reported, exactly as before.
//
// What is and is not public (read voice_keys.h for the full contract):
//   - The cipher primitives and the OFB / RC4 / scrambler keystream generation are from public specifications.
//   - P25 (TIA-102.AAAD) carries the message indicator (MI), algorithm id and key id in the HDU / LDU2. Every superframe (LDU1 + LDU2) has its
//     own MI and key stream (p25Superframe), which covers the 88 data bits of each voice frame, before the FEC was added.
//   - DMR enhanced/basic privacy as deployed by Motorola / Hytera is not published by the makers. The DMR receiver (dmr_rx.cpp) applies the
//     two Motorola schemes public decoders document: enhanced privacy with RC4 (below) and Basic Privacy with the user's key number
//     (motorola_bp.h). Any other method stays encrypted.
//   - Hytera Basic / Enhanced Privacy: from DSD-FME (ISC, credited), hytera.h; applied to 49-bit frames, never searched or recovered.
//   - NXDN / dPMR scramblers (15-bit LFSR) are applied as publicly described. NXDN DES / AES calls are not opened: their IV is not read yet.
// Nothing here tries keys against the traffic or recovers a key. Wrong-key detection is advisory only (frame sanity), never a search.
#pragma once
#include "dect2/voicekeys/voice_keys.h"
#include "dect2/voicekeys/voice_crypto.h"
#include "dect2/voicekeys/hytera.h"
#include <cstdint>
#include <memory>
#include <string>

namespace dect2 {
namespace voicekeys {

enum class DecryptStatus {
    NotEncrypted,   // the call is in the clear
    NoKey,          // encrypted, the user has no matching key: "encrypted: add your key"
    Decrypted,      // a key matched and was applied: "decrypted with key <name>"
    WrongKey,       // a key was applied but the vocoder frames look like noise: "key mismatch"
    Unsupported,    // encrypted with an algorithm/framing OnAir cannot apply (e.g. a restricted algorithm, or an unpublished vendor framing)
};
const char* decryptStatusText(DecryptStatus s);

// One decryptor per active encrypted call. Not thread-safe: it lives on the receiver's feed thread with the call.
class Decryptor {
public:
    // Build from a chosen key. frameBits is how many bits each voice frame hands in: the vocoder's data bits after the FEC (P25 88, DMR / NXDN 49).
    Decryptor(const VoiceKey& key, int frameBits);

    // Load / reload the message indicator or IV for the keystream. P25: the 72-bit MI (9 bytes). DMR/NXDN: whatever the standard carries,
    // left-justified into the block. Call it when the call starts and whenever a fresh MI arrives; the keystream restarts from it.
    void setIv(const uint8_t* iv, size_t n);

    // Decrypt one voice frame in place (bits are one-per-byte, 0/1). Advances the keystream. Returns false only if unsupported.
    bool decryptFrame(uint8_t* bits);

    // The receiver feeds back the vocoder's error metric for the frame it just decoded (e.g. mbelib errs/errs2, or a FEC/CRC fail count).
    // After a few frames this decides WrongKey vs Decrypted. This is display only: it never changes the key or tries another.
    void reportFrameErrors(int errs);

    // Hytera only: call at each DMR voice superframe start (the first of the 18 frames); the IV (setIv) is the 5-byte message indicator
    void startSuperframe() { if (hyt_) hyt_->startSuperframe(); }

    // P25 only: the key stream of one superframe from its message indicator (kP25SuperframeBytes, the start that the standard drops left out);
    // voice frame n (0..17) uses 11 bytes from p25FrameOffset(n). False when the key does not fit (ADP up to 5 bytes, DES 8, AES 16 or 32).
    bool p25Superframe(const uint8_t mi[9], uint8_t* out) const;

    Algorithm algorithm() const { return alg_; }
    DecryptStatus status() const { return status_; }
    const std::string& keyName() const { return name_; }

    // Build the status for the no-key / not-encrypted cases without a Decryptor.
    static std::string statusLine(DecryptStatus s, const std::string& keyName = std::string());

private:
    void keystreamBytes(uint8_t* out, size_t n);
    VoiceKey key_;
    int frameBits_ = 0;
    Algorithm alg_ = Algorithm::None;
    DecryptStatus status_ = DecryptStatus::Decrypted;
    std::string name_, note_;
    // keystream state
    Rc4 rc4_;
    std::unique_ptr<HyteraDecryptor> hyt_;   // Hytera BP / Enhanced: frameBits is 49 (the vocoder bits after FEC), see hytera.h
    Des des_;
    Lfsr15 lfsr_;
    uint8_t iv_[16] = {};
    bool haveIv_ = false;
    // OFB runs block by block; keep the residue of the current block so frames of odd bit lengths stay continuous.
    uint8_t ofbFb_[16] = {};
    uint8_t ofbBuf_[16] = {};
    size_t ofbPos_ = 16;   // 16 = empty, force a fresh block
    // wrong-key heuristic
    int frames_ = 0, badFrames_ = 0;
};

// Convenience: look up the store for this call, build a Decryptor if a key matches, else return the no-key / not-encrypted status.
// `encrypted` is what the receiver already decided from the protocol fields. Returns nullptr in `out` when there is nothing to decrypt.
struct Lookup {
    DecryptStatus status = DecryptStatus::NotEncrypted;
    std::unique_ptr<Decryptor> decryptor;   // non-null only when a key matched
    std::string keyName;
};
Lookup lookupForCall(const CallKeyInfo& info, bool encrypted, int frameBits, const uint8_t* iv = nullptr, size_t ivLen = 0);

// ---- P25 phase 1 superframe (TIA-102.AAAD; the layout as the open-source decoder OP25 has it) ----
// The key stream: one block dropped (RC4 256 bytes, DES 8, AES 16), 11 bytes for the link control (sent clear), then for LDU1 and LDU2 each
// 8 voice frames of 11 bytes, 2 bytes of low speed data and the ninth frame.
constexpr int kP25SuperframeBytes = 11 + 2 * 101;
inline int p25FrameOffset(int n) { return 11 + 101 * (n / 9) + 11 * (n % 9) + (n % 9 == 8 ? 2 : 0); }
// The next superframe's message indicator: 64 steps of the LFSR x^64 + x^62 + x^46 + x^38 + x^27 + x^15 + 1 (the ninth byte becomes 0)
void p25NextMi(uint8_t mi[9]);

// ---- DMR enhanced privacy with RC4 (the PI header's algorithm 0x21, manufacturer 0x10) ----
// Not an ETSI standard. The structure follows the open-source decoder DSD-FME (github.com/lwvmobile/dsd-fme, src/dsd_mbe.c, src/dmr_pi.c,
// ISC licence, credited in THIRD_PARTY.md): RC4 keyed with the 5-byte key followed by the 32-bit message indicator (big-endian), the first 256
// bytes dropped, then 7 bytes per vocoder frame, 18 frames a voice superframe (6 bursts A..F of 3 frames); bit i of the frame's 49 data bits
// is xored with bit 7 - i % 8 of byte i / 8. The next superframe uses the next message indicator (dmrRc4NextMi) and starts again at 256.
// Silence and all-zero frames are not encrypted but use up their 7 bytes. Only with a key the user loaded; nothing is searched.
constexpr int kDmrRc4SuperframeBytes = 18 * 7;
void dmrRc4Superframe(const uint8_t key5[5], uint32_t mi, uint8_t out[kDmrRc4SuperframeBytes]);
uint32_t dmrRc4NextMi(uint32_t mi);   // 32 steps of the LFSR x^32 + x^4 + x^2 + 1 (taps at bits 31, 3 and 1)
// Applies frame f (0..17) of the superframe's key stream to the 49 data bits; false (bits unchanged) for a silence or all-zero frame.
bool dmrRc4ApplyFrame(const uint8_t ks[kDmrRc4SuperframeBytes], int f, uint8_t d49[49]);

} // namespace voicekeys
} // namespace dect2
