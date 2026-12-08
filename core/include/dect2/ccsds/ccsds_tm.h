// CCSDS telemetry codeblocks (CCSDS 131.0-B) and the transfer frame headers of CCSDS 132.0-B (TM) and 732.0-B (AOS):
// the 255-bit pseudo-randomiser, Reed-Solomon (255,223) and (255,239) in the conventional or dual (Berlekamp)
// representation with symbol interleaving and virtual fill, and recognition of the codeblock format from a few blocks.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2 {
namespace ccsds {

constexpr uint32_t kAsm = 0x1ACFFC1D;    // attached sync marker
// the first n bytes of the pseudo-random sequence x^8 + x^7 + x^5 + x^3 + 1, which is XORed onto a codeblock
std::vector<uint8_t> randomiser(size_t n);
// CRC-16 of the frame error control field
uint16_t crcCcitt(const uint8_t* p, size_t n);

// One Reed-Solomon word of n bytes (shortened from 255 by virtual fill) that corrects e byte errors: e = 16 or 8, 2e < n <= 255.
class Rs {
public:
    Rs(int e, int n);
    int k() const { return n_ - 2 * e_; }
    // cw holds k() information bytes; the 2e check bytes are written behind them
    void encode(uint8_t* cw, bool dual) const;
    // corrects cw in place; the number of bytes corrected, or -1 (cw unchanged) when there are too many errors
    int decode(uint8_t* cw, bool dual) const;

private:
    int e_, n_;
    std::vector<uint8_t> gen_;    // generator polynomial, highest degree first (monic)
};

struct RsLayout {
    int e = 16, interleave = 1, n = 255;
    bool dual = true;
};

// How the bytes behind a sync marker carry a transfer frame.
struct Format {
    size_t blockBytes = 0;        // length of the codeblock; used when there is no Reed-Solomon code
    bool rs = false;
    RsLayout layout;
    bool randomised = false;

    size_t frameBytes() const { return rs ? (size_t)layout.interleave * (size_t)(layout.n - 2 * layout.e) : blockBytes; }
    std::string describe() const;
    // Derandomises and corrects a codeblock. `frame` is filled even when a word cannot be corrected (false is then returned).
    bool decode(const uint8_t* block, size_t n, std::vector<uint8_t>& frame, int& corrected) const;
};

std::vector<uint8_t> encodeBlock(const Format& f, const std::vector<uint8_t>& frame);
// Finds the format that explains a few received codeblocks of equal length.
bool findFormat(const std::vector<std::vector<uint8_t>>& blocks, Format& out);

struct Header {
    int version = -1;             // 0: TM, 1: AOS
    int scid = 0, vcid = 0;
    bool ocf = false;             // TM operational control field flag
    int mcCount = -1;             // TM only
    uint32_t vcCount = 0;
    int firstHeader = -1;         // TM first header pointer
    bool idle() const { return version == 0 ? firstHeader == 0x7FE : vcid == 63; }
    const char* kind() const { return version == 0 ? "TM" : "AOS"; }
};
bool parseHeader(const uint8_t* f, size_t n, Header& h);
// A TM frame of `len` bytes with `data` in the data field and a frame error control field at the end (test signals).
std::vector<uint8_t> buildTmFrame(size_t len, int scid, int vcid, int mc, int vc, const std::vector<uint8_t>& data);

} // namespace ccsds
} // namespace dect2
