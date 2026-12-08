#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace dect2 {
namespace ccsds {

constexpr uint32_t kAsm = 0x1ACFFC1D;
std::vector<uint8_t> randomiser(size_t n);
uint16_t crcCcitt(const uint8_t* p, size_t n);

class Rs {
public:
    Rs(int e, int n);
    int k() const { return n_ - 2 * e_; }
    void encode(uint8_t* cw, bool dual) const;
    int decode(uint8_t* cw, bool dual) const;
private:
    int e_, n_;
    std::vector<uint8_t> g_;
};

struct RsLayout { int e = 16, interleave = 1, n = 255; bool dual = true; };
struct Format {
    size_t blockBytes = 0;
    bool rs = false;
    RsLayout layout;
    bool randomised = false;
    size_t frameBytes() const { return rs ? (size_t)layout.interleave * (size_t)(layout.n - 2 * layout.e) : blockBytes; }
    std::string describe() const;
    bool decode(const uint8_t* block, size_t n, std::vector<uint8_t>& frame, int& corrected) const;
};
std::vector<uint8_t> encodeBlock(const Format& f, const std::vector<uint8_t>& frame);
bool findFormat(const std::vector<std::vector<uint8_t>>& blocks, Format& out);

struct Header {
    int version = -1;
    int scid = 0, vcid = 0;
    bool ocf = false;
    int mcCount = -1;
    uint32_t vcCount = 0;
    int firstHeader = -1;
    bool idle() const { return version == 0 ? firstHeader == 0x7FE : vcid == 63; }
    const char* kind() const { return version == 0 ? "TM" : "AOS"; }
};
bool parseHeader(const uint8_t* f, size_t n, Header& h);
std::vector<uint8_t> buildTmFrame(size_t len, int scid, int vcid, int mc, int vc, const std::vector<uint8_t>& data);

}
}
