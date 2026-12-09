#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/fftutil.h"
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2 {
namespace dvbs {

constexpr int kSfl = 612540, kSosfLen = 270, kSffiLen = 450, kSfHead = kSosfLen + kSffiLen, kCuLen = 90, kSfPilotLen = 36, kSfPilotAfter = 16 * kCuLen, kSfPilotPeriod = kSfPilotAfter + kSfPilotLen;

const char* sfFormatName(int format);
std::vector<float> sfSosfSequence(int i);
std::vector<float> sfPilotSequence(int i);
void sfCodeword(int format, bool out[15]);
int sfDecodeSffi(const float soft[15], float& match);

class SfScrambler {
public:
    explicit SfScrambler(uint32_t n = 0);
    cf32 factor(size_t i) const;
    std::vector<uint8_t> quarter;
};

enum class SfPart { Sosf, Sffi, Pilot, Payload };
SfPart sfPart(size_t k, bool pilots);

std::vector<cf32> sfSosfSymbols(int seq, const SfScrambler& reference);
std::vector<cf32> sfSffiSymbols(int format, const SfScrambler& payload);
std::vector<cf32> sfPilotSymbols(int seq, const SfScrambler& reference, size_t at);

struct SfView {
    bool searching = true;
    bool noneFound = false;
    bool locked = false;
    int format = -1;
    bool pilots = false;
    uint64_t superframes = 0;
    float sosfMatch = 0, sffiMatch = 0;
    uint64_t losses = 0, slips = 0;
    bool carriesPlframes() const { return locked && format >= 0 && format <= 1; }
};

class SfStripper {
public:
    SfStripper();
    void reset();
    void push(const cf32* in, size_t n, std::vector<cf32>& out);
    // The push after search exhaustion must first release the scan tail.
    bool passthrough() const { return view_.noneFound && buf_.empty(); }
    SfView view() const { return view_; }
private:
    cf32 at(uint64_t n) const { return buf_[(size_t)(n - base_)]; }
    size_t heldFrom(uint64_t n) const { const uint64_t e = base_ + buf_.size(); return e > n ? (size_t)(e - n) : 0; }
    void release(uint64_t upto, std::vector<cf32>& out);
    bool releaseLocked(uint64_t limit, std::vector<cf32>& out);
    bool nextSuperframe(uint64_t due, uint64_t& at);
    float sosfMatch(uint64_t p) const;
    void readSuperframe(uint64_t p);
    bool search();
    SfScrambler reference_, payload_;
    std::vector<cf32> sosf_, sosfDiff_, kernel_, work_;
    std::vector<float> pilot_;
    std::vector<cf32> buf_;
    uint64_t base_ = 0, scan_ = 0, budget_ = 0, limit_ = 0, rest_ = 0, start_ = 0;
    bool haveStart_ = false;
    uint32_t misses_ = 0;
    double w_ = 0, corr_ = 0;
    std::unique_ptr<Fft> fft_;
    SfView view_;
};

}
}
