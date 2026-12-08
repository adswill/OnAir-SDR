#pragma once
#include "dect2/common/ring.h"
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {
namespace dvbcid {

constexpr int kFrameBits = 244, kUwBits = 22, kHalf = 111, kData = 69, kParity = 42, kRepeat = 4, kChips = 4096, kSps = 8;
constexpr double kOffsetHz = 220.0;

double chipRate(double hostSymbolRate);
double psdBelowHostDb(double hostSymbolRate);
const std::vector<uint8_t>& chipSequence();

uint8_t checkDigits(uint64_t guid);
std::string guidText(uint64_t guid);
std::string guidMac(uint64_t guid);

struct Field { int contentId = 0; uint32_t info = 0; };
struct Frame {
    uint64_t guid = 0;
    Field fields[2];
    bool second = false;
    int corrected = 0;
    int scrambler = 0;
};

std::vector<uint8_t> buildFrame(uint64_t guid, const Field fields[2], bool second);
bool parseFrame(const uint8_t* bits244, Frame& out);
std::vector<uint8_t> spreadFrames(const std::vector<std::vector<uint8_t>>& frames, uint8_t& diff);

struct Report {
    bool haveGuid = false;
    uint64_t guid = 0;
    bool have[13] = {false};
    uint32_t fields[13] = {0};
    void add(const Frame& f);
    void setPosition(double latitude, double longitude);
    void setTelephone(const std::string& number);
    void setUserText(const std::string& text);
    std::vector<std::vector<Field>> frameFields() const;
    bool latitude(double& deg) const;
    bool longitude(double& deg) const;
    std::string telephone() const;
    std::string userText() const;
    bool hasText() const;
};

std::vector<cf32> modulate(const std::vector<uint8_t>& chips, double freqHz, double chipRateHz, double clockPpm = 0, double phase = 0);

class Tap {
public:
    Tap(double inputRateHz, double chipRateHz);
    bool usable() const { return ok_; }
    void process(const cf32* x, size_t n, double hostCenterHz, std::vector<cf32>& out);
private:
    double fs_, fsOut_;
    bool ok_ = false;
    int dec_ = 1;
    std::vector<float> taps_;
    std::vector<cf32> hist_;
    double phase_ = 0;
    double frac_ = 0;
    cf32 last_{0, 0};
    std::vector<cf32> dsBuf_;
    size_t decCount_ = 0;
};

struct Stats {
    bool acquired = false;
    uint64_t searches = 0;
    double offsetHz = 0;
    float snrDb = 0;
    uint64_t bits = 0, frames = 0, badFrames = 0;
    double clockPpm = 0;
    Report report;
};

class Rx {
public:
    explicit Rx(double chipRateHz, bool async = false);
    ~Rx();
    void push(const cf32* x, size_t n, std::vector<Frame>& out);
    Stats stats() const;
    void reset();
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}
}
