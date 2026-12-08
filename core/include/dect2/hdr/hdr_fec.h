#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 { namespace hdr {

constexpr int kFftFm = 2048, kCpFm = 112, kSymFm = kFftFm + kCpFm;
constexpr int kFftAm = 256, kCpAm = 14, kSymAm = kFftAm + kCpAm;
constexpr int kBlk = 32;
constexpr double kRateFm = 744187.5;
constexpr double kRateAm = 744187.5 / 16;
constexpr int kP1LenFm = 146176;
constexpr int kP1EncFm = kP1LenFm * 5 / 2;
constexpr int kPidsLen = 80;
constexpr int kPidsEncFm = kPidsLen * 5 / 2;
constexpr int kP1LenAm = 3750;
constexpr int kP3LenMa1 = 24000;
constexpr int kP3LenMa3 = 30000;
constexpr int kPmBlock = 32 * 720;
constexpr int kAmCols = 25;
constexpr int kDiversityAm = 18000 * 3;

uint8_t crc8(const uint8_t* p, size_t n);
uint16_t fcs16(const uint8_t* p, size_t n);
constexpr uint16_t kFcsGood = 0xF0B8;
void appendFcs(std::vector<uint8_t>& frame);
uint16_t crc12(const uint8_t* bits);
void putCrc12(uint8_t* bits80);

void scramble(uint8_t* bits, size_t n);

struct ConvCode { int k; unsigned gen[3]; };
extern const ConvCode kCodeFm;
extern const ConvCode kCodeE1;
extern const ConvCode kCodeE2;
void convEncode(const ConvCode& c, const uint8_t* bits, size_t n, uint8_t* out);

class Viterbi {
public:
    void decode(const ConvCode& c, const float* soft, size_t n, uint8_t* out);
private:
    std::vector<float> m0_, m1_;
    std::vector<uint64_t> dec_;
};
int reencodeErrors(const ConvCode& c, const float* soft, const uint8_t* bits, size_t n, int* counted);

extern const uint8_t kPunct25[6];
extern const uint8_t kPunctE1[15];
extern const uint8_t kPunctE2[6];

void rsEncodeHeader(uint8_t* buf96);
bool rsDecodeHeader(uint8_t* buf96, int* corrected);

const std::vector<int>& fmP1Pos();
const std::vector<int>& fmPidsPos();

constexpr int kP3LenMp2 = 2304, kP3LenMp3 = 4608;
extern const uint8_t kPunctP3[6];
class PxDeinterleaver {
public:
    void reset(int frameLen);
    bool push(const float* in, std::vector<float>& out);
    int frameLen() const { return len_; }
private:
    int len_ = 0, n_ = 0, i_ = 0;
    bool ready_ = false;
    std::vector<int> delay_;
    std::vector<float> mem_;
};
class PxInterleaver {
public:
    void reset(int frameLen);
    bool wantsFrame() const;
    void addFrame(const uint8_t* kept);
    void call(uint8_t* out);
private:
    int len_ = 0, n_ = 0;
    int64_t added_ = 0, sent_ = 0;
    std::vector<int> delay_;
    std::vector<uint8_t> ring_;
};

struct AmBit { int elem; int bit; };
struct AmMaps {
    std::vector<AmBit> bl, ml, bu, mu;
    std::vector<AmBit> el, eu;
    std::vector<int> pidsRowL, pidsBitL, pidsRowU, pidsBitU;
    std::vector<int> trainRow[kAmCols];
};
const AmMaps& amMaps();
extern const int kBlDelay[3], kMlDelay[3], kBuDelay[3], kMuDelay[3];
extern const int kElDelay[2], kEuDelay[4];
extern const int kPidsIlDelay[12], kPidsIuDelay[12];

}}
