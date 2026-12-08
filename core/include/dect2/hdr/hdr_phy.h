#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2 { namespace hdr {

class L1Sink {
public:
    virtual ~L1Sink() = default;
    virtual void pids(const uint8_t* bits80) = 0;
    virtual bool transfer(const uint8_t* bits, int lenBits, int channel) = 0;
    virtual void blockSync() = 0;
};

struct L1Stats {
    int state = 0;
    double cfoHz = 0;
    float merLower = 0, merUpper = 0;
    double ber = 0;
    int mode = -1;
    int bc = -1;
    uint64_t syncs = 0;
    uint64_t p1Frames = 0, p1Bad = 0;
    std::vector<cf32> constel;
};

class FmRx {
public:
    explicit FmRx(L1Sink* sink);
    ~FmRx();
    void reset();
    void feed(const cf32* x, size_t n);
    int state() const;
    L1Stats stats() const;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

class AmRx {
public:
    explicit AmRx(L1Sink* sink);
    ~AmRx();
    void reset();
    void feed(const cf32* x, size_t n);
    int state() const;
    L1Stats stats() const;
    bool clockPpm(double& ppm);
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

class FmTx {
public:
    FmTx();
    void block(const uint8_t* pm, const uint8_t* px, int bc, int psmi, float amp, std::vector<cf32>& out);
private:
    std::vector<cf32> X_;
    std::vector<float> shape_;
};

struct AmLevels { float pri = 0, sec = 0, ter = 0, pids = 0, ref = 0; };
class AmTx {
public:
    AmTx();
    void block(const uint8_t* pl, const uint8_t* pu, const uint8_t* s, const uint8_t* t, const uint8_t* pids, int bc, const AmLevels& lv, std::vector<cf32>& out,
               bool ma3 = false);
private:
    std::vector<cf32> X_;
    std::vector<float> shape_;
};
cf32 amQam64(int w);
cf32 amQam16(int w);
cf32 amQpsk(int w);

}}
