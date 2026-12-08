#pragma once
#include "hdr_audio_pdu.h"
#include "hdr_framing.h"
#include "hdr_l2_frame.h"
#include "hdr_lot.h"
#include "hdr_names.h"
#include "hdr_psd.h"
#include "hdr_sis.h"
#include "hdr_tel.h"
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace dect2 { namespace hdr {

class HdcAudio;

struct SigService {
    bool audio = true;
    int number = 1;
    std::string name;
    struct Comp { bool audio; int id; int port; int type; uint32_t mime; int sdType; };
    std::vector<Comp> comps;
};
std::vector<uint8_t> sigTable(const std::vector<SigService>& services);

class L2Decoder {
public:
    L2Decoder();
    ~L2Decoder();
    void reset();
    void resetTransport();
    void setLog(std::function<void(const std::string&)> cb) { log_ = std::move(cb); }
    void setTime(double sec) { now_ = sec; }
    void setAudio(HdcAudio* a) { audio_ = a; }
    void pushPids(const uint8_t* bits);
    void pushTransfer(const uint8_t* bits, int lenBits, int channel);
    void fill(HdrTelemetry& t) const;
    bool lotBytes(int port, int lot, std::vector<uint8_t>& out) const;
    void lot(int port, const uint8_t* p, size_t n);
    uint64_t pciOk(int channel = 0) const { return pciOk_[chan(channel)]; }
    uint64_t pciBad(int channel = 0) const { return pciBad_[chan(channel)]; }

private:
    struct Sis;
    struct Prog;
    struct Fixed;
    struct Lot { HdrLotInfo info; std::vector<std::vector<uint8_t>> frags; std::vector<uint8_t> bytes; };
    void frameProcess(std::vector<uint8_t>& buf, int channel, uint32_t pci);
    size_t fixedData(std::vector<uint8_t>& buf, int channel);
    void hdlcFeed(std::vector<uint8_t>& acc, bool& open, const uint8_t* p, size_t n, int kind, int channel);
    void aasFrame(std::vector<uint8_t>& f, int kind, int channel);
    void aasPacket(uint16_t port, uint16_t seq, const uint8_t* p, size_t n);
    void id3(int program, const uint8_t* p, size_t n);
    void sig(const uint8_t* p, size_t n);
    void cccFrame(std::vector<uint8_t>& f, int channel);
    void sisDecode(const uint8_t* bits);
    Prog& prog(int n);
    void say(const std::string& s) { if (log_) log_(s); }

    std::function<void(const std::string&)> log_;
    double now_ = 0;
    HdcAudio* audio_ = nullptr;
    std::unique_ptr<Sis> sis_;
    std::map<int, Prog> progs_;
    std::vector<HdrDataService> dsds_;
    std::vector<SigService> sigServices_;
    std::vector<uint8_t> sigRaw_;
    std::map<std::pair<int, int>, Lot> lots_;
    uint64_t lotVersion_ = 0;
    std::map<int, std::pair<uint64_t, uint64_t>> portCount_;
    static int chan(int c) { return c < 0 ? 0 : c > 2 ? 2 : c; }
    std::unique_ptr<Fixed> fixed_[3];
    uint64_t pciOk_[3] = {0, 0, 0}, pciBad_[3] = {0, 0, 0}, pdus_ = 0, aasOk_ = 0, aasBad_ = 0, pidsOk_ = 0, pidsBad_ = 0;
    double lastPsd_ = -1e9, lastData_ = -1e9;
};

}}
