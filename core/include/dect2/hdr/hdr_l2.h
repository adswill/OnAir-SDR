#pragma once
#include "hdr_l2_frame.h"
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

constexpr uint32_t kMimePrimaryImage = 0xBE4B7536, kMimeStationLogo = 0xD9C72536, kMimeHdc = 0x4DC66C5A, kMimeText = 0xBB492AAC;
constexpr uint32_t kMimeJpeg = 0x1E653E9C, kMimePng = 0x4F328CA0, kMimeTtnTraffic = 0xFF8422D7, kMimeTtnWeather = 0xEF042E96;
constexpr uint32_t kLotMaxFrags = 2048, kLotMaxBytes = 1u << 20;
const char* mimeName(uint32_t mime);

void hdlcAppend(std::vector<uint8_t>& out, const std::vector<uint8_t>& frame);
std::vector<uint8_t> aasFrame(uint16_t port, uint16_t seq, const std::vector<uint8_t>& payload);
std::vector<uint8_t> id3Tag(const std::string& title, const std::string& artist, const std::string& album, const std::string& genre, int xhdrLot, uint32_t xhdrMime);

struct SigService {
    bool audio = true;
    int number = 1;
    std::string name;
    struct Comp { bool audio; int id; int port; int type; uint32_t mime; int sdType; };
    std::vector<Comp> comps;
};
std::vector<uint8_t> sigTable(const std::vector<SigService>& services);

struct LotFile { int lot; std::string name; uint32_t mime; std::vector<uint8_t> bytes; };
std::vector<std::vector<uint8_t>> lotFragments(const LotFile& f, int repeat);

struct AudioPduSpec {
    int codecMode = 0, streamId = 0, program = 0, progType = 0, access = 0;
    int pduSeq = 0, latency = 0, seq = 0;
    std::vector<int> packetBytes;
    uint8_t fill = 0;
    int psdRoom = 0;
};
int audioPduHeaderBytes(const AudioPduSpec& s);
std::vector<uint8_t> audioPdu(const AudioPduSpec& s, std::vector<uint8_t>& psd);

struct FixedSpec { int subLen = 0; int cccWidth = 10; };
void fixedRegion(const FixedSpec& f, std::vector<uint8_t>& sub, std::vector<uint8_t>& out);
void fixedBlock(std::vector<uint8_t>& hdlc, std::vector<uint8_t>& out);

struct SisConfig {
    std::string callSign = "WONR";
    bool fmSuffix = false;
    std::string name;
    std::string longName;
    std::string slogan;
    std::string message;
    std::string country = "US";
    int facilityId = 0;
    bool location = false;
    double lat = 0, lon = 0; int altM = 0;
    struct Asd { int program, type, access, soundExp; };
    struct Dsd { int type, mime, access; };
    std::vector<Asd> audio;
    std::vector<Dsd> data;
    std::vector<std::pair<int, int>> params;
    std::string alert;
    int alertCategory1 = 0, alertCategory2 = 0, alertFormat = 0;
    std::vector<int> alertLocations;
};
class SisEncoder {
public:
    explicit SisEncoder(const SisConfig& c);
    void next(uint8_t* bits80);
private:
    struct Msg { int id; std::vector<uint8_t> bits; };
    std::vector<Msg> msgs_;
    size_t pos_ = 0;
};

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
