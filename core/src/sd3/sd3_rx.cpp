// See sd3_rx.h. Link parameters from SatDump (GPL-3.0, Copyright Aang23 and contributors); code written for OnAir.
#include "dect2/common/incognito.h"
#include "dect2/common/timecompat.h"
#include "dect2/dsp/scalar_math.h"
#include "dect2/sd3/sd3_rx.h"
#include "dect2/sd3/sd3_goessd.h"
#include "dect2/sd3/sd3_proto.h"
#include "sd3_demod.h"
#include "dect2/dvbs/dvbs_rx.h"
#include "dect2/dvbs/dvbs_tel.h"
#include "dect2/hrpt/hrpt_proto.h"
#include "dect2/meteor/meteor_proto.h"
#include "dect2/satweak/satweak_soft.h"
#include "dect2/wxsat/wxsat_proto.h"
#include <atomic>
#include <deque>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <thread>

namespace dect2 {

namespace {
using namespace sd3;

constexpr double kPubSec = 0.1;
constexpr double kSyncLost = 6;   // seconds without a good frame

// One background thread for the disk writes, so the demodulator never waits.
class Writer {
public:
    ~Writer() { { std::lock_guard<std::mutex> lk(mu_); stop_ = true; } cv_.notify_all(); if (th_.joinable()) th_.join(); }
    void push(std::string path, std::vector<uint8_t> data) {
        std::lock_guard<std::mutex> lk(mu_);
        if (q_.size() > 2000) return;
        q_.push_back({std::move(path), std::move(data)});
        if (!th_.joinable()) th_ = std::thread([this] { run(); });
        cv_.notify_one();
    }
private:
    void run() {
        std::unique_lock<std::mutex> lk(mu_);
        for (;;) {
            cv_.wait(lk, [&] { return stop_ || !q_.empty(); });
            if (q_.empty()) { if (stop_) return; continue; }
            auto j = std::move(q_.front());
            q_.pop_front();
            lk.unlock();
            std::error_code ec;
            std::filesystem::create_directories(std::filesystem::path(j.first).parent_path(), ec);
            dect2::SaveStream f(j.first, std::ios::binary);
            if (f) f.write((const char*)j.second.data(), (std::streamsize)j.second.size());
            lk.lock();
        }
    }
    std::mutex mu_;
    std::condition_variable cv_;
    std::deque<std::pair<std::string, std::vector<uint8_t>>> q_;
    std::thread th_;
    bool stop_ = false;
};

uint64_t encodedSync(uint32_t sync, bool nrzm) {
    meteor::ConvEncoder e;
    uint64_t v = 0;
    int prev = 0;
    for (int i = 31; i >= 0; i--) {
        int bit = (int)(sync >> i & 1);
        if (nrzm) { prev ^= bit; bit = prev; }      // NRZ-M sits inside the code: the sync word on the air is the differentially coded one (a complement sync with the other start, which the search covers)
        uint8_t a, b;
        e.push(bit, a, b);
        v = v << 2 | (uint64_t)a << 1 | b;
    }
    return v;
}
constexpr uint64_t kCodedMask = (1ull << 52) - 1;     // the code bits that do not depend on the encoder's earlier state

void xform(int t, int a, int b, int& oa, int& ob) {
    if (t & 4) b = -b;
    switch (t & 3) { case 0: oa = a; ob = b; break; case 1: oa = -b; ob = a; break; case 2: oa = -a; ob = -b; break; default: oa = b; ob = -a; break; }
}

// Burst links: every sync word starts one frame, nothing is assumed about the next one.
class BurstDeframer {
public:
    std::function<void(const uint8_t*)> onFrame;
    void configure(uint32_t sync, int frameBits, int tol) { sync_ = sync; bits_ = frameBits; tol_ = tol; frame_.assign((size_t)(frameBits + 7) / 8, 0); reset(); }
    void reset() { sr_ = 0; n_ = 0; have_ = 0; }
    void push(int b) {
        if (n_ > 0) {
            int v = b ^ inv_;
            frame_[(size_t)have_ >> 3] = (uint8_t)(frame_[(size_t)have_ >> 3] | (v << (7 - (have_ & 7))));
            have_++;
            if (--n_ == 0) { if (onFrame) onFrame(frame_.data()); sr_ = 0; }
            return;
        }
        sr_ = (sr_ << 1) | (uint32_t)b;
        have_ = 0;
        const int e0 = __builtin_popcount(sr_ ^ sync_), e1 = 32 - e0;
        if (e0 <= tol_ || e1 <= tol_) {
            inv_ = e0 <= tol_ ? 0 : 1;
            std::fill(frame_.begin(), frame_.end(), 0);
            for (int i = 0; i < 4; i++) frame_[(size_t)i] = (uint8_t)(sync_ >> (24 - 8 * i));
            have_ = 32;
            n_ = bits_ - 32;
        }
    }
private:
    uint32_t sync_ = 0, sr_ = 0;
    int bits_ = 0, tol_ = 0, n_ = 0, have_ = 0, inv_ = 0;
    std::vector<uint8_t> frame_;
};

// Lucky-7 sends short bursts with a 16-bit sync word and no time for a clock loop: correlate the discriminator against the sync word on every sample (as SatDump's demodulator)
// and take the symbols from the burst's own timing.
class Lucky7Burst {
public:
    std::function<void(const uint8_t* bytes39)> onFrame;
    uint64_t tries = 0;
    void configure(double decRate, double sym) {
        sps_ = decRate / sym;
        n_ = (int)std::ceil(kLucky7Bits * sps_) + 2;
        buf_.assign((size_t)n_ * 2, 0.f);
        pos_ = 0; have_ = 0; skip_ = 0;
        edge_.resize((size_t)kLucky7Bits + 1);
        for (int i = 0; i <= kLucky7Bits; i++) edge_[(size_t)i] = (int)std::lround(i * sps_);
    }
    void push(float v) {
        buf_[(size_t)pos_] = buf_[(size_t)pos_ + n_] = v;
        pos_ = (pos_ + 1) % n_;
        if (have_ < n_) have_++;
        if (skip_ > 0) { skip_--; return; }
        if (have_ < n_) return;
        const float* x = &buf_[(size_t)pos_];   // oldest first
        static const int kSync[16] = {-1, -1, 1, -1, 1, 1, -1, 1, 1, 1, -1, 1, -1, 1, -1, -1};
        float corr = 0, mag = 0;
        for (int i = 0; i < 16; i++) {
            float sum = 0;
            for (int k = edge_[(size_t)i]; k < edge_[(size_t)i + 1]; k++) { sum += x[k]; mag += std::fabs(x[k]); }
            corr += (float)kSync[i] * sum;
        }
        if (mag < 1e-9f || std::fabs(corr) < 0.72f * mag) return;
        tries++;
        std::vector<float> sym((size_t)kLucky7Bits);
        float mean = 0;
        for (int i = 0; i < kLucky7Bits; i++) {
            float sum = 0;
            for (int k = edge_[(size_t)i]; k < edge_[(size_t)i + 1]; k++) sum += x[k];
            sym[(size_t)i] = sum / std::max(1, edge_[(size_t)i + 1] - edge_[(size_t)i]);
            mean += sym[(size_t)i];
        }
        mean /= kLucky7Bits;
        const int inv = corr < 0 ? 1 : 0;
        uint8_t by[39] = {};
        for (int i = 0; i < kLucky7Bits; i++) by[i >> 3] = (uint8_t)(by[i >> 3] << 1 | (((sym[(size_t)i] - mean) > 0 ? 1 : 0) ^ inv));
        if (lucky7Frame(by)) { if (onFrame) onFrame(by); skip_ = n_ - 1; }
    }
private:
    double sps_ = 1;
    int n_ = 1, pos_ = 0, have_ = 0, skip_ = 0;
    std::vector<float> buf_;
    std::vector<int> edge_;
};

Mod toMod(int m) { return m == kSd3Bpsk ? Bpsk : m == kSd3Qpsk ? Qpsk : m == kSd3Oqpsk ? Oqpsk : m == kSd3Pm ? Pm : Fsk; }

} // namespace

// ---------------------------------------------------------------------------------------------------------------------------
struct Sd3Receiver::Impl {
    const int P;
    const Sd3ProfileInfo info;
    mutable std::mutex mu;
    // The DVB-S2 links: the frames arrive on the decoder's own thread (s2Field) and change tel, the pictures and the lists that publish() and
    // initImages() use on the analysis thread. Never held while dvb is destroyed: that waits for the thread, which may be waiting for this.
    std::mutex s2Mu;
    std::function<void(const std::string&)> logCb;
    double rate = 0, offset = 0;
    std::atomic<bool> resetReq{false}, clearReq{false}, blocking{false};
    std::atomic<int> linkReq{0}, productReq{-1};
    int linkIdx = 0;
    Sd3Link link{};
    Sd3Telemetry tel, pub;
    std::string saveDir;
    std::mutex dirMu;
    Writer writer;

    Demod dem;
    std::unique_ptr<DvbsReceiver> dvb;

    // table links
    bool simpleQpsk = false;
    int nrzPrev = 0;
    int qdiffPrev = 0, qdiffHave = 0;
    wxsat::Deframer def[4];
    BurstDeframer burst;
    Lucky7Burst luckyB;
    bool burstLink = false;
    int defUse = -1;
    uint64_t codedPat = 0;
    std::vector<int8_t> soft;
    int softSince = 0, xt = 0, slip = 0;
    bool searchLock = false;
    hrpt::Viterbi vit;
    int frameBytes = 0;
    bool mdl = false, gvar = false, geoscan = false, lucky7 = false, spino = false, s2 = false;
    SpinoDeframer spinoDef[2];
    // S2 links
    CaduStream caduS;
    std::unique_ptr<GrbDecoder> grb;
    std::unique_ptr<UhritDecoder> uhrit;
    std::map<int, uint64_t> apidCount;
    uint64_t dvbSeq = 0;
    int dvbState = 0;

    // pictures
    std::map<int, std::shared_ptr<WxImage>> grbImg;
    std::map<int, std::string> grbName;
    std::map<int, uint64_t> grbTouched;
    uint64_t grbClock = 0;
    int shownKey = -1;
    std::shared_ptr<WxImage> im[2];
    bool imgDirty[2] = {false, false};
    uint64_t imgId = 0;
    std::vector<uint16_t> visPx, ir0, ir1, ir2, ir3;
    // GVAR from soft values: every block is found by its 10032 bit synchronisation code (satweak_soft.h)
    satweak::SoftStream gSoft;
    satweak::SoftSync gSync;
    std::vector<satweak::SoftSync::Hit> gHits;
    std::deque<satweak::SoftSync::Hit> gPending;
    int64_t gLastHit = -1, gScan = 0;
    double gHitCfo = 0;                               // where the loops were at the last code: a block that fades ends anywhere
    int gLastId = -1;
    float gWords[13] = {};
    satweak::CounterTracker gCounter;
    satweak::SoftPlane gIr[4], gVis;
    satweak::Reducer gIrRed[4], gVisRed;
    std::vector<uint8_t> gMask;                       // per bit of a block: the scrambler, and the code's inversion (NRZ-S)
    bool sensor = false;                              // GOES sensor data (sd3_goessd.h)
    GoesSdDecoder sdDec;
    uint64_t sdScans = 0;
    double lastGood = 0, lastAcq = 0, tStart = 0, statStart = 0;
    int64_t nIn = 0, nextPub = 0;
    // Rest on noise (sd3_demod.h), in samples of signal: the last good frame and the last wake. After kGiveUp seconds without a
    // frame a wake ends, but only when the carrier line is gone too: near the threshold a signal gives no frames for seconds. A line with no
    // frames is not ours, and left alone for a while, when it is stronger than that of a signal received without trouble (GOES SD at 0 dB: 350,
    // at -5 dB, where no frame comes any more: 34; CDAS at 10 dB: 530, at 7 dB: 92, all at the usual sample rate) or weaker than any we receive.
    static constexpr double kGiveUp = 1, kOurs = 10000;   // Hz around the last signal
    double goodOff = 0;
    // It is decided at every kPiece-th sample of the input, so the caller's blocks make no difference. So is whether a coded sync without good
    // frames is searched for again, every kPubSec.
    static constexpr int64_t kPiece = 1 << 14;
    int64_t lastGoodIn = -1, wokeIn = 0, fedIn = 0;   // fedIn: samples since the last reset
    static constexpr int kInStep = 3;
    int64_t nextLost = 0;
    int64_t lockedIn = -1;                            // the last frame in step (followSync)
    // Such a frame, or a good one, came since the last piece and the last start of the loops, and where the loops were when it began: a signal that
    // fades within a frame has its sync word, and the loops may be on another carrier when the frame ends
    bool seenHere = false;
    double seenCfo = 0, beginCfo = 0, endCfo[4] = {};
    int inStep[4] = {};                               // sync words in a row where they should be, of each deframer
    uint64_t hitsWere[4] = {};
    int64_t pieceAt() const { return nIn - nIn % kPiece; }
    std::atomic<uint64_t> worked{0};
    float levelAcc = 0;
    uint64_t levelN = 0;

    explicit Impl(int p) : P(std::clamp(p, 0, (int)kSd3NumProfiles - 1)), info(sd3Profile(P)) { tel.profile = pub.profile = P; }

    void say(const std::string& s) { if (logCb) logCb(std::string("sd3 ") + info.id + ": " + s); }

    std::shared_ptr<WxImage> mk(int w, int c, const char* n) {
        auto i = std::make_shared<WxImage>();
        i->name = n; i->width = w; i->channels = c; i->id = ++imgId;
        return i;
    }

    void initImages() {
        im[0].reset(); im[1].reset();
        if (P == kSd3Gvar) { im[0] = mk(kGvarIrWidth, 1, "Imager visible (reduced)"); im[1] = mk(kGvarIrWidth / 2, 4, "Imager infrared"); }
        if (P == kSd3GoesSd) { im[0] = mk(kSdIrWidth, 1, "Imager visible (reduced)"); im[1] = mk(kSdIrWidth / 2, 4, "Imager infrared"); }
        grbImg.clear(); grbName.clear(); grbTouched.clear();
        tel.lines = 0;
    }

    void setLineChan(int w, int idx, int c, const uint8_t* px) {
        if (!im[w] || idx < 0 || idx > 20000) return;
        WxImage& I = *im[w];
        if ((size_t)idx >= I.line.size()) I.line.resize((size_t)idx + 1);
        auto ln = std::make_shared<WxLine>();
        ln->idx = idx;
        if (I.line[(size_t)idx]) ln->px = I.line[(size_t)idx]->px; else ln->px.assign((size_t)I.width * (size_t)I.channels, 0);
        std::memcpy(&ln->px[(size_t)c * (size_t)I.width], px, (size_t)I.width);
        I.line[(size_t)idx] = ln;
        I.lines = std::max(I.lines, idx + 1);
        tel.lines = (uint64_t)I.lines;
        imgDirty[w] = true;
    }

    ~Impl() { dvb.reset(); }   // its thread writes to the members declared after it

    void setup() {
        dvb.reset();   // first: its thread uses the decoders and the lists that are set up again below
        linkIdx = std::clamp(linkReq.load(), 0, sd3LinkCount(P) - 1);
        link = sd3LinkAt(P, linkIdx);
        tel.link = pub.link = linkIdx;
        tel.satName = link.name;
        mdl = P == kSd3Mdl; gvar = P == kSd3Gvar; geoscan = P == kSd3Geoscan; lucky7 = P == kSd3Lucky7; spino = P == kSd3Spino;
        s2 = P == kSd3Grb || P == kSd3Uhrit;
        frameBytes = (link.frameBits + 7) / 8;
        simpleQpsk = !link.conv && (link.mod == kSd3Qpsk || link.mod == kSd3Oqpsk) && !link.nrzm;
        auto frameCb = [this](const uint8_t* f) { onFrame(f); };
        for (int k = 0; k < 4; k++) {
            def[k].onFrame = [this, k](const uint8_t* f) { followSync(k); onFrame(f); };
            def[k].configure(link.sync, 32, link.frameBits, 3, 9);
            inStep[k] = 0; hitsWere[k] = 0;
        }
        defUse = -1;
        // MDL frames carry no check of their own and a 32 bit word within three errors turns up in noise several times a second: a frame
        // counts only when the next sync word follows it where it should
        if (mdl) for (auto& d : def) { d.configure(0x0BEBCC80u, 32, 464 * 8, 3, 5); d.setConfirm(true); }
        if (gvar) { def[0].configure(kGvarSync, 64, kGvarBytes * 8, 6, 14, false); gvarSoftSetup(); }
        sensor = P == kSd3GoesSd;
        if (sensor) {
            sdDec.reset();
            sdDec.onLine = [this](int ch, int row, const uint8_t* px) { if (ch == 0) setLineChan(0, row, 0, px); else setLineChan(1, row, ch - 1, px); };
            sdDec.onNewImage = [this]() { initImages(); };
            sdDec.onScan = [this](const uint8_t* f, int n) { logFrame(f, (size_t)n, true); };
        }
        if (geoscan) def[0].configure(0x930B51DEu, 32, (kGeoscanData + 4) * 8, 4, 8, true);
        burstLink = geoscan || P == kSd3Erminaz;
        if (burstLink) { burst.onFrame = frameCb; burst.configure(link.sync, link.frameBits, 4); }
        codedPat = encodedSync(link.sync, link.nrzm);
        soft.clear(); softSince = 0; searchLock = false; vit.reset(); xt = 0; slip = 0;
        nrzPrev = 0; qdiffHave = 0; qdiffPrev = 0;
        spinoDef[0].reset(); spinoDef[1].reset();
        spinoDef[0].onFrame = spinoDef[1].onFrame = [this](const std::vector<uint8_t>& f) { logFrame(f.data(), f.size(), true); tel.blocksOk++; markGood(); };
        caduS.configure(kGrbCadu);
        tel.symbolRate = pub.symbolRate = link.sym;
        apidCount.clear();
        if (s2) {
            if (P == kSd3Grb) {
                grb = std::make_unique<GrbDecoder>();
                grb->onLine = [this](int apid, int w, int h, int y, const uint8_t* px) { grbLine(apid, w, h, y, px); };
                grb->onProduct = [this](int apid, const std::string& n) { grbName[apid] = n; };
                grb->onFile = [this](const std::string& n, const std::vector<uint8_t>& d) { saveFile("meta/" + n, d); tel.files++; };
                grb->onPacket = [this](const Packet& p) { apidCount[p.apid]++; };
            } else {
                uhrit = std::make_unique<UhritDecoder>();
                uhrit->onFile = [this](const std::vector<uint8_t>& f, int vc, int apid) { xritFile(f, vc, apid); };
                uhrit->onPacket = [this](const Packet& p) { apidCount[p.apid]++; };
            }
            if (rate > 0) {
                dvb = std::make_unique<DvbsReceiver>();
                dvbSeq = 0; dvbState = 0;
                dvb->configure(rate);
                dvb->setStandardHint(2);
                dvb->setSymbolRate(link.sym);
                dvb->setRollOff(link.rrc);
                dvb->setBlocking(blocking.load());
                if (offset != 0) dvb->selectCarrier(true, offset);
                dvb->setDataFieldCallback([this](const uint8_t* bb, size_t n, int, int, bool, int) { s2Field(bb, n); });
                dvb->setLogCallback([this](const std::string& s) { say(s); });
            }
        } else if (rate > 0) {
            dem.everyLink = P == kSd3Sband || P == kSd3Cda || mdl || gvar;
            dem.canRest = P == kSd3Cdas || P == kSd3GoesSd || (dem.everyLink && link.mod != kSd3Fsk);
            dem.onRestart = [this](double cfo) { seenHere = false; for (int k = 0; k < 4; k++) { endCfo[k] = cfo; def[k].reset(); inStep[k] = 0; hitsWere[k] = 0; } defUse = -1; nrzPrev = 0; qdiffHave = 0; soft.clear(); softSince = 0; searchLock = false; if (gvar) gvarRestart(); };
            dem.onWake = [this]() { wokeIn = pieceAt(); };
            if (dem.canRest) { lastGoodIn = -1; lockedIn = -1; lastGood = 0; fedIn = 0; nextLost = nIn; }   // the state shown does not outlive a reset
            dem.configure(rate, link.sym, toMod(link.mod), link.rrc);
            dem.setOffset(offset);
            if (lucky7) {
                luckyB.configure(dem.decRate, link.sym);
                dem.onFsk = [this](float f) { luckyB.push(f); };
                luckyB.onFrame = [this](const uint8_t* by) { tel.blocksOk++; markGood(); tel.lastText = lucky7Kind(by + 2); logFrame(by + 2, 35, true); };
            } else dem.onFsk = nullptr;
        }
        statStart = steadyNowSec();
    }

    void s2Field(const uint8_t* bb, size_t n) {
        if (n <= 10) return;
        std::lock_guard<std::mutex> lk(s2Mu);
        caduS.push(bb + 10, n - 10, [this](const uint8_t* c) {
            int scid, vcid; frameIds(c, kGrbCadu, scid, vcid);
            tel.scid = scid; tel.vcid = vcid;
            if (vcid >= 0 && vcid < 64) tel.vcidFrames[vcid]++;
            tel.blocksOk++;
            if (grb) grb->pushCadu(c);
            if (uhrit) uhrit->pushCadu(c);
            logFrame(c, kGrbCadu, true);
            markGood();
        });
    }

    void saveFile(const std::string& name, const std::vector<uint8_t>& data) {
        std::string dir;
        { std::lock_guard<std::mutex> lk(dirMu); dir = saveDir; }
        if (dir.empty()) return;
        writer.push(dir + "/" + name, data);
        tel.lastFile = name;
    }

    void xritFile(const std::vector<uint8_t>& f, int vc, int apid) {
        tel.files++;
        std::string name = xritAnnotation(f);
        if (name.empty()) { char b[48]; snprintf(b, sizeof b, "vc%d_apid%d_%llu.lrit", vc, apid, (unsigned long long)tel.files); name = b; }
        for (auto& ch : name) if (ch == '/' || ch == '\\' || ch == ':' || (unsigned char)ch < 32) ch = '_';
        tel.lastText = name;
        tel.lastFile = name;
        saveFile("files/" + name, f);
    }

    void grbLine(int apid, int w, int h, int y, const uint8_t* px) {
        auto& ptr = grbImg[apid];
        if (!ptr) { ptr = mk(w, 1, abiProductName(apid).c_str()); ptr->lines = 0; ptr->line.resize((size_t)h); say("picture started: " + std::string(ptr->name)); }
        auto ln = std::make_shared<WxLine>();
        ln->idx = y; ln->px.assign(px, px + w);
        if ((size_t)y < ptr->line.size()) ptr->line[(size_t)y] = ln;
        ptr->lines = std::max(ptr->lines, y + 1);
        grbTouched[apid] = ++grbClock;
        imgDirty[0] = true;
        tel.lines = (uint64_t)ptr->lines;
    }

    void logFrame(const uint8_t* f, size_t n, bool ok) {
        Sd3Frame fr;
        fr.timeSec = steadyNowSec() - tStart;
        frameIds(f, n, fr.scid, fr.vcid);
        fr.bytes = (int)n;
        fr.rsOk = ok;
        char tmp[4];
        for (size_t i = 0; i < std::min<size_t>(n, 24); i++) { snprintf(tmp, sizeof tmp, "%02X", f[i]); fr.hex += tmp; }
        tel.frames.push_back(std::move(fr));
        while (tel.frames.size() > 64) tel.frames.pop_front();
    }

    void markGood() { lastGood = steadyNowSec(); tel.frameLock = true; if (dem.canRest) lastGoodIn = pieceAt(); if (link.rsI > 0 || mdl) { seenHere = true; seenCfo = beginCfo; } }

    // A frame has ended. A sync word turns up in noise now and then, kInStep of them each a frame after the other do not: the loops are on the
    // signal then, also when its frames have no check, or fail it.
    void followSync(int k) {
        inStep[k] = def[k].hits == hitsWere[k] + 1 ? inStep[k] + 1 : 0;
        hitsWere[k] = def[k].hits;
        beginCfo = endCfo[k]; endCfo[k] = dem.currentCfo();
        if (inStep[k] >= kInStep) { lockedIn = pieceAt(); seenHere = true; seenCfo = beginCfo; }
    }

    void onFrame(const uint8_t* f) {
        // GVAR: the 64 bit search is only the fallback for a signal in which the long synchronisation code is not found
        if (gvar && (!gPending.empty() || (gLastHit >= 0 && gSoft.end() - gLastHit < 4 * (int64_t)(kGvarBytes * 8)))) return;
        tel.asmHits++;
        if (gvar) { gvarFrame(f); return; }
        if (mdl) { std::vector<uint8_t> v(f, f + 464); for (auto& b : v) b ^= 0xFF; tel.blocksOk++; logFrame(v.data(), v.size(), true); markGood(); return; }
        if (geoscan) {
            std::vector<uint8_t> v(f, f + kGeoscanData + 4);
            if (geoscanFrame(v.data() + 4)) { tel.blocksOk++; logFrame(v.data() + 4, kGeoscanData, true); markGood(); }
            else tel.blocksBad++;
            return;
        }
        std::vector<uint8_t> v(f, f + frameBytes);
        int fixed = 0;
        const bool ok = decodeFrame(link, v, fixed);
        if (ok) { tel.blocksOk++; tel.rsCorrected += (uint64_t)fixed; markGood(); } else tel.blocksBad++;
        int scid, vcid;
        frameIds(v.data(), v.size(), scid, vcid);
        if (ok && vcid >= 0) { tel.scid = scid; tel.vcid = vcid; if (vcid < 64) tel.vcidFrames[vcid]++; }
        logFrame(v.data(), v.size(), ok);
        if (ok) { std::string dir; { std::lock_guard<std::mutex> lk(dirMu); dir = saveDir; } if (!dir.empty()) saveCadu(v); }
    }

    std::vector<uint8_t> caduBuf;
    void saveCadu(const std::vector<uint8_t>& v) {
        caduBuf.insert(caduBuf.end(), v.begin(), v.end());
        if (caduBuf.size() > 1 << 20) { char b[64]; snprintf(b, sizeof b, "frames/%s_%llu.cadu", link.id, (unsigned long long)tel.blocksOk); saveFile(b, caduBuf); caduBuf.clear(); }
    }

    void gvarFrame(const uint8_t* fin) {
        std::vector<uint8_t> f(fin, fin + kGvarBytes);
        gvarScramble(f.data());
        const GvarBlock b = gvarHeader(f.data());
        if (b.id < 0 || b.id > 11) { tel.blocksBad++; return; }
        tel.blocksOk++;
        markGood();
        logFrame(f.data(), 64, b.crcOk);
        const int counter = gvarCounter(f.data());
        if (counter < 0) return;
        if (b.id == 1 || b.id == 2) {
            const int words = gvarIrWords(f.data());
            ir0.resize(kGvarIrWidth); ir1.resize(kGvarIrWidth); ir2.resize(kGvarIrWidth); ir3.resize(kGvarIrWidth);
            gvarIrPixels(f.data(), words, ir0.data(), ir1.data(), ir2.data(), ir3.data());
            std::vector<uint8_t> a(kGvarIrWidth / 2), c(kGvarIrWidth / 2);
            for (int i = 0; i < kGvarIrWidth / 2; i++) { a[(size_t)i] = (uint8_t)(ir0[(size_t)i * 2] >> 2); c[(size_t)i] = (uint8_t)(ir2[(size_t)i * 2] >> 2); }
            setLineChan(1, counter, (b.id - 1) * 2, a.data());
            setLineChan(1, counter, (b.id - 1) * 2 + 1, c.data());
        } else if (b.id == 3 || b.id == 7) {
            visPx.resize(kGvarVisWidth);
            gvarVisPixels(f.data(), visPx.data());
            std::vector<uint8_t> a(kGvarIrWidth);
            for (int i = 0; i < kGvarIrWidth; i++) a[(size_t)i] = (uint8_t)(visPx[(size_t)i * 4] >> 2);
            setLineChan(0, counter * 2 + (b.id == 7 ? 1 : 0), 0, a.data());
        }
    }

    void gvarSoftSetup() {
        if (gMask.empty()) {
            std::vector<uint8_t> z((size_t)kGvarBytes, 0);
            gvarScramble(z.data());
            gMask.resize((size_t)kGvarBytes * 8);
            for (size_t i = 0; i < gMask.size(); i++) gMask[i] = (uint8_t)((z[i >> 3] >> (7 - (i & 7)) & 1) ^ 1);
            gSync.configure(satweak::differentialPattern(gvarPreambleBits(), true));
        }
        gvarRestart();
        gScan = 0;
        for (float& v : gWords) v = 0;
        gCounter.configure(11, kGvarLines + 1);
        gvarSoftPlanesReset();
    }
    // the symbols that follow are not the next ones: what was there before a rest does not end a block
    void gvarRestart() { gSoft.clear(); gSync.reset(); gPending.clear(); gLastHit = -1; gLastId = -1; }
    void gvarSoftPlanesReset() {
        for (auto& q : gIr) q.reset();
        for (auto& q : gIrRed) q.configure(2, 2);
        gVis.reset();
        gVisRed.configure(4, 4);
    }

    void gvarProcess() {
        gHits.clear();
        gSync.scan(gSoft, gHits);
        for (const auto& h : gHits) { tel.asmHits++; gPending.push_back(h); gHitCfo = dem.currentCfo(); }
        const int64_t lead = kGvarPreambleBits - 64, full = (int64_t)kGvarBytes * 8;
        while (!gPending.empty()) {
            // Blocks are scrambled with the register the long code comes from, so their fill can match half of it, and before the first
            // real code nothing tells how a real one scores. Each hit therefore waits a block's length and gives way to a far stronger one.
            const auto& first = gPending.front();
            if (gSoft.end() < first.at + full) break;
            bool outdone = false;
            for (const auto& o : gPending) outdone = outdone || (o.at - first.at < full && 0.72f * o.score > first.score);
            if (outdone) { gPending.pop_front(); continue; }
            const int64_t start = first.at + lead;
            int64_t n = full;
            if (gPending.size() > 1) n = std::min(n, gPending[1].at - start);    // blocks differ in length: the next code ends this one
            if (gSoft.end() < start + n) break;
            const auto h = gPending.front();
            gPending.pop_front();
            if (h.at >= gSoft.begin() && n > 2000) gvarSoftBlock(h, (size_t)n);
        }
        const int64_t keep = gPending.empty() ? gSoft.end() - 65536 : std::min(gPending.front().at, gSoft.end() - 65536);
        gSoft.trim(keep - 8);
    }

    void gvarSoftBlock(const satweak::SoftSync::Hit& h, size_t n) {
        const float* sym = gSoft.at(h.at + kGvarPreambleBits - 64);
        const float scale = h.scale();
        std::vector<uint8_t> f((size_t)kGvarBytes, 0);
        for (size_t i = 0; i < n; i++)
            if (((sym[i] < 0) != (sym[(ptrdiff_t)i - 1] < 0)) != (gMask[i] != 0)) f[i >> 3] |= (uint8_t)(0x80 >> (i & 7));
        // the header is sent three times: the soft values of the three are added before anything is decided
        for (int i = 0; i < 240; i++) {
            float v = 0;
            for (int c = 0; c < 3; c++) {
                const size_t b = 64 + (size_t)(c * 240 + i);
                if (b < n) v += satweak::diffBit(sym + b, scale, gMask[b] != 0);
            }
            for (int c = 0; c < 3; c++) {
                const size_t b = 64 + (size_t)(c * 240 + i);
                if (v > 0) f[b >> 3] |= (uint8_t)(0x80 >> (b & 7)); else f[b >> 3] &= (uint8_t)~(0x80 >> (b & 7));
            }
        }
        const GvarBlock blk = gvarHeader(f.data());
        int id = blk.id;
        const bool close = gLastHit >= 0 && h.at - gLastHit < 2 * (int64_t)(kGvarBytes * 8);
        if (!blk.crcOk && close && gLastId >= 0 && gLastId < 11) id = gLastId + 1;   // blocks 0 - 11 come in order; after 11 anything may
        gLastHit = h.at;
        if (id < 0 || id > 11) { tel.blocksBad++; gLastId = -1; return; }
        if (id < gLastId || gLastId < 0) gScan++;
        gLastId = id;
        tel.blocksOk++;
        markGood();
        seenHere = true; seenCfo = gHitCfo;
        logFrame(f.data(), 64, blk.crcOk);
        if (id < 1 || id > 10) return;

        // the scan line counter and the length of an infrared line, read from every picture block together
        const size_t doc = 98 * 8;
        auto bit = [&](size_t b) { return b < n ? satweak::diffBit(sym + b, scale, gMask[b] != 0) : 0.f; };
        float c[11];
        c[0] = bit(doc + 59);
        for (int i = 0; i < 10; i++) c[i + 1] = bit(doc + 60 + (size_t)i);
        const int counter = gCounter.update(gScan, c);
        if (counter > kGvarLines) return;
        int words = 0;
        for (int i = 0; i < 13; i++) {
            gWords[i] = 0.8f * gWords[i] + bit(i < 3 ? doc + 117 + (size_t)i : doc + 120 + (size_t)(i - 3));
            words = words << 1 | (gWords[i] > 0);
        }
        if (words > 6565 || words < kGvarIrWidth) words = 6530;

        std::vector<uint8_t> half;
        if (id <= 2) {
            std::vector<uint8_t> prevRow;
            for (int k = 0; k < 4; k++) {
                const int ch = (id - 1) * 2 + k / 2;
                satweak::SoftRow r;
                const int width = k == 3 ? 5206 - 60 : kGvarIrWidth;   // the last channel's line is shorter
                satweak::fillRow(r, sym, n, gMask.data(), doc + (size_t)(16 + words * k) * 10, 10, width, 8, scale);
                for (auto& o : gIr[ch].push(counter * 2 + k % 2, std::move(r))) {
                    o.pix.resize((size_t)kGvarIrWidth, o.pix.empty() ? 0 : o.pix.back());
                    const int row = gIrRed[ch].push(o.y, o.pix, half);
                    setLineChan(1, row, ch, half.data());
                }
            }
        } else {
            satweak::SoftRow r;
            satweak::fillRow(r, sym, n, gMask.data(), 116 * 8 + 6 + 10, 10, kGvarVisWidth, 6, scale);
            for (auto& o : gVis.push(counter * 8 + id - 3, std::move(r))) {
                const int row = gVisRed.push(o.y, o.pix, half);
                setLineChan(0, row, 0, half.data());
            }
        }
    }

    void handleSym(float I, float Q) {
        const float sc = 60.f;
        const int8_t si = dsp::softBit8(I * sc), sq = dsp::softBit8(Q * sc);
        const int mod = link.mod;
        if (spino) { spinoDef[0].push(si > 0); spinoDef[1].push(si <= 0); return; }
        if (gvar) { gSoft.push(I); int b = si > 0; const int d = (b ^ nrzPrev) ^ 1; nrzPrev = b; def[0].push(d); return; }
        if (sensor) { sdDec.push(I); return; }
        if (burstLink) { burst.push(si > 0); return; }
        if (mdl || simpleQpsk) { qpskSimple(si > 0, sq > 0); return; }
        if (link.conv) { convSym(si, sq); return; }
        if (mod == kSd3Qpsk || mod == kSd3Oqpsk) {       // QPSK with NRZ-M: four-phase differential, as SatDump's QPSKDiff
            const int cur = (si > 0 ? 2 : 0) | (sq > 0 ? 1 : 0);
            if (qdiffHave) {
                const int X1 = qdiffPrev >> 1, Y1 = qdiffPrev & 1, X = cur >> 1, Y = cur & 1;
                int xo, yo;
                if ((X ^ Y) == 1) { xo = Y1 ^ Y; yo = X1 ^ X; } else { xo = X1 ^ X; yo = Y1 ^ Y; }
                def[0].push(yo); def[0].push(xo);
            }
            qdiffPrev = cur; qdiffHave = 1;
            return;
        }
        // BPSK, PM, FSK
        int b = si > 0;
        if (link.nrzm) { const int d = b ^ nrzPrev; nrzPrev = b; b = d; }
        def[0].push(b);
    }

    void qpskSimple(int i, int q) {
        // up to complement the four candidates are (i, q), (!q, i), (q, i), (!i, q)
        if (defUse < 0) {
            def[0].push(i); def[0].push(q);
            def[1].push(!q); def[1].push(i);
            def[2].push(q); def[2].push(i);
            def[3].push(!i); def[3].push(q);
            // a candidate is chosen once it has seen three sync words a frame apart: one sync word within the tolerance turns up in random bits
            // (the wrong phases, or the loops still settling), and a candidate chosen on it never found the frames again (until now every frame
            // of MATS, CHEOPS and Sentinel 6 was lost that way). Until then all four deframers hand on their frames.
            for (int k = 0; k < 4; k++) if (def[k].locked() && def[k].hits >= 3) { defUse = k; for (int j = 0; j < 4; j++) if (j != k) def[j].reset(); break; }
            return;
        }
        if (!def[defUse].locked()) { defUse = -1; for (auto& d : def) d.reset(); qpskSimple(i, q); return; }   // lost (a phase slip): search all four again
        switch (defUse) {
        case 0: def[0].push(i); def[0].push(q); break;
        case 1: def[1].push(!q); def[1].push(i); break;
        case 2: def[2].push(q); def[2].push(i); break;
        default: def[3].push(!i); def[3].push(q); break;
        }
    }

    void convSym(int8_t si, int8_t sq) {
        const bool two = link.mod == kSd3Qpsk || link.mod == kSd3Oqpsk;
        if (searchLock) { convLocked(two, si, sq); return; }
        soft.push_back(si);
        if (two) soft.push_back(sq);
        softSince += two ? 2 : 1;
        const int frameSoft = link.frameBits * 2;
        const int need = 2 * frameSoft + 128;
        if ((int)soft.size() > 3 * need) soft.erase(soft.begin(), soft.begin() + (std::ptrdiff_t)(soft.size() - (size_t)need * 2));
        if (softSince >= frameSoft / 2 && (int)soft.size() >= frameSoft + 128) { softSince = 0; convSearch(); }
    }
    int8_t convCarry = 0;
    bool convHalf = false;
    void convLocked(bool two, int8_t si, int8_t sq) {
        if (two) { feedPair(two, si, sq); return; }
        if (!convHalf) { convHalf = true; convCarry = si; return; }
        convHalf = false;
        int oa, ob;
        xform(xt, convCarry, si, oa, ob);
        vitPair(oa, ob);
    }
    void feedPair(bool, int8_t si, int8_t sq) {
        int oa, ob;
        if (!slip) { xform(xt, si, sq, oa, ob); vitPair(oa, ob); return; }
        // half a pair late: (previous Q, I), then the current Q waits
        xform(xt, slipCarry, si, oa, ob);
        slipCarry = sq;
        vitPair(oa, ob);
    }
    int8_t slipCarry = 0;
    void vitPair(int a, int b) {
        vit.push(a, b);
        auto& o = vit.out();
        for (uint8_t bb : o) {
            int d = bb;
            if (link.nrzm) { const int nd = d ^ nrzPrev; nrzPrev = d; d = nd; }
            def[0].push(d);
        }
        o.clear();
    }
    void convSearch() {
        const int nsoft = (int)soft.size();
        for (int s = 0; s < 2; s++) {
            const int np = (nsoft - s) / 2;
            for (int t = 0; t < 8; t++) {
                uint64_t w = 0;
                std::vector<int> hits;
                for (int i = 0; i < np; i++) {
                    int oa, ob;
                    xform(t, soft[(size_t)(2 * i + s)], soft[(size_t)(2 * i + s + 1)], oa, ob);
                    w = w << 2 | (uint64_t)(oa > 0) << 1 | (uint64_t)(ob > 0);
                    if (i >= 31 && __builtin_popcountll((w ^ codedPat) & kCodedMask) <= 7) hits.push_back(i);
                }
                int at = -1;
                for (size_t x = 0; x < hits.size() && at < 0; x++)
                    for (size_t y = x + 1; y < hits.size(); y++) if (hits[y] - hits[x] == link.frameBits) { at = hits[y]; break; }
                if (at < 0) continue;
                searchLock = true; xt = t; slip = s; vit.reset(); def[0].reset(); convHalf = false; slipCarry = 0; nrzPrev = 0;
                const int from = std::max(0, at - 31 - link.frameBits - 40);
                for (int i = from; i < np; i++) {
                    int oa, ob;
                    xform(xt, soft[(size_t)(2 * i + s)], soft[(size_t)(2 * i + s + 1)], oa, ob);
                    vitPair(oa, ob);
                }
                // what follows arrives as new symbols: keep the half pair the replay left
                const bool two = link.mod == kSd3Qpsk || link.mod == kSd3Oqpsk;
                if ((nsoft - s) % 2 == 1) { if (two) slipCarry = soft.back(); else { convHalf = true; convCarry = soft.back(); } }
                soft.clear();
                say("coded sync found, ambiguity " + std::to_string(t) + (s ? " (half slip)" : ""));
                return;
            }
        }
    }

    // A line without frames that is not of a signal of this link. A strong one is a plain carrier or another signal, unless the symbols behind it are
    // clean and change like data: then the framing is only not there yet (an interruption, a test pattern), and it is waited for.
    bool notOurs(double peak) const {
        const bool bpsk = link.mod == kSd3Bpsk;
        const double k = info.sampleRate / dem.decRate, k2 = k * k;   // a wider band holds more noise: the line is weaker
        if (peak < (bpsk ? 20 * k2 : 40 * k2 * k2)) return true;
        const bool clean = dem.turns > 0.3f && dem.snrDb > (bpsk ? 1.2f : 8.f);
        return peak > (bpsk ? 500 : 700) * k2 && !clean;
    }

    void process(const cf32* x, size_t n) {
        if (rate <= 0) return;
        if (s2) { if (dvb) dvb->feed(x, n); }
        else dem.feed(x, n, [this](float I, float Q) { handleSym(I, Q); });
        if (gvar) gvarProcess();
        nIn += (int64_t)n;
        worked.store(dem.worked, std::memory_order_relaxed);
        for (size_t i = 0; i < n; i += std::max<size_t>(1, n / 64)) {
            const float p = std::norm(x[i]);
            if (!sd3::nonFinite(p)) levelAcc += p;
            levelN++;
        }
    }

    // CDAS, GOES SD, GVAR, CDA, MDL and the S-band links. Of all but the first two a line without frames is never left alone: the levels above are not known for each link
    void processResting(const cf32* x, size_t n) {
        while (n > 0) {
            const size_t k = (size_t)std::min<int64_t>((int64_t)n, kPiece - nIn % kPiece);
            process(x, k);
            fedIn += (int64_t)k; x += k; n -= k;
            if (nIn % kPiece == 0) pieceDone();
        }
        if (sensor) tel.blocksOk = sdDec.frames();
    }

    void searchAgain() { searchLock = false; soft.clear(); def[0].reset(); }

    void pieceDone() {
        if (dem.resting) return;
        if (sensor && sdDec.locked()) markGood();
        if (nIn >= nextLost) {
            nextLost = nIn + (int64_t)(rate * kPubSec);
            if (searchLock && (lastGoodIn < 0 || (double)(nIn - lastGoodIn) > kSyncLost * rate)) searchAgain();
        }
        // frames without a check are also found in noise, now and then: only those in step keep the demodulator awake
        const bool checked = !dem.everyLink || link.rsI > 0 || mdl || gvar;   // MDL: with the next sync word behind it; GVAR: after its long code
        const double since = (double)(nIn - std::max({checked ? lastGoodIn : (int64_t)-1, dem.everyLink ? lockedIn : (int64_t)-1, wokeIn})) / rate;
        // a slow link gives a frame in half a second: between two of them nothing is missing yet
        const double frame = dem.everyLink ? link.frameBits * (link.conv ? 2.0 : 1.0) / (link.sym * (link.mod == kSd3Qpsk || link.mod == kSd3Oqpsk ? 2 : 1)) : 0;
        const double late = std::max(kGiveUp / 2, 1.5 * frame), over = std::max(kGiveUp, 2.5 * frame);
        if (lastGoodIn >= 0 && nIn - lastGoodIn <= kPiece) goodOff = dem.currentCfo();
        if (dem.everyLink) {
            if (seenHere) dem.seen(seenCfo);
            seenHere = false;
            dem.turnSec = std::max(kGiveUp / 2, 0.4 + 4 * frame);
        }
        dem.watch = since > late || dem.away() || (!dem.carrierSeen() && std::max(lastGoodIn, lockedIn) < wokeIn);   // or woken by the clock: the carrier is still to be found
        const bool ours = lastGoodIn >= 0 && std::fabs(dem.currentCfo() - goodOff) < kOurs;
        if (since > over && dem.gone >= 2) dem.giveUp(false);
        else if (!dem.everyLink && since > kGiveUp && dem.gone == 0 && !ours && notOurs(dem.linePeak)) dem.giveUp(true);
    }

    void flushKept() {
        dem.flush(fedIn == (int64_t)dem.kept(), [this](float I, float Q) { handleSym(I, Q); });
        if (sensor && !dem.resting) { tel.blocksOk = sdDec.frames(); if (sdDec.locked()) markGood(); }
        worked.store(dem.worked, std::memory_order_relaxed);
    }

    void publish(bool force) {
        if (!force && nIn < nextPub) return;
        nextPub = nIn + (int64_t)(rate * kPubSec);
        DvbsTelemetry d;
        const bool dNew = s2 && dvb && dvb->telemetry(d, dvbSeq);
        std::lock_guard<std::mutex> work(s2Mu);
        const double now = steadyNowSec();
        tel.seq++;
        tel.inputRate = rate;
        tel.timeSec = (double)nIn / std::max(1.0, rate);
        tel.levelDb = levelN ? (float)(10 * std::log10(std::max(1e-12, (double)levelAcc / (double)levelN))) : -200;
        levelAcc = 0; levelN = 0;
        tel.frameLock = tel.blocksOk > 0 && now - lastGood < 3;
        if (!s2) {
            tel.cfoHz = dem.currentCfo();
            tel.snrDb = dem.snrDb;
            tel.carrierLock = dem.carrierLock;
            tel.constellation = dem.cons;
            tel.state = (now - lastGood < 3) ? 3 : (dem.resting ? 0 : tel.asmHits > 0 ? 2 : ((dem.acquired && dem.carrierLock > 0.15f) ? 1 : 0));
            if (!dem.canRest && searchLock && now - lastGood > kSyncLost) searchAgain();   // the others: pieceDone()
            if (!dem.canRest && !searchLock && tel.state < 2 && now - lastAcq > 3 && now - statStart > 3) { dem.reacquire(); lastAcq = now; }
        } else {
            int ds = 0;
            if (dvb) {
                if (dNew) { dvbSeq = d.seq; tel.cfoHz = d.cfoHz; tel.snrDb = (float)d.snrDb; dvbState = d.state; tel.carrierLock = d.state >= 2 ? 1.f : 0.f; if (d.modcod >= 0) { char m[48]; snprintf(m, sizeof m, "MODCOD %d", d.modcod); tel.hint = m; } }
                ds = dvbState;
            }
            tel.state = (now - lastGood < 3) ? 3 : (ds >= 1 ? 1 : 0);
            if (grb) { tel.packets = grb->packets; tel.crcBad = grb->crcBad; if (grb->j2kBad) { char e[160]; snprintf(e, sizeof e, "%llu JPEG 2000 blocks failed: %s", (unsigned long long)grb->j2kBad, grb->lastError.c_str()); tel.hint = e; } }
            if (uhrit) { tel.packets = uhrit->packets; tel.crcBad = uhrit->crcBad; tel.blocksBad = uhrit->frameCrcBad; }
        }
        std::lock_guard<std::mutex> lk(mu);
        // copy-on-write of the pictures for the interface thread (lines are shared)
        if (P == kSd3Grb) {
            int key = productReq.load();
            if (key < 0 || !grbImg.count(key)) { key = -1; uint64_t best = 0; for (auto& kv : grbTouched) if (kv.second > best) { best = kv.second; key = kv.first; } }
            if (key >= 0) {
                auto copy = std::make_shared<WxImage>(*grbImg[key]);
                tel.image = copy;
                tel.selectedProduct = key;
                if (imgDirty[0] || key != shownKey) tel.imageSeq++;
                shownKey = key;
            }
            imgDirty[0] = false;
            tel.products.clear();
            for (auto& kv : grbName) tel.products.push_back({kv.first, kv.second, grbTouched.count(kv.first) ? grbTouched[kv.first] : 0});
        } else {
            for (int w = 0; w < 2; w++) if (im[w] && imgDirty[w]) { (w ? tel.image2 : tel.image) = std::make_shared<WxImage>(*im[w]); imgDirty[w] = false; tel.imageSeq++; }
        }
        tel.apids.clear();
        for (auto& kv : apidCount) tel.apids.emplace_back(kv.first, kv.second);
        std::sort(tel.apids.begin(), tel.apids.end(), [](auto& a, auto& b) { return a.second > b.second; });
        if (tel.apids.size() > 32) tel.apids.resize(32);
        tel.dataValid = true;
        pub = tel;
    }
};

Sd3Receiver::Sd3Receiver(int profile) : p_(std::make_unique<Impl>(profile)) {}
Sd3Receiver::~Sd3Receiver() = default;
int Sd3Receiver::profile() const { return p_->P; }
void Sd3Receiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->logCb = std::move(cb); }

void Sd3Receiver::configure(double r) {
    p_->rate = r;
    p_->tStart = steadyNowSec();
    p_->dvb.reset();   // no frame of the old one may reach the pictures any more
    p_->initImages();
    p_->setup();
}

void Sd3Receiver::setSignalOffset(double hz) {
    p_->offset = hz;
    if (p_->dvb && hz != 0) p_->dvb->selectCarrier(true, hz);
    if (p_->rate > 0 && !p_->s2) p_->dem.setOffset(hz);
}

bool Sd3Receiver::ready() const { return p_->rate > 0; }
void Sd3Receiver::reset() { p_->resetReq.store(true); }
void Sd3Receiver::clearImage() { p_->clearReq.store(true); }

void Sd3Receiver::feed(const cf32* x, size_t n) {
    Impl& I = *p_;
    if (I.rate <= 0) return;
    if (I.linkReq.load() != I.linkIdx) I.setup();
    if (I.resetReq.exchange(false)) {
        I.setup();
        I.tel.asmHits = 0; I.tel.blocksOk = I.tel.blocksBad = 0; I.tel.packets = 0; I.tel.files = 0; I.tel.rsCorrected = 0;
        I.tel.frames.clear();
    }
    if (I.clearReq.exchange(false)) { { std::lock_guard<std::mutex> lk(I.s2Mu); I.initImages(); } if (I.gvar) I.gvarSoftPlanesReset(); if (I.sensor) I.sdDec.resetPicture(); }
    if (I.dem.canRest) I.processResting(x, n); else I.process(x, n);
    I.publish(false);
}

bool Sd3Receiver::telemetry(Sd3Telemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq == lastSeq) return false;
    out = p_->pub;
    return true;
}

void Sd3Receiver::clearResults() { p_->clearReq.store(true); }
uint64_t Sd3Receiver::demodulated() const { return p_->worked.load(); }
void Sd3Receiver::setLink(int index) { p_->linkReq.store(index); }
int Sd3Receiver::link() const { return p_->linkReq.load(); }
void Sd3Receiver::setSaveDir(const std::string& dir) { std::lock_guard<std::mutex> lk(p_->dirMu); p_->saveDir = dir; }
void Sd3Receiver::setProduct(int key) { p_->productReq.store(key); }

void Sd3Receiver::setBlocking(bool b) { p_->blocking.store(b); if (p_->dvb) p_->dvb->setBlocking(b); }

void Sd3Receiver::flush() {
    if (p_->dvb) p_->dvb->flush();
    if (p_->dem.canRest && p_->rate > 0) p_->flushKept();
    p_->publish(true);
}

ModeTuning sd3Tuning(int p) {
    const Sd3ProfileInfo& i = sd3Profile(p);
    const Sd3Link& l = sd3LinkAt(p, 0);
    ModeTuning t;
    t.stdMode = i.family + 2; t.id = i.id; t.name = i.name;
    t.minMhz = 1; t.maxMhz = 12000; t.defMhz = l.mhz > 0 ? l.mhz : (p == kSd3Sband ? 2250 : 1690);
    t.sampleRate = i.sampleRate; t.basebandHz = 0;
    t.bandwidthMhz = (l.sym / 1e6) * 1.5 + 0.02;
    t.minSampleRate = i.minRate;
    t.tuneOffsetHz = (p >= kSd3Geoscan && p <= kSd3Erminaz) ? 50000 : 0;
    t.carrierAtCentre = l.mod == kSd3Pm;
    return t;
}

int sd3LinkForFrequency(int profile, double mhz) {
    int best = -1;
    double bd = 1.0;
    for (int i = 0; i < sd3LinkCount(profile); i++) {
        const double m = sd3LinkAt(profile, i).mhz;
        if (m <= 0) continue;
        const double d = std::fabs(m - mhz);
        if (d <= bd) { bd = d; best = i; }
    }
    return best;
}

} // namespace dect2
