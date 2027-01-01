// HamDRM transmitter (hfdig_hamdrm.h): the test audio of the HamDRM decoder. A file in a MOT header and body segments, one packet per
// OFDM frame, built at 12 kHz with the decoder's own layout (hfdig_hamdrm_int.h) and brought to 8 kHz. Its output has not been checked
// against another receiver.
#include "dect2/hfdig/hfdig_hamdrm.h"
#include "dect2/common/mathconst.h"
#include "dect2/hfdig/hfdig_gen.h"
#include "dect2/drm/drm_fft.h"
#include "dect2/source/source.h"
#include "hfdig_hamdrm_int.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>

namespace dect2 {

using namespace hamdrm;

static int packetBytes(int mode, int occ, int qam, int prot) {
    return drm::MlcCode(mscParams(qam, prot, (int)layoutOf(mode, occ).msc.size())).infoBits() / 8;
}
int hamdrmSegmentBytes(int mode, int occ, int qam, int prot) {
    // a body segment and its data group are one packet: 3 bytes of packet, 11 of data group
    return packetBytes(std::clamp(mode, 0, 2), std::clamp(occ, 0, 1), std::clamp(qam, 0, 2), std::clamp(prot, 0, 1)) - 14;
}
int hamdrmBodySegments(const HamdrmTxConfig& c, size_t n) {
    const int s = hamdrmSegmentBytes(c.mode, c.occ, c.qam, c.prot);
    return s > 0 ? (int)((n + (size_t)s - 1) / (size_t)s) : 0;
}

namespace {

class Tx : public HfdigTestAudio {
public:
    Tx(const HamdrmTxConfig& c, const std::vector<uint8_t>& file) : c_(c), file_(file), down_(2, 3, kRate, 3500) {
        c_.mode = std::clamp(c_.mode, 0, 2); c_.occ = std::clamp(c_.occ, 0, 1); c_.qam = std::clamp(c_.qam, 0, 2); c_.prot = std::clamp(c_.prot, 0, 1);
        c_.repeats = std::max(1, c_.repeats);
        L_ = &layoutOf(c_.mode, c_.occ);
        fft_ = drm::DrmFft(L_->g.tu);
        code_ = std::make_unique<drm::MlcCode>(mscParams(c_.qam, c_.prot, (int)L_->msc.size()));
        bytes_ = code_->infoBits() / 8;
        segBytes_ = bytes_ - 14;
        nSeg_ = hamdrmBodySegments(c_, file_.size());
        const int K = L_->g.kmax - L_->g.kmin + 1;
        amp_ = (float)(0.35 * std::sqrt(2.0 / K));
        silence(c_.leadSec);
    }
    void generate(float* out, size_t n) override {
        while (buf_.size() < n) next();
        for (size_t i = 0; i < n; i++) { out[i] = buf_.front(); buf_.pop_front(); }
    }

private:
    void silence(double sec) { pendingSilence_ += (int)(sec * kRate); }

    // a data group cut into packets
    void send(const Group& g) {
        const std::vector<uint8_t> d = packGroup(g, groups_++);
        const size_t room = (size_t)bytes_ - 3;
        for (size_t a = 0; a < d.size();) {
            size_t n = std::min(room, d.size() - a);
            if (n < room) n = std::min(n, room - 1);   // the length byte of a padded packet takes one place
            queue_.push_back(makePacket(d.data() + a, n, a == 0, a + n == d.size(), cont_++, bytes_));
            a += n;
        }
    }

    // one transmission: the header twice (a receiver may still be locking on), the body, then the header while the interleaver empties
    void plan() {
        const bool drop = c_.dropEvery > 0 && round_ == 0;
        Group h;
        h.type = kGroupHeader; h.tid = c_.transportId; h.last = true;
        h.data = headerData(file_.size(), c_.name);
        send(h); send(h);
        for (int i = 0; i < nSeg_; i++) {
            if (drop && i % c_.dropEvery == c_.dropEvery - 1) continue;
            Group b;
            b.type = kGroupBody; b.tid = c_.transportId; b.seg = i; b.last = i == nSeg_ - 1;
            const size_t a = (size_t)i * (size_t)segBytes_, e = std::min(file_.size(), a + (size_t)segBytes_);
            b.data.assign(file_.begin() + (long)a, file_.begin() + (long)e);
            send(b);
        }
        const size_t end = queue_.size() + kLongDepth + 1;
        while (queue_.size() < end) send(h);
    }

    void next() {
        std::vector<float> re;
        if (pendingSilence_ > 0) {
            const int n = std::min(pendingSilence_, 1200);
            re.assign((size_t)n, 0.f);
            pendingSilence_ -= n;
            n12_ += n;
        } else {
            if (queue_.empty()) plan();
            frame(queue_.front(), re);
            queue_.pop_front();
            if (queue_.empty()) {   // the transmission is over
                silence(c_.pauseSec);
                history_.clear();
                if (++txInRound_ >= c_.repeats) { txInRound_ = 0; round_++; }
            }
        }
        std::vector<float> o;
        down_.process(re.data(), re.size(), o);
        buf_.insert(buf_.end(), o.begin(), o.end());
    }

    void frame(const std::vector<uint8_t>& packet, std::vector<float>& re) {
        const Geometry& g = L_->g;
        const int W = g.kmax - g.kmin + 1;
        std::vector<cf32> cells(L_->pilot);
        auto at = [&](int s, int k) -> cf32& { return cells[(size_t)s * W + (k - g.kmin)]; };
        // FAC
        Fac f;
        f.frame = (int)(count_++ % 3); f.occ = c_.occ; f.qam = c_.qam; f.prot = c_.prot;
        for (int i = 0; i < 3; i++) { const size_t j = (size_t)(f.frame * 3 + i); f.call[i] = j < c_.callsign.size() ? c_.callsign[j] : 0; }
        uint8_t fb[kFacBits];
        facBits(f, fb);
        scramble(fb, kFacBits);
        std::vector<cf32> fc(kFacCells);
        facCode().encode(fb, fc.data());
        for (int i = 0; i < kFacCells; i++) at(L_->fac[(size_t)i].first, L_->fac[(size_t)i].second) = fc[(size_t)i];
        // the packet, then the cell interleaver over the last kLongDepth frames
        std::vector<uint8_t> u((size_t)code_->infoBits(), 0);
        for (size_t i = 0; i < packet.size() * 8; i++) u[i] = (uint8_t)((packet[i / 8] >> (7 - i % 8)) & 1);
        scramble(u.data(), u.size());
        const int N = (int)L_->msc.size();
        std::vector<cf32> coded((size_t)N);
        code_->encode(u.data(), coded.data());
        history_.push_front(std::move(coded));
        if (history_.size() > (size_t)kLongDepth) history_.pop_back();
        const auto& perm = drm::interleavePerm(N, 5);
        for (int i = 0; i < N; i++) {
            const size_t d = (size_t)(i % kLongDepth);
            at(L_->msc[(size_t)i].first, L_->msc[(size_t)i].second) = d < history_.size() ? history_[d][(size_t)perm[(size_t)i]] : cf32(0, 0);
        }
        // OFDM on the audio carriers, the shift continuous in time
        std::vector<cf32> x((size_t)g.tu);
        const double w = 2 * hfdig::kPi * (kCarrier0Hz + c_.offsetHz) / kRate;
        for (int s = 0; s < g.ns; s++) {
            std::fill(x.begin(), x.end(), cf32(0, 0));
            for (int k = g.kmin; k <= g.kmax; k++) x[(size_t)k] = at(s, k);
            fft_.inverse(x.data());
            for (int i = 0; i < g.len(); i++) {
                const cf32 v = x[(size_t)((i - g.tg + g.tu) % g.tu)];
                const double ph = math::wrapPhase(w * (double)(n12_++));
                re.push_back(std::clamp(amp_ * (float)(v.real() * std::cos(ph) - v.imag() * std::sin(ph)), -1.f, 1.f));
            }
        }
    }

    HamdrmTxConfig c_;
    std::vector<uint8_t> file_;
    const Layout* L_ = nullptr;
    drm::DrmFft fft_;
    std::unique_ptr<drm::MlcCode> code_;
    Resampler down_;
    int bytes_ = 0, segBytes_ = 0, nSeg_ = 0;
    float amp_ = 0;
    int pendingSilence_ = 0;
    std::deque<std::vector<uint8_t>> queue_;
    std::deque<std::vector<cf32>> history_;
    int txInRound_ = 0, round_ = 0, groups_ = 0, cont_ = 0;
    uint32_t count_ = 0;
    int64_t n12_ = 0;
    std::deque<float> buf_;
};

} // namespace

std::unique_ptr<HfdigTestAudio> makeHamdrmTx(const HamdrmTxConfig& cfg, const std::vector<uint8_t>& file) {
    return std::make_unique<Tx>(cfg, file);
}

std::unique_ptr<HfdigTestAudio> makeHamdrmTestAudio(const SynthConfig& cfg) {
    HamdrmTxConfig c;
    c.mode = cfg.modeOpt[1] >= 1 && cfg.modeOpt[1] <= 3 ? cfg.modeOpt[1] - 1 : 1;   // 0: B
    c.occ = cfg.modeOpt[2] == 1 ? 0 : 1;                                            // 0: 2.5 kHz
    c.qam = cfg.modeOpt[3] >= 1 && cfg.modeOpt[3] <= 3 ? cfg.modeOpt[3] - 1 : 1;    // 0: 16-QAM
    c.dropEvery = std::max(0, cfg.modeOpt[4]);
    c.repeats = cfg.modeOpt[5] > 0 ? cfg.modeOpt[5] : 2;
    c.offsetHz = cfg.modeVal[0];
    return makeHamdrmTx(c, hamdrmTestPicture());
}

} // namespace dect2
