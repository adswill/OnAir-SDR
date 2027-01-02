// HamDRM / EasyPal decoder (hfdig_hamdrm.h), the on-air format of QSSTV (hfdig_hamdrm_int.h). The 8 kHz audio goes to 12 kHz and to complex
// baseband; the guard interval correlation finds the mode, the symbol timing and the fine frequency; the time reference pilots find the
// frame and the carrier offset. Each frame: the channel from the scattered pilots (interpolated in time, then in frequency), the FAC, then
// the data cells through the cell deinterleaver and the multilevel decoder; one packet per frame builds the MOT header and body segments.
#include "dect2/hfdig/hfdig_hamdrm.h"
#include "dect2/common/mathconst.h"
#include "dect2/drm/drm_fft.h"
#include "hfdig_hamdrm_int.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <deque>
#include <map>
#include <memory>

namespace dect2 {

using namespace hamdrm;

const char* hamdrmModeName(int m) { return m == 0 ? "A" : m == 1 ? "B" : m == 2 ? "E" : "?"; }
double hamdrmOccupancyKhz(int o) { return o == 0 ? 2.3 : 2.5; }
int hamdrmQam(int q) { return q == 0 ? 4 : q == 1 ? 16 : 64; }

namespace {

constexpr int kSearchSymbols = 8;        // symbols the guard interval correlation adds up
constexpr float kSearchMin = 0.45f;      // correlation that counts as a signal (noise: about 0.15)
constexpr float kRefMin = 0.55f;         // time reference pilots found (mean of two frames)
constexpr float kRefKeep = 0.35f;        // ... while locked
constexpr int kLpTaps = 127;
constexpr int kMargin = 3;               // carriers kept on either side for the carrier offset search

struct FileRx {
    uint16_t tid = 0;
    bool haveHeader = false;
    Header hdr;
    std::map<int, std::vector<uint8_t>> head;   // header segments
    int headLast = -1;
    int total = -1;                      // body segments, -1 unknown
    int segSize = 0;                     // bytes of every body segment but the last
    std::map<int, std::vector<uint8_t>> segs;
    std::string callsign;
    int transmissions = 0;
    uint64_t heardIn = 0;                // the lock it was last heard in
    bool done = false;
    uint64_t order = 0;
};

struct Sym {
    int64_t no = 0;                      // symbols since the lock; no % ns is the place in the frame
    std::vector<cf32> y;                 // carriers kmin - margin .. kmax + margin
    float energy = 0;
};

struct Cells { std::vector<cf32> z; std::vector<float> w; };

} // namespace

struct HfdigHamdrm::Impl {
    std::function<void(const std::string&)> log;
    HfdigHamdrmTelemetry tel;
    // front: 8 -> 12 kHz, down to complex baseband, low-pass
    Resampler up{3, 2, 8000.0, 3500.0};
    std::vector<float> a12;
    std::vector<float> lp;
    std::vector<cf32> lpHist;
    int lpPos = 0;
    int64_t nMix = 0;
    // baseband
    std::vector<cf32> bb;
    int64_t bbBase = 0;                  // absolute index of bb[0]
    // the signal
    int state = 0;                       // 0 searching, 1 frame sync, 2 locked
    int mode = -1;
    Geometry g;                          // of the mode, the 2.5 kHz carriers (the widest)
    drm::DrmFft fft[kModes] = {drm::DrmFft(geometry(0, 1).tu), drm::DrmFft(geometry(1, 1).tu), drm::DrmFft(geometry(2, 1).tu)};
    int64_t symStart = 0;                // absolute index of the next symbol (start of its guard interval)
    double cfo = 0;                      // tuning error of the signal
    double phase = 0;                    // of the derotator at sample phaseAt: continuous, so the channel holds from symbol to symbol
    int64_t phaseAt = 0;
    int carOff = 0;                      // whole carriers still in the symbols (frame sync only)
    int64_t symNo = 0, nextFrame = 0;    // symbols read since the lock; first symbol of the frame to decode next
    int misses = 0, occGuess = 1;
    std::deque<Sym> syms;
    std::deque<Cells> il;                // the cell deinterleaver
    int ilKey = -1, newKey = -1;         // parameters in use; others seen in the last frame
    std::unique_ptr<drm::MlcCode> code;
    int codeKey = -1;
    char call[9] = {};
    int callHave = 0;
    std::string callsign;
    std::vector<uint8_t> unit;           // the data group being put together from packets
    bool inUnit = false;
    int continuity = -1;
    uint64_t lockNo = 0;
    bool heardThisLock = false;
    float snrAcc = 0;
    // files
    std::map<uint16_t, FileRx> files;
    uint16_t cur = 0;
    bool haveCur = false;
    uint64_t order = 0, nextFileId = 1;

    Impl() {
        const auto h = hfdig::lowpass(kLpTaps, 1450.0 / kRate, 7.0);
        lp.assign(h.begin(), h.end());
        resetSignal();
    }

    void resetSignal() {
        up.reset();
        a12.clear();
        lpHist.assign(2 * kLpTaps, cf32(0, 0));
        lpPos = 0; nMix = 0;
        bb.clear(); bbBase = 0;
        state = 0; mode = -1; misses = 0;
        syms.clear(); il.clear(); inUnit = false;
    }

    void say(const std::string& s) { if (log) log("HamDRM: " + s); }

    void feed(const float* x, size_t n) {
        tel.audioSamples += n;
        a12.clear();
        up.process(x, n, a12);
        const double w = 2 * hfdig::kPi * kMixHz / kRate;
        for (float v : a12) {
            const double ph = math::wrapPhase(w * (double)(nMix++));
            const cf32 m((float)(v * std::cos(ph)), (float)(-v * std::sin(ph)));
            lpHist[(size_t)lpPos] = m; lpHist[(size_t)(lpPos + kLpTaps)] = m;
            if (++lpPos >= kLpTaps) lpPos = 0;
            const cf32* hv = &lpHist[(size_t)lpPos];
            cf32 s(0, 0);
            for (int k = 0; k < kLpTaps; k++) s += hv[k] * lp[(size_t)(kLpTaps - 1 - k)];
            bb.push_back(s * 2.f);
        }
        run();
        // keep the buffer short
        // during frame sync the last two frames are read again, so they have to stay
        const int64_t keep = state == 0 ? 0 : symStart - bbBase - 400 - (state == 1 ? (int64_t)2 * g.ns * g.len() : 0);
        if (keep > 8192) { bb.erase(bb.begin(), bb.begin() + (long)keep); bbBase += keep; }
    }

    cf32 at(int64_t a) const { return bb[(size_t)(a - bbBase)]; }
    int64_t bbEnd() const { return bbBase + (int64_t)bb.size(); }
    void dropTo(int64_t a) {
        const int64_t drop = std::min<int64_t>((int64_t)bb.size(), std::max<int64_t>(0, a - bbBase));
        bb.erase(bb.begin(), bb.begin() + (long)drop); bbBase += drop;
    }

    // false when there is not enough signal buffered to look
    bool search() {
        int maxL = 0;
        for (int m = 0; m < kModes; m++) maxL = std::max(maxL, geometry(m, 1).len());
        const int64_t need = (int64_t)(kSearchSymbols + 1) * maxL + 8;
        if ((int64_t)bb.size() < need) return false;
        float best = 0;
        int bm = -1, bd = 0;
        cf32 bs(0, 0);
        std::vector<cf32> p;
        std::vector<float> e;
        for (int m = 0; m < kModes; m++) {
            const Geometry gg = geometry(m, 1);
            const int Lm = gg.len(), span = kSearchSymbols * Lm + gg.tg;
            p.assign((size_t)span + 1, cf32(0, 0)); e.assign((size_t)span + 1, 0.f);
            for (int i = 0; i < span; i++) {   // prefix sums
                const cf32 a = bb[(size_t)i], b = bb[(size_t)(i + gg.tu)];
                p[(size_t)i + 1] = p[(size_t)i] + a * std::conj(b);
                e[(size_t)i + 1] = e[(size_t)i] + 0.5f * (std::norm(a) + std::norm(b));
            }
            for (int d = 0; d < Lm; d++) {
                cf32 s(0, 0);
                float en = 0;
                for (int k = 0; k + 1 < kSearchSymbols; k++) {
                    const int a = d + k * Lm;
                    s += p[(size_t)(a + gg.tg)] - p[(size_t)a];
                    en += e[(size_t)(a + gg.tg)] - e[(size_t)a];
                }
                if (en <= 1e-12f) continue;
                const float c = math::mag(s) / en;
                if (c > best) { best = c; bm = m; bd = d; bs = s; }
            }
        }
        if (bm >= 0 && best > kSearchMin) {
            mode = bm;
            g = geometry(bm, 1);
            symStart = bbBase + bd;
            // the guard correlation gives the frequency of carrier 0 modulo one spacing
            const double f = -std::arg(bs) * kRate / (2 * hfdig::kPi * g.tu) - (kCarrier0Hz - kMixHz);
            cfo = f - g.spacing * std::round(f / g.spacing);
            phase = 0; phaseAt = symStart;
            state = 1; symNo = 0;
            syms.clear();
            return true;
        }
        dropTo(bbBase + 4 * maxL);
        return true;
    }

    double derotStep() const { return -2 * hfdig::kPi * (kCarrier0Hz - kMixHz + cfo) / kRate; }

    // the carriers kmin - margin .. kmax + margin of the symbol starting at a
    void symbol(int64_t a, Sym& s) {
        const int back = g.tg / 4;
        const int64_t w0 = a + g.tg - back;
        std::vector<cf32> x((size_t)g.tu);
        const double dw = derotStep();
        phase = math::wrapPhase(phase + dw * (double)(w0 - phaseAt));
        phaseAt = w0;
        cf32 rot((float)std::cos(phase), (float)std::sin(phase));
        const cf32 step((float)std::cos(dw), (float)std::sin(dw));
        for (int i = 0; i < g.tu; i++) { x[(size_t)i] = at(w0 + i) * rot; rot *= step; }
        fft[mode].forward(x.data());
        const int lo = g.kmin - kMargin, hi = g.kmax + kMargin;
        s.y.resize((size_t)(hi - lo + 1));
        s.energy = 0;
        for (int k = lo; k <= hi; k++) {
            const double sp = 2 * hfdig::kPi * k * back / g.tu;   // the window starts `back` samples early: undo its phase slope
            const cf32 v = x[(size_t)((k + g.tu) % g.tu)] * cf32((float)std::cos(sp), (float)std::sin(sp));
            s.y[(size_t)(k - lo)] = v;
            s.energy += std::norm(v);
        }
    }

    cf32 car(const Sym& s, int k) const {
        const int i = k - (g.kmin - kMargin);
        return i >= 0 && i < (int)s.y.size() ? s.y[(size_t)i] : cf32(0, 0);
    }

    // how well the symbol matches the time reference pilots moved by q carriers (differential: a timing slope does not matter)
    float refCorr(const Sym& s, int q) const {
        const Layout& L = layoutOf(mode, 0);
        cf32 sum(0, 0);
        float e = 0;
        for (size_t i = 0; i + 1 < L.timeRef.size(); i++) {
            const int k0 = L.timeRef[i].second, k1 = L.timeRef[i + 1].second;
            if (k1 - k0 > 4) continue;
            const cf32 d = car(s, k0 + q) * std::conj(car(s, k1 + q));
            const cf32 r = L.pilotAt(0, k0) * std::conj(L.pilotAt(0, k1));
            sum += d * std::conj(r) / math::mag(r);
            e += math::mag(d);
        }
        return e > 1e-20f ? math::mag(sum) / e : 0.f;
    }

    // frame sync: the symbol position and carrier offset whose time references show twice, one frame apart
    void frameSync() {
        const int N = g.ns;
        if ((int)syms.size() < 2 * N) return;
        float best = 0;
        int bp = 0, bq = 0;
        for (int p = 0; p < N; p++)
            for (int q = -kMargin; q <= kMargin; q++) {
                const float c = 0.5f * (refCorr(syms[(size_t)p], q) + refCorr(syms[(size_t)(p + N)], q));
                if (c > best) { best = c; bp = p; bq = q; }
            }
        if (best <= kRefMin) {
            // the search starts again from here
            state = 0; mode = -1; syms.clear();
            dropTo(symStart);
            return;
        }
        // read the symbols again with the whole carriers taken out
        symStart -= (int64_t)(syms.size() - (size_t)bp) * g.len();
        cfo += bq * g.spacing;
        phase = 0; phaseAt = symStart;
        state = 2; symNo = 0; nextFrame = 0; misses = 0;
        syms.clear(); il.clear(); ilKey = -1; newKey = -1;
        inUnit = false; continuity = -1;
        callHave = 0; callsign.clear();
        lockNo++;
        tel.state = 1;
        tel.mode = mode;
    }

    void lost() {
        if (heardThisLock && haveCur) {
            auto it = files.find(cur);
            if (it != files.end() && !it->second.done) {
                FileRx& f = it->second;
                std::string miss;
                int listed = 0;
                for (int i = 0; i < f.total; i++) if (!f.segs.count(i)) { if (listed++ < 24) miss += (miss.empty() ? "" : ", ") + std::to_string(i); }
                if (listed > 24) miss += ", ...";
                char b[200];
                snprintf(b, sizeof b, "transmission ended, %s: %d of %s segments", f.haveHeader && !f.hdr.name.empty() ? f.hdr.name.c_str() : "file",
                         (int)f.segs.size(), f.total >= 0 ? std::to_string(f.total).c_str() : "?");
                say(std::string(b) + (miss.empty() ? "" : ", missing " + miss) + " (a repeat fills them in)");
            }
        }
        state = 0; mode = -1;
        tel.state = heardThisLock ? 2 : tel.state == 2 ? 2 : 0;
        heardThisLock = false;
        syms.clear(); il.clear();
        // the search starts after what was read: from the start of the buffer it found the same old signal again, locked, lost it at
        // the same place and never moved on (feed() never returned; the 384 ksps case of test_hfdig_ft8, #776)
        dropTo(symStart);
    }

    void run() {
        for (;;) {
            if (state == 0) {
                if (!search()) return;
                if (state == 0) continue;
            }
            const int L = g.len();
            if (symStart - 4 < bbBase) { symStart += L; continue; }   // only at the very start of the buffer
            if (symStart + L + 4 > bbEnd()) return;
            Sym s;
            s.no = symNo++;
            symbol(symStart, s);
            symStart += L;
            if (state == 1) {
                syms.push_back(std::move(s));
                frameSync();
                continue;
            }
            const bool ref = s.no % g.ns == 0;
            const float c = ref ? refCorr(s, 0) : 1.f;
            syms.push_back(std::move(s));
            // a frame is decoded when the pilots after it, which the interpolation uses, are in
            if ((int64_t)symNo >= nextFrame + g.ns + g.ti - 1) {
                decodeFrame();
                nextFrame += g.ns;
                while (!syms.empty() && syms.front().no < nextFrame - g.ti) syms.pop_front();
            }
            if (ref) {
                if (c < kRefKeep) { if (++misses >= 2) lost(); }
                else misses = 0;
            }
        }
    }

    // the channel on the carriers of layout Lc for the symbols of the frame: pilots interpolated in time, then in frequency
    void channel(const Layout& Lc, std::vector<std::vector<cf32>>& H) const {
        const Geometry& gc = Lc.g;
        const int W = gc.kmax - gc.kmin + 1, N = gc.ns;
        float mean = 0;
        int n = 0;
        for (const Sym& s : syms) if (s.no >= nextFrame && s.no < nextFrame + N) { mean += s.energy; n++; }
        mean /= (float)std::max(1, n);
        struct Obs { int64_t no; cf32 h; };
        std::vector<std::vector<Obs>> col((size_t)W);
        for (const Sym& s : syms) {
            const bool inside = s.no >= nextFrame && s.no < nextFrame + N;
            if (!inside && s.energy < 0.3f * mean) continue;   // after the end of the signal there are no pilots
            const int fs = (int)(s.no % N);
            for (int k = gc.kmin; k <= gc.kmax; k++) {
                const cf32 p = Lc.pilotAt(fs, k);
                if (p != cf32(0, 0)) col[(size_t)(k - gc.kmin)].push_back({s.no, car(s, k) / p});
            }
        }
        H.assign((size_t)N, std::vector<cf32>((size_t)W));
        for (int fs = 0; fs < N; fs++) {
            const int64_t no = nextFrame + fs;
            std::vector<int> have;
            std::vector<cf32>& row = H[(size_t)fs];
            for (int c = 0; c < W; c++) {
                const auto& o = col[(size_t)c];
                if (o.size() < 2) continue;                    // (a time reference alone is no column)
                size_t j = 0;
                while (j < o.size() && o[j].no < no) j++;
                if (j == 0) row[(size_t)c] = o[0].h;
                else if (j == o.size()) row[(size_t)c] = o.back().h;
                else { const float t = (float)(no - o[j - 1].no) / (float)(o[j].no - o[j - 1].no); row[(size_t)c] = o[j - 1].h * (1 - t) + o[j].h * t; }
                have.push_back(c);
            }
            if (have.empty()) continue;
            size_t j = 0;
            for (int c = 0; c < W; c++) {
                while (j < have.size() && have[j] < c) j++;
                if (j < have.size() && have[j] == c) continue;
                if (j == 0) row[(size_t)c] = row[(size_t)have[0]];
                else if (j == have.size()) row[(size_t)c] = row[(size_t)have.back()];
                else {
                    const int a = have[j - 1], b = have[j];
                    const float t = (float)(c - a) / (float)(b - a);
                    row[(size_t)c] = row[(size_t)a] * (1 - t) + row[(size_t)b] * t;
                }
            }
        }
    }

    const Sym* symAt(int64_t no) const {
        if (syms.empty()) return nullptr;
        const int64_t i = no - syms.front().no;
        return i >= 0 && i < (int64_t)syms.size() ? &syms[(size_t)i] : nullptr;
    }

    void equalise(const std::vector<std::vector<cf32>>& H, const std::vector<std::pair<int, int>>& cells, int kmin, Cells& o) const {
        o.z.resize(cells.size()); o.w.resize(cells.size());
        for (size_t i = 0; i < cells.size(); i++) {
            const int s = cells[i].first, k = cells[i].second;
            const Sym* y = symAt(nextFrame + s);
            const cf32 h = H[(size_t)s][(size_t)(k - kmin)];
            const float n = std::norm(h);
            o.z[i] = y && n > 1e-20f ? car(*y, k) * std::conj(h) / n : cf32(0, 0);
            o.w[i] = y ? n : 0.f;
        }
    }

    static void normalise(std::vector<float>& w) {
        double m = 0;
        for (float v : w) m += v;
        m /= std::max<size_t>(1, w.size());
        if (m > 0) for (float& v : w) v = (float)(v / m);
    }

    // the residual frequency error: how far the channel at the frequency references turns from one symbol to the next
    void trackFrequency(const Layout& Lc) {
        cf32 acc(0, 0);
        for (int s = 1; s < g.ns; s++) {
            const Sym* a = symAt(nextFrame + s - 1);
            const Sym* b = symAt(nextFrame + s);
            if (!a || !b) continue;
            for (int k : Lc.freqRef) acc += car(*b, k) / Lc.pilotAt(s, k) * std::conj(car(*a, k) / Lc.pilotAt(s - 1, k));
        }
        if (math::mag(acc) > 0) cfo += 0.3 * std::arg(acc) * kRate / (2 * hfdig::kPi * g.len());
    }

    // the delay of the channel against the FFT window, from its phase slope; the window moves when it nears the end of the guard interval
    void trackTiming(const Layout& Lc, const std::vector<std::vector<cf32>>& H) {
        cf32 acc(0, 0);
        for (const auto& row : H) for (size_t c = 0; c + 1 < row.size(); c++) acc += row[c + 1] * std::conj(row[c]);
        if (!(math::mag(acc) > 0)) return;
        const int d = (int)std::lround(-std::arg(acc) * Lc.g.tu / (2 * hfdig::kPi));
        if (std::abs(d) <= Lc.g.tg / 8) return;
        symStart += d;
        for (Sym& s : syms)
            for (size_t i = 0; i < s.y.size(); i++) {
                const double a = 2 * hfdig::kPi * ((int)i + g.kmin - kMargin) * d / g.tu;
                s.y[i] *= cf32((float)std::cos(a), (float)std::sin(a));
            }
    }

    void decodeFrame() {
        std::vector<std::vector<cf32>> H;
        Fac f;
        bool ok = false;
        for (int t = 0; t < 2 && !ok; t++) {
            const int occ = t == 0 ? occGuess : 1 - occGuess;
            const Layout& Lc = layoutOf(mode, occ);
            channel(Lc, H);
            Cells fc;
            equalise(H, Lc.fac, Lc.g.kmin, fc);
            normalise(fc.w);
            uint8_t fb[kFacBits];
            facCode().decode(fc.z.data(), fc.w.data(), fb, 1);
            scramble(fb, kFacBits);
            ok = facParse(fb, f);
        }
        const int key = ((f.occ * 2 + f.shortIl) * 3 + f.qam) * 2 + f.prot;
        // the FAC has only a CRC-8, so noise or a fade passes it now and then: other parameters count when two frames in a row say so
        if (ok && ilKey >= 0 && key != ilKey && key != newKey) { newKey = key; ok = false; }
        else if (ok) newKey = -1;
        if (!ok) { tel.framesBad++; il.clear(); inUnit = false; return; }
        occGuess = f.occ;
        const Layout& Lc = layoutOf(mode, f.occ);
        channel(Lc, H);
        for (int i = 0; i < 3; i++) call[f.frame * 3 + i] = f.call[i];
        callHave |= 1 << f.frame;
        if (callHave == 7) {
            callsign.clear();
            for (char c : call) if (c > 32 && c < 127) callsign += c;
        }
        if (key != ilKey) { il.clear(); ilKey = key; inUnit = false; }
        il.emplace_back();
        equalise(H, Lc.msc, Lc.g.kmin, il.back());
        tel.mode = mode; tel.occ = f.occ; tel.qam = f.qam; tel.prot = f.prot;
        tel.offsetHz = cfo;
        // signal to noise from the distance to the nearest point
        {
            const Cells& c = il.back();
            const int lv = f.qam + 1;
            double e = 0, ws = 0;
            uint8_t bits[6];
            for (size_t i = 0; i < c.z.size(); i++) {
                drm::qamDemapHard(lv, c.z[i], bits);
                e += c.w[i] * std::norm(c.z[i] - drm::qamMap(lv, bits));
                ws += c.w[i];
            }
            const float snr = (float)(10 * std::log10(1.0 / std::max(e / std::max(ws, 1e-20), 1e-6)));
            snrAcc = tel.framesOk + tel.framesBad == 0 ? snr : 0.7f * snrAcc + 0.3f * snr;
            tel.snrDb = snrAcc;
        }
        trackFrequency(Lc);
        trackTiming(Lc, H);
        const int D = f.shortIl ? 1 : kLongDepth;
        if ((int)il.size() < D) return;
        const int N = (int)Lc.msc.size();
        const auto& perm = drm::interleavePerm(N, 5);
        Cells x;
        x.z.resize((size_t)N); x.w.resize((size_t)N);
        for (int i = 0; i < N; i++) {
            x.z[(size_t)perm[(size_t)i]] = il[(size_t)(i % D)].z[(size_t)i];
            x.w[(size_t)perm[(size_t)i]] = il[(size_t)(i % D)].w[(size_t)i];
        }
        il.pop_front();
        normalise(x.w);
        const int ck = (mode * 2 + f.occ) * 6 + f.qam * 2 + f.prot;
        if (ck != codeKey) { code = std::make_unique<drm::MlcCode>(mscParams(f.qam, f.prot, N)); codeKey = ck; }
        std::vector<uint8_t> u((size_t)code->infoBits());
        code->decode(x.z.data(), x.w.data(), u.data(), f.qam > 0 ? 3 : 1);
        scramble(u.data(), u.size());
        std::vector<uint8_t> bytes(u.size() / 8, 0);
        for (size_t i = 0; i < bytes.size() * 8; i++) bytes[i / 8] |= (uint8_t)(u[i] << (7 - i % 8));
        packet(bytes);
    }

    void packet(const std::vector<uint8_t>& p) {
        const size_t P = p.size();
        if (P < 4 || drm::crc16Bytes(p.data(), P - 2) != (uint32_t)((uint32_t)p[P - 2] << 8 | p[P - 1])) { tel.framesBad++; inUnit = false; return; }
        tel.framesOk++;
        const bool first = p[0] & 0x80, last = p[0] & 0x40, padded = p[0] & 0x08;
        const int ci = p[0] & 7;
        size_t a = 1, n = P - 3;
        if (padded) { n = std::min<size_t>(p[1], P - 4); a = 2; }
        if (first) { unit.clear(); inUnit = true; }
        else if (ci != ((continuity + 1) & 7)) inUnit = false;
        continuity = ci;
        if (!inUnit) return;
        unit.insert(unit.end(), p.begin() + (long)a, p.begin() + (long)(a + n));
        if (unit.size() > 16384) { inUnit = false; return; }
        if (!last) return;
        inUnit = false;
        Group grp;
        if (parseGroup(unit, grp)) handle(grp);
    }

    void handle(const Group& grp) {
        // transport ids 0 .. 2 are repeat requests, not pictures
        if ((grp.type != kGroupHeader && grp.type != kGroupBody) || grp.seg >= 8192) return;
        auto it = files.find(grp.tid);
        if (it == files.end()) {
            if (files.size() >= 8) {   // the oldest goes
                auto old = files.begin();
                for (auto j = files.begin(); j != files.end(); ++j) if (j->second.order < old->second.order) old = j;
                files.erase(old);
            }
            it = files.emplace(grp.tid, FileRx()).first;
            it->second.tid = grp.tid;
        }
        FileRx& f = it->second;
        f.order = ++order;
        cur = grp.tid; haveCur = true;
        heardThisLock = true;
        if (f.heardIn != lockNo) { f.heardIn = lockNo; f.transmissions++; }
        if (!callsign.empty()) f.callsign = callsign;
        if (f.done) return;
        if (grp.type == kGroupHeader) {
            f.head[grp.seg] = grp.data;
            if (grp.last) f.headLast = grp.seg;
            if (f.headLast >= 0 && (int)f.head.size() == f.headLast + 1) {
                std::vector<uint8_t> all;
                for (const auto& h : f.head) all.insert(all.end(), h.second.begin(), h.second.end());
                Header h;
                if (parseHeader(all, h)) {
                    if (!f.haveHeader) say("receiving " + (h.name.empty() ? std::string("a file") : h.name) + (f.callsign.empty() ? "" : " from " + f.callsign) +
                                           ", " + std::to_string(h.bodySize) + " bytes");
                    f.hdr = h; f.haveHeader = true;
                }
                f.head.clear(); f.headLast = -1;
            }
        } else {
            if (grp.last) f.total = grp.seg + 1;
            else f.segSize = (int)grp.data.size();
            f.segs.emplace(grp.seg, grp.data);
        }
        if (f.total < 0 && f.haveHeader && f.segSize > 0) f.total = (int)((f.hdr.bodySize + (size_t)f.segSize - 1) / (size_t)f.segSize);
        tryFinish(f);
    }

    // the file is complete, or (Reed-Solomon files) enough of it is there
    void tryFinish(FileRx& f) {
        if (!f.haveHeader || f.total <= 0) return;
        int have = 0;
        for (const auto& s : f.segs) have += s.first < f.total;
        const int k = rsDataBytes(f.hdr.name);
        const bool all = have == f.total;
        if (!all && (k == 0 || f.segSize <= 0 || have * 255 < f.total * k)) return;
        std::vector<uint8_t> body, missing;
        if (all) for (int i = 0; i < f.total; i++) body.insert(body.end(), f.segs[i].begin(), f.segs[i].end());
        else {
            if (f.hdr.bodySize > (1u << 22)) return;
            body.assign(f.hdr.bodySize, 0); missing.assign(f.hdr.bodySize, 1);
            for (const auto& s : f.segs) {
                const size_t a = (size_t)s.first * (size_t)f.segSize;
                for (size_t i = 0; i < s.second.size() && a + i < body.size(); i++) { body[a + i] = s.second[i]; missing[a + i] = 0; }
            }
        }
        if (f.hdr.bodySize > 0 && f.hdr.bodySize < body.size()) body.resize(f.hdr.bodySize);
        std::string name = f.hdr.name;
        if (k) {
            if (missing.empty()) missing.assign(body.size(), 0);
            std::vector<uint8_t> plain;
            std::string ext;
            if (!rsFileDecode(body, missing, k, plain, ext)) return;
            body = std::move(plain);
            name = name.substr(0, name.size() - 3) + ext;
        }
        finish(f, std::move(body), name);
    }

    static std::string mimeOf(const std::string& name, const std::vector<uint8_t>& d) {
        std::string e = name.size() > 4 ? name.substr(name.find_last_of('.') + 1) : std::string();
        for (char& c : e) c = (char)std::tolower((unsigned char)c);
        if (d.size() > 3 && d[0] == 0x89 && d[1] == 'P') return "image/png";
        if (d.size() > 3 && d[0] == 0xFF && d[1] == 0xD8) return "image/jpeg";
        if (e == "jpg" || e == "jpeg") return "image/jpeg";
        if (e == "png" || e == "gif" || e == "jp2") return "image/" + e;
        return "application/octet-stream";
    }

    void finish(FileRx& f, std::vector<uint8_t>&& data, const std::string& name) {
        auto out = std::make_shared<HamdrmFile>();
        out->data = std::move(data);
        out->id = nextFileId++;
        out->name = name;
        out->callsign = f.callsign;
        out->mime = mimeOf(name, out->data);
        out->unixTime = (int64_t)time(nullptr);
        out->transmissions = f.transmissions;
        f.done = true;
        tel.history.insert(tel.history.begin(), out);
        if (tel.history.size() > (size_t)kHamdrmHistory) tel.history.resize((size_t)kHamdrmHistory);
        tel.filesDone++;
        char b[160];
        snprintf(b, sizeof b, "received %s%s%s, %zu bytes, after %d transmission%s", out->name.empty() ? "a file" : out->name.c_str(),
                 out->callsign.empty() ? "" : " from ", out->callsign.c_str(), out->data.size(), out->transmissions, out->transmissions == 1 ? "" : "s");
        say(b);
    }

    void fill(HfdigHamdrmTelemetry& o) const {
        o = tel;
        o.haveFile = false;
        o.missing.clear();
        if (!haveCur) return;
        auto it = files.find(cur);
        if (it == files.end()) return;
        const FileRx& f = it->second;
        o.haveFile = true;
        o.transportId = f.tid;
        o.name = f.hdr.name; o.callsign = f.callsign;
        o.bodySize = (int64_t)f.hdr.bodySize;
        o.segTotal = std::max(0, f.total);
        o.segHave = (int)f.segs.size();
        o.transmissions = f.transmissions;
        o.fileDone = f.done;
        for (int i = 0; i < f.total && !f.done && (int)o.missing.size() < kHamdrmMaxMissing; i++) if (!f.segs.count(i)) o.missing.push_back(i);
    }
};

HfdigHamdrm::HfdigHamdrm() : p_(std::make_unique<Impl>()) {}
HfdigHamdrm::~HfdigHamdrm() = default;
void HfdigHamdrm::reset() {
    p_->resetSignal();
    p_->tel.audioSamples = 0;
    p_->tel.state = 0;
    p_->heardThisLock = false;
}
void HfdigHamdrm::feedAudio(const float* x, size_t n) { p_->feed(x, n); }
void HfdigHamdrm::telemetry(HfdigHamdrmTelemetry& out) const { p_->fill(out); }
void HfdigHamdrm::setLogCallback(std::function<void(const std::string&)> cb) { p_->log = std::move(cb); }
void HfdigHamdrm::clearFiles() { p_->files.clear(); p_->haveCur = false; }
void HfdigHamdrm::setHistory(std::vector<std::shared_ptr<const HamdrmFile>> h) {
    for (const auto& f : h) if (f) p_->nextFileId = std::max(p_->nextFileId, f->id + 1);
    if (h.size() > (size_t)kHamdrmHistory) h.resize((size_t)kHamdrmHistory);
    p_->tel.history = std::move(h);
}

std::unique_ptr<HfdigHamdrm> makeHamdrmDecoder() { return std::make_unique<HfdigHamdrm>(); }

} // namespace dect2
