// RTTY decoder of the HF digital receiver (see hfdig_rtty.h), and its test audio for the generator (hfdig_gen.h).
#include "dect2/hfdig/hfdig_rtty.h"
#include "dect2/dsp/fft_any.h"
#include "dect2/hfdig/hfdig_gen.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <future>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include "dect2/common/mathconst.h"

namespace dect2 {

namespace {

using dect2::math::kPi;
constexpr double kFs = kHfdigAudioRate;
constexpr int kFft = 2048, kHop = 1024;
constexpr double kBinHz = kFs / kFft;
constexpr int kBinLo = 77, kBinHi = 844;               // 300 .. 3300 Hz
constexpr double kLockRatio = 251.0;    // pair score against the noise floor: 24 dB to lock at once,
const double kLockRatioWeak = std::getenv("RTTY_LOCKW") ? std::atof(std::getenv("RTTY_LOCKW")) : 40.0;   // 16 dB held for kLockFrames frames,
const double kUnlockRatio = std::getenv("RTTY_UNLOCK") ? std::atof(std::getenv("RTTY_UNLOCK")) : 30.0;   // 15 dB to keep
const int kRttyAtc = std::getenv("RTTY_ATC") ? std::atoi(std::getenv("RTTY_ATC")) : 2;
const double kRttyHyst = std::getenv("RTTY_HYST") ? std::atof(std::getenv("RTTY_HYST")) : 0.05;
const double kAtcRatio = std::getenv("RTTY_ATCR") ? std::atof(std::getenv("RTTY_ATCR")) : 3.0;
const int kLockFrames = std::getenv("RTTY_LOCKF") ? std::atoi(std::getenv("RTTY_LOCKF")) : 5;
constexpr int kUnlockFrames = 12, kRelinkFrames = 4;

// ITA2 (US TTY variant for the figures)
const char kLetters[32] = {0, 'E', '\n', 'A', ' ', 'S', 'I', 'U', '\r', 'D', 'R', 'J', 'N', 'F', 'C', 'K', 'T', 'Z', 'L', 'W', 'H', 'Y', 'P', 'Q', 'O', 'B', 'G', 0, 'M', 'X', 'V', 0};
const char kFigures[32] = {0, '3', '\n', '-', ' ', '\'', '8', '7', '\r', '$', '4', 0, ',', '!', ':', '(', '5', '"', ')', '2', '#', '6', '0', '1', '9', '?', '&', 0, '.', '/', ';', 0};
constexpr int kFigsCode = 27, kLtrsCode = 31;

// In-place radix 2 FFT.
void fft(std::vector<std::complex<float>>& a) { dsp::fftAny(a); }

// The two tones of a pair, already mixed to zero, integrated over one bit: which of them is there
struct RttyTones {
    int len = 176;
    std::vector<double> bMI, bMQ, bSI, bSQ;
    double sMI = 0, sMQ = 0, sSI = 0, sSQ = 0;
    int bIdx = 0;
    double maxM = 0, maxS = 0;

    void setBit(double bitSamples) { len = std::max(2, (int)std::lround(bitSamples)); clear(); }
    void clear() {
        bMI.assign((size_t)len, 0.0); bMQ = bMI; bSI = bMI; bSQ = bMI;
        sMI = sMQ = sSI = sSQ = 0; bIdx = 0;
        maxM = maxS = 0;
    }
    // > 0: the first tone (mark). With the tones given the other way round the result is the same number with the other sign.
    double step(double mi, double mq, double si, double sq) {
        const size_t i = (size_t)bIdx;
        sMI += mi - bMI[i]; bMI[i] = mi; sMQ += mq - bMQ[i]; bMQ[i] = mq;
        sSI += si - bSI[i]; bSI[i] = si; sSQ += sq - bSQ[i]; bSQ[i] = sq;
        if (++bIdx >= len) bIdx = 0;
        const double em = std::sqrt(sMI * sMI + sMQ * sMQ) / len, es = std::sqrt(sSI * sSI + sSQ * sSQ) / len;
        // ATC: each tone against its own slowly decaying peak (the other tone's peak, scaled, as the floor: an idle line is mark alone)
        const double dec = 1.0 - 1.0 / (0.6 * kFs);
        maxM = std::max(em, maxM * dec + em * (1 - dec));
        maxS = std::max(es, maxS * dec + es * (1 - dec));
        const double refM = std::max({maxM, 0.3 * maxS, 1e-9}), refS = std::max({maxS, 0.3 * maxM, 1e-9});
        // with the tones about as strong as each other the plain difference (scaled by their mean peak) is the better decision at weak
        // signals; the per-tone ATC takes over when one tone has faded (selective fading: the peaks more than 2:1 apart)
        const bool atc = kRttyAtc == 1 || (kRttyAtc == 2 && std::max(refM, refS) > kAtcRatio * std::min(refM, refS));
        return atc ? em / refM - es / refS : 2 * (em - es) / (refM + refS);
    }
};

// Start edge, five bits, stop bit: the characters of one speed and polarity
struct RttyFramer {
    HfdigRttyTelemetry tel;
    double bitSamples = 176.0;
    bool uns = false;
    uint64_t pos = 0, lastCharAt = 0;
    bool mark = true;
    int fsm = 0;                              // 0 waiting for a start edge, 1 sampling bits
    double cnt = 0;
    int bit = 0, code = 0;
    double soft = 0;
    bool figs = false;
    float eye = 0.5f;

    void clearFraming() { mark = true; fsm = 0; code = 0; bit = 0; }
    void slice(double x) {
        const bool m = x > kRttyHyst ? true : (x < -kRttyHyst ? false : mark);
        if (fsm == 0) {
            if (mark && !m) { fsm = 1; bit = 0; code = 0; soft = 0; cnt = 0.5 * bitSamples; }
        } else {
            cnt -= 1.0;
            if (cnt <= 0) sampleBit(x);
        }
        mark = m;
    }
    void emit(int c) {
        if (c == kFigsCode) { figs = true; return; }
        if (c == kLtrsCode) { figs = false; return; }
        const char ch = figs ? kFigures[c] : kLetters[c];
        if (c == 4 && uns) figs = false;
        if (ch == 0 || ch == '\r') return;
        tel.text.push_back(ch);
        tel.chars++;
        if (tel.text.size() > kRttyTextMax + 256) tel.text.erase(0, tel.text.size() - kRttyTextMax);
    }

    void sampleBit(double x) {
        const bool m = x > 0;
        soft += std::min(1.0, std::fabs(x));
        if (bit == 0) {                                   // start: must be space
            if (m) { fsm = 0; return; }
        } else if (bit <= 5) {
            if (m) code |= 1 << (bit - 1);
        } else {                                          // stop: must be mark
            fsm = 0;
            const double q = soft / 7.0;
            if (q < 0.3) return;                          // no signal behind these decisions (carrier gone, noise): not a framing error
            if (!m) { tel.framingErrors++; return; }
            eye = 0.9f * eye + 0.1f * (float)std::min(1.0, q);
            lastCharAt = pos;
            emit(code);
            return;
        }
        bit++;
        cnt += bitSamples;
    }
};

} // namespace

struct HfdigRtty::Impl : RttyFramer {
    // settings, from any thread
    std::atomic<int> baudIdx{0}, shiftIdx{0};
    std::atomic<bool> reverse{false}, unshift{false}, clearReq{false};
    std::atomic<uint32_t> cfgGen{1};
    std::atomic<bool> autoReq{false};
    // Auto (setAuto, on in the receiver): rttyAutoAnalyse runs on its own thread whenever the decoder has no good text, and the result replaces the settings.
    std::atomic<bool> autoOn{false}, autoKick{false};
    std::future<std::vector<RttyAutoHyp>> autoJob;
    bool autoDiscard = false;                // a reset came while a job was running: its answer is about the old signal
    bool autoLocked = false;
    uint64_t autoLastRun = 0, autoSecAt = 0, autoCharsSeen = 0, autoErrsSeen = 0;
    static constexpr int kAutoWin = 8;       // seconds of health kept
    int autoGrace = 0;
    int autoWinChars[kAutoWin] = {}, autoWinErrs[kAutoWin] = {}, autoWinPos = 0;
    std::vector<float> hist;                 // the last kHist samples of audio, for the auto lock
    size_t histPos = 0, histFill = 0;
    static constexpr size_t kHist = 20 * 8000;
    int autoState = 0;
    std::vector<RttyAutoHyp> autoHyps;
    std::atomic<double> fixedLo{0};          // > 0: whole-span decoding found the pair (lower tone, Hz): no search of its own
    uint32_t cfgSeen = 0;

    // receiver thread
    double baud = 45.45, shift = 170;
    bool rev = false;
    // spectrum
    std::vector<float> win, ring;
    int ringPos = 0, sinceFrame = 0;
    std::vector<float> pw, scratch;
    std::vector<std::complex<float>> fftBuf;
    int frames = 0;
    // lock
    bool locked = false;
    double loHz = 0, hiHz = 0;
    int weakFrames = 0, relinkFrames = 0;
    double relinkLo = 0;
    double candLo = 0;                        // a weaker pair that has to stay put for kLockFrames before it locks
    int candFrames = 0;
    double ratio = 0;                         // pair score of the locked tones against the floor
    // demodulator
    RttyTones tones;
    std::complex<double> phM{1, 0}, phS{1, 0}, stM{1, 0}, stS{1, 0};
    int renorm = 0;

    Impl() {
        win.resize(kFft);
        for (int i = 0; i < kFft; i++) win[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * kPi * i / kFft));
        ring.assign(kFft, 0.f);
        pw.assign(kFft / 2, 0.f);
        fftBuf.resize(kFft);
        applyConfig();
    }

    void resetAll() {
        HfdigRttyTelemetry t;            // the text stays (clearText)
        t.text = std::move(tel.text); t.chars = tel.chars;
        tel = std::move(t);
        pos = 0; lastCharAt = 0; histPos = histFill = 0;
        if (autoJob.valid()) autoDiscard = true;
        autoLocked = false; autoLastRun = 0; autoSecAt = 0; autoState = 0; autoHyps.clear();
        autoCharsSeen = tel.chars; autoErrsSeen = tel.framingErrors;
        std::fill(ring.begin(), ring.end(), 0.f);
        std::fill(pw.begin(), pw.end(), 0.f);
        ringPos = 0; sinceFrame = 0; frames = 0;
        figs = false; eye = 0.5f;
        unlock();
    }

    void applyConfig() {
        baud = kRttyBaudTable[std::clamp(baudIdx.load(), 0, kRttyBauds - 1)];
        shift = kRttyShiftTable[std::clamp(shiftIdx.load(), 0, kRttyShifts - 1)];
        rev = reverse.load(); uns = unshift.load();
        bitSamples = kFs / baud;
        tones.setBit(bitSamples);
        unlock();
    }

    void unlock() {
        locked = false; loHz = hiHz = 0; weakFrames = relinkFrames = 0; ratio = 0;
        clearDemod();
    }

    void clearDemod() { tones.clear(); clearFraming(); }

    void setTones() {   // the NCOs follow the tones of the pair
        const double mk = rev ? hiHz : loHz, sp = rev ? loHz : hiHz;
        stM = std::polar(1.0, -2 * kPi * mk / kFs);
        stS = std::polar(1.0, -2 * kPi * sp / kFs);
        tel.markHz = mk; tel.spaceHz = sp;
    }

    // ------------------------------------------------------------------ spectrum and pair search
    double binPeak(int k) const { return std::max({pw[(size_t)k - 1], pw[(size_t)k], pw[(size_t)k + 1]}); }

    double floorLevel() {
        scratch.assign(pw.begin() + kBinLo, pw.begin() + kBinHi + 1);
        std::nth_element(scratch.begin(), scratch.begin() + (long)scratch.size() / 2, scratch.end());
        return std::max(1e-12, (double)scratch[scratch.size() / 2]);
    }

    // centre of the tone near bin k (power above the floor, five bins)
    double centroid(int k, double fl) const {
        int kk = k;
        for (int d = -1; d <= 1; d++) if (pw[(size_t)(k + d)] > pw[(size_t)kk]) kk = k + d;
        double sw = 0, sk = 0;
        for (int d = -2; d <= 2; d++) {
            const double w = std::max(0.0, (double)pw[(size_t)(kk + d)] - fl);
            sw += w; sk += w * (kk + d);
        }
        return (sw > 0 ? sk / sw : (double)kk) * kBinHz;
    }

    void frame() {
        for (int i = 0; i < kFft; i++) fftBuf[(size_t)i] = std::complex<float>(ring[(size_t)((ringPos + i) % kFft)] * win[(size_t)i], 0.f);
        fft(fftBuf);
        for (int k = 0; k < kFft / 2; k++) {
            const float p = std::norm(fftBuf[(size_t)k]);
            pw[(size_t)k] = frames == 0 ? p : 0.65f * pw[(size_t)k] + 0.35f * p;
        }
        frames++;
        if (frames < 3) return;
        const double fl = floorLevel();
        const int ds = (int)std::lround(shift / kBinHz);
        // best pair: the lower tone at bin k, the upper one ds bins above
        double best = 0, bestA = 0, bestB = 0;
        int bestK = -1;
        for (int k = kBinLo; k + ds <= kBinHi; k++) {
            const double a = binPeak(k), b = binPeak(k + ds);
            double sc = std::sqrt(a) + std::sqrt(b);
            sc *= sc;
            if ((rev ? b : a) >= (rev ? a : b)) sc *= 1.2;   // an idle line sends mark alone: prefer the pair that has the mark where it is strongest
            if (sc > best) { best = sc; bestK = k; bestA = a; bestB = b; }
        }
        if (bestK < 0) return;
        const double top = std::max(bestA, bestB);
        const bool hasA = bestA > 0.15 * top, hasB = bestB > 0.15 * top;
        const double fa = centroid(bestK, fl), fb = centroid(bestK + ds, fl);
        double lo;
        if (hasA && hasB) lo = 0.5 * (fa + (fb - shift));
        else if (hasA) lo = fa;
        else lo = fb - shift;
        const double candRatio = best / fl;

        if (!locked) {
            // a strong pair locks at once; a weak one (down to kLockRatioWeak) once it has stayed on the same tones for kLockFrames frames,
            // which noise peaks do not
            if (candRatio >= kLockRatioWeak && std::fabs(lo - candLo) <= 6.0) candFrames++;
            else if (candRatio >= kLockRatioWeak) { candLo = lo; candFrames = 1; }
            else candFrames = 0;
            if (candRatio >= kLockRatio || candFrames >= kLockFrames) {
                candFrames = 0;
                locked = true; loHz = lo; hiHz = lo + shift;
                weakFrames = relinkFrames = 0;
                clearDemod(); setTones();
            }
            return;
        }
        // locked: how strong is the current pair?
        const int kl = (int)std::lround(loHz / kBinHz), kh = (int)std::lround(hiHz / kBinHz);
        if (kl < kBinLo - 1 || kh > kBinHi + 1) { unlock(); return; }
        double cur = std::sqrt(binPeak(kl)) + std::sqrt(binPeak(kh));
        cur = cur * cur / fl;
        ratio = cur;
        if (cur < kUnlockRatio) {
            if (++weakFrames >= kUnlockFrames) { unlock(); return; }
        } else {
            weakFrames = 0;
        }
        if (std::fabs(lo - loHz) <= 12.0) {
            relinkFrames = 0;
            if (hasA && hasB && cur >= kUnlockRatio) { loHz += 0.1 * (lo - loHz); hiHz = loHz + shift; setTones(); }
        } else if (candRatio > 2.0 * std::max(cur, 1.0) && candRatio >= kLockRatio) {
            if (relinkFrames > 0 && std::fabs(lo - relinkLo) > 12.0) relinkFrames = 0;
            relinkLo = lo;
            if (++relinkFrames >= kRelinkFrames) {
                loHz = lo; hiHz = lo + shift;
                weakFrames = relinkFrames = 0;
                clearDemod(); setTones();
            }
        } else {
            relinkFrames = 0;
        }
    }

    void demod(float v) {
        // mix to zero at both tones, integrate over one bit
        phM *= stM; phS *= stS;
        if (++renorm >= 512) { renorm = 0; phM /= std::abs(phM); phS /= std::abs(phS); }
        slice(tones.step(v * phM.real(), v * phM.imag(), v * phS.real(), v * phS.imag()));
    }

    void run(const float* x, size_t n) {
        const double fx = fixedLo.load();
        if (fx > 0 && (!locked || loHz != fx)) { locked = true; loHz = fx; hiHz = fx + shift; weakFrames = relinkFrames = 0; ratio = 1000; clearDemod(); setTones(); }
        for (size_t i = 0; i < n; i++) {
            if (fx <= 0) {
                ring[(size_t)ringPos] = x[i];
                if (++ringPos >= kFft) ringPos = 0;
                if (++sinceFrame >= kHop) { sinceFrame = 0; frame(); }
            }
            pos++;
            if (locked) demod(x[i]);
        }
    }

    void autoTick();
    void fill() {
        tel.autoOn = autoOn.load(); tel.autoLocked = autoLocked;
        tel.baud = baud; tel.shiftHz = shift; tel.reverse = rev; tel.unshiftOnSpace = uns;
        tel.audioSamples = pos;
        tel.autoState = autoReq.load() ? 1 : autoState;
        tel.autoHyps = autoHyps;
        tel.state = !locked ? 0 : (pos - lastCharAt < 3 * (uint64_t)kFs && lastCharAt > 0 ? 2 : 1);
        if (!locked) { tel.markHz = tel.spaceHz = 0; tel.quality = 0; }
        else {
            const double snr = 10 * std::log10(std::max(1.0, ratio));
            const float specQ = (float)std::clamp((snr - 20.0) / 25.0, 0.0, 1.0);
            tel.quality = specQ * (0.3f + 0.7f * eye);
        }
    }
};

HfdigRtty::HfdigRtty() : p_(std::make_unique<Impl>()) {}
HfdigRtty::~HfdigRtty() = default;

void HfdigRtty::reset() { p_->resetAll(); p_->fill(); }

void HfdigRtty::feedAudio(const float* x, size_t n) {
    Impl& m = *p_;
    const uint32_t g = m.cfgGen.load();
    if (g != m.cfgSeen) { m.cfgSeen = g; m.applyConfig(); }
    if (m.clearReq.exchange(false)) { m.tel.text.clear(); m.tel.chars = 0; m.tel.framingErrors = 0; }
    if (m.hist.empty()) m.hist.assign(Impl::kHist, 0.f);
    for (size_t i = 0; i < n; i++) { m.hist[m.histPos] = x[i]; if (++m.histPos >= Impl::kHist) m.histPos = 0; }
    m.histFill = std::min(Impl::kHist, m.histFill + n);
    m.run(x, n);
    if (m.autoReq.load() && m.histFill >= (size_t)(6 * kFs)) {   // the audio so far, oldest first
        m.autoReq = false;
        std::vector<float> a(m.histFill);
        const size_t start = (m.histPos + Impl::kHist - m.histFill) % Impl::kHist;
        for (size_t i = 0; i < m.histFill; i++) a[i] = m.hist[(start + i) % Impl::kHist];
        m.autoHyps = rttyAutoAnalyse(a.data(), a.size(), 3);
        if (m.autoHyps.empty()) m.autoState = 3;
        else {
            const RttyAutoHyp& h = m.autoHyps[0];
            m.baudIdx = h.baudIdx; m.shiftIdx = h.shiftIdx; m.reverse = h.reverse;   // the search finds the pair itself at this shift
            m.fixedLo = 0;
            m.cfgGen++;
            m.autoState = 2;
        }
    }
    m.autoTick();
    m.fill();
}

// The Auto rule. Lock lost means: the window has no text, or mostly framing errors. A signal that goes away or changes speed lands here,
// the analysis then runs every few seconds until it finds one; a good lock is never second-guessed, so a working decode is left alone.
void HfdigRtty::Impl::autoTick() {
    if (autoKick.exchange(false)) { autoLocked = false; autoLastRun = 0; autoSecAt = pos; autoCharsSeen = tel.chars; autoErrsSeen = tel.framingErrors; std::fill(std::begin(autoWinChars), std::end(autoWinChars), 0); std::fill(std::begin(autoWinErrs), std::end(autoWinErrs), 0); }
    if (!autoOn.load()) { if (autoJob.valid()) autoDiscard = true; if (!autoJob.valid()) return; }
    if (autoJob.valid()) {
        if (autoJob.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
        auto hyps = autoJob.get();
        const bool drop = autoDiscard || !autoOn.load();
        autoDiscard = false;
        if (drop) return;
        if (hyps.empty()) { autoState = 3; return; }
        autoHyps = std::move(hyps);
        const RttyAutoHyp& h = autoHyps[0];
        // the settings the decoder already runs with: nothing is rebuilt, so the character being received is not lost (and when the
        // answer arrives, which depends on the analysis thread, does not change the text)
        if (baudIdx != h.baudIdx || shiftIdx != h.shiftIdx || reverse != h.reverse) {
            baudIdx = h.baudIdx; shiftIdx = h.shiftIdx; reverse = h.reverse;
            fixedLo = 0;
            cfgGen++;
        }
        autoState = 2;
        autoLocked = true;
        autoCharsSeen = tel.chars; autoErrsSeen = tel.framingErrors;
        std::fill(std::begin(autoWinChars), std::end(autoWinChars), 0); std::fill(std::begin(autoWinErrs), std::end(autoWinErrs), 0);
        autoSecAt = pos;
        autoGrace = 4;
        return;
    }
    while (pos - autoSecAt >= (uint64_t)kFs) {   // one bucket per second
        autoSecAt += (uint64_t)kFs;
        autoWinPos = (autoWinPos + 1) % kAutoWin;
        autoWinChars[autoWinPos] = (int)(tel.chars - autoCharsSeen);
        autoWinErrs[autoWinPos] = (int)(tel.framingErrors - autoErrsSeen);
        autoCharsSeen = tel.chars; autoErrsSeen = tel.framingErrors;
        if (autoGrace > 0) { autoGrace--; continue; }
        if (autoLocked) {
            int c = 0, e = 0;
            for (int i = 0; i < kAutoWin; i++) { c += autoWinChars[i]; e += autoWinErrs[i]; }
            if (c == 0 || (c + e >= 12 && e > c)) { autoLocked = false; autoLastRun = 0; autoState = 0; }
        }
    }
    if (autoLocked || histFill < (size_t)(6 * kFs) || pos - autoLastRun < (uint64_t)(4 * kFs)) return;
    autoLastRun = pos;
    const size_t take = std::min(histFill, (size_t)(8 * kFs));
    std::vector<float> a(take);
    const size_t start = (histPos + kHist - take) % kHist;
    for (size_t i = 0; i < take; i++) a[i] = hist[(start + i) % kHist];
    if (autoState != 2) autoState = 1;
    autoJob = std::async(std::launch::async, [v = std::move(a)]() { return rttyAutoAnalyse(v.data(), v.size(), 3); });
}

void HfdigRtty::telemetry(HfdigRttyTelemetry& out) const { out = p_->tel; }

void HfdigRtty::setBaudIndex(int i) { p_->autoOn = false; p_->baudIdx = std::clamp(i, 0, kRttyBauds - 1); p_->cfgGen++; }
void HfdigRtty::setShiftIndex(int i) { p_->autoOn = false; p_->shiftIdx = std::clamp(i, 0, kRttyShifts - 1); p_->cfgGen++; }
void HfdigRtty::setFixedPair(double lowToneHz) { p_->fixedLo = lowToneHz; }
void HfdigRtty::setReverse(bool r) { p_->autoOn = false; p_->reverse = r; p_->cfgGen++; }
void HfdigRtty::setUnshiftOnSpace(bool u) { p_->unshift = u; p_->cfgGen++; }
void HfdigRtty::setAuto(bool on) { if (on && !p_->autoOn.load()) p_->autoKick = true; p_->autoOn = on; }
bool HfdigRtty::autoOn() const { return p_->autoOn.load(); }
void HfdigRtty::autoLock() { p_->autoState = 0; p_->autoReq = true; }
void HfdigRtty::clearText() { p_->clearReq = true; }
void HfdigRtty::setText(const std::string& text, uint64_t chars) { p_->tel.text = text; p_->tel.chars = chars; }
int HfdigRtty::baudIndex() const { return p_->baudIdx.load(); }
int HfdigRtty::shiftIndex() const { return p_->shiftIdx.load(); }
bool HfdigRtty::reverse() const { return p_->reverse.load(); }
bool HfdigRtty::unshiftOnSpace() const { return p_->unshift.load(); }

std::unique_ptr<HfdigRtty> makeRttyDecoder() { return std::make_unique<HfdigRtty>(); }

// ---------------------------------------------------------------------- one pair of tones at every speed and polarity
struct RttyPairDecoder::Impl {
    struct Speed { double baud = 0; bool on = true; RttyTones tones; RttyFramer way[2]; bool wayOn[2] = {true, true}; };   // way[1]: the mark is the upper tone
    double shift = 0;
    std::complex<double> phL{1, 0}, phH{1, 0}, stL{1, 0}, stH{1, 0};
    int renorm = 0;
    std::vector<Speed> speeds;
    std::vector<double> mix;
};

RttyPairDecoder::RttyPairDecoder(double lowToneHz, int shiftIdx, const std::vector<int>& baudIdx) : p_(std::make_unique<Impl>()) {
    Impl& m = *p_;
    m.shift = kRttyShiftTable[std::clamp(shiftIdx, 0, kRttyShifts - 1)];
    m.stL = std::polar(1.0, -2 * kPi * lowToneHz / kFs);
    m.stH = std::polar(1.0, -2 * kPi * (lowToneHz + m.shift) / kFs);
    for (int b : baudIdx) {
        Impl::Speed s;
        s.baud = kRttyBaudTable[std::clamp(b, 0, kRttyBauds - 1)];
        s.tones.setBit(kFs / s.baud);
        for (RttyFramer& f : s.way) f.bitSamples = kFs / s.baud;
        m.speeds.push_back(std::move(s));
    }
}
RttyPairDecoder::~RttyPairDecoder() = default;

void RttyPairDecoder::feedAudio(const float* x, size_t n) {
    Impl& m = *p_;
    m.mix.resize(4 * n);
    for (size_t i = 0; i < n; i++) {
        m.phL *= m.stL; m.phH *= m.stH;
        if (++m.renorm >= 512) { m.renorm = 0; m.phL /= std::abs(m.phL); m.phH /= std::abs(m.phH); }
        double* o = &m.mix[4 * i];
        o[0] = x[i] * m.phL.real(); o[1] = x[i] * m.phL.imag(); o[2] = x[i] * m.phH.real(); o[3] = x[i] * m.phH.imag();
    }
    for (Impl::Speed& s : m.speeds) {
        if (!s.on) continue;
        for (size_t i = 0; i < n; i++) {
            const double* o = &m.mix[4 * i];
            const double d = s.tones.step(o[0], o[1], o[2], o[3]);
            if (s.wayOn[0]) { s.way[0].pos++; s.way[0].slice(d); }
            if (s.wayOn[1]) { s.way[1].pos++; s.way[1].slice(-d); }
        }
    }
}

int RttyPairDecoder::count() const { return 2 * (int)p_->speeds.size(); }
bool RttyPairDecoder::on(int i) const { const Impl::Speed& s = p_->speeds[(size_t)i / 2]; return s.on && s.wayOn[i & 1]; }
void RttyPairDecoder::keepOnly(int i) {
    for (int k = 0; k < count(); k++) if (k != i) p_->speeds[(size_t)k / 2].wayOn[k & 1] = false;
    for (int k = 0; k < (int)p_->speeds.size(); k++) if (k != i / 2) p_->speeds[(size_t)k].on = false;
}
uint64_t RttyPairDecoder::chars(int i) const { return p_->speeds[(size_t)i / 2].way[i & 1].tel.chars; }
uint64_t RttyPairDecoder::framingErrors(int i) const { return p_->speeds[(size_t)i / 2].way[i & 1].tel.framingErrors; }
const std::string& RttyPairDecoder::text(int i) const { return p_->speeds[(size_t)i / 2].way[i & 1].tel.text; }
double RttyPairDecoder::baud(int i) const { return p_->speeds[(size_t)i / 2].baud; }
float RttyPairDecoder::quality(int i) const { return 0.4f * (0.3f + 0.7f * p_->speeds[(size_t)i / 2].way[i & 1].eye); }   // 0.4: the pair is given, so no level of its own
void RttyPairDecoder::clearText() {
    for (Impl::Speed& s : p_->speeds) for (RttyFramer& f : s.way) { f.tel.text.clear(); f.tel.chars = f.tel.framingErrors = 0; }
}

// ---------------------------------------------------------------------- test audio

namespace {

class RttyTestAudio : public HfdigTestAudio {
public:
    RttyTestAudio(int baudIdx, int shiftIdx, bool reverse, double lowToneHz, const char* text) {
        const int bi = std::clamp(baudIdx, 0, kRttyBauds - 1), si = std::clamp(shiftIdx, 0, kRttyShifts - 1);
        step_ = kRttyBaudTable[bi] / kFs;
        const double lo = lowToneHz > 0 ? lowToneHz : 2125.0;
        const double hi = lo + kRttyShiftTable[si];
        markW_ = 2 * kPi * (reverse ? hi : lo) / kFs;
        spaceW_ = 2 * kPi * (reverse ? lo : hi) / kFs;
        // the loop: idle mark, LTRS, the text with the shifts it needs, idle mark
        segs_.push_back({true, 20.0});
        bool figs = false;
        auto put = [&](int code) {
            segs_.push_back({false, 1.0});
            for (int b = 0; b < 5; b++) segs_.push_back({((code >> b) & 1) != 0, 1.0});
            segs_.push_back({true, 1.5});
        };
        put(kLtrsCode);
        if (!text || !*text) text = kRttyTestText;
        for (const char* p = text; *p; p++) {
            const char ch = *p;
            if (ch == '\n') { put(8); put(2); continue; }
            int code = -1;
            bool needFigs = false;
            for (int k = 0; k < 32 && code < 0; k++) if (kLetters[k] == ch && ch != 0) code = k;
            if (code < 0) { for (int k = 0; k < 32 && code < 0; k++) if (kFigures[k] == ch && ch != 0) code = k; needFigs = true; }
            if (code < 0) continue;
            if (code != 4 && needFigs != figs) { put(needFigs ? kFigsCode : kLtrsCode); figs = needFigs; }
            put(code);
        }
        segs_.push_back({true, 20.0});
        rem_ = segs_[0].len;
    }
    void generate(float* out, size_t n) override {
        for (size_t i = 0; i < n; i++) {
            rem_ -= step_;
            while (rem_ <= 0) { idx_ = (idx_ + 1) % segs_.size(); rem_ += segs_[idx_].len; }
            phase_ += segs_[idx_].mark ? markW_ : spaceW_;
            if (phase_ > 2 * kPi) phase_ -= 2 * kPi;
            out[i] = 0.5f * (float)std::sin(phase_);
        }
    }
private:
    struct Seg { bool mark; double len; };
    std::vector<Seg> segs_;
    size_t idx_ = 0;
    double rem_ = 0, step_ = 0, markW_ = 0, spaceW_ = 0, phase_ = 0;
};

} // namespace

std::unique_ptr<HfdigTestAudio> makeRttyTestAudio(const SynthConfig& cfg) {
    return std::make_unique<RttyTestAudio>(cfg.modeOpt[1], cfg.modeOpt[2], cfg.modeOpt[3] != 0, cfg.modeVal[0], kRttyTestText);
}

std::unique_ptr<HfdigTestAudio> makeRttyTxAudio(const std::string& text, int baudIdx, int shiftIdx, bool reverse, double lowToneHz) {
    return std::make_unique<RttyTestAudio>(baudIdx, shiftIdx, reverse, lowToneHz, text.c_str());
}

} // namespace dect2
