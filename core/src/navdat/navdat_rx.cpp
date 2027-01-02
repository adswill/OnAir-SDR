// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/navdat/navdat_rx.h"
#include "dect2/common/diag.h"
#include "dect2/drm/drm_fec.h"
#include "dect2/navdat/navdat_track.h"
#include "dect2/results/results_io.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <deque>
#include <mutex>

namespace dect2 {
using namespace navdat;
namespace {

constexpr size_t kStep = 480;          // samples at kRate that go to the detector and the tracker at a time
constexpr size_t kQueue = 24;          // frames kept: at least two whole packets of any kind
constexpr float kMisPenalty = 10;      // nats for another MIS
constexpr float kMisMargin = 12;       // nats between the best and the second MIS to believe it
constexpr float kMisMatch = 0.4f;      // how much of the soft bits has to agree with it
constexpr size_t kMaxPoints = 512;
constexpr double kPacketsFor = 20;     // seconds

// Soft bits of a cell, positive favours 0
struct Demapper {
    int levels = 0;
    std::array<float, 8> amp{};
    void set(int qam) {
        levels = qam / 2;
        for (int v = 0; v < 1 << levels; v++) amp[(size_t)v] = drm::qamNorm(levels) * (float)drm::railValue(levels, v & 1, (v >> 1) & 1, (v >> 2) & 1);
    }
    void rail(float y, float perNoise, float* out) const {
        if (levels == 1) { out[0] = 4 * amp[0] * y * perNoise; return; }
        float e[8], low = 1e30f;
        const int n = 1 << levels;
        for (int v = 0; v < n; v++) { const float d = y - amp[(size_t)v]; e[v] = d * d * perNoise; low = std::min(low, e[v]); }
        for (int v = 0; v < n; v++) e[v] = std::exp(low - e[v]);
        for (int l = 0; l < levels; l++) {
            float p[2] = {1e-30f, 1e-30f};
            for (int v = 0; v < n; v++) p[(v >> l) & 1] += e[v];
            out[l] = std::log(p[0] / p[1]);
        }
    }
    void cell(const EqCell& c, float* out) const {
        const float w = c.noise > 0 ? 1 / c.noise : 0;
        rail(c.z.real(), w, out); rail(c.z.imag(), w, out + levels);
    }
};

// Every MIS there can be, with its coded bits
struct MisTable {
    struct Entry { Mis m; std::array<int8_t, 48> sign; };
    std::vector<Entry> all;
    explicit MisTable(const Assumptions& a) {
        for (int v = 0; v < 3 * 4 * 2 * 3 * 2; v++) {
            Entry e;
            e.m.rate34 = v & 1; e.m.tis16 = v >> 1 & 1; e.m.width = (Width)(v >> 2 & 3);
            e.m.qam = 2 + 2 * (v / 16 % 3); e.m.mode = (Mode)(v / 48);
            const Bits b = misEncode(e.m, a);
            for (size_t i = 0; i < 48; i++) e.sign[i] = b[i] ? -1 : 1;
            all.push_back(e);
        }
    }
    static float score(const Entry& e, const float* llr) {       // nats
        float s = 0;
        for (size_t i = 0; i < 48; i++) s += (float)e.sign[i] * llr[i];
        return s / 2;
    }
};

struct Block { Bits bits; bool ok = false; int inFrame = 0; };    // bits as they were sent, still scrambled

// A packet out of its blocks; false when one of them failed
template <class At> bool assemble(const At& at, const DataCoding& d, const Assumptions& a, Bits& out) {
    out.clear();
    for (int i = 0; i < d.packetBlocks; i++) if (!at(i).ok) return false;
    for (int i = 0; i < d.packetBlocks; i++) {
        const Block& b = at(i);
        const size_t from = out.size();
        out.insert(out.end(), b.bits.begin(), b.bits.end());
        if (a.scrambleData != Assumptions::Scramble::Off) scrambleBits(out.data() + from, b.bits.size(), scrambleStart(d, b.inFrame, i, a));
    }
    return out.size() >= (size_t)d.packetBytes * 8;
}

// Finds where the packets start in the run of blocks and gives every packet slot in turn
class PacketGrid {
public:
    std::function<void(const uint8_t*)> slot;      // the bits of a packet, or null when it is bad
    std::function<void(int)> moved;                // the grid is another one: so many slots that were given as bad were none
    void configure(const DataCoding& d, const Assumptions& a) { d_ = d; a_ = a; clear(); }
    void clear() { hist_.clear(); end_ = done_ = 0; phase_ = d_.packetBlocks == 1 ? 0 : -1; bad_ = 0; }
    int missed() const { return bad_; }
    void push(Block b) {
        const int pb = d_.packetBlocks;
        hist_.push_back(std::move(b));
        end_++;
        if (phase_ >= 0) {
            if (end_ % pb == phase_) give(end_, false);
            if (bad_ >= 2 && pb > 1) search();
        } else {
            search();
            if (phase_ < 0 && end_ - done_ >= 4 * pb) {         // nothing but filler or bad ones so far
                done_ += pb;
                give(done_, true);
            }
        }
        while ((int64_t)hist_.size() > 4 * pb) hist_.pop_front();
    }
private:
    const Block& at(int64_t i) const { return hist_[(size_t)(i - (end_ - (int64_t)hist_.size()))]; }
    bool packet(int64_t end) {
        const int64_t from = end - d_.packetBlocks;
        if (from < end_ - (int64_t)hist_.size()) return false;
        return assemble([&](int i) -> const Block& { return at(from + i); }, d_, a_, bits_);
    }
    void give(int64_t end, bool unplaced) {
        PacketHeader h;
        const bool ok = packet(end) && (isFiller(bits_.data(), d_.packetBytes) || (!unplaced && parsePacket(bits_.data(), d_.packetBytes, a_.crcData, h, useful_)));
        slot(ok ? bits_.data() : nullptr);
        if (unplaced) return;
        if (ok) { bad_ = 0; done_ = end; } else bad_++;
    }
    // A packet with a good CRC anywhere in the blocks not used yet? Each end is tried once, when its last block comes, and all of them after two bad slots
    void search() {
        const int pb = d_.packetBlocks;
        const int64_t first = std::max(done_, end_ - (int64_t)hist_.size()) + pb;
        for (int64_t e = phase_ >= 0 && bad_ == 2 && end_ % pb == phase_ ? first : std::max(first, end_); e <= end_; e++) {
            PacketHeader h;
            if ((phase_ >= 0 && e % pb == phase_) || !packet(e) || isFiller(bits_.data(), d_.packetBytes) || !parsePacket(bits_.data(), d_.packetBytes, a_.crcData, h, useful_)) continue;
            if (phase_ >= 0) moved(bad_);
            phase_ = (int)(e % pb);
            bad_ = 0;
            int64_t s = e;
            while (s - pb >= first) s -= pb;
            for (; s <= end_; s += pb) give(s, false);
            return;
        }
    }
    DataCoding d_;
    Assumptions a_;
    std::deque<Block> hist_;           // the last blocks; the newest has the number end_ - 1
    int64_t end_ = 0, done_ = 0;       // done_: behind the last good slot
    int phase_ = -1, bad_ = 0;         // slots end where end_ % packetBlocks == phase_; bad ones in a row
    Bits bits_;
    std::vector<uint8_t> useful_;
};

const char* typeNameOf(int t) { return t == 0 ? "text" : t == 1 ? "tar.gz" : t == 2 ? "zip" : ""; }

// The first characters, up to the first hole
std::string previewOf(const Received& m, Assumptions::Text t) {
    if (!m.hasHead || m.head.type != 0 || m.head.encrypted() || m.parts.empty() || m.parts.begin()->first != 0) return {};
    std::vector<uint8_t> v;
    int next = 0;
    for (const auto& [k, p] : m.parts) { if (k != next++ || v.size() >= 240) break; v.insert(v.end(), p.begin(), p.end()); }
    if (v.size() > m.head.length) v.resize(m.head.length);
    size_t n = std::min<size_t>(v.size(), 240);
    for (size_t cut = 0; cut <= 3 && cut <= n; cut++) if (validUtf8(v.data(), n - cut)) { n -= cut; break; }
    return decodeText(v.data(), n, t);
}

struct Times { double firstSec = 0, lastSec = 0; int64_t firstWall = 0, lastWall = 0; int heard = 0; uint64_t slot = 0; };

} // namespace

struct NavdatReceiver::Impl {
    struct Frame { TrackedFrame f; bool head = false; std::array<float, 48> mis{}; int good = 0; };   // mis: with the present assumptions; good: code blocks

    mutable std::mutex mu;
    NavdatTelemetry tel;
    std::function<void(const std::string&)> log;
    std::vector<std::string> logs;     // sent when the lock is off
    Assumptions as;
    bool autoAssume = true, ready = false;
    double rate = 0, offset = 0;

    FrontEnd front;
    std::unique_ptr<Detector> det;
    std::unique_ptr<Tracker> trk;
    std::vector<cf32> low, clean;      // at kRate, not worked on yet
    uint64_t samples = 0, published = 0;       // at kRate, since reset()
    double before = 0;                 // seconds before that
    int64_t missingBefore = 0;

    Hit hit;                           // what the tracker follows
    bool following = false;
    int others = 0;                    // hits in a row that are not from it
    std::deque<Frame> queue;
    std::shared_ptr<const Layout> lay;
    std::unique_ptr<MisTable> table;
    std::vector<float> misSum;         // nats, the best is 0
    int misNow = -1;                   // in the table
    int misAgainst = 0;                // head frames in a row that say something else

    DataCoding coding;
    std::unique_ptr<LdpcCode> ldpc;
    PacketGrid grid;
    int64_t nextFrame = -1;            // the number that is due in the data
    std::vector<float> tisSum;
    int tisHeads = 0;
    double lastPacket = -1e9, frameTime = 0;
    int sinceGood = 0, trial = -1;     // frames without a good slot; the variant to try next
    uint64_t badSince = 0;

    Reassembler files;
    std::map<uint32_t, Times> times;
    std::vector<NavdatMessage> rows;
    uint64_t rowsRev = ~0ull;
    double currentFrom = 0;
    uint64_t currentSlot = ~0ull;
    int64_t currentWall = 0;
    std::vector<EqCell> cells;
    std::vector<float> llr;

    Impl() {
        grid.slot = [this](const uint8_t* b) { onSlot(b); };
        grid.moved = [this](int n) { tel.packetsBad -= std::min<uint64_t>(tel.packetsBad, (uint64_t)n); files.gap(); };
        fresh();
    }
    double now() const { return before + (double)samples / kRate; }
    void say(std::string s) { if (log && logs.size() < 100) logs.push_back("NAVDAT: " + std::move(s)); }

    // ---------------------------------------------------------------- start and end
    void fresh() {
        before += (double)samples / kRate;
        samples = published = 0;
        det = std::make_unique<Detector>(as);
        trk = std::make_unique<Tracker>(as);
        if (ready) { front.configure(rate); front.setSignalOffset(offset); }
        low.clear();
        drop();
        forgetMis();
        table.reset();
        tel.state = NavdatTelemetry::State::Search;
        publish();
    }
    void forgetMis() {
        misSum.clear(); misNow = -1; misAgainst = 0;
        tel.misValid = tel.tisValid = false;
        tisSum.clear(); tisHeads = 0;
    }
    void drop() {
        missingBefore = (int64_t)tel.framesMissing;
        following = false;
        others = 0;
        queue.clear();
        files.gap();
        grid.clear();
        nextFrame = -1;
        sinceGood = 0; trial = -1; badSince = 0;
        tel.signal = false;
    }
    void follow(const Hit& h) {
        const bool same = lay && lay->mode == h.mode && lay->width == h.width;
        drop();
        trk->start(h);
        hit = h; following = true;
        if (!same) { forgetMis(); lay = makeLayout(h.mode, h.width, as); }
        tel.signal = true; tel.signalsFound++; tel.mode = h.mode; tel.width = h.width; tel.cfoHz = h.freqHz;
        char s[120];
        snprintf(s, sizeof s, "signal found, mode %c, %d kHz wide, %+.1f Hz off", modeParams(h.mode).name, widthKhz(h.width), h.freqHz);
        say(s);
    }
    // Is this head frame one of the signal that is followed?
    bool ours(const Hit& h) const {
        if (h.mode != hit.mode || h.width != hit.width) return false;
        const double from = queue.empty() ? hit.start : queue.back().f.start;
        const double len = kFrameLen * (1 + (queue.empty() ? 0 : queue.back().f.clockPpm) * 1e-6);
        return std::fabs(std::remainder(h.start - from, len)) <= modeParams(h.mode).ng;
    }
    void onHit(const Hit& h) {
        if (!following) return follow(h);
        if (ours(h)) { others = 0; return; }
        if (++others >= 2 || trk->missingNow() > 0) follow(h);      // another station, or the same one after a break
    }

    void work() {
        size_t at = 0;
        for (; low.size() - at >= kStep; at += kStep) {
            samples += kStep;
            for (const Hit& h : det->push(&low[at], kStep)) onHit(h);
            for (const TrackedFrame& f : trk->push(&low[at], kStep)) onFrame(f);
            if (following && trk->lost()) {
                say("signal lost");
                trk->stop();
                drop();
            }
            tel.framesMissing = (uint64_t)(missingBefore + (following ? trk->missing() : 0));
            if (samples - published >= (uint64_t)(kRate / 2)) publish();
        }
        low.erase(low.begin(), low.begin() + (ptrdiff_t)at);
    }

    // ---------------------------------------------------------------- MIS
    void soften(const std::vector<Cell>& which, const TrackedFrame& f, int qam, std::vector<float>& out) {
        f.pick(which, cells);
        Demapper m;
        m.set(qam);
        out.resize(cells.size() * (size_t)qam);
        for (size_t i = 0; i < cells.size(); i++) m.cell(cells[i], &out[i * (size_t)qam]);
    }
    void misBitsOf(Frame& q) { soften(lay->mis, q.f, 2, llr); std::copy_n(llr.begin(), 48, q.mis.begin()); }
    // With Assumptions::syncInEveryFrame every frame looks like a head frame: then the places of the signalling tell
    bool isHead(const TrackedFrame& f) {
        if (!f.head || as.dataFillsStandardFrame || queue.empty() || !queue.back().f.head || queue.back().f.number + 1 != f.number) return f.head;
        float p = 0, n = 0;
        for (const auto* l : {&lay->mis, &lay->tis}) { f.pick(*l, cells); for (const EqCell& c : cells) { p += std::norm(c.z); n += c.noise; } }
        return p - n > 50;             // 100 cells of power 1, or none
    }
    bool fits(const Mis& m) const { return m.mode == hit.mode && m.width == hit.width; }
    struct Best { int at = 0; float margin = 0; };
    static Best bestOf(const std::vector<float>& sum) {
        Best b;
        for (int i = 1; i < (int)sum.size(); i++) if (sum[(size_t)i] > sum[(size_t)b.at]) b.at = i;
        b.margin = 1e9f;
        for (int i = 0; i < (int)sum.size(); i++) if (i != b.at) b.margin = std::min(b.margin, sum[(size_t)b.at] - sum[(size_t)i]);
        return b;
    }
    static void addMis(const MisTable& t, const float* l, std::vector<float>& sum) {
        sum.resize(t.all.size(), 0.f);
        float top = -1e30f;
        for (size_t i = 0; i < sum.size(); i++) { sum[i] = std::max(sum[i], -kMisPenalty) + MisTable::score(t.all[i], l); top = std::max(top, sum[i]); }
        for (float& s : sum) s -= top;
    }
    static float match(const MisTable::Entry& e, const float* l) {
        float a = 1e-9f;
        for (int i = 0; i < 48; i++) a += std::fabs(l[i]);
        return 2 * MisTable::score(e, l) / a;
    }
    // From the newest frame, a head frame
    void readMis() {
        const Frame& q = queue.back();
        if (!table) table = std::make_unique<MisTable>(as);
        addMis(*table, q.mis.data(), misSum);
        const Best b = bestOf(misSum);
        const auto& e = table->all[(size_t)b.at];
        const bool good = fits(e.m) && match(e, q.mis.data()) >= kMisMatch;
        if (misNow >= 0 && b.at == misNow) { misAgainst = 0; return; }
        if (misNow < 0) { if (good && b.margin >= kMisMargin) setMis(b.at, 0); return; }
        if (!good) {
            if (++misAgainst >= 5) { forgetMis(); files.gap(); grid.clear(); nextFrame = -1; }
            return;
        }
        // Since when? Back to the first head frame that likes the new one better
        size_t from = queue.size() - 1;
        for (size_t i = from; i-- > 0;) {
            if (!queue[i].head) { if (i == 0) from = 0; continue; }
            if (MisTable::score(e, queue[i].mis.data()) <= MisTable::score(table->all[(size_t)misNow], queue[i].mis.data())) break;
            from = i;
        }
        setMis(b.at, from);
    }
    // The frames from `from` on are decoded (again); the newest one is too
    void setMis(int at, size_t from) {
        misNow = at; misAgainst = 0;
        tel.mis = table->all[(size_t)at].m; tel.misValid = true;
        tisSum.clear(); tisHeads = 0;
        setCoding();
        char s[120];
        snprintf(s, sizeof s, "data in %d-QAM, code rate %s, %.0f bit/s", 1 << tel.mis.qam, tel.mis.rate34 ? "3/4" : "1/2", tel.bitsPerSec);
        say(s);
        again(from, false);
    }
    void setCoding() {
        const DataCoding d = dataCoding(tel.mis);
        if (!ldpc || ldpc->n() != d.n || ldpc->k() != d.k) ldpc = std::make_unique<LdpcCode>(d.n, d.k);
        coding = d;
        tel.bitsPerSec = (d.packetBytes - 4) * 8.0 * d.blocks / d.packetBlocks / (kFrameLen / kRate);
        files.gap();
        grid.configure(d, as);
        sinceGood = 0; trial = -1; badSince = 0;
    }
    void again(size_t from, bool last) {
        nextFrame = -1;
        for (size_t i = from; i + (last ? 0 : 1) < queue.size(); i++) decode(queue[i]);
    }
    void readTis(const TrackedFrame& f) {
        soften(lay->tis, f, tel.mis.tis16 ? 4 : 2, llr);
        Tis t;
        bool ok = tisDecode(llr.data(), tel.mis.tis16, as, t);
        if (!ok && autoAssume && tel.mis.tis16) {                   // 16 known bits and the CRC-8 passed: that is no accident
            Assumptions b = as;
            b.tisHalvesMixed = !b.tisHalvesMixed;
            if (tisDecode(llr.data(), true, b, t)) { ok = true; as = b; found(); }
        }
        if (!ok) {                                                  // the content stays for a broadcast: add up
            if (tisSum.size() != llr.size() || tisHeads >= 8) { tisSum.assign(llr.size(), 0.f); tisHeads = 0; }
            for (size_t i = 0; i < llr.size(); i++) tisSum[i] += llr[i];
            ok = ++tisHeads > 1 && tisDecode(tisSum.data(), tel.mis.tis16, as, t);
        }
        if (!ok) return;
        tisSum.clear(); tisHeads = 0;
        if (!tel.tisValid || !(tel.tis == t)) {
            char s[120];
            snprintf(s, sizeof s, "station %d, NAVAREA %d, broadcast from %02d:%02d UTC for %d min", t.station, t.area, t.hour, t.minute, t.duration);
            say(s);
        }
        tel.tis = t; tel.tisValid = true;
    }

    // ---------------------------------------------------------------- frames
    void onFrame(const TrackedFrame& f) {
        if (!following) return;
        tel.framesReceived++;
        if (f.K != lay->K || f.ns != modeParams(lay->mode).ns) return;
        const bool head = isHead(f);
        if (queue.size() >= kQueue) queue.pop_front();
        Frame& q = queue.emplace_back();
        q.f = f; q.head = head;
        q.f.mis.clear(); q.f.tis.clear(); q.f.data.clear();
        if (head) { misBitsOf(q); readMis(); if (misNow < 0) findSignalling(); }
        if (misNow >= 0) { decode(queue.back()); findCoding(); }
        show(queue.back());
        publish();
    }
    void softData(const TrackedFrame& f, bool head, const Layout& l, const Assumptions& a, std::vector<float>& out) {
        const size_t used = (size_t)coding.n / 2;
        const int qam = tel.mis.qam;
        Demapper m;
        m.set(qam);
        out.assign((size_t)(coding.blocks * coding.n), 0.f);
        f.pick(head ? l.data : l.dataStd, cells);
        for (size_t i = 0; i < std::min(used, cells.size()); i++) {
            float b[6];
            m.cell(cells[i], b);
            for (int j = 0; j < qam; j++) out[codedBitIndex(qam, used, i, j, a)] = b[j];
        }
    }
    Block decodeBlock(const std::vector<float>& l, int b) {
        Block x;
        x.inFrame = b;
        x.bits.resize((size_t)coding.k);
        x.ok = ldpc->decode(&l[(size_t)(b * coding.n)], x.bits.data());
        return x;
    }
    void decode(Frame& q) {
        if (q.head) readTis(q.f);
        if (nextFrame >= 0 && q.f.number != nextFrame) {
            const int64_t gone = q.f.number - nextFrame;
            if (gone < 0 || gone > 200) { files.gap(); grid.clear(); }
            else for (int64_t i = 0; i < gone * coding.blocks; i++) { Block b; b.inFrame = (int)(i % coding.blocks); grid.push(std::move(b)); }
        }
        nextFrame = q.f.number + 1;
        sinceGood++;
        frameTime = before + q.f.start / kRate;
        q.good = 0;
        std::vector<float> soft;
        softData(q.f, q.head, *lay, as, soft);
        for (int b = 0; b < coding.blocks; b++) {
            Block x = decodeBlock(soft, b);
            (x.ok ? tel.blocksOk : tel.blocksBad)++;
            q.good += x.ok;
            grid.push(std::move(x));
        }
    }
    void onSlot(const uint8_t* bits) {
        const uint64_t revision = files.revision();
        const auto r = files.slot(bits, coding.packetBytes, as.crcData);
        if (r == Reassembler::Slot::Bad) { tel.packetsBad++; badSince++; }
        else {
            (r == Reassembler::Slot::Filler ? tel.packetsFiller : tel.packetsGood)++;
            lastPacket = now();
            if (r == Reassembler::Slot::Packet || !badSince) { sinceGood = 0; trial = -1; badSince = 0; }   // only filler is good: the CRC may be another one
        }
        if (files.revision() != revision) noteTimes();
    }

    // ---------------------------------------------------------------- the open points of the standard
    void found() {
        tel.assumptionsFound = true;
        say("this station differs from the usual reading of the standard: " + (as.describe().empty() ? "back to the defaults" : as.describe()));
    }
    // The MIS does not fit: another CRC, scrambling or place of the signalling?
    void findSignalling() {
        if (!autoAssume) return;
        std::vector<const Frame*> heads;
        for (const Frame& q : queue) if (q.head) heads.push_back(&q);
        if (heads.size() < 3) return;
        float top = kMisMargin;
        Assumptions best = as;
        for (int v = 0; v < 24; v++) {
            Assumptions a = as;
            a.crcSignal = (Assumptions::Crc)(v % 3); a.scrambleSignal = v / 3 & 1; a.tisFirst = v / 6 & 1; a.cellsByCarrier = v / 12 & 1;
            if (a == as) continue;
            const MisTable t(a);
            const auto l = makeLayout(lay->mode, lay->width, a);
            std::vector<float> sum, total(48, 0.f);
            for (const Frame* q : heads) {
                soften(l->mis, q->f, 2, llr);
                addMis(t, llr.data(), sum);
                for (size_t i = 0; i < 48; i++) total[i] += llr[i];
            }
            const Best b = bestOf(sum);
            const auto& e = t.all[(size_t)b.at];
            const float s = MisTable::score(e, total.data());
            if (!fits(e.m) || b.margin < kMisMargin || match(e, total.data()) < 0.7f || s <= top) continue;
            top = s; best = a;
        }
        if (best == as) return;
        as = best;
        found();
        lay = makeLayout(lay->mode, lay->width, as);
        table = std::make_unique<MisTable>(as);
        misSum.clear();
        for (Frame& q : queue) if (q.head) { misBitsOf(q); addMis(*table, q.mis.data(), misSum); }
        setMis(bestOf(misSum).at, 0);
    }
    // The MIS is good but no packet passes: one other way to read the data cells per frame, with every CRC and scrambler when its code blocks pass
    void findCoding() {
        if (!autoAssume || queue.size() < kQueue) return;
        if (sinceGood < (int)kQueue) {                              // packets that lie in a head frame pass: then the other frames are filled in another way
            int heads = 0, headsGood = 0, rest = 0;
            for (const Frame& q : queue) { if (q.head) { heads++; headsGood += q.good == coding.blocks; } else rest += q.good; }
            if (rest || headsGood < 3 || headsGood < heads) return;
            trial = 0;
        }
        const int variants = tel.mis.qam > 2 ? 4 : 2;
        if (++trial >= variants) { if (trial >= variants + 25) trial = -1; return; }
        Assumptions a = as;
        if (trial & 1) a.dataFillsStandardFrame = !a.dataFillsStandardFrame;
        if (trial & 2) a.blocksAcrossBits = !a.blocksAcrossBits;
        const auto l = makeLayout(lay->mode, lay->width, a);
        std::vector<float> soft;
        int tried = 0, passed = 0;
        for (size_t i = queue.size(); i-- > 0 && tried < 4;) {
            if (queue[i].head) continue;
            softData(queue[i].f, false, *l, a, soft);
            tried++; passed += decodeBlock(soft, 0).ok;
        }
        if (passed < 2) return;
        std::vector<Block> run;
        int64_t next = queue.front().f.number;
        for (const Frame& q : queue) {
            if (q.f.number < next || q.f.number - next > 200) return;
            for (; next < q.f.number; next++) run.resize(run.size() + (size_t)coding.blocks);
            softData(q.f, q.head, *l, a, soft);
            for (int b = 0; b < coding.blocks; b++) run.push_back(decodeBlock(soft, b));
            next++;
        }
        std::vector<Assumptions> ways;
        for (int s = 0; s < 4; s++) for (int c = 0; c < 3; c++) { ways.push_back(a); ways.back().scrambleData = (Assumptions::Scramble)s; ways.back().crcData = (Assumptions::Crc)c; }
        std::stable_sort(ways.begin(), ways.end(), [&](const Assumptions& x, const Assumptions& y) {   // the fewest changes first
            const auto n = [&](const Assumptions& w) { return (w.scrambleData != as.scrambleData) + (w.crcData != as.crcData); };
            return n(x) < n(y);
        });
        // A packet counts once, one with a good message head twice; filler only tells about the scrambler
        Bits bits;
        std::vector<uint8_t> useful;
        int top = 1;
        const Assumptions* best = nullptr;
        for (const Assumptions& w : ways) for (int off = 0; off < coding.packetBlocks; off++) {
            int packets = 0, filler = 0;
            for (size_t i = (size_t)off; i + (size_t)coding.packetBlocks <= run.size(); i += (size_t)coding.packetBlocks) {
                if (!assemble([&](int j) -> const Block& { return run[i + (size_t)j]; }, coding, w, bits)) continue;
                PacketHeader h;
                MessageHead m;
                if (isFiller(bits.data(), coding.packetBytes)) filler++;
                else if (parsePacket(bits.data(), coding.packetBytes, w.crcData, h, useful)) packets += h.first && parseHead(useful.data(), useful.size(), w.crcData, m) ? 2 : 1;
            }
            const int score = packets >= 2 ? packets + filler : filler;
            if (score > top) { top = score; best = &w; }
        }
        if (!best || *best == as) return;
        as = *best;
        found();
        lay = l;
        tel.packetsBad -= std::min(tel.packetsBad, badSince);       // they come again
        setCoding();
        again(0, true);
    }

    // ---------------------------------------------------------------- what is shown
    void noteTimes() {
        const double t = frameTime;
        const int64_t wall = (int64_t)std::time(nullptr);
        const Received* c = files.current();
        for (const auto* l : {&files.messages(), &files.fragments()}) for (const Received& m : *l) {
            Times& x = times[m.id];
            if (x.heard == m.heard && x.slot == m.lastSlot) continue;
            if (!x.heard) {
                const bool same = m.firstSlot == currentSlot;
                x.firstSec = same ? currentFrom : t; x.firstWall = same ? currentWall : wall;
            }
            x.lastSec = t; x.lastWall = wall; x.heard = m.heard; x.slot = m.lastSlot;
        }
        if (times.size() > files.messages().size() + files.fragments().size()) std::erase_if(times, [&](const auto& x) { return !known(x.first); });
        if (c && c->firstSlot != currentSlot) { currentSlot = c->firstSlot; currentFrom = t; currentWall = wall; }
        for (uint32_t id : files.takeCompleted()) if (const Received* m = files.find(id)) {
            char s[160];
            snprintf(s, sizeof s, "message %d complete, %s, %u bytes", m->head.number, subjectName(m->head.subject), (unsigned)m->head.length);
            say(s);
        }
    }
    const Received* lookUp(uint32_t id) const {
        if (!id) return files.current();
        for (const Received& f : files.fragments()) if (f.id == id) return &f;
        return files.find(id);
    }
    bool known(uint32_t id) const { return id && lookUp(id); }
    NavdatMessage row(const Received& m) const {
        NavdatMessage r;
        r.id = m.id; r.fragment = !m.hasHead; r.complete = m.complete; r.head = m.head;
        r.typeName = m.hasHead ? typeNameOf(m.head.type) : "";
        char s[64];
        if (m.hasHead) snprintf(s, sizeof s, "navdat_%03d%s%s", m.head.number, m.head.type == 0 ? ".txt" : r.typeName.empty() ? ".bin" : ".", m.head.type == 0 ? "" : r.typeName.c_str());
        else snprintf(s, sizeof s, "navdat_part_%u.bin", (unsigned)m.id);
        r.fileName = s;
        r.size = m.hasHead ? m.head.length : m.held;
        r.received = (int)m.parts.size(); r.total = m.count; r.heard = m.heard;
        r.preview = previewOf(m, as.text);
        if (const auto t = times.find(m.id); t != times.end() && m.id) { r.firstSec = t->second.firstSec; r.lastSec = t->second.lastSec; r.firstWall = t->second.firstWall; r.lastWall = t->second.lastWall; }
        else { r.firstSec = currentFrom; r.firstWall = currentWall; r.lastSec = frameTime; r.lastWall = (int64_t)std::time(nullptr); }
        return r;
    }
    void list() {
        if (files.revision() == rowsRev) return;
        rowsRev = files.revision();
        std::vector<NavdatMessage> out;
        for (const auto* l : {&files.messages(), &files.fragments()}) for (size_t i = l->size(); i-- > 0;) {
            const Received& m = (*l)[i];
            const auto old = std::find_if(rows.begin(), rows.end(), [&](const NavdatMessage& r) { return r.id == m.id; });
            if (old != rows.end() && old->heard == m.heard && old->received == (int)m.parts.size()) out.push_back(std::move(*old)), old->id = 0;
            else out.push_back(row(m));
        }
        rows = std::move(out);
        tel.messages = rows;
    }
    void show(const Frame& q) {
        const TrackedFrame& f = q.f;
        tel.snrDb = f.snrDb; tel.merDb = f.merDb; tel.cfoHz = f.freqHz; tel.clockPpm = f.clockPpm;
        const std::vector<Cell>& which = q.head ? lay->data : lay->dataStd;
        f.pick(which, cells);
        const size_t used = misNow >= 0 ? std::min((size_t)coding.n / 2, cells.size()) : cells.size(), step = (used + kMaxPoints - 1) / kMaxPoints;
        tel.constellation.clear();
        for (size_t i = 0; i < used; i += std::max<size_t>(step, 1)) tel.constellation.push_back(cells[i].z);
        std::vector<float> sum((size_t)(2 * f.K + 1), 0.f), n(sum.size(), 0.f);
        for (size_t i = 0; i < cells.size(); i++) { const size_t k = (size_t)(which[i].k + f.K); sum[k] += cells[i].noise; n[k]++; }
        tel.channelDb.clear();
        float last = 0;
        for (size_t k = 0; k < sum.size() && k < kMaxPoints; k++) {     // carrier 0 is not sent: as the one before
            if (n[k] > 0) last = -10 * std::log10(std::max(sum[k] / n[k], 1e-9f));
            tel.channelDb.push_back(last);
        }
    }
    void publish() {
        using S = NavdatTelemetry::State;
        published = samples;
        tel.timeSec = now();
        if (following) tel.state = misNow < 0 ? S::Tracking : now() - lastPacket < kPacketsFor ? S::Packets : S::Mis;
        else tel.state = det->syncButNoPilots() ? S::SyncOnly : S::Search;
        tel.dataValid = tel.state == S::Packets;
        tel.assumptions = as.describe();
        list();
        const Received* c = files.current();
        tel.onAir = c != nullptr;
        tel.current = c ? row(*c) : NavdatMessage();
        tel.seq++;
    }
};

NavdatReceiver::NavdatReceiver() : p_(std::make_unique<Impl>()) {}
NavdatReceiver::~NavdatReceiver() = default;

void NavdatReceiver::configure(double rate) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->rate = rate;
    p_->ready = std::isfinite(rate) && rate >= kRate;
    if (!p_->ready) DIAG(583926, "The sample rate of %.0f Hz is too low for NAVDAT, so nothing is received.", rate);
    p_->fresh();
}
void NavdatReceiver::setSignalOffset(double hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (!std::isfinite(hz) || hz == p_->offset) return;
    const bool far = std::fabs(hz - p_->offset) > 1;       // less than that the tracker follows
    p_->offset = hz;
    if (far) p_->fresh(); else p_->front.setSignalOffset(hz);
}
void NavdatReceiver::setAssumptions(const Assumptions& a) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->tel.assumptionsFound = false;
    if (a == p_->as) return;
    p_->as = a;
    p_->lay.reset();
    p_->fresh();
}
void NavdatReceiver::setAutoAssume(bool on) { std::lock_guard<std::mutex> lk(p_->mu); p_->autoAssume = on; }
Assumptions NavdatReceiver::assumptions() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->as; }
bool NavdatReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->ready; }
void NavdatReceiver::reset() { std::lock_guard<std::mutex> lk(p_->mu); p_->fresh(); }

void NavdatReceiver::clearResults() {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    m.files.clear(); m.times.clear();
    NavdatTelemetry& t = m.tel;
    t.framesReceived = t.framesMissing = t.packetsGood = t.packetsBad = t.packetsFiller = t.blocksOk = t.blocksBad = 0;
    m.missingBefore = m.following ? -m.trk->missing() : 0;
    m.badSince = 0;
    m.publish();
}
std::string NavdatReceiver::saveResults() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    std::vector<Received> messages = p_->files.messages(), fragments = p_->files.fragments();
    if (const Received* c = p_->files.current()) (c->hasHead ? messages : fragments).push_back(*c);
    return messages.empty() && fragments.empty() ? std::string() : results::pack(messages, fragments, p_->times);
}
bool NavdatReceiver::loadResults(const std::string& blob) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    std::vector<Received> messages, fragments;
    std::map<uint32_t, Times> times;
    if (!results::unpack(blob, messages, fragments, times)) return false;
    m.files.restore(std::move(messages), std::move(fragments));
    std::erase_if(times, [&](const auto& t) { return !m.known(t.first) || !std::isfinite(t.second.firstSec) || !std::isfinite(t.second.lastSec); });
    m.times = std::move(times);
    double last = 0;
    for (auto& [id, t] : m.times) { t.slot = 0; t.heard = m.lookUp(id)->heard; last = std::max(last, t.lastSec); }
    m.before = std::max(m.before, std::min(last, 1e9));        // times go on after the loaded ones
    m.currentSlot = ~0ull;
    m.rows.clear();
    m.publish();
    return true;
}

void NavdatReceiver::feed(const cf32* iq, size_t n) {
    Impl& m = *p_;
    while (n) {
        std::vector<std::string> logs;
        std::function<void(const std::string&)> log;
        {
            std::lock_guard<std::mutex> lk(m.mu);
            if (!m.ready) return;
            const size_t k = std::min(n, (size_t)(m.rate / 10) + 1);
            float bad = 0;
            for (size_t i = 0; i < k; i++) bad += iq[i].real() * 0.f + iq[i].imag() * 0.f;
            const cf32* x = iq;
            if (bad != 0) {                                    // NaN: something in it is not a number
                m.clean.assign(iq, iq + k);
                for (cf32& v : m.clean) if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) v = cf32(0, 0);
                x = m.clean.data();
            }
            m.front.feed(x, k, m.low);
            m.work();
            iq += k; n -= k;
            logs.swap(m.logs);
            log = m.log;
        }
        if (log) for (const std::string& s : logs) log(s);
    }
}
bool NavdatReceiver::telemetry(NavdatTelemetry& out, uint64_t lastSeq) const {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->tel.seq <= lastSeq) return false;
    out = p_->tel;
    return true;
}
std::vector<uint8_t> NavdatReceiver::messageData(uint32_t id) const {
    std::lock_guard<std::mutex> lk(p_->mu);
    const Received* m = p_->lookUp(id);
    return m ? m->data() : std::vector<uint8_t>();
}
std::string NavdatReceiver::messageText(uint32_t id) const {
    std::lock_guard<std::mutex> lk(p_->mu);
    const Received* m = p_->lookUp(id);
    return m ? m->text(p_->as.text) : std::string();
}
void NavdatReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }

ModeTuning navdatTuning() {
    ModeTuning t;
    t.stdMode = 920; t.id = "navdat"; t.name = "NAVDAT (maritime broadcast)";
    t.minMhz = 0.1; t.maxMhz = 30; t.defMhz = navdatChannelsMhz().front();
    t.sampleRate = 2000000; t.basebandHz = 1750000; t.bandwidthMhz = 0.01;
    t.minSampleRate = kRate;
    t.tuneOffsetHz = 20000;   // as the other HF modes: the radio sits 20 kHz above the channel, away from its DC spike
    return t;
}
std::vector<double> navdatChannelsMhz() { return {0.5, 4.226, 6.3375, 8.443, 12.6635, 16.9095, 22.4505}; }

std::string navdatSummary(const NavdatTelemetry& t) {
    using S = NavdatTelemetry::State;
    if (t.state == S::Search) return "NAVDAT: searching";
    if (t.state == S::SyncOnly) return "NAVDAT: a synchronisation symbol, but the pilots do not fit";
    char s[120];
    snprintf(s, sizeof s, "NAVDAT mode %c, %d kHz, SNR %.0f dB", modeParams(t.mode).name, widthKhz(t.width), t.snrDb);
    std::string out = s;
    if (t.onAir && t.current.total) { snprintf(s, sizeof s, ", message %d: %d of %d packets", t.current.head.number, t.current.received, t.current.total); out += s; }
    return out;
}

} // namespace dect2
