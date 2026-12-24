// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MHEG-5 interpreter on the synthetic application of tests/tv/mheg_gen.h: start-up, scene change, keys, variables, timers, Quit, and bad input (missing files,
// event loops, damaged BER). Synthetic only: no real UK application was available.
#include "dect2/common/png.h"
#include "dect2/tv/mheg_engine.h"
#include "mheg_gen.h"
#include <map>
using namespace dect2;
using namespace mhegtest;
#include "../common/test_util.h"

static std::vector<uint8_t> tinyPng() {   // never decoded here, only carried
    return {0x89, 'P', 'N', 'G', 13, 10, 26, 10, 1, 2, 3};
}
static MhegEngine::Fetch fetchFrom(const std::map<std::string, std::vector<uint8_t>>& m) {
    return [&m](const std::string& p, std::vector<uint8_t>& out) { auto it = m.find(p); if (it == m.end()) return false; out = it->second; return true; };
}
static std::string texts(const MhegRender& r) {
    std::string s;
    for (auto& o : r.ops) if (o.kind == MhegDrawOp::Text) s += "[" + o.text + "]";
    return s;
}

int main() {
    auto app = makeTestApp(tinyPng());
    std::map<std::string, std::vector<uint8_t>> files;
    for (auto& f : app.files) files[f.path] = f.data;

    {   // start-up, keys, timers, scene changes, Quit
        MhegEngine e(fetchFrom(files));
        CHECK(e.start("a", 0), "start");
        CHECK(e.running() && e.scene() == "s1", "scene s1 after start-up, got '%s'", e.scene().c_str());
        MhegRender r = e.render();
        CHECK(r.ops.size() == 3 && r.ops[0].kind == MhegDrawOp::Rectangle && texts(r) == "[Press red]" && r.ops[2].kind == MhegDrawOp::Bitmap && !r.ops[2].image.empty(), "first picture: %zu ops %s", r.ops.size(), texts(r).c_str());
        CHECK(r.ops[0].fill == 0x0000A0FFu && r.ops[0].x == 60 && r.ops[0].w == 300, "rectangle colour and place");
        CHECK(r.links == 5, "5 links, got %d", r.links);
        e.key(MhegKeys::Red); e.step(10);
        r = e.render();
        CHECK(texts(r) == "[Red pressed]", "red key: %s", texts(r).c_str());
        CHECK(e.variableText("s1", 4) == "1", "presses variable is 1");
        e.key(MhegKeys::Green); e.step(100);
        CHECK(texts(e.render()) == "[Red pressed]", "timer not yet fired");
        e.step(599);
        CHECK(texts(e.render()) == "[Red pressed]", "timer 1 ms early");
        e.step(600);
        CHECK(texts(e.render()) == "[Red pressed][Timer fired]", "timer fired: %s", texts(e.render()).c_str());
        e.key(MhegKeys::Yellow); e.step(700);
        CHECK(e.scene() == "s2" && texts(e.render()) == "[Second scene]", "scene s2");
        e.key(MhegKeys::Red); e.step(710);
        CHECK(e.scene() == "s2" && e.running(), "red does nothing in s2");
        e.key(MhegKeys::Blue); e.step(800);
        CHECK(e.scene() == "s1" && texts(e.render()) == "[Press red]", "back in a fresh s1");
        e.key(MhegKeys::Blue); e.step(900);
        CHECK(!e.running(), "blue in s1 quits");
        e.key(MhegKeys::Red); e.step(1000);
        CHECK(!e.running(), "stays stopped");
    }
    {   // a missing scene file: the application runs, the scene is empty, the failure is counted
        auto m = files; m.erase("s1");
        MhegEngine e(fetchFrom(m));
        CHECK(e.start("a", 0) && e.running() && e.scene().empty() && e.render().ops.empty() && e.stats().fetchFailures >= 1, "missing scene handled");
        CHECK(!MhegEngine(fetchFrom(m)).start("nothing", 0), "missing application");
        auto m2 = files; m2.erase("img/p.png");
        MhegEngine e2(fetchFrom(m2));
        e2.start("a", 0);
        auto r = e2.render();
        CHECK(r.ops.size() == 3 && r.ops[2].missing && r.ops[2].image.empty(), "missing bitmap marked");
    }
    {   // an event loop: a Link on is-running of the scene that sends is-running again, forever; and an action storm
        const std::string g = "s1";
        MhegNode loop = link(2, g, integer(0), kIsRunning, 0, false, {cons(2, 184, {integer(0), integer(0), enumv(kIsRunning)})});
        auto m = files;
        m["s1"] = mhegEncode(cons(2, 1, {ext(g, 0), cons(2, 8, {loop}), ctxInt(51, 4)}));
        MhegEngine e(fetchFrom(m));
        e.start("a", 0);
        CHECK(!e.running(), "runaway event loop stops the application");
        bool said = false;
        for (auto& l : e.log()) if (l.find("runaway") != std::string::npos) said = true;
        CHECK(said, "runaway logged");
        // scene A and B transition to each other at start-up: bounded per step
        MhegNode tA = cons(2, 1, {ext("s1", 0), cons(2, 5, {transitionTo("s2")}), ctxInt(51, 4)});
        MhegNode tB = cons(2, 1, {ext("s2", 0), cons(2, 5, {transitionTo("s1")}), ctxInt(51, 4)});
        auto m3 = files; m3["s1"] = mhegEncode(tA); m3["s2"] = mhegEncode(tB);
        MhegEngine e3(fetchFrom(m3));
        e3.start("a", 0);
        CHECK(!e3.running(), "endless scene ping-pong stops");
    }
    {   // damaged files: flipped bytes must never crash or hang, whatever the engine does with them
        unsigned seed = 7;
        int started = 0;
        for (int iter = 0; iter < 300; iter++) {
            auto m = files;
            for (const char* name : {"a", "s1", "s2"}) {
                auto& d = m[name];
                int flips = 1 + (int)(seed % 5);
                for (int k = 0; k < flips; k++) { seed = seed * 1103515245u + 12345u; d[(seed >> 8) % d.size()] ^= (uint8_t)(1 + (seed >> 20) % 255); }
                if (iter % 7 == 0) d.resize(d.size() * 2 / 3);
            }
            MhegEngine e(fetchFrom(m));
            if (e.start("a", 0)) started++;
            for (int k : {100, 101, 102, 103, 100}) { e.key(k); e.step(1000 + k); }
            e.render();
        }
        CHECK(started > 0, "some damaged variants still start (%d)", started);
    }
    {   // oversized content and a flood of keys do not grow memory without bound
        MhegLimits lim; lim.stringBytes = 12;
        MhegEngine e(fetchFrom(files), lim);
        e.start("a", 0);
        for (int i = 0; i < 1000; i++) e.key(MhegKeys::Digit0);
        e.step(10);
        CHECK(e.running(), "key flood handled");
        CHECK(e.render().ops[1].text == "Press red", "short text kept under the limit");
    }
    {   // Hotspot / PushButton: arrows move the highlight, Select and a click raise IsSelected; the files come from a synthetic DSM-CC object carousel
        const std::string g = "m";
        auto hs = [&](int num, int tag, int x, int y) { return cons(2, tag, {ext(g, num), ints2(76, 100, 40), ints2(77, x, y)}); };
        auto shown = [&](int num, const char* t, int y) { return cons(2, 29, {ext(g, num), ints2(76, 200, 30), ints2(77, 300, y), inl(t), ctxBool(56, false)}); };
        const int kHighOn = 17, kSel = 21;
        std::vector<MhegNode> items = {hs(1, 26, 50, 50), hs(2, 28, 300, 50), hs(3, 28, 50, 300),
                                       shown(11, "Weather", 10), shown(12, "Stocks", 40), shown(13, "News", 70), shown(14, "Focus", 100),
                                       link(21, g, integer(1), kSel, 0, false, {act(115, integer(11))}),
                                       link(22, g, integer(2), kSel, 0, false, {act(115, integer(12))}),
                                       link(23, g, integer(3), kSel, 0, false, {act(115, integer(13))}),
                                       link(24, g, integer(2), kHighOn, 0, false, {act(115, integer(14))})};
        std::vector<DsmccTestFile> cf = {{"a", mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("m")})}))},
                                         {"m", mhegEncode(cons(2, 1, {ext(g, 0), cons(2, 8, items), ctxInt(51, 4), ints2(52, 720, 576)}))}};
        DsmccCarousel car;
        for (auto& sec : buildObjectCarousel(cf, 7, 64, true)) car.section(sec.data(), (int)sec.size());
        std::map<std::string, std::vector<uint8_t>> m;
        for (auto& f : car.files()) m[f.path] = f.data;
        CHECK(m.count("a") && m.count("m"), "carousel download delivers the application files");
        MhegEngine e(fetchFrom(m));
        CHECK(e.start("a", 0) && e.scene() == "m", "application starts from the carousel files");
        CHECK(e.render().interactive == 3, "three interactive items");
        e.key(MhegKeys::Select); e.step(1);
        CHECK(texts(e.render()).empty(), "Select without a highlight selects nothing");
        e.key(MhegKeys::Right); e.step(2);   // first key highlights the first item
        CHECK(e.render().focus == 1, "first arrow key highlights the first item");
        e.key(MhegKeys::Right); e.step(3);
        CHECK(e.render().focus == 2 && texts(e.render()) == "[Focus]", "Right moves to the item on the right, HighlightOn fires");
        e.key(MhegKeys::Select); e.step(4);
        CHECK(texts(e.render()) == "[Stocks][Focus]", "Select raises IsSelected on the highlighted item (%s)", texts(e.render()).c_str());
        e.key(MhegKeys::Left); e.key(MhegKeys::Down); e.step(5);
        CHECK(e.render().focus == 3, "Left then Down reaches the item below");
        e.click(60, 60); e.step(6);
        CHECK(e.render().focus == 1 && texts(e.render()).find("Weather") != std::string::npos, "a click selects the item under the pointer");
        e.click(600, 500); e.step(7);
        CHECK(e.render().focus == 1, "a click on empty space changes nothing");
        CHECK(e.running(), "still running");
    }
    {   // standard UK/HK runtime extensions: inactive Link, IndirectReference, TestVariable (219),
        // ContentAvailable (2), GetTextData (163), LockScreen (167)/UnlockScreen (224),
        // GSI, BSI, SES, CTO, and TransitionTo via ObjectRefVariable.
        auto ind = [](int obj) { return cons(2, 236, {integer(obj)}); };
        auto pBool = [](const MhegNode& v) { return cons(2, 225, {v}); };
        auto pInt = [](const MhegNode& v) { return cons(2, 226, {v}); };
        auto pStr = [](const MhegNode& v) { return cons(2, 227, {v}); };
        auto pObj = [](const MhegNode& v) { return cons(2, 228, {v}); };
        auto callProg = [](int prog, int okVar, std::vector<MhegNode> params) {
            return cons(2, 120, {integer(prog), integer(okVar), cons(0, 16, std::move(params))});
        };
        auto testVar = [](int var, int op, const MhegNode& rhs) {
            return cons(2, 219, {integer(var), integer(op), rhs});
        };
        auto linkActive = [](int num, const std::string& g, const MhegNode& src, int ev, const MhegNode& data, bool active, std::vector<MhegNode> eff) {
            std::vector<MhegNode> cond = {src, enumv(ev), data};
            return cons(2, 20, {ext(g, num), ctxBool(56, active), cons(2, 62, cond), cons(2, 63, std::move(eff))});
        };
        auto resProg = [](int num, const std::string& g, const std::string& name) {
            return cons(2, 9, {ext(g, num), prim(2, 64, bytes(name)), ctxBool(65, false)});
        };
        auto strVar = [](int num, const std::string& g, const std::string& init) {
            return cons(2, 17, {ext(g, num), cons(2, 67, {octets(init)})});
        };
        auto boolVar = [](int num, const std::string& g, bool init) {
            return cons(2, 15, {ext(g, num), cons(2, 67, {prim(0, 1, {(uint8_t)(init ? 0xFF : 0)})})});
        };
        auto objVar = [](int num, const std::string& g, int initNum) {
            return cons(2, 18, {ext(g, num), cons(2, 67, {cons(2, 68, {integer(initNum)})})});
        };
        auto intVar = [](int num, const std::string& g, int64_t init) {
            return cons(2, 16, {ext(g, num), cons(2, 67, {integer(init)})});
        };

        const std::string g1 = "boot";
        std::vector<MhegNode> items1 = {
            resProg(1, g1, "GSI"), resProg(2, g1, "BSI"), resProg(3, g1, "SES"), resProg(4, g1, "CTO"),
            boolVar(10, g1, false), intVar(11, g1, 0), intVar(12, g1, 0),
            intVar(13, g1, 0), intVar(14, g1, 0), intVar(15, g1, 0), intVar(22, g1, 0),
            strVar(16, g1, ""), strVar(17, g1, ""), intVar(18, g1, 0),
            strVar(19, g1, ""), intVar(20, g1, 0),
            objVar(21, g1, 21),
            cons(2, 29, {ext(g1, 30), ints2(76, 0, 0), refc("data.txt")}),
            // Inactive link must stay dormant until activated
            linkActive(40, g1, integer(0), kUserInput, integer(100), false, {setVarInt(12, 99)}),
            // ContentAvailable on text 30 fires GetTextData -> SES -> CTO -> mark 11
            link(41, g1, integer(30), 2, 0, false, {
                cons(2, 167, {}),
                cons(2, 163, {integer(30), integer(16)}),
                callProg(3, 10, {pStr(ind(16)), pInt(integer(1)), pStr(octets("@k|")), pStr(ind(17)), pInt(ind(18))}),
                callProg(3, 10, {pStr(ind(16)), pInt(ind(18)), pStr(octets("|")), pStr(ind(17)), pInt(ind(18))}),
                callProg(3, 10, {pStr(ind(16)), pInt(ind(18)), pStr(octets("@missing|")), pStr(ind(19)), pInt(ind(20))}),
                callProg(1, 10, {pStr(octets("dvb://7ffe..53")), pInt(ind(11))}),
                callProg(2, 10, {pInt(ind(11)), pInt(ind(22)), pInt(ind(13)), pInt(ind(14)), pInt(ind(15))}),
                callProg(4, 10, {pStr(ind(17)), pInt(integer(0)), pObj(ind(21))}),
                cons(2, 224, {}),
                testVar(11, 1, pInt(integer(2))),
                act(115, integer(40)),
            }),
            // TestEvent(true) on var 11 -> TransitionTo via indirect ObjectRefVariable 21
            linkActive(42, g1, integer(11), 23, prim(0, 1, {0xFF}), true, {cons(2, 222, {ind(21), prim(0, 5, {})})}),
        };
        std::map<std::string, std::vector<uint8_t>> m;
        m["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo(g1)})}));
        m[g1] = mhegEncode(cons(2, 1, {ext(g1, 0), cons(2, 8, items1), ctxInt(51, 4), ints2(52, 720, 576)}));
        m["next.m"] = mhegEncode(cons(2, 1, {ext("next.m", 0), cons(2, 8, {
            cons(2, 29, {ext("next.m", 1), ints2(76, 100, 30), ints2(77, 10, 10), inl("Arrived")}),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        m["data.txt"] = bytes("@k|next.m|tail");

        MhegEngine e(fetchFrom(m));
        e.setServices({{0x7FFE, 1, 82}, {0x7FFE, 1, 83}}, 0);
        // First confirm inactive link does NOT fire if we only test it before activation
        CHECK(e.start("a", 0), "extended app starts");
        CHECK(e.scene() == "next.m", "ContentAvailable + GetTextData + SES + CTO + GSI + TestVariable transitioned to next.m (got '%s')", e.scene().c_str());
        CHECK(texts(e.render()) == "[Arrived]", "arrived scene text: %s", texts(e.render()).c_str());
        CHECK(e.stats().unsupported == 0, "no unsupported actions/programs (%llu)", (unsigned long long)e.stats().unsupported);

        // Verify direct inactive Link behavior without activation
        std::map<std::string, std::vector<uint8_t>> mDormant;
        mDormant["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("d")})}));
        mDormant["d"] = mhegEncode(cons(2, 1, {ext("d", 0), cons(2, 8, {
            intVar(1, "d", 7),
            linkActive(2, "d", integer(0), kUserInput, integer(100), false, {setVarInt(1, 99)}),
            linkActive(3, "d", integer(0), kUserInput, integer(101), true, {act(115, integer(2))}),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine ed(fetchFrom(mDormant));
        ed.start("a", 0);
        ed.key(MhegKeys::Red); ed.step(1);
        CHECK(ed.variableText("d", 1) == "7", "inactive link ignored Red key");
        ed.key(MhegKeys::Green); ed.step(2);
        ed.key(MhegKeys::Red); ed.step(3);
        CHECK(ed.variableText("d", 1) == "99", "activated link handled Red key");
        CHECK(ed.stats().unsupported == 0, "dormant test had zero unsupported");

        // Verify 5-arg BSI (nid/onid/tsid/sid), CallSucceeded==true on miss, SES clamping/empty sep,
        // GSI rec://svc/def & rec://svc/lcn/83, sync TestEvent (Activate->TestVariable->Deactivate),
        // SendEvent preserving string "005", unloaded ObjectRef comparison, and LockScreen/UnlockScreen.
        std::map<std::string, std::vector<uint8_t>> mSi;
        mSi["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("si")})}));
        mSi["si"] = mhegEncode(cons(2, 1, {ext("si", 0), cons(2, 8, {
            resProg(1, "si", "GSI"), resProg(2, "si", "BSI"), resProg(3, "si", "SES"), resProg(4, "si", "CTO"),
            boolVar(10, "si", false), intVar(11, "si", 0),
            intVar(12, "si", 0), intVar(13, "si", 0), intVar(14, "si", 0), intVar(17, "si", 0),
            strVar(15, "si", "keep"), intVar(16, "si", 0),
            intVar(18, "si", 0), intVar(19, "si", 0), intVar(21, "si", 0),
            boolVar(22, "si", false), boolVar(23, "si", false),
            strVar(24, "si", ""), intVar(25, "si", 0),
            strVar(26, "si", ""), intVar(27, "si", 0),
            strVar(28, "si", "005"), intVar(29, "si", 0),
            objVar(30, "si", 30), intVar(31, "si", 0),
            cons(2, 29, {ext("si", 40), ints2(76, 100, 30), ints2(77, 10, 10), inl("Before")}),
            linkActive(50, "si", integer(11), 23, prim(0, 1, {0xFF}), false, {setVarInt(21, 77)}),
            linkActive(51, "si", integer(0), 6, integer(99), true, {setVarInt(29, 55)}),
            linkActive(52, "si", integer(0), 6, octets("005"), true, {setVarInt(29, 88)}),
            linkActive(53, "si", integer(30), 23, prim(0, 1, {0xFF}), true, {setVarInt(31, 44)}),
            link(20, "si", integer(0), kIsRunning, 0, false, {
                callProg(1, 10, {pStr(octets("rec://svc/def")), pInt(ind(11))}),
                callProg(2, 10, {pInt(ind(11)), pInt(ind(12)), pInt(ind(13)), pInt(ind(14)), pInt(ind(17))}),
                callProg(1, 22, {pStr(octets("rec://svc/lcn/82")), pInt(ind(18))}),
                callProg(1, 23, {pStr(octets("dvb://0001.0002.9999")), pInt(ind(19))}),
                callProg(3, 10, {pStr(octets("abc")), pInt(integer(1)), pStr(octets("zzz")), pStr(ind(15)), pInt(ind(16))}),
                callProg(3, 10, {pStr(octets("abc")), pInt(integer(0)), pStr(octets("b")), pStr(ind(24)), pInt(ind(25))}),
                callProg(3, 10, {pStr(octets("abc")), pInt(integer(2)), pStr(octets("")), pStr(ind(26)), pInt(ind(27))}),
                // Synchronous TestEvent: Activate -> TestVariable -> Deactivate
                act(115, integer(50)), testVar(11, 1, pInt(integer(2))), act(125, integer(50)),
                // SendEvent must preserve OctetString "005" instead of coercing to int 5
                cons(2, 184, {integer(0), integer(0), enumv(6), ind(28)}),
                // Unloaded external ObjectRef comparison
                callProg(4, 10, {pStr(octets("unloaded.m")), pInt(integer(0)), pObj(ind(30))}),
                testVar(30, 1, pObj(ext("unloaded.m", 0))),
            }),
            link(60, "si", integer(0), kUserInput, 100, true, {
                cons(2, 167, {}),
                cons(2, 193, {integer(40), octets("Hidden")}),
            }),
            link(61, "si", integer(0), kUserInput, 101, true, {
                cons(2, 224, {}),
            }),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine es(fetchFrom(mSi));
        es.setServices({{0x7FFE, 2, 82, 0x3333, 82}, {0x7FFE, 2, 83, 0x3333, 83}}, 1);
        es.start("a", 0);
        CHECK(es.variableText("si", 11) == "2", "GSI def returned 1-based index 2 (got %s)", es.variableText("si", 11).c_str());
        CHECK(es.variableText("si", 12) == "13107" && es.variableText("si", 13) == "32766" &&
              es.variableText("si", 14) == "2" && es.variableText("si", 17) == "83",
              "5-arg BSI returned nid/onid/tsid/sid (%s/%s/%s/%s)",
              es.variableText("si", 12).c_str(), es.variableText("si", 13).c_str(),
              es.variableText("si", 14).c_str(), es.variableText("si", 17).c_str());
        CHECK(es.variableText("si", 18) == "1" && es.variableText("si", 22) == "true", "GSI lcn/82 returned 1 and succeeded");
        CHECK(es.variableText("si", 19) == "-1" && es.variableText("si", 23) == "true", "GSI miss returned -1 with CallSucceeded=true");
        CHECK(es.variableText("si", 15).empty() && es.variableText("si", 16) == "-1" && es.variableText("si", 10) == "true",
              "SES not-found cleared string, returned -1, CallSucceeded=true");
        CHECK(es.variableText("si", 24) == "a" && es.variableText("si", 25) == "3", "SES clamped startIdx=0 -> 'a', 3");
        CHECK(es.variableText("si", 26).empty() && es.variableText("si", 27) == "2", "SES empty sep succeeded at startIdx=2");
        CHECK(es.variableText("si", 21) == "77", "sync TestEvent fired inside Activate->TestVariable->Deactivate");
        CHECK(es.variableText("si", 29) == "88", "SendEvent preserved string '005'");
        CHECK(es.variableText("si", 31) == "44", "TestVariable compared unloaded external ObjectReference");
        CHECK(texts(es.render()) == "[Before]", "initial unlocked text");
        es.key(MhegKeys::Red); es.step(10);
        CHECK(texts(es.render()) == "[Before]", "LockScreen held previous frame across step");
        es.key(MhegKeys::Green); es.step(20);
        CHECK(texts(es.render()) == "[Hidden]", "UnlockScreen revealed updated text");

        // Deferred ContentAvailable when carousel file arrives after invalidateFiles()
        std::map<std::string, std::vector<uint8_t>> mLate;
        mLate["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("late")})}));
        mLate["late"] = mhegEncode(cons(2, 1, {ext("late", 0), cons(2, 8, {
            strVar(2, "late", ""),
            cons(2, 29, {ext("late", 3), ints2(76, 100, 30), refc("late.txt")}),
            link(4, "late", integer(3), 2, 0, false, {cons(2, 163, {integer(3), integer(2)})}),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine el(fetchFrom(mLate));
        el.start("a", 0);
        CHECK(el.variableText("late", 2).empty(), "late text not yet arrived");
        mLate["late.txt"] = bytes("arrived!");
        el.invalidateFiles();
        el.step(50);
        CHECK(el.variableText("late", 2) == "arrived!", "deferred ContentAvailable fired after invalidateFiles()");
        // Verify ISO/IEC 13522-5 Int <-> OctetString coercion in SetVariable, Append and TestVariable
        std::map<std::string, std::vector<uint8_t>> mCoerce;
        mCoerce["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("c")})}));
        mCoerce["c"] = mhegEncode(cons(2, 1, {ext("c", 0), cons(2, 8, {
            strVar(1, "c", "0005"),
            intVar(2, "c", 0),
            strVar(3, "c", "@F"),
            intVar(4, "c", 0),
            link(10, "c", integer(0), kIsRunning, 0, false, {
                cons(2, 212, {integer(2), pInt(ind(1))}),
                cons(2, 118, {integer(3), ind(2)}),
                cons(2, 118, {integer(3), octets("|")}),
                testVar(2, 1, pStr(octets("5"))),
            }),
            linkActive(11, "c", integer(2), 23, prim(0, 1, {0xFF}), true, {setVarInt(4, 1)}),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine ec(fetchFrom(mCoerce));
        ec.start("a", 0);
        CHECK(ec.variableText("c", 2) == "5", "Str '0005' coerced to Int 5 (got %s)", ec.variableText("c", 2).c_str());
        CHECK(ec.variableText("c", 3) == "@F5|", "Int 5 appended to Str as '@F5|' (got %s)", ec.variableText("c", 3).c_str());
        CHECK(ec.variableText("c", 4) == "1", "TestVariable Int 5 == Str '5' fired true");

        // Verify self-looping sync TestEvent stops safely without stack overflow,
        // SetVariable stores unloaded ObjectRef, wrong outVar type fails, and malformed dvb:// returns -1.
        std::map<std::string, std::vector<uint8_t>> mEdge;
        mEdge["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("edge")})}));
        mEdge["edge"] = mhegEncode(cons(2, 1, {ext("edge", 0), cons(2, 8, {
            resProg(1, "edge", "GSI"),
            intVar(2, "edge", 1),
            boolVar(3, "edge", true), boolVar(4, "edge", true),
            objVar(5, "edge", 5), intVar(6, "edge", 0),
            link(10, "edge", integer(0), kIsRunning, 0, false, {
                callProg(1, 3, {pStr(octets("dvb://7ffe..")), pInt(integer(2))}),
                callProg(1, 4, {pStr(octets("dvb://..53")), pInt(ind(6))}),
                cons(2, 212, {integer(5), pObj(ext("future.m", 0))}),
                testVar(5, 1, pObj(ext("future.m", 0))),
            }),
            linkActive(11, "edge", integer(5), 23, prim(0, 1, {0xFF}), true, {setVarInt(2, 42)}),
            link(12, "edge", integer(0), kUserInput, 100, true, {testVar(2, 1, pInt(integer(42)))}),
            linkActive(13, "edge", integer(2), 23, prim(0, 1, {0xFF}), true, {testVar(2, 1, pInt(integer(42)))}),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine ee(fetchFrom(mEdge));
        ee.setServices({{0x7FFE, 1, 82, 0x7FFE, 82}, {0x7FFE, 1, 83, 0x7FFE, 83}}, 0);
        ee.start("a", 0);
        CHECK(ee.variableText("edge", 3) == "false", "direct non-indirect outVar failed CallSucceeded");
        CHECK(ee.variableText("edge", 6) == "-1" && ee.variableText("edge", 4) == "true", "dvb://..53 rejected missing ONID");
        CHECK(ee.variableText("edge", 2) == "42", "SetVariable saved unloaded ObjectRef and TestVariable matched");
        ee.key(MhegKeys::Red); ee.step(10);
        CHECK(!ee.running(), "self-looping sync TestEvent stopped safely");

        // 1) Multi-action self-looping sync TestEvent must stop cleanly via pending-work cap (no OOM).
        std::map<std::string, std::vector<uint8_t>> mWorkCap;
        mWorkCap["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("wc")})}));
        mWorkCap["wc"] = mhegEncode(cons(2, 1, {ext("wc", 0), cons(2, 8, {
            intVar(1, "wc", 1),
            link(10, "wc", integer(0), kUserInput, 100, true, {testVar(1, 1, pInt(integer(1)))}),
            linkActive(11, "wc", integer(1), 23, prim(0, 1, {0xFF}), true, {
                testVar(1, 1, pInt(integer(1))),
                setVarInt(1, 1), setVarInt(1, 1), setVarInt(1, 1), setVarInt(1, 1),
            }),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegLimits wcLim;
        wcLim.actionsPerStep = 64;
        MhegEngine ewc(fetchFrom(mWorkCap), wcLim);
        ewc.start("a", 0);
        ewc.key(MhegKeys::Red); ewc.step(10);
        CHECK(!ewc.running() && ewc.stats().actions <= 64, "multi-action sync TestEvent bounded by pending-work cap");

        // 2) Indirect self-Launch loop via ObjectRefVariable must stop via transLeft (no stack overflow).
        std::map<std::string, std::vector<uint8_t>> mSelfLaunch;
        mSelfLaunch["self"] = mhegEncode(cons(2, 0, {ext("self", 0), cons(2, 8, {
            resProg(1, "self", "CTO"),
            boolVar(2, "self", false),
            objVar(3, "self", 0),
        }), cons(2, 5, {
            callProg(1, 2, {pStr(octets("self")), pInt(integer(0)), pObj(ind(3))}),
            cons(2, 166, {ind(3)}),
        })}));
        MhegLimits slLim;
        slLim.transitionsPerStep = 5;
        MhegEngine esl(fetchFrom(mSelfLaunch), slLim);
        esl.start("self", 0);
        CHECK(!esl.running() && esl.stats().transitions <= 6, "indirect self-Launch loop stopped via transLeft");

        // 3) Async event pre-collection: Link1 activates inactive Link2 (must NOT fire on same press)
        //    and deactivates active Link3 (must STILL fire on same press).
        std::map<std::string, std::vector<uint8_t>> mPre;
        mPre["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("pre")})}));
        mPre["pre"] = mhegEncode(cons(2, 1, {ext("pre", 0), cons(2, 8, {
            intVar(1, "pre", 0), intVar(2, "pre", 0), intVar(3, "pre", 0),
            link(10, "pre", integer(0), kUserInput, 100, true, {
                setVarInt(1, 1),
                act(115, integer(11)),
                act(125, integer(12)),
            }),
            linkActive(11, "pre", integer(0), kUserInput, integer(100), false, {setVarInt(2, 99)}),
            linkActive(12, "pre", integer(0), kUserInput, integer(100), true, {setVarInt(3, 77)}),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine ep(fetchFrom(mPre));
        ep.start("a", 0);
        ep.key(MhegKeys::Red); ep.step(10);
        CHECK(ep.variableText("pre", 1) == "1", "async Link1 fired on first Red press");
        CHECK(ep.variableText("pre", 2) == "0", "async Link2 activated mid-event did NOT fire on same press");
        CHECK(ep.variableText("pre", 3) == "77", "async Link3 deactivated mid-event STILL fired on same press");
        ep.key(MhegKeys::Red); ep.step(20);
        CHECK(ep.variableText("pre", 2) == "99", "async Link2 fired on subsequent Red press");

        // 4) Strict resident program parameter typing & strict GSI LCN parsing.
        std::map<std::string, std::vector<uint8_t>> mStrict;
        mStrict["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("st")})}));
        mStrict["st"] = mhegEncode(cons(2, 1, {ext("st", 0), cons(2, 8, {
            resProg(1, "st", "GSI"),
            boolVar(2, "st", true), boolVar(3, "st", true),
            boolVar(4, "st", false), boolVar(5, "st", false), boolVar(6, "st", false),
            intVar(10, "st", 9), intVar(11, "st", 9), intVar(12, "st", 9), intVar(13, "st", 9),
            intVar(14, "st", 9), intVar(15, "st", 9),
            link(20, "st", integer(0), kIsRunning, 0, false, {
                callProg(1, 2, {pInt(integer(123)), pInt(ind(10))}),
                callProg(1, 3, {pStr(octets("rec://svc/cur")), pStr(ind(11))}),
                callProg(1, 4, {pStr(octets("rec://svc/lcn/82abc")), pInt(ind(12))}),
                callProg(1, 5, {pStr(octets("rec://svc/lcn/082")), pInt(ind(13))}),
                callProg(1, 6, {pStr(octets("rec://svc/lcn/82")), pInt(ind(14))}),
            }),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine est(fetchFrom(mStrict));
        est.setServices({{0x7FFE, 1, 82, 0x7FFE, 82}}, 0);
        est.start("a", 0);
        CHECK(est.variableText("st", 2) == "false", "GSI rejected integer arg for string parameter");
        CHECK(est.variableText("st", 3) == "false", "GSI rejected pStr wrapper for int outVar");
        CHECK(est.variableText("st", 4) == "true" && est.variableText("st", 12) == "-1", "GSI rejected lcn/82abc");
        CHECK(est.variableText("st", 5) == "true" && est.variableText("st", 13) == "-1", "GSI rejected lcn/082");
        CHECK(est.variableText("st", 6) == "true" && est.variableText("st", 14) == "1", "GSI matched strict lcn/82");

        // 5) CTO preserves relative vs root path semantics in subdirectory app "dir1/a".
        std::map<std::string, std::vector<uint8_t>> mDir;
        mDir["dir1/a"] = mhegEncode(cons(2, 0, {ext("dir1/a", 0), cons(2, 8, {
            resProg(1, "dir1/a", "CTO"),
            boolVar(2, "dir1/a", false), boolVar(3, "dir1/a", false),
            objVar(4, "dir1/a", 4), objVar(5, "dir1/a", 5),
            intVar(6, "dir1/a", 0),
            linkActive(10, "dir1/a", integer(4), 23, prim(0, 1, {0xFF}), true, {setVarInt(6, 1)}),
        }), cons(2, 5, {
            callProg(1, 2, {pStr(octets("/bar")), pInt(integer(0)), pObj(ind(4))}),
            callProg(1, 3, {pStr(octets("//bar")), pInt(integer(0)), pObj(ind(5))}),
            testVar(4, 2, pObj(ind(5))),
            cons(2, 222, {ind(4)}),
        })}));
        mDir["dir1/bar"] = mhegEncode(cons(2, 1, {ext("dir1/bar", 0), cons(2, 8, {
            link(20, "dir1/bar", integer(0), kUserInput, 101, true, {cons(2, 222, {cons(2, 236, {ext("dir1/a", 5)})})}),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        mDir["bar"] = mhegEncode(cons(2, 1, {ext("bar", 0), cons(2, 8, {}), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine edir(fetchFrom(mDir));
        edir.start("dir1/a", 0);
        CHECK(edir.variableText("dir1/a", 6) == "1", "CTO('/bar') and CTO('//bar') compared unequal in dir1/a");
        CHECK(edir.scene() == "dir1/bar", "indirect TransitionTo via '/bar' loaded 'dir1/bar' (got %s)", edir.scene().c_str());
        edir.key(MhegKeys::Green); edir.step(10);
        CHECK(edir.scene() == "bar", "indirect TransitionTo via '//bar' loaded root 'bar' (got %s)", edir.scene().c_str());

        // 6) SetVariable preserves IntegerVariable type on failed string-to-int conversion.
        std::map<std::string, std::vector<uint8_t>> mKeepInt;
        mKeepInt["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 8, {
            intVar(1, "a", 7),
        }), cons(2, 5, {
            cons(2, 212, {integer(1), pStr(octets("abc"))}),
            cons(2, 116, {integer(1), integer(3)}),
        })}));
        MhegEngine ek(fetchFrom(mKeepInt));
        ek.start("a", 0);
        CHECK(ek.variableText("a", 1) == "10", "SetVariable('abc') kept IntegerVariable intact for Add(3) (got %s)", ek.variableText("a", 1).c_str());

        // 7) ~/ resolves relative to active app dir, ~/../ climbs cleanly, ~// is root, //../ is invalid.
        std::map<std::string, std::vector<uint8_t>> mTilde;
        mTilde["dir1/a"] = mhegEncode(cons(2, 0, {ext("dir1/a", 0), cons(2, 8, {
            resProg(1, "dir1/a", "CTO"),
            boolVar(2, "dir1/a", false), boolVar(3, "dir1/a", false),
            boolVar(4, "dir1/a", false), boolVar(5, "dir1/a", true),
            objVar(10, "dir1/a", 10), objVar(11, "dir1/a", 11),
            objVar(12, "dir1/a", 12), objVar(13, "dir1/a", 13),
            intVar(14, "dir1/a", 0), intVar(15, "dir1/a", 0),
            linkActive(20, "dir1/a", integer(10), 23, prim(0, 1, {0xFF}), true, {setVarInt(14, 1)}),
            linkActive(21, "dir1/a", integer(11), 23, prim(0, 1, {0xFF}), true, {setVarInt(15, 1)}),
        }), cons(2, 5, {
            callProg(1, 2, {pStr(octets("~/bar")), pInt(integer(0)), pObj(ind(10))}),
            callProg(1, 3, {pStr(octets("~/../bar")), pInt(integer(0)), pObj(ind(11))}),
            callProg(1, 4, {pStr(octets("~//bar")), pInt(integer(0)), pObj(ind(12))}),
            callProg(1, 5, {pStr(octets("//../bar")), pInt(integer(0)), pObj(ind(13))}),
            testVar(10, 1, pObj(ext("dir1/bar", 0))),
            testVar(11, 1, pObj(ind(12))),
            cons(2, 222, {ext("//../bar", 0)}),
        })}));
        mTilde["bar"] = mhegEncode(cons(2, 1, {ext("bar", 0), cons(2, 8, {}), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine et(fetchFrom(mTilde));
        et.start("dir1/a", 0);
        CHECK(et.variableText("dir1/a", 2) == "true" && et.variableText("dir1/a", 14) == "1", "~/bar resolved to dir1/bar");
        CHECK(et.variableText("dir1/a", 3) == "true" && et.variableText("dir1/a", 4) == "true" && et.variableText("dir1/a", 15) == "1", "~/../bar matched ~//bar");
        CHECK(et.variableText("dir1/a", 5) == "false", "CTO('//../bar') rejected path escaping root");
        CHECK(et.scene().empty(), "TransitionTo('//../bar') did not load root 'bar' (got %s)", et.scene().c_str());

        // 8) Launch target initializes its OriginalValue external ObjectRef against the NEW app's directory.
        std::map<std::string, std::vector<uint8_t>> mLaunchDir;
        mLaunchDir["dir1/a"] = mhegEncode(cons(2, 0, {ext("dir1/a", 0), cons(2, 5, {
            cons(2, 166, {ext("//dir2/b", 0)}),
        })}));
        mLaunchDir["dir2/b"] = mhegEncode(cons(2, 0, {ext("dir2/b", 0), cons(2, 8, {
            cons(2, 18, {ext("dir2/b", 2), cons(2, 67, {cons(2, 68, {ext("/page", 0)})})}),
        }), cons(2, 5, {
            cons(2, 222, {ind(2)}),
        })}));
        mLaunchDir["dir1/page"] = mhegEncode(cons(2, 1, {ext("dir1/page", 0), cons(2, 8, {}), ctxInt(51, 4), ints2(52, 720, 576)}));
        mLaunchDir["dir2/page"] = mhegEncode(cons(2, 1, {ext("dir2/page", 0), cons(2, 8, {}), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegEngine eld(fetchFrom(mLaunchDir));
        eld.start("dir1/a", 0);
        CHECK(eld.scene() == "dir2/page", "Launched dir2/b resolved OriginalValue '/page' to 'dir2/page' (got %s)", eld.scene().c_str());

        // PR #1045 review bounds: frame/step byte budgets, 64 KB text cap, SES separator cap, 16-bit hex IDs
        // 1) Default stringBytes is 64 KB; renderRaw caps each text op and marks ops past frameBytes missing
        auto textFileObj = [&](const std::string& g, int num, const char* path, int y) {
            return cons(2, 29, {ext(g, num), ints2(76, 200, 30), ints2(77, 10, y), refc(path)});
        };
        std::map<std::string, std::vector<uint8_t>> mBig;
        mBig["big.txt"] = std::vector<uint8_t>(100u << 10, 'A');
        mBig["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("s1")})}));
        mBig["s1"] = mhegEncode(cons(2, 1, {ext("s1", 0), cons(2, 8, {
            textFileObj("s1", 1, "big.txt", 10),
            textFileObj("s1", 2, "big.txt", 50),
            textFileObj("s1", 3, "big.txt", 90),
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegLimits lim;
        CHECK(lim.stringBytes == (64u << 10), "default stringBytes is 64 KB");
        lim.frameBytes = 140u << 10; // fits 2 x 64 KB (128 KB), rejects 3rd
        MhegEngine eBig(fetchFrom(mBig), lim);
        CHECK(eBig.start("a", 0), "big text app started");
        MhegRender rBig = eBig.render();
        CHECK(rBig.ops.size() == 3, "3 text ops rendered (got %zu)", rBig.ops.size());
        if (rBig.ops.size() == 3) {
            CHECK(!rBig.ops[0].missing && rBig.ops[0].text.size() == (64u << 10), "op 0 capped to 64 KB (got %zu)", rBig.ops[0].text.size());
            CHECK(!rBig.ops[1].missing && rBig.ops[1].text.size() == (64u << 10), "op 1 capped to 64 KB (got %zu)", rBig.ops[1].text.size());
            CHECK(rBig.ops[2].missing && rBig.ops[2].text.empty(), "op 2 marked missing past frameBytes");
        }

        // 2) GetTextData truncates large file to stringBytes, and LockScreen respects stepBytes
        std::map<std::string, std::vector<uint8_t>> mGet;
        mGet["big.txt"] = std::vector<uint8_t>(100u << 10, 'B');
        mGet["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("s1")})}));
        mGet["s1"] = mhegEncode(cons(2, 1, {ext("s1", 0), cons(2, 8, {
            textFileObj("s1", 1, "big.txt", 10),
            textFileObj("s1", 2, "big.txt", 50),
            strVar(3, "s1", ""),
        }), cons(2, 5, {
            cons(2, 163, {integer(1), ind(3)}), // GetTextData(1, var 3)
            cons(2, 167, {}),                   // LockScreen()
        }), ctxInt(51, 4), ints2(52, 720, 576)}));
        MhegLimits limStep;
        limStep.stepBytes = 100u << 10; // GetTextData takes 64 KB, leaving 36 KB for LockScreen (0 of 2 ops fit)
        MhegEngine eStep(fetchFrom(mGet), limStep);
        CHECK(eStep.start("a", 0), "step budget app started");
        CHECK(eStep.variableText("s1", 3).size() == (64u << 10), "GetTextData truncated to 64 KB (got %zu)", eStep.variableText("s1", 3).size());
        MhegRender rLock = eStep.render();
        CHECK(rLock.ops.size() == 2 && rLock.ops[0].missing && rLock.ops[1].missing, "LockScreen respected remaining stepBytes budget");

        // 3) SES accepts 256-byte separator and rejects 257-byte separator (valid pStr/pInt output wrappers)
        std::string sep256(256, ',');
        std::string sep257(257, ',');
        std::map<std::string, std::vector<uint8_t>> mSes;
        mSes["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 8, {
            resProg(1, "a", "SES"),
            boolVar(2, "a", false),
            boolVar(3, "a", true),
            strVar(4, "a", ""),
            intVar(5, "a", 0),
        }), cons(2, 5, {
            callProg(1, 2, {pStr(octets("hello" + sep256 + "world")), pInt(integer(1)), pStr(octets(sep256)), pStr(ind(4)), pInt(ind(5))}),
            callProg(1, 3, {pStr(octets("hello" + sep257 + "world")), pInt(integer(1)), pStr(octets(sep257)), pStr(ind(4)), pInt(ind(5))}),
        })}));
        MhegEngine eSes(fetchFrom(mSes));
        CHECK(eSes.start("a", 0), "SES app started");
        CHECK(eSes.variableText("a", 2) == "true" && eSes.variableText("a", 4) == "hello", "SES accepted 256-byte separator");
        CHECK(eSes.variableText("a", 3) == "false", "SES rejected 257-byte separator");

        // 4) parseHexPart accepts <=4 hex digits and rejects >4 hex digits in dvb:// service URLs via GSI
        std::map<std::string, std::vector<uint8_t>> mDvb;
        mDvb["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 8, {
            resProg(1, "a", "GSI"),
            boolVar(2, "a", false),
            boolVar(3, "a", false),
            intVar(4, "a", 0),
            intVar(5, "a", 0),
        }), cons(2, 5, {
            callProg(1, 2, {pStr(octets("dvb://0001..0001")), pInt(ind(4))}),
            callProg(1, 3, {pStr(octets("dvb://00001..0001")), pInt(ind(5))}),
        })}));
        MhegEngine eDvb(fetchFrom(mDvb));
        eDvb.setServices({{0x0001, 0x0001, 0x0001, 0x0001, 1}}, 0);
        CHECK(eDvb.start("a", 0), "dvb hex test app started");
        CHECK(eDvb.variableText("a", 2) == "true" && eDvb.variableText("a", 4) == "1", "GSI matched 4-hex-digit dvb://0001..0001");
        CHECK(eDvb.variableText("a", 3) == "true" && eDvb.variableText("a", 5) == "-1", "GSI rejected 5-hex-digit dvb://00001..0001");

        // 5) Default 32 MiB frame budget with 513 x 64 KiB text objects + hidden 0x0 object skipped before budget
        {
            std::map<std::string, std::vector<uint8_t>> m513;
            m513["t64k.txt"] = std::vector<uint8_t>(64u << 10, 'Z');
            std::vector<MhegNode> items;
            // Hidden 0x0 object must NOT consume frame budget
            items.push_back(cons(2, 29, {ext("s1", 1), ints2(76, 0, 0), ints2(77, 0, 0), refc("t64k.txt")}));
            for (int i = 0; i < 513; i++) {
                items.push_back(textFileObj("s1", i + 2, "t64k.txt", i % 500));
            }
            m513["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 5, {transitionTo("s1")})}));
            m513["s1"] = mhegEncode(cons(2, 1, {ext("s1", 0), cons(2, 8, std::move(items)), ctxInt(51, 4), ints2(52, 720, 576)}));
            MhegEngine e513(fetchFrom(m513));
            CHECK(e513.start("a", 0), "513-object app started");
            MhegRender r513 = e513.render();
            CHECK(r513.ops.size() == 513, "hidden 0x0 op skipped (got %zu)", r513.ops.size());
            if (r513.ops.size() == 513) {
                // Each op also charges its 8-byte ref ("t64k.txt"), so 511 fit and #512 exceeds 32 MiB by 4096 B.
                CHECK(!r513.ops[510].missing && r513.ops[510].text.size() == (64u << 10), "511th visible 64 KB op fits 32 MB budget");
                CHECK(r513.ops[511].missing && r513.ops[511].text.empty(), "512th visible 64 KB op marked missing past 32 MB (with ref bytes)");
                CHECK(r513.ops[512].missing && r513.ops[512].text.empty(), "513th visible 64 KB op marked missing past 32 MB");
            }
        }

        // 6) Oversized OctetStringVariable OriginalValue capped at lim.stringBytes (64 KB)
        {
            std::string huge(100u << 10, 'Q');
            std::map<std::string, std::vector<uint8_t>> mOv;
            mOv["a"] = mhegEncode(cons(2, 0, {ext("a", 0), cons(2, 8, {
                strVar(1, "a", huge),
            })}));
            MhegEngine eOv(fetchFrom(mOv));
            CHECK(eOv.start("a", 0), "oversized OriginalValue app started");
            CHECK(eOv.variableText("a", 1).size() == (64u << 10), "OriginalValue OctetString capped at 64 KB (got %zu)", eOv.variableText("a", 1).size());
        }
    }
    return testSummary("mheg_engine");
}
