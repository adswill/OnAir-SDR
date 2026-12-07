// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Connection threads a server owns and always joins. A detached thread that captures the server's `this` outlives the server whenever stop() gives
// up waiting for it; here stop() calls joinAll(), which waits for every thread however long it takes (the caller shuts the sockets down first).
#pragma once
#include <atomic>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <thread>

namespace dect2 {

class WorkerSet {
public:
    ~WorkerSet() { joinAll(); }
    void spawn(std::function<void()> fn) {
        std::lock_guard<std::mutex> lk(mu_);
        reapLocked();
        auto w = std::make_unique<W>();
        W* raw = w.get();
        w->t = std::thread([raw, f = std::move(fn)] { f(); raw->done = true; });
        list_.push_back(std::move(w));
    }
    void reap() { std::lock_guard<std::mutex> lk(mu_); reapLocked(); }   // joins the threads that have finished
    void joinAll() {
        std::list<std::unique_ptr<W>> l;
        { std::lock_guard<std::mutex> lk(mu_); l.swap(list_); }
        for (auto& w : l) if (w->t.joinable()) w->t.join();
    }
private:
    struct W { std::thread t; std::atomic<bool> done{false}; };
    void reapLocked() {
        for (auto it = list_.begin(); it != list_.end();) {
            if ((*it)->done) { if ((*it)->t.joinable()) (*it)->t.join(); it = list_.erase(it); } else ++it;
        }
    }
    std::mutex mu_;
    std::list<std::unique_ptr<W>> list_;
};

} // namespace dect2
