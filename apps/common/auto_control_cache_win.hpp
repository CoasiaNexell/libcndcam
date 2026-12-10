// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace cndcam::viewer {

// Windows: poll auto flags without blocking capture or drawing. The owner must
// pause before changing modes and clear before closing the camera. Configuration,
// setters and lifecycle methods run on the GUI thread; get() only reads memory.
class AutoControlCache {
public:
    enum Control { Exposure, WhiteBalance };
    using Getter = std::function<bool(bool&)>;
    using Setter = std::function<void(bool)>;

    AutoControlCache() : worker_([this] { run(); }) {}
    ~AutoControlCache() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        cv_.notify_all();
        worker_.join();
    }
    AutoControlCache(const AutoControlCache&) = delete;
    AutoControlCache& operator=(const AutoControlCache&) = delete;

    void configure(std::array<Getter, 2> getters, std::array<Setter, 2> setters) {
        const bool was_active = pause();
        const auto values = read(getters);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            getters_ = std::move(getters);
            setters_ = std::move(setters);
            values_ = values;
        }
        if (was_active) resume();
    }

    bool get(Control control, bool& value) const {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto index = static_cast<std::size_t>(control);
        if (index >= values_.size() || !values_[index].valid) return false;
        value = values_[index].value;
        return true;
    }

    void set(Control control, bool value) {
        const auto index = static_cast<std::size_t>(control);
        if (index >= values_.size()) return;
        const bool was_active = pause();
        Getter getter;
        Setter setter;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            getter = getters_[index];
            setter = setters_[index];
        }
        try {
            if (setter) setter(value);
            Value current;
            if (getter) current.valid = getter(current.value);
            std::lock_guard<std::mutex> lock(mutex_);
            values_[index] = current;
        } catch (...) {
            if (was_active) resume();
            throw;
        }
        if (was_active) resume();
    }

    // Wait until any device read has finished. Once this returns, the owner
    // may close/reconfigure the source without racing a retained callback.
    bool pause() {
        std::unique_lock<std::mutex> lock(mutex_);
        const bool was_active = !paused_;
        paused_ = true;
        cv_.notify_all();
        cv_.wait(lock, [&] { return !reading_; });
        return was_active;
    }

    void resume() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            paused_ = false;
        }
        cv_.notify_all();
    }

    void clear() {
        pause();
        std::lock_guard<std::mutex> lock(mutex_);
        getters_ = {};
        setters_ = {};
        values_ = {};
    }

private:
    struct Value { bool valid = false; bool value = false; };
    using Values = std::array<Value, 2>;
    static Values read(const std::array<Getter, 2>& getters) {
        Values values{};
        for (std::size_t i = 0; i < getters.size(); ++i) {
            try {
                if (getters[i]) values[i].valid = getters[i](values[i].value);
            } catch (...) { values[i] = {}; }
        }
        return values;
    }

    void run() {
        std::unique_lock<std::mutex> lock(mutex_);
        for (;;) {
            cv_.wait(lock, [&] {
                return stopping_ || (!paused_ && (getters_[Exposure] || getters_[WhiteBalance]));
            });
            if (stopping_) return;
            const auto getters = getters_;
            reading_ = true;
            lock.unlock();
            const auto values = read(getters);
            lock.lock();
            values_ = values;
            reading_ = false;
            cv_.notify_all();
            cv_.wait_for(lock, std::chrono::milliseconds(250),
                         [&] { return stopping_ || paused_; });
        }
    }

    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::array<Getter, 2> getters_;
    std::array<Setter, 2> setters_;
    Values values_{};
    bool paused_ = true;
    bool reading_ = false;
    bool stopping_ = false;
    std::thread worker_;
};

} // namespace cndcam::viewer
