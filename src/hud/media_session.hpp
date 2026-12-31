#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>

#include "hud/hud_types.hpp"

namespace hud {

// Event-driven Windows GSMTC (Global System Media Transport Controls) observer.
// Runs on a dedicated MTA background thread with zero render-thread polling and
// off-thread WIC cover-art decoding.
class MediaSessionMonitor {
public:
    MediaSessionMonitor() = default;
    ~MediaSessionMonitor();

    MediaSessionMonitor(const MediaSessionMonitor&) = delete;
    MediaSessionMonitor& operator=(const MediaSessionMonitor&) = delete;

    void start();
    void stop();

    // Thread-safe copy of the latest published media state.
    MediaSnapshot snapshot() const;

    // Monotonic steady-clock seconds matching MediaSnapshot timestamps.
    static double steady_now_s();

private:
    void worker_main();

    mutable std::mutex snapshot_mutex_;
    MediaSnapshot snapshot_{};

    std::mutex wake_mutex_;
    std::condition_variable wake_cv_;
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> running_{false};
    std::thread worker_;
};

} // namespace hud
