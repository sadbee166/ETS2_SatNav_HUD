#pragma once

#include <windows.h>

#include <atomic>
#include <thread>

namespace satnav {

// Game-thread lifecycle; the worker owns the WASAPI interfaces and detector.
class AudioCapture {
public:
    ~AudioCapture();
    void start();
    void stop();
    void configure(float cutoff_hz, float sensitivity, float cooldown_s = 0.11f);
    float consume_peak();

private:
    void run();
    HRESULT capture_loop();

    HANDLE stop_event_ = nullptr;
    std::thread worker_;
    std::atomic<float> cutoff_hz_{120.0f};
    std::atomic<float> sensitivity_{1.0f};
    std::atomic<float> cooldown_s_{0.11f};
    std::atomic<float> peak_{0.0f};
    static_assert(std::atomic<float>::is_always_lock_free);
};

} // namespace satnav
