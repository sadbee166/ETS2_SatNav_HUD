#pragma once

#include <windows.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <thread>

namespace satnav {

// Game-thread lifecycle; the worker owns the WASAPI interfaces and detectors.
class AudioCapture {
public:
    static constexpr std::size_t kMaxSpectrumBands = 32;

    ~AudioCapture();
    void start();
    void stop();
    void configure(float cutoff_hz, float sensitivity, float cooldown_s = 0.11f);
    void configure_spectrum(bool enabled, int band_count, float sensitivity, float decay);
    float consume_peak();
    int read_spectrum(std::array<float, kMaxSpectrumBands>& out_bands,
                      std::array<float, kMaxSpectrumBands>& out_peaks) const;

private:
    void run();
    HRESULT capture_loop();

    HANDLE stop_event_ = nullptr;
    std::thread worker_;
    std::atomic<float> cutoff_hz_{120.0f};
    std::atomic<float> sensitivity_{1.0f};
    std::atomic<float> cooldown_s_{0.11f};
    std::atomic<float> peak_{0.0f};

    std::atomic<bool> spectrum_enabled_{false};
    std::atomic<int> spectrum_bars_{16};
    std::atomic<float> spectrum_sensitivity_{1.0f};
    std::atomic<float> spectrum_decay_{0.85f};
    std::array<std::atomic<float>, kMaxSpectrumBands> spectrum_bands_{};
    std::array<std::atomic<float>, kMaxSpectrumBands> spectrum_peaks_{};
    static_assert(std::atomic<float>::is_always_lock_free);
};

} // namespace satnav
