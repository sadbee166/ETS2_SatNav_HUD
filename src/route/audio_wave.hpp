#pragma once

#include <array>
#include <cstddef>

namespace satnav {

class BassDetector {
public:
    explicit BassDetector(int sample_rate);
    void configure(float cutoff_hz, float sensitivity);
    // Returns the largest kick impulse across completed RMS windows.
    // A null buffer represents silent frames from the capture device.
    float process(const float* stereo, std::size_t frames);

private:
    int sample_rate_;
    int hop_frames_;
    int frames_ = 0;
    double b0_, b1_, b2_, a1_, a2_;
    double z1_ = 0.0, z2_ = 0.0;
    double sum_squares_ = 0.0;
    float baseline_ = 0.004f;
    float cutoff_hz_ = 0.0f;
    float sensitivity_ = 1.0f;
};

struct WaveSample {
    float intensity = 0.0f;
    int glow_tier = 0;
};

class TraceWave {
public:
    void reset();
    void advance(float dt_seconds, float kick_impulse, float pulse_duration_s = 0.35f);
    // Distance along the ribbon from the current truck position. The emitter
    // is ahead of the cab and the travel speed is relative to the moving truck.
    WaveSample sample(float distance_ahead_m, float wave_speed_mps = 32.0f,
                      float intensity_scale = 1.0f) const;

private:
    static constexpr double hop_ = 0.01;
    std::array<float, 301> history_{};
    std::size_t head_ = 0;
    double remainder_ = 0.0;
    float energy_ = 0.0f;
};

} // namespace satnav
