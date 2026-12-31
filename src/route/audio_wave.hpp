#pragma once

#include <array>
#include <cstddef>

namespace satnav {

class BassDetector {
public:
    explicit BassDetector(int sample_rate);
    void configure(float cutoff_hz, float sensitivity, float cooldown_s = 0.11f);
    // Returns the largest bass beat onset impulse across completed windows.
    // A null buffer represents silent frames from the capture device.
    float process(const float* stereo, std::size_t frames);

private:
    int sample_rate_;
    int hop_frames_;
    int frames_ = 0;
    double b0_, b1_, b2_, a1_, a2_;
    double z1_ = 0.0, z2_ = 0.0;
    double env_alpha_ = 0.0;
    double env1_ = 0.0, env2_ = 0.0;
    float prev_rms_ = 0.0f;
    float baseline_ = 0.004f;
    float cutoff_hz_ = 0.0f;
    float sensitivity_ = 1.0f;
    float cooldown_s_ = 0.11f;
    int cooldown_hops_ = 0;
    int attack_hops_ = 0;
    float onset_peak_ = 0.0f;
};

struct WaveSample {
    float intensity = 0.0f;
    int glow_tier = 0;
};

struct WaveSpot {
    float distance_m = 0.0f;
    float strength = 0.0f;
};

class TraceWave {
public:
    static constexpr float emitter_distance_m = 10.0f;
    static constexpr std::size_t max_active_spots = 32;

    void reset();
    // Advances traveling pulse spots forward at wave_speed_mps relative to the
    // moving truck (world speed = truck_speed + wave_speed_mps) and spawns a
    // compact spot when a bass beat onset arrives.
    void advance(float dt_seconds, float beat_impulse, float wave_speed_mps = 45.0f,
                 float max_distance_m = 450.0f);
    // Samples the combined spot glow at an arc distance ahead of the truck.
    // falloff_distance_m <= 0 disables distance attenuation.
    WaveSample sample(float distance_ahead_m, float pulse_length_m = 6.0f,
                      float falloff_distance_m = 250.0f, float intensity_scale = 1.0f,
                      float glow_scale = 1.0f) const;

    // Copies currently active traveling spots into `out` (up to `out.size()`), returning count.
    std::size_t copy_active_spots(WaveSpot* out, std::size_t capacity) const;

private:
    struct Spot {
        float distance_m = 0.0f;
        float strength = 0.0f;
        float age_s = 0.0f;
        bool active = false;
    };

    static constexpr std::size_t max_spots_ = 32;
    std::array<Spot, max_spots_> spots_{};
};

} // namespace satnav
