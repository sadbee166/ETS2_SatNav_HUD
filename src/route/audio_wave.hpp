#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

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

// Zero-allocation fixed-size FFT spectrum analyzer for the media panel bar visualizer.
class SpectrumAnalyzer {
public:
    static constexpr std::size_t kFftSize = 1024;
    static constexpr std::size_t kHopSize = 512;
    static constexpr std::size_t kMaxBands = 32;

    explicit SpectrumAnalyzer(int sample_rate);
    void configure(int band_count, float sensitivity, float decay);
    void reset();
    // Feeds interleaved stereo frames (null = silence). Returns true if a new FFT hop completed.
    bool process(const float* stereo, std::size_t frames,
                 std::array<float, kMaxBands>& out_bands,
                 std::array<float, kMaxBands>& out_peaks);

    int band_count() const { return band_count_; }

private:
    void compute_fft_and_update();
    void rebuild_band_edges();

    int sample_rate_;
    int band_count_ = 16;
    float sensitivity_ = 1.0f;
    float decay_ = 0.85f;

    std::array<float, kFftSize> ring_{};
    std::size_t write_pos_ = 0;
    std::size_t hop_accum_ = 0;

    std::array<float, kFftSize> hann_{};
    std::array<std::uint16_t, kFftSize> bitrev_{};
    std::array<float, kFftSize / 2> twiddle_cos_{};
    std::array<float, kFftSize / 2> twiddle_sin_{};
    std::array<float, kFftSize> re_{};
    std::array<float, kFftSize> im_{};

    std::array<std::size_t, kMaxBands> bin_lo_{};
    std::array<std::size_t, kMaxBands> bin_hi_{};
    std::array<float, kMaxBands> bands_{};
    std::array<float, kMaxBands> peaks_{};
    std::array<int, kMaxBands> peak_hold_hops_{};
};

} // namespace satnav
