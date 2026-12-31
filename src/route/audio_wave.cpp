#include "route/audio_wave.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace satnav {

BassDetector::BassDetector(int sample_rate)
    : sample_rate_(sample_rate),
      hop_frames_(std::max(1, sample_rate / 200)),
      env_alpha_(1.0 - std::exp(-1.0 / (sample_rate * 0.007))) {
    configure(120.0f, 1.0f, 0.11f);
}

void BassDetector::configure(float cutoff_hz, float sensitivity, float cooldown_s) {
    sensitivity_ = sensitivity;
    cooldown_s_ = std::clamp(cooldown_s, 0.03f, 1.0f);
    if (cutoff_hz == cutoff_hz_) return;
    cutoff_hz_ = cutoff_hz;
    // Bilinear transform of a two-pole Butterworth low-pass at the selected cutoff.
    const double k = std::tan(std::numbers::pi * cutoff_hz_ / sample_rate_);
    const double norm = 1.0 / (1.0 + std::numbers::sqrt2 * k + k * k);
    b0_ = k * k * norm;
    b1_ = 2.0 * b0_;
    b2_ = b0_;
    a1_ = 2.0 * (k * k - 1.0) * norm;
    a2_ = (1.0 - std::numbers::sqrt2 * k + k * k) * norm;
    z1_ = z2_ = env1_ = env2_ = 0.0;
    frames_ = 0;
    prev_rms_ = 0.0f;
    baseline_ = 0.004f;
    cooldown_hops_ = 0;
    attack_hops_ = 0;
    onset_peak_ = 0.0f;
}

float BassDetector::process(const float* stereo, std::size_t frames) {
    constexpr float noise_floor = 0.004f;
    constexpr float hop_seconds = 0.005f;
    float peak = 0.0f;

    for (std::size_t i = 0; i < frames; ++i) {
        const double mono = stereo ? (stereo[2 * i] + stereo[2 * i + 1]) * 0.5 : 0.0;
        const double bass = b0_ * mono + z1_;
        z1_ = b1_ * mono - a1_ * bass + z2_;
        z2_ = b2_ * mono - a2_ * bass;
        // Two-stage 7 ms energy smoother suppresses 2*f sub-bass cycle ripple
        // so sustained bass notes stay flat while kick attacks still rise sharply.
        env1_ += (bass * bass - env1_) * env_alpha_;
        env2_ += (env1_ - env2_) * env_alpha_;
        if (++frames_ != hop_frames_) continue;

        if (cooldown_hops_ > 0) --cooldown_hops_;
        if (attack_hops_ > 0) --attack_hops_;

        const float rms = static_cast<float>(std::sqrt(std::max(0.0, env2_)));
        const float ref = std::max(baseline_, noise_floor);
        const float rise = rms - prev_rms_;
        const float excess = (rms / ref - 1.0f) * sensitivity_;
        const float impulse = std::clamp((excess - 0.25f) / 0.95f, 0.0f, 1.0f);
        const bool rising = rise > 0.06f * std::max(ref, prev_rms_);

        if (rms > noise_floor && impulse > 0.0f && rising) {
            if (cooldown_hops_ == 0) {
                peak = std::max(peak, impulse);
                onset_peak_ = impulse;
                cooldown_hops_ = std::max(1, static_cast<int>(std::lround(cooldown_s_ / hop_seconds)));
                attack_hops_ = 5; // 25 ms attack window to capture full kick peak.
            } else if (attack_hops_ > 0 && impulse > onset_peak_) {
                peak = std::max(peak, impulse);
                onset_peak_ = impulse;
            }
        }

        // Slow upward tracking (~1.25 s) keeps kicks from lifting the reference
        // and hiding subsequent beats; release (~0.62 s) settles during breaks.
        baseline_ += (std::max(rms, noise_floor) - baseline_) * (rms > baseline_ ? 0.004f : 0.008f);
        prev_rms_ = rms;
        frames_ = 0;
    }
    return peak;
}

void TraceWave::reset() {
    spots_.fill({});
}

void TraceWave::advance(float dt_seconds, float beat_impulse, float wave_speed_mps,
                        float max_distance_m) {
    if (dt_seconds <= 0.0f) return;
    if (dt_seconds > 2.0f) {
        reset();
        dt_seconds = 0.016f;
    }

    const float step = std::max(0.0f, wave_speed_mps) * dt_seconds;
    Spot* recent = nullptr;
    Spot* free_slot = nullptr;
    Spot* farthest = &spots_[0];

    for (auto& spot : spots_) {
        if (!spot.active) {
            if (!free_slot) free_slot = &spot;
            continue;
        }
        spot.distance_m += step;
        spot.age_s += dt_seconds;
        if (spot.distance_m > max_distance_m) {
            spot.active = false;
            if (!free_slot) free_slot = &spot;
            continue;
        }
        if (spot.age_s <= 0.035f && (!recent || spot.age_s < recent->age_s))
            recent = &spot;
        if (!farthest->active || spot.distance_m > farthest->distance_m)
            farthest = &spot;
    }

    const float strength = std::clamp(beat_impulse, 0.0f, 1.0f);
    if (strength <= 0.0f) return;

    if (recent) {
        recent->strength = std::max(recent->strength, strength);
        return;
    }
    Spot* target = free_slot ? free_slot : farthest;
    *target = {emitter_distance_m, strength, 0.0f, true};
}

WaveSample TraceWave::sample(float distance_ahead_m, float pulse_length_m,
                             float falloff_distance_m, float intensity_scale, float glow_scale) const {
    if (intensity_scale <= 0.0f) return {};
    // Convert full-width at half-maximum (pulse_length_m) to Gaussian sigma.
    const float sigma = std::max(pulse_length_m, 0.5f) * 0.4246609f;
    const float cutoff = sigma * 3.0f;
    float peak = 0.0f;

    for (const auto& spot : spots_) {
        if (!spot.active) continue;
        const float delta = distance_ahead_m - spot.distance_m;
        if (std::abs(delta) > cutoff) continue;
        const float normalized = delta / sigma;
        const float spatial = std::exp(-0.5f * normalized * normalized);
        const float travelled = std::max(0.0f, spot.distance_m - emitter_distance_m);
        const float falloff = falloff_distance_m > 0.0f
            ? std::exp(-travelled / falloff_distance_m)
            : 1.0f;
        peak = std::max(peak, spot.strength * spatial * falloff);
    }

    const float intensity = std::clamp(peak * intensity_scale, 0.0f, 1.0f);
    if (intensity < 0.001f) return {};
    const float glow = intensity * glow_scale;
    return {intensity, glow >= 0.60f ? 2 : glow >= 0.22f ? 1 : 0};
}

std::size_t TraceWave::copy_active_spots(WaveSpot* out, std::size_t capacity) const {
    if (!out || capacity == 0) return 0;
    std::size_t n = 0;
    for (const auto& spot : spots_) {
        if (!spot.active) continue;
        if (n >= capacity) break;
        out[n++] = {spot.distance_m, spot.strength};
    }
    return n;
}

} // namespace satnav
