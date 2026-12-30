#include "route/audio_wave.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace satnav {

BassDetector::BassDetector(int sample_rate) : hop_frames_(sample_rate / 100) {
    // Bilinear transform of a two-pole Butterworth low-pass at 120 Hz.
    const double k = std::tan(std::numbers::pi * 120.0 / sample_rate);
    const double norm = 1.0 / (1.0 + std::numbers::sqrt2 * k + k * k);
    b0_ = k * k * norm;
    b1_ = 2.0 * b0_;
    b2_ = b0_;
    a1_ = 2.0 * (k * k - 1.0) * norm;
    a2_ = (1.0 - std::numbers::sqrt2 * k + k * k) * norm;
}

float BassDetector::process(const float* stereo, std::size_t frames) {
    constexpr float noise_floor = 0.004f;
    float peak = 0.0f;
    for (std::size_t i = 0; i < frames; ++i) {
        const double mono = stereo ? (stereo[2 * i] + stereo[2 * i + 1]) * 0.5 : 0.0;
        const double bass = b0_ * mono + z1_;
        z1_ = b1_ * mono - a1_ * bass + z2_;
        z2_ = b2_ * mono - a2_ * bass;
        sum_squares_ += bass * bass;
        if (++frames_ != hop_frames_) continue;

        const float rms = static_cast<float>(std::sqrt(sum_squares_ / hop_frames_));
        if (rms > noise_floor) {
            const float impulse = std::clamp((rms / baseline_ - 1.2f) / 1.8f, 0.0f, 1.0f);
            peak = std::max(peak, impulse);
        }
        // Approx. 0.5 s attack and 0.9 s release keeps the reference local to the music.
        baseline_ += (std::max(rms, noise_floor) - baseline_) * (rms > baseline_ ? 0.02f : 0.011f);
        frames_ = 0;
        sum_squares_ = 0.0;
    }
    return peak;
}

void TraceWave::reset() {
    history_.fill(0.0f);
    head_ = 0;
    remainder_ = 0.0;
    energy_ = 0.0f;
}

void TraceWave::advance(float dt_seconds, float kick_impulse) {
    if (dt_seconds <= 0.0f) return;
    // A stalled game frame should not stretch a pulse across the entire trace.
    if (dt_seconds > history_.size() * hop_) {
        reset();
        dt_seconds = static_cast<float>(hop_);
    }
    const float next = std::max(std::clamp(kick_impulse, 0.0f, 1.0f), energy_ * std::exp(-dt_seconds / 0.12f));
    for (double elapsed = hop_ - remainder_; elapsed <= dt_seconds; elapsed += hop_) {
        head_ = (head_ + 1) % history_.size();
        history_[head_] = std::lerp(energy_, next, static_cast<float>(elapsed / dt_seconds));
    }
    remainder_ = std::fmod(remainder_ + dt_seconds, hop_);
    energy_ = next;
}

WaveSample TraceWave::sample(float distance_m, float wave_speed_mps) const {
    const double delay = static_cast<double>(distance_m) / wave_speed_mps;
    float intensity = energy_;
    if (delay <= remainder_) {
        if (remainder_ > 0.0)
            intensity = std::lerp(energy_, history_[head_], static_cast<float>(delay / remainder_));
    } else {
        const double age = (delay - remainder_) / hop_;
        if (age >= history_.size() - 1) return {};
        const auto index = static_cast<std::size_t>(age);
        const auto newer = (head_ + history_.size() - index) % history_.size();
        const auto older = (newer + history_.size() - 1) % history_.size();
        intensity = std::lerp(history_[newer], history_[older], static_cast<float>(age - index));
    }
    intensity *= std::exp(-distance_m / 400.0f);
    if (intensity < 0.001f) return {};
    return {intensity, intensity >= 0.65f ? 2 : intensity >= 0.20f ? 1 : 0};
}

} // namespace satnav
