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

SpectrumAnalyzer::SpectrumAnalyzer(int sample_rate)
    : sample_rate_(std::max(8000, sample_rate)) {
    constexpr float two_pi = 2.0f * std::numbers::pi_v<float>;
    for (std::size_t i = 0; i < kFftSize; ++i) {
        hann_[i] = 0.5f * (1.0f - std::cos(two_pi * static_cast<float>(i) / static_cast<float>(kFftSize - 1)));
        std::size_t x = i;
        std::size_t r = 0;
        for (int b = 0; b < 10; ++b) { // log2(1024) = 10
            r = (r << 1) | (x & 1u);
            x >>= 1;
        }
        bitrev_[i] = static_cast<std::uint16_t>(r);
    }
    for (std::size_t k = 0; k < kFftSize / 2; ++k) {
        const float angle = -two_pi * static_cast<float>(k) / static_cast<float>(kFftSize);
        twiddle_cos_[k] = std::cos(angle);
        twiddle_sin_[k] = std::sin(angle);
    }
    rebuild_band_edges();
}

void SpectrumAnalyzer::configure(int band_count, float sensitivity, float decay) {
    const int clamped_bands = std::clamp(band_count, 8, static_cast<int>(kMaxBands));
    sensitivity_ = std::clamp(sensitivity, 0.2f, 4.0f);
    decay_ = std::clamp(decay, 0.10f, 0.98f);
    if (clamped_bands != band_count_) {
        band_count_ = clamped_bands;
        rebuild_band_edges();
        bands_.fill(0.0f);
        peaks_.fill(0.0f);
        peak_hold_hops_.fill(0);
    }
}

void SpectrumAnalyzer::reset() {
    ring_.fill(0.0f);
    write_pos_ = 0;
    hop_accum_ = 0;
    bands_.fill(0.0f);
    peaks_.fill(0.0f);
    peak_hold_hops_.fill(0);
}

void SpectrumAnalyzer::rebuild_band_edges() {
    const float min_hz = 40.0f;
    const float max_hz = std::min(14000.0f, static_cast<float>(sample_rate_) * 0.45f);
    const float ratio = max_hz / min_hz;
    const float bin_hz = static_cast<float>(sample_rate_) / static_cast<float>(kFftSize);
    constexpr std::size_t max_bin = kFftSize / 2 - 1;

    std::size_t prev_hi = 0;
    for (int b = 0; b < band_count_; ++b) {
        const float f0 = min_hz * std::pow(ratio, static_cast<float>(b) / static_cast<float>(band_count_));
        const float f1 = min_hz * std::pow(ratio, static_cast<float>(b + 1) / static_cast<float>(band_count_));
        std::size_t lo = static_cast<std::size_t>(std::floor(f0 / bin_hz));
        std::size_t hi = static_cast<std::size_t>(std::ceil(f1 / bin_hz));
        lo = std::clamp<std::size_t>(lo, 1, max_bin);
        if (b > 0 && lo <= prev_hi) lo = std::min(prev_hi + 1, max_bin);
        hi = std::clamp<std::size_t>(hi, lo, max_bin);
        bin_lo_[static_cast<std::size_t>(b)] = lo;
        bin_hi_[static_cast<std::size_t>(b)] = hi;
        prev_hi = hi;
    }
}

void SpectrumAnalyzer::compute_fft_and_update() {
    // Reorder ring buffer chronologically with Hann window directly into bit-reversed slots.
    for (std::size_t i = 0; i < kFftSize; ++i) {
        const float sample = ring_[(write_pos_ + i) & (kFftSize - 1)];
        const std::size_t dst = bitrev_[i];
        re_[dst] = sample * hann_[i];
        im_[dst] = 0.0f;
    }

    // In-place iterative radix-2 Cooley-Tukey FFT.
    for (std::size_t len = 2; len <= kFftSize; len <<= 1) {
        const std::size_t half = len >> 1;
        const std::size_t step = kFftSize / len;
        for (std::size_t start = 0; start < kFftSize; start += len) {
            for (std::size_t j = 0; j < half; ++j) {
                const float wr = twiddle_cos_[j * step];
                const float wi = twiddle_sin_[j * step];
                const std::size_t u = start + j;
                const std::size_t v = u + half;
                const float tr = wr * re_[v] - wi * im_[v];
                const float ti = wr * im_[v] + wi * re_[v];
                re_[v] = re_[u] - tr;
                im_[v] = im_[u] - ti;
                re_[u] += tr;
                im_[u] += ti;
            }
        }
    }

    // Hann coherent gain is 0.5 -> single-sided full-scale sine has magnitude kFftSize * 0.25.
    constexpr float inv_norm = 1.0f / (static_cast<float>(kFftSize) * 0.25f);
    constexpr float db_floor = -54.0f;
    constexpr float db_span = 50.0f; // -54 dB .. -4 dB

    for (int b = 0; b < band_count_; ++b) {
        const std::size_t idx = static_cast<std::size_t>(b);
        const std::size_t lo = bin_lo_[idx];
        const std::size_t hi = bin_hi_[idx];
        float peak_pow = 0.0f;
        float sum_pow = 0.0f;
        for (std::size_t k = lo; k <= hi; ++k) {
            const float p = re_[k] * re_[k] + im_[k] * im_[k];
            sum_pow += p;
            if (p > peak_pow) peak_pow = p;
        }
        const float avg_pow = sum_pow / static_cast<float>(hi - lo + 1);
        // Blend RMS and bin peak so wide high-frequency bands stay responsive to tonal hits.
        const float mag = std::sqrt(0.5f * avg_pow + 0.5f * peak_pow) * inv_norm;
        const float db = 20.0f * std::log10(std::max(mag, 1e-6f));
        const float norm = std::clamp((db - db_floor) / db_span, 0.0f, 1.0f);
        const float target = std::clamp(norm * sensitivity_, 0.0f, 1.0f);

        float val = bands_[idx];
        if (target > val) {
            val += (target - val) * 0.65f;
        } else {
            val *= decay_;
        }
        if (val < 0.002f) val = 0.0f;
        bands_[idx] = val;

        if (val >= peaks_[idx]) {
            peaks_[idx] = val;
            peak_hold_hops_[idx] = 18; // ~190 ms hold at 48 kHz / 512 hop
        } else if (peak_hold_hops_[idx] > 0) {
            --peak_hold_hops_[idx];
        } else {
            peaks_[idx] = std::max(val, peaks_[idx] - 0.022f);
        }
        if (peaks_[idx] < 0.004f) peaks_[idx] = 0.0f;
    }
    for (std::size_t b = static_cast<std::size_t>(band_count_); b < kMaxBands; ++b) {
        bands_[b] = 0.0f;
        peaks_[b] = 0.0f;
        peak_hold_hops_[b] = 0;
    }
}

bool SpectrumAnalyzer::process(const float* stereo, std::size_t frames,
                               std::array<float, kMaxBands>& out_bands,
                               std::array<float, kMaxBands>& out_peaks) {
    bool updated = false;
    for (std::size_t i = 0; i < frames; ++i) {
        const float mono = stereo ? (stereo[2 * i] + stereo[2 * i + 1]) * 0.5f : 0.0f;
        ring_[write_pos_] = mono;
        write_pos_ = (write_pos_ + 1) & (kFftSize - 1);
        if (++hop_accum_ >= kHopSize) {
            hop_accum_ = 0;
            compute_fft_and_update();
            updated = true;
        }
    }
    if (updated) {
        out_bands = bands_;
        out_peaks = peaks_;
    }
    return updated;
}

} // namespace satnav
