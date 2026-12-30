#include "route/anti_fatigue.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace satnav {
namespace {

float smoothstep(float progress) {
    const float t = std::clamp(progress, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

float sweep_intensity(float phase) {
    return smoothstep(phase / 0.2f) * smoothstep((1.0f - phase) / 0.25f);
}

constexpr float glow_start_m = 1.35f;
constexpr float glow_release_duration_s = 0.25f;

} // namespace

float signed_lateral_offset(Point truck, std::span<const Point> path) {
    float nearest = std::numeric_limits<float>::infinity();
    float offset = 0.0f;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const auto& a = path[i - 1];
        const auto& b = path[i];
        const float dx = b.x - a.x, dz = b.z - a.z;
        const float squared_length = dx * dx + dz * dz;
        if (squared_length < 1e-6f) continue;
        const float x = truck.x - a.x, z = truck.z - a.z;
        const float t = std::clamp((x * dx + z * dz) / squared_length, 0.0f, 1.0f);
        const float separation = std::hypot(x - t * dx, z - t * dz);
        if (separation < nearest) {
            nearest = separation;
            offset = (dx * z - dz * x) / std::sqrt(squared_length);
        }
    }
    return offset;
}

void AntiFatigueController::reset() {
    *this = {};
}

void AntiFatigueController::process(std::vector<Segment>& segments, const AntiFatigueInput& input,
                                    const AntiFatigueConfig& config, std::int64_t first_piece_index,
                                    float interval_m) {
    if (!config.enabled || segments.empty()) {
        reset();
        return;
    }

    // A turn, exit, or brake application interrupts a sustained cruise.
    const bool highway = input.speed_mps >= config.cruise_speed_mps;
    const bool signaling = input.blinker_left || input.blinker_right;
    const bool calm = highway && std::abs(input.steering) < 0.05f && !input.braking &&
                      !signaling && !input.has_active_lane_change && input.all_straight_cruise;
    monotony_seconds_ = config.monotony_pulse && calm ? monotony_seconds_ + input.dt_seconds : 0.0;

    const float lateral = std::abs(input.lateral_offset_m);
    const int drift_side = input.lateral_offset_m < 0.0f ? -1 : 1;
    const double phase_step = input.dt_seconds / config.drift_glow_period_s;
    if (!config.lane_drift_alert || !highway || signaling || input.has_active_lane_change) {
        drift_seconds_ = glow_phase_ = 0.0;
        glow_release_s_ = 0.0f;
        drift_active_ = false;
    } else {
        if (drift_active_ && (drift_side != drift_side_ ||
            lateral < std::min(config.drift_clear_m, config.drift_threshold_m))) {
            drift_active_ = false;
            drift_seconds_ = 0.0;
            glow_release_s_ = glow_release_duration_s;
            glow_release_intensity_ = sweep_intensity(static_cast<float>(glow_phase_));
        }
        if (drift_active_) {
            glow_phase_ = std::fmod(glow_phase_ + phase_step, 1.0);
        } else {
            if (glow_release_s_ > 0.0f) {
                glow_release_s_ = std::max(0.0f, glow_release_s_ - input.dt_seconds);
                glow_phase_ = std::min(1.0, glow_phase_ + phase_step);
            }
            if (lateral >= config.drift_threshold_m) {
                if (drift_candidate_side_ != drift_side) {
                    drift_seconds_ = 0.0;
                    drift_candidate_side_ = drift_side;
                }
                drift_seconds_ += input.dt_seconds;
                if (drift_seconds_ >= config.drift_debounce_s) {
                    drift_active_ = true;
                    drift_side_ = drift_side;
                    glow_phase_ = 0.0;
                    glow_release_s_ = 0.0f;
                }
            } else {
                drift_seconds_ = 0.0;
            }
        }
    }

    const bool spacing = input.speed_mps > config.spacing_speed_mps;
    const float cutout = config.near_cutout && spacing ? config.near_cutout_m : 0.0f;
    const double pulse_age = monotony_seconds_ - config.monotony_trigger_s;
    const auto cadence_length = static_cast<std::int64_t>(config.cadence_draw) + config.cadence_skip;
    const bool drifting = drift_active_ || glow_release_s_ > 0.0f;
    const float phase = static_cast<float>(glow_phase_);
    // The glow is transparent at both ends of its inward sweep, so repeated
    // launches are visually continuous. Finish the current sweep on release.
    const float glow_offset = drift_side_ * glow_start_m * (1.0f - smoothstep(phase));
    const float glow_intensity = drift_active_ ? sweep_intensity(phase) :
        std::min(sweep_intensity(phase), glow_release_intensity_ * smoothstep(glow_release_s_ / glow_release_duration_s));

    std::size_t kept = 0;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        auto segment = segments[i];
        const float distance = segment.center_distance_m;
        const bool cruise = segment.band == SegmentBand::blue && !segment.lane_change;
        if (drifting && distance <= config.drift_glow_distance_m && !segment.lane_change) {
            segment.drift_glow_offset_m = glow_offset;
            // Feather the last third of the strip into the ordinary trace.
            segment.drift_glow_intensity = glow_intensity *
                smoothstep(3.0f * (1.0f - distance / config.drift_glow_distance_m));
        } else if (cruise) {
            if (distance < cutout) continue;
            // Each launch travels from the cutout boundary to the horizon.
            // Passing time at this station selects one three-arrow packet.
            const double elapsed = pulse_age - (distance - cutout) / config.pulse_speed_mps;
            const bool pulse = !drifting && config.monotony_pulse && calm && elapsed >= 0.0 &&
                std::fmod(elapsed, config.pulse_period_s) < 3.0f * interval_m / config.pulse_speed_mps;
            if (pulse) {
                segment.band = SegmentBand::green;
                segment.extra_lift_m = 0.06f;
            } else if (spacing && config.cruise_cadence &&
                       (first_piece_index + static_cast<std::int64_t>(i)) % cadence_length >= config.cadence_draw) {
                continue;
            }
        }
        segments[kept++] = segment;
    }
    segments.resize(kept);
}

} // namespace satnav
