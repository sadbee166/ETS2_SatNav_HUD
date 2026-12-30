#include "route/anti_fatigue.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace satnav {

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
    if (!config.lane_drift_alert || !highway || signaling || input.has_active_lane_change ||
        lateral < std::min(config.drift_clear_m, config.drift_threshold_m)) {
        drift_seconds_ = flash_seconds_ = 0.0;
        drift_active_ = false;
    } else if (drift_active_) {
        flash_seconds_ += input.dt_seconds;
    } else if (lateral >= config.drift_threshold_m) {
        drift_seconds_ += input.dt_seconds;
        drift_active_ = drift_seconds_ >= config.drift_debounce_s;
    } else {
        drift_seconds_ = 0.0;
    }

    const bool spacing = input.speed_mps > config.spacing_speed_mps;
    const float cutout = config.near_cutout && spacing ? config.near_cutout_m : 0.0f;
    const double pulse_age = monotony_seconds_ - config.monotony_trigger_s;
    const auto cadence_length = static_cast<std::int64_t>(config.cadence_draw) + config.cadence_skip;
    const auto drift_band = std::fmod(flash_seconds_ * config.drift_flash_hz, 1.0) < 0.5
        ? SegmentBand::yellow : SegmentBand::red;

    std::size_t kept = 0;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        auto segment = segments[i];
        const float distance = segment.center_distance_m;
        const bool cruise = segment.band == SegmentBand::blue && !segment.lane_change;
        if (drift_active_ && distance <= config.drift_flash_distance_m && !segment.lane_change) {
            segment.band = drift_band;
        } else if (cruise) {
            if (distance < cutout) continue;
            // Each launch travels from the cutout boundary to the horizon.
            // Passing time at this station selects one three-arrow packet.
            const double elapsed = pulse_age - (distance - cutout) / config.pulse_speed_mps;
            const bool pulse = !drift_active_ && config.monotony_pulse && calm && elapsed >= 0.0 &&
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
