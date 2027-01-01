#include "route/anti_fatigue.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <random>

namespace satnav {
namespace {

constexpr float kHardSteerThreshold = 0.35f;
constexpr float kModerateSteerGraceS = 0.8f;
constexpr float kGlowStartM = 1.35f;
constexpr float kGlowReleaseDurationS = 0.25f;

float smoothstep(float progress) {
    const float t = std::clamp(progress, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

float smootherstep(float t) {
    const float x = std::clamp(t, 0.0f, 1.0f);
    return x * x * x * (x * (x * 6.0f - 15.0f) + 10.0f);
}

std::mt19937& cruise_random() {
    static thread_local std::mt19937 random(std::random_device{}());
    return random;
}

float random_duration(float minimum, float maximum) {
    return std::uniform_real_distribution<float>(minimum, maximum)(cruise_random());
}

float sweep_intensity(float phase) {
    return smoothstep(phase / 0.2f) * smoothstep((1.0f - phase) / 0.25f);
}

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
    const auto cap = scratch_out_.capacity();
    *this = {};
    scratch_out_.reserve(cap);
}

void AntiFatigueController::start_cycle(const CruiseTransformConfig& config) {
    cycle_modes_ = config.mode;
    if (config.sequence_override && !config.sequence.empty()) {
        cycle_sequence_ = config.sequence;
        cycle_count_ = cycle_sequence_.size();
        render_mode_ = cycle_sequence_.front();
    } else {
        cycle_sequence_.clear();
        cycle_count_ = 0;
        for (const auto mode : cruise_transform_modes) {
            if (has_cruise_mode(config.mode, mode)) cycle_order_[cycle_count_++] = mode;
        }
        if (cycle_count_ == 0) {
            cycle_order_[cycle_count_++] = CruiseTransformMode::split_wing;
        }
        std::shuffle(cycle_order_.begin(), cycle_order_.begin() + cycle_count_, cruise_random());
        render_mode_ = cycle_order_[0];
    }
    cycle_index_ = 0;
    cycle_started_ = false;
    hold_remaining_s_ = random_duration(config.hold_min_s, config.hold_max_s);
    switch_duration_s_ = 0.0f;
    switch_elapsed_s_ = 0.0f;
    switch_from_ = render_mode_;
    switch_to_ = render_mode_;
}

void AntiFatigueController::advance_cycle(float dt, const CruiseTransformConfig& config,
                                          float visible_horizon_m) {
    const bool manual = !cycle_sequence_.empty();
    const std::span<const CruiseTransformMode> order = manual
        ? std::span<const CruiseTransformMode>(cycle_sequence_)
        : std::span<const CruiseTransformMode>(cycle_order_.data(), cycle_count_);
    if (order.empty()) return;

    while (dt > 0.0f) {
        if (switch_duration_s_ > 0.0f) {
            const float remaining = switch_duration_s_ - switch_elapsed_s_;
            if (dt < remaining) {
                switch_elapsed_s_ += dt;
                return;
            }
            dt -= remaining;
            switch_duration_s_ = 0.0f;
            switch_elapsed_s_ = 0.0f;
            render_mode_ = switch_to_;
            switch_from_ = render_mode_;
            hold_remaining_s_ = random_duration(config.hold_min_s, config.hold_max_s);
        } else if (dt < hold_remaining_s_) {
            hold_remaining_s_ -= dt;
            return;
        } else {
            dt -= hold_remaining_s_;
            switch_from_ = render_mode_;
            if (++cycle_index_ == cycle_count_) {
                if (!manual && cycle_count_ > 1) {
                    std::shuffle(cycle_order_.begin(), cycle_order_.begin() + cycle_count_, cruise_random());
                    if (cycle_order_[0] == switch_from_) {
                        const auto other = std::uniform_int_distribution<std::size_t>(1, cycle_count_ - 1)(cruise_random());
                        std::swap(cycle_order_[0], cycle_order_[other]);
                    }
                }
                cycle_index_ = 0;
            }
            const CruiseTransformMode next_mode = order[cycle_index_];
            // Repeated sequence entries extend the hold in the same mode.
            if (next_mode == switch_from_) {
                hold_remaining_s_ = random_duration(config.hold_min_s, config.hold_max_s);
                continue;
            }
            switch_to_ = next_mode;
            switch_duration_s_ = random_duration(config.switch_min_s, config.switch_max_s);
            switch_elapsed_s_ = 0.0f;
            switch_horizon_m_ = std::max(1.0f, visible_horizon_m);
        }
    }
}

void AntiFatigueController::process(std::vector<Segment>& segments, const AntiFatigueInput& input,
                                    const AntiFatigueConfig& config, std::int64_t first_piece_index,
                                    float interval_m, const AudioPulseContext* audio) {
    if (!config.enabled || segments.empty()) {
        reset();
        return;
    }

    const float dt = std::max(0.0f, input.dt_seconds);
    anim_time_s_ += static_cast<double>(dt);

    const bool highway_drift = input.speed_mps >= config.cruise_speed_mps;
    const bool signaling = input.blinker_left || input.blinker_right;

    // 1. Lane-drift alert state machine.
    const float lateral = std::abs(input.lateral_offset_m);
    const int drift_side = input.lateral_offset_m < 0.0f ? -1 : 1;
    const double phase_step = dt / config.drift_glow_period_s;
    if (!config.lane_drift_alert || !highway_drift || signaling || input.has_active_lane_change) {
        drift_seconds_ = glow_phase_ = 0.0;
        glow_release_s_ = 0.0f;
        drift_active_ = false;
    } else {
        if (drift_active_ && (drift_side != drift_side_ ||
            lateral < std::min(config.drift_clear_m, config.drift_threshold_m))) {
            drift_active_ = false;
            drift_seconds_ = 0.0;
            glow_release_s_ = kGlowReleaseDurationS;
            glow_release_intensity_ = sweep_intensity(static_cast<float>(glow_phase_));
        }
        if (drift_active_) {
            glow_phase_ = std::fmod(glow_phase_ + phase_step, 1.0);
        } else {
            if (glow_release_s_ > 0.0f) {
                glow_release_s_ = std::max(0.0f, glow_release_s_ - dt);
                glow_phase_ = std::min(1.0, glow_phase_ + phase_step);
            }
            if (lateral >= config.drift_threshold_m) {
                if (drift_candidate_side_ != drift_side) {
                    drift_seconds_ = 0.0;
                    drift_candidate_side_ = drift_side;
                }
                drift_seconds_ += dt;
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

    // 2. Relaxed cruise state machine & route interruption detection.
    const auto& ct = config.cruise_transform;
    const bool curve_ahead = std::any_of(segments.begin(), segments.end(), [&](const Segment& s) {
        return s.center_distance_m <= ct.interrupt_lookahead_m &&
               (s.band == SegmentBand::yellow || s.band == SegmentBand::red);
    });
    const bool route_interrupt = input.next_interrupt_m <= ct.interrupt_lookahead_m;
    const float abs_steer = std::abs(input.steering);
    const float hard_steer_limit = std::max(kHardSteerThreshold, ct.steering_threshold);
    const bool hard_interrupt = !ct.enabled ||
                                input.speed_mps < ct.cruise_speed_mps ||
                                curve_ahead ||
                                route_interrupt ||
                                abs_steer >= hard_steer_limit;

    const bool was_active = cruise_active_;
    float wave_dt = dt;
    if (hard_interrupt) {
        cruise_active_ = false;
        cruise_entry_s_ = 0.0;
        moderate_steer_s_ = 0.0;
    } else if (abs_steer >= ct.steering_threshold) {
        if (cruise_active_) {
            moderate_steer_s_ += dt;
            if (moderate_steer_s_ > kModerateSteerGraceS) {
                cruise_active_ = false;
                cruise_entry_s_ = 0.0;
                moderate_steer_s_ = 0.0;
            }
        } else {
            cruise_entry_s_ = std::max(0.0, cruise_entry_s_ - 3.0 * dt);
        }
    } else {
        moderate_steer_s_ = 0.0;
        if (!cruise_active_) {
            cruise_entry_s_ += dt;
            if (cruise_entry_s_ >= ct.enter_delay_s) {
                cruise_active_ = true;
                wave_front_m_ = 0.0f;
                wave_dt = static_cast<float>(cruise_entry_s_ - ct.enter_delay_s);
            }
        }
    }

    // 3. Spatial wavefront progression, periodic rotation & smooth reverse easing.
    const float transition_s = std::max(0.001f, ct.transition_s);
    const float ramp_m = std::max(0.001f, ct.wave_speed_mps * transition_s);
    const float visible_horizon_m = std::max(1.0f, segments.back().center_distance_m);
    const bool multiple_modes = ct.sequence_override ? ct.sequence.size() > 1
        : !std::has_single_bit(static_cast<unsigned>(ct.mode));
    if (!multiple_modes) {
        const CruiseTransformMode single = (ct.sequence_override && !ct.sequence.empty())
            ? ct.sequence.front()
            : ct.mode;
        render_mode_ = single;
        switch_from_ = single;
        switch_to_ = single;
        switch_duration_s_ = 0.0f;
        switch_elapsed_s_ = 0.0f;
        cycle_count_ = 0;
        cycle_sequence_.clear();
    }
    if (cruise_active_) {
        const float previous_wave_front = wave_front_m_;
        wave_front_m_ = std::min(wave_front_m_ + ct.wave_speed_mps * wave_dt, 10000.0f);
        if (multiple_modes) {
            const bool order_changed = ct.sequence_override ? cycle_sequence_ != ct.sequence
                : !cycle_sequence_.empty() || cycle_modes_ != ct.mode;
            if (cycle_count_ == 0 || order_changed || (!was_active && collapse_scale_ == 0.0f)) {
                start_cycle(ct);
            }
            if (cycle_started_) {
                advance_cycle(wave_dt, ct, visible_horizon_m);
            } else {
                const float until_full = std::max(0.0f, (visible_horizon_m + ramp_m - previous_wave_front) /
                                                         ct.wave_speed_mps);
                if (wave_dt >= until_full) {
                    cycle_started_ = true;
                    advance_cycle(wave_dt - until_full, ct, visible_horizon_m);
                }
            }
        }
        if (collapse_scale_ > 0.0f) {
            collapse_scale_ = std::max(0.0f, collapse_scale_ - dt / transition_s);
        }
    } else {
        if (was_active) {
            collapse_wave_front_m_ = wave_front_m_;
            collapse_scale_ = 1.0f;
            wave_front_m_ = 0.0f;
        }
        if (collapse_scale_ > 0.0f) {
            collapse_scale_ = std::max(0.0f, collapse_scale_ - dt / transition_s);
        }
    }

    const bool transform_visible = cruise_active_ || collapse_scale_ > 0.0f;
    const bool drifting = drift_active_ || glow_release_s_ > 0.0f;
    const float phase = static_cast<float>(glow_phase_);
    const float glow_offset = drift_side_ * kGlowStartM * (1.0f - smoothstep(phase));
    const float glow_intensity = drift_active_ ? sweep_intensity(phase) :
        std::min(sweep_intensity(phase),
                 glow_release_intensity_ * smoothstep(glow_release_s_ / kGlowReleaseDurationS));

    const auto progress_at = [&](float distance_m) -> float {
        float t = 0.0f;
        if (cruise_active_) {
            t = smoothstep((wave_front_m_ - distance_m) / ramp_m);
        }
        if (collapse_scale_ > 0.0f) {
            const float collapse_t =
                smoothstep((collapse_wave_front_m_ - distance_m) / ramp_m) * smoothstep(collapse_scale_);
            t = std::max(t, collapse_t);
        }
        return t;
    };

    // 4. Copy active audio spots once per frame if audio context has a wave.
    std::array<WaveSpot, TraceWave::max_active_spots> active_spots{};
    AudioPulseContext frame_audio{};
    const AudioPulseContext* active_audio = nullptr;
    if (audio && audio->wave && audio->intensity > 0.0f) {
        frame_audio = *audio;
        if (!frame_audio.spots) {
            frame_audio.spot_count = audio->wave->copy_active_spots(active_spots.data(), active_spots.size());
            frame_audio.spots = active_spots.data();
        }
        active_audio = &frame_audio;
    }

    // 5. Apply drift glow and cruise transform using reusable output buffer.
    scratch_out_.clear();
    const std::size_t estimated = segments.size() * (2 + (ct.center_thread ? 1 : 0) + (drifting ? 1 : 0));
    if (scratch_out_.capacity() < estimated) scratch_out_.reserve(estimated);

    const bool switching = switch_duration_s_ > 0.0f;
    const float sweep = std::clamp(ct.switch_sweep_fraction, 0.0f, 0.85f);
    const float denom = std::max(1.0f - sweep, 1e-4f);
    const float switch_frac = switching ? std::clamp(switch_elapsed_s_ / switch_duration_s_, 0.0f, 1.0f) : 0.0f;
    const float inv_horizon = 1.0f / std::max(1.0f, switch_horizon_m_);
    const StationPose neutral_pose = normal_station_pose();
    const std::span<const Segment> input_span(segments);

    for (std::size_t i = 0; i < segments.size(); ++i) {
        const Segment& base_seg = segments[i];
        const float distance = base_seg.center_distance_m;
        const bool apply_drift = drifting && distance <= config.drift_glow_distance_m && !base_seg.lane_change;
        const float drift_intensity = apply_drift
            ? glow_intensity * smoothstep(3.0f * (1.0f - distance / config.drift_glow_distance_m))
            : 0.0f;

        const bool transformable = transform_visible &&
                                   base_seg.band != SegmentBand::yellow &&
                                   base_seg.band != SegmentBand::red;
        const float t = transformable ? progress_at(distance) : 0.0f;
        if (t <= 0.001f) {
            Segment seg = base_seg;
            if (apply_drift) {
                seg.drift_glow_offset_m = glow_offset;
                seg.drift_glow_intensity = drift_intensity;
            }
            scratch_out_.push_back(seg);
            continue;
        }

        if (apply_drift && drift_intensity > 0.0f) {
            Segment glow = base_seg;
            glow.shape = SegmentShape::drift_glow;
            glow.drift_glow_offset_m = glow_offset;
            glow.drift_glow_intensity = drift_intensity;
            scratch_out_.push_back(glow);
        }

        if (ct.center_thread && t > 0.05f) {
            Segment thread = base_seg;
            thread.shape = SegmentShape::center_thread;
            thread.center_thread_intensity = t;
            scratch_out_.push_back(thread);
        }

        StationEvalContext eval_ctx{};
        eval_ctx.world_idx = first_piece_index + static_cast<std::int64_t>(i);
        eval_ctx.interval_m = interval_m;
        eval_ctx.distance_m = distance;
        eval_ctx.anim_time_s = anim_time_s_;
        eval_ctx.entry_progress = t;
        eval_ctx.audio = active_audio;

        StationPose cruise_pose{};
        if (!switching) {
            cruise_pose = evaluate_mode_pose(render_mode_, eval_ctx, ct);
        } else {
            const float d_norm = std::clamp(distance * inv_horizon, 0.0f, 1.0f);
            const float local_u = std::clamp((switch_frac - sweep * d_norm) / denom, 0.0f, 1.0f);
            const float local_p = smootherstep(local_u);
            if (local_p <= 0.0001f) {
                cruise_pose = evaluate_mode_pose(switch_from_, eval_ctx, ct);
            } else if (local_p >= 0.9999f) {
                cruise_pose = evaluate_mode_pose(switch_to_, eval_ctx, ct);
            } else {
                const StationPose from_pose = evaluate_mode_pose(switch_from_, eval_ctx, ct);
                const StationPose to_pose = evaluate_mode_pose(switch_to_, eval_ctx, ct);
                cruise_pose = blend_station_pose(from_pose, to_pose, local_p);
            }
        }

        const StationPose final_pose = (t >= 0.999f)
            ? cruise_pose
            : blend_station_pose(neutral_pose, cruise_pose, t);

        emit_station_pose(final_pose, input_span, i, interval_m, ct, scratch_out_);
    }

    segments.swap(scratch_out_);
}

} // namespace satnav
