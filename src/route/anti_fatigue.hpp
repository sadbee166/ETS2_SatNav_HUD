#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "route/cruise_pose.hpp"
#include "route/route.hpp"

namespace satnav {

struct AntiFatigueInput {
    float dt_seconds = 0.0f;
    float speed_mps = 0.0f;
    float steering = 0.0f;
    bool blinker_left = false;
    bool blinker_right = false;
    float lateral_offset_m = 0.0f;
    bool has_active_lane_change = false;
    bool braking = false;
    float next_interrupt_m = std::numeric_limits<float>::infinity();
};

// Horizontal distance to the nearest centerline segment, signed positive right.
float signed_lateral_offset(Point truck, std::span<const Point> path);

class AntiFatigueController {
public:
    void reset();
    // Transforms and decorates one fresh frame of arrow geometry. The first piece
    // index is supplied by RibbonSmoother and stays anchored as the cab moves.
    void process(std::vector<Segment>& segments, const AntiFatigueInput& input,
                 const AntiFatigueConfig& config, std::int64_t first_piece_index,
                 float interval_m, const AudioPulseContext* audio = nullptr);

    bool cruise_active() const { return cruise_active_; }
    bool is_switching() const { return switch_duration_s_ > 0.0f; }
    CruiseTransformMode active_mode() const { return render_mode_; }
    CruiseTransformMode switch_from_mode() const { return switch_from_; }
    CruiseTransformMode switch_to_mode() const { return switch_to_; }
    float switch_fraction() const {
        return switch_duration_s_ > 0.0f ? (switch_elapsed_s_ / switch_duration_s_) : 0.0f;
    }

private:
    void start_cycle(const CruiseTransformConfig& config);
    void advance_cycle(float dt, const CruiseTransformConfig& config, float visible_horizon_m);

    double drift_seconds_ = 0.0;
    double glow_phase_ = 0.0;
    float glow_release_s_ = 0.0f;
    float glow_release_intensity_ = 0.0f;
    int drift_candidate_side_ = 0;
    int drift_side_ = 0;
    bool drift_active_ = false;

    double anim_time_s_ = 0.0;
    double cruise_entry_s_ = 0.0;
    double moderate_steer_s_ = 0.0;
    bool cruise_active_ = false;
    float wave_front_m_ = 0.0f;
    float collapse_wave_front_m_ = 0.0f;
    float collapse_scale_ = 0.0f;
    CruiseTransformMode cycle_modes_ = CruiseTransformMode::split_wing;
    std::array<CruiseTransformMode, cruise_transform_modes.size()> cycle_order_{};
    std::vector<CruiseTransformMode> cycle_sequence_;
    std::size_t cycle_count_ = 0;
    std::size_t cycle_index_ = 0;
    bool cycle_started_ = false;
    float hold_remaining_s_ = 0.0f;
    float switch_duration_s_ = 0.0f;
    float switch_elapsed_s_ = 0.0f;
    float switch_horizon_m_ = 200.0f;
    CruiseTransformMode switch_from_ = CruiseTransformMode::split_wing;
    CruiseTransformMode switch_to_ = CruiseTransformMode::split_wing;
    CruiseTransformMode render_mode_ = CruiseTransformMode::split_wing;
    std::vector<Segment> scratch_out_;
};

} // namespace satnav
