#pragma once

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
    bool all_straight_cruise = false;
    bool braking = false;
};

// Horizontal distance to the nearest centerline segment, signed positive right.
float signed_lateral_offset(Point truck, std::span<const Point> path);

class AntiFatigueController {
public:
    void reset();
    // Filters and decorates one fresh frame of arrow geometry. The first piece
    // index is supplied by RibbonSmoother and stays anchored as the cab moves.
    void process(std::vector<Segment>& segments, const AntiFatigueInput& input,
                 const AntiFatigueConfig& config, std::int64_t first_piece_index,
                 float interval_m);

private:
    double monotony_seconds_ = 0.0;
    double drift_seconds_ = 0.0;
    double glow_phase_ = 0.0;
    float glow_release_s_ = 0.0f;
    float glow_release_intensity_ = 0.0f;
    int drift_candidate_side_ = 0;
    int drift_side_ = 0;
    bool drift_active_ = false;
};

} // namespace satnav
