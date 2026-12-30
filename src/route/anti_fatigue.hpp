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
    // Filters and recolors one fresh frame of arrow geometry. The first piece
    // index is supplied by RibbonSmoother and stays anchored as the cab moves.
    void process(std::vector<Segment>& segments, const AntiFatigueInput& input,
                 const AntiFatigueConfig& config, std::int64_t first_piece_index,
                 float interval_m);

private:
    double monotony_seconds_ = 0.0;
    double drift_seconds_ = 0.0;
    double flash_seconds_ = 0.0;
    bool drift_active_ = false;
};

} // namespace satnav
