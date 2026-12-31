#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <span>
#include <unordered_map>
#include <vector>

namespace satnav {

using NodeId = std::uint64_t;

struct Point {
    float x, y, z;
};

struct Pose {
    Point position;
    Point forward;
    float speed_mps = 15.0f;
};

struct Lane {
    NodeId from, to;
    std::vector<Point> points;
    bool road = true;
};

class MapGraph {
public:
    static MapGraph load(const std::filesystem::path& path);
    void add(Lane lane);
    const std::vector<Lane>& outgoing(NodeId from) const;
    const std::vector<NodeId>& predecessors(NodeId to) const;
    const auto& lanes_by_node() const { return lanes_; }
    std::size_t lane_count() const { return lane_count_; }

private:
    std::unordered_map<NodeId, std::vector<Lane>> lanes_;
    std::unordered_map<NodeId, std::vector<NodeId>> predecessors_;
    std::size_t lane_count_ = 0;
};

enum class CruiseTransformMode : std::uint8_t {
    split_wing = 1,
    unzip = 2,
    condense = 4,
};

inline constexpr std::array cruise_transform_modes{
    CruiseTransformMode::split_wing, CruiseTransformMode::unzip, CruiseTransformMode::condense,
};

constexpr CruiseTransformMode operator|(CruiseTransformMode a, CruiseTransformMode b) {
    return static_cast<CruiseTransformMode>(static_cast<unsigned>(a) | static_cast<unsigned>(b));
}

constexpr bool has_cruise_mode(CruiseTransformMode modes, CruiseTransformMode mode) {
    return (static_cast<unsigned>(modes) & static_cast<unsigned>(mode)) != 0;
}

struct CruiseTransformConfig {
    bool enabled = true;
    CruiseTransformMode mode = CruiseTransformMode::split_wing;
    bool sequence_override = false;
    std::vector<CruiseTransformMode> sequence{
        CruiseTransformMode::condense, CruiseTransformMode::split_wing, CruiseTransformMode::unzip,
    };
    float hold_min_s = 8.0f;
    float hold_max_s = 20.0f;
    float switch_min_s = 1.5f;
    float switch_max_s = 3.0f;
    float cruise_speed_mps = 16.7f;
    float enter_delay_s = 2.0f;
    float steering_threshold = 0.20f;
    float interrupt_lookahead_m = 150.0f;
    float wave_speed_mps = 120.0f;
    float transition_s = 0.40f;
    float split_offset_m = 1.35f;
    float wing_roll_deg = 25.0f;
    int condense_stride = 6;
    float condense_lift_m = 0.08f;
    bool center_thread = true;
};

// Reconstruct the forward, ordered portion of the SatNav route in world meters.
struct AntiFatigueConfig {
    bool enabled = true;
    float cruise_speed_mps = 16.7f;
    bool lane_drift_alert = true;
    float drift_threshold_m = 0.75f;
    float drift_clear_m = 0.45f;
    float drift_debounce_s = 0.4f;
    float drift_glow_distance_m = 35.0f;
    float drift_glow_period_s = 1.0f;
    CruiseTransformConfig cruise_transform;
};

enum class DrivingLineRenderMode { native, gpu };

struct DrivingLine {
    float lead_distance_m = 200.0f;
    float lane_change_distance_m = 100.0f;
    float arrow_length_m = 0.90f;
    float arrow_interval_m = 1.0f;
    bool audio_reactive = true;
    float audio_sensitivity = 1.0f;
    float audio_bass_cutoff_hz = 120.0f;
    float audio_intensity = 1.0f;
    float audio_glow_intensity = 1.0f;
    float audio_lift_intensity = 1.0f;
    float audio_thread_intensity = 1.0f;
    float audio_wave_speed_mps = 45.0f;
    float audio_pulse_length_m = 6.0f;
    float audio_falloff_distance_m = 250.0f;
    float audio_cooldown_s = 0.11f;
    AntiFatigueConfig anti_fatigue;
    DrivingLineRenderMode render_mode = DrivingLineRenderMode::native;
    float road_offset_m = 0.12f;
    float world_luminance = 0.01f;
};

struct LaneChange { Point start, end; };

struct RouteInfo {
    float next_interrupt_m = std::numeric_limits<float>::infinity();
};

// The map must stay loaded and unchanged for the lifetime of the matcher.
class RouteMatcher {
public:
    explicit RouteMatcher(const MapGraph& map) : map_(map) {}
    std::vector<Point> build_trace(std::span<const NodeId> route, Pose truck, float lookahead,
                                   std::span<const Point> previous = {}, std::vector<LaneChange>* changes = nullptr,
                                   const DrivingLine& line = {}, RouteInfo* info = nullptr);
private:
    struct Candidate {
        const Lane* lane;
        std::size_t next_node;
        float min_x, max_x, min_z, max_z;
    };
    const MapGraph& map_;
    std::vector<NodeId> nodes_;
    std::vector<Candidate> candidates_;
};

std::vector<Point> build_trace(const MapGraph& map, std::span<const NodeId> route,
                               Pose truck, float lookahead, std::span<const Point> previous = {},
                               std::vector<LaneChange>* changes = nullptr, const DrivingLine& line = {},
                               RouteInfo* info = nullptr);

enum class SegmentBand {
    blue,
    green,
    yellow,
    red,
};

enum class SegmentShape {
    full,
    left_wing,
    right_wing,
    center_thread,
    drift_glow,
};

struct Segment {
    Point start, end;
    SegmentBand band = SegmentBand::blue;
    float center_distance_m = 0.0f; // Arc distance from the start of the forward trace.
    bool lane_change = false;
    float extra_lift_m = 0.0f;
    float drift_glow_offset_m = 0.0f; // Positive to the right of the segment.
    float drift_glow_intensity = 0.0f;
    float roll_rad = 0.0f;
    SegmentShape shape = SegmentShape::full;
    float center_thread_intensity = 0.0f;
};

// Spatially smooths raw map polylines, damps frame-to-frame placement jitter,
// and maintains a world-anchored phase so arrows stay stationary on the road.
class RibbonSmoother {
public:
    void reset();
    std::vector<Point> update(std::span<const Point> raw_path, float dt_seconds, float interval = 1.0f);
    float phase() const { return phase_; }
    // Index of the first visible piece on the same world-anchored grid as phase().
    std::int64_t first_piece_index() const { return first_piece_index_; }

private:
    std::vector<Point> smoothed_;
    float phase_ = 0.0f;
    float interval_ = 1.0f;
    std::int64_t first_piece_index_ = 0;
};

// Each model contains one arrow occupying approximately 90% of its length.
std::vector<Segment> ribbon_segments(std::span<const Point> path, float phase = 0.0f,
                                     std::span<const LaneChange> changes = {}, const DrivingLine& line = {});

} // namespace satnav
