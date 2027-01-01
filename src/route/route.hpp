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

enum class CruiseTransformMode : std::uint16_t {
    split_wing = 1u << 0,
    unzip = 1u << 1,
    condense = 1u << 2,
    comet = 1u << 3,
    morse = 1u << 4,
    constellation = 1u << 5,
    double_helix = 1u << 6,
    runway = 1u << 7,
    maglev = 1u << 8,
    origami = 1u << 9,
    breathing = 1u << 10,
    heartbeat = 1u << 11,
    ripple = 1u << 12,
};

inline constexpr std::array cruise_transform_modes{
    CruiseTransformMode::condense,
    CruiseTransformMode::comet,
    CruiseTransformMode::morse,
    CruiseTransformMode::constellation,
    CruiseTransformMode::double_helix,
    CruiseTransformMode::unzip,
    CruiseTransformMode::runway,
    CruiseTransformMode::maglev,
    CruiseTransformMode::split_wing,
    CruiseTransformMode::origami,
    CruiseTransformMode::breathing,
    CruiseTransformMode::heartbeat,
    CruiseTransformMode::ripple,
};

constexpr CruiseTransformMode operator|(CruiseTransformMode a, CruiseTransformMode b) {
    return static_cast<CruiseTransformMode>(static_cast<unsigned>(a) | static_cast<unsigned>(b));
}

constexpr bool has_cruise_mode(CruiseTransformMode modes, CruiseTransformMode mode) {
    return (static_cast<unsigned>(modes) & static_cast<unsigned>(mode)) != 0;
}

inline constexpr CruiseTransformMode kAllCruiseTransformModes =
    CruiseTransformMode::condense | CruiseTransformMode::comet | CruiseTransformMode::morse |
    CruiseTransformMode::constellation | CruiseTransformMode::double_helix | CruiseTransformMode::unzip |
    CruiseTransformMode::runway | CruiseTransformMode::maglev | CruiseTransformMode::split_wing |
    CruiseTransformMode::origami | CruiseTransformMode::breathing | CruiseTransformMode::heartbeat |
    CruiseTransformMode::ripple;

struct CruiseTransformConfig {
    bool enabled = true;
    CruiseTransformMode mode = CruiseTransformMode::split_wing;
    bool sequence_override = false;
    std::vector<CruiseTransformMode> sequence{
        CruiseTransformMode::condense,
        CruiseTransformMode::comet,
        CruiseTransformMode::morse,
        CruiseTransformMode::constellation,
        CruiseTransformMode::double_helix,
        CruiseTransformMode::unzip,
        CruiseTransformMode::runway,
        CruiseTransformMode::maglev,
        CruiseTransformMode::split_wing,
        CruiseTransformMode::origami,
        CruiseTransformMode::breathing,
        CruiseTransformMode::heartbeat,
        CruiseTransformMode::ripple,
    };
    float hold_min_s = 8.0f;
    float hold_max_s = 20.0f;
    float switch_min_s = 1.5f;
    float switch_max_s = 3.0f;
    float switch_sweep_fraction = 0.35f;
    float lift_ceiling_m = 1.10f;
    float stereo_depth_scale = 1.0f;
    float ground_reflection = 0.45f;
    float near_taper_m = 14.0f;
    float altitude_color_shift = 0.35f;
    float cruise_speed_mps = 16.7f;
    float enter_delay_s = 2.0f;
    float steering_threshold = 0.20f;
    float interrupt_lookahead_m = 150.0f;
    float wave_speed_mps = 120.0f;
    float transition_s = 0.40f;
    float split_offset_m = 1.35f;
    float wing_roll_deg = 25.0f;
    int condense_stride = 6;
    float condense_lift_m = 0.24f;
    bool center_thread = true;
    float comet_spacing_m = 32.0f;
    float comet_tail_m = 8.0f;
    float comet_speed_mps = 12.0f;
    float morse_unit_m = 2.0f;
    float constellation_spacing_m = 4.0f;
    float constellation_spread_m = 0.45f;
    float constellation_height_m = 0.95f;
    float helix_wavelength_m = 72.0f;
    float helix_radius_m = 0.75f;
    float helix_height_m = 0.42f;
    float helix_period_s = 12.0f;
    float runway_spacing_m = 6.0f;
    float runway_height_m = 0.55f;
    float maglev_crossbar_m = 8.0f;
    float origami_max_deg = 78.0f;
    float origami_period_s = 4.5f;
    float origami_wavelength_m = 36.0f;
    float origami_lift_m = 0.42f;
    float breathing_amplitude = 0.38f;
    float breathing_period_s = 4.8f;
    float breathing_wavelength_m = 36.0f;
    float breathing_lift_m = 0.36f;
    float heartbeat_spacing_m = 28.0f;
    float heartbeat_lateral_m = 0.95f;
    float heartbeat_height_m = 0.85f;
    float ripple_wavelength_m = 20.0f;
    float ripple_height_m = 0.42f;
    float ripple_spread_m = 1.15f;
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
    float audio_cruise_pattern_intensity = 1.0f;
    float audio_3d_intensity = 1.0f;
    float normal_arrow_3d = 0.35f;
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
    stroke,
    point,
    pylon,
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
    float pitch_rad = 0.0f;
    float thickness_m = 0.0f;
    float start_lift_m = 0.0f;
    float end_lift_m = 0.0f;
    SegmentShape shape = SegmentShape::full;
    float center_thread_intensity = 0.0f;
    float width_scale = 1.0f;
    float length_scale = 1.0f;
    float brightness = 1.0f;
    float audio_glow_weight = 1.0f;
    float audio_lift_weight = 1.0f;
    float audio_width_weight = 1.0f;
    bool use_segment_length = false;
    bool hinge_inner = false;
    bool extruded_bar = false;
    bool ground_tether = false;
    bool transverse = false;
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
