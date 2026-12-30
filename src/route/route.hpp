#pragma once

#include <cstdint>
#include <filesystem>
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

// Reconstruct the forward, ordered portion of the SatNav route in world meters.
struct AntiFatigueConfig {
    bool enabled = true;
    bool near_cutout = true;
    float near_cutout_m = 12.0f;
    float spacing_speed_mps = 14.0f;
    bool cruise_cadence = true;
    int cadence_draw = 3;
    int cadence_skip = 2;
    bool monotony_pulse = true;
    float cruise_speed_mps = 16.7f;
    float monotony_trigger_s = 120.0f;
    float pulse_speed_mps = 110.0f;
    float pulse_period_s = 2.0f;
    bool lane_drift_alert = true;
    float drift_threshold_m = 0.75f;
    float drift_clear_m = 0.45f;
    float drift_debounce_s = 0.4f;
    float drift_glow_distance_m = 35.0f;
    float drift_glow_period_s = 1.0f;
};

struct DrivingLine {
    float lead_distance_m = 200.0f;
    float lane_change_distance_m = 100.0f;
    float arrow_length_m = 0.90f;
    float arrow_interval_m = 1.0f;
    bool audio_reactive = true;
    float audio_sensitivity = 1.0f;
    float audio_bass_cutoff_hz = 120.0f;
    float audio_intensity = 1.0f;
    float audio_pulse_duration_s = 0.35f;
    float audio_wave_speed_mps = 32.0f;
    AntiFatigueConfig anti_fatigue;
};

struct LaneChange { Point start, end; };

std::vector<Point> build_trace(const MapGraph& map, std::span<const NodeId> route,
                               Pose truck, float lookahead, std::span<const Point> previous = {},
                               std::vector<LaneChange>* changes = nullptr, DrivingLine line = {});

enum class SegmentBand {
    blue,
    green,
    yellow,
    red,
};

struct Segment {
    Point start, end;
    SegmentBand band = SegmentBand::blue;
    float center_distance_m = 0.0f; // Arc distance from the start of the forward trace.
    bool lane_change = false;
    float extra_lift_m = 0.0f;
    float drift_glow_offset_m = 0.0f; // Positive to the right of the segment.
    float drift_glow_intensity = 0.0f;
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
                                     std::span<const LaneChange> changes = {}, DrivingLine line = {});

} // namespace satnav
