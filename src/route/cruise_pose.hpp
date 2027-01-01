#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "route/audio_wave.hpp"
#include "route/route.hpp"

namespace satnav {

struct AudioPulseContext {
    const TraceWave* wave = nullptr;
    const WaveSpot* spots = nullptr;
    std::size_t spot_count = 0;
    float pulse_length_m = 6.0f;
    float falloff_distance_m = 250.0f;
    float intensity = 1.0f;
    float glow_intensity = 1.0f;
    float lift_intensity = 1.0f;
    float pattern_intensity = 1.0f;
};

struct PosePiece {
    bool active = false;
    SegmentShape shape = SegmentShape::full;
    float lateral_m = 0.0f;
    float start_lateral_m = 0.0f;
    float end_lateral_m = 0.0f;
    float lift_m = 0.0f;
    float start_lift_m = 0.0f;
    float end_lift_m = 0.0f;
    float slide_m = 0.0f;
    float width_scale = 1.0f;
    float length_scale = 1.0f;
    float roll_rad = 0.0f;
    float pitch_rad = 0.0f;
    float thickness_m = 0.0f;
    float brightness = 1.0f;
    float audio_distance_m = -1.0f; // < 0 uses segment center_distance_m
    float audio_glow_weight = 1.0f;
    float audio_lift_weight = 1.0f;
    float audio_width_weight = 1.0f;
    bool use_endpoints = false;
    bool hinge_inner = false;
    bool crossbar = false;
    bool tilted_rung = false;
    bool extruded_bar = false;
    bool ground_tether = false;
    // Condense entry/collapse gate interpolation (0 = none, (0,1) = lerp to gate_steps ahead).
    float condense_gate_lerp = 0.0f;
    std::size_t condense_gate_steps = 0;
};

struct StationPose {
    PosePiece center;
    PosePiece left;
    PosePiece right;
    PosePiece aux;
    // Secondary crossfade pieces when blending incompatible silhouettes at the same anchor.
    PosePiece fade_center;
    PosePiece fade_left;
    PosePiece fade_right;
    PosePiece fade_aux;
};

struct StationEvalContext {
    std::int64_t world_idx = 0;
    float interval_m = 1.0f;
    float distance_m = 0.0f;
    double anim_time_s = 0.0;
    float entry_progress = 1.0f; // 1.0 during steady cruise; < 1.0 during entry/collapse
    const AudioPulseContext* audio = nullptr;
};

// Returns the neutral (untransformed) navigation arrow pose at a station.
StationPose normal_station_pose();

// Evaluates one decorative cruise mode at the given road station and simulation time.
StationPose evaluate_mode_pose(CruiseTransformMode mode,
                               const StationEvalContext& ctx,
                               const CruiseTransformConfig& config);

// Blends two station poses across any of the 156 directed mode pairs (or normal <-> cruise).
// progress == 0 returns `from` exactly; progress == 1 returns `to` exactly.
StationPose blend_station_pose(const StationPose& from, const StationPose& to, float progress);

// Materializes a StationPose into output Segment(s) at station `seg_index` of `input_segments`.
// Continuous pieces share exact 3D endpoints between adjacent stations.
void emit_station_pose(const StationPose& pose,
                       std::span<const Segment> input_segments,
                       std::size_t seg_index,
                       float interval_m,
                       const CruiseTransformConfig& config,
                       std::vector<Segment>& out);

} // namespace satnav
