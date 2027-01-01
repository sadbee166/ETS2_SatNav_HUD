#include "route/cruise_pose.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace satnav {
namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kTwoPi = 2.0f * kPi;
constexpr float kDegToRad = kPi / 180.0f;
constexpr float kMinVisibleBrightness = 0.004f;

std::int64_t floor_mod(std::int64_t a, std::int64_t m) {
    const std::int64_t r = a % m;
    return r < 0 ? r + m : r;
}

std::int64_t floor_div(std::int64_t a, std::int64_t m) {
    return (a - floor_mod(a, m)) / m;
}

float floor_mod_f(float a, float m) {
    return a - std::floor(a / m) * m;
}

float lerp_f(float a, float b, float t) {
    return a + (b - a) * t;
}

Point lerp_point(Point a, Point b, float t) {
    return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
}

std::uint64_t hash_index(std::int64_t index) {
    std::uint64_t x = static_cast<std::uint64_t>(index) + 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

float sample_audio_intensity(const AudioPulseContext* audio, float distance_m) {
    if (!audio || !audio->wave || audio->intensity <= 0.0f) return 0.0f;
    return audio->wave->sample(distance_m, audio->pulse_length_m, audio->falloff_distance_m,
                               audio->intensity, audio->glow_intensity)
        .intensity;
}

float audio_pattern_scale(const AudioPulseContext* audio) {
    return audio ? std::max(0.0f, audio->pattern_intensity) : 0.0f;
}

float audio_lift_scale(const AudioPulseContext* audio) {
    return audio ? std::max(0.0f, audio->lift_intensity) * std::max(0.0f, audio->pattern_intensity) : 0.0f;
}

struct HeartbeatSample {
    float lateral_m = 0.0f;
    float lift_m = 0.025f;
    float pulse_env = 0.0f;
};

HeartbeatSample heartbeat_sample(float u_m, float period_m, float max_lateral_m, float peak_height_m, float ceiling_m) {
    // Crisp 3D P-Q-R-S-T ECG complex standing vertically with oblique lateral sweep.
    // All lift values stay >= 0.005 m so the lowest vertex stays above the road.
    const float u = floor_mod_f(u_m, period_m);
    const float h = std::clamp(peak_height_m, 0.10f, ceiling_m);
    const float baseline_y = std::min(0.05f, h * 0.2f);
    const float vert_span = std::max(0.05f, h - baseline_y);
    const float lat_scale = 0.85f * max_lateral_m;
    float lat = 0.0f;
    float y = baseline_y;
    float env = 0.0f;

    // P-wave (small gentle pre-swell)
    if (u < 2.2f) {
        const float d = (u - 0.8f) / 0.60f;
        const float g = std::exp(-d * d);
        lat += 0.16f * lat_scale * g;
        y += vert_span * 0.16f * g;
        env = std::max(env, 0.25f * g);
    }
    // Q-dip (crisp kick left)
    if (u > 0.6f && u < 3.4f) {
        const float d = (u - 2.0f) / 0.55f;
        const float g = std::exp(-d * d);
        lat -= 0.34f * lat_scale * g;
        y -= baseline_y * 0.65f * g;
        env = std::max(env, 0.40f * g);
    }
    // R-peak (tall dramatic vertical 3D spike + oblique lateral crest)
    if (u > 1.5f && u < 5.8f) {
        const float d = (u - 3.5f) / 0.78f;
        const float g = std::exp(-d * d);
        lat += lat_scale * g;
        y += vert_span * 0.94f * g;
        env = std::max(env, g);
    }
    // S-dip (rebound kick left)
    if (u > 3.4f && u < 6.8f) {
        const float d = (u - 5.0f) / 0.58f;
        const float g = std::exp(-d * d);
        lat -= 0.46f * lat_scale * g;
        y -= baseline_y * 0.75f * g;
        env = std::max(env, 0.55f * g);
    }
    // T-wave (broad secondary return swell)
    if (u > 4.6f && u < 11.6f) {
        const float d = (u - 8.0f) / 1.35f;
        const float g = std::exp(-d * d);
        lat += 0.38f * lat_scale * g;
        y += vert_span * 0.42f * g;
        env = std::max(env, 0.50f * g);
    }
    return {lat, std::clamp(y, 0.005f, ceiling_m), std::clamp(env, 0.0f, 1.0f)};
}

float ripple_envelope(float dist_m, double anim_time_s, float wavelength_m, float phase_offset_rad) {
    constexpr float kRippleSpeedMps = 16.0f;
    const float phase = kTwoPi * (static_cast<float>(anim_time_s) * kRippleSpeedMps - dist_m) /
                            std::max(1.0f, wavelength_m) +
                        phase_offset_rad;
    const float s = 0.5f + 0.5f * std::sin(phase);
    return s * s;
}

bool shapes_compatible(const PosePiece& a, const PosePiece& b) {
    return a.shape == b.shape &&
           a.crossbar == b.crossbar &&
           a.tilted_rung == b.tilted_rung &&
           a.extruded_bar == b.extruded_bar;
}

void ensure_endpoints(PosePiece& p) {
    if (!p.use_endpoints) {
        p.start_lateral_m = p.lateral_m;
        p.end_lateral_m = p.lateral_m;
        p.start_lift_m = p.lift_m;
        p.end_lift_m = p.lift_m;
        p.use_endpoints = true;
    }
}

void scale_piece_geometry(PosePiece& p, float scale) {
    p.width_scale *= scale;
    p.thickness_m *= scale;
    if (p.crossbar) {
        p.lateral_m *= scale;
    } else if (p.tilted_rung) {
        const float mid_lat = 0.5f * (p.start_lateral_m + p.end_lateral_m);
        const float mid_lift = 0.5f * (p.start_lift_m + p.end_lift_m);
        p.start_lateral_m = lerp_f(mid_lat, p.start_lateral_m, scale);
        p.end_lateral_m = lerp_f(mid_lat, p.end_lateral_m, scale);
        p.start_lift_m = lerp_f(mid_lift, p.start_lift_m, scale);
        p.end_lift_m = lerp_f(mid_lift, p.end_lift_m, scale);
    } else if (!p.use_endpoints) {
        p.length_scale *= scale;
    }
}

float piece_center_lateral(const PosePiece& p) {
    if (p.crossbar) return 0.0f;
    if (p.use_endpoints || p.tilted_rung) return 0.5f * (p.start_lateral_m + p.end_lateral_m);
    return p.lateral_m;
}

float piece_center_lift(const PosePiece& p) {
    if (p.use_endpoints || p.tilted_rung) return 0.5f * (p.start_lift_m + p.end_lift_m);
    return p.lift_m;
}

PosePiece fade_unmatched(PosePiece piece, float weight) {
    if (!piece.active || weight <= kMinVisibleBrightness) return {};
    const float b = piece.brightness * weight;
    if (b <= kMinVisibleBrightness) return {};
    piece.brightness = b;
    scale_piece_geometry(piece, weight);
    piece.audio_glow_weight *= weight;
    piece.audio_lift_weight *= weight;
    piece.audio_width_weight *= weight;
    return piece;
}

void blend_slot(const PosePiece& a, const PosePiece& b, float t,
                PosePiece& out_primary, PosePiece& out_fade) {
    out_primary = {};
    out_fade = {};
    if (!a.active && !b.active) return;
    if (a.active && !b.active) {
        out_primary = fade_unmatched(a, 1.0f - t);
        return;
    }
    if (!a.active && b.active) {
        out_primary = fade_unmatched(b, t);
        return;
    }

    if (shapes_compatible(a, b)) {
        PosePiece pa = a;
        PosePiece pb = b;
        const bool endpoints = pa.use_endpoints || pb.use_endpoints;
        if (endpoints) {
            ensure_endpoints(pa);
            ensure_endpoints(pb);
        }
        PosePiece r = pa;
        r.active = true;
        r.lateral_m = lerp_f(pa.lateral_m, pb.lateral_m, t);
        r.start_lateral_m = lerp_f(pa.start_lateral_m, pb.start_lateral_m, t);
        r.end_lateral_m = lerp_f(pa.end_lateral_m, pb.end_lateral_m, t);
        r.lift_m = lerp_f(pa.lift_m, pb.lift_m, t);
        r.start_lift_m = lerp_f(pa.start_lift_m, pb.start_lift_m, t);
        r.end_lift_m = lerp_f(pa.end_lift_m, pb.end_lift_m, t);
        r.slide_m = lerp_f(pa.slide_m, pb.slide_m, t);
        r.width_scale = lerp_f(pa.width_scale, pb.width_scale, t);
        r.length_scale = lerp_f(pa.length_scale, pb.length_scale, t);
        r.roll_rad = lerp_f(pa.roll_rad, pb.roll_rad, t);
        r.pitch_rad = lerp_f(pa.pitch_rad, pb.pitch_rad, t);
        r.thickness_m = lerp_f(pa.thickness_m, pb.thickness_m, t);
        r.brightness = lerp_f(pa.brightness, pb.brightness, t);
        r.audio_glow_weight = lerp_f(pa.audio_glow_weight, pb.audio_glow_weight, t);
        r.audio_lift_weight = lerp_f(pa.audio_lift_weight, pb.audio_lift_weight, t);
        r.audio_width_weight = lerp_f(pa.audio_width_weight, pb.audio_width_weight, t);
        r.use_endpoints = endpoints;
        r.hinge_inner = (t < 0.5f) ? pa.hinge_inner : pb.hinge_inner;
        r.ground_tether = (t < 0.5f) ? pa.ground_tether : pb.ground_tether;
        if (pa.audio_distance_m >= 0.0f && pb.audio_distance_m >= 0.0f) {
            r.audio_distance_m = lerp_f(pa.audio_distance_m, pb.audio_distance_m, t);
        } else if (pa.audio_distance_m >= 0.0f && t < 0.5f) {
            r.audio_distance_m = pa.audio_distance_m;
        } else if (pb.audio_distance_m >= 0.0f && t >= 0.5f) {
            r.audio_distance_m = pb.audio_distance_m;
        } else {
            r.audio_distance_m = -1.0f;
        }
        r.condense_gate_lerp = lerp_f(pa.condense_gate_lerp, pb.condense_gate_lerp, t);
        r.condense_gate_steps = pa.condense_gate_steps != 0 ? pa.condense_gate_steps : pb.condense_gate_steps;
        if (r.brightness > kMinVisibleBrightness) out_primary = r;
        return;
    }

    // Incompatible silhouettes: interpolate shared location and crossfade with smooth geometry scaling.
    const float lat = lerp_f(piece_center_lateral(a), piece_center_lateral(b), t);
    const float lift = lerp_f(piece_center_lift(a), piece_center_lift(b), t);
    const float roll = lerp_f(a.roll_rad, b.roll_rad, t);
    const float pitch = lerp_f(a.pitch_rad, b.pitch_rad, t);
    const float slide = lerp_f(a.slide_m, b.slide_m, t);

    auto place_at = [&](PosePiece p, float w) -> PosePiece {
        if (w <= kMinVisibleBrightness) return {};
        p.brightness *= w;
        if (p.brightness <= kMinVisibleBrightness) return {};
        if (p.use_endpoints || p.tilted_rung) {
            const float cur_lat = 0.5f * (p.start_lateral_m + p.end_lateral_m);
            const float cur_lift = 0.5f * (p.start_lift_m + p.end_lift_m);
            const float dlat = lat - cur_lat;
            const float dlift = lift - cur_lift;
            p.start_lateral_m += dlat;
            p.end_lateral_m += dlat;
            p.start_lift_m = std::max(0.0f, p.start_lift_m + dlift);
            p.end_lift_m = std::max(0.0f, p.end_lift_m + dlift);
        } else if (p.crossbar) {
            p.lift_m = std::max(0.0f, lift);
        } else {
            p.lateral_m = lat;
            p.lift_m = std::max(0.0f, lift);
        }
        p.roll_rad = roll;
        p.pitch_rad = pitch;
        p.slide_m = slide;
        scale_piece_geometry(p, w);
        p.audio_glow_weight *= w;
        p.audio_lift_weight *= w;
        p.audio_width_weight *= w;
        return p;
    };

    PosePiece out_a = place_at(a, 1.0f - t);
    PosePiece out_b = place_at(b, t);
    if (out_a.active && out_b.active) {
        out_primary = out_a;
        out_fade = out_b;
    } else if (out_a.active) {
        out_primary = out_a;
    } else if (out_b.active) {
        out_primary = out_b;
    }
}

void split_center_to_wings(StationPose& pose) {
    if (!pose.center.active || pose.left.active || pose.right.active) return;
    if (pose.center.shape != SegmentShape::full) return;
    PosePiece left = pose.center;
    left.shape = SegmentShape::left_wing;
    PosePiece right = pose.center;
    right.shape = SegmentShape::right_wing;
    pose.left = left;
    pose.right = right;
    pose.center = {};
}

struct RoadFrame {
    float rx = 1.0f;
    float rz = 0.0f;
};

RoadFrame segment_right(const Segment& seg) {
    const float dx = seg.end.x - seg.start.x;
    const float dz = seg.end.z - seg.start.z;
    const float horiz = std::hypot(dx, dz);
    if (horiz < 1e-4f) return {1.0f, 0.0f};
    return {-dz / horiz, dx / horiz};
}

RoadFrame shared_right(const RoadFrame& a, const RoadFrame& b) {
    const float rx = a.rx + b.rx;
    const float rz = a.rz + b.rz;
    const float len = std::hypot(rx, rz);
    if (len < 1e-4f) return a;
    return {rx / len, rz / len};
}

Point outer_cell_boundary(const Segment& seg, float interval_m, bool end) {
    Point p = end ? seg.end : seg.start;
    const float dx = seg.end.x - seg.start.x;
    const float dy = seg.end.y - seg.start.y;
    const float dz = seg.end.z - seg.start.z;
    const float len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len > 1e-4f && len < interval_m) {
        const float pad = 0.5f * (interval_m - len) / len * (end ? 1.0f : -1.0f);
        p = {p.x + dx * pad, p.y + dy * pad, p.z + dz * pad};
    }
    return p;
}

void emit_one_piece(const PosePiece& piece,
                    std::span<const Segment> input_segments,
                    std::size_t seg_index,
                    float interval_m,
                    const CruiseTransformConfig& config,
                    std::vector<Segment>& out) {
    if (!piece.active || piece.brightness <= kMinVisibleBrightness) return;
    if (piece.width_scale <= 1e-4f) return;
    if (!piece.use_endpoints && !piece.crossbar && !piece.tilted_rung && piece.length_scale <= 1e-4f) return;

    const Segment& base = input_segments[seg_index];
    Segment seg = base;
    seg.shape = piece.shape;
    seg.roll_rad = piece.roll_rad;
    seg.pitch_rad = piece.pitch_rad;
    seg.thickness_m = std::max(0.0f, piece.thickness_m);
    seg.width_scale = std::max(0.0f, piece.width_scale);
    seg.length_scale = std::max(0.0f, piece.length_scale);
    seg.brightness = std::clamp(piece.brightness, 0.0f, 2.0f);
    seg.audio_glow_weight = std::max(0.0f, piece.audio_glow_weight);
    seg.audio_lift_weight = std::max(0.0f, piece.audio_lift_weight);
    seg.audio_width_weight = std::max(0.0f, piece.audio_width_weight);
    seg.hinge_inner = piece.hinge_inner;
    seg.extruded_bar = piece.extruded_bar;
    seg.ground_tether = piece.ground_tether;
    if (piece.audio_distance_m >= 0.0f) {
        seg.center_distance_m = piece.audio_distance_m;
    }

    const float ceiling = std::max(0.05f, config.lift_ceiling_m);

    if (piece.tilted_rung) {
        // 3D transverse rung connecting two arbitrary (lateral, lift) endpoints at station midpoint.
        const RoadFrame rf = segment_right(base);
        const Point mid = lerp_point(base.start, base.end, 0.5f);
        const float lift0 = std::clamp(piece.start_lift_m, 0.0f, ceiling);
        const float lift1 = std::clamp(piece.end_lift_m, 0.0f, ceiling);
        seg.start = {mid.x + rf.rx * piece.start_lateral_m, mid.y + lift0, mid.z + rf.rz * piece.start_lateral_m};
        seg.end = {mid.x + rf.rx * piece.end_lateral_m, mid.y + lift1, mid.z + rf.rz * piece.end_lateral_m};
        seg.start_lift_m = lift0;
        seg.end_lift_m = lift1;
        seg.extra_lift_m = 0.0f;
        seg.use_segment_length = true;
        seg.transverse = true;
        out.push_back(seg);
        return;
    }

    if (piece.crossbar) {
        const float half_span = std::abs(piece.lateral_m);
        if (half_span <= 1e-4f) return;
        const RoadFrame rf = segment_right(base);
        const Point mid = lerp_point(base.start, base.end, 0.5f);
        const float lift = std::clamp(piece.lift_m, 0.0f, ceiling);
        seg.start = {mid.x - rf.rx * half_span, mid.y + lift, mid.z - rf.rz * half_span};
        seg.end = {mid.x + rf.rx * half_span, mid.y + lift, mid.z + rf.rz * half_span};
        seg.start_lift_m = lift;
        seg.end_lift_m = lift;
        seg.extra_lift_m = 0.0f;
        seg.use_segment_length = true;
        seg.transverse = true;
        out.push_back(seg);
        return;
    }

    if (piece.use_endpoints) {
        // Compute exact shared cell boundaries with neighboring stations so adjacent
        // continuous pieces meet at identical 3D vertices without seams on slopes or curves.
        Point p0 = base.start;
        Point p1 = base.end;
        const bool has_lateral = piece.start_lateral_m != 0.0f || piece.end_lateral_m != 0.0f;
        const RoadFrame rf = has_lateral ? segment_right(base) : RoadFrame{};
        RoadFrame rf0 = rf;
        RoadFrame rf1 = rf;

        if (seg_index > 0) {
            const Segment& prev = input_segments[seg_index - 1];
            p0 = lerp_point(prev.end, base.start, 0.5f);
            if (has_lateral) rf0 = shared_right(segment_right(prev), rf);
        } else {
            p0 = outer_cell_boundary(base, interval_m, false);
        }

        if (seg_index + 1 < input_segments.size()) {
            const Segment& next = input_segments[seg_index + 1];
            p1 = lerp_point(base.end, next.start, 0.5f);
            if (has_lateral) rf1 = shared_right(rf, segment_right(next));
        } else {
            p1 = outer_cell_boundary(base, interval_m, true);
        }

        if (piece.slide_m > 0.0f) {
            // Move both cell boundaries by the same fractional road interval.
            // 以相同的道路网格比例移动尾迹的两个边界。
            Point p2;
            RoadFrame rf2 = rf1;
            if (seg_index + 2 < input_segments.size()) {
                const Segment& next = input_segments[seg_index + 1];
                const Segment& after = input_segments[seg_index + 2];
                p2 = lerp_point(next.end, after.start, 0.5f);
                if (has_lateral) {
                    rf2 = shared_right(segment_right(next), segment_right(after));
                }
            } else if (seg_index + 1 < input_segments.size()) {
                const Segment& next = input_segments[seg_index + 1];
                p2 = outer_cell_boundary(next, interval_m, true);
                if (has_lateral) rf2 = segment_right(next);
            } else {
                p2 = {2.0f * p1.x - p0.x, 2.0f * p1.y - p0.y, 2.0f * p1.z - p0.z};
            }
            const float t = piece.slide_m / interval_m;
            p0 = lerp_point(p0, p1, t);
            p1 = lerp_point(p1, p2, t);
            if (has_lateral) {
                rf0 = {lerp_f(rf0.rx, rf1.rx, t), lerp_f(rf0.rz, rf1.rz, t)};
                rf1 = {lerp_f(rf1.rx, rf2.rx, t), lerp_f(rf1.rz, rf2.rz, t)};
            }
            seg.center_distance_m += piece.slide_m;
        }

        const float lift0 = std::clamp(piece.start_lift_m, 0.0f, ceiling);
        const float lift1 = std::clamp(piece.end_lift_m, 0.0f, ceiling);
        seg.start = {p0.x + rf0.rx * piece.start_lateral_m, p0.y + lift0, p0.z + rf0.rz * piece.start_lateral_m};
        seg.end = {p1.x + rf1.rx * piece.end_lateral_m, p1.y + lift1, p1.z + rf1.rz * piece.end_lateral_m};
        seg.start_lift_m = lift0;
        seg.end_lift_m = lift1;
        seg.extra_lift_m = 0.0f;
        seg.use_segment_length = true;
        seg.transverse = true;
        out.push_back(seg);
        return;
    }

    // Discrete piece (chevron, wing half, marker, point).
    if (piece.condense_gate_lerp > 0.001f && piece.condense_gate_steps > 0) {
        const std::size_t gate_i = seg_index + piece.condense_gate_steps;
        if (gate_i < input_segments.size() &&
            input_segments[gate_i].band != SegmentBand::yellow &&
            input_segments[gate_i].band != SegmentBand::red) {
            seg.start = lerp_point(seg.start, input_segments[gate_i].start, piece.condense_gate_lerp);
            seg.end = lerp_point(seg.end, input_segments[gate_i].end, piece.condense_gate_lerp);
            seg.center_distance_m +=
                (input_segments[gate_i].center_distance_m - seg.center_distance_m) * piece.condense_gate_lerp;
        } else {
            const float dx = seg.end.x - seg.start.x;
            const float dy = seg.end.y - seg.start.y;
            const float dz = seg.end.z - seg.start.z;
            const float len = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (len > 1e-4f) {
                const float slide = static_cast<float>(piece.condense_gate_steps) * interval_m * piece.condense_gate_lerp;
                const float inv = slide / len;
                seg.start.x += dx * inv;
                seg.start.y += dy * inv;
                seg.start.z += dz * inv;
                seg.end.x += dx * inv;
                seg.end.y += dy * inv;
                seg.end.z += dz * inv;
                seg.center_distance_m += slide;
            }
        }
    } else if (piece.slide_m > 0.0f && seg_index + 1 < input_segments.size()) {
        // Interpolate neighboring road poses so a moving head follows bends across ownership changes.
        // 在相邻道路姿态之间插值，使移动的彗星头在切换所属网格时沿弯道平滑前进。
        const Segment& next = input_segments[seg_index + 1];
        const float t = piece.slide_m / interval_m;
        seg.start = lerp_point(base.start, next.start, t);
        seg.end = lerp_point(base.end, next.end, t);
        seg.center_distance_m += piece.slide_m;
    } else if (std::abs(piece.slide_m) > 1e-4f) {
        const float dx = seg.end.x - seg.start.x;
        const float dy = seg.end.y - seg.start.y;
        const float dz = seg.end.z - seg.start.z;
        const float len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (len > 1e-4f) {
            const float inv = piece.slide_m / len;
            seg.start.x += dx * inv;
            seg.start.y += dy * inv;
            seg.start.z += dz * inv;
            seg.end.x += dx * inv;
            seg.end.y += dy * inv;
            seg.end.z += dz * inv;
            seg.center_distance_m += piece.slide_m;
        }
    }

    if (std::abs(piece.lateral_m) > 1e-5f) {
        const RoadFrame rf = segment_right(base);
        const float ox = rf.rx * piece.lateral_m;
        const float oz = rf.rz * piece.lateral_m;
        seg.start.x += ox;
        seg.start.z += oz;
        seg.end.x += ox;
        seg.end.z += oz;
    }

    seg.extra_lift_m = std::clamp(seg.extra_lift_m + piece.lift_m, 0.0f, ceiling);
    seg.start_lift_m = seg.extra_lift_m;
    seg.end_lift_m = seg.extra_lift_m;
    out.push_back(seg);
}

} // namespace

StationPose normal_station_pose() {
    StationPose pose{};
    pose.center.active = true;
    pose.center.shape = SegmentShape::full;
    return pose;
}

StationPose evaluate_mode_pose(CruiseTransformMode mode,
                               const StationEvalContext& ctx,
                               const CruiseTransformConfig& config) {
    StationPose pose{};
    const float interval = std::max(0.1f, ctx.interval_m);
    const float station_m = static_cast<float>(ctx.world_idx) * interval;
    const float ceiling = std::max(0.05f, config.lift_ceiling_m);
    const float depth = std::clamp(config.stereo_depth_scale, 0.0f, 2.0f);
    const float angle_scale = std::min(depth, 1.5f);

    switch (mode) {
    case CruiseTransformMode::condense: {
        const std::int64_t stride = std::max(2, config.condense_stride);
        const std::int64_t mod = floor_mod(ctx.world_idx, stride);
        if (mod == 0) {
            pose.center.active = true;
            pose.center.shape = SegmentShape::full;
            pose.center.lift_m = std::min(config.condense_lift_m, ceiling);
            pose.center.pitch_rad = 10.0f * kDegToRad * angle_scale;
            pose.center.thickness_m = 0.065f * depth;
            pose.center.audio_glow_weight = 1.15f;
            pose.center.audio_lift_weight = 1.15f;
        } else if (ctx.entry_progress < 0.99f) {
            pose.center.active = true;
            pose.center.shape = SegmentShape::full;
            pose.center.lift_m = std::min(config.condense_lift_m, ceiling);
            pose.center.pitch_rad = 10.0f * kDegToRad * angle_scale;
            pose.center.thickness_m = 0.065f * depth;
            pose.center.condense_gate_lerp = 1.0f;
            pose.center.condense_gate_steps = static_cast<std::size_t>(stride - mod);
        }
        break;
    }

    case CruiseTransformMode::comet: {
        const float spacing = std::max(4.0f, config.comet_spacing_m);
        const float tail_len = std::clamp(config.comet_tail_m, 1.0f, spacing * 0.85f);
        const float speed = config.comet_speed_mps;
        const float head_lift = std::min(0.24f * depth + 0.03f, ceiling);
        const float tail_top = std::min(0.22f * depth + 0.025f, ceiling);
        // Distance behind the nearest comet arrowhead advancing at +speed relative to truck.
        const double travel = ctx.anim_time_s * speed - ctx.distance_m;
        const double behind = travel - std::floor(travel / spacing) * spacing;
        if (behind < interval) {
            pose.center.active = true;
            pose.center.shape = SegmentShape::full;
            pose.center.slide_m = static_cast<float>(behind);
            pose.center.lift_m = head_lift;
            pose.center.pitch_rad = 8.0f * kDegToRad * angle_scale;
            pose.center.thickness_m = 0.070f * depth;
            pose.center.width_scale = 1.10f;
            pose.center.brightness = 1.35f;
            pose.center.audio_glow_weight = 1.15f;
            pose.center.audio_lift_weight = 0.5f;
        } else if (behind < tail_len + interval) {
            // Keep complete tail cells at fixed distances behind the continuously moving head.
            // 让完整的尾迹网格与连续移动的彗星头保持固定距离。
            const double tail_offset = std::floor(behind / interval) * interval;
            if (tail_offset < tail_len) {
                const float span = std::max(0.5f, tail_len - interval);
                const float frac = static_cast<float>(tail_offset - interval) / span;
                const float half_cell = 0.5f * interval / span;
                pose.center.active = true;
                pose.center.shape = SegmentShape::stroke;
                pose.center.use_endpoints = true;
                pose.center.slide_m = static_cast<float>(behind - tail_offset);
                pose.center.width_scale = lerp_f(0.42f, 0.07f, frac);
                pose.center.thickness_m = lerp_f(0.11f, 0.025f, frac) * depth;
                pose.center.brightness = lerp_f(0.98f, 0.10f, frac);
                pose.center.start_lift_m = tail_top * std::clamp(1.0f - frac - half_cell, 0.0f, 1.0f);
                pose.center.end_lift_m = tail_top * std::clamp(1.0f - frac + half_cell, 0.0f, 1.0f);
                pose.center.audio_glow_weight = 1.35f * (1.0f - 0.35f * frac);
                pose.center.audio_lift_weight = 0.55f * (1.0f - frac);
                pose.center.audio_width_weight = 0.95f * (1.0f - 0.35f * frac);
            }
        }

        // Passing bass pulse draws a second short tapering 3D plasma tail behind its peak.
        const float pat = audio_pattern_scale(ctx.audio);
        if (ctx.audio && ctx.audio->spots && ctx.audio->spot_count > 0 && ctx.audio->intensity > 0.0f && pat > 0.0f) {
            const float audio_tail_len = std::max(2.0f, tail_len * 0.65f);
            float best_env = 0.0f;
            for (std::size_t s = 0; s < ctx.audio->spot_count; ++s) {
                const float spot_d = ctx.audio->spots[s].distance_m;
                const float delta = spot_d - ctx.distance_m; // > 0 when station is behind the pulse peak
                if (delta <= 0.0f || delta > audio_tail_len) continue;
                const float travelled = std::max(0.0f, spot_d - TraceWave::emitter_distance_m);
                const float falloff = ctx.audio->falloff_distance_m > 0.0f
                    ? std::exp(-travelled / ctx.audio->falloff_distance_m)
                    : 1.0f;
                const float taper = 1.0f - delta / audio_tail_len;
                const float env = ctx.audio->spots[s].strength * falloff * taper * taper * ctx.audio->intensity * pat;
                best_env = std::max(best_env, env);
            }
            if (best_env > 0.02f) {
                const float clamped = std::clamp(best_env, 0.0f, 1.0f);
                const float aux_lift = std::min((0.14f * audio_lift_scale(ctx.audio) + 0.06f * depth + 0.02f) * clamped, ceiling);
                pose.aux.active = true;
                pose.aux.shape = SegmentShape::stroke;
                pose.aux.use_endpoints = true;
                pose.aux.width_scale = 0.52f * std::sqrt(clamped);
                pose.aux.thickness_m = 0.10f * clamped * depth;
                pose.aux.brightness = 1.45f * clamped;
                pose.aux.start_lift_m = aux_lift;
                pose.aux.end_lift_m = aux_lift;
                pose.aux.audio_glow_weight = 1.25f;
                pose.aux.audio_lift_weight = 0.0f;
                pose.aux.audio_width_weight = 0.85f;
            }
        }
        break;
    }

    case CruiseTransformMode::morse: {
        // Repeating 1-unit dot, 1-unit gap, 3-unit dash, 1-unit gap -> 6-unit cycle
        // rendered as floating 3D extruded monolith light bars.
        const float unit = std::max(0.5f, config.morse_unit_m);
        const float cycle = 6.0f * unit;
        const float pos = floor_mod_f(station_m, cycle);
        const float hover = std::min(0.14f * depth, ceiling * 0.5f);
        const float bar_h = std::min(0.16f * depth, std::max(0.02f, ceiling - hover));
        if (pos < unit) {
            pose.center.active = true;
            pose.center.shape = SegmentShape::stroke;
            pose.center.use_endpoints = true;
            pose.center.extruded_bar = depth > 0.01f;
            pose.center.start_lift_m = hover;
            pose.center.end_lift_m = hover;
            pose.center.lift_m = hover;
            pose.center.width_scale = 0.36f;
            pose.center.thickness_m = bar_h;
            pose.center.brightness = 1.08f;
            // Light the entire dot as one unit when the bass pulse crosses its midpoint.
            pose.center.audio_distance_m = ctx.distance_m + (0.5f * unit - pos);
            pose.center.audio_glow_weight = 1.55f;
            pose.center.audio_lift_weight = 0.95f;
            pose.center.audio_width_weight = 0.95f;
        } else if (pos >= 2.0f * unit && pos < 5.0f * unit) {
            pose.center.active = true;
            pose.center.shape = SegmentShape::stroke;
            pose.center.use_endpoints = true;
            pose.center.extruded_bar = depth > 0.01f;
            pose.center.start_lift_m = hover;
            pose.center.end_lift_m = hover;
            pose.center.lift_m = hover;
            pose.center.width_scale = 0.36f;
            pose.center.thickness_m = bar_h;
            pose.center.brightness = 1.02f;
            // Light the entire dash as one unit when the bass pulse crosses its midpoint.
            pose.center.audio_distance_m = ctx.distance_m + (3.5f * unit - pos);
            pose.center.audio_glow_weight = 1.55f;
            pose.center.audio_lift_weight = 0.95f;
            pose.center.audio_width_weight = 0.95f;
        }
        break;
    }

    case CruiseTransformMode::constellation: {
        const std::int64_t stride = std::max<std::int64_t>(1, static_cast<std::int64_t>(std::lround(config.constellation_spacing_m / interval)));
        if (floor_mod(ctx.world_idx, stride) == 0) {
            const std::int64_t star_idx = floor_div(ctx.world_idx, stride);
            const std::uint64_t h = hash_index(star_idx);
            const float u_lat = static_cast<float>((h >> 40) & 0xFFFFFFu) / static_cast<float>(0xFFFFFFu);
            const float u_br = static_cast<float>((h >> 24) & 0xFFFFu) / static_cast<float>(0xFFFFu);
            const float u_alt = static_cast<float>((h >> 8) & 0xFFFFu) / static_cast<float>(0xFFFFu);
            const float max_alt = std::min(config.constellation_height_m * std::max(depth, 0.05f), ceiling);
            const float min_alt = std::min(0.16f * depth + 0.02f, max_alt);
            pose.center.active = true;
            pose.center.shape = SegmentShape::point;
            pose.center.lateral_m = (u_lat * 2.0f - 1.0f) * config.constellation_spread_m;
            pose.center.lift_m = std::clamp(lerp_f(min_alt, max_alt, u_alt), 0.02f, ceiling);
            pose.center.width_scale = 0.32f + 0.14f * u_br;
            pose.center.thickness_m = 0.22f * depth;
            pose.center.ground_tether = depth > 0.05f;
            pose.center.brightness = 0.90f + 0.30f * u_br;
            pose.center.audio_glow_weight = 1.75f;
            pose.center.audio_width_weight = 1.60f;
            pose.center.audio_lift_weight = 0.95f;
        }
        break;
    }

    case CruiseTransformMode::double_helix: {
        const float wavelength = std::max(8.0f, config.helix_wavelength_m);
        const float period = std::max(1.0f, config.helix_period_s);
        const float base_radius = config.helix_radius_m;
        const float vert_amp = std::min(config.helix_height_m * std::max(depth, 0.15f), 0.45f * ceiling);
        const float baseline = std::min(vert_amp + 0.08f, std::max(0.02f, ceiling - vert_amp));

        const float pat = audio_pattern_scale(ctx.audio);
        const float lscale = audio_lift_scale(ctx.audio);
        const float wave0 = sample_audio_intensity(ctx.audio, ctx.distance_m - 0.5f * interval);
        const float wave1 = sample_audio_intensity(ctx.audio, ctx.distance_m + 0.5f * interval);
        const float r0 = base_radius * (1.0f + 0.55f * pat * wave0);
        const float r1 = base_radius * (1.0f + 0.55f * pat * wave1);
        const float v0 = vert_amp * (1.0f + 0.45f * pat * wave0);
        const float v1 = vert_amp * (1.0f + 0.45f * pat * wave1);
        const float base0 = baseline + 0.10f * lscale * wave0;
        const float base1 = baseline + 0.10f * lscale * wave1;

        const float time_phase = static_cast<float>(ctx.anim_time_s) / period;
        const float phi0 = kTwoPi * (station_m / wavelength - time_phase);
        const float phi1 = kTwoPi * ((station_m + interval) / wavelength - time_phase);

        const float s0 = std::sin(phi0), c0 = std::cos(phi0);
        const float s1 = std::sin(phi1), c1 = std::cos(phi1);

        pose.left.active = true;
        pose.left.shape = SegmentShape::stroke;
        pose.left.use_endpoints = true;
        pose.left.start_lateral_m = r0 * s0;
        pose.left.end_lateral_m = r1 * s1;
        pose.left.lateral_m = 0.5f * (pose.left.start_lateral_m + pose.left.end_lateral_m);
        pose.left.start_lift_m = std::clamp(base0 + v0 * c0, 0.01f, ceiling);
        pose.left.end_lift_m = std::clamp(base1 + v1 * c1, 0.01f, ceiling);
        pose.left.lift_m = 0.5f * (pose.left.start_lift_m + pose.left.end_lift_m);
        pose.left.width_scale = 0.20f;
        pose.left.thickness_m = 0.12f * depth;
        pose.left.audio_glow_weight = 1.45f;
        pose.left.audio_lift_weight = 0.0f;
        pose.left.audio_width_weight = 0.90f;

        pose.right = pose.left;
        pose.right.start_lateral_m = -r0 * s0;
        pose.right.end_lateral_m = -r1 * s1;
        pose.right.lateral_m = -pose.left.lateral_m;
        pose.right.start_lift_m = std::clamp(base0 - v0 * c0, 0.01f, ceiling);
        pose.right.end_lift_m = std::clamp(base1 - v1 * c1, 0.01f, ceiling);
        pose.right.lift_m = 0.5f * (pose.right.start_lift_m + pose.right.end_lift_m);

        // Periodic 3D base-pair cross-rungs spanning both strands in 3D space.
        const std::int64_t rung_stride = std::max<std::int64_t>(2, static_cast<std::int64_t>(std::lround(4.0f / interval)));
        if (depth > 0.05f && floor_mod(ctx.world_idx, rung_stride) == 0) {
            pose.aux.active = true;
            pose.aux.shape = SegmentShape::stroke;
            pose.aux.tilted_rung = true;
            pose.aux.start_lateral_m = pose.left.lateral_m;
            pose.aux.end_lateral_m = pose.right.lateral_m;
            pose.aux.start_lift_m = pose.left.lift_m;
            pose.aux.end_lift_m = pose.right.lift_m;
            pose.aux.lateral_m = 0.0f;
            pose.aux.lift_m = 0.5f * (pose.left.lift_m + pose.right.lift_m);
            pose.aux.width_scale = 0.11f;
            pose.aux.thickness_m = 0.06f * depth;
            pose.aux.brightness = 0.72f;
            pose.aux.audio_glow_weight = 1.65f;
            pose.aux.audio_lift_weight = 0.0f;
            pose.aux.audio_width_weight = 0.90f;
        }
        break;
    }

    case CruiseTransformMode::unzip: {
        const bool even = floor_mod(ctx.world_idx, 2) == 0;
        pose.center.active = true;
        pose.center.shape = SegmentShape::full;
        pose.center.lateral_m = even ? -config.split_offset_m : config.split_offset_m;
        pose.center.lift_m = std::min(0.18f * depth, ceiling);
        pose.center.roll_rad = (even ? -26.0f : 26.0f) * kDegToRad * angle_scale;
        pose.center.pitch_rad = 6.0f * kDegToRad * angle_scale;
        pose.center.thickness_m = 0.065f * depth;
        pose.center.audio_glow_weight = 1.15f;
        pose.center.audio_width_weight = 1.15f;
        pose.center.audio_lift_weight = 0.50f;
        break;
    }

    case CruiseTransformMode::runway: {
        const std::int64_t stride = std::max<std::int64_t>(1, static_cast<std::int64_t>(std::lround(config.runway_spacing_m / interval)));
        if (floor_mod(ctx.world_idx, stride) == 0) {
            const float pat = audio_pattern_scale(ctx.audio);
            const float wave = sample_audio_intensity(ctx.audio, ctx.distance_m);
            const float sweep = 0.74f + 0.42f * (0.5f + 0.5f * std::sin(kTwoPi * (ctx.distance_m / 48.0f - static_cast<float>(ctx.anim_time_s) * 0.55f)));
            const float pylon_h = std::clamp(config.runway_height_m * std::max(depth, 0.20f), 0.10f, ceiling);
            pose.left.active = true;
            pose.left.shape = SegmentShape::pylon;
            pose.left.lateral_m = -config.split_offset_m;
            pose.left.lift_m = 0.0f;
            pose.left.roll_rad = -16.0f * kDegToRad * angle_scale;
            pose.left.pitch_rad = -12.0f * kDegToRad * angle_scale;
            pose.left.width_scale = 0.26f;
            pose.left.length_scale = 0.88f + 0.28f * std::clamp(wave * pat, 0.0f, 1.5f);
            pose.left.thickness_m = pylon_h;
            pose.left.brightness = sweep;
            pose.left.audio_glow_weight = 1.65f;
            pose.left.audio_lift_weight = 1.05f;
            pose.left.audio_width_weight = 1.15f;

            pose.right = pose.left;
            pose.right.lateral_m = config.split_offset_m;
            pose.right.roll_rad = 16.0f * kDegToRad * angle_scale;
        }
        break;
    }

    case CruiseTransformMode::maglev: {
        const float lscale = audio_lift_scale(ctx.audio);
        const float wave0 = sample_audio_intensity(ctx.audio, ctx.distance_m - 0.5f * interval);
        const float wave1 = sample_audio_intensity(ctx.audio, ctx.distance_m + 0.5f * interval);
        const float rail_base = std::min(0.14f * depth + 0.02f, ceiling * 0.65f);
        const float lift0 = std::clamp(rail_base + 0.18f * lscale * wave0, 0.01f, ceiling);
        const float lift1 = std::clamp(rail_base + 0.18f * lscale * wave1, 0.01f, ceiling);
        const float rail_h = std::min(0.22f * depth, std::max(0.02f, ceiling - rail_base));

        pose.left.active = true;
        pose.left.shape = SegmentShape::stroke;
        pose.left.use_endpoints = true;
        pose.left.extruded_bar = depth > 0.01f;
        pose.left.start_lateral_m = -config.split_offset_m;
        pose.left.end_lateral_m = -config.split_offset_m;
        pose.left.lateral_m = -config.split_offset_m;
        pose.left.start_lift_m = lift0;
        pose.left.end_lift_m = lift1;
        pose.left.lift_m = 0.5f * (lift0 + lift1);
        pose.left.roll_rad = -14.0f * kDegToRad * angle_scale;
        pose.left.width_scale = 0.18f;
        pose.left.thickness_m = rail_h;
        pose.left.audio_glow_weight = 1.35f;
        pose.left.audio_lift_weight = 0.65f;
        pose.left.audio_width_weight = 0.85f;

        pose.right = pose.left;
        pose.right.start_lateral_m = config.split_offset_m;
        pose.right.end_lateral_m = config.split_offset_m;
        pose.right.lateral_m = config.split_offset_m;
        pose.right.roll_rad = 14.0f * kDegToRad * angle_scale;

        const std::int64_t cb_stride = std::max<std::int64_t>(1, static_cast<std::int64_t>(std::lround(config.maglev_crossbar_m / interval)));
        if (floor_mod(ctx.world_idx, cb_stride) == 0) {
            const float cb_base = std::min(0.05f * depth + 0.015f, ceiling * 0.5f);
            pose.aux.active = true;
            pose.aux.shape = SegmentShape::stroke;
            pose.aux.crossbar = true;
            pose.aux.extruded_bar = depth > 0.01f;
            pose.aux.lateral_m = config.split_offset_m;
            pose.aux.lift_m = std::clamp(cb_base + 0.14f * lscale * 0.5f * (wave0 + wave1), 0.01f, ceiling);
            pose.aux.width_scale = 0.16f;
            pose.aux.thickness_m = std::min(0.10f * depth, ceiling * 0.4f);
            pose.aux.brightness = 0.88f;
            pose.aux.audio_glow_weight = 1.85f;
            pose.aux.audio_lift_weight = 0.50f;
            pose.aux.audio_width_weight = 1.20f;
        }
        break;
    }

    case CruiseTransformMode::split_wing: {
        const float roll = config.wing_roll_deg * kDegToRad;
        pose.left.active = true;
        pose.left.shape = SegmentShape::left_wing;
        pose.left.lateral_m = -config.split_offset_m;
        pose.left.lift_m = std::min(0.16f * depth, ceiling);
        pose.left.roll_rad = -roll;
        pose.left.thickness_m = 0.075f * depth;
        pose.left.audio_glow_weight = 1.0f;
        pose.left.audio_lift_weight = 1.0f;

        pose.right.active = true;
        pose.right.shape = SegmentShape::right_wing;
        pose.right.lateral_m = config.split_offset_m;
        pose.right.lift_m = std::min(0.16f * depth, ceiling);
        pose.right.roll_rad = roll;
        pose.right.thickness_m = 0.075f * depth;
        pose.right.audio_glow_weight = 1.0f;
        pose.right.audio_lift_weight = 1.0f;
        break;
    }

    case CruiseTransformMode::origami: {
        const float period = std::max(1.0f, config.origami_period_s);
        const float wavelength = std::max(8.0f, config.origami_wavelength_m);
        const float max_deg = std::clamp(config.origami_max_deg, 10.0f, 88.0f);
        const float min_deg = std::min(8.0f, max_deg);
        const float max_lift = std::min(config.origami_lift_m, ceiling);
        const float phase = kTwoPi * (static_cast<float>(ctx.anim_time_s) / period - ctx.distance_m / wavelength);
        const float raw = 0.5f - 0.5f * std::cos(phase);
        const float eased = raw * raw * (3.0f - 2.0f * raw);
        const float wave = sample_audio_intensity(ctx.audio, ctx.distance_m);
        const float fold = std::clamp(eased + 0.25f * wave, 0.0f, 1.0f);
        const float angle_rad = lerp_f(min_deg, max_deg, fold) * kDegToRad;
        // Keep inner fold crease tightly joined so left/right wings pivot as a true 3D V-wing.
        const float flare_m = 0.04f * fold;

        pose.left.active = true;
        pose.left.shape = SegmentShape::left_wing;
        pose.left.lateral_m = -flare_m;
        pose.left.roll_rad = -angle_rad;
        pose.left.lift_m = std::clamp(0.03f + max_lift * fold, 0.01f, ceiling);
        pose.left.width_scale = 1.0f + 0.14f * fold;
        pose.left.thickness_m = (0.055f + 0.035f * fold) * depth;
        pose.left.brightness = 0.72f + 0.80f * fold;
        pose.left.hinge_inner = true;
        pose.left.audio_glow_weight = 1.05f;
        pose.left.audio_lift_weight = 0.35f;

        pose.right = pose.left;
        pose.right.shape = SegmentShape::right_wing;
        pose.right.lateral_m = flare_m;
        pose.right.roll_rad = angle_rad;
        break;
    }

    case CruiseTransformMode::breathing: {
        const float period = std::max(1.0f, config.breathing_period_s);
        const float wavelength = std::max(8.0f, config.breathing_wavelength_m);
        const float lift_amp = std::min(config.breathing_lift_m, ceiling);
        const float phase = kTwoPi * (static_cast<float>(ctx.anim_time_s) / period - ctx.distance_m / wavelength);
        const float raw = 0.5f + 0.5f * std::sin(phase);
        const float breath = raw * raw * (3.0f - 2.0f * raw);
        const float signed_breath = 2.0f * breath - 1.0f;

        pose.center.active = true;
        pose.center.shape = SegmentShape::full;
        pose.center.width_scale = std::max(0.30f, 1.0f + config.breathing_amplitude * signed_breath);
        pose.center.length_scale = 1.0f + 0.40f * config.breathing_amplitude * signed_breath;
        pose.center.lift_m = std::clamp(0.03f + lift_amp * breath, 0.01f, ceiling);
        pose.center.pitch_rad = (2.0f + 13.0f * breath) * kDegToRad * angle_scale;
        pose.center.thickness_m = (0.045f + 0.050f * breath) * depth;
        pose.center.brightness = 0.52f + 0.96f * breath;
        pose.center.audio_glow_weight = 1.15f;
        pose.center.audio_width_weight = 0.45f;
        pose.center.audio_lift_weight = 0.35f;
        break;
    }

    case CruiseTransformMode::heartbeat: {
        const float spacing = std::max(8.0f, config.heartbeat_spacing_m);
        const float max_lat = std::max(0.0f, config.heartbeat_lateral_m);
        const float peak_h = std::min(config.heartbeat_height_m * std::max(depth, 0.15f), ceiling);
        constexpr float kBeatSpeedMps = 22.0f;
        const float travel = static_cast<float>(ctx.anim_time_s) * kBeatSpeedMps;
        const float d0 = ctx.distance_m - 0.5f * interval;
        const float d1 = ctx.distance_m + 0.5f * interval;
        const HeartbeatSample s0 = heartbeat_sample(travel - d0, spacing, max_lat, peak_h, ceiling);
        const HeartbeatSample s1 = heartbeat_sample(travel - d1, spacing, max_lat, peak_h, ceiling);
        const float peak_env = std::max(s0.pulse_env, s1.pulse_env);

        const float pat = audio_pattern_scale(ctx.audio);
        const float lscale = audio_lift_scale(ctx.audio);
        const float wave0 = sample_audio_intensity(ctx.audio, d0);
        const float wave1 = sample_audio_intensity(ctx.audio, d1);
        const float lat0 = s0.lateral_m * (1.0f + 0.45f * pat * wave0);
        const float lat1 = s1.lateral_m * (1.0f + 0.45f * pat * wave1);
        const float lift0 = std::clamp(s0.lift_m + 0.18f * lscale * wave0, 0.005f, ceiling);
        const float lift1 = std::clamp(s1.lift_m + 0.18f * lscale * wave1, 0.005f, ceiling);
        const float audio_env = std::clamp(0.5f * (wave0 + wave1) * pat, 0.0f, 1.0f);

        pose.center.active = true;
        pose.center.shape = SegmentShape::stroke;
        pose.center.use_endpoints = true;
        pose.center.start_lateral_m = lat0;
        pose.center.end_lateral_m = lat1;
        pose.center.lateral_m = 0.5f * (lat0 + lat1);
        pose.center.start_lift_m = lift0;
        pose.center.end_lift_m = lift1;
        pose.center.lift_m = 0.5f * (lift0 + lift1);
        pose.center.width_scale = 0.16f + 0.24f * peak_env;
        pose.center.thickness_m = (0.08f + 0.06f * peak_env) * depth;
        pose.center.brightness = 0.52f + 1.25f * peak_env;
        pose.center.audio_glow_weight = 1.15f + 0.65f * peak_env;
        pose.center.audio_lift_weight = 0.0f;
        pose.center.audio_width_weight = 0.85f + 0.45f * peak_env;

        // Luminous 3D orb flare riding on the sharp vertical R-peak or strong bass impulse.
        const float flare_drive = std::max(peak_env, audio_env);
        if (flare_drive > 0.45f) {
            const float flare = std::clamp((flare_drive - 0.45f) / 0.55f, 0.0f, 1.0f);
            pose.aux.active = true;
            pose.aux.shape = SegmentShape::point;
            pose.aux.lateral_m = pose.center.lateral_m;
            pose.aux.lift_m = pose.center.lift_m;
            pose.aux.width_scale = 0.60f * std::sqrt(flare);
            pose.aux.thickness_m = 0.24f * depth;
            pose.aux.brightness = 1.65f * flare;
            pose.aux.audio_glow_weight = 1.75f;
            pose.aux.audio_lift_weight = 0.0f;
            pose.aux.audio_width_weight = 1.35f;
        }
        break;
    }

    case CruiseTransformMode::ripple: {
        const float wavelength = std::max(4.0f, config.ripple_wavelength_m);
        const float height = std::min(config.ripple_height_m * std::max(depth, 0.15f), ceiling);
        const float spread = std::max(0.10f, config.ripple_spread_m);
        const float d0 = ctx.distance_m - 0.5f * interval;
        const float d1 = ctx.distance_m + 0.5f * interval;

        const float pat = audio_pattern_scale(ctx.audio);
        const float lscale = audio_lift_scale(ctx.audio);
        const float wave0 = sample_audio_intensity(ctx.audio, d0);
        const float wave1 = sample_audio_intensity(ctx.audio, d1);

        // Primary centerline 3D cylindrical wave crest.
        const float e0 = ripple_envelope(d0, ctx.anim_time_s, wavelength, 0.0f);
        const float e1 = ripple_envelope(d1, ctx.anim_time_s, wavelength, 0.0f);
        const float y0 = std::clamp(0.025f + height * e0 + 0.18f * lscale * wave0, 0.01f, ceiling);
        const float y1 = std::clamp(0.025f + height * e1 + 0.18f * lscale * wave1, 0.01f, ceiling);
        const float crest_env = 0.5f * (e0 + e1);

        pose.center.active = true;
        pose.center.shape = SegmentShape::stroke;
        pose.center.use_endpoints = true;
        pose.center.start_lift_m = y0;
        pose.center.end_lift_m = y1;
        pose.center.lift_m = 0.5f * (y0 + y1);
        pose.center.width_scale = 0.18f + 0.30f * crest_env;
        pose.center.thickness_m = (0.09f + 0.07f * crest_env) * depth;
        pose.center.brightness = 0.46f + 1.12f * crest_env;
        pose.center.audio_glow_weight = 1.50f;
        pose.center.audio_lift_weight = 0.0f;
        pose.center.audio_width_weight = 1.05f;

        // Paired outer wake strands expanding and banking outward behind each crest.
        constexpr float kWakePhaseLagRad = -0.44f * kPi;
        const float w0 = ripple_envelope(d0, ctx.anim_time_s, wavelength, kWakePhaseLagRad);
        const float w1 = ripple_envelope(d1, ctx.anim_time_s, wavelength, kWakePhaseLagRad);
        const float wake_env = 0.5f * (w0 + w1);
        const float lat0 = lerp_f(0.22f * spread, spread, w0) + 0.35f * spread * pat * wave0;
        const float lat1 = lerp_f(0.22f * spread, spread, w1) + 0.35f * spread * pat * wave1;
        const float wy0 = std::clamp(0.015f + 0.64f * height * w0 + 0.13f * lscale * wave0, 0.01f, ceiling);
        const float wy1 = std::clamp(0.015f + 0.64f * height * w1 + 0.13f * lscale * wave1, 0.01f, ceiling);
        const float bank = (10.0f + 24.0f * wake_env) * kDegToRad * angle_scale;

        pose.left.active = true;
        pose.left.shape = SegmentShape::stroke;
        pose.left.use_endpoints = true;
        pose.left.start_lateral_m = -lat0;
        pose.left.end_lateral_m = -lat1;
        pose.left.lateral_m = -0.5f * (lat0 + lat1);
        pose.left.start_lift_m = wy0;
        pose.left.end_lift_m = wy1;
        pose.left.lift_m = 0.5f * (wy0 + wy1);
        pose.left.roll_rad = -bank;
        pose.left.width_scale = 0.12f + 0.18f * wake_env;
        pose.left.thickness_m = (0.06f + 0.05f * wake_env) * depth;
        pose.left.brightness = 0.28f + 1.05f * wake_env;
        pose.left.audio_glow_weight = 1.40f;
        pose.left.audio_lift_weight = 0.0f;
        pose.left.audio_width_weight = 0.95f;

        pose.right = pose.left;
        pose.right.start_lateral_m = lat0;
        pose.right.end_lateral_m = lat1;
        pose.right.lateral_m = 0.5f * (lat0 + lat1);
        pose.right.roll_rad = bank;
        break;
    }
    }

    return pose;
}

StationPose blend_station_pose(const StationPose& from, const StationPose& to, float progress) {
    const float t = std::clamp(progress, 0.0f, 1.0f);
    if (t <= 0.0001f) return from;
    if (t >= 0.9999f) return to;

    StationPose a = from;
    StationPose b = to;

    // Split a full arrow into its existing two halves when moving to/from paired shapes.
    const bool a_paired = (a.left.active || a.right.active) && !a.center.active;
    const bool b_paired = (b.left.active || b.right.active) && !b.center.active;
    if (b_paired && a.center.active && a.center.shape == SegmentShape::full) {
        split_center_to_wings(a);
    } else if (a_paired && b.center.active && b.center.shape == SegmentShape::full) {
        split_center_to_wings(b);
    }

    StationPose out{};
    blend_slot(a.center, b.center, t, out.center, out.fade_center);
    blend_slot(a.left, b.left, t, out.left, out.fade_left);
    blend_slot(a.right, b.right, t, out.right, out.fade_right);
    blend_slot(a.aux, b.aux, t, out.aux, out.fade_aux);
    return out;
}

void emit_station_pose(const StationPose& pose,
                       std::span<const Segment> input_segments,
                       std::size_t seg_index,
                       float interval_m,
                       const CruiseTransformConfig& config,
                       std::vector<Segment>& out) {
    emit_one_piece(pose.center, input_segments, seg_index, interval_m, config, out);
    emit_one_piece(pose.fade_center, input_segments, seg_index, interval_m, config, out);
    emit_one_piece(pose.left, input_segments, seg_index, interval_m, config, out);
    emit_one_piece(pose.fade_left, input_segments, seg_index, interval_m, config, out);
    emit_one_piece(pose.right, input_segments, seg_index, interval_m, config, out);
    emit_one_piece(pose.fade_right, input_segments, seg_index, interval_m, config, out);
    emit_one_piece(pose.aux, input_segments, seg_index, interval_m, config, out);
    emit_one_piece(pose.fade_aux, input_segments, seg_index, interval_m, config, out);
}

} // namespace satnav
