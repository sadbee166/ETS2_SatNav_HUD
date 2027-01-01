#include "hud/dx11_driving_line_renderer.hpp"

#include <d3dcompiler.h>
#include <d3d11_1.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "hud/windscreen_math.hpp"

namespace hud {
namespace {

constexpr float kSectorSize = 512.0f;

struct alignas(16) DrivingLineConstants {
    float view[12];
    float sector_origin[4];
    float camera_local_pos[4];
    float arrow_length_m;
    float road_offset_m;
    float world_luminance;
    std::uint32_t wave_spot_count;
    float audio_pulse_length_m;
    float audio_falloff_distance_m;
    float audio_intensity;
    float audio_glow_intensity;
    float audio_lift_intensity;
    float audio_thread_intensity;
    float lift_ceiling_m;
    float audio_cruise_pattern_intensity;
    float stereo_depth_scale;
    float ground_reflection;
    float near_taper_m;
    float altitude_color_shift;
    float audio_3d_intensity;
    float normal_arrow_3d;
    float pad0;
    float pad1;
    float wave_spots[satnav::TraceWave::max_active_spots][4];
};

constexpr const char* kDrivingLineShaderSource = R"(
struct Instance {
    float3 start;
    float center_distance_m;
    float3 end;
    float roll_rad;
    float extra_lift_m;
    float drift_offset_m;
    float intensity;
    float width_scale;
    float length_scale;
    float audio_glow_weight;
    float audio_lift_weight;
    float audio_width_weight;
    float pitch_rad;
    float thickness_m;
    float start_lift_m;
    float end_lift_m;
    uint band;
    uint shape;
    uint kind;
    uint flags;
};

// The game keeps the original b0 (including any D3D11.1 binding range).
cbuffer NativeWorld : register(b0) {
    float4 native_view[4];
    float4 native_clip[4];
};
cbuffer DrivingLineParams : register(b1) {
    float4 view_rows[3];
    float4 sector_origin;
    float4 camera_local_pos;
    float arrow_length_m;
    float road_offset_m;
    float world_luminance;
    uint wave_spot_count;
    float audio_pulse_length_m;
    float audio_falloff_distance_m;
    float audio_intensity;
    float audio_glow_intensity;
    float audio_lift_intensity;
    float audio_thread_intensity;
    float lift_ceiling_m;
    float audio_cruise_pattern_intensity;
    float stereo_depth_scale;
    float ground_reflection;
    float near_taper_m;
    float altitude_color_shift;
    float audio_3d_intensity;
    float normal_arrow_3d;
    float pad0;
    float pad1;
    float4 wave_spots[32];
};
StructuredBuffer<Instance> g_instances : register(t0);

struct PSIn {
    float4 pos : SV_POSITION;
    float2 uv  : TEXCOORD0;
    float3 normal_ws : TEXCOORD1;
    float3 world_local : TEXCOORD2;
    float altitude_m : TEXCOORD3;
    float refl_fade : TEXCOORD4;
    nointerpolation uint band  : TEXCOORD5;
    nointerpolation uint shape : TEXCOORD6;
    nointerpolation uint kind  : TEXCOORD7;
    nointerpolation uint subkind : TEXCOORD8;
    nointerpolation float wave_intensity : TEXCOORD9;
    nointerpolation float extra_intensity : TEXCOORD10;
    nointerpolation float audio_glow_w : TEXCOORD11;
    nointerpolation uint flags : TEXCOORD12;
};

PSIn degenerate_vertex() {
    PSIn o;
    o.pos = float4(0.0, 0.0, 0.0, 0.0);
    o.uv = float2(0.0, 0.0);
    o.normal_ws = float3(0.0, 1.0, 0.0);
    o.world_local = float3(0.0, 0.0, 0.0);
    o.altitude_m = 0.0;
    o.refl_fade = 0.0;
    o.band = 0u; o.shape = 0u; o.kind = 0u; o.subkind = 0u;
    o.wave_intensity = 0.0; o.extra_intensity = 0.0;
    o.audio_glow_w = 0.0; o.flags = 0u;
    return o;
}

float4 project_local(float3 world_pos) {
    float4 p4 = float4(world_pos, 1.0);
    float3 v = float3(dot(view_rows[0], p4), dot(view_rows[1], p4), dot(view_rows[2], p4));
    // P = native_clip * inverse(native_view). Cancel the model basis while
    // retaining the game's actual projection, reversed Z and temporal jitter.
    float3 a = native_view[0].xyz;
    float3 b = native_view[1].xyz;
    float3 c = native_view[2].xyz;
    float3 x = cross(b, c);
    float3 y = cross(c, a);
    float3 z = cross(a, b);
    float inv_det = rcp(dot(a, x));
    float p00 = dot(native_clip[0].xyz, x) * inv_det;
    float p02 = dot(native_clip[0].xyz, z) * inv_det;
    float p11 = dot(native_clip[1].xyz, y) * inv_det;
    float p12 = dot(native_clip[1].xyz, z) * inv_det;
    float p22 = dot(native_clip[2].xyz, z) * inv_det;
    float p23 = native_clip[2].w - p22 * native_view[2].w;
    return float4(p00 * v.x + p02 * v.z, p11 * v.y + p12 * v.z,
                  p22 * v.z + p23, -v.z);
}

float compute_height_taper(float dist_m) {
    if (near_taper_m <= 0.5) return 1.0;
    float t = smoothstep(near_taper_m * 0.25, near_taper_m, dist_m);
    return lerp(0.22, 1.0, t);
}

float sample_wave(float dist_ahead) {
    if (wave_spot_count == 0u || audio_intensity <= 0.0) return 0.0;
    float sigma = max(audio_pulse_length_m, 0.5) * 0.4246609;
    float cutoff = sigma * 3.0;
    float peak = 0.0;
    [loop]
    for (uint i = 0u; i < wave_spot_count; ++i) {
        float spot_dist = wave_spots[i].x;
        float spot_str = wave_spots[i].y;
        float delta = dist_ahead - spot_dist;
        if (abs(delta) > cutoff) continue;
        float n = delta / sigma;
        float spatial = exp(-0.5 * n * n);
        float travelled = max(0.0, spot_dist - 10.0);
        float falloff = audio_falloff_distance_m > 0.0
            ? exp(-travelled / audio_falloff_distance_m)
            : 1.0;
        peak = max(peak, spot_str * spatial * falloff);
    }
    float val = saturate(peak * audio_intensity);
    return val < 0.001 ? 0.0 : val;
}

PSIn vs_main(uint vid : SV_VertexID, uint iid : SV_InstanceID) {
    Instance inst = g_instances[iid];

    float3 seg = inst.end - inst.start;
    float seg_len = length(seg);
    if (seg_len < 1e-4) return degenerate_vertex();

    uint q = vid / 6u;
    uint corner = vid % 6u;
    static const float2 quad_uv[6] = {
        float2(0.0, 0.0), float2(1.0, 0.0), float2(0.0, 1.0),
        float2(0.0, 1.0), float2(1.0, 0.0), float2(1.0, 1.0)
    };
    float2 uv = quad_uv[corner];

    float wave = sample_wave(inst.center_distance_m);
    float3 world_up = float3(0.0, 1.0, 0.0);
    float3 fwd = seg / seg_len;
    float3 right = cross(fwd, world_up);
    float right_len = length(right);
    right = right_len > 1e-4 ? (right / right_len) : float3(1.0, 0.0, 0.0);
    float3 up = normalize(cross(right, fwd));

    float3 fwd_flat = fwd;
    float3 right_flat = right;
    float3 cam_pos = camera_local_pos.xyz;
    float taper_c = compute_height_taper(inst.center_distance_m);
    float max_lift = max(lift_ceiling_m, 0.05);

    float3 world_pos = float3(0.0, 0.0, 0.0);
    float3 normal_ws = up;
    float altitude_m = 0.0;
    float refl_fade = 0.0;
    uint subkind = 0u;

    // 1. Feathered amber drift glow (single road-parallel quad).
    if (inst.kind == 1u) {
        if (q > 0u) return degenerate_vertex();
        float3 center = 0.5 * (inst.start + inst.end);
        float horiz = length(float2(seg.x, seg.z));
        if (horiz > 1e-4) {
            center.x += -seg.z / horiz * inst.drift_offset_m;
            center.z +=  seg.x / horiz * inst.drift_offset_m;
        }
        center.y += road_offset_m - 0.02;
        float half_w = 0.65;
        float half_l = max(arrow_length_m, 0.45) * 0.5;
        float sx = (uv.x * 2.0 - 1.0) * half_w;
        float sz = (1.0 - uv.y * 2.0) * half_l;
        world_pos = center + right * sx + fwd * sz - sector_origin.xyz;
        normal_ws = up;
    }
    // 2. Hairline center thread (single road-parallel quad).
    else if (inst.shape == 3u) {
        if (q > 0u) return degenerate_vertex();
        float3 center = 0.5 * (inst.start + inst.end);
        center.y += road_offset_m - 0.01;
        float sx = (uv.x * 2.0 - 1.0) * 0.05;
        float sz = (1.0 - uv.y * 2.0) * (seg_len * 0.52);
        world_pos = center + right * sx + fwd * sz - sector_origin.xyz;
        normal_ws = up;
    }
    // 3. 3D Luminous Stroke: Cylindrical Neon Tube OR 5-Face Extruded Monolith Bar.
    else if (inst.shape == 5u) {
        bool extruded = (inst.flags & 4u) != 0u;
        bool use_seg_len = (inst.flags & 2u) != 0u;
        bool transverse = (inst.flags & 16u) != 0u;
        if (!extruded && q > 1u) return degenerate_vertex();

        float pattern_scale = max(audio_cruise_pattern_intensity, 0.0);
        float width_pulse = saturate(wave * audio_glow_intensity * inst.audio_width_weight * pattern_scale);
        float audio_vol = saturate(wave * max(audio_3d_intensity, 0.0) * max(inst.audio_lift_weight, 0.35) * pattern_scale);
        float half_w = 0.55 * max(inst.width_scale, 0.0) * (1.0 + 0.95 * width_pulse + 0.30 * audio_vol);
        if (half_w < 1e-4) return degenerate_vertex();

        // Exact road-plane endpoints & near-tapered 3D elevated endpoints.
        float3 start_road = inst.start - float3(0.0, inst.start_lift_m, 0.0);
        float3 end_road   = inst.end   - float3(0.0, inst.end_lift_m, 0.0);
        float half_span = (use_seg_len ? (seg_len * 0.5) : (max(arrow_length_m, 0.45) * 0.5 * max(inst.length_scale, 0.02)));
        float taper0 = transverse ? taper_c : compute_height_taper(inst.center_distance_m - half_span);
        float taper1 = transverse ? taper_c : compute_height_taper(inst.center_distance_m + half_span);
        float audio_lift = 0.14 * wave * audio_lift_intensity * inst.audio_lift_weight * pattern_scale * taper_c;
        float lift0 = min(max(inst.start_lift_m * taper0 + audio_lift, 0.0), max_lift);
        float lift1 = min(max(inst.end_lift_m * taper1 + audio_lift, 0.0), max_lift);
        float3 p0 = start_road + float3(0.0, road_offset_m + lift0, 0.0);
        float3 p1 = end_road   + float3(0.0, road_offset_m + lift1, 0.0);

        if (!use_seg_len) {
            float3 mid = 0.5 * (p0 + p1);
            float3 dir = normalize(p1 - p0);
            p0 = mid - dir * half_span;
            p1 = mid + dir * half_span;
        }

        float3 seg3d = p1 - p0;
        float seg3d_len = length(seg3d);
        if (seg3d_len < 1e-4) return degenerate_vertex();
        float3 dir3d = seg3d / seg3d_len;
        float3 r3d = cross(dir3d, world_up);
        float r3d_len = length(r3d);
        r3d = r3d_len > 1e-4 ? (r3d / r3d_len) : right_flat;
        float3 u3d = normalize(cross(r3d, dir3d));
        if (abs(inst.roll_rad) > 1e-5) {
            float cr = cos(inst.roll_rad);
            float sr = sin(inst.roll_rad);
            float3 rn = r3d * cr + u3d * sr;
            float3 un = -r3d * sr + u3d * cr;
            r3d = rn;
            u3d = un;
        }

        if (!extruded) {
            // Cylindrical 3D neon tube (q=0) + road-plane reflection strip (q=1).
            if (q == 0u) {
                float3 mid_local = 0.5 * (p0 + p1) - sector_origin.xyz;
                float3 view_dir = normalize(cam_pos - mid_local);
                float3 side = cross(view_dir, dir3d);
                float side_len = length(side);
                side = side_len > 1e-4 ? (side / side_len) : r3d;
                float radius = half_w * 0.72;
                // Slight overlap (2cm) prevents tiny miter notches on sharp vertical spikes.
                float3 a_pt = p0 - dir3d * (use_seg_len ? 0.025 : 0.0);
                float3 b_pt = p1 + dir3d * (use_seg_len ? 0.025 : 0.0);
                float3 spine = lerp(b_pt, a_pt, uv.y);
                float sx = (uv.x * 2.0 - 1.0) * radius;
                world_pos = spine + side * sx - sector_origin.xyz;
                normal_ws = normalize(cross(dir3d, side));
                altitude_m = lerp(lift1, lift0, uv.y);
                subkind = 3u;
            } else {
                // Road-plane holographic reflection strip.
                if (ground_reflection <= 0.001) return degenerate_vertex();
                float avg_lift = 0.5 * (lift0 + lift1);
                float fade = ground_reflection * exp(-avg_lift * 1.35);
                if (fade < 0.01) return degenerate_vertex();
                float3 r0 = start_road + float3(0.0, road_offset_m - 0.015, 0.0);
                float3 r1 = end_road   + float3(0.0, road_offset_m - 0.015, 0.0);
                float3 rseg = r1 - r0;
                float rlen = length(rseg);
                if (rlen < 1e-4) return degenerate_vertex();
                float3 rdir = rseg / rlen;
                float3 rside = cross(rdir, world_up);
                float rslen = length(rside);
                rside = rslen > 1e-4 ? (rside / rslen) : right_flat;
                float refl_w = half_w * (1.20 + avg_lift * 0.90);
                float3 spine = lerp(r1, r0, uv.y);
                world_pos = spine + rside * ((uv.x * 2.0 - 1.0) * refl_w) - sector_origin.xyz;
                normal_ws = world_up;
                altitude_m = 0.0;
                refl_fade = fade;
                subkind = 2u;
            }
        } else {
            // 3D Extruded Prism Monolith / Maglev Rail Beam (q=0 top, q=1 left, q=2 right, q=3 cap, q=4 reflection).
            float bar_h = max(inst.thickness_m, 0.0) * taper_c * (1.0 + 0.75 * audio_vol);
            bar_h = min(bar_h, max(max_lift - min(lift0, lift1), 0.0));
            if (q == 0u) {
                float3 fc = 0.5 * (p0 + p1) + u3d * bar_h - sector_origin.xyz;
                if (dot(u3d, cam_pos - fc) <= 0.0) return degenerate_vertex();
                float3 spine = lerp(p1, p0, uv.y) + u3d * bar_h;
                world_pos = spine + r3d * ((uv.x * 2.0 - 1.0) * half_w) - sector_origin.xyz;
                normal_ws = u3d;
                altitude_m = lerp(lift1, lift0, uv.y) + bar_h;
                subkind = 4u;
            } else if (q == 1u || q == 2u) {
                if (bar_h < 1e-4) return degenerate_vertex();
                float side_sign = (q == 1u) ? -1.0 : 1.0;
                float3 wall_n = r3d * side_sign;
                float3 fc = 0.5 * (p0 + p1) + r3d * (side_sign * half_w) + u3d * (0.5 * bar_h) - sector_origin.xyz;
                if (dot(wall_n, cam_pos - fc) <= 0.0) return degenerate_vertex();
                // uv.x runs along bar length, uv.y: 0 = top edge, 1 = bottom edge.
                float3 spine = lerp(p1, p0, uv.x) + r3d * (side_sign * half_w);
                float h_off = (1.0 - uv.y) * bar_h;
                world_pos = spine + u3d * h_off - sector_origin.xyz;
                normal_ws = wall_n;
                altitude_m = lerp(lift1, lift0, uv.x) + h_off;
                subkind = 5u;
            } else if (q == 3u) {
                // Skip internal end caps on continuous beams to prevent transverse seams.
                if (use_seg_len || bar_h < 1e-4) return degenerate_vertex();
                float3 mid_local = 0.5 * (p0 + p1) - sector_origin.xyz;
                float end_sign = dot(dir3d, cam_pos - mid_local) >= 0.0 ? 1.0 : -1.0;
                float3 end_pt = end_sign > 0.0 ? p1 : p0;
                float h_off = (1.0 - uv.y) * bar_h;
                world_pos = end_pt + r3d * ((uv.x * 2.0 - 1.0) * half_w) + u3d * h_off - sector_origin.xyz;
                normal_ws = dir3d * end_sign;
                altitude_m = (end_sign > 0.0 ? lift1 : lift0) + h_off;
                subkind = 5u;
            } else {
                if (ground_reflection <= 0.001) return degenerate_vertex();
                float avg_lift = 0.5 * (lift0 + lift1);
                float fade = ground_reflection * exp(-avg_lift * 1.25);
                if (fade < 0.01) return degenerate_vertex();
                float3 r0 = start_road + float3(0.0, road_offset_m - 0.015, 0.0);
                float3 r1 = end_road   + float3(0.0, road_offset_m - 0.015, 0.0);
                float refl_w = half_w * (1.25 + avg_lift * 0.85);
                float3 spine = lerp(r1, r0, uv.y);
                world_pos = spine + right_flat * ((uv.x * 2.0 - 1.0) * refl_w) - sector_origin.xyz;
                normal_ws = world_up;
                altitude_m = 0.0;
                refl_fade = fade;
                subkind = 2u;
            }
        }
    }
    // 4. 3D Volumetric Glowing Orb / Crystal (constellation, heartbeat peak flare).
    else if (inst.shape == 6u) {
        if (q > 2u) return degenerate_vertex();
        float pattern_scale = max(audio_cruise_pattern_intensity, 0.0);
        float width_pulse = saturate(wave * audio_glow_intensity * inst.audio_width_weight * pattern_scale);
        float audio_vol = saturate(wave * max(audio_3d_intensity, 0.0) * max(inst.audio_lift_weight, 0.35) * pattern_scale);
        float radius = 0.42 * max(inst.width_scale, 0.0) * (1.0 + 0.85 * width_pulse + 0.40 * audio_vol);
        if (radius < 1e-4) return degenerate_vertex();
        float extra = min((inst.extra_lift_m + 0.14 * wave * audio_lift_intensity * inst.audio_lift_weight * pattern_scale) * taper_c,
                          max_lift);
        float lift = max(extra, 0.0);
        float3 base_road = 0.5 * (inst.start + inst.end);
        float3 center_w = base_road + float3(0.0, road_offset_m + lift, 0.0);

        if (q == 0u) {
            // Camera-facing 3D sphere billboard.
            float3 view_dir = normalize(cam_pos - (center_w - sector_origin.xyz));
            float3 bb_right = cross(world_up, view_dir);
            float bbr_len = length(bb_right);
            bb_right = bbr_len > 1e-4 ? (bb_right / bbr_len) : float3(1.0, 0.0, 0.0);
            float3 bb_up = cross(view_dir, bb_right);
            float sx = (uv.x * 2.0 - 1.0) * radius;
            float sy = (1.0 - uv.y * 2.0) * radius;
            world_pos = center_w + bb_right * sx + bb_up * sy - sector_origin.xyz;
            normal_ws = view_dir;
            altitude_m = lift;
            subkind = 6u;
        } else if (q == 1u) {
            // Vertical holographic light tether anchoring orb to road surface.
            bool tether = (inst.flags & 8u) != 0u;
            if (!tether) return degenerate_vertex();
            float3 top_pt = center_w - float3(0.0, radius * 0.45, 0.0);
            float3 bot_pt = base_road + float3(0.0, road_offset_m, 0.0);
            float span = top_pt.y - bot_pt.y;
            if (span <= 0.01) return degenerate_vertex();
            float3 mid_local = 0.5 * (top_pt + bot_pt) - sector_origin.xyz;
            float3 view_dir = normalize(cam_pos - mid_local);
            float3 side = cross(view_dir, world_up);
            float slen = length(side);
            side = slen > 1e-4 ? (side / slen) : float3(1.0, 0.0, 0.0);
            float tether_hw = min(radius * 0.14, 0.018);
            float3 spine = lerp(top_pt, bot_pt, uv.y);
            world_pos = spine + side * ((uv.x * 2.0 - 1.0) * tether_hw) - sector_origin.xyz;
            normal_ws = view_dir;
            altitude_m = lerp(lift, 0.0, uv.y);
            refl_fade = smoothstep(0.01, 0.12, span);
            subkind = 7u;
        } else {
            // Ground-plane reflection pool directly underneath orb.
            if (ground_reflection <= 0.001) return degenerate_vertex();
            float fade = ground_reflection * exp(-lift * 1.15);
            if (fade < 0.01) return degenerate_vertex();
            float refl_r = radius * (1.20 + lift * 0.70);
            float3 rc = base_road + float3(0.0, road_offset_m - 0.015, 0.0);
            world_pos = rc + right_flat * ((uv.x * 2.0 - 1.0) * refl_r) +
                        fwd_flat * ((1.0 - uv.y * 2.0) * refl_r) - sector_origin.xyz;
            normal_ws = world_up;
            altitude_m = 0.0;
            refl_fade = fade;
            subkind = 2u;
        }
    }
    // 5. 3D Standing Holographic Pylon / Vertical Fin (runway).
    else if (inst.shape == 7u) {
        float pattern_scale = max(audio_cruise_pattern_intensity, 0.0);
        float width_pulse = saturate(wave * audio_glow_intensity * inst.audio_width_weight * pattern_scale);
        float audio_vol = saturate(wave * max(audio_3d_intensity, 0.0) * max(inst.audio_lift_weight, 0.35) * pattern_scale);

        // Apply roll (inward cant) and pitch (aerodynamic sweep).
        if (abs(inst.roll_rad) > 1e-5) {
            float cr = cos(inst.roll_rad);
            float sr = sin(inst.roll_rad);
            float3 rn = right * cr + up * sr;
            float3 un = -right * sr + up * cr;
            right = rn;
            up = un;
        }
        if (abs(inst.pitch_rad) > 1e-5) {
            float cp = cos(inst.pitch_rad);
            float sp = sin(inst.pitch_rad);
            float3 fn = fwd * cp + up * sp;
            float3 un = -fwd * sp + up * cp;
            fwd = fn;
            up = un;
        }

        float base_h = max(inst.thickness_m, 0.0) * taper_c * (1.0 + 0.55 * audio_vol);
        float pylon_h = min(base_h, max_lift);
        float hw_base = 0.55 * max(inst.width_scale, 0.0) * (1.0 + 0.45 * width_pulse);
        float hw_tip = hw_base * 0.42;
        float hl_base = max(arrow_length_m, 0.45) * 0.5 * max(inst.length_scale, 0.0);
        float hl_tip = hl_base * 0.48;
        if (pylon_h < 1e-4 || hw_base < 1e-4 || hl_base < 1e-4) return degenerate_vertex();
        float lift = min(max(inst.extra_lift_m * taper_c, 0.0), max_lift);
        float3 base_road = 0.5 * (inst.start + inst.end);
        float3 base_c = base_road + float3(0.0, road_offset_m + lift, 0.0);

        if (q == 0u || q == 1u) {
            // Left (-right) and Right (+right) tapered vertical fin faces.
            float sgn = (q == 0u) ? -1.0 : 1.0;
            float3 fn = right * sgn;
            float3 fc = base_c + right * (sgn * 0.5 * (hw_base + hw_tip)) + up * (0.5 * pylon_h) - sector_origin.xyz;
            if (dot(fn, cam_pos - fc) <= 0.0) return degenerate_vertex();
            float h_frac = 1.0 - uv.y; // 1 at top tip, 0 at base
            float hw = lerp(hw_base, hw_tip, h_frac);
            float hl = lerp(hl_base, hl_tip, h_frac);
            float sz = (1.0 - uv.x * 2.0) * hl;
            world_pos = base_c + right * (sgn * hw) + fwd * sz + up * (h_frac * pylon_h) - sector_origin.xyz;
            normal_ws = fn;
            altitude_m = lift + h_frac * pylon_h;
            subkind = 8u;
        } else if (q == 2u) {
            // Driver-facing leading edge ridge (-fwd) for bright stereoscopic beacon edge.
            float3 fc = base_c - fwd * (0.5 * (hl_base + hl_tip)) + up * (0.5 * pylon_h) - sector_origin.xyz;
            if (dot(-fwd, cam_pos - fc) <= 0.0) return degenerate_vertex();
            float h_frac = 1.0 - uv.y;
            float hw = lerp(hw_base, hw_tip, h_frac);
            float hl = lerp(hl_base, hl_tip, h_frac);
            world_pos = base_c + right * ((uv.x * 2.0 - 1.0) * hw) - fwd * hl + up * (h_frac * pylon_h) - sector_origin.xyz;
            normal_ws = -fwd;
            altitude_m = lift + h_frac * pylon_h;
            subkind = 9u;
        } else if (q == 3u) {
            // Top glowing beacon cap.
            float3 fc = base_c + up * pylon_h - sector_origin.xyz;
            if (dot(up, cam_pos - fc) <= 0.0) return degenerate_vertex();
            world_pos = base_c + up * pylon_h +
                        right * ((uv.x * 2.0 - 1.0) * hw_tip) +
                        fwd * ((1.0 - uv.y * 2.0) * hl_tip) - sector_origin.xyz;
            normal_ws = up;
            altitude_m = lift + pylon_h;
            subkind = 4u;
        } else {
            // Base road contact glow pad.
            if (ground_reflection <= 0.001) return degenerate_vertex();
            float3 rc = base_road + float3(0.0, road_offset_m - 0.015, 0.0);
            world_pos = rc + right_flat * ((uv.x * 2.0 - 1.0) * (hw_base * 2.1)) +
                        fwd_flat * ((1.0 - uv.y * 2.0) * (hl_base * 1.4)) - sector_origin.xyz;
            normal_ws = world_up;
            altitude_m = 0.0;
            refl_fade = min(ground_reflection * 1.35, 1.0);
            subkind = 2u;
        }
    }
    // 6. 3D Beveled Forza Chevron / Split Wing / Origami Wing (shape = 0, 1, 2).
    else {
        if (q > 2u) return degenerate_vertex();
        // Restrict wing UVs to the active half so inner spine hinges cleanly and cuts fill-rate in half.
        float u_min = (inst.shape == 2u) ? 0.5 : 0.0;
        float u_max = (inst.shape == 1u) ? 0.5 : 1.0;
        uv.x = lerp(u_min, u_max, uv.x);

        float width_pulse = saturate(wave * audio_glow_intensity * inst.audio_width_weight);
        float audio_vol = saturate(wave * max(audio_3d_intensity, 0.0) * max(inst.audio_lift_weight, 0.25));
        float half_w = lerp(0.55, 0.74, width_pulse) * max(inst.width_scale, 0.0);
        float half_l = max(arrow_length_m, 0.45) * 0.5 * max(inst.length_scale, 0.0);
        if (half_w < 1e-4 || half_l < 1e-4) return degenerate_vertex();
        float extra = min((inst.extra_lift_m + 0.14 * wave * audio_lift_intensity * inst.audio_lift_weight) * taper_c,
                          max_lift);
        float lift = max(extra, 0.0);

        float scale_3d = saturate(min(inst.width_scale, inst.length_scale));
        float base_thick = max(inst.thickness_m, 0.055 * max(normal_arrow_3d, 0.0) * scale_3d);
        float eff_thick = base_thick * taper_c * (1.0 + 0.85 * audio_vol);

        // Apply roll around forward axis, then pitch around local right axis.
        if (abs(inst.roll_rad) > 1e-5) {
            float cr = cos(inst.roll_rad);
            float sr = sin(inst.roll_rad);
            float3 rn = right * cr + up * sr;
            float3 un = -right * sr + up * cr;
            right = rn;
            up = un;
        }
        if (abs(inst.pitch_rad) > 1e-5) {
            float cp = cos(inst.pitch_rad);
            float sp = sin(inst.pitch_rad);
            float3 fn = fwd * cp + up * sp;
            float3 un = -fwd * sp + up * cp;
            fwd = fn;
            up = un;
        }

        float3 base_road = 0.5 * (inst.start + inst.end);
        float3 center_w = base_road + float3(0.0, road_offset_m + lift, 0.0);
        float sx = (uv.x * 2.0 - 1.0) * half_w;
        float sz = (1.0 - uv.y * 2.0) * half_l;

        if (q == 0u) {
            // Top illuminated 3D face.
            float3 p_w = center_w + right * sx + fwd * sz + up * (0.5 * eff_thick);
            world_pos = p_w - sector_origin.xyz;
            normal_ws = up;
            altitude_m = max(p_w.y - (base_road.y + road_offset_m), 0.0);
            subkind = 0u;
        } else if (q == 1u) {
            // Underside / core depth shell creating visible 3D slab thickness.
            if (eff_thick < 0.004) return degenerate_vertex();
            float3 p_w = center_w + right * sx + fwd * sz - up * (0.5 * eff_thick);
            world_pos = p_w - sector_origin.xyz;
            normal_ws = -up;
            altitude_m = max(p_w.y - (base_road.y + road_offset_m), 0.0);
            subkind = 1u;
        } else {
            // Road-surface holographic reflection echo anchoring altitude in 3D space.
            if (ground_reflection <= 0.001) return degenerate_vertex();
            bool has_3d = (lift >= 0.015) || (eff_thick >= 0.012) || (abs(inst.roll_rad) > 0.08);
            if (!has_3d) return degenerate_vertex();
            float fade = ground_reflection * exp(-lift * 1.45);
            if (fade < 0.01) return degenerate_vertex();
            float spread = 1.0 + lift * 0.32;
            float3 rc = base_road + float3(0.0, road_offset_m - 0.015, 0.0);
            world_pos = rc + right_flat * (sx * spread) + fwd_flat * (sz * spread) - sector_origin.xyz;
            normal_ws = world_up;
            altitude_m = lift; // carry source altitude so PS blurs reflection proportionally
            refl_fade = fade;
            subkind = 2u;
        }
    }

    PSIn o;
    o.pos = project_local(world_pos);
    o.uv = uv;
    o.normal_ws = normal_ws;
    o.world_local = world_pos;
    o.altitude_m = altitude_m;
    o.refl_fade = refl_fade;
    o.band = inst.band;
    o.shape = inst.shape;
    o.kind = inst.kind;
    o.subkind = subkind;
    o.wave_intensity = wave;
    o.extra_intensity = inst.intensity;
    o.audio_glow_w = inst.audio_glow_weight;
    o.flags = inst.flags;
    return o;
}

float3 srgb_to_linear(float3 c) {
    float3 lo = c / 12.92;
    float3 hi = pow(max((c + 0.055) / 1.055, 0.0), 2.4);
    return lerp(hi, lo, step(c, 0.04045));
}

float4 encode_output_boost(float3 srgb_rgb, float alpha, float lum_mult) {
    return float4(srgb_to_linear(srgb_rgb) * (world_luminance * lum_mult * alpha), alpha);
}

float4 encode_output(float3 srgb_rgb, float alpha) {
    return encode_output_boost(srgb_rgb, alpha, 1.0);
}

float4 eval_pixel(PSIn input) {
    float u = input.uv.x;
    float v = input.uv.y;

    // 1. Feathered amber drift glow
    if (input.kind == 1u) {
        float dx = abs(u - 0.5) * 2.0;
        float radial = exp(-dx * dx * 3.8);
        float end_fade = smoothstep(0.0, 0.08, v) * smoothstep(0.0, 0.08, 1.0 - v);
        float a = saturate(radial * end_fade * input.extra_intensity * 0.85);
        if (a < 0.004) discard;
        float3 col = lerp(float3(1.0, 0.58, 0.06), float3(1.0, 0.90, 0.55), radial * 0.55);
        return encode_output(col, a);
    }

    // 2. Hairline center thread
    if (input.shape == 3u) {
        float shimmer = saturate(input.extra_intensity * (0.67 + 0.33 * input.wave_intensity * audio_thread_intensity));
        float dx = abs(u - 0.5) * 2.0;
        float core = exp(-dx * dx * 6.0);
        float a = saturate(core * shimmer * 0.92);
        if (a < 0.004) discard;
        float3 col = lerp(float3(0.10, 0.77, 1.0), float3(0.88, 0.98, 1.0), core);
        return encode_output(col, a);
    }

    // 3. Band color palette with optional altitude-to-color depth cueing.
    float3 body_rgb, core_rgb, rim_rgb;
    if (input.band == 0u) {
        body_rgb = float3(24.0, 196.0, 255.0) / 255.0;
        core_rgb = float3(195.0, 246.0, 255.0) / 255.0;
        rim_rgb  = float3(6.0, 42.0, 68.0) / 255.0;
    } else if (input.band == 1u) {
        body_rgb = float3(42.0, 232.0, 118.0) / 255.0;
        core_rgb = float3(204.0, 255.0, 224.0) / 255.0;
        rim_rgb  = float3(8.0, 56.0, 26.0) / 255.0;
    } else if (input.band == 2u) {
        body_rgb = float3(255.0, 198.0, 24.0) / 255.0;
        core_rgb = float3(255.0, 246.0, 186.0) / 255.0;
        rim_rgb  = float3(72.0, 48.0, 4.0) / 255.0;
    } else {
        body_rgb = float3(255.0, 48.0, 42.0) / 255.0;
        core_rgb = float3(255.0, 200.0, 196.0) / 255.0;
        rim_rgb  = float3(74.0, 8.0, 8.0) / 255.0;
    }

    if (altitude_color_shift > 0.001 && input.subkind != 2u) {
        float alt_t = saturate(input.altitude_m / max(lift_ceiling_m, 0.25));
        float3 deep_tint = lerp(rim_rgb, body_rgb, 0.72);
        float3 high_tint = lerp(body_rgb, core_rgb, 0.62);
        body_rgb = lerp(body_rgb, lerp(deep_tint, high_tint, alt_t), altitude_color_shift);
    }

    float glow = saturate(input.wave_intensity * audio_glow_intensity * input.audio_glow_w);
    float pattern_glow = saturate(glow * max(audio_cruise_pattern_intensity, 0.0));
    float brightness = max(input.extra_intensity, 0.0);
    float bright_alpha = saturate(brightness);
    float bright_boost = max(brightness - 1.0, 0.0);

    float3 N = normalize(input.normal_ws);
    float3 V = normalize(camera_local_pos.xyz - input.world_local);
    float ndv = abs(dot(N, V));
    float fresnel = pow(saturate(1.0 - ndv), 2.2);
    static const float3 kLightDir = normalize(float3(0.22, 0.90, 0.36));
    float ndl = saturate(dot(N, kLightDir) * 0.5 + 0.5);

    // 4. Ground-plane holographic reflection echo (shared across all 3D shapes).
    if (input.subkind == 2u) {
        float mask = 0.0;
        if (input.shape == 6u || input.shape == 7u) {
            float2 p = float2(u - 0.5, v - 0.5) * 2.0;
            float r2 = dot(p, p);
            if (r2 > 1.0) discard;
            mask = exp(-r2 * 2.8) * (1.0 - r2);
        } else if (input.shape == 5u) {
            float dx = abs(u - 0.5) * 2.0;
            bool continuous = (input.flags & 2u) != 0u;
            float end_m = continuous ? 1.0 : (smoothstep(0.0, 0.16, v) * smoothstep(0.0, 0.16, 1.0 - v));
            mask = exp(-dx * dx * 3.0) * end_m;
        } else {
            if (input.shape == 1u && u > 0.5) discard;
            if (input.shape == 2u && u < 0.5) discard;
            float dx = abs(u - 0.5);
            float wing_half = 0.415;
            float slope = 0.410 / wing_half;
            float stroke = 0.470;
            float apex_v = 0.064;
            float v_lead = apex_v + slope * dx;
            float v_trail = v_lead + stroke;
            float inv_norm = rsqrt(1.0 + slope * slope);
            float sdf = max(max((v_lead - v) * inv_norm, (v - v_trail) * inv_norm),
                            max(dx - wing_half, (apex_v + 0.016) - v));
            float blur = 0.045 + saturate(input.altitude_m) * 0.09;
            mask = smoothstep(blur, -0.02, sdf);
        }
        float a = saturate(mask * input.refl_fade * bright_alpha * 0.62);
        if (a < 0.004) discard;
        float3 col = lerp(rim_rgb, body_rgb, 0.72 + 0.28 * glow);
        return encode_output_boost(col, a, 0.72 + 0.45 * glow);
    }

    // 5. 3D Cylindrical Neon Tube (double_helix, heartbeat, ripple, comet tail).
    if (input.subkind == 3u) {
        float nx = u * 2.0 - 1.0;
        float r2 = nx * nx;
        bool continuous = (input.flags & 2u) != 0u;
        float end_mask = continuous ? 1.0 : (smoothstep(0.0, 0.14, v) * smoothstep(0.0, 0.14, 1.0 - v));
        float ny = sqrt(max(0.0, 1.0 - r2));
        float tube_edge = smoothstep(1.0, 0.80, abs(nx));
        float halo = pattern_glow * exp(-r2 * 2.2) * 0.75;
        float alpha = saturate(max(tube_edge * 0.94, halo) * end_mask * bright_alpha);
        if (alpha < 0.004) discard;

        // Analytical 3D cylinder shading: glossy specular ridge + curved body + dark rim rolloff.
        float cyl_lit = saturate(0.32 + 0.68 * (ny * 0.86 - nx * 0.30));
        float cyl_spec = pow(saturate(ny * 0.92 + nx * 0.24), 9.0);
        float cyl_fresnel = pow(saturate(1.0 - ny), 2.0);
        float3 shaded = lerp(rim_rgb, body_rgb, cyl_lit);
        shaded = lerp(shaded, core_rgb, saturate(cyl_spec * 0.88 + cyl_fresnel * 0.22 + pattern_glow * 0.45));
        shaded = lerp(shaded, float3(1.0, 1.0, 1.0), saturate(cyl_spec * 0.55 + pattern_glow * 0.55 + bright_boost * 0.35));
        float lum_mult = 1.05 + 1.35 * pattern_glow + 0.35 * bright_boost + 0.25 * cyl_spec;
        return encode_output_boost(shaded, alpha, lum_mult);
    }

    // 6. 3D Extruded Prism Bar Top Face / Pylon Top Cap (morse, maglev, runway cap).
    if (input.subkind == 4u) {
        float ex = abs(u - 0.5) * 2.0;
        float ey = abs(v - 0.5) * 2.0;
        bool continuous = (input.flags & 2u) != 0u;
        float edge_bevel = continuous ? smoothstep(0.68, 0.98, ex) : smoothstep(0.68, 0.98, max(ex, ey));
        float aa = smoothstep(1.0, 0.92, ex) * (continuous ? 1.0 : smoothstep(1.0, 0.90, ey));
        float alpha = saturate(aa * 0.95 * bright_alpha);
        if (alpha < 0.004) discard;
        float3 col = lerp(body_rgb, core_rgb, saturate(0.42 + 0.32 * ndl + 0.55 * edge_bevel + 0.35 * fresnel + 0.40 * pattern_glow));
        col = lerp(col, float3(1.0, 1.0, 1.0), saturate(edge_bevel * 0.45 + pattern_glow * 0.50 + bright_boost * 0.35));
        float lum_mult = 1.15 + 1.25 * pattern_glow + 0.35 * bright_boost;
        return encode_output_boost(col, alpha, lum_mult);
    }

    // 7. 3D Extruded Prism Bar Vertical Side Wall (morse, maglev).
    if (input.subkind == 5u) {
        // uv.y: 0 = top rim, 1 = bottom rim.
        float top_rim = smoothstep(0.22, 0.0, v);
        float bot_rim = smoothstep(0.84, 1.0, v);
        float grad = lerp(0.88, 0.36, v);
        float alpha = saturate((0.86 + 0.12 * top_rim) * bright_alpha);
        if (alpha < 0.004) discard;
        float3 wall_col = lerp(rim_rgb, body_rgb, saturate(grad * (0.55 + 0.45 * ndl) + 0.30 * fresnel));
        wall_col = lerp(wall_col, core_rgb, saturate(top_rim * 0.72 + bot_rim * 0.25 + pattern_glow * 0.40));
        wall_col = lerp(wall_col, float3(1.0, 1.0, 1.0), saturate(top_rim * 0.35 + pattern_glow * 0.45 + bright_boost * 0.30));
        float lum_mult = 0.85 + 0.45 * top_rim + 1.15 * pattern_glow + 0.30 * bright_boost;
        return encode_output_boost(wall_col, alpha, lum_mult);
    }

    // 8. 3D Volumetric Glowing Orb / Crystal (constellation, heartbeat flare).
    if (input.subkind == 6u) {
        float2 p = float2(u - 0.5, v - 0.5) * 2.0;
        float r2 = dot(p, p);
        if (r2 > 1.0) discard;
        float r = sqrt(r2);
        float nz = sqrt(max(0.0, 1.0 - r2));
        float3 sn = float3(p.x, -p.y, nz);
        float3 ldir = normalize(float3(-0.35, 0.65, 0.68));
        float diff = saturate(dot(sn, ldir) * 0.55 + 0.45);
        float spec = pow(saturate(dot(sn, normalize(ldir + float3(0.0, 0.0, 1.0)))), 14.0);
        float rim = pow(saturate(1.0 - nz), 2.4);
        float disc = smoothstep(1.0, 0.74, r);
        float halo = (0.35 + 0.65 * pattern_glow) * exp(-r2 * 3.0);
        float alpha = saturate(max(disc * 0.96, halo) * bright_alpha);
        if (alpha < 0.004) discard;
        float3 col = lerp(rim_rgb, body_rgb, saturate(0.35 + 0.65 * diff));
        col = lerp(col, core_rgb, saturate(rim * 0.55 + nz * 0.45 + pattern_glow * 0.40));
        col = lerp(col, float3(1.0, 1.0, 1.0), saturate(spec * 0.95 + pattern_glow * 0.55 + bright_boost * 0.35));
        float lum_mult = 1.15 + 1.55 * pattern_glow + 0.45 * bright_boost + 0.40 * spec;
        return encode_output_boost(col, alpha, lum_mult);
    }

    // 9. Vertical holographic tether (constellation orb -> road anchor).
    if (input.subkind == 7u) {
        float dx = abs(u - 0.5) * 2.0;
        float core = exp(-dx * dx * 5.0);
        float v_fade = smoothstep(0.0, 0.12, v) * lerp(0.55, 0.18, v);
        float alpha = saturate(core * v_fade * input.refl_fade * bright_alpha * (0.65 + 0.35 * pattern_glow));
        if (alpha < 0.004) discard;
        float3 col = lerp(body_rgb, core_rgb, core * 0.75);
        return encode_output_boost(col, alpha, 0.75 + 0.65 * pattern_glow);
    }

    // 10. 3D Standing Runway Pylon Side Fin (subkind=8) & Leading Beacon Spine (subkind=9).
    if (input.subkind == 8u || input.subkind == 9u) {
        bool is_spine = (input.subkind == 9u);
        float ex = abs(u - 0.5) * 2.0;
        float top_glow = smoothstep(0.32, 0.0, v);
        float bot_anchor = smoothstep(0.88, 1.0, v);
        float edge_line = smoothstep(0.76, 0.98, ex);
        // Subtle vertical holographic energy gradient (bright tip, translucent mid-body, crisp base).
        float body_alpha = is_spine ? 0.94 : lerp(0.78, 0.48, v);
        body_alpha = saturate(body_alpha + top_glow * 0.22 + edge_line * 0.22 + bot_anchor * 0.18);
        float alpha = saturate(body_alpha * bright_alpha);
        if (alpha < 0.004) discard;
        float3 base_c = lerp(rim_rgb, body_rgb, saturate((is_spine ? 0.85 : 0.50) + 0.40 * ndl + 0.35 * fresnel));
        float3 col = lerp(base_c, core_rgb, saturate(top_glow * 0.80 + edge_line * 0.55 + (is_spine ? 0.45 : 0.0) + pattern_glow * 0.45));
        col = lerp(col, float3(1.0, 1.0, 1.0), saturate(top_glow * 0.55 + (is_spine ? 0.30 : 0.0) + pattern_glow * 0.50 + bright_boost * 0.35));
        float lum_mult = (is_spine ? 1.35 : 0.95) + 0.65 * top_glow + 1.25 * pattern_glow + 0.35 * bright_boost;
        return encode_output_boost(col, alpha, lum_mult);
    }

    // 11. 3D Forza-style forward chevron / wing (subkind=0 top face, subkind=1 underside depth shell).
    if (input.shape == 1u && u > 0.5) discard;
    if (input.shape == 2u && u < 0.5) discard;

    float dx = abs(u - 0.5);
    float wing_half = 0.415;
    float slope = 0.410 / wing_half;
    float stroke = 0.470;
    float apex_v = 0.064;
    float v_lead = apex_v + slope * dx;
    float v_trail = v_lead + stroke;
    float inv_norm = rsqrt(1.0 + slope * slope);

    float d_lead = (v_lead - v) * inv_norm;
    float d_trail = (v - v_trail) * inv_norm;
    float d_wing = dx - wing_half;
    float d_tip = (apex_v + 0.016) - v;
    float sdf = max(max(d_lead, d_trail), max(d_wing, d_tip));
    float spine_t = saturate((v - v_lead) / stroke);

    float aa = max(fwidth(sdf), 0.003);
    float rim_width = 0.016;
    float outer_alpha = saturate(0.5 - (sdf - rim_width) / (2.0 * aa));
    float body_mask = saturate(0.5 - sdf / (2.0 * aa));

    if (input.subkind == 1u) {
        // Underside / core depth shell: deeper saturated body + glowing bevel rim contour.
        float alpha = saturate(outer_alpha * 0.72 * bright_alpha);
        if (alpha < 0.004) discard;
        float bevel_edge = saturate(outer_alpha - body_mask * 0.85);
        float3 under_col = lerp(rim_rgb, body_rgb, saturate(0.38 + 0.35 * fresnel + 0.35 * glow));
        under_col = lerp(under_col, core_rgb, saturate(bevel_edge * 0.85 + glow * 0.30));
        return encode_output_boost(under_col, alpha, 0.72 + 0.55 * glow);
    }

    float lead_boost = exp(-pow((spine_t - 0.22) / 0.28, 2.0));
    float center_boost = clamp(1.0 - (dx / wing_half) * 0.45, 0.45, 1.0);
    float shade_3d = lerp(0.76, 1.12, ndl);

    float3 body = lerp(body_rgb * shade_3d, float3(1.0, 1.0, 1.0), saturate(glow * 0.55 + bright_boost * 0.35));
    float3 core = lerp(core_rgb, float3(1.0, 1.0, 1.0), saturate(glow * 0.80 + bright_boost * 0.45 + fresnel * 0.25));
    float3 rim  = lerp(rim_rgb, body_rgb, saturate(glow * 1.4 + fresnel * 0.65));
    float core_mix = clamp(lerp(0.58, 0.85, glow) * lead_boost * center_boost + glow * 0.20 + fresnel * 0.16, 0.0, 0.95);

    float3 chevron_col = lerp(rim, lerp(body, core, core_mix), body_mask);
    float halo = glow * exp(-max(sdf, 0.0) * 18.0) * 0.55;
    float alpha = saturate(max(outer_alpha * 0.94, halo) * bright_alpha);
    if (alpha < 0.004) discard;
    float3 final_col = lerp(body_rgb, chevron_col, saturate(outer_alpha + 0.15));
    return encode_output_boost(final_col, alpha, 1.0 + 0.15 * fresnel + 0.30 * bright_boost);
}

float4 ps_main(PSIn input) : SV_TARGET {
    return eval_pixel(input);
}

)";

// The native targets, viewport and VS b0 stay bound throughout the draw.
struct DrivingLineStateGuard {
    ID3D11DeviceContext* ctx;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext1> ctx1;
    ID3D11RasterizerState* rs = nullptr;
    ID3D11BlendState* bs = nullptr;
    FLOAT bf[4]{};
    UINT sm = 0;
    ID3D11DepthStencilState* dss = nullptr;
    UINT sref = 0;
    ID3D11VertexShader* vs = nullptr;
    ID3D11GeometryShader* gs = nullptr;
    ID3D11HullShader* hs = nullptr;
    ID3D11DomainShader* ds = nullptr;
    ID3D11PixelShader* ps = nullptr;
    ID3D11ClassInstance* vs_classes[D3D11_SHADER_MAX_INTERFACES]{};
    ID3D11ClassInstance* gs_classes[D3D11_SHADER_MAX_INTERFACES]{};
    ID3D11ClassInstance* hs_classes[D3D11_SHADER_MAX_INTERFACES]{};
    ID3D11ClassInstance* ds_classes[D3D11_SHADER_MAX_INTERFACES]{};
    ID3D11ClassInstance* ps_classes[D3D11_SHADER_MAX_INTERFACES]{};
    UINT vs_count = D3D11_SHADER_MAX_INTERFACES, gs_count = D3D11_SHADER_MAX_INTERFACES;
    UINT hs_count = D3D11_SHADER_MAX_INTERFACES, ds_count = D3D11_SHADER_MAX_INTERFACES;
    UINT ps_count = D3D11_SHADER_MAX_INTERFACES;
    ID3D11Buffer* vs_cb = nullptr;
    ID3D11Buffer* ps_cb = nullptr;
    UINT vs_first = 0, vs_size = 0, ps_first = 0, ps_size = 0;
    ID3D11ShaderResourceView* vs_srv = nullptr;
    D3D11_PRIMITIVE_TOPOLOGY topo = D3D11_PRIMITIVE_TOPOLOGY_UNDEFINED;
    ID3D11InputLayout* il = nullptr;

    explicit DrivingLineStateGuard(ID3D11DeviceContext* c) : ctx(c) {
        ctx->RSGetState(&rs);
        ctx->OMGetBlendState(&bs, bf, &sm);
        ctx->OMGetDepthStencilState(&dss, &sref);
        ctx->VSGetShader(&vs, vs_classes, &vs_count);
        ctx->GSGetShader(&gs, gs_classes, &gs_count);
        ctx->HSGetShader(&hs, hs_classes, &hs_count);
        ctx->DSGetShader(&ds, ds_classes, &ds_count);
        ctx->PSGetShader(&ps, ps_classes, &ps_count);
        if (SUCCEEDED(ctx->QueryInterface(IID_PPV_ARGS(&ctx1)))) {
            ctx1->VSGetConstantBuffers1(1, 1, &vs_cb, &vs_first, &vs_size);
            ctx1->PSGetConstantBuffers1(1, 1, &ps_cb, &ps_first, &ps_size);
        } else {
            ctx->VSGetConstantBuffers(1, 1, &vs_cb);
            ctx->PSGetConstantBuffers(1, 1, &ps_cb);
        }
        ctx->VSGetShaderResources(0, 1, &vs_srv);
        ctx->IAGetPrimitiveTopology(&topo);
        ctx->IAGetInputLayout(&il);
    }
    ~DrivingLineStateGuard() {
        ctx->RSSetState(rs); if (rs) rs->Release();
        ctx->OMSetBlendState(bs, bf, sm); if (bs) bs->Release();
        ctx->OMSetDepthStencilState(dss, sref); if (dss) dss->Release();
        ctx->VSSetShader(vs, vs_classes, vs_count); if (vs) vs->Release();
        ctx->GSSetShader(gs, gs_classes, gs_count); if (gs) gs->Release();
        ctx->HSSetShader(hs, hs_classes, hs_count); if (hs) hs->Release();
        ctx->DSSetShader(ds, ds_classes, ds_count); if (ds) ds->Release();
        ctx->PSSetShader(ps, ps_classes, ps_count); if (ps) ps->Release();
        for (auto* classes : {vs_classes, gs_classes, hs_classes, ds_classes, ps_classes}) {
            for (UINT i = 0; i < D3D11_SHADER_MAX_INTERFACES && classes[i]; ++i) classes[i]->Release();
        }
        if (ctx1) {
            ctx1->VSSetConstantBuffers1(1, 1, &vs_cb, &vs_first, &vs_size);
            ctx1->PSSetConstantBuffers1(1, 1, &ps_cb, &ps_first, &ps_size);
        } else {
            ctx->VSSetConstantBuffers(1, 1, &vs_cb);
            ctx->PSSetConstantBuffers(1, 1, &ps_cb);
        }
        if (vs_cb) vs_cb->Release();
        if (ps_cb) ps_cb->Release();
        ctx->VSSetShaderResources(0, 1, &vs_srv); if (vs_srv) vs_srv->Release();
        ctx->IASetPrimitiveTopology(topo);
        ctx->IASetInputLayout(il); if (il) il->Release();
    }
};

} // namespace

DrivingLineFrame build_gpu_driving_line_frame(std::span<const satnav::Segment> segments,
                                              const satnav::TraceWave& wave,
                                              const satnav::DrivingLine& config) {
    DrivingLineFrame frame;
    const auto& ct = config.anti_fatigue.cruise_transform;
    frame.arrow_length_m = config.arrow_length_m;
    frame.road_offset_m = config.road_offset_m;
    frame.world_luminance = config.world_luminance;
    frame.lift_ceiling_m = ct.lift_ceiling_m;
    frame.stereo_depth_scale = ct.stereo_depth_scale;
    frame.ground_reflection = ct.ground_reflection;
    frame.near_taper_m = ct.near_taper_m;
    frame.altitude_color_shift = ct.altitude_color_shift;
    frame.normal_arrow_3d = config.normal_arrow_3d;
    frame.audio_reactive = config.audio_reactive;
    frame.audio_pulse_length_m = config.audio_pulse_length_m;
    frame.audio_falloff_distance_m = config.audio_falloff_distance_m;
    frame.audio_intensity = config.audio_intensity;
    frame.audio_glow_intensity = config.audio_glow_intensity;
    frame.audio_lift_intensity = config.audio_lift_intensity;
    frame.audio_thread_intensity = config.audio_thread_intensity;
    frame.audio_cruise_pattern_intensity = config.audio_cruise_pattern_intensity;
    frame.audio_3d_intensity = config.audio_3d_intensity;
    if (config.audio_reactive) {
        frame.wave_spot_count = static_cast<std::uint32_t>(
            wave.copy_active_spots(frame.wave_spots.data(), frame.wave_spots.size()));
    }

    frame.instances.reserve(segments.size() + segments.size() / 4);
    for (const auto& s : segments) {
        if (s.shape == satnav::SegmentShape::center_thread) {
            if (s.center_thread_intensity > 0.005f) {
                GpuDrivingLineInstance inst{};
                inst.start[0] = s.start.x; inst.start[1] = s.start.y; inst.start[2] = s.start.z;
                inst.end[0] = s.end.x; inst.end[1] = s.end.y; inst.end[2] = s.end.z;
                inst.center_distance_m = s.center_distance_m;
                inst.intensity = s.center_thread_intensity;
                inst.shape = 3u;
                inst.kind = 0u;
                frame.instances.push_back(inst);
            }
            continue;
        }
        if (s.drift_glow_intensity > 0.005f) {
            GpuDrivingLineInstance drift{};
            drift.start[0] = s.start.x; drift.start[1] = s.start.y; drift.start[2] = s.start.z;
            drift.end[0] = s.end.x; drift.end[1] = s.end.y; drift.end[2] = s.end.z;
            drift.center_distance_m = s.center_distance_m;
            drift.drift_offset_m = s.drift_glow_offset_m;
            drift.intensity = s.drift_glow_intensity;
            drift.kind = 1u;
            frame.instances.push_back(drift);
        }
        if (s.shape == satnav::SegmentShape::drift_glow) {
            continue;
        }
        if (s.brightness <= 0.004f) {
            continue;
        }
        GpuDrivingLineInstance arrow{};
        arrow.start[0] = s.start.x; arrow.start[1] = s.start.y; arrow.start[2] = s.start.z;
        arrow.end[0] = s.end.x; arrow.end[1] = s.end.y; arrow.end[2] = s.end.z;
        arrow.center_distance_m = s.center_distance_m;
        arrow.roll_rad = s.roll_rad;
        arrow.extra_lift_m = s.extra_lift_m;
        arrow.intensity = s.brightness;
        arrow.width_scale = s.width_scale;
        arrow.length_scale = s.length_scale;
        arrow.audio_glow_weight = s.audio_glow_weight;
        arrow.audio_lift_weight = s.audio_lift_weight;
        arrow.audio_width_weight = s.audio_width_weight;
        arrow.pitch_rad = s.pitch_rad;
        arrow.thickness_m = s.thickness_m;
        arrow.start_lift_m = s.start_lift_m;
        arrow.end_lift_m = s.end_lift_m;
        arrow.band = static_cast<std::uint32_t>(s.band);
        arrow.shape = static_cast<std::uint32_t>(s.shape);
        arrow.kind = 0u;
        arrow.flags = (s.hinge_inner ? 1u : 0u) |
                      (s.use_segment_length ? 2u : 0u) |
                      (s.extruded_bar ? 4u : 0u) |
                      (s.ground_tether ? 8u : 0u) |
                      (s.transverse ? 16u : 0u);
        frame.instances.push_back(arrow);
    }
    return frame;
}

bool Dx11DrivingLineRenderer::init(ID3D11Device* device, ID3D11DeviceContext* context, std::string* error) {
    if (initialized_) return true;
    if (!device || !context) return false;
    device_ = device;
    context_ = context;

    Microsoft::WRL::ComPtr<ID3DBlob> vs_blob, ps_blob, err_blob;
    const std::size_t len = std::strlen(kDrivingLineShaderSource);
    if (FAILED(D3DCompile(kDrivingLineShaderSource, len, "driving_line.hlsl", nullptr, nullptr,
                          "vs_main", "vs_5_0", 0, 0, &vs_blob, &err_blob)) ||
        FAILED(D3DCompile(kDrivingLineShaderSource, len, "driving_line.hlsl", nullptr, nullptr,
                          "ps_main", "ps_5_0", 0, 0, &ps_blob, &err_blob))) {
        if (error) *error = err_blob ? static_cast<const char*>(err_blob->GetBufferPointer()) : "Driving line shader compile failed";
        shutdown();
        return false;
    }
    if (FAILED(device_->CreateVertexShader(vs_blob->GetBufferPointer(), vs_blob->GetBufferSize(), nullptr, &vs_)) ||
        FAILED(device_->CreatePixelShader(ps_blob->GetBufferPointer(), ps_blob->GetBufferSize(), nullptr, &ps_))) {
        shutdown();
        return false;
    }

    D3D11_BUFFER_DESC cbd{};
    cbd.ByteWidth = sizeof(DrivingLineConstants);
    cbd.Usage = D3D11_USAGE_DYNAMIC;
    cbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    cbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(device_->CreateBuffer(&cbd, nullptr, &params_cb_))) {
        shutdown();
        return false;
    }

    D3D11_BLEND_DESC bd{};
    bd.IndependentBlendEnable = FALSE;
    bd.RenderTarget[0].BlendEnable = TRUE;
    bd.RenderTarget[0].SrcBlend = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    bd.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
    bd.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_RED |
        D3D11_COLOR_WRITE_ENABLE_GREEN | D3D11_COLOR_WRITE_ENABLE_BLUE;
    if (FAILED(device_->CreateBlendState(&bd, &blend_state_))) {
        shutdown();
        return false;
    }

    D3D11_RASTERIZER_DESC rd{};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.DepthClipEnable = TRUE;
    if (FAILED(device_->CreateRasterizerState(&rd, &rasterizer_state_))) {
        shutdown();
        return false;
    }

    D3D11_DEPTH_STENCIL_DESC dsd{};
    dsd.DepthEnable = TRUE;
    dsd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    dsd.DepthFunc = D3D11_COMPARISON_GREATER_EQUAL;
    if (FAILED(device_->CreateDepthStencilState(&dsd, &depth_state_))) {
        shutdown();
        return false;
    }

    initialized_ = true;
    return true;
}

void Dx11DrivingLineRenderer::shutdown() {
    depth_state_.Reset();
    rasterizer_state_.Reset();
    blend_state_.Reset();
    instance_srv_.Reset();
    instance_buf_.Reset();
    instance_capacity_ = 0;
    params_cb_.Reset();
    ps_.Reset();
    vs_.Reset();
    context_.Reset();
    device_.Reset();
    initialized_ = false;
}

bool Dx11DrivingLineRenderer::ensure_instance_buffer(std::size_t count) {
    if (count == 0) return true;
    if (instance_buf_ && count <= instance_capacity_) return true;
    const std::size_t cap = std::max<std::size_t>(count, 1024);

    D3D11_BUFFER_DESC bd{};
    bd.ByteWidth = static_cast<UINT>(cap * sizeof(GpuDrivingLineInstance));
    bd.Usage = D3D11_USAGE_DYNAMIC;
    bd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    bd.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
    bd.StructureByteStride = sizeof(GpuDrivingLineInstance);

    instance_srv_.Reset();
    instance_buf_.Reset();
    if (FAILED(device_->CreateBuffer(&bd, nullptr, &instance_buf_))) {
        instance_capacity_ = 0;
        return false;
    }
    D3D11_SHADER_RESOURCE_VIEW_DESC srvd{};
    srvd.Format = DXGI_FORMAT_UNKNOWN;
    srvd.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
    srvd.Buffer.FirstElement = 0;
    srvd.Buffer.NumElements = static_cast<UINT>(cap);
    if (FAILED(device_->CreateShaderResourceView(instance_buf_.Get(), &srvd, &instance_srv_))) {
        instance_buf_.Reset();
        instance_capacity_ = 0;
        return false;
    }
    instance_capacity_ = cap;
    return true;
}

bool Dx11DrivingLineRenderer::render_world(const DrivingLineFrame& frame,
                                            const CameraSnapshot& camera) {
    if (!initialized_ || !camera.valid || frame.instances.empty()) return false;
    if (!ensure_instance_buffer(frame.instances.size())) return false;
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(context_->Map(instance_buf_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
    std::memcpy(mapped.pData, frame.instances.data(), frame.instances.size() * sizeof(GpuDrivingLineInstance));
    context_->Unmap(instance_buf_.Get(), 0);
    const Mat4 view = make_view_matrix(camera.position, camera.rotation);
    DrivingLineConstants c{};
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 4; ++col) c.view[row * 4 + col] = view.m[col * 4 + row];
    }
    c.sector_origin[0] = static_cast<float>(camera.sector_x) * kSectorSize;
    c.sector_origin[2] = static_cast<float>(camera.sector_z) * kSectorSize;
    c.camera_local_pos[0] = camera.position.x;
    c.camera_local_pos[1] = camera.position.y;
    c.camera_local_pos[2] = camera.position.z;
    c.camera_local_pos[3] = 1.0f;
    c.arrow_length_m = frame.arrow_length_m;
    c.road_offset_m = frame.road_offset_m;
    c.world_luminance = frame.world_luminance;
    c.wave_spot_count = frame.audio_reactive ? frame.wave_spot_count : 0u;
    c.audio_pulse_length_m = frame.audio_pulse_length_m;
    c.audio_falloff_distance_m = frame.audio_falloff_distance_m;
    c.audio_intensity = frame.audio_intensity;
    c.audio_glow_intensity = frame.audio_glow_intensity;
    c.audio_lift_intensity = frame.audio_lift_intensity;
    c.audio_thread_intensity = frame.audio_thread_intensity;
    c.lift_ceiling_m = frame.lift_ceiling_m;
    c.audio_cruise_pattern_intensity = frame.audio_cruise_pattern_intensity;
    c.stereo_depth_scale = frame.stereo_depth_scale;
    c.ground_reflection = frame.ground_reflection;
    c.near_taper_m = frame.near_taper_m;
    c.altitude_color_shift = frame.altitude_color_shift;
    c.audio_3d_intensity = frame.audio_3d_intensity;
    c.normal_arrow_3d = frame.normal_arrow_3d;
    for (std::uint32_t i = 0; i < c.wave_spot_count; ++i) {
        c.wave_spots[i][0] = frame.wave_spots[i].distance_m;
        c.wave_spots[i][1] = frame.wave_spots[i].strength;
    }
    if (FAILED(context_->Map(params_cb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
    std::memcpy(mapped.pData, &c, sizeof(c));
    context_->Unmap(params_cb_.Get(), 0);
    DrivingLineStateGuard guard(context_.Get());
    const FLOAT bf[4]{};
    context_->OMSetBlendState(blend_state_.Get(), bf, 0xffffffffu);
    context_->OMSetDepthStencilState(depth_state_.Get(), 0);
    context_->RSSetState(rasterizer_state_.Get());
    context_->IASetInputLayout(nullptr);
    context_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    context_->VSSetShader(vs_.Get(), nullptr, 0);
    context_->GSSetShader(nullptr, nullptr, 0);
    context_->HSSetShader(nullptr, nullptr, 0);
    context_->DSSetShader(nullptr, nullptr, 0);
    context_->PSSetShader(ps_.Get(), nullptr, 0);
    ID3D11Buffer* cb = params_cb_.Get();
    ID3D11ShaderResourceView* inst_srv = instance_srv_.Get();
    context_->VSSetConstantBuffers(1, 1, &cb);
    context_->PSSetConstantBuffers(1, 1, &cb);
    context_->VSSetShaderResources(0, 1, &inst_srv);
    context_->DrawInstanced(30, static_cast<UINT>(frame.instances.size()), 0, 0);
    return true;
}

} // namespace hud
