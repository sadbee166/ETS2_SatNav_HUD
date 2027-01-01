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
    float4 wave_spots[32];
};
StructuredBuffer<Instance> g_instances : register(t0);

struct PSIn {
    float4 pos : SV_POSITION;
    float2 uv  : TEXCOORD0;
    nointerpolation uint band  : TEXCOORD1;
    nointerpolation uint shape : TEXCOORD2;
    nointerpolation uint kind  : TEXCOORD3;
    nointerpolation float wave_intensity : TEXCOORD4;
    nointerpolation float extra_intensity : TEXCOORD5;
    nointerpolation float audio_glow_w : TEXCOORD6;
    nointerpolation uint flags : TEXCOORD7;
};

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
    PSIn o;
    Instance inst = g_instances[iid];

    float3 seg = inst.end - inst.start;
    float seg_len = length(seg);
    if (seg_len < 1e-4) {
        o.pos = float4(0.0, 0.0, 0.0, 0.0);
        o.uv = float2(0.0, 0.0);
        o.band = 0u; o.shape = 0u; o.kind = 0u;
        o.wave_intensity = 0.0; o.extra_intensity = 0.0;
        o.audio_glow_w = 0.0; o.flags = 0u;
        return o;
    }

    float wave = sample_wave(inst.center_distance_m);
    float3 fwd = seg / seg_len;
    float3 world_up = float3(0.0, 1.0, 0.0);
    float3 right = cross(fwd, world_up);
    float right_len = length(right);
    right = right_len > 1e-4 ? (right / right_len) : float3(1.0, 0.0, 0.0);
    float3 up = normalize(cross(right, fwd));

    // Apply local roll around forward axis (positive tilts right edge upward).
    if (inst.kind == 0u && inst.shape != 3u && abs(inst.roll_rad) > 1e-5) {
        float cr = cos(inst.roll_rad);
        float sr = sin(inst.roll_rad);
        float3 r_new = right * cr + up * sr;
        float3 u_new = -right * sr + up * cr;
        right = r_new;
        up = u_new;
    }

    float road_offset = road_offset_m;
    float lift = road_offset;
    float half_w = 0.55;
    float half_l = max(arrow_length_m, 0.45) * 0.5;
    float3 center = 0.5 * (inst.start + inst.end);

    if (inst.kind == 1u) {
        // Feathered amber drift glow offset laterally to the drifting side.
        float horiz = length(float2(seg.x, seg.z));
        if (horiz > 1e-4) {
            float ox = -seg.z / horiz * inst.drift_offset_m;
            float oz =  seg.x / horiz * inst.drift_offset_m;
            center.x += ox;
            center.z += oz;
        }
        lift = road_offset - 0.02;
        half_w = 0.65;
    } else if (inst.shape == 3u) {
        // Hairline center thread.
        lift = road_offset - 0.01;
        half_w = 0.05;
        half_l = seg_len * 0.52;
    } else if (inst.shape == 5u) {
        // Luminous stroke / continuous strand / rail / crossbar.
        float pattern_scale = max(audio_cruise_pattern_intensity, 0.0);
        float width_pulse = saturate(wave * audio_glow_intensity * inst.audio_width_weight * pattern_scale);
        half_w = 0.55 * max(inst.width_scale, 0.02) * (1.0 + 1.10 * width_pulse);
        bool use_seg_len = (inst.flags & 2u) != 0u;
        half_l = (use_seg_len ? (seg_len * 0.5) : (max(arrow_length_m, 0.45) * 0.5)) * max(inst.length_scale, 0.02);
        float extra = min(inst.extra_lift_m + 0.12 * wave * audio_lift_intensity * inst.audio_lift_weight * pattern_scale,
                          max(lift_ceiling_m, 0.05));
        lift = road_offset + max(extra, 0.0);
    } else if (inst.shape == 6u) {
        // Constellation luminous point (enlarges radially with soft burst on bass pulse).
        float pattern_scale = max(audio_cruise_pattern_intensity, 0.0);
        float width_pulse = saturate(wave * audio_glow_intensity * inst.audio_width_weight * pattern_scale);
        float radius = 0.55 * max(inst.width_scale, 0.02) * (1.0 + 1.25 * width_pulse);
        half_w = radius;
        half_l = radius;
        float extra = min(inst.extra_lift_m + 0.12 * wave * audio_lift_intensity * inst.audio_lift_weight * pattern_scale,
                          max(lift_ceiling_m, 0.05));
        lift = road_offset + max(extra, 0.0);
    } else {
        // Forza arrow / split wing / origami with continuous audio-reactive width & lift.
        float width_pulse = saturate(wave * audio_glow_intensity * inst.audio_width_weight);
        half_w = lerp(0.55, 0.74, width_pulse) * max(inst.width_scale, 0.02);
        half_l = max(arrow_length_m, 0.45) * 0.5 * max(inst.length_scale, 0.02);
        float extra = min(inst.extra_lift_m + 0.12 * wave * audio_lift_intensity * inst.audio_lift_weight,
                          max(lift_ceiling_m, 0.05));
        lift = road_offset + max(extra, 0.0);
    }
    center.y += lift;

    // Quad vertices: V=0 -> forward (+fwd), V=1 -> rear (-fwd), U=0 -> left (-right), U=1 -> right (+right)
    static const float2 quad_uv[6] = {
        float2(0.0, 0.0), float2(1.0, 0.0), float2(0.0, 1.0),
        float2(0.0, 1.0), float2(1.0, 0.0), float2(1.0, 1.0)
    };
    float2 uv = quad_uv[vid];
    float sx = (uv.x * 2.0 - 1.0) * half_w;
    float sz = (1.0 - uv.y * 2.0) * half_l;

    float3 world_pos = center + right * sx + fwd * sz - sector_origin.xyz;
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
    o.pos = float4(p00 * v.x + p02 * v.z, p11 * v.y + p12 * v.z,
                   p22 * v.z + p23, -v.z);
    o.uv = uv;
    o.band = inst.band;
    o.shape = inst.shape;
    o.kind = inst.kind;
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

    // 3. Band color palette shared across chevrons, strokes, and points.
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

    float glow = saturate(input.wave_intensity * audio_glow_intensity * input.audio_glow_w);
    float brightness = max(input.extra_intensity, 0.0);
    float bright_alpha = saturate(brightness);
    float bright_boost = max(brightness - 1.0, 0.0);

    // 4. Luminous stroke / strand / rail / crossbar
    if (input.shape == 5u) {
        float pattern_glow = saturate(input.wave_intensity * audio_glow_intensity * input.audio_glow_w *
                                      max(audio_cruise_pattern_intensity, 0.0));
        float dx = abs(u - 0.5) * 2.0;
        bool continuous = (input.flags & 2u) != 0u;
        float end_mask = continuous ? 1.0 : (smoothstep(0.0, 0.14, v) * smoothstep(0.0, 0.14, 1.0 - v));
        float core_dx = dx * (1.0 + 0.55 * pattern_glow);
        float core = exp(-core_dx * core_dx * 4.2);
        float edge = smoothstep(1.0, 0.55, core_dx);
        float halo = pattern_glow * exp(-dx * dx * 2.2) * 0.85;
        float alpha = saturate(max(edge * 0.90, halo) * end_mask * bright_alpha);
        if (alpha < 0.004) discard;
        float3 body = lerp(body_rgb, float3(1.0, 1.0, 1.0), saturate(pattern_glow * 0.65 + bright_boost * 0.40));
        float3 col = lerp(body, lerp(core_rgb, float3(1.0, 1.0, 1.0), saturate(pattern_glow * 0.90)),
                          saturate(core * 0.82 + pattern_glow * 0.30));
        float lum_mult = 1.0 + 1.40 * pattern_glow + 0.35 * bright_boost;
        return encode_output_boost(col, alpha, lum_mult);
    }

    // 5. Constellation luminous point
    if (input.shape == 6u) {
        float pattern_glow = saturate(input.wave_intensity * audio_glow_intensity * input.audio_glow_w *
                                      max(audio_cruise_pattern_intensity, 0.0));
        float2 p = float2(u - 0.5, v - 0.5) * 2.0;
        float r2 = dot(p, p);
        if (r2 > 1.0) discard;
        float core_r = sqrt(r2) * (1.0 + 0.60 * pattern_glow);
        float core = exp(-core_r * core_r * 5.0);
        float disc = smoothstep(1.0, 0.45, core_r);
        float halo = pattern_glow * exp(-r2 * 2.6) * 0.88;
        float alpha = saturate(max(disc * 0.92, halo) * bright_alpha);
        if (alpha < 0.004) discard;
        float3 col = lerp(body_rgb, float3(1.0, 1.0, 1.0),
                          saturate(core * 0.85 + pattern_glow * 0.60 + bright_boost * 0.35));
        float lum_mult = 1.0 + 1.60 * pattern_glow + 0.40 * bright_boost;
        return encode_output_boost(col, alpha, lum_mult);
    }

    // 6. Forza-style forward chevron SDF (matches tools/make_assets.py)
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
    float rim_width = 0.015;
    float outer_alpha = saturate(0.5 - (sdf - rim_width) / (2.0 * aa));
    float body_mask = saturate(0.5 - sdf / (2.0 * aa));

    float lead_boost = exp(-pow((spine_t - 0.22) / 0.28, 2.0));
    float center_boost = clamp(1.0 - (dx / wing_half) * 0.45, 0.45, 1.0);

    float3 body = lerp(body_rgb, float3(1.0, 1.0, 1.0), saturate(glow * 0.55 + bright_boost * 0.35));
    float3 core = lerp(core_rgb, float3(1.0, 1.0, 1.0), saturate(glow * 0.80 + bright_boost * 0.45));
    float3 rim  = lerp(rim_rgb, body_rgb, saturate(glow * 1.4));
    float core_mix = clamp(lerp(0.58, 0.85, glow) * lead_boost * center_boost + glow * 0.20, 0.0, 0.94);

    float3 chevron_col = lerp(rim, lerp(body, core, core_mix), body_mask);
    float halo = glow * exp(-max(sdf, 0.0) * 18.0) * 0.55;
    float alpha = saturate(max(outer_alpha * 0.92, halo) * bright_alpha);
    if (alpha < 0.004) discard;
    float3 final_col = lerp(body_rgb, chevron_col, saturate(outer_alpha + 0.15));
    return encode_output(final_col, alpha);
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
    frame.arrow_length_m = config.arrow_length_m;
    frame.road_offset_m = config.road_offset_m;
    frame.world_luminance = config.world_luminance;
    frame.lift_ceiling_m = config.anti_fatigue.cruise_transform.lift_ceiling_m;
    frame.audio_reactive = config.audio_reactive;
    frame.audio_pulse_length_m = config.audio_pulse_length_m;
    frame.audio_falloff_distance_m = config.audio_falloff_distance_m;
    frame.audio_intensity = config.audio_intensity;
    frame.audio_glow_intensity = config.audio_glow_intensity;
    frame.audio_lift_intensity = config.audio_lift_intensity;
    frame.audio_thread_intensity = config.audio_thread_intensity;
    frame.audio_cruise_pattern_intensity = config.audio_cruise_pattern_intensity;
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
        arrow.band = static_cast<std::uint32_t>(s.band);
        arrow.shape = static_cast<std::uint32_t>(s.shape);
        arrow.kind = 0u;
        arrow.flags = (s.hinge_inner ? 1u : 0u) | (s.use_segment_length ? 2u : 0u);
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
    context_->DrawInstanced(6, static_cast<UINT>(frame.instances.size()), 0, 0);
    return true;
}

} // namespace hud
