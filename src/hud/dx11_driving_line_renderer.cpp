#include "hud/dx11_driving_line_renderer.hpp"

#include <d3dcompiler.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "hud/windscreen_math.hpp"

namespace hud {
namespace {

constexpr float kSectorSize = 512.0f;
// ETS2 renders world geometry in reversed-Z within viewport depth [0.01, 0.9]
// (skybox [0, 0.01], cab interior [0.9, 1.0]).
constexpr float kEts2WorldMinDepth = 0.01f;
constexpr float kEts2WorldMaxDepth = 0.9f;

struct alignas(16) DrivingLineConstants {
    float vp[16]; // row-major world-sector -> clip
    float sector_origin[4]; // (sx*512, 0, sz*512, 0)
    float inv_rt_size[2];
    float arrow_length_m;
    std::uint32_t color_space_mode;

    std::uint32_t wave_spot_count;
    float audio_pulse_length_m;
    float audio_falloff_distance_m;
    float audio_intensity;

    float audio_glow_intensity;
    float audio_lift_intensity;
    float audio_thread_intensity;
    std::uint32_t depth_test_mode; // 0 = off, 1 = SRV less_equal, 2 = SRV greater_equal

    std::uint32_t overlay_depth_mode; // 0 = off, 1 = discard where overlay != overlay_clear_depth
    float overlay_clear_depth;
    float depth_pad[2];

    float wave_spots[satnav::TraceWave::max_active_spots][4]; // x=distance_m, y=strength
};

std::uint32_t classify_color_space(DXGI_COLOR_SPACE_TYPE cs) {
    if (cs == DXGI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020 ||
        cs == DXGI_COLOR_SPACE_RGB_STUDIO_G2084_NONE_P2020) return 1u;
    if (cs == DXGI_COLOR_SPACE_RGB_FULL_G10_NONE_P709) return 2u;
    return 0u;
}

DXGI_FORMAT depth_srv_format(DXGI_FORMAT tex_fmt) {
    switch (tex_fmt) {
    case DXGI_FORMAT_R24G8_TYPELESS:
    case DXGI_FORMAT_D24_UNORM_S8_UINT:
        return DXGI_FORMAT_R24_UNORM_X8_TYPELESS;
    case DXGI_FORMAT_R32_TYPELESS:
    case DXGI_FORMAT_D32_FLOAT:
        return DXGI_FORMAT_R32_FLOAT;
    case DXGI_FORMAT_R32G8X24_TYPELESS:
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
        return DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS;
    case DXGI_FORMAT_R16_TYPELESS:
    case DXGI_FORMAT_D16_UNORM:
        return DXGI_FORMAT_R16_UNORM;
    default:
        return DXGI_FORMAT_UNKNOWN;
    }
}

DXGI_FORMAT depth_dsv_format(DXGI_FORMAT tex_fmt) {
    switch (tex_fmt) {
    case DXGI_FORMAT_R24G8_TYPELESS:
    case DXGI_FORMAT_D24_UNORM_S8_UINT:
        return DXGI_FORMAT_D24_UNORM_S8_UINT;
    case DXGI_FORMAT_R32_TYPELESS:
    case DXGI_FORMAT_D32_FLOAT:
        return DXGI_FORMAT_D32_FLOAT;
    case DXGI_FORMAT_R32G8X24_TYPELESS:
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
        return DXGI_FORMAT_D32_FLOAT_S8X24_UINT;
    case DXGI_FORMAT_R16_TYPELESS:
    case DXGI_FORMAT_D16_UNORM:
        return DXGI_FORMAT_D16_UNORM;
    default:
        return DXGI_FORMAT_UNKNOWN;
    }
}

DXGI_FORMAT depth_typeless_format(DXGI_FORMAT tex_fmt) {
    switch (tex_fmt) {
    case DXGI_FORMAT_R24G8_TYPELESS:
    case DXGI_FORMAT_D24_UNORM_S8_UINT:
        return DXGI_FORMAT_R24G8_TYPELESS;
    case DXGI_FORMAT_R32_TYPELESS:
    case DXGI_FORMAT_D32_FLOAT:
        return DXGI_FORMAT_R32_TYPELESS;
    case DXGI_FORMAT_R32G8X24_TYPELESS:
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
        return DXGI_FORMAT_R32G8X24_TYPELESS;
    case DXGI_FORMAT_R16_TYPELESS:
    case DXGI_FORMAT_D16_UNORM:
        return DXGI_FORMAT_R16_TYPELESS;
    default:
        return DXGI_FORMAT_UNKNOWN;
    }
}

constexpr const char* kDrivingLineShaderSource = R"(
struct Instance {
    float3 start;
    float center_distance_m;
    float3 end;
    float roll_rad;
    float extra_lift_m;
    float drift_offset_m;
    float intensity;
    float pad0;
    uint band;
    uint shape;
    uint kind;
    uint pad1;
};

cbuffer DrivingLineParams : register(b0) {
    float4 vp_row0;
    float4 vp_row1;
    float4 vp_row2;
    float4 vp_row3;
    float4 sector_origin;
    float2 inv_rt_size;
    float arrow_length_m;
    uint color_space_mode;

    uint wave_spot_count;
    float audio_pulse_length_m;
    float audio_falloff_distance_m;
    float audio_intensity;

    float audio_glow_intensity;
    float audio_lift_intensity;
    float audio_thread_intensity;
    uint depth_test_mode;

    uint overlay_depth_mode;
    float overlay_clear_depth;
    float2 depth_pad;

    float4 wave_spots[32];
};

StructuredBuffer<Instance> g_instances : register(t0);
Texture2D<float> g_scene_depth : register(t1);
Texture2D<float> g_overlay_depth : register(t2);
SamplerState g_depth_samp : register(s0);

struct PSIn {
    float4 pos : SV_POSITION;
    float2 uv  : TEXCOORD0;
    nointerpolation uint band  : TEXCOORD1;
    nointerpolation uint shape : TEXCOORD2;
    nointerpolation uint kind  : TEXCOORD3;
    nointerpolation float wave_intensity : TEXCOORD4;
    nointerpolation float extra_intensity : TEXCOORD5;
};

struct PSOutCoverage {
    float4 color    : SV_Target0;
    float4 coverage : SV_Target1;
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

    float road_offset = 0.12;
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
    } else {
        // Forza arrow / split wing with continuous audio-reactive width & lift.
        float glow = saturate(wave * audio_glow_intensity);
        half_w = lerp(0.55, 0.74, glow);
        lift = road_offset + inst.extra_lift_m + 0.12 * wave * audio_lift_intensity;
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
    o.pos = float4(dot(vp_row0, p4), dot(vp_row1, p4), dot(vp_row2, p4), dot(vp_row3, p4));
    o.uv = uv;
    o.band = inst.band;
    o.shape = inst.shape;
    o.kind = inst.kind;
    o.wave_intensity = wave;
    o.extra_intensity = inst.intensity;
    return o;
}

float3 srgb_to_linear(float3 c) {
    float3 lo = c / 12.92;
    float3 hi = pow(max((c + 0.055) / 1.055, 0.0), 2.4);
    return lerp(hi, lo, step(c, 0.04045));
}

float3 rec709_to_rec2020(float3 c) {
    return float3(
        dot(c, float3(0.6274040, 0.3292820, 0.0433136)),
        dot(c, float3(0.0690970, 0.9195400, 0.0113612)),
        dot(c, float3(0.0163916, 0.0880132, 0.8955950))
    );
}

float3 linear_to_pq(float3 linear_rgb) {
    static const float m1 = 0.1593017578125;
    static const float m2 = 78.84375;
    static const float c1 = 0.8359375;
    static const float c2 = 18.8515625;
    static const float c3 = 18.6875;
    float3 y = max(linear_rgb, 0.0) * (203.0 / 10000.0);
    float3 p = pow(y, m1);
    return pow((c1 + c2 * p) / (1.0 + c3 * p), m2);
}

float4 encode_output(float3 srgb_rgb, float alpha) {
    if (color_space_mode == 0u) {
        return float4(srgb_rgb * alpha, alpha);
    }
    float3 lin = srgb_to_linear(srgb_rgb);
    if (color_space_mode == 1u) {
        float3 pq = linear_to_pq(rec709_to_rec2020(lin));
        return float4(pq * alpha, alpha);
    }
    return float4(lin * (203.0 / 80.0) * alpha, alpha);
}

float4 eval_pixel(PSIn input) {
    if (overlay_depth_mode != 0u) {
        float2 suv = input.pos.xy * inv_rt_size;
        float ov_z = g_overlay_depth.SampleLevel(g_depth_samp, suv, 0.0);
        if (abs(ov_z - overlay_clear_depth) > 1e-5) discard;
    }
    if (depth_test_mode != 0u) {
        float2 suv = input.pos.xy * inv_rt_size;
        float scene_z = g_scene_depth.SampleLevel(g_depth_samp, suv, 0.0);
        if (depth_test_mode == 1u && input.pos.z > scene_z + 1e-5) discard;
        if (depth_test_mode == 2u && input.pos.z < scene_z - 1e-5) discard;
    }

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

    // 3. Forza-style forward chevron SDF (matches tools/make_assets.py)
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

    float lead_boost = exp(-pow((spine_t - 0.22) / 0.28, 2.0));
    float center_boost = clamp(1.0 - (dx / wing_half) * 0.45, 0.45, 1.0);
    float glow = saturate(input.wave_intensity * audio_glow_intensity);

    float3 body = lerp(body_rgb, float3(1.0, 1.0, 1.0), glow * 0.55);
    float3 core = lerp(core_rgb, float3(1.0, 1.0, 1.0), glow * 0.80);
    float3 rim  = lerp(rim_rgb, body_rgb, saturate(glow * 1.4));
    float core_mix = clamp(lerp(0.58, 0.85, glow) * lead_boost * center_boost + glow * 0.20, 0.0, 0.94);

    float3 chevron_col = lerp(rim, lerp(body, core, core_mix), body_mask);
    float halo = glow * exp(-max(sdf, 0.0) * 18.0) * 0.55;
    float alpha = saturate(max(outer_alpha * 0.92, halo));
    if (alpha < 0.004) discard;
    float3 final_col = lerp(body_rgb, chevron_col, saturate(outer_alpha + 0.15));
    return encode_output(final_col, alpha);
}

float4 ps_main(PSIn input) : SV_TARGET {
    return eval_pixel(input);
}

PSOutCoverage ps_main_coverage(PSIn input) {
    float4 c = eval_pixel(input);
    PSOutCoverage o;
    o.color = c;
    o.coverage = float4(0.0, 0.0, 0.0, c.a);
    return o;
}
)";

struct DrivingLineStateGuard {
    ID3D11DeviceContext* ctx = nullptr;
    ID3D11RenderTargetView* rtvs[D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT]{};
    ID3D11DepthStencilView* dsv = nullptr;
    UINT num_vps = D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE;
    D3D11_VIEWPORT vps[D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE]{};
    ID3D11RasterizerState* rs = nullptr;
    ID3D11BlendState* bs = nullptr;
    FLOAT bf[4]{};
    UINT sm = 0;
    ID3D11DepthStencilState* dss = nullptr;
    UINT sref = 0;
    ID3D11VertexShader* vs = nullptr;
    ID3D11GeometryShader* gs = nullptr;
    ID3D11PixelShader* ps = nullptr;
    ID3D11Buffer* vs_cb = nullptr;
    ID3D11Buffer* ps_cb = nullptr;
    ID3D11ShaderResourceView* vs_srv = nullptr;
    ID3D11ShaderResourceView* ps_srvs[2]{};
    ID3D11SamplerState* ps_samp = nullptr;
    D3D11_PRIMITIVE_TOPOLOGY topo = D3D11_PRIMITIVE_TOPOLOGY_UNDEFINED;
    ID3D11InputLayout* il = nullptr;

    explicit DrivingLineStateGuard(ID3D11DeviceContext* c) : ctx(c) {
        ctx->OMGetRenderTargets(D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT, rtvs, &dsv);
        ctx->RSGetViewports(&num_vps, vps);
        ctx->RSGetState(&rs);
        ctx->OMGetBlendState(&bs, bf, &sm);
        ctx->OMGetDepthStencilState(&dss, &sref);
        ctx->VSGetShader(&vs, nullptr, nullptr);
        ctx->GSGetShader(&gs, nullptr, nullptr);
        ctx->PSGetShader(&ps, nullptr, nullptr);
        ctx->VSGetConstantBuffers(0, 1, &vs_cb);
        ctx->PSGetConstantBuffers(0, 1, &ps_cb);
        ctx->VSGetShaderResources(0, 1, &vs_srv);
        ctx->PSGetShaderResources(1, 2, ps_srvs);
        ctx->PSGetSamplers(0, 1, &ps_samp);
        ctx->IAGetPrimitiveTopology(&topo);
        ctx->IAGetInputLayout(&il);
    }

    ~DrivingLineStateGuard() {
        ctx->OMSetRenderTargets(D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT, rtvs, dsv);
        for (auto*& r : rtvs) { if (r) r->Release(); }
        if (dsv) dsv->Release();
        ctx->RSSetViewports(num_vps, vps);
        ctx->RSSetState(rs); if (rs) rs->Release();
        ctx->OMSetBlendState(bs, bf, sm); if (bs) bs->Release();
        ctx->OMSetDepthStencilState(dss, sref); if (dss) dss->Release();
        ctx->VSSetShader(vs, nullptr, 0); if (vs) vs->Release();
        ctx->GSSetShader(gs, nullptr, 0); if (gs) gs->Release();
        ctx->PSSetShader(ps, nullptr, 0); if (ps) ps->Release();
        ctx->VSSetConstantBuffers(0, 1, &vs_cb); if (vs_cb) vs_cb->Release();
        ctx->PSSetConstantBuffers(0, 1, &ps_cb); if (ps_cb) ps_cb->Release();
        ctx->VSSetShaderResources(0, 1, &vs_srv); if (vs_srv) vs_srv->Release();
        ctx->PSSetShaderResources(1, 2, ps_srvs);
        for (auto*& s : ps_srvs) { if (s) s->Release(); }
        ctx->PSSetSamplers(0, 1, &ps_samp); if (ps_samp) ps_samp->Release();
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
    frame.audio_reactive = config.audio_reactive;
    frame.audio_pulse_length_m = config.audio_pulse_length_m;
    frame.audio_falloff_distance_m = config.audio_falloff_distance_m;
    frame.audio_intensity = config.audio_intensity;
    frame.audio_glow_intensity = config.audio_glow_intensity;
    frame.audio_lift_intensity = config.audio_lift_intensity;
    frame.audio_thread_intensity = config.audio_thread_intensity;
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
        GpuDrivingLineInstance arrow{};
        arrow.start[0] = s.start.x; arrow.start[1] = s.start.y; arrow.start[2] = s.start.z;
        arrow.end[0] = s.end.x; arrow.end[1] = s.end.y; arrow.end[2] = s.end.z;
        arrow.center_distance_m = s.center_distance_m;
        arrow.roll_rad = s.roll_rad;
        arrow.extra_lift_m = s.extra_lift_m;
        arrow.band = static_cast<std::uint32_t>(s.band);
        arrow.shape = static_cast<std::uint32_t>(s.shape);
        arrow.kind = 0u;
        frame.instances.push_back(arrow);
    }
    return frame;
}

bool Dx11DrivingLineRenderer::init(ID3D11Device* device, ID3D11DeviceContext* context, std::string* error) {
    if (initialized_) return true;
    if (!device || !context) return false;
    device_ = device;
    context_ = context;

    Microsoft::WRL::ComPtr<ID3DBlob> vs_blob, ps_blob, ps_cov_blob, err_blob;
    const std::size_t len = std::strlen(kDrivingLineShaderSource);
    if (FAILED(D3DCompile(kDrivingLineShaderSource, len, "driving_line.hlsl", nullptr, nullptr,
                          "vs_main", "vs_5_0", 0, 0, &vs_blob, &err_blob)) ||
        FAILED(D3DCompile(kDrivingLineShaderSource, len, "driving_line.hlsl", nullptr, nullptr,
                          "ps_main", "ps_5_0", 0, 0, &ps_blob, &err_blob)) ||
        FAILED(D3DCompile(kDrivingLineShaderSource, len, "driving_line.hlsl", nullptr, nullptr,
                          "ps_main_coverage", "ps_5_0", 0, 0, &ps_cov_blob, &err_blob))) {
        if (error) *error = err_blob ? static_cast<const char*>(err_blob->GetBufferPointer()) : "Driving line shader compile failed";
        shutdown();
        return false;
    }
    if (FAILED(device_->CreateVertexShader(vs_blob->GetBufferPointer(), vs_blob->GetBufferSize(), nullptr, &vs_)) ||
        FAILED(device_->CreatePixelShader(ps_blob->GetBufferPointer(), ps_blob->GetBufferSize(), nullptr, &ps_)) ||
        FAILED(device_->CreatePixelShader(ps_cov_blob->GetBufferPointer(), ps_cov_blob->GetBufferSize(), nullptr, &ps_coverage_))) {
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
    bd.IndependentBlendEnable = TRUE;
    bd.RenderTarget[0].BlendEnable = TRUE;
    bd.RenderTarget[0].SrcBlend = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    bd.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
    bd.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    bd.RenderTarget[1] = bd.RenderTarget[0];
    bd.RenderTarget[1].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALPHA;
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
    dsd.DepthEnable = FALSE;
    dsd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    if (FAILED(device_->CreateDepthStencilState(&dsd, &depth_disabled_state_))) {
        shutdown();
        return false;
    }
    dsd.DepthEnable = TRUE;
    dsd.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
    if (FAILED(device_->CreateDepthStencilState(&dsd, &depth_le_state_))) {
        shutdown();
        return false;
    }
    dsd.DepthFunc = D3D11_COMPARISON_GREATER_EQUAL;
    if (FAILED(device_->CreateDepthStencilState(&dsd, &depth_ge_state_))) {
        shutdown();
        return false;
    }

    D3D11_SAMPLER_DESC sd{};
    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
    sd.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    if (FAILED(device_->CreateSamplerState(&sd, &depth_sampler_))) {
        shutdown();
        return false;
    }

    initialized_ = true;
    return true;
}

void Dx11DrivingLineRenderer::shutdown() {
    cached_overlay_copy_srv_.Reset();
    cached_overlay_copy_.Reset();
    cached_overlay_srv_.Reset();
    cached_overlay_key_ = nullptr;
    cached_overlay_needs_copy_ = false;
    cached_depth_copy_srv_.Reset();
    cached_depth_copy_.Reset();
    cached_depth_dsv_.Reset();
    cached_depth_srv_.Reset();
    cached_depth_key_ = nullptr;
    depth_sampler_.Reset();
    depth_ge_state_.Reset();
    depth_le_state_.Reset();
    depth_disabled_state_.Reset();
    rasterizer_state_.Reset();
    blend_state_.Reset();
    instance_srv_.Reset();
    instance_buf_.Reset();
    instance_capacity_ = 0;
    params_cb_.Reset();
    ps_coverage_.Reset();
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

void Dx11DrivingLineRenderer::update_depth_views(const SceneDepthSnapshot& depth,
                                                 UINT rt_width, UINT rt_height,
                                                 ID3D11ShaderResourceView** out_srv,
                                                 ID3D11DepthStencilView** out_dsv,
                                                 ID3D11ShaderResourceView** out_overlay_srv) {
    *out_srv = nullptr;
    *out_dsv = nullptr;
    *out_overlay_srv = nullptr;
    if (!depth.valid || !depth.depth_texture) return;

    if (cached_depth_key_ != depth.depth_texture) {
        cached_depth_srv_.Reset();
        cached_depth_dsv_.Reset();
        cached_depth_copy_srv_.Reset();
        cached_depth_copy_.Reset();
        cached_depth_key_ = depth.depth_texture;
        D3D11_TEXTURE2D_DESC td{};
        depth.depth_texture->GetDesc(&td);
        cached_depth_w_ = td.Width;
        cached_depth_h_ = td.Height;
        cached_depth_samples_ = td.SampleDesc.Count;

        if ((td.BindFlags & D3D11_BIND_SHADER_RESOURCE) && td.SampleDesc.Count == 1) {
            const DXGI_FORMAT srv_fmt = depth_srv_format(td.Format);
            if (srv_fmt != DXGI_FORMAT_UNKNOWN) {
                D3D11_SHADER_RESOURCE_VIEW_DESC srvd{};
                srvd.Format = srv_fmt;
                srvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
                srvd.Texture2D.MipLevels = 1;
                device_->CreateShaderResourceView(depth.depth_texture, &srvd, &cached_depth_srv_);
            }
        }
        if (td.BindFlags & D3D11_BIND_DEPTH_STENCIL) {
            const DXGI_FORMAT dsv_fmt = depth_dsv_format(td.Format);
            if (dsv_fmt != DXGI_FORMAT_UNKNOWN) {
                D3D11_DEPTH_STENCIL_VIEW_DESC dsvd{};
                dsvd.Format = dsv_fmt;
                dsvd.ViewDimension = td.SampleDesc.Count > 1 ? D3D11_DSV_DIMENSION_TEXTURE2DMS : D3D11_DSV_DIMENSION_TEXTURE2D;
                dsvd.Flags = D3D11_DSV_READ_ONLY_DEPTH;
                device_->CreateDepthStencilView(depth.depth_texture, &dsvd, &cached_depth_dsv_);
            }
        }
        // If we cannot bind as SRV directly (non-typeless or missing SRV bind flag) and
        // size differs from RT, create a typeless copy target for GPU-only CopyResource.
        if (!cached_depth_srv_ && td.SampleDesc.Count == 1) {
            const DXGI_FORMAT typeless = depth_typeless_format(td.Format);
            const DXGI_FORMAT srv_fmt = depth_srv_format(td.Format);
            if (typeless != DXGI_FORMAT_UNKNOWN && srv_fmt != DXGI_FORMAT_UNKNOWN) {
                D3D11_TEXTURE2D_DESC ctd = td;
                ctd.Format = typeless;
                ctd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
                ctd.MiscFlags = 0;
                if (SUCCEEDED(device_->CreateTexture2D(&ctd, nullptr, &cached_depth_copy_))) {
                    D3D11_SHADER_RESOURCE_VIEW_DESC srvd{};
                    srvd.Format = srv_fmt;
                    srvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
                    srvd.Texture2D.MipLevels = 1;
                    device_->CreateShaderResourceView(cached_depth_copy_.Get(), &srvd, &cached_depth_copy_srv_);
                }
            }
        }
    }

    if (cached_depth_dsv_ && cached_depth_w_ == rt_width && cached_depth_h_ == rt_height && cached_depth_samples_ == 1) {
        *out_dsv = cached_depth_dsv_.Get();
    } else if (cached_depth_srv_) {
        *out_srv = cached_depth_srv_.Get();
    } else if (cached_depth_copy_ && cached_depth_copy_srv_) {
        context_->CopyResource(cached_depth_copy_.Get(), depth.depth_texture);
        *out_srv = cached_depth_copy_srv_.Get();
    }

    if (depth.overlay_depth_texture && depth.overlay_depth_texture != depth.depth_texture) {
        if (cached_overlay_key_ != depth.overlay_depth_texture) {
            cached_overlay_srv_.Reset();
            cached_overlay_copy_srv_.Reset();
            cached_overlay_copy_.Reset();
            cached_overlay_key_ = depth.overlay_depth_texture;
            cached_overlay_needs_copy_ = false;
            D3D11_TEXTURE2D_DESC td{};
            depth.overlay_depth_texture->GetDesc(&td);
            if (td.SampleDesc.Count == 1) {
                const DXGI_FORMAT srv_fmt = depth_srv_format(td.Format);
                if ((td.BindFlags & D3D11_BIND_SHADER_RESOURCE) && srv_fmt != DXGI_FORMAT_UNKNOWN) {
                    D3D11_SHADER_RESOURCE_VIEW_DESC srvd{};
                    srvd.Format = srv_fmt;
                    srvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
                    srvd.Texture2D.MipLevels = 1;
                    device_->CreateShaderResourceView(depth.overlay_depth_texture, &srvd, &cached_overlay_srv_);
                }
                if (!cached_overlay_srv_) {
                    const DXGI_FORMAT typeless = depth_typeless_format(td.Format);
                    if (typeless != DXGI_FORMAT_UNKNOWN && srv_fmt != DXGI_FORMAT_UNKNOWN) {
                        D3D11_TEXTURE2D_DESC ctd = td;
                        ctd.Format = typeless;
                        ctd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
                        ctd.MiscFlags = 0;
                        if (SUCCEEDED(device_->CreateTexture2D(&ctd, nullptr, &cached_overlay_copy_))) {
                            D3D11_SHADER_RESOURCE_VIEW_DESC srvd{};
                            srvd.Format = srv_fmt;
                            srvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
                            srvd.Texture2D.MipLevels = 1;
                            if (SUCCEEDED(device_->CreateShaderResourceView(cached_overlay_copy_.Get(), &srvd, &cached_overlay_copy_srv_))) {
                                cached_overlay_needs_copy_ = true;
                            }
                        }
                    }
                }
            }
        }
        if (cached_overlay_srv_) {
            *out_overlay_srv = cached_overlay_srv_.Get();
        } else if (cached_overlay_needs_copy_ && cached_overlay_copy_ && cached_overlay_copy_srv_) {
            context_->CopyResource(cached_overlay_copy_.Get(), depth.overlay_depth_texture);
            *out_overlay_srv = cached_overlay_copy_srv_.Get();
        }
    }
}

bool Dx11DrivingLineRenderer::render_to_rtv(ID3D11RenderTargetView* rtv,
                                            UINT width, UINT height,
                                            const DrivingLineFrame& frame,
                                            const CameraSnapshot& camera,
                                            const SceneDepthSnapshot& depth,
                                            ID3D11RenderTargetView* ui_coverage_rtv,
                                            DXGI_COLOR_SPACE_TYPE color_space) {
    if (!initialized_ || !rtv || !camera.valid || frame.instances.empty() || width == 0 || height == 0) {
        return false;
    }
    if (!ensure_instance_buffer(frame.instances.size())) return false;

    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(context_->Map(instance_buf_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
    std::memcpy(mapped.pData, frame.instances.data(), frame.instances.size() * sizeof(GpuDrivingLineInstance));
    context_->Unmap(instance_buf_.Get(), 0);

    ID3D11ShaderResourceView* depth_srv = nullptr;
    ID3D11DepthStencilView* depth_dsv = nullptr;
    ID3D11ShaderResourceView* overlay_srv = nullptr;
    update_depth_views(depth, width, height, &depth_srv, &depth_dsv, &overlay_srv);

    const bool reversed_z = depth.has_clear_depth
        ? (depth.clear_depth < 0.5f)
        : (depth.depth_func == D3D11_COMPARISON_GREATER ||
           depth.depth_func == D3D11_COMPARISON_GREATER_EQUAL);
    const bool proj_reversed_z = camera.projection.m[14] > 0.0f;

    const Mat4 view = make_view_matrix(camera.position, camera.rotation);
    Mat4 proj = camera.projection;
    // If projection Z convention disagrees with the scene depth buffer, convert Z-row.
    if (depth.valid && (proj_reversed_z != reversed_z)) {
        if (reversed_z && std::fabs(proj.m[10]) > 1e-4f) {
            // ETS2 DX11 uses infinite-far reversed-Z (z_ndc = z_near / d), whereas
            // ETS2LACameraProps supplies a finite-far standard-Z matrix (m10 = -f/(f-n),
            // m14 = -f*n/(f-n)). Recover exact z_near = |m14 / m10| so distant arrows do
            // not sink behind the road due to the finite-far offset (-n/f).
            const float z_near = std::fabs(proj.m[14] / proj.m[10]);
            proj.m[2] = 0.0f;
            proj.m[6] = 0.0f;
            proj.m[10] = 0.0f;
            proj.m[14] = z_near;
        } else {
            proj.m[2]  = proj.m[3]  - proj.m[2];
            proj.m[6]  = proj.m[7]  - proj.m[6];
            proj.m[10] = proj.m[11] - proj.m[10];
            proj.m[14] = proj.m[15] - proj.m[14];
        }
    }
    const Mat4 vp = mat4_mul(proj, view);

    if (FAILED(context_->Map(params_cb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
    DrivingLineConstants c{};
    // Transpose column-major Mat4 into row-major rows for dot(vp_row, p4) in HLSL.
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            c.vp[row * 4 + col] = vp.m[col * 4 + row];
        }
    }
    c.sector_origin[0] = static_cast<float>(camera.sector_x) * kSectorSize;
    c.sector_origin[1] = 0.0f;
    c.sector_origin[2] = static_cast<float>(camera.sector_z) * kSectorSize;
    c.inv_rt_size[0] = 1.0f / static_cast<float>(width);
    c.inv_rt_size[1] = 1.0f / static_cast<float>(height);
    c.arrow_length_m = frame.arrow_length_m;
    c.color_space_mode = classify_color_space(color_space);
    c.wave_spot_count = frame.audio_reactive ? frame.wave_spot_count : 0u;
    c.audio_pulse_length_m = frame.audio_pulse_length_m;
    c.audio_falloff_distance_m = frame.audio_falloff_distance_m;
    c.audio_intensity = frame.audio_intensity;
    c.audio_glow_intensity = frame.audio_glow_intensity;
    c.audio_lift_intensity = frame.audio_lift_intensity;
    c.audio_thread_intensity = frame.audio_thread_intensity;
    c.depth_test_mode = depth_srv ? (reversed_z ? 2u : 1u) : 0u;
    c.overlay_depth_mode = overlay_srv ? 1u : 0u;
    c.overlay_clear_depth = depth.has_clear_depth ? depth.clear_depth : (reversed_z ? 0.0f : 1.0f);
    for (std::uint32_t i = 0; i < c.wave_spot_count; ++i) {
        c.wave_spots[i][0] = frame.wave_spots[i].distance_m;
        c.wave_spots[i][1] = frame.wave_spots[i].strength;
    }
    std::memcpy(mapped.pData, &c, sizeof(c));
    context_->Unmap(params_cb_.Get(), 0);

    DrivingLineStateGuard guard(context_.Get());

    if (ui_coverage_rtv) {
        ID3D11RenderTargetView* targets[2]{rtv, ui_coverage_rtv};
        context_->OMSetRenderTargets(2, targets, depth_dsv);
    } else {
        context_->OMSetRenderTargets(1, &rtv, depth_dsv);
    }

    D3D11_VIEWPORT vp_rect{};
    vp_rect.Width = static_cast<float>(width);
    vp_rect.Height = static_cast<float>(height);
    vp_rect.MinDepth = reversed_z ? kEts2WorldMinDepth : 0.0f;
    vp_rect.MaxDepth = reversed_z ? kEts2WorldMaxDepth : 1.0f;
    context_->RSSetViewports(1, &vp_rect);

    const FLOAT bf[4]{0, 0, 0, 0};
    context_->OMSetBlendState(blend_state_.Get(), bf, 0xffffffffu);
    context_->OMSetDepthStencilState(
        depth_dsv ? (reversed_z ? depth_ge_state_.Get() : depth_le_state_.Get()) : depth_disabled_state_.Get(), 0);
    context_->RSSetState(rasterizer_state_.Get());
    context_->IASetInputLayout(nullptr);
    context_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

    context_->VSSetShader(vs_.Get(), nullptr, 0);
    context_->GSSetShader(nullptr, nullptr, 0);
    context_->PSSetShader(ui_coverage_rtv ? ps_coverage_.Get() : ps_.Get(), nullptr, 0);

    ID3D11Buffer* cb = params_cb_.Get();
    ID3D11ShaderResourceView* inst_srv = instance_srv_.Get();
    context_->VSSetConstantBuffers(0, 1, &cb);
    context_->PSSetConstantBuffers(0, 1, &cb);
    context_->VSSetShaderResources(0, 1, &inst_srv);
    if (depth_srv || overlay_srv) {
        ID3D11ShaderResourceView* srvs[2] = {depth_srv, overlay_srv};
        ID3D11SamplerState* samp = depth_sampler_.Get();
        context_->PSSetShaderResources(1, 2, srvs);
        context_->PSSetSamplers(0, 1, &samp);
    }

    context_->DrawInstanced(6, static_cast<UINT>(frame.instances.size()), 0, 0);

    ID3D11ShaderResourceView* null_srv = nullptr;
    context_->VSSetShaderResources(0, 1, &null_srv);
    if (depth_srv) {
        context_->PSSetShaderResources(1, 1, &null_srv);
    }
    return true;
}

} // namespace hud
