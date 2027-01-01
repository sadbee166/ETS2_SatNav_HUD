#include "hud/dx11_windscreen_renderer.hpp"

#include <d3dcompiler.h>
#include <imgui.h>
#include <backends/imgui_impl_dx11.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>

namespace hud {

namespace {

struct QuadVertex {
    float x, y, z, w; // pre-projected clip-space SV_POSITION
    float u, v;
};

struct alignas(16) QuadConstants {
    float opacity;
    float texel_x;
    float texel_y;
    std::uint32_t color_space_mode; // 0 = SDR, 1 = HDR10/PQ (BT.2020), 2 = scRGB linear
};

struct alignas(16) GpuMountConstants {
    float head_offset[3];
    float half_width;
    float mount_rot[4]; // (x, y, z, w)
    float half_height;
    float proj_center_x;
    float proj_center_y;
    std::uint32_t has_proj_center;
};

std::uint32_t classify_color_space(DXGI_COLOR_SPACE_TYPE color_space) {
    if (color_space == DXGI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020 ||
        color_space == DXGI_COLOR_SPACE_RGB_STUDIO_G2084_NONE_P2020) {
        return 1u;
    }
    if (color_space == DXGI_COLOR_SPACE_RGB_FULL_G10_NONE_P709) {
        return 2u;
    }
    return 0u;
}

constexpr const char* kQuadShaderSource = R"(
cbuffer HudParams : register(b0) {
    float opacity;
    float texel_x;
    float texel_y;
    uint color_space_mode;
};

struct VSIn {
    float4 clip_pos : POSITION;
    float2 uv       : TEXCOORD0;
};

struct PSIn {
    float4 pos : SV_POSITION;
    float2 uv  : TEXCOORD0;
};

struct PSOutCoverage {
    float4 color    : SV_Target0;
    float4 coverage : SV_Target1;
};

PSIn vs_main(VSIn input) {
    PSIn o;
    o.pos = input.clip_pos;
    o.uv  = input.uv;
    return o;
}

Texture2D hud_tex : register(t0);
SamplerState hud_samp : register(s0);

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
    static const float hud_reference_white_nits = 203.0;
    float3 y = max(linear_rgb, 0.0) * (hud_reference_white_nits / 10000.0);
    float3 p = pow(y, m1);
    return pow((c1 + c2 * p) / (1.0 + c3 * p), m2);
}

float4 eval_hud_pixel(float2 uv, bool fg_sharp) {
    float4 c = hud_tex.Sample(hud_samp, uv);
    if (fg_sharp) {
        // Sharp dual-RTV FG path: omit the low-alpha phosphor halo and push
        // solid symbology (242/255 = 0.949) to full opacity identically on
        // SV_Target0 and SV_Target1 so DLSS-G does not bleed road motion
        // through HUD strokes.
        float a = saturate(c.a * 1.06);
        if (color_space_mode == 0u) {
            return float4(c.rgb * a, a);
        }
        float3 straight_lin = srgb_to_linear(c.rgb);
        if (color_space_mode == 1u) {
            float3 pq = linear_to_pq(rec709_to_rec2020(straight_lin));
            return float4(pq * a, a);
        }
        return float4(straight_lin * (203.0 / 80.0) * a, a);
    }

    // Subtle 4-tap combiner phosphor halo around bright avionics symbology
    float2 o = float2(texel_x, texel_y) * 1.8;
    float4 glow = 0.25 * (
        hud_tex.Sample(hud_samp, uv + float2( o.x,  0.0)) +
        hud_tex.Sample(hud_samp, uv + float2(-o.x,  0.0)) +
        hud_tex.Sample(hud_samp, uv + float2( 0.0,  o.y)) +
        hud_tex.Sample(hud_samp, uv + float2( 0.0, -o.y))
    );
    float a_raw = saturate(c.a + glow.a * 0.22);
    float a = a_raw * opacity;
    if (color_space_mode == 0u) {
        float3 rgb = c.rgb * c.a + glow.rgb * glow.a * 0.28;
        return float4(rgb * opacity, a);
    }
    float3 linear_premul = srgb_to_linear(c.rgb) * c.a + srgb_to_linear(glow.rgb) * glow.a * 0.28;
    if (color_space_mode == 1u) {
        float3 straight_lin = a_raw > 1e-4 ? (linear_premul / a_raw) : float3(0.0, 0.0, 0.0);
        float3 pq = linear_to_pq(rec709_to_rec2020(straight_lin));
        return float4(pq * a, a);
    }
    // scRGB linear (1.0 == 80 nits, scale HUD white to 203 nits)
    return float4(linear_premul * (203.0 / 80.0) * opacity, a);
}

float4 ps_main(PSIn input) : SV_TARGET {
    return eval_hud_pixel(input.uv, false);
}

PSOutCoverage ps_main_coverage(PSIn input) {
    float4 color = eval_hud_pixel(input.uv, true);
    PSOutCoverage o;
    o.color = color;
    o.coverage = float4(0.0, 0.0, 0.0, color.a);
    return o;
}
)";

constexpr const char* kGpuCabVsSource = R"(
struct PSIn {
    float4 pos : SV_POSITION;
    float2 uv  : TEXCOORD0;
};

struct GpuCabState {
    uint has_cab;
    uint has_taa;
    uint eye_aligned;
    uint eye_forward_aligned;
    uint config_revision;
    float3 eye_anchor;
    float4 view0;
    float4 view1;
    float4 view2;
    float4 view3;
    float4 clip0;
    float4 clip1;
    float4 clip2;
    float4 clip3;
    float2 taa_jitter;
    float2 pad;
};

cbuffer GpuMountParams : register(b0) {
    float3 head_offset;
    float half_width;
    float4 mount_rot; // (x, y, z, w)
    float half_height;
    float proj_center_x;
    float proj_center_y;
    uint has_proj_center;
};

StructuredBuffer<GpuCabState> g_cab_state : register(t0);

float3 rotate_by_quat(float4 q, float3 v) {
    float3 u = q.xyz;
    float3 t = 2.0 * cross(u, v);
    return v + q.w * t + cross(u, t);
}

PSIn vs_main_gpu_cab(uint vid : SV_VertexID) {
    PSIn o;
    static const float2 uvs[4] = {
        float2(0.0, 0.0),
        float2(1.0, 0.0),
        float2(0.0, 1.0),
        float2(1.0, 1.0),
    };
    o.uv = uvs[vid];
    o.pos = float4(0.0, 0.0, 0.0, 0.0);

    GpuCabState s = g_cab_state[0];
    if (s.has_cab == 0u) return o;

    float4 clip0 = s.clip0;
    float4 clip1 = s.clip1;
    float4 clip2 = s.clip2;
    float4 clip3 = s.clip3;
    if (s.has_taa != 0u) {
        clip0 -= (2.0 * s.taa_jitter.x) * clip3;
        clip1 += (2.0 * s.taa_jitter.y) * clip3;
    }
    if (has_proj_center != 0u) {
        float3 vz = s.view2.xyz;
        float inv_len2 = 1.0 / max(dot(vz, vz), 1e-8);
        float dx = proj_center_x - dot(clip0.xyz, vz) * inv_len2;
        float dy = proj_center_y - dot(clip1.xyz, vz) * inv_len2;
        clip0 += dx * s.view2;
        clip1 += dy * s.view2;
    }

    float3 anchor = s.eye_anchor + head_offset;
    float3 corners[4] = {
        float3(-half_width,  half_height, 0.0), // TL
        float3( half_width,  half_height, 0.0), // TR
        float3(-half_width, -half_height, 0.0), // BL
        float3( half_width, -half_height, 0.0), // BR
    };

    float4 clips[4];
    float min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
    bool all_in_front = true;
    [unroll]
    for (int i = 0; i < 4; ++i) {
        float3 p = anchor + rotate_by_quat(mount_rot, corners[i]);
        float4 p4 = float4(p, 1.0);
        clips[i] = float4(dot(clip0, p4), dot(clip1, p4), dot(clip2, p4), dot(clip3, p4));
        if (clips[i].w <= 0.05) all_in_front = false;
        float inv_w = 1.0 / max(clips[i].w, 0.05);
        float nx = clips[i].x * inv_w;
        float ny = clips[i].y * inv_w;
        min_x = min(min_x, nx);
        max_x = max(max_x, nx);
        min_y = min(min_y, ny);
        max_y = max(max_y, ny);
    }
    if (!all_in_front || max_x < -1.25 || min_x > 1.25 || max_y < -1.25 || min_y > 1.25) return o;
    o.pos = clips[vid];
    return o;
}
)";

// Saves and restores every D3D11 pipeline state slot touched by ImGui & quad draw.
struct D3D11StateGuard {
    ID3D11DeviceContext* ctx = nullptr;

    ID3D11RenderTargetView* rtvs[D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT]{};
    ID3D11DepthStencilView* dsv = nullptr;
    UINT num_viewports = D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE;
    D3D11_VIEWPORT viewports[D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE]{};
    UINT num_scissors = D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE;
    D3D11_RECT scissors[D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE]{};

    ID3D11RasterizerState* rs = nullptr;
    ID3D11BlendState* bs = nullptr;
    FLOAT blend_factor[4]{};
    UINT sample_mask = 0;
    ID3D11DepthStencilState* dss = nullptr;
    UINT stencil_ref = 0;

    ID3D11ShaderResourceView* ps_srv = nullptr;
    ID3D11SamplerState* ps_sampler = nullptr;
    ID3D11Buffer* ps_cb = nullptr;
    ID3D11PixelShader* ps = nullptr;
    ID3D11VertexShader* vs = nullptr;
    ID3D11GeometryShader* gs = nullptr;
    ID3D11ClassInstance* ps_instances[256]{};
    ID3D11ClassInstance* vs_instances[256]{};
    UINT ps_instances_count = 256;
    UINT vs_instances_count = 256;
    ID3D11Buffer* vs_cb = nullptr;
    ID3D11ShaderResourceView* vs_srv = nullptr;

    D3D11_PRIMITIVE_TOPOLOGY topology = D3D11_PRIMITIVE_TOPOLOGY_UNDEFINED;
    ID3D11Buffer* ib = nullptr;
    DXGI_FORMAT ib_format = DXGI_FORMAT_UNKNOWN;
    UINT ib_offset = 0;
    ID3D11Buffer* vb = nullptr;
    UINT vb_stride = 0;
    UINT vb_offset = 0;
    ID3D11InputLayout* il = nullptr;

    explicit D3D11StateGuard(ID3D11DeviceContext* c) : ctx(c) {
        ctx->OMGetRenderTargets(D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT, rtvs, &dsv);
        ctx->RSGetViewports(&num_viewports, viewports);
        ctx->RSGetScissorRects(&num_scissors, scissors);
        ctx->RSGetState(&rs);
        ctx->OMGetBlendState(&bs, blend_factor, &sample_mask);
        ctx->OMGetDepthStencilState(&dss, &stencil_ref);
        ctx->PSGetShaderResources(0, 1, &ps_srv);
        ctx->PSGetSamplers(0, 1, &ps_sampler);
        ctx->PSGetConstantBuffers(0, 1, &ps_cb);
        ctx->PSGetShader(&ps, ps_instances, &ps_instances_count);
        ctx->VSGetShader(&vs, vs_instances, &vs_instances_count);
        ctx->VSGetConstantBuffers(0, 1, &vs_cb);
        ctx->VSGetShaderResources(0, 1, &vs_srv);
        ctx->GSGetShader(&gs, nullptr, nullptr);
        ctx->IAGetPrimitiveTopology(&topology);
        ctx->IAGetIndexBuffer(&ib, &ib_format, &ib_offset);
        ctx->IAGetVertexBuffers(0, 1, &vb, &vb_stride, &vb_offset);
        ctx->IAGetInputLayout(&il);
    }

    ~D3D11StateGuard() {
        ctx->OMSetRenderTargets(D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT, rtvs, dsv);
        for (auto*& r : rtvs) { if (r) r->Release(); }
        if (dsv) dsv->Release();

        ctx->RSSetViewports(num_viewports, viewports);
        ctx->RSSetScissorRects(num_scissors, scissors);
        ctx->RSSetState(rs); if (rs) rs->Release();
        ctx->OMSetBlendState(bs, blend_factor, sample_mask); if (bs) bs->Release();
        ctx->OMSetDepthStencilState(dss, stencil_ref); if (dss) dss->Release();

        ctx->PSSetShaderResources(0, 1, &ps_srv); if (ps_srv) ps_srv->Release();
        ctx->PSSetSamplers(0, 1, &ps_sampler); if (ps_sampler) ps_sampler->Release();
        ctx->PSSetConstantBuffers(0, 1, &ps_cb); if (ps_cb) ps_cb->Release();
        ctx->PSSetShader(ps, ps_instances, ps_instances_count); if (ps) ps->Release();
        for (UINT i = 0; i < ps_instances_count; ++i) if (ps_instances[i]) ps_instances[i]->Release();
        ctx->VSSetShader(vs, vs_instances, vs_instances_count); if (vs) vs->Release();
        for (UINT i = 0; i < vs_instances_count; ++i) if (vs_instances[i]) vs_instances[i]->Release();
        ctx->VSSetConstantBuffers(0, 1, &vs_cb); if (vs_cb) vs_cb->Release();
        ctx->VSSetShaderResources(0, 1, &vs_srv); if (vs_srv) vs_srv->Release();
        ctx->GSSetShader(gs, nullptr, 0); if (gs) gs->Release();

        ctx->IASetPrimitiveTopology(topology);
        ctx->IASetIndexBuffer(ib, ib_format, ib_offset); if (ib) ib->Release();
        ctx->IASetVertexBuffers(0, 1, &vb, &vb_stride, &vb_offset); if (vb) vb->Release();
        ctx->IASetInputLayout(il); if (il) il->Release();
    }
};

} // namespace

Dx11WindscreenRenderer::~Dx11WindscreenRenderer() {
    shutdown();
}

bool Dx11WindscreenRenderer::init(ID3D11Device* device, ID3D11DeviceContext* context, std::string* error) {
    if (initialized_) return true;
    if (!device || !context) {
        if (error) *error = "Null DX11 device or context";
        return false;
    }

    device_ = device;
    context_ = context;

    if (!create_offscreen_target(error) || !create_quad_pipeline(error)) {
        shutdown();
        return false;
    }

    ImGuiContext* prev_ctx = ImGui::GetCurrentContext();
    imgui_ctx_ = ImGui::CreateContext();
    ImGui::SetCurrentContext(imgui_ctx_);

    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.LogFilename = nullptr;
    io.DisplaySize = ImVec2(static_cast<float>(kHudCanvasWidth), static_cast<float>(kHudCanvasHeight));
    fonts_ = load_hud_fonts(io);

    if (!ImGui_ImplDX11_Init(device_.Get(), context_.Get())) {
        ImGui::SetCurrentContext(prev_ctx);
        if (error) *error = "ImGui_ImplDX11_Init failed";
        shutdown();
        return false;
    }

    ImGui::SetCurrentContext(prev_ctx);
    minimap_renderer_.init(device_.Get(), context_.Get(), error);
    if (pending_minimap_) upload_pending_minimap();
    initialized_ = true;
    return true;
}

void Dx11WindscreenRenderer::shutdown() {
    if (imgui_ctx_) {
        ImGuiContext* prev_ctx = ImGui::GetCurrentContext();
        ImGui::SetCurrentContext(imgui_ctx_);
        if (initialized_) {
            ImGui_ImplDX11_Shutdown();
        }
        ImGui::DestroyContext(imgui_ctx_);
        ImGui::SetCurrentContext(prev_ctx == imgui_ctx_ ? nullptr : prev_ctx);
        imgui_ctx_ = nullptr;
    }

    minimap_renderer_.shutdown();
    cached_backbuffer_rtv_.Reset();
    cached_backbuffer_.Reset();
    hud_srv_.Reset();
    hud_rtv_.Reset();
    hud_texture_.Reset();
    media_srv_.Reset();
    media_rtv_.Reset();
    media_texture_.Reset();
    media_tex_w_ = 0;
    media_tex_h_ = 0;
    cover_art_srv_.Reset();
    cover_art_texture_.Reset();
    cover_art_w_ = 0;
    cover_art_h_ = 0;
    cover_art_generation_ = 0;
    quad_vs_.Reset();
    quad_vs_gpu_cab_.Reset();
    quad_ps_.Reset();
    quad_ps_coverage_.Reset();
    quad_layout_.Reset();
    quad_vb_.Reset();
    quad_cb_.Reset();
    mount_cb_.Reset();
    sampler_.Reset();
    blend_state_.Reset();
    rasterizer_state_.Reset();
    depth_state_.Reset();
    context_.Reset();
    device_.Reset();
    initialized_ = false;
}

void Dx11WindscreenRenderer::on_before_resize() {
    cached_backbuffer_rtv_.Reset();
    cached_backbuffer_.Reset();
}

void Dx11WindscreenRenderer::set_minimap(const Minimap* minimap, void (*logger)(const char*)) {
    minimap_logger_ = logger;
    if (pending_minimap_ == minimap) return;
    pending_minimap_ = minimap;
    if (initialized_ && minimap) upload_pending_minimap();
}

void Dx11WindscreenRenderer::upload_pending_minimap() {
    const auto begin = std::chrono::steady_clock::now();
    const bool uploaded = minimap_renderer_.upload_static_roads(*pending_minimap_);
    if (minimap_logger_) {
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - begin).count();
        const std::string message = std::string(uploaded ? "Minimap road upload completed in " : "Minimap road upload failed after ") +
                                    std::to_string(elapsed) + " ms";
        minimap_logger_(message.c_str());
    }
}

bool Dx11WindscreenRenderer::create_offscreen_target(std::string* error) {
    D3D11_TEXTURE2D_DESC td{};
    td.Width = static_cast<UINT>(kHudCanvasWidth);
    td.Height = static_cast<UINT>(kHudCanvasHeight);
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;

    if (FAILED(device_->CreateTexture2D(&td, nullptr, &hud_texture_)) ||
        FAILED(device_->CreateRenderTargetView(hud_texture_.Get(), nullptr, &hud_rtv_)) ||
        FAILED(device_->CreateShaderResourceView(hud_texture_.Get(), nullptr, &hud_srv_))) {
        if (error) *error = "Failed to create offscreen HUD render target";
        return false;
    }
    return true;
}

bool Dx11WindscreenRenderer::create_quad_pipeline(std::string* error) {
    Microsoft::WRL::ComPtr<ID3DBlob> vs_blob, vs_gpu_blob, ps_blob, ps_cov_blob, err_blob;
    const std::size_t src_len = std::strlen(kQuadShaderSource);

    if (FAILED(D3DCompile(kQuadShaderSource, src_len, "hud_quad.hlsl", nullptr, nullptr,
                          "vs_main", "vs_4_0", 0, 0, &vs_blob, &err_blob))) {
        if (error) *error = err_blob ? static_cast<const char*>(err_blob->GetBufferPointer()) : "VS compile failed";
        return false;
    }
    if (FAILED(D3DCompile(kGpuCabVsSource, std::strlen(kGpuCabVsSource), "hud_gpu_cab_vs.hlsl", nullptr, nullptr,
                          "vs_main_gpu_cab", "vs_5_0", 0, 0, &vs_gpu_blob, &err_blob))) {
        if (error) *error = err_blob ? static_cast<const char*>(err_blob->GetBufferPointer()) : "GPU cab VS compile failed";
        return false;
    }
    if (FAILED(D3DCompile(kQuadShaderSource, src_len, "hud_quad.hlsl", nullptr, nullptr,
                          "ps_main", "ps_4_0", 0, 0, &ps_blob, &err_blob))) {
        if (error) *error = err_blob ? static_cast<const char*>(err_blob->GetBufferPointer()) : "PS compile failed";
        return false;
    }
    if (FAILED(D3DCompile(kQuadShaderSource, src_len, "hud_quad.hlsl", nullptr, nullptr,
                          "ps_main_coverage", "ps_4_0", 0, 0, &ps_cov_blob, &err_blob))) {
        if (error) *error = err_blob ? static_cast<const char*>(err_blob->GetBufferPointer()) : "PS coverage compile failed";
        return false;
    }
    if (FAILED(device_->CreateVertexShader(vs_blob->GetBufferPointer(), vs_blob->GetBufferSize(), nullptr, &quad_vs_)) ||
        FAILED(device_->CreateVertexShader(vs_gpu_blob->GetBufferPointer(), vs_gpu_blob->GetBufferSize(), nullptr, &quad_vs_gpu_cab_)) ||
        FAILED(device_->CreatePixelShader(ps_blob->GetBufferPointer(), ps_blob->GetBufferSize(), nullptr, &quad_ps_)) ||
        FAILED(device_->CreatePixelShader(ps_cov_blob->GetBufferPointer(), ps_cov_blob->GetBufferSize(), nullptr, &quad_ps_coverage_))) {
        if (error) *error = "Failed to create HUD quad shaders";
        return false;
    }

    const D3D11_INPUT_ELEMENT_DESC layout[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 0,  D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 16, D3D11_INPUT_PER_VERTEX_DATA, 0},
    };
    if (FAILED(device_->CreateInputLayout(layout, 2, vs_blob->GetBufferPointer(), vs_blob->GetBufferSize(), &quad_layout_))) {
        if (error) *error = "Failed to create HUD input layout";
        return false;
    }

    D3D11_BUFFER_DESC vbd{};
    vbd.ByteWidth = sizeof(QuadVertex) * 4;
    vbd.Usage = D3D11_USAGE_DYNAMIC;
    vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(device_->CreateBuffer(&vbd, nullptr, &quad_vb_))) {
        if (error) *error = "Failed to create HUD quad vertex buffer";
        return false;
    }

    D3D11_BUFFER_DESC cbd{};
    cbd.ByteWidth = sizeof(QuadConstants);
    cbd.Usage = D3D11_USAGE_DYNAMIC;
    cbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    cbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(device_->CreateBuffer(&cbd, nullptr, &quad_cb_))) {
        if (error) *error = "Failed to create HUD constant buffer";
        return false;
    }

    D3D11_BUFFER_DESC mcbd{};
    mcbd.ByteWidth = sizeof(GpuMountConstants);
    mcbd.Usage = D3D11_USAGE_DYNAMIC;
    mcbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    mcbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(device_->CreateBuffer(&mcbd, nullptr, &mount_cb_))) {
        if (error) *error = "Failed to create HUD mount constant buffer";
        return false;
    }

    D3D11_SAMPLER_DESC sd{};
    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    sd.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    if (FAILED(device_->CreateSamplerState(&sd, &sampler_))) return false;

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
    if (FAILED(device_->CreateBlendState(&bd, &blend_state_))) return false;

    D3D11_RASTERIZER_DESC rd{};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.ScissorEnable = FALSE;
    rd.DepthClipEnable = FALSE;
    if (FAILED(device_->CreateRasterizerState(&rd, &rasterizer_state_))) return false;

    D3D11_DEPTH_STENCIL_DESC dsd{};
    dsd.DepthEnable = FALSE;
    dsd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    if (FAILED(device_->CreateDepthStencilState(&dsd, &depth_state_))) return false;

    return true;
}

namespace {
struct MinimapCallbackContext {
    Dx11MinimapRenderer* renderer = nullptr;
    const HudFrameState* state = nullptr;
    const HudPalette* palette = nullptr;
};

void minimap_imgui_callback(const ImDrawList*, const ImDrawCmd* cmd) {
    const auto* ctx = static_cast<const MinimapCallbackContext*>(cmd->UserCallbackData);
    if (!ctx || !ctx->renderer || !ctx->state || !ctx->palette) return;
    const auto& gm = ctx->state->gpu_minimap;
    std::span<const Vec2> route;
    if (gm.route_xz) route = *gm.route_xz;
    ctx->renderer->render(gm.truck_x, gm.truck_z, gm.fwd_x, gm.fwd_z,
                          route, *ctx->palette, ctx->state->dynamics.brightness);
}
} // namespace

void Dx11WindscreenRenderer::render_offscreen_pass(const HudFrameState& state, const HudPalette& palette) {
    ImGuiContext* prev_ctx = ImGui::GetCurrentContext();
    ImGui::SetCurrentContext(imgui_ctx_);

    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(static_cast<float>(kHudCanvasWidth), static_cast<float>(kHudCanvasHeight));
    io.DeltaTime = 1.0f / 60.0f;

    MinimapCallbackContext mm_ctx{&minimap_renderer_, &state, &palette};
    const bool use_gpu_minimap = state.gpu_minimap.valid && (minimap_renderer_.has_static_roads() || state.gpu_minimap.route_xz);

    ImGui_ImplDX11_NewFrame();
    ImGui::NewFrame();
    paint_hud_canvas(ImGui::GetBackgroundDrawList(), state, fonts_, palette,
                     use_gpu_minimap ? &minimap_imgui_callback : nullptr,
                     use_gpu_minimap ? &mm_ctx : nullptr);
    ImGui::Render();

    const float clear_rgba[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    ID3D11RenderTargetView* offscreen = hud_rtv_.Get();
    context_->OMSetRenderTargets(1, &offscreen, nullptr);
    context_->ClearRenderTargetView(offscreen, clear_rgba);

    D3D11_VIEWPORT hud_vp{};
    hud_vp.Width = static_cast<float>(kHudCanvasWidth);
    hud_vp.Height = static_cast<float>(kHudCanvasHeight);
    hud_vp.MaxDepth = 1.0f;
    context_->RSSetViewports(1, &hud_vp);

    ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
    ImGui::SetCurrentContext(prev_ctx);
}

bool Dx11WindscreenRenderer::ensure_media_offscreen_target(int width, int height) {
    if (media_texture_ && media_tex_w_ == width && media_tex_h_ == height) return true;
    media_srv_.Reset();
    media_rtv_.Reset();
    media_texture_.Reset();
    media_tex_w_ = 0;
    media_tex_h_ = 0;

    D3D11_TEXTURE2D_DESC td{};
    td.Width = static_cast<UINT>(width);
    td.Height = static_cast<UINT>(height);
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;

    if (FAILED(device_->CreateTexture2D(&td, nullptr, &media_texture_))) return false;
    if (FAILED(device_->CreateRenderTargetView(media_texture_.Get(), nullptr, &media_rtv_))) {
        media_texture_.Reset();
        return false;
    }
    if (FAILED(device_->CreateShaderResourceView(media_texture_.Get(), nullptr, &media_srv_))) {
        media_rtv_.Reset();
        media_texture_.Reset();
        return false;
    }
    media_tex_w_ = width;
    media_tex_h_ = height;
    return true;
}

void Dx11WindscreenRenderer::upload_cover_art_if_needed(const MediaPanelState& media) {
    if (!media.show_cover_art || !media.artwork ||
        media.artwork->width == 0 || media.artwork->height == 0 ||
        media.artwork->rgba.size() < static_cast<std::size_t>(media.artwork->width) * media.artwork->height * 4u) {
        if (cover_art_generation_ != media.art_generation) {
            cover_art_srv_.Reset();
            cover_art_texture_.Reset();
            cover_art_w_ = 0;
            cover_art_h_ = 0;
            cover_art_generation_ = media.art_generation;
        }
        return;
    }
    if (cover_art_texture_ && cover_art_generation_ == media.art_generation) {
        return;
    }

    const UINT w = media.artwork->width;
    const UINT h = media.artwork->height;
    if (!cover_art_texture_ || cover_art_w_ != w || cover_art_h_ != h) {
        cover_art_srv_.Reset();
        cover_art_texture_.Reset();
        cover_art_w_ = 0;
        cover_art_h_ = 0;

        D3D11_TEXTURE2D_DESC td{};
        td.Width = w;
        td.Height = h;
        td.MipLevels = 1;
        td.ArraySize = 1;
        td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT;
        td.BindFlags = D3D11_BIND_SHADER_RESOURCE;

        D3D11_SUBRESOURCE_DATA init_data{};
        init_data.pSysMem = media.artwork->rgba.data();
        init_data.SysMemPitch = w * 4u;

        if (FAILED(device_->CreateTexture2D(&td, &init_data, &cover_art_texture_))) return;
        if (FAILED(device_->CreateShaderResourceView(cover_art_texture_.Get(), nullptr, &cover_art_srv_))) {
            cover_art_texture_.Reset();
            return;
        }
        cover_art_w_ = w;
        cover_art_h_ = h;
    } else {
        context_->UpdateSubresource(cover_art_texture_.Get(), 0, nullptr,
                                    media.artwork->rgba.data(), w * 4u, 0);
    }
    cover_art_generation_ = media.art_generation;
}

bool Dx11WindscreenRenderer::render_media_offscreen_pass(const MediaPanelState& media, const HudPalette& palette) {
    if (!media.visible) return false;
    const int cw = (media.layout == MediaPanelLayout::landscape) ? kMediaLandscapeWidth : kMediaPortraitWidth;
    const int ch = (media.layout == MediaPanelLayout::landscape) ? kMediaLandscapeHeight : kMediaPortraitHeight;
    if (!ensure_media_offscreen_target(cw, ch)) return false;

    upload_cover_art_if_needed(media);
    const ImTextureID art_tex = (media.show_cover_art && cover_art_srv_)
        ? reinterpret_cast<ImTextureID>(cover_art_srv_.Get())
        : 0;

    ImGuiContext* prev_ctx = ImGui::GetCurrentContext();
    ImGui::SetCurrentContext(imgui_ctx_);

    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(static_cast<float>(cw), static_cast<float>(ch));
    io.DeltaTime = 1.0f / 60.0f;

    ImGui_ImplDX11_NewFrame();
    ImGui::NewFrame();
    paint_media_panel(ImGui::GetBackgroundDrawList(), cw, ch, media, fonts_, palette, art_tex);
    ImGui::Render();

    const float clear_rgba[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    ID3D11RenderTargetView* offscreen = media_rtv_.Get();
    context_->OMSetRenderTargets(1, &offscreen, nullptr);
    context_->ClearRenderTargetView(offscreen, clear_rgba);

    D3D11_VIEWPORT vp{};
    vp.Width = static_cast<float>(cw);
    vp.Height = static_cast<float>(ch);
    vp.MaxDepth = 1.0f;
    context_->RSSetViewports(1, &vp);

    ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
    ImGui::SetCurrentContext(prev_ctx);
    return true;
}

bool Dx11WindscreenRenderer::composite_quad_pass(ID3D11RenderTargetView* backbuffer_rtv,
                                                 UINT width, UINT height,
                                                 const ProjectedQuad* cpu_quad,
                                                 const GpuCabProjectionInput* gpu_cab,
                                                 float opacity,
                                                 ID3D11RenderTargetView* ui_coverage_rtv,
                                                 DXGI_COLOR_SPACE_TYPE color_space,
                                                 ID3D11ShaderResourceView* source_srv,
                                                 int source_w, int source_h) {
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (gpu_cab) {
        if (!gpu_cab->cab_state_srv) return false;
        if (FAILED(context_->Map(mount_cb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
        const Quat q = quat_from_euler_yxz(gpu_cab->mount.yaw_rad, gpu_cab->mount.pitch_rake_rad, 0.0f);
        GpuMountConstants mc{};
        mc.head_offset[0] = gpu_cab->mount.head_relative_offset.x;
        mc.head_offset[1] = gpu_cab->mount.head_relative_offset.y;
        mc.head_offset[2] = gpu_cab->mount.head_relative_offset.z;
        mc.half_width = gpu_cab->mount.width_m * 0.5f;
        mc.mount_rot[0] = q.x;
        mc.mount_rot[1] = q.y;
        mc.mount_rot[2] = q.z;
        mc.mount_rot[3] = q.w;
        mc.half_height = gpu_cab->mount.height_m * 0.5f;
        mc.proj_center_x = gpu_cab->proj_center_x;
        mc.proj_center_y = gpu_cab->proj_center_y;
        mc.has_proj_center = gpu_cab->has_proj_center ? 1u : 0u;
        std::memcpy(mapped.pData, &mc, sizeof(mc));
        context_->Unmap(mount_cb_.Get(), 0);
    } else if (cpu_quad) {
        const std::array<QuadVertex, 4> verts{{
            {cpu_quad->clip_vertices[0].x, cpu_quad->clip_vertices[0].y, cpu_quad->clip_vertices[0].z, cpu_quad->clip_vertices[0].w, 0.0f, 0.0f},
            {cpu_quad->clip_vertices[1].x, cpu_quad->clip_vertices[1].y, cpu_quad->clip_vertices[1].z, cpu_quad->clip_vertices[1].w, 1.0f, 0.0f},
            {cpu_quad->clip_vertices[3].x, cpu_quad->clip_vertices[3].y, cpu_quad->clip_vertices[3].z, cpu_quad->clip_vertices[3].w, 0.0f, 1.0f},
            {cpu_quad->clip_vertices[2].x, cpu_quad->clip_vertices[2].y, cpu_quad->clip_vertices[2].z, cpu_quad->clip_vertices[2].w, 1.0f, 1.0f},
        }};
        if (FAILED(context_->Map(quad_vb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
        std::memcpy(mapped.pData, verts.data(), sizeof(verts));
        context_->Unmap(quad_vb_.Get(), 0);
    } else {
        return false;
    }

    if (FAILED(context_->Map(quad_cb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
    QuadConstants c{};
    c.opacity = std::clamp(opacity, 0.0f, 1.0f);
    c.texel_x = 1.0f / static_cast<float>(std::max(1, source_w));
    c.texel_y = 1.0f / static_cast<float>(std::max(1, source_h));
    c.color_space_mode = classify_color_space(color_space);
    std::memcpy(mapped.pData, &c, sizeof(c));
    context_->Unmap(quad_cb_.Get(), 0);

    if (ui_coverage_rtv) {
        ID3D11RenderTargetView* targets[2]{backbuffer_rtv, ui_coverage_rtv};
        context_->OMSetRenderTargets(2, targets, nullptr);
    } else {
        context_->OMSetRenderTargets(1, &backbuffer_rtv, nullptr);
    }
    D3D11_VIEWPORT screen_vp{};
    screen_vp.Width = static_cast<float>(width);
    screen_vp.Height = static_cast<float>(height);
    screen_vp.MaxDepth = 1.0f;
    context_->RSSetViewports(1, &screen_vp);

    const FLOAT blend_factor[4] = {0, 0, 0, 0};
    context_->OMSetBlendState(blend_state_.Get(), blend_factor, 0xffffffffu);
    context_->OMSetDepthStencilState(depth_state_.Get(), 0);
    context_->RSSetState(rasterizer_state_.Get());

    context_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
    if (gpu_cab) {
        context_->IASetInputLayout(nullptr);
        ID3D11Buffer* null_vb = nullptr;
        UINT zero = 0;
        context_->IASetVertexBuffers(0, 1, &null_vb, &zero, &zero);
        context_->VSSetShader(quad_vs_gpu_cab_.Get(), nullptr, 0);
        ID3D11Buffer* mcb = mount_cb_.Get();
        context_->VSSetConstantBuffers(0, 1, &mcb);
        ID3D11ShaderResourceView* cab_srv = gpu_cab->cab_state_srv;
        context_->VSSetShaderResources(0, 1, &cab_srv);
    } else {
        UINT stride = sizeof(QuadVertex);
        UINT offset = 0;
        ID3D11Buffer* vb = quad_vb_.Get();
        context_->IASetInputLayout(quad_layout_.Get());
        context_->IASetVertexBuffers(0, 1, &vb, &stride, &offset);
        context_->VSSetShader(quad_vs_.Get(), nullptr, 0);
    }
    context_->GSSetShader(nullptr, nullptr, 0);
    context_->PSSetShader(ui_coverage_rtv ? quad_ps_coverage_.Get() : quad_ps_.Get(), nullptr, 0);

    ID3D11Buffer* cb = quad_cb_.Get();
    ID3D11ShaderResourceView* srv = source_srv;
    ID3D11SamplerState* samp = sampler_.Get();
    context_->PSSetConstantBuffers(0, 1, &cb);
    context_->PSSetShaderResources(0, 1, &srv);
    context_->PSSetSamplers(0, 1, &samp);

    context_->Draw(4, 0);

    ID3D11ShaderResourceView* null_srv = nullptr;
    context_->PSSetShaderResources(0, 1, &null_srv);
    if (gpu_cab) {
        context_->VSSetShaderResources(0, 1, &null_srv);
    }
    return true;
}

bool Dx11WindscreenRenderer::render_to_rtv(ID3D11RenderTargetView* backbuffer_rtv,
                                           UINT width, UINT height,
                                           const HudFrameState& state,
                                           const ProjectedQuad& quad,
                                           float opacity,
                                           ID3D11RenderTargetView* ui_coverage_rtv,
                                           DXGI_COLOR_SPACE_TYPE color_space,
                                           const HudPalette& palette,
                                           const MediaWingRenderInput* media_wing) {
    if (!initialized_ || !backbuffer_rtv || !state.active || !quad.visible || width == 0 || height == 0) {
        return false;
    }

    D3D11StateGuard guard(context_.Get());
    render_offscreen_pass(state, palette);
    const bool draw_media = media_wing && media_wing->state && media_wing->state->visible &&
                            media_wing->cpu_quad && media_wing->cpu_quad->visible &&
                            render_media_offscreen_pass(*media_wing->state, palette);

    if (!composite_quad_pass(backbuffer_rtv, width, height, &quad, nullptr, opacity,
                             ui_coverage_rtv, color_space, hud_srv_.Get(),
                             kHudCanvasWidth, kHudCanvasHeight)) {
        return false;
    }
    if (draw_media) {
        const float media_op = std::clamp(media_wing->opacity * media_wing->state->alpha_scale, 0.0f, 1.0f);
        composite_quad_pass(backbuffer_rtv, width, height, media_wing->cpu_quad, nullptr, media_op,
                            ui_coverage_rtv, color_space, media_srv_.Get(),
                            media_tex_w_, media_tex_h_);
    }
    return true;
}

bool Dx11WindscreenRenderer::render_to_rtv_gpu_cab(ID3D11RenderTargetView* backbuffer_rtv,
                                                   UINT width, UINT height,
                                                   const HudFrameState& state,
                                                   const GpuCabProjectionInput& gpu_cab,
                                                   float opacity,
                                                   ID3D11RenderTargetView* ui_coverage_rtv,
                                                   DXGI_COLOR_SPACE_TYPE color_space,
                                                   const HudPalette& palette,
                                                   const MediaWingRenderInput* media_wing) {
    if (!initialized_ || !backbuffer_rtv || !state.active || !gpu_cab.cab_state_srv || width == 0 || height == 0) {
        return false;
    }

    D3D11StateGuard guard(context_.Get());
    render_offscreen_pass(state, palette);
    const bool draw_media = media_wing && media_wing->state && media_wing->state->visible &&
                            render_media_offscreen_pass(*media_wing->state, palette);

    if (!composite_quad_pass(backbuffer_rtv, width, height, nullptr, &gpu_cab, opacity,
                             ui_coverage_rtv, color_space, hud_srv_.Get(),
                             kHudCanvasWidth, kHudCanvasHeight)) {
        return false;
    }
    if (draw_media) {
        GpuCabProjectionInput wing_gpu = gpu_cab;
        wing_gpu.mount = media_wing->gpu_mount;
        const float media_op = std::clamp(media_wing->opacity * media_wing->state->alpha_scale, 0.0f, 1.0f);
        composite_quad_pass(backbuffer_rtv, width, height, nullptr, &wing_gpu, media_op,
                            ui_coverage_rtv, color_space, media_srv_.Get(),
                            media_tex_w_, media_tex_h_);
    }
    return true;
}

bool Dx11WindscreenRenderer::ensure_swapchain_rtv(IDXGISwapChain* swap_chain, UINT& width, UINT& height, std::string* error) {
    if (!swap_chain) return false;

    DXGI_SWAP_CHAIN_DESC desc{};
    if (FAILED(swap_chain->GetDesc(&desc))) {
        if (error) *error = "Could not read HUD swapchain description";
        return false;
    }
    width = desc.BufferDesc.Width;
    height = desc.BufferDesc.Height;

    if (!initialized_) {
        Microsoft::WRL::ComPtr<ID3D11Device> dev;
        Microsoft::WRL::ComPtr<ID3D11DeviceContext> ctx;
        if (FAILED(swap_chain->GetDevice(__uuidof(ID3D11Device), reinterpret_cast<void**>(dev.GetAddressOf())))) {
            if (error) *error = "Could not obtain HUD swapchain DX11 device";
            return false;
        }
        dev->GetImmediateContext(&ctx);
        if (!init(dev.Get(), ctx.Get(), error)) return false;
    }

    UINT buffer_index = 0;
    Microsoft::WRL::ComPtr<IDXGISwapChain3> swap_chain3;
    if (SUCCEEDED(swap_chain->QueryInterface(__uuidof(IDXGISwapChain3),
                                             reinterpret_cast<void**>(swap_chain3.GetAddressOf())))) {
        buffer_index = swap_chain3->GetCurrentBackBufferIndex();
    }
    Microsoft::WRL::ComPtr<ID3D11Texture2D> backbuffer;
    if (FAILED(swap_chain->GetBuffer(buffer_index, __uuidof(ID3D11Texture2D),
                                     reinterpret_cast<void**>(backbuffer.GetAddressOf())))) {
        if (error) *error = "Could not obtain HUD swapchain backbuffer";
        return false;
    }
    if (!cached_backbuffer_rtv_ || cached_backbuffer_.Get() != backbuffer.Get()) {
        cached_backbuffer_rtv_.Reset();
        cached_backbuffer_ = backbuffer;
        if (FAILED(device_->CreateRenderTargetView(backbuffer.Get(), nullptr, &cached_backbuffer_rtv_))) {
            cached_backbuffer_.Reset();
            if (error) *error = "Could not create HUD backbuffer render target";
            return false;
        }
    }
    return true;
}

bool Dx11WindscreenRenderer::render_to_swapchain(IDXGISwapChain* swap_chain,
                                                 const HudFrameState& state,
                                                 const ProjectedQuad& quad,
                                                 float opacity, std::string* error,
                                                 ID3D11RenderTargetView* ui_coverage_rtv,
                                                 DXGI_COLOR_SPACE_TYPE color_space,
                                                 const HudPalette& palette,
                                                 const MediaWingRenderInput* media_wing) {
    UINT width = 0, height = 0;
    if (!ensure_swapchain_rtv(swap_chain, width, height, error)) return false;
    if (!render_to_rtv(cached_backbuffer_rtv_.Get(), width, height,
                       state, quad, opacity, ui_coverage_rtv, color_space, palette, media_wing)) {
        if (error) *error = "HUD render pass failed";
        return false;
    }
    return true;
}

bool Dx11WindscreenRenderer::render_to_swapchain_gpu_cab(IDXGISwapChain* swap_chain,
                                                         const HudFrameState& state,
                                                         const GpuCabProjectionInput& gpu_cab,
                                                         float opacity, std::string* error,
                                                         ID3D11RenderTargetView* ui_coverage_rtv,
                                                         DXGI_COLOR_SPACE_TYPE color_space,
                                                         const HudPalette& palette,
                                                         const MediaWingRenderInput* media_wing) {
    UINT width = 0, height = 0;
    if (!ensure_swapchain_rtv(swap_chain, width, height, error)) return false;
    if (!render_to_rtv_gpu_cab(cached_backbuffer_rtv_.Get(), width, height,
                               state, gpu_cab, opacity, ui_coverage_rtv, color_space, palette, media_wing)) {
        if (error) *error = "HUD GPU cab render pass failed";
        return false;
    }
    return true;
}



} // namespace hud
