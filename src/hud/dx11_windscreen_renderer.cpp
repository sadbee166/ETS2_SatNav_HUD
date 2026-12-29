#include "hud/dx11_windscreen_renderer.hpp"

#include <d3dcompiler.h>
#include <imgui.h>
#include <backends/imgui_impl_dx11.h>

#include <algorithm>
#include <array>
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

    cached_backbuffer_rtv_.Reset();
    cached_backbuffer_.Reset();
    hud_srv_.Reset();
    hud_rtv_.Reset();
    hud_texture_.Reset();
    quad_vs_.Reset();
    quad_ps_.Reset();
    quad_ps_coverage_.Reset();
    quad_layout_.Reset();
    quad_vb_.Reset();
    quad_cb_.Reset();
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
    Microsoft::WRL::ComPtr<ID3DBlob> vs_blob, ps_blob, ps_cov_blob, err_blob;
    const std::size_t src_len = std::strlen(kQuadShaderSource);

    if (FAILED(D3DCompile(kQuadShaderSource, src_len, "hud_quad.hlsl", nullptr, nullptr,
                          "vs_main", "vs_4_0", 0, 0, &vs_blob, &err_blob))) {
        if (error) *error = err_blob ? static_cast<const char*>(err_blob->GetBufferPointer()) : "VS compile failed";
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

bool Dx11WindscreenRenderer::render_to_rtv(ID3D11RenderTargetView* backbuffer_rtv,
                                           UINT width, UINT height,
                                           const HudFrameState& state,
                                           const ProjectedQuad& quad,
                                           float opacity,
                                           ID3D11RenderTargetView* ui_coverage_rtv,
                                           DXGI_COLOR_SPACE_TYPE color_space,
                                           const HudPalette& palette) {
    if (!initialized_ || !backbuffer_rtv || !state.active || !quad.visible || width == 0 || height == 0) {
        return false;
    }

    D3D11StateGuard guard(context_.Get());

    // --- Pass 1: Render 2D avionics/racing symbology into offscreen 1280x720 RGBA texture ---
    ImGuiContext* prev_ctx = ImGui::GetCurrentContext();
    ImGui::SetCurrentContext(imgui_ctx_);

    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(static_cast<float>(kHudCanvasWidth), static_cast<float>(kHudCanvasHeight));
    io.DeltaTime = 1.0f / 60.0f;

    ImGui_ImplDX11_NewFrame();
    ImGui::NewFrame();
    paint_hud_canvas(ImGui::GetBackgroundDrawList(), state, fonts_, palette);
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

    // --- Pass 2: Composite offscreen texture onto 3D windscreen quad in game viewport ---
    // Quad triangle strip order: TL(0), TR(1), BL(3), BR(2).
    const std::array<QuadVertex, 4> verts{{
        {quad.clip_vertices[0].x, quad.clip_vertices[0].y, quad.clip_vertices[0].z, quad.clip_vertices[0].w, 0.0f, 0.0f},
        {quad.clip_vertices[1].x, quad.clip_vertices[1].y, quad.clip_vertices[1].z, quad.clip_vertices[1].w, 1.0f, 0.0f},
        {quad.clip_vertices[3].x, quad.clip_vertices[3].y, quad.clip_vertices[3].z, quad.clip_vertices[3].w, 0.0f, 1.0f},
        {quad.clip_vertices[2].x, quad.clip_vertices[2].y, quad.clip_vertices[2].z, quad.clip_vertices[2].w, 1.0f, 1.0f},
    }};

    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(context_->Map(quad_vb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
    std::memcpy(mapped.pData, verts.data(), sizeof(verts));
    context_->Unmap(quad_vb_.Get(), 0);

    if (FAILED(context_->Map(quad_cb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
    QuadConstants c{};
    c.opacity = std::clamp(opacity, 0.0f, 1.0f);
    c.texel_x = 1.0f / static_cast<float>(kHudCanvasWidth);
    c.texel_y = 1.0f / static_cast<float>(kHudCanvasHeight);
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

    UINT stride = sizeof(QuadVertex);
    UINT offset = 0;
    ID3D11Buffer* vb = quad_vb_.Get();
    context_->IASetInputLayout(quad_layout_.Get());
    context_->IASetVertexBuffers(0, 1, &vb, &stride, &offset);
    context_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);

    context_->VSSetShader(quad_vs_.Get(), nullptr, 0);
    context_->GSSetShader(nullptr, nullptr, 0);
    context_->PSSetShader(ui_coverage_rtv ? quad_ps_coverage_.Get() : quad_ps_.Get(), nullptr, 0);

    ID3D11Buffer* cb = quad_cb_.Get();
    ID3D11ShaderResourceView* srv = hud_srv_.Get();
    ID3D11SamplerState* samp = sampler_.Get();
    context_->PSSetConstantBuffers(0, 1, &cb);
    context_->PSSetShaderResources(0, 1, &srv);
    context_->PSSetSamplers(0, 1, &samp);

    context_->Draw(4, 0);

    // Unbind SRV so next frame's offscreen RTV bind doesn't trigger a D3D11 debug warning.
    ID3D11ShaderResourceView* null_srv = nullptr;
    context_->PSSetShaderResources(0, 1, &null_srv);
    return true;
}

bool Dx11WindscreenRenderer::render_to_swapchain(IDXGISwapChain* swap_chain,
                                                 const HudFrameState& state,
                                                 const ProjectedQuad& quad,
                                                 float opacity, std::string* error,
                                                 ID3D11RenderTargetView* ui_coverage_rtv,
                                                 DXGI_COLOR_SPACE_TYPE color_space,
                                                 const HudPalette& palette) {
    if (!swap_chain) return false;

    DXGI_SWAP_CHAIN_DESC desc{};
    if (FAILED(swap_chain->GetDesc(&desc))) {
        if (error) *error = "Could not read HUD swapchain description";
        return false;
    }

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

    if (!render_to_rtv(cached_backbuffer_rtv_.Get(), desc.BufferDesc.Width, desc.BufferDesc.Height,
                       state, quad, opacity, ui_coverage_rtv, color_space, palette)) {
        if (error) *error = "HUD render pass failed";
        return false;
    }
    return true;
}

} // namespace hud
