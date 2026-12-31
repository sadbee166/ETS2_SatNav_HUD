#include "hud/dx11_minimap_renderer.hpp"

#include <d3dcompiler.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "hud/hud_painter.hpp"

namespace hud {
namespace {

struct alignas(16) MinimapConstants {
    float truck_pos_xz[2];
    float truck_fwd_xz[2];
    float center_px[2];
    float scale;
    float half_width_px;
    float inv_canvas[2];
    float aa_px;
    float pad;
    float color[4];
};

constexpr const char* kMinimapShaderSource = R"(
cbuffer MinimapParams : register(b0) {
    float2 truck_pos_xz;
    float2 truck_fwd_xz;
    float2 center_px;
    float scale;
    float half_width_px;
    float2 inv_canvas;
    float aa_px;
    float _pad;
    float4 color;
};

struct VSIn {
    float4 seg : TEXCOORD0; // (ax, az, bx, bz) per-instance
    uint vid : SV_VertexID;
};

struct PSIn {
    float4 pos : SV_POSITION;
    float perp : TEXCOORD0; // [-1, +1] across line width
};

float2 to_screen_px(float2 world_xz) {
    float2 d = world_xz - truck_pos_xz;
    float2 local = float2(
        -truck_fwd_xz.y * d.x + truck_fwd_xz.x * d.y,
        -truck_fwd_xz.x * d.x - truck_fwd_xz.y * d.y
    );
    return center_px + local * scale;
}

PSIn vs_main(VSIn input) {
    PSIn o;
    float2 a = to_screen_px(input.seg.xy);
    float2 b = to_screen_px(input.seg.zw);
    float2 delta = b - a;
    float len = length(delta);
    if (len < 1e-4) {
        o.pos = float4(0.0, 0.0, 0.0, 0.0);
        o.perp = 0.0;
        return o;
    }
    float2 dir = delta / len;
    float2 normal = float2(-dir.y, dir.x);
    float hw = half_width_px + aa_px;

    // Two triangles: (0,1,2), (2,1,3)
    static const float along[6] = { 0.0, 1.0, 0.0, 0.0, 1.0, 1.0 };
    static const float side[6]  = { -1.0, -1.0, 1.0, 1.0, -1.0, 1.0 };

    float t = along[input.vid];
    float s = side[input.vid];
    float2 px = lerp(a, b, t) + normal * (s * hw);

    float2 ndc = float2(px.x * inv_canvas.x * 2.0 - 1.0,
                        1.0 - px.y * inv_canvas.y * 2.0);
    o.pos = float4(ndc, 0.0, 1.0);
    o.perp = s * (hw / max(half_width_px, 0.5));
    return o;
}

float4 ps_main(PSIn input) : SV_TARGET {
    float dist = abs(input.perp);
    float aa = aa_px / max(half_width_px, 0.5);
    float cov = 1.0 - smoothstep(1.0 - aa, 1.0 + aa, dist);
    return float4(color.rgb, color.a * cov);
}
)";

void fill_color(float out[4], RgbColor c, int alpha, float brightness) {
    out[0] = std::clamp(c.r * brightness / 255.0f, 0.0f, 1.0f);
    out[1] = std::clamp(c.g * brightness / 255.0f, 0.0f, 1.0f);
    out[2] = std::clamp(c.b * brightness / 255.0f, 0.0f, 1.0f);
    out[3] = std::clamp(alpha / 255.0f, 0.0f, 1.0f);
}

} // namespace

bool Dx11MinimapRenderer::init(ID3D11Device* device, ID3D11DeviceContext* context, std::string* error) {
    if (initialized_) return true;
    if (!device || !context) return false;
    device_ = device;
    context_ = context;

    Microsoft::WRL::ComPtr<ID3DBlob> vs_blob, ps_blob, err_blob;
    const std::size_t len = std::strlen(kMinimapShaderSource);
    if (FAILED(D3DCompile(kMinimapShaderSource, len, "minimap.hlsl", nullptr, nullptr,
                          "vs_main", "vs_5_0", 0, 0, &vs_blob, &err_blob)) ||
        FAILED(D3DCompile(kMinimapShaderSource, len, "minimap.hlsl", nullptr, nullptr,
                          "ps_main", "ps_5_0", 0, 0, &ps_blob, &err_blob))) {
        if (error) *error = err_blob ? static_cast<const char*>(err_blob->GetBufferPointer()) : "Minimap shader compile failed";
        shutdown();
        return false;
    }
    if (FAILED(device_->CreateVertexShader(vs_blob->GetBufferPointer(), vs_blob->GetBufferSize(), nullptr, &vs_)) ||
        FAILED(device_->CreatePixelShader(ps_blob->GetBufferPointer(), ps_blob->GetBufferSize(), nullptr, &ps_))) {
        shutdown();
        return false;
    }

    const D3D11_INPUT_ELEMENT_DESC desc[] = {
        {"TEXCOORD", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 0, D3D11_INPUT_PER_INSTANCE_DATA, 1},
    };
    if (FAILED(device_->CreateInputLayout(desc, 1, vs_blob->GetBufferPointer(), vs_blob->GetBufferSize(), &layout_))) {
        shutdown();
        return false;
    }

    D3D11_BUFFER_DESC cbd{};
    cbd.ByteWidth = sizeof(MinimapConstants);
    cbd.Usage = D3D11_USAGE_DYNAMIC;
    cbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    cbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(device_->CreateBuffer(&cbd, nullptr, &params_cb_))) {
        shutdown();
        return false;
    }

    // Match ImGui's straight-alpha blending into the offscreen RGBA8 HUD canvas.
    D3D11_BLEND_DESC bd{};
    bd.RenderTarget[0].BlendEnable = TRUE;
    bd.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
    bd.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    bd.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
    bd.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(device_->CreateBlendState(&bd, &blend_state_))) {
        shutdown();
        return false;
    }

    D3D11_RASTERIZER_DESC rd{};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.ScissorEnable = TRUE;
    rd.DepthClipEnable = FALSE;
    if (FAILED(device_->CreateRasterizerState(&rd, &rasterizer_state_))) {
        shutdown();
        return false;
    }

    D3D11_DEPTH_STENCIL_DESC dsd{};
    dsd.DepthEnable = FALSE;
    dsd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    if (FAILED(device_->CreateDepthStencilState(&dsd, &depth_state_))) {
        shutdown();
        return false;
    }

    initialized_ = true;
    return true;
}

void Dx11MinimapRenderer::shutdown() {
    route_vb_.Reset();
    road_vb_.Reset();
    minimap_ = nullptr;
    route_vb_capacity_ = 0;
    depth_state_.Reset();
    rasterizer_state_.Reset();
    blend_state_.Reset();
    params_cb_.Reset();
    layout_.Reset();
    ps_.Reset();
    vs_.Reset();
    context_.Reset();
    device_.Reset();
    initialized_ = false;
}

bool Dx11MinimapRenderer::upload_static_roads(const Minimap& minimap) {
    minimap_ = &minimap;
    road_vb_.Reset();
    if (!initialized_ || !device_) return false;
    const auto segs = minimap.gpu_segments();
    if (segs.empty()) return true;

    D3D11_BUFFER_DESC vbd{};
    vbd.ByteWidth = static_cast<UINT>(segs.size() * sizeof(GpuMapSegment));
    vbd.Usage = D3D11_USAGE_IMMUTABLE;
    vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    D3D11_SUBRESOURCE_DATA init{segs.data(), 0, 0};
    return SUCCEEDED(device_->CreateBuffer(&vbd, &init, &road_vb_));
}

bool Dx11MinimapRenderer::ensure_route_vb(std::size_t segment_count) {
    if (segment_count == 0) return true;
    if (route_vb_ && segment_count <= route_vb_capacity_) return true;
    const std::size_t cap = std::max<std::size_t>(segment_count, 512);
    D3D11_BUFFER_DESC vbd{};
    vbd.ByteWidth = static_cast<UINT>(cap * sizeof(GpuMapSegment));
    vbd.Usage = D3D11_USAGE_DYNAMIC;
    vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    route_vb_.Reset();
    if (FAILED(device_->CreateBuffer(&vbd, nullptr, &route_vb_))) {
        route_vb_capacity_ = 0;
        return false;
    }
    route_vb_capacity_ = cap;
    return true;
}

void Dx11MinimapRenderer::render(float truck_x, float truck_z, float fwd_x, float fwd_z,
                                 std::span<const Vec2> route_world_xz,
                                 const HudPalette& palette, float brightness) {
    if (!initialized_ || !context_) return;

    constexpr float kScale = 74.0f / MapView::half_width;
    constexpr float kCenterX = 867.0f;
    constexpr float kCenterY = 635.0f;
    const D3D11_RECT scissor{
        static_cast<LONG>(std::floor(kCenterX - MapView::half_width * kScale)),
        static_cast<LONG>(std::floor(kCenterY - MapView::ahead * kScale)),
        static_cast<LONG>(std::ceil(kCenterX + MapView::half_width * kScale)),
        static_cast<LONG>(std::ceil(kCenterY + MapView::behind * kScale)),
    };

    const FLOAT blend_factor[4]{0, 0, 0, 0};
    context_->OMSetBlendState(blend_state_.Get(), blend_factor, 0xffffffffu);
    context_->OMSetDepthStencilState(depth_state_.Get(), 0);
    context_->RSSetState(rasterizer_state_.Get());
    context_->RSSetScissorRects(1, &scissor);
    context_->IASetInputLayout(layout_.Get());
    context_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    context_->VSSetShader(vs_.Get(), nullptr, 0);
    context_->GSSetShader(nullptr, nullptr, 0);
    context_->PSSetShader(ps_.Get(), nullptr, 0);
    ID3D11Buffer* cb = params_cb_.Get();
    context_->VSSetConstantBuffers(0, 1, &cb);
    context_->PSSetConstantBuffers(0, 1, &cb);

    auto write_cb = [&](float half_width_px, RgbColor col, int alpha, float br) -> bool {
        D3D11_MAPPED_SUBRESOURCE mapped{};
        if (FAILED(context_->Map(params_cb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return false;
        MinimapConstants mc{};
        mc.truck_pos_xz[0] = truck_x;
        mc.truck_pos_xz[1] = truck_z;
        mc.truck_fwd_xz[0] = fwd_x;
        mc.truck_fwd_xz[1] = fwd_z;
        mc.center_px[0] = kCenterX;
        mc.center_px[1] = kCenterY;
        mc.scale = kScale;
        mc.half_width_px = half_width_px;
        mc.inv_canvas[0] = 1.0f / static_cast<float>(kHudCanvasWidth);
        mc.inv_canvas[1] = 1.0f / static_cast<float>(kHudCanvasHeight);
        mc.aa_px = 0.75f;
        fill_color(mc.color, col, alpha, br);
        std::memcpy(mapped.pData, &mc, sizeof(mc));
        context_->Unmap(params_cb_.Get(), 0);
        return true;
    };

    const UINT stride = sizeof(GpuMapSegment);
    const UINT offset = 0;

    // 1. Static roads (immutable GPU VB, 0 per-frame CPU projection/clipping)
    if (minimap_ && road_vb_) {
        minimap_->visible_ranges(truck_x, truck_z, visible_ranges_);
        if (!visible_ranges_.empty() && write_cb(1.1f, palette.primary_dim, 165, brightness)) {
            ID3D11Buffer* vb = road_vb_.Get();
            context_->IASetVertexBuffers(0, 1, &vb, &stride, &offset);
            for (const auto& range : visible_ranges_) {
                context_->DrawInstanced(6, range.count, 0, range.first);
            }
        }
    }

    // 2. Active route polyline (shadow + bright core)
    if (route_world_xz.size() >= 2) {
        const std::size_t seg_count = route_world_xz.size() - 1;
        if (ensure_route_vb(seg_count)) {
            route_scratch_.resize(seg_count);
            for (std::size_t i = 0; i < seg_count; ++i) {
                route_scratch_[i] = {
                    route_world_xz[i].x, route_world_xz[i].y,
                    route_world_xz[i + 1].x, route_world_xz[i + 1].y,
                };
            }
            D3D11_MAPPED_SUBRESOURCE mapped{};
            if (SUCCEEDED(context_->Map(route_vb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
                std::memcpy(mapped.pData, route_scratch_.data(), seg_count * sizeof(GpuMapSegment));
                context_->Unmap(route_vb_.Get(), 0);
                ID3D11Buffer* vb = route_vb_.Get();
                context_->IASetVertexBuffers(0, 1, &vb, &stride, &offset);
                if (write_cb(3.5f, palette.shadow, 190, 1.0f)) {
                    context_->DrawInstanced(6, static_cast<UINT>(seg_count), 0, 0);
                }
                if (write_cb(2.0f, palette.accent, 240, brightness)) {
                    context_->DrawInstanced(6, static_cast<UINT>(seg_count), 0, 0);
                }
            }
        }
    }
}

} // namespace hud
