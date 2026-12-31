#include "hud/dx11_cab_capture.hpp"

#include <d3d11_1.h>
#include <d3dcompiler.h>
#include <MinHook.h>
#include <wrl/client.h>

#include <array>
#include <atomic>
#include <cstring>
#include <mutex>
#include <sstream>
#include <vector>

namespace hud {
namespace {

using Microsoft::WRL::ComPtr;

// DXBC checksums from the ETS2 1.61 cab and native TAA shader captures.
// The checksums reside at byte offset 4 of each DXBC container.
constexpr unsigned char cab_ps[]{0xfa,0xd6,0x58,0x0e,0x77,0x4a,0x53,0xad,0x85,0x91,0x50,0x6c,0xa1,0x4d,0x5b,0xc6};
constexpr unsigned char taa_sharp_ps[]{0x8e,0x6d,0x67,0x8a,0x7f,0x85,0x2a,0xc7,0x93,0x82,0x9e,0xd5,0x50,0xc9,0x33,0x7b};
constexpr unsigned char taa_soft_ps[]{0xe9,0x53,0x6b,0x35,0xe5,0x8b,0xaa,0x00,0x0b,0x70,0x3f,0x1d,0x85,0x77,0xee,0x0a};
constexpr GUID shader_kind_key{0x3dbd04b3, 0x1766, 0x4e79, {0x99,0xd3,0x1a,0x23,0x71,0x47,0x61,0x51}};

enum class ShaderKind : unsigned char { other, cab_pixel, taa_pixel };

bool matches(const void* code, SIZE_T size, const unsigned char (&checksum)[16]) {
    return code && size >= 20 && std::memcmp(code, "DXBC", 4) == 0 &&
        std::memcmp(static_cast<const unsigned char*>(code) + 4, checksum, 16) == 0;
}

ShaderKind shader_kind_private(ID3D11DeviceChild* shader) {
    ShaderKind kind = ShaderKind::other;
    UINT size = sizeof(kind);
    if (shader) shader->GetPrivateData(shader_kind_key, &size, &kind);
    return kind;
}

constexpr const char* kCaptureComputeSource = R"(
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

cbuffer CabVsConstants : register(b0) {
    float4 vs_c[8];
};

cbuffer CabPsConstants : register(b1) {
    float4 ps_c[4];
};

cbuffer CaptureParams : register(b2) {
    uint target_config_revision;
    uint3 _pad;
};

RWStructuredBuffer<GpuCabState> g_state : register(u0);

bool close_val(float a, float b) {
    return abs(a - b) < 0.01;
}

bool valid_cab_layout(float4 v0, float4 v1, float4 v2, float4 v3,
                      float4 c0, float4 c1, float4 c3) {
    if (!close_val(dot(v0.xyz, v0.xyz), 1.0) ||
        !close_val(dot(v1.xyz, v1.xyz), 1.0) ||
        !close_val(dot(v2.xyz, v2.xyz), 1.0)) return false;
    if (!close_val(dot(v0.xyz, v1.xyz), 0.0) ||
        !close_val(dot(v0.xyz, v2.xyz), 0.0) ||
        !close_val(dot(v1.xyz, v2.xyz), 0.0)) return false;
    if (any(abs(v3 - float4(0.0, 0.0, 0.0, 1.0)) >= 0.01)) return false;
    if (any(abs(c3 + v2) >= 0.01)) return false;
    return dot(c0.xyz, v0.xyz) > 0.0 && dot(c1.xyz, v1.xyz) > 0.0 &&
           close_val(dot(c0.xyz, v1.xyz), 0.0) && close_val(dot(c1.xyz, v0.xyz), 0.0);
}

[numthreads(1, 1, 1)]
void cs_capture_cab() {
    GpuCabState s = g_state[0];
    if (s.has_cab != 0u) return;
    if (ps_c[3].x != 1.0) return;

    float4 v0 = vs_c[0];
    float4 v1 = vs_c[1];
    float4 v2 = vs_c[2];
    float4 v3 = vs_c[3];
    float4 c0 = vs_c[4];
    float4 c1 = vs_c[5];
    float4 c2 = vs_c[6];
    float4 c3 = vs_c[7];
    if (!valid_cab_layout(v0, v1, v2, v3, c0, c1, c3)) return;

    if (s.config_revision != target_config_revision) {
        s.config_revision = target_config_revision;
        s.eye_aligned = 0u;
        s.eye_forward_aligned = 0u;
    }

    float3 t = float3(v0.w, v1.w, v2.w);
    float3 eye_cab = float3(
        -(v0.x * t.x + v1.x * t.y + v2.x * t.z),
        -(v0.y * t.x + v1.y * t.y + v2.y * t.z),
        -(v0.z * t.x + v1.z * t.y + v2.z * t.z)
    );
    bool looking_forward = v2.z > 0.95;
    if (s.eye_aligned == 0u || (looking_forward && s.eye_forward_aligned == 0u)) {
        s.eye_anchor = eye_cab;
        s.eye_aligned = 1u;
        s.eye_forward_aligned = looking_forward ? 1u : 0u;
    }

    s.has_cab = 1u;
    s.view0 = v0;
    s.view1 = v1;
    s.view2 = v2;
    s.view3 = v3;
    s.clip0 = c0;
    s.clip1 = c1;
    s.clip2 = c2;
    s.clip3 = c3;
    g_state[0] = s;
}

[numthreads(1, 1, 1)]
void cs_reset_frame() {
    GpuCabState s = g_state[0];
    s.has_cab = 0u;
    s.has_taa = 0u;
    s.taa_jitter = float2(0.0, 0.0);
    g_state[0] = s;
}
)";

constexpr const char* kTaaCaptureComputeSource = R"(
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

cbuffer TaaPsConstants : register(b0) {
    float4 taa_c[9];
};

RWStructuredBuffer<GpuCabState> g_state : register(u0);

[numthreads(1, 1, 1)]
void cs_capture_taa() {
    GpuCabState s = g_state[0];
    s.taa_jitter = taa_c[8].xy;
    s.has_taa = 1u;
    g_state[0] = s;
}
)";

struct alignas(16) CaptureParams {
    std::uint32_t config_revision = 0;
    std::uint32_t pad[3]{};
};

struct GpuResources {
    ComPtr<ID3D11Device> device;
    ComPtr<ID3D11ComputeShader> cs_cab;
    ComPtr<ID3D11ComputeShader> cs_taa;
    ComPtr<ID3D11ComputeShader> cs_reset;
    ComPtr<ID3D11Buffer> state_buf;
    ComPtr<ID3D11UnorderedAccessView> state_uav;
    ComPtr<ID3D11ShaderResourceView> state_srv;
    ComPtr<ID3D11Buffer> params_cb;
    std::uint32_t uploaded_config_rev = 0xFFFFFFFFu;
    bool ready = false;

    void reset() {
        params_cb.Reset();
        state_srv.Reset();
        state_uav.Reset();
        state_buf.Reset();
        cs_reset.Reset();
        cs_taa.Reset();
        cs_cab.Reset();
        device.Reset();
        uploaded_config_rev = 0xFFFFFFFFu;
        ready = false;
    }

    bool ensure(ID3D11Device* dev) {
        if (ready && device.Get() == dev) return true;
        reset();
        if (!dev) return false;
        device = dev;

        const std::size_t len = std::strlen(kCaptureComputeSource);
        ComPtr<ID3DBlob> cab_blob, taa_blob, reset_blob;
        if (FAILED(D3DCompile(kCaptureComputeSource, len, "cab_capture.hlsl", nullptr, nullptr,
                              "cs_capture_cab", "cs_5_0", 0, 0, &cab_blob, nullptr)) ||
            FAILED(D3DCompile(kTaaCaptureComputeSource, std::strlen(kTaaCaptureComputeSource), "taa_capture.hlsl", nullptr, nullptr,
                              "cs_capture_taa", "cs_5_0", 0, 0, &taa_blob, nullptr)) ||
            FAILED(D3DCompile(kCaptureComputeSource, len, "cab_capture.hlsl", nullptr, nullptr,
                              "cs_reset_frame", "cs_5_0", 0, 0, &reset_blob, nullptr))) {
            reset();
            return false;
        }
        if (FAILED(dev->CreateComputeShader(cab_blob->GetBufferPointer(), cab_blob->GetBufferSize(), nullptr, &cs_cab)) ||
            FAILED(dev->CreateComputeShader(taa_blob->GetBufferPointer(), taa_blob->GetBufferSize(), nullptr, &cs_taa)) ||
            FAILED(dev->CreateComputeShader(reset_blob->GetBufferPointer(), reset_blob->GetBufferSize(), nullptr, &cs_reset))) {
            reset();
            return false;
        }

        GpuCabState zero_state{};
        D3D11_BUFFER_DESC sbd{};
        sbd.ByteWidth = sizeof(GpuCabState);
        sbd.Usage = D3D11_USAGE_DEFAULT;
        sbd.BindFlags = D3D11_BIND_UNORDERED_ACCESS | D3D11_BIND_SHADER_RESOURCE;
        sbd.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
        sbd.StructureByteStride = sizeof(GpuCabState);
        D3D11_SUBRESOURCE_DATA init{&zero_state, 0, 0};
        if (FAILED(dev->CreateBuffer(&sbd, &init, &state_buf))) {
            reset();
            return false;
        }

        D3D11_UNORDERED_ACCESS_VIEW_DESC uavd{};
        uavd.Format = DXGI_FORMAT_UNKNOWN;
        uavd.ViewDimension = D3D11_UAV_DIMENSION_BUFFER;
        uavd.Buffer.FirstElement = 0;
        uavd.Buffer.NumElements = 1;
        if (FAILED(dev->CreateUnorderedAccessView(state_buf.Get(), &uavd, &state_uav))) {
            reset();
            return false;
        }

        D3D11_SHADER_RESOURCE_VIEW_DESC srvd{};
        srvd.Format = DXGI_FORMAT_UNKNOWN;
        srvd.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
        srvd.Buffer.FirstElement = 0;
        srvd.Buffer.NumElements = 1;
        if (FAILED(dev->CreateShaderResourceView(state_buf.Get(), &srvd, &state_srv))) {
            reset();
            return false;
        }

        D3D11_BUFFER_DESC cbd{};
        cbd.ByteWidth = sizeof(CaptureParams);
        cbd.Usage = D3D11_USAGE_DEFAULT;
        cbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        CaptureParams init_params{};
        D3D11_SUBRESOURCE_DATA cb_init{&init_params, 0, 0};
        if (FAILED(dev->CreateBuffer(&cbd, &cb_init, &params_cb))) {
            reset();
            return false;
        }

        uploaded_config_rev = 0;
        ready = true;
        return true;
    }
};

std::mutex shader_mutex;
std::atomic<ID3D11PixelShader*> cab_ps_shader{nullptr};
std::atomic<ID3D11PixelShader*> taa_ps_shader_0{nullptr};
std::atomic<ID3D11PixelShader*> taa_ps_shader_1{nullptr};
std::atomic<bool> shader_overflow{false};

thread_local ID3D11DeviceContext* pixel_context = nullptr;
thread_local ShaderKind pixel_kind = ShaderKind::other;

std::mutex gpu_mutex;
GpuResources gpu;
ComPtr<ID3D11Texture2D> frame_depth_tex;
D3D11_TEXTURE2D_DESC frame_depth_desc{};
D3D11_COMPARISON_FUNC frame_depth_func = D3D11_COMPARISON_LESS_EQUAL;
std::atomic<bool> frame_depth_func_captured{false};
float frame_min_depth = 0.0f;
float frame_max_depth = 1.0f;
std::atomic<bool> frame_viewport_captured{false};
float frame_clear_depth = 1.0f;
bool frame_has_clear_depth = false;
std::atomic<std::uint32_t> frame_main_draws{0};
std::atomic<std::uint32_t> frame_total_main_draws{0};
std::atomic<std::uint32_t> frame_clear_count{0};

// Cached GPU-side copies taken before ClearDepthStencilView wipes the main depth target.
ComPtr<ID3D11Texture2D> snapshot_depth_tex;
D3D11_TEXTURE2D_DESC snapshot_depth_desc{};
bool frame_has_snapshot = false;

ComPtr<ID3D11Texture2D> overlay_snapshot_tex;
D3D11_TEXTURE2D_DESC overlay_snapshot_desc{};
bool frame_has_overlay_snapshot = false;

std::atomic<UINT> target_bb_width{0};
std::atomic<UINT> target_bb_height{0};

thread_local ID3D11DepthStencilView* active_dsv = nullptr;
thread_local bool active_dsv_is_main = false;

std::atomic<std::uint32_t> target_config_rev{0};
std::atomic<bool> cab_dispatched{false};
std::atomic<bool> need_taa{true};

std::vector<void*> hook_targets;
std::atomic<std::uint64_t> cab_ps_creates{}, taa_ps_creates{}, cab_dispatches{}, taa_dispatches{};

using CreatePixelShader = HRESULT(STDMETHODCALLTYPE*)(ID3D11Device*, const void*, SIZE_T, ID3D11ClassLinkage*, ID3D11PixelShader**);
using SetPixelShader = void(STDMETHODCALLTYPE*)(ID3D11DeviceContext*, ID3D11PixelShader*, ID3D11ClassInstance* const*, UINT);
using DrawIndexed = void(STDMETHODCALLTYPE*)(ID3D11DeviceContext*, UINT, UINT, INT);
using Draw = void(STDMETHODCALLTYPE*)(ID3D11DeviceContext*, UINT, UINT);
using DrawIndexedInstanced = void(STDMETHODCALLTYPE*)(ID3D11DeviceContext*, UINT, UINT, UINT, INT, UINT);
using DrawInstanced = void(STDMETHODCALLTYPE*)(ID3D11DeviceContext*, UINT, UINT, UINT, UINT);
using OMSetRenderTargetsFn = void(STDMETHODCALLTYPE*)(ID3D11DeviceContext*, UINT, ID3D11RenderTargetView* const*, ID3D11DepthStencilView*);
using OMSetRenderTargetsAndUAVsFn = void(STDMETHODCALLTYPE*)(ID3D11DeviceContext*, UINT, ID3D11RenderTargetView* const*, ID3D11DepthStencilView*, UINT, UINT, ID3D11UnorderedAccessView* const*, const UINT*);
using ClearDepthStencilViewFn = void(STDMETHODCALLTYPE*)(ID3D11DeviceContext*, ID3D11DepthStencilView*, UINT, FLOAT, UINT8);

CreatePixelShader original_create_ps = nullptr;
SetPixelShader original_set_ps = nullptr;
DrawIndexed original_draw_indexed = nullptr;
Draw original_draw = nullptr;
DrawIndexedInstanced original_draw_indexed_instanced = nullptr;
DrawInstanced original_draw_instanced = nullptr;
OMSetRenderTargetsFn original_om_set_rt = nullptr;
OMSetRenderTargetsAndUAVsFn original_om_set_rt_uav = nullptr;
ClearDepthStencilViewFn original_clear_dsv = nullptr;

DXGI_FORMAT typeless_depth_format(DXGI_FORMAT fmt) {
    switch (fmt) {
    case DXGI_FORMAT_D24_UNORM_S8_UINT:
    case DXGI_FORMAT_R24G8_TYPELESS:
        return DXGI_FORMAT_R24G8_TYPELESS;
    case DXGI_FORMAT_D32_FLOAT:
    case DXGI_FORMAT_R32_TYPELESS:
        return DXGI_FORMAT_R32_TYPELESS;
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
    case DXGI_FORMAT_R32G8X24_TYPELESS:
        return DXGI_FORMAT_R32G8X24_TYPELESS;
    case DXGI_FORMAT_D16_UNORM:
    case DXGI_FORMAT_R16_TYPELESS:
        return DXGI_FORMAT_R16_TYPELESS;
    default:
        return fmt;
    }
}

bool is_main_scene_depth_candidate(const D3D11_TEXTURE2D_DESC& td) {
    if (td.Width < 640 || td.Height < 360 || td.Width <= td.Height) return false;
    const UINT bb_w = target_bb_width.load(std::memory_order_relaxed);
    const UINT bb_h = target_bb_height.load(std::memory_order_relaxed);
    if (bb_w > 0 && bb_h > 0) {
        // Reject targets whose aspect ratio disagrees significantly with the swapchain
        // (e.g. square shadow maps or narrow mirror buffers).
        const std::int64_t lhs = static_cast<std::int64_t>(td.Width) * static_cast<std::int64_t>(bb_h);
        const std::int64_t rhs = static_cast<std::int64_t>(td.Height) * static_cast<std::int64_t>(bb_w);
        const std::int64_t tol = static_cast<std::int64_t>(bb_w) * static_cast<std::int64_t>(bb_h) / 10;
        if (std::llabs(lhs - rhs) > tol) return false;
    }
    return true;
}

bool ensure_depth_copy_texture(ID3D11Device* dev, const D3D11_TEXTURE2D_DESC& src,
                               ComPtr<ID3D11Texture2D>& dst, D3D11_TEXTURE2D_DESC& dst_desc) {
    const DXGI_FORMAT want_fmt = typeless_depth_format(src.Format);
    if (dst && dst_desc.Width == src.Width && dst_desc.Height == src.Height &&
        dst_desc.Format == want_fmt && dst_desc.SampleDesc.Count == src.SampleDesc.Count &&
        dst_desc.SampleDesc.Quality == src.SampleDesc.Quality) {
        return true;
    }
    dst.Reset();
    D3D11_TEXTURE2D_DESC td{};
    td.Width = src.Width;
    td.Height = src.Height;
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = want_fmt;
    td.SampleDesc = src.SampleDesc;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_DEPTH_STENCIL | (src.SampleDesc.Count == 1 ? D3D11_BIND_SHADER_RESOURCE : 0u);
    if (FAILED(dev->CreateTexture2D(&td, nullptr, &dst))) return false;
    dst_desc = td;
    return true;
}

// Saves and restores only the CS slots touched by our 1-thread capture dispatch.
struct ComputeStateGuard {
    ID3D11DeviceContext* ctx = nullptr;
    ID3D11DeviceContext1* ctx1 = nullptr;
    ID3D11ComputeShader* cs = nullptr;
    ID3D11Buffer* cbs[3]{};
    UINT first[3]{};
    UINT count[3]{};
    ID3D11UnorderedAccessView* uav = nullptr;

    ComputeStateGuard(ID3D11DeviceContext* c, ID3D11DeviceContext1* c1) : ctx(c), ctx1(c1) {
        ctx->CSGetShader(&cs, nullptr, nullptr);
        if (ctx1) {
            ctx1->CSGetConstantBuffers1(0, 3, cbs, first, count);
        } else {
            ctx->CSGetConstantBuffers(0, 3, cbs);
        }
        ctx->CSGetUnorderedAccessViews(0, 1, &uav);
    }

    ~ComputeStateGuard() {
        ctx->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
        if (uav) uav->Release();
        if (ctx1) {
            ctx1->CSSetConstantBuffers1(0, 3, cbs, first, count);
        } else {
            ctx->CSSetConstantBuffers(0, 3, cbs);
        }
        for (auto*& b : cbs) { if (b) b->Release(); }
        ctx->CSSetShader(cs, nullptr, 0);
        if (cs) cs->Release();
    }
};

HRESULT STDMETHODCALLTYPE create_ps(ID3D11Device* device, const void* code, SIZE_T size,
        ID3D11ClassLinkage* linkage, ID3D11PixelShader** shader) {
    const HRESULT hr = original_create_ps(device, code, size, linkage, shader);
    if (SUCCEEDED(hr) && shader && *shader) {
        ID3D11PixelShader* ptr = *shader;
        const auto kind = matches(code, size, cab_ps) ? ShaderKind::cab_pixel :
            (matches(code, size, taa_sharp_ps) || matches(code, size, taa_soft_ps)) ?
                ShaderKind::taa_pixel : ShaderKind::other;
        if (kind != ShaderKind::other) {
            std::lock_guard lock(shader_mutex);
            if (kind == ShaderKind::cab_pixel) {
                cab_ps_creates.fetch_add(1, std::memory_order_relaxed);
                auto* existing = cab_ps_shader.load(std::memory_order_relaxed);
                if (!existing || existing == ptr) {
                    cab_ps_shader.store(ptr, std::memory_order_relaxed);
                } else {
                    ptr->SetPrivateData(shader_kind_key, sizeof(kind), &kind);
                    shader_overflow.store(true, std::memory_order_release);
                }
            } else {
                taa_ps_creates.fetch_add(1, std::memory_order_relaxed);
                auto* s0 = taa_ps_shader_0.load(std::memory_order_relaxed);
                auto* s1 = taa_ps_shader_1.load(std::memory_order_relaxed);
                if (!s0 || s0 == ptr) {
                    taa_ps_shader_0.store(ptr, std::memory_order_relaxed);
                } else if (!s1 || s1 == ptr) {
                    taa_ps_shader_1.store(ptr, std::memory_order_relaxed);
                } else {
                    ptr->SetPrivateData(shader_kind_key, sizeof(kind), &kind);
                    shader_overflow.store(true, std::memory_order_release);
                }
            }
        } else if (ptr == cab_ps_shader.load(std::memory_order_relaxed) ||
                   ptr == taa_ps_shader_0.load(std::memory_order_relaxed) ||
                   ptr == taa_ps_shader_1.load(std::memory_order_relaxed)) {
            std::lock_guard lock(shader_mutex);
            if (cab_ps_shader.load(std::memory_order_relaxed) == ptr)
                cab_ps_shader.store(nullptr, std::memory_order_relaxed);
            if (taa_ps_shader_0.load(std::memory_order_relaxed) == ptr)
                taa_ps_shader_0.store(nullptr, std::memory_order_relaxed);
            if (taa_ps_shader_1.load(std::memory_order_relaxed) == ptr)
                taa_ps_shader_1.store(nullptr, std::memory_order_relaxed);
        }
    }
    return hr;
}

void STDMETHODCALLTYPE set_ps(ID3D11DeviceContext* context, ID3D11PixelShader* shader,
        ID3D11ClassInstance* const* instances, UINT count) {
    pixel_context = context;
    if (!shader) {
        pixel_kind = ShaderKind::other;
    } else if (shader == cab_ps_shader.load(std::memory_order_relaxed)) {
        pixel_kind = ShaderKind::cab_pixel;
    } else if (shader == taa_ps_shader_0.load(std::memory_order_relaxed) ||
               shader == taa_ps_shader_1.load(std::memory_order_relaxed)) {
        pixel_kind = ShaderKind::taa_pixel;
    } else if (shader_overflow.load(std::memory_order_relaxed)) {
        pixel_kind = shader_kind_private(shader);
    } else {
        pixel_kind = ShaderKind::other;
    }
    original_set_ps(context, shader, instances, count);
}

void capture_draw(ID3D11DeviceContext* context) {
    if (context->GetType() != D3D11_DEVICE_CONTEXT_IMMEDIATE) return;

    ComPtr<ID3D11Device> dev;
    context->GetDevice(&dev);
    if (!dev) return;

    ComPtr<ID3D11DeviceContext1> context1;
    context->QueryInterface(IID_PPV_ARGS(&context1));

    std::lock_guard lock(gpu_mutex);
    if (!gpu.ensure(dev.Get())) return;

    if (pixel_kind == ShaderKind::cab_pixel) {
        ComPtr<ID3D11Buffer> vs_cb, ps_cb;
        UINT vs_first = 0, vs_count = 256, ps_first = 0, ps_count = 256;
        if (context1) {
            context1->VSGetConstantBuffers1(0, 1, &vs_cb, &vs_first, &vs_count);
            context1->PSGetConstantBuffers1(0, 1, &ps_cb, &ps_first, &ps_count);
            if (!vs_cb || !ps_cb || vs_count < 8 || ps_count < 4) return;
        } else {
            context->VSGetConstantBuffers(0, 1, &vs_cb);
            context->PSGetConstantBuffers(0, 1, &ps_cb);
            if (!vs_cb || !ps_cb) return;
        }

        // Capture depth func from the cab draw if not yet recorded.
        if (!frame_depth_func_captured.load(std::memory_order_relaxed)) {
            ComPtr<ID3D11DepthStencilState> dss;
            UINT stencil_ref = 0;
            context->OMGetDepthStencilState(&dss, &stencil_ref);
            if (dss) {
                D3D11_DEPTH_STENCIL_DESC dsd{};
                dss->GetDesc(&dsd);
                frame_depth_func = dsd.DepthFunc;
                frame_depth_func_captured.store(true, std::memory_order_relaxed);
            }
        }

        const std::uint32_t rev = target_config_rev.load(std::memory_order_relaxed);
        if (gpu.uploaded_config_rev != rev) {
            CaptureParams params{rev, {}};
            context->UpdateSubresource(gpu.params_cb.Get(), 0, nullptr, &params, 0, 0);
            gpu.uploaded_config_rev = rev;
        }

        ComputeStateGuard guard(context, context1.Get());
        ID3D11Buffer* cbs[3] = {vs_cb.Get(), ps_cb.Get(), gpu.params_cb.Get()};
        if (context1) {
            UINT firsts[3] = {vs_first, ps_first, 0};
            UINT counts[3] = {vs_count, ps_count, 16};
            context1->CSSetConstantBuffers1(0, 3, cbs, firsts, counts);
        } else {
            context->CSSetConstantBuffers(0, 3, cbs);
        }
        ID3D11UnorderedAccessView* uav = gpu.state_uav.Get();
        context->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
        context->CSSetShader(gpu.cs_cab.Get(), nullptr, 0);
        context->Dispatch(1, 1, 1);

        cab_dispatched.store(true, std::memory_order_relaxed);
        cab_dispatches.fetch_add(1, std::memory_order_relaxed);
    } else if (pixel_kind == ShaderKind::taa_pixel) {
        ComPtr<ID3D11Buffer> ps_cb;
        UINT ps_first = 0, ps_count = 256;
        if (context1) {
            context1->PSGetConstantBuffers1(0, 1, &ps_cb, &ps_first, &ps_count);
            if (!ps_cb || ps_count < 9) return;
        } else {
            context->PSGetConstantBuffers(0, 1, &ps_cb);
            if (!ps_cb) return;
        }

        ComputeStateGuard guard(context, context1.Get());
        ID3D11Buffer* cb = ps_cb.Get();
        if (context1) {
            context1->CSSetConstantBuffers1(0, 1, &cb, &ps_first, &ps_count);
        } else {
            context->CSSetConstantBuffers(0, 1, &cb);
        }
        ID3D11UnorderedAccessView* uav = gpu.state_uav.Get();
        context->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
        context->CSSetShader(gpu.cs_taa.Get(), nullptr, 0);
        context->Dispatch(1, 1, 1);

        need_taa.store(false, std::memory_order_relaxed);
        taa_dispatches.fetch_add(1, std::memory_order_relaxed);
    }
}

void observe_bound_dsv(ID3D11DeviceContext* context, ID3D11DepthStencilView* dsv) {
    if (context->GetType() != D3D11_DEVICE_CONTEXT_IMMEDIATE) return;
    if (!dsv) {
        active_dsv = nullptr;
        active_dsv_is_main = false;
        return;
    }
    if (dsv == active_dsv) return;
    active_dsv = dsv;
    active_dsv_is_main = false;
    ComPtr<ID3D11Resource> res;
    dsv->GetResource(&res);
    ComPtr<ID3D11Texture2D> tex;
    if (res && SUCCEEDED(res.As(&tex)) && tex) {
        D3D11_TEXTURE2D_DESC td{};
        tex->GetDesc(&td);
        if (is_main_scene_depth_candidate(td)) {
            std::lock_guard lock(gpu_mutex);
            if (tex.Get() != snapshot_depth_tex.Get() && tex.Get() != overlay_snapshot_tex.Get()) {
                const std::uint64_t new_area = static_cast<std::uint64_t>(td.Width) * td.Height;
                const std::uint64_t cur_area = frame_depth_tex
                    ? static_cast<std::uint64_t>(frame_depth_desc.Width) * frame_depth_desc.Height : 0;
                if (!frame_depth_tex || tex.Get() == frame_depth_tex.Get() || new_area > cur_area) {
                    if (tex.Get() != frame_depth_tex.Get()) {
                        frame_depth_tex = tex;
                        frame_depth_desc = td;
                        frame_main_draws.store(0, std::memory_order_relaxed);
                        frame_total_main_draws.store(0, std::memory_order_relaxed);
                        frame_clear_count.store(0, std::memory_order_relaxed);
                        frame_viewport_captured.store(false, std::memory_order_relaxed);
                        frame_min_depth = 0.0f;
                        frame_max_depth = 1.0f;
                        frame_has_snapshot = false;
                        frame_has_overlay_snapshot = false;
                    }
                    active_dsv_is_main = true;
                }
            }
        }
    }
}

void STDMETHODCALLTYPE om_set_render_targets(ID3D11DeviceContext* context, UINT num_views,
        ID3D11RenderTargetView* const* rtvs, ID3D11DepthStencilView* dsv) {
    observe_bound_dsv(context, dsv);
    original_om_set_rt(context, num_views, rtvs, dsv);
}

void STDMETHODCALLTYPE om_set_render_targets_and_uavs(ID3D11DeviceContext* context, UINT num_rtvs,
        ID3D11RenderTargetView* const* rtvs, ID3D11DepthStencilView* dsv,
        UINT uav_start, UINT num_uavs, ID3D11UnorderedAccessView* const* uavs, const UINT* init_counts) {
    observe_bound_dsv(context, dsv);
    original_om_set_rt_uav(context, num_rtvs, rtvs, dsv, uav_start, num_uavs, uavs, init_counts);
}

void STDMETHODCALLTYPE clear_dsv(ID3D11DeviceContext* context, ID3D11DepthStencilView* dsv,
        UINT flags, FLOAT depth, UINT8 stencil) {
    if ((flags & D3D11_CLEAR_DEPTH) && dsv && context->GetType() == D3D11_DEVICE_CONTEXT_IMMEDIATE) {
        ComPtr<ID3D11Resource> res;
        dsv->GetResource(&res);
        ComPtr<ID3D11Texture2D> tex;
        if (res && SUCCEEDED(res.As(&tex)) && tex) {
            std::lock_guard lock(gpu_mutex);
            if (frame_depth_tex && tex.Get() == frame_depth_tex.Get()) {
                frame_clear_depth = depth;
                frame_has_clear_depth = true;
                frame_clear_count.fetch_add(1, std::memory_order_relaxed);
                if (frame_main_draws.load(std::memory_order_relaxed) > 0) {
                    ComPtr<ID3D11Device> dev;
                    context->GetDevice(&dev);
                    if (dev) {
                        if (!frame_has_snapshot) {
                            if (ensure_depth_copy_texture(dev.Get(), frame_depth_desc, snapshot_depth_tex, snapshot_depth_desc)) {
                                context->CopyResource(snapshot_depth_tex.Get(), frame_depth_tex.Get());
                                frame_has_snapshot = true;
                            }
                        } else {
                            if (ensure_depth_copy_texture(dev.Get(), frame_depth_desc, overlay_snapshot_tex, overlay_snapshot_desc)) {
                                context->CopyResource(overlay_snapshot_tex.Get(), frame_depth_tex.Get());
                                frame_has_overlay_snapshot = true;
                            }
                        }
                    }
                    frame_main_draws.store(0, std::memory_order_relaxed);
                }
            } else if (!frame_depth_tex) {
                D3D11_TEXTURE2D_DESC td{};
                tex->GetDesc(&td);
                if (is_main_scene_depth_candidate(td)) {
                    frame_clear_depth = depth;
                    frame_has_clear_depth = true;
                }
            }
        }
    }
    original_clear_dsv(context, dsv, flags, depth, stencil);
}

void note_main_depth_draw(ID3D11DeviceContext* context) {
    frame_main_draws.fetch_add(1, std::memory_order_relaxed);
    frame_total_main_draws.fetch_add(1, std::memory_order_relaxed);
    if (!frame_depth_func_captured.load(std::memory_order_relaxed)) {
        std::lock_guard lock(gpu_mutex);
        if (!frame_depth_func_captured.load(std::memory_order_relaxed)) {
            ComPtr<ID3D11DepthStencilState> dss;
            UINT stencil_ref = 0;
            context->OMGetDepthStencilState(&dss, &stencil_ref);
            if (dss) {
                D3D11_DEPTH_STENCIL_DESC dsd{};
                dss->GetDesc(&dsd);
                if (dsd.DepthEnable) {
                    frame_depth_func = dsd.DepthFunc;
                    frame_depth_func_captured.store(true, std::memory_order_relaxed);
                }
            }
        }
    }
    if (!frame_viewport_captured.load(std::memory_order_relaxed)) {
        UINT num_vps = 1;
        D3D11_VIEWPORT vp{};
        context->RSGetViewports(&num_vps, &vp);
        if (num_vps >= 1 && (vp.MaxDepth - vp.MinDepth) >= 0.1f && vp.MinDepth < 0.5f) {
            std::lock_guard lock(gpu_mutex);
            if (!frame_viewport_captured.load(std::memory_order_relaxed)) {
                frame_min_depth = vp.MinDepth;
                frame_max_depth = vp.MaxDepth;
                frame_viewport_captured.store(true, std::memory_order_relaxed);
            }
        }
    }
}

void STDMETHODCALLTYPE draw_indexed(ID3D11DeviceContext* context, UINT count, UINT start, INT base) {
    if (active_dsv_is_main) note_main_depth_draw(context);
    if (pixel_kind != ShaderKind::other && pixel_context == context) {
        if (pixel_kind == ShaderKind::cab_pixel ||
            (pixel_kind == ShaderKind::taa_pixel && need_taa.load(std::memory_order_relaxed))) {
            capture_draw(context);
        }
    }
    original_draw_indexed(context, count, start, base);
}

void STDMETHODCALLTYPE draw(ID3D11DeviceContext* context, UINT count, UINT start) {
    if (active_dsv_is_main) note_main_depth_draw(context);
    if (pixel_kind != ShaderKind::other && pixel_context == context) {
        if (pixel_kind == ShaderKind::cab_pixel ||
            (pixel_kind == ShaderKind::taa_pixel && need_taa.load(std::memory_order_relaxed))) {
            capture_draw(context);
        }
    }
    original_draw(context, count, start);
}

void STDMETHODCALLTYPE draw_indexed_instanced(ID3D11DeviceContext* context, UINT idx_count,
        UINT inst_count, UINT start_idx, INT base_vtx, UINT start_inst) {
    if (active_dsv_is_main) note_main_depth_draw(context);
    if (pixel_kind != ShaderKind::other && pixel_context == context) {
        if (pixel_kind == ShaderKind::cab_pixel ||
            (pixel_kind == ShaderKind::taa_pixel && need_taa.load(std::memory_order_relaxed))) {
            capture_draw(context);
        }
    }
    original_draw_indexed_instanced(context, idx_count, inst_count, start_idx, base_vtx, start_inst);
}

void STDMETHODCALLTYPE draw_instanced(ID3D11DeviceContext* context, UINT vtx_count,
        UINT inst_count, UINT start_vtx, UINT start_inst) {
    if (active_dsv_is_main) note_main_depth_draw(context);
    if (pixel_kind != ShaderKind::other && pixel_context == context) {
        if (pixel_kind == ShaderKind::cab_pixel ||
            (pixel_kind == ShaderKind::taa_pixel && need_taa.load(std::memory_order_relaxed))) {
            capture_draw(context);
        }
    }
    original_draw_instanced(context, vtx_count, inst_count, start_vtx, start_inst);
}

template<class Fn>
bool add_hook(void* object, unsigned index, Fn hook, Fn& original) {
    void* target = (*reinterpret_cast<void***>(object))[index];
    if (MH_CreateHook(target, reinterpret_cast<void*>(hook), reinterpret_cast<void**>(&original)) != MH_OK) return false;
    hook_targets.push_back(target);
    return MH_QueueEnableHook(target) == MH_OK;
}

} // namespace

bool Dx11CabCapture::install() {
    // A WARP device exposes the native D3D11 runtime methods without creating
    // a window or swapchain, so it does not enter the game's presentation hooks.
    ComPtr<ID3D11Device> device;
    ComPtr<ID3D11DeviceContext> context;
    if (FAILED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, nullptr, 0,
            D3D11_SDK_VERSION, &device, nullptr, &context))) return false;
    cab_dispatched.store(false, std::memory_order_relaxed);
    need_taa.store(true, std::memory_order_relaxed);
    if (!add_hook(device.Get(), 15, create_ps, original_create_ps) ||
        !add_hook(context.Get(), 9, set_ps, original_set_ps) ||
        !add_hook(context.Get(), 12, draw_indexed, original_draw_indexed) ||
        !add_hook(context.Get(), 13, draw, original_draw) ||
        !add_hook(context.Get(), 20, draw_indexed_instanced, original_draw_indexed_instanced) ||
        !add_hook(context.Get(), 21, draw_instanced, original_draw_instanced) ||
        !add_hook(context.Get(), 33, om_set_render_targets, original_om_set_rt) ||
        !add_hook(context.Get(), 34, om_set_render_targets_and_uavs, original_om_set_rt_uav) ||
        !add_hook(context.Get(), 53, clear_dsv, original_clear_dsv) ||
        MH_ApplyQueued() != MH_OK) {
        shutdown();
        return false;
    }
    return true;
}

void Dx11CabCapture::shutdown() {
    for (auto* target : hook_targets) MH_DisableHook(target);
    for (auto* target : hook_targets) MH_RemoveHook(target);
    hook_targets.clear();
    {
        std::lock_guard lock(gpu_mutex);
        frame_depth_tex.Reset();
        frame_depth_desc = {};
        frame_depth_func = D3D11_COMPARISON_LESS_EQUAL;
        frame_depth_func_captured.store(false, std::memory_order_relaxed);
        frame_min_depth = 0.0f;
        frame_max_depth = 1.0f;
        frame_viewport_captured.store(false, std::memory_order_relaxed);
        frame_clear_depth = 1.0f;
        frame_has_clear_depth = false;
        frame_main_draws.store(0, std::memory_order_relaxed);
        frame_total_main_draws.store(0, std::memory_order_relaxed);
        frame_clear_count.store(0, std::memory_order_relaxed);
        snapshot_depth_tex.Reset();
        snapshot_depth_desc = {};
        frame_has_snapshot = false;
        overlay_snapshot_tex.Reset();
        overlay_snapshot_desc = {};
        frame_has_overlay_snapshot = false;
        gpu.reset();
    }
    {
        std::lock_guard lock(shader_mutex);
        cab_ps_shader.store(nullptr, std::memory_order_relaxed);
        taa_ps_shader_0.store(nullptr, std::memory_order_relaxed);
        taa_ps_shader_1.store(nullptr, std::memory_order_relaxed);
        shader_overflow.store(false, std::memory_order_relaxed);
    }
    cab_dispatched.store(false, std::memory_order_relaxed);
    need_taa.store(true, std::memory_order_relaxed);
    pixel_context = nullptr;
    pixel_kind = ShaderKind::other;
    active_dsv = nullptr;
    active_dsv_is_main = false;
}

void Dx11CabCapture::set_config_revision(std::uint32_t revision) {
    target_config_rev.store(revision, std::memory_order_relaxed);
}

void Dx11CabCapture::set_backbuffer_size(UINT width, UINT height) {
    target_bb_width.store(width, std::memory_order_relaxed);
    target_bb_height.store(height, std::memory_order_relaxed);
}

bool Dx11CabCapture::has_cab_this_frame() const {
    return cab_dispatched.load(std::memory_order_relaxed);
}

ID3D11ShaderResourceView* Dx11CabCapture::state_srv() const {
    std::lock_guard lock(gpu_mutex);
    return gpu.ready ? gpu.state_srv.Get() : nullptr;
}

SceneDepthSnapshot Dx11CabCapture::scene_depth() const {
    std::lock_guard lock(gpu_mutex);
    SceneDepthSnapshot snap{};
    snap.depth_func = frame_depth_func;
    snap.clear_depth = frame_clear_depth;
    snap.has_clear_depth = frame_has_clear_depth;
    snap.min_depth = frame_min_depth;
    snap.max_depth = frame_max_depth;
    snap.has_viewport_depth = frame_viewport_captured.load(std::memory_order_relaxed);
    snap.main_draw_count = frame_total_main_draws.load(std::memory_order_relaxed);
    snap.clear_count = frame_clear_count.load(std::memory_order_relaxed);

    if (frame_has_snapshot && snapshot_depth_tex) {
        snap.depth_texture = snapshot_depth_tex.Get();
        snap.width = snapshot_depth_desc.Width;
        snap.height = snapshot_depth_desc.Height;
        snap.format = snapshot_depth_desc.Format;
        snap.sample_count = snapshot_depth_desc.SampleDesc.Count;
        snap.bind_flags = snapshot_depth_desc.BindFlags;
        snap.copied_before_clear = true;
        if (frame_has_overlay_snapshot && overlay_snapshot_tex) {
            snap.overlay_depth_texture = overlay_snapshot_tex.Get();
        } else if (frame_main_draws.load(std::memory_order_relaxed) > 0 && frame_depth_tex) {
            snap.overlay_depth_texture = frame_depth_tex.Get();
        }
        snap.valid = true;
    } else if (frame_depth_tex) {
        snap.depth_texture = frame_depth_tex.Get();
        snap.width = frame_depth_desc.Width;
        snap.height = frame_depth_desc.Height;
        snap.format = frame_depth_desc.Format;
        snap.sample_count = frame_depth_desc.SampleDesc.Count;
        snap.bind_flags = frame_depth_desc.BindFlags;
        snap.valid = true;
    }
    return snap;
}

void Dx11CabCapture::end_frame(ID3D11DeviceContext* context) {
    std::lock_guard lock(gpu_mutex);
    frame_depth_tex.Reset();
    frame_depth_desc = {};
    frame_depth_func_captured.store(false, std::memory_order_relaxed);
    frame_min_depth = 0.0f;
    frame_max_depth = 1.0f;
    frame_viewport_captured.store(false, std::memory_order_relaxed);
    frame_has_clear_depth = false;
    frame_main_draws.store(0, std::memory_order_relaxed);
    frame_total_main_draws.store(0, std::memory_order_relaxed);
    frame_clear_count.store(0, std::memory_order_relaxed);
    frame_has_snapshot = false;
    frame_has_overlay_snapshot = false;
    active_dsv = nullptr;
    active_dsv_is_main = false;
    cab_dispatched.store(false, std::memory_order_relaxed);
    need_taa.store(true, std::memory_order_relaxed);
    if (!gpu.ready) return;

    ComPtr<ID3D11DeviceContext> imm;
    if (!context && gpu.device) {
        gpu.device->GetImmediateContext(&imm);
        context = imm.Get();
    }
    if (!context) return;

    ComPtr<ID3D11DeviceContext1> context1;
    context->QueryInterface(IID_PPV_ARGS(&context1));
    ComputeStateGuard guard(context, context1.Get());
    ID3D11UnorderedAccessView* uav = gpu.state_uav.Get();
    context->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
    context->CSSetShader(gpu.cs_reset.Get(), nullptr, 0);
    context->Dispatch(1, 1, 1);
}

std::optional<CabTransform> Dx11CabCapture::readback_for_test(ID3D11DeviceContext* context) {
    std::lock_guard lock(gpu_mutex);
    if (!context || !gpu.ready) return std::nullopt;
    D3D11_BUFFER_DESC desc{};
    desc.ByteWidth = sizeof(GpuCabState);
    desc.Usage = D3D11_USAGE_STAGING;
    desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    ComPtr<ID3D11Buffer> staging;
    if (FAILED(gpu.device->CreateBuffer(&desc, nullptr, &staging))) return std::nullopt;
    context->CopyResource(staging.Get(), gpu.state_buf.Get());
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(context->Map(staging.Get(), 0, D3D11_MAP_READ, 0, &mapped))) return std::nullopt;
    GpuCabState state{};
    std::memcpy(&state, mapped.pData, sizeof(state));
    context->Unmap(staging.Get(), 0);
    if (!state.has_cab) return std::nullopt;
    CabTransform result{};
    std::memcpy(result.model_to_view.data(), state.model_to_view, sizeof(state.model_to_view));
    std::memcpy(result.model_to_clip.data(), state.model_to_clip, sizeof(state.model_to_clip));
    if (state.has_taa) {
        for (unsigned i = 0; i < 4; ++i) {
            result.model_to_clip[i] -= 2.0f * state.taa_jitter[0] * result.model_to_clip[12 + i];
            result.model_to_clip[4 + i] += 2.0f * state.taa_jitter[1] * result.model_to_clip[12 + i];
        }
    }
    return result;
}

std::string Dx11CabCapture::diagnostics() const {
    std::ostringstream out;
    out << "HUD GPU capture: created(cabPS,taaPS)="
        << cab_ps_creates.load(std::memory_order_relaxed) << ','
        << taa_ps_creates.load(std::memory_order_relaxed)
        << " dispatches(cab,taa)="
        << cab_dispatches.load(std::memory_order_relaxed) << ','
        << taa_dispatches.load(std::memory_order_relaxed);
    return out.str();
}

} // namespace hud
