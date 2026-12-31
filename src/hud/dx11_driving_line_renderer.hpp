#pragma once

#include <d3d11.h>
#include <dxgi1_4.h>
#include <wrl/client.h>

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "hud/dx11_cab_capture.hpp"
#include "hud/hud_types.hpp"
#include "route/audio_wave.hpp"
#include "route/route.hpp"

namespace hud {

// Compact GPU-ready instance for a single driving-line arrow, center thread, or drift glow.
struct alignas(16) GpuDrivingLineInstance {
    float start[3]{};
    float center_distance_m = 0.0f;
    float end[3]{};
    float roll_rad = 0.0f;
    float extra_lift_m = 0.0f;
    float drift_offset_m = 0.0f;
    float intensity = 0.0f; // drift_glow_intensity (kind=1) or center_thread_intensity (shape=3)
    float pad0 = 0.0f;
    std::uint32_t band = 0;  // 0=blue, 1=green, 2=yellow, 3=red
    std::uint32_t shape = 0; // 0=full, 1=left_wing, 2=right_wing, 3=center_thread
    std::uint32_t kind = 0;  // 0=arrow/thread, 1=drift_glow
    std::uint32_t pad1 = 0;
};
static_assert(sizeof(GpuDrivingLineInstance) == 64);

struct DrivingLineFrame {
    std::vector<GpuDrivingLineInstance> instances;
    std::array<satnav::WaveSpot, satnav::TraceWave::max_active_spots> wave_spots{};
    std::uint32_t wave_spot_count = 0;
    float arrow_length_m = 0.90f;
    bool audio_reactive = false;
    float audio_pulse_length_m = 6.0f;
    float audio_falloff_distance_m = 250.0f;
    float audio_intensity = 1.0f;
    float audio_glow_intensity = 1.0f;
    float audio_lift_intensity = 1.0f;
    float audio_thread_intensity = 1.0f;
};

// Packs CPU route segments into GPU instances (zero wave math or quaternion transforms on CPU).
DrivingLineFrame build_gpu_driving_line_frame(std::span<const satnav::Segment> segments,
                                              const satnav::TraceWave& wave,
                                              const satnav::DrivingLine& config);

// Renders all 3D driving-line chevrons, split wings, center threads, drift glow,
// and audio-reactive bass waves in a single instanced DX11 draw call with depth occlusion.
class Dx11DrivingLineRenderer {
public:
    Dx11DrivingLineRenderer() = default;
    ~Dx11DrivingLineRenderer() { shutdown(); }

    Dx11DrivingLineRenderer(const Dx11DrivingLineRenderer&) = delete;
    Dx11DrivingLineRenderer& operator=(const Dx11DrivingLineRenderer&) = delete;

    bool init(ID3D11Device* device, ID3D11DeviceContext* context, std::string* error = nullptr);
    void shutdown();
    bool is_initialized() const { return initialized_; }

    // Renders the driving line onto `rtv` using `camera` for 3D projection and optional
    // `depth` for scene occlusion (via depth SRV or read-only DSV).
    bool render_to_rtv(ID3D11RenderTargetView* rtv,
                       UINT width, UINT height,
                       const DrivingLineFrame& frame,
                       const CameraSnapshot& camera,
                       const SceneDepthSnapshot& depth = {},
                       ID3D11RenderTargetView* ui_coverage_rtv = nullptr,
                       DXGI_COLOR_SPACE_TYPE color_space = DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709);

private:
    bool ensure_instance_buffer(std::size_t count);
    void update_depth_views(const SceneDepthSnapshot& depth, UINT rt_width, UINT rt_height,
                            ID3D11ShaderResourceView** out_srv,
                            ID3D11DepthStencilView** out_dsv,
                            ID3D11ShaderResourceView** out_overlay_srv);

    bool initialized_ = false;
    Microsoft::WRL::ComPtr<ID3D11Device> device_;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> context_;

    Microsoft::WRL::ComPtr<ID3D11VertexShader> vs_;
    Microsoft::WRL::ComPtr<ID3D11PixelShader> ps_;
    Microsoft::WRL::ComPtr<ID3D11PixelShader> ps_coverage_;
    Microsoft::WRL::ComPtr<ID3D11Buffer> params_cb_;
    Microsoft::WRL::ComPtr<ID3D11Buffer> instance_buf_;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> instance_srv_;
    std::size_t instance_capacity_ = 0;

    Microsoft::WRL::ComPtr<ID3D11BlendState> blend_state_;
    Microsoft::WRL::ComPtr<ID3D11RasterizerState> rasterizer_state_;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilState> depth_disabled_state_;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilState> depth_le_state_;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilState> depth_ge_state_;
    Microsoft::WRL::ComPtr<ID3D11SamplerState> depth_sampler_;

    // Cached primary depth views keyed by raw texture pointer
    ID3D11Texture2D* cached_depth_key_ = nullptr;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> cached_depth_srv_;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilView> cached_depth_dsv_;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> cached_depth_copy_;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> cached_depth_copy_srv_;
    UINT cached_depth_w_ = 0;
    UINT cached_depth_h_ = 0;
    UINT cached_depth_samples_ = 1;

    // Cached overlay depth SRV (for separate cab interior depth pass)
    ID3D11Texture2D* cached_overlay_key_ = nullptr;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> cached_overlay_srv_;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> cached_overlay_copy_;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> cached_overlay_copy_srv_;
    bool cached_overlay_needs_copy_ = false;
};

} // namespace hud
