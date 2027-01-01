#pragma once

#include <d3d11.h>
#include <wrl/client.h>

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "hud/hud_types.hpp"
#include "route/audio_wave.hpp"
#include "route/route.hpp"

namespace hud {

// Compact GPU-ready instance for a single 3D driving-line arrow, stroke, point, pylon, center thread, or drift glow.
struct alignas(16) GpuDrivingLineInstance {
    float start[3]{};
    float center_distance_m = 0.0f;
    float end[3]{};
    float roll_rad = 0.0f;
    float extra_lift_m = 0.0f;
    float drift_offset_m = 0.0f;
    float intensity = 1.0f; // drift_glow_intensity (kind=1), center_thread_intensity (shape=3), or brightness
    float width_scale = 1.0f;
    float length_scale = 1.0f;
    float audio_glow_weight = 1.0f;
    float audio_lift_weight = 1.0f;
    float audio_width_weight = 1.0f;
    float pitch_rad = 0.0f;
    float thickness_m = 0.0f;
    float start_lift_m = 0.0f;
    float end_lift_m = 0.0f;
    std::uint32_t band = 0;  // 0=blue, 1=green, 2=yellow, 3=red
    std::uint32_t shape = 0; // 0=full, 1=left_wing, 2=right_wing, 3=center_thread, 5=stroke, 6=point, 7=pylon
    std::uint32_t kind = 0;  // 0=guide/thread, 1=drift_glow
    std::uint32_t flags = 0; // bit 0=hinge_inner, bit 1=use_segment_length, bit 2=extruded_bar, bit 3=ground_tether, bit 4=transverse
};
static_assert(sizeof(GpuDrivingLineInstance) == 96);

struct DrivingLineFrame {
    std::vector<GpuDrivingLineInstance> instances;
    std::array<satnav::WaveSpot, satnav::TraceWave::max_active_spots> wave_spots{};
    std::uint32_t wave_spot_count = 0;
    float arrow_length_m = 0.90f;
    float road_offset_m = 0.12f;
    float world_luminance = 0.01f;
    float lift_ceiling_m = 1.10f;
    float stereo_depth_scale = 1.0f;
    float ground_reflection = 0.45f;
    float near_taper_m = 14.0f;
    float altitude_color_shift = 0.35f;
    float normal_arrow_3d = 0.35f;
    bool audio_reactive = false;
    float audio_pulse_length_m = 6.0f;
    float audio_falloff_distance_m = 250.0f;
    float audio_intensity = 1.0f;
    float audio_glow_intensity = 1.0f;
    float audio_lift_intensity = 1.0f;
    float audio_thread_intensity = 1.0f;
    float audio_cruise_pattern_intensity = 1.0f;
    float audio_3d_intensity = 1.0f;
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

    // Draw into the active native world targets using the native VS b0 projection.
    // Caller supplies the sector-local world camera pose from the current frame.
    bool render_world(const DrivingLineFrame& frame, const CameraSnapshot& camera);

private:
    bool ensure_instance_buffer(std::size_t count);

    bool initialized_ = false;
    Microsoft::WRL::ComPtr<ID3D11Device> device_;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> context_;

    Microsoft::WRL::ComPtr<ID3D11VertexShader> vs_;
    Microsoft::WRL::ComPtr<ID3D11PixelShader> ps_;
    Microsoft::WRL::ComPtr<ID3D11Buffer> params_cb_;
    Microsoft::WRL::ComPtr<ID3D11Buffer> instance_buf_;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> instance_srv_;
    std::size_t instance_capacity_ = 0;

    Microsoft::WRL::ComPtr<ID3D11BlendState> blend_state_;
    Microsoft::WRL::ComPtr<ID3D11RasterizerState> rasterizer_state_;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilState> depth_state_;

};

} // namespace hud
