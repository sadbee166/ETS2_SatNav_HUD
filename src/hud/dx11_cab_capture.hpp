#pragma once

#include <d3d11.h>
#include <cstdint>
#include <string>

#include "hud/cab_frame_capture.hpp"

namespace hud {

// GPU-resident cab & TAA matrix state written by the 1-thread capture compute shader
// and read directly by the windscreen quad vertex shader (no CPU readback).
struct alignas(16) GpuCabState {
    std::uint32_t has_cab = 0;
    std::uint32_t has_taa = 0;
    std::uint32_t eye_aligned = 0;
    std::uint32_t eye_forward_aligned = 0;

    std::uint32_t config_revision = 0;
    float eye_anchor[3]{};

    float model_to_view[16]{};
    float model_to_clip[16]{};

    float taa_jitter[2]{};
    float pad[2]{};
};
static_assert(sizeof(GpuCabState) == 176);

struct SceneDepthSnapshot {
    ID3D11Texture2D* depth_texture = nullptr;         // non-owning, valid until end_frame()
    ID3D11Texture2D* overlay_depth_texture = nullptr; // optional second depth pass (e.g. cab after depth clear)
    D3D11_COMPARISON_FUNC depth_func = D3D11_COMPARISON_LESS_EQUAL;
    float clear_depth = 1.0f;
    bool has_clear_depth = false;
    float min_depth = 0.0f;
    float max_depth = 1.0f;
    bool has_viewport_depth = false;
    std::uint32_t main_draw_count = 0;
    std::uint32_t clear_count = 0;
    UINT width = 0;
    UINT height = 0;
    DXGI_FORMAT format = DXGI_FORMAT_UNKNOWN;
    UINT sample_count = 1;
    UINT bind_flags = 0;
    bool copied_before_clear = false;
    bool valid = false;
};

// Installs lightweight D3D11 pixel-shader and draw hooks (no buffer Map/Unmap/Update hooks).
// Captures cab view/clip matrices, TAA jitter, and the scene depth target directly on the GPU.
class Dx11CabCapture {
public:
    bool install();
    void shutdown();

    // Update the current truck config revision so the GPU capture shader re-anchors
    // the cab eye position when switching trucks.
    void set_config_revision(std::uint32_t revision);

    // Inform depth capture of the swapchain backbuffer dimensions so main-view depth
    // targets are distinguished from smaller mirrors and square shadow maps.
    void set_backbuffer_size(UINT width, UINT height);

    // True if at least one cab pixel-shader draw was dispatched since the last end_frame().
    bool has_cab_this_frame() const;

    // Returns the GPU SRV containing GpuCabState (or nullptr if not yet initialized).
    // Valid for reading during Present before end_frame() is called.
    ID3D11ShaderResourceView* state_srv() const;

    // Returns the scene depth texture observed on the cab draw this frame (if any).
    SceneDepthSnapshot scene_depth() const;

    // Resets per-frame GPU flags (has_cab, has_taa, taa_jitter) and re-arms capture
    // for the next frame. Must be called on the D3D11 immediate context at the end of Present.
    void end_frame(ID3D11DeviceContext* context);

    // Diagnostic/test helper: copies GpuCabState to CPU (stalls GPU — for tests only).
    std::optional<CabTransform> readback_for_test(ID3D11DeviceContext* context);

    std::string diagnostics() const;
};

} // namespace hud
