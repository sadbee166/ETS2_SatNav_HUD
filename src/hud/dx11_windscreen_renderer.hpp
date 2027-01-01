#pragma once

#include <d3d11.h>
#include <dxgi1_4.h>
#include <wrl/client.h>

#include <string>

#include "hud/dx11_minimap_renderer.hpp"
#include "hud/hud_model.hpp"
#include "hud/hud_painter.hpp"
#include "hud/windscreen_math.hpp"

struct ImGuiContext;

namespace hud {

struct GpuCabProjectionInput {
    ID3D11ShaderResourceView* cab_state_srv = nullptr;
    WindscreenMount mount{};
    float proj_center_x = 0.0f;
    float proj_center_y = 0.0f;
    bool has_proj_center = false;
};

struct MediaWingRenderInput {
    const MediaPanelState* state = nullptr;
    const ProjectedQuad* cpu_quad = nullptr; // Used in CPU projection path
    WindscreenMount gpu_mount{};             // Used in GPU cab projection path
    float opacity = 0.90f;
};

// Renders HudFrameState via an isolated Dear ImGui context into an offscreen
// 1280x720 DX11 texture, then composites it onto a 3D projected windscreen quad
// on the active backbuffer while preserving all D3D11 pipeline state.
class Dx11WindscreenRenderer {
public:
    Dx11WindscreenRenderer() = default;
    ~Dx11WindscreenRenderer();

    Dx11WindscreenRenderer(const Dx11WindscreenRenderer&) = delete;
    Dx11WindscreenRenderer& operator=(const Dx11WindscreenRenderer&) = delete;

    bool init(ID3D11Device* device, ID3D11DeviceContext* context, std::string* error = nullptr);
    void shutdown();
    bool is_initialized() const { return initialized_; }

    // Call before IDXGISwapChain::ResizeBuffers to release cached backbuffer RTV.
    void on_before_resize();

    // Registers the static Minimap road geometry for GPU rendering (uploaded once).
    void set_minimap(const Minimap* minimap, void (*logger)(const char*) = nullptr);

    // Renders the HUD onto `backbuffer_rtv` (with viewport `width` x `height`)
    // at the projected 3D windscreen quad. When `ui_coverage_rtv` is provided,
    // writes HUD coverage alpha to SV_Target1 in the same draw call.
    bool render_to_rtv(ID3D11RenderTargetView* backbuffer_rtv,
                       UINT width, UINT height,
                       const HudFrameState& state,
                       const ProjectedQuad& quad,
                       float opacity,
                       ID3D11RenderTargetView* ui_coverage_rtv = nullptr,
                       DXGI_COLOR_SPACE_TYPE color_space = DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709,
                       const HudPalette& palette = {},
                       const MediaWingRenderInput* media_wing = nullptr);

    // Convenience path for hooked IDXGISwapChain::Present: acquires backbuffer RTV
    // on demand and invokes render_to_rtv.
    bool render_to_swapchain(IDXGISwapChain* swap_chain,
                             const HudFrameState& state,
                             const ProjectedQuad& quad,
                             float opacity, std::string* error = nullptr,
                             ID3D11RenderTargetView* ui_coverage_rtv = nullptr,
                             DXGI_COLOR_SPACE_TYPE color_space = DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709,
                             const HudPalette& palette = {},
                             const MediaWingRenderInput* media_wing = nullptr);

    // GPU-projected path: reads GpuCabState directly in the vertex shader (zero CPU readback).
    bool render_to_rtv_gpu_cab(ID3D11RenderTargetView* backbuffer_rtv,
                               UINT width, UINT height,
                               const HudFrameState& state,
                               const GpuCabProjectionInput& gpu_cab,
                               float opacity,
                               ID3D11RenderTargetView* ui_coverage_rtv = nullptr,
                               DXGI_COLOR_SPACE_TYPE color_space = DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709,
                               const HudPalette& palette = {},
                               const MediaWingRenderInput* media_wing = nullptr);

    bool render_to_swapchain_gpu_cab(IDXGISwapChain* swap_chain,
                                     const HudFrameState& state,
                                     const GpuCabProjectionInput& gpu_cab,
                                     float opacity, std::string* error = nullptr,
                                     ID3D11RenderTargetView* ui_coverage_rtv = nullptr,
                                     DXGI_COLOR_SPACE_TYPE color_space = DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709,
                                     const HudPalette& palette = {},
                                     const MediaWingRenderInput* media_wing = nullptr);

    // Renders GPU-instanced 3D driving lines onto the swapchain backbuffer.
    ID3D11DeviceContext* context() const { return context_.Get(); }
    ID3D11Device* device() const { return device_.Get(); }

private:
    void upload_pending_minimap();
    bool create_offscreen_target(std::string* error);
    bool ensure_media_offscreen_target(int width, int height);
    void upload_cover_art_if_needed(const MediaPanelState& media);
    bool create_quad_pipeline(std::string* error);
    bool ensure_swapchain_rtv(IDXGISwapChain* swap_chain, UINT& width, UINT& height, std::string* error);
    void render_offscreen_pass(const HudFrameState& state, const HudPalette& palette);
    bool render_media_offscreen_pass(const MediaPanelState& media, const HudPalette& palette);
    bool composite_quad_pass(ID3D11RenderTargetView* backbuffer_rtv,
                             UINT width, UINT height,
                             const ProjectedQuad* cpu_quad,
                             const GpuCabProjectionInput* gpu_cab,
                             float opacity,
                             ID3D11RenderTargetView* ui_coverage_rtv,
                             DXGI_COLOR_SPACE_TYPE color_space,
                             ID3D11ShaderResourceView* source_srv,
                             int source_w, int source_h);

    bool initialized_ = false;
    Microsoft::WRL::ComPtr<ID3D11Device> device_;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> context_;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> cached_backbuffer_;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> cached_backbuffer_rtv_;

    // Offscreen 1280x720 HUD surface
    Microsoft::WRL::ComPtr<ID3D11Texture2D> hud_texture_;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> hud_rtv_;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> hud_srv_;

    // Offscreen media wing surface (360x440 portrait or 460x184 landscape)
    Microsoft::WRL::ComPtr<ID3D11Texture2D> media_texture_;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> media_rtv_;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> media_srv_;
    int media_tex_w_ = 0;
    int media_tex_h_ = 0;

    // Reusable cover-art texture (uploaded only when art_generation changes)
    Microsoft::WRL::ComPtr<ID3D11Texture2D> cover_art_texture_;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> cover_art_srv_;
    std::uint32_t cover_art_w_ = 0;
    std::uint32_t cover_art_h_ = 0;
    std::uint64_t cover_art_generation_ = 0;

    // 3D Windscreen combiner quad pipeline
    Microsoft::WRL::ComPtr<ID3D11VertexShader> quad_vs_;
    Microsoft::WRL::ComPtr<ID3D11VertexShader> quad_vs_gpu_cab_;
    Microsoft::WRL::ComPtr<ID3D11PixelShader> quad_ps_;
    Microsoft::WRL::ComPtr<ID3D11PixelShader> quad_ps_coverage_;
    Microsoft::WRL::ComPtr<ID3D11InputLayout> quad_layout_;
    Microsoft::WRL::ComPtr<ID3D11Buffer> quad_vb_;
    Microsoft::WRL::ComPtr<ID3D11Buffer> quad_cb_;
    Microsoft::WRL::ComPtr<ID3D11Buffer> mount_cb_;
    Microsoft::WRL::ComPtr<ID3D11SamplerState> sampler_;
    Microsoft::WRL::ComPtr<ID3D11BlendState> blend_state_;
    Microsoft::WRL::ComPtr<ID3D11RasterizerState> rasterizer_state_;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilState> depth_state_;

    ImGuiContext* imgui_ctx_ = nullptr;
    HudFonts fonts_{};
    Dx11MinimapRenderer minimap_renderer_;
    const Minimap* pending_minimap_ = nullptr;
    void (*minimap_logger_)(const char*) = nullptr;
};

} // namespace hud
