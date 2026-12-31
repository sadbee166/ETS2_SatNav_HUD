#pragma once

#include <d3d11.h>
#include <wrl/client.h>

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "hud/hud_types.hpp"
#include "hud/minimap.hpp"

namespace hud {

// Renders static map roads (immutable GPU VB) and the active route (dynamic GPU VB)
// directly into the 1280x720 offscreen HUD render target using instanced thick-line quads
// and hardware scissor clipping. Zero per-frame CPU projection or clipping.
class Dx11MinimapRenderer {
public:
    Dx11MinimapRenderer() = default;
    ~Dx11MinimapRenderer() { shutdown(); }

    Dx11MinimapRenderer(const Dx11MinimapRenderer&) = delete;
    Dx11MinimapRenderer& operator=(const Dx11MinimapRenderer&) = delete;

    bool init(ID3D11Device* device, ID3D11DeviceContext* context, std::string* error = nullptr);
    void shutdown();

    // Uploads the static road network once into an immutable GPU vertex buffer.
    bool upload_static_roads(const Minimap& minimap);
    bool has_static_roads() const { return minimap_ != nullptr && road_vb_ != nullptr; }

    // Draws roads + route inside the minimap clip box on the currently bound 1280x720 RTV.
    void render(float truck_x, float truck_z, float fwd_x, float fwd_z,
                std::span<const Vec2> route_world_xz,
                const HudPalette& palette, float brightness);

private:
    bool ensure_route_vb(std::size_t segment_count);

    Microsoft::WRL::ComPtr<ID3D11Device> device_;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> context_;

    Microsoft::WRL::ComPtr<ID3D11VertexShader> vs_;
    Microsoft::WRL::ComPtr<ID3D11PixelShader> ps_;
    Microsoft::WRL::ComPtr<ID3D11InputLayout> layout_;
    Microsoft::WRL::ComPtr<ID3D11Buffer> params_cb_;
    Microsoft::WRL::ComPtr<ID3D11BlendState> blend_state_;
    Microsoft::WRL::ComPtr<ID3D11RasterizerState> rasterizer_state_;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilState> depth_state_;

    const Minimap* minimap_ = nullptr;
    Microsoft::WRL::ComPtr<ID3D11Buffer> road_vb_;
    Microsoft::WRL::ComPtr<ID3D11Buffer> route_vb_;
    std::size_t route_vb_capacity_ = 0;

    std::vector<GpuMapCellRange> visible_ranges_;
    std::vector<GpuMapSegment> route_scratch_;
    bool initialized_ = false;
};

} // namespace hud
