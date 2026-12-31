#pragma once

#include <imgui.h>

#include "hud/hud_model.hpp"

namespace hud {

constexpr int kHudCanvasWidth = 1280;
constexpr int kHudCanvasHeight = 720;

struct HudFonts {
    ImFont* regular = nullptr;
    ImFont* medium = nullptr;
    ImFont* large = nullptr;
    ImFont* gear = nullptr;
};

// Loads crisp avionics/racing fonts into the active ImGui context's atlas.
HudFonts load_hud_fonts(ImGuiIO& io);

// Paints the complete aircraft-inspired racing dashboard HUD onto `draw`
// in logical coordinates [0, kHudCanvasWidth] x [0, kHudCanvasHeight].
// When `minimap_cb` is provided, invokes it between the minimap rings and the
// player arrow triangle to render roads/route directly on the GPU.
void paint_hud_canvas(ImDrawList* draw, const HudFrameState& state, const HudFonts& fonts,
                      const HudPalette& palette = {},
                      ImDrawCallback minimap_cb = nullptr, void* minimap_user_data = nullptr);

} // namespace hud
