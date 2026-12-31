#pragma once

#include <imgui.h>

#include "hud/hud_model.hpp"

namespace hud {

constexpr int kHudCanvasWidth = 1280;
constexpr int kHudCanvasHeight = 720;

constexpr int kMediaPortraitWidth = 360;
constexpr int kMediaPortraitHeight = 440;
constexpr int kMediaLandscapeWidth = 460;
constexpr int kMediaLandscapeHeight = 184;

struct HudFonts {
    ImFont* regular = nullptr;
    ImFont* medium = nullptr;
    ImFont* large = nullptr;
    ImFont* gear = nullptr;
};

// Loads crisp avionics/racing fonts into the active ImGui context's atlas,
// merging a system Unicode/CJK fallback for media metadata.
HudFonts load_hud_fonts(ImGuiIO& io);

// Paints the complete aircraft-inspired racing dashboard HUD onto `draw`
// in logical coordinates [0, kHudCanvasWidth] x [0, kHudCanvasHeight].
// When `minimap_cb` is provided, invokes it between the minimap rings and the
// player arrow triangle to render roads/route directly on the GPU.
void paint_hud_canvas(ImDrawList* draw, const HudFrameState& state, const HudFonts& fonts,
                      const HudPalette& palette = {},
                      ImDrawCallback minimap_cb = nullptr, void* minimap_user_data = nullptr);

// Paints the angled side-wing media metadata card onto `draw` in logical
// coordinates [0, canvas_w] x [0, canvas_h].
void paint_media_panel(ImDrawList* draw, int canvas_w, int canvas_h,
                       const MediaPanelState& media, const HudFonts& fonts,
                       const HudPalette& palette = {},
                       ImTextureID cover_art_tex = 0);

} // namespace hud
