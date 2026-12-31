#pragma once

#include <filesystem>
#include <string>
#include <string_view>

#include "hud/hud_types.hpp"
#include "route/route.hpp"

namespace hud {

struct HudConfig {
    static constexpr float kBaseWidthM = 0.44f;
    static constexpr float kBaseHeightM = 0.2475f; // 16:9 matching 1280x720 canvas

    bool enabled = true;
    HudVisibility visibility{};
    float scale = 1.0f;
    float offset_x_m = 0.0f;
    float offset_y_m = -0.02f;
    float distance_m = 0.95f;
    float pitch_deg = -8.0f;
    float yaw_deg = 0.0f;
    float opacity = 0.92f;
    HudPalette palette{};
    MediaPanelConfig media{};
    satnav::DrivingLine driving_line; // Geometry, audio-reactive and anti-fatigue trace settings.

    WindscreenMount to_mount() const;
    WindscreenMount to_media_mount() const;
};

std::string format_hex_color(RgbColor c);
bool parse_hex_color(std::string_view text, RgbColor& out);

void clamp_hud_config(HudConfig& cfg);
std::string format_hud_config(const HudConfig& cfg);
HudConfig parse_hud_config(std::string_view text, std::string* report = nullptr);
HudConfig load_hud_config(const std::filesystem::path& path, std::string* report = nullptr);
bool save_hud_config(const std::filesystem::path& path, const HudConfig& cfg);

} // namespace hud
