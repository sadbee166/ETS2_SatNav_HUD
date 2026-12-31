#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "hud/hud_types.hpp"

namespace hud {

enum class ShiftLedState : std::uint8_t {
    off,
    green,
    amber,
    red,
    flash
};

struct TapeTick {
    float value = 0.0f;
    float normalized_offset = 0.0f; // [-1, +1] relative to center reference
    bool major = false;
    std::string label;
};

struct SpeedTapeState {
    float speed_kmh = 0.0f;
    bool reverse = false;
    float speed_limit_kmh = 0.0f;
    bool has_speed_limit = false;
    bool overspeed = false;
    float cruise_kmh = 0.0f;
    bool cruise_active = false;
    float cruise_offset = 0.0f;       // [-1, +1] clamped to tape range
    float speed_limit_offset = 0.0f;  // [-1, +1] clamped to tape range
    std::vector<TapeTick> ticks;
};

struct PowertrainState {
    static constexpr std::size_t kShiftLedCount = 12;

    float rpm = 0.0f;
    float rpm_limit = 2500.0f;
    float rpm_ratio = 0.0f;           // [0, 1]
    bool redline = false;
    bool shift_flash_on = false;
    std::array<ShiftLedState, kShiftLedCount> shift_leds{};
    std::string gear_label = "N";
    float throttle = 0.0f;            // [0, 1]
    float brake = 0.0f;               // [0, 1]
    float retarder_ratio = 0.0f;      // [0, 1]
    std::uint32_t retarder_level = 0;
};

struct PitchRung {
    int degrees = 0;                  // e.g. -20, -10, -5, +5, +10, +20
    float vertical_offset = 0.0f;     // normalized combiner Y offset (+up)
};

struct AttitudeHeadingState {
    float heading_deg = 0.0f;         // [0, 360)
    std::string heading_text = "000";
    std::vector<TapeTick> heading_ticks;
    float pitch_deg = 0.0f;
    float roll_rad = 0.0f;
    std::vector<PitchRung> pitch_rungs;
    Vec2 flight_path_offset{};        // normalized combiner offset [-1, +1]
};

struct DynamicsNavState {
    float lateral_g = 0.0f;           // +right, clamped [-1.5, +1.5]
    float longitudinal_g = 0.0f;      // +accel, -braking, clamped [-1.5, +1.5]
    bool has_navigation = false;
    std::string nav_distance_text;
    std::string nav_eta_text;

    bool parking_brake = false;
    bool motor_brake = false;
    bool blinker_left = false;
    bool blinker_right = false;
    bool high_beam = false;
    bool air_pressure_warning = false;
    bool fuel_warning = false;
    bool water_temp_warning = false;
    float brightness = 1.0f;          // modulated subtly by dashboard backlight
};

struct MediaPanelState {
    bool visible = false;
    float alpha_scale = 1.0f;
    MediaPanelLayout layout = MediaPanelLayout::portrait;
    MediaPlaybackStatus status = MediaPlaybackStatus::closed;
    std::string title;
    std::string artist;
    std::string album;
    std::string source_app;
    bool has_duration = false;
    float progress = 0.0f;
    std::string elapsed_text;
    std::string duration_text;
    bool show_cover_art = true;
    float cover_art_brightness = 0.85f;
    double time_sec = 0.0;
    std::uint64_t art_generation = 0;
    std::shared_ptr<const MediaArtwork> artwork;
    bool show_visualizer = false;
    int visualizer_bar_count = 0;
    std::array<float, AudioSpectrumSnapshot::kMaxBands> visualizer_bands{};
    std::array<float, AudioSpectrumSnapshot::kMaxBands> visualizer_peaks{};
};

struct HudFrameState {
    bool active = true;
    HudVisibility visibility{};
    SpeedTapeState speed;
    PowertrainState powertrain;
    AttitudeHeadingState attitude;
    DynamicsNavState dynamics;
    std::shared_ptr<const MapView> minimap;
    GpuMinimapPose gpu_minimap{};
};

std::string format_gear(std::int32_t displayed_gear);
std::string format_nav_distance(float meters);
std::string format_nav_eta(float seconds);
std::string format_media_time(double seconds);
float wrap_heading_deg(float deg);

HudFrameState build_hud_state(const TelemetrySnapshot& telemetry, double time_sec);
MediaPanelState build_media_panel_state(const MediaSnapshot& snapshot,
                                        const MediaPanelConfig& cfg,
                                        double now_steady_s,
                                        float hud_brightness,
                                        const AudioSpectrumSnapshot* spectrum = nullptr);

} // namespace hud
