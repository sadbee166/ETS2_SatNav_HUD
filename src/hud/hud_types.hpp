#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace hud {

struct MapView;

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;
};

struct GpuMinimapPose {
    bool valid = false;
    float truck_x = 0.0f;
    float truck_z = 0.0f;
    float fwd_x = 0.0f;
    float fwd_z = -1.0f;
    std::shared_ptr<const std::vector<Vec2>> route_xz;
};

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Vec4 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
};

// Right-handed unit quaternion (Prism3D memory layout: w, x, y, z).
struct Quat {
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// Column-major 4x4 matrix: element (row, col) is m[col * 4 + row].
struct Mat4 {
    std::array<float, 16> m{
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1
    };
};

// Direct mapping of ETS2 SCS Telemetry SDK truck channels and static config.
struct TelemetrySnapshot {
    // Kinematics
    Vec3 truck_world_position{};         // SCS truck.world.placement origin, in meters
    float speed_mps = 0.0f;               // truck.speed (negative in reverse)
    float heading_deg = 0.0f;             // 0..360 clockwise from North (derived from truck.world.placement)
    float pitch_rad = 0.0f;               // +nose up (radians)
    float roll_rad = 0.0f;                // +right bank (radians)
    Vec3 local_velocity_mps{};            // truck.local.velocity.linear (+X right, +Y up, -Z forward)
    Vec3 local_acceleration_mps2{};       // truck.local.acceleration.linear (+X right, +Y up, -Z forward)

    // Powertrain
    float engine_rpm = 0.0f;              // truck.engine.rpm
    float rpm_limit = 2500.0f;            // config truck.rpm_limit
    std::int32_t displayed_gear = 0;      // truck.displayed.gear (>0 fwd, 0 N, <0 rev)
    float throttle = 0.0f;                // truck.effective.throttle [0..1]
    float brake = 0.0f;                   // truck.effective.brake [0..1]
    float steering = 0.0f;                // truck.effective.steering [-1..1] (+left)
    std::uint32_t retarder_level = 0;     // truck.brake.retarder
    std::uint32_t retarder_steps = 5;     // config truck.retarder_step_count

    // Cruise & Navigation
    float cruise_control_mps = 0.0f;      // truck.cruise_control (0 = off)
    float speed_limit_mps = 0.0f;         // truck.navigation.speed.limit (0 = unknown)
    float navigation_distance_m = 0.0f;   // truck.navigation.distance
    float navigation_time_s = 0.0f;       // truck.navigation.time

    std::shared_ptr<const MapView> minimap;
    GpuMinimapPose gpu_minimap{};

    // Cabin / head anchors in vehicle space (meters, +X right, +Y up, -Z forward)
    std::uint32_t truck_config_revision = 0;
    Vec3 cabin_position{0.0f, 1.8f, -1.2f};
    Vec3 head_position{-0.55f, 0.72f, 0.15f};
    Vec3 cabin_offset{};
    float cabin_pitch_rad = 0.0f;
    float cabin_roll_rad = 0.0f;
    float cabin_yaw_rad = 0.0f;

    // Indicators & warnings
    float dashboard_backlight = 0.0f;     // truck.dashboard.backlight [0..1]
    bool engine_enabled = true;
    bool electric_enabled = true;
    bool parking_brake = false;
    bool motor_brake = false;
    bool blinker_left = false;
    bool blinker_right = false;
    bool blinker_left_enabled = false;  // Logical switch, including the dark part of a blink.
    bool blinker_right_enabled = false;
    bool high_beam = false;
    bool air_pressure_warning = false;
    bool fuel_warning = false;
    bool water_temp_warning = false;
};

// Synchronized camera + truck pose from Local\ETS2LACameraProps.
struct CameraSnapshot {
    bool valid = false;
    float fov_deg = 65.0f;
    Vec3 position{};          // camera position in current 512 m sector
    std::int16_t sector_x = 0;
    std::int16_t sector_z = 0;
    Quat rotation{};          // camera orientation in world space
    Mat4 projection{};        // DX11 column-major projection matrix
    Vec3 truck_position{};    // world-space truck position synchronized to camera frame
    Quat truck_rotation{};    // truck orientation synchronized to camera frame
};

// Physical placement of the virtual HUD combiner on the truck windscreen,
// anchored relative to the driver's default head position inside the cabin.
struct WindscreenMount {
    Vec3 head_relative_offset{0.0f, -0.02f, -0.95f}; // +X right, +Y up, -Z forward onto windscreen
    float width_m = 0.44f;
    float height_m = 0.2475f;                        // 16:9 aspect matching 1280x720 canvas
    float pitch_rake_rad = -0.14f;                   // tilted back slightly to match windshield rake
    float yaw_rad = 0.0f;
    float opacity = 0.92f;
};

struct HudVisibility {
    bool show_roll = true;
    bool show_pitch = true;
    bool show_map = true;
    bool show_heading = true;
    bool show_flight_path_marker = true;
    bool show_boresight = true;
    bool show_combiner_brackets = true;
    bool level_horizon = true;
};

struct RgbColor {
    std::uint8_t r = 0;
    std::uint8_t g = 0;
    std::uint8_t b = 0;
    bool operator==(const RgbColor&) const = default;
};

struct HudPalette {
    RgbColor primary{64, 255, 168};     // #40FFA8
    RgbColor primary_dim{44, 210, 140}; // #2CD28C
    RgbColor accent{72, 224, 255};      // #48E0FF
    RgbColor caution{255, 186, 44};     // #FFBA2C
    RgbColor alert{255, 58, 66};        // #FF3A42
    RgbColor flash{255, 245, 245};      // #FFF5F5
    RgbColor shadow{4, 14, 10};         // #040E0A
    RgbColor glass_fill{6, 22, 16};     // #061610
    bool operator==(const HudPalette&) const = default;
};

enum class MediaPanelLayout : std::uint8_t {
    portrait,
    landscape
};

enum class MediaPanelSide : std::uint8_t {
    right,
    left
};

enum class MediaPlaybackStatus : std::uint8_t {
    closed,
    opened,
    changing,
    stopped,
    playing,
    paused
};

struct MediaPanelConfig {
    bool enabled = true;
    MediaPanelLayout layout = MediaPanelLayout::portrait;
    MediaPanelSide side = MediaPanelSide::right;
    float scale = 1.0f;
    float gap_m = 0.025f;
    float offset_y_m = 0.0f;
    float yaw_deg = 22.0f;
    float opacity = 0.90f;
    bool show_cover_art = true;
    float cover_art_brightness = 0.85f;
    float auto_hide_paused_s = 5.0f;
    bool visualizer = true;
    int visualizer_bars = 16;
    float visualizer_sensitivity = 1.0f;
    float visualizer_decay = 0.85f;
    bool operator==(const MediaPanelConfig&) const = default;
};

struct AudioSpectrumSnapshot {
    static constexpr std::size_t kMaxBands = 32;
    int band_count = 0;
    std::array<float, kMaxBands> bands{};
    std::array<float, kMaxBands> peaks{};
};

struct MediaArtwork {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<std::uint8_t> rgba;
};

struct MediaSnapshot {
    bool has_session = false;
    MediaPlaybackStatus status = MediaPlaybackStatus::closed;
    std::string title;
    std::string artist;
    std::string album;
    std::string source_app;
    double duration_s = 0.0;
    double position_s = 0.0;
    double timeline_updated_steady_s = 0.0;
    double playback_rate = 1.0;
    double status_changed_steady_s = 0.0;
    std::uint64_t art_generation = 0;
    std::shared_ptr<const MediaArtwork> artwork;
};

} // namespace hud
