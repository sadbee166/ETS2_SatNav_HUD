#include <windows.h>
#include <shlobj.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

#include <MinHook.h>
#include <scssdk_telemetry.h>
#include <common/scssdk_telemetry_truck_common_channels.h>
#include <eurotrucks2/scssdk_eut2.h>

#include "plugin/engine.hpp"
#include "plugin/log.hpp"
#include "audio_capture.hpp"
#include "navigation_load.hpp"
#include "satnav_world_lines.hpp"
#include "route/anti_fatigue.hpp"
#include "route/audio_wave.hpp"
#include "route/route.hpp"
#include "hud/hud_config.hpp"

#ifdef SATNAV_ENABLE_HUD
#include "hud/dx11_driving_line_renderer.hpp"
#include "hud/minimap.hpp"
#include "hud/scs_telemetry_collector.hpp"
#include "hud/windscreen_hud.hpp"
#endif

namespace {

struct NavigationEntry {
    std::uint64_t node;
    float distance_to_end;
    float time_to_end;
};
static_assert(sizeof(NavigationEntry) == 16);

// Shared memory produced by the version-matched ETS2LA game-side SDK.
class NavigationReader {
public:
    ~NavigationReader() { close(); }

    bool read(std::vector<satnav::NodeId>& route) {
        if (!view_) {
            mapping_ = OpenFileMappingW(FILE_MAP_READ, FALSE, L"Local\\ETS2LARoute");
            if (!mapping_) return false;
            view_ = static_cast<const NavigationEntry*>(MapViewOfFile(mapping_, FILE_MAP_READ, 0, 0,
                                                                         sizeof(entries_)));
            if (!view_) { close(); return false; }
        }
        std::memcpy(entries_.data(), view_, sizeof(entries_));
        route.clear();
        std::optional<float> first_distance;
        float last_distance = 0;
        for (const auto& entry : entries_) {
            if (!entry.node) continue;
            if (!first_distance) first_distance = entry.distance_to_end;
            last_distance = entry.distance_to_end;
            if (route.empty() || route.back() != entry.node) route.push_back(entry.node);
        }
        if (first_distance && last_distance > *first_distance) std::reverse(route.begin(), route.end());
        return true;
    }

private:
    void close() {
        if (view_) UnmapViewOfFile(view_);
        if (mapping_) CloseHandle(mapping_);
        view_ = nullptr;
        mapping_ = nullptr;
    }

    HANDLE mapping_ = nullptr;
    const NavigationEntry* view_ = nullptr;
    std::array<NavigationEntry, 6000> entries_{};
};

NavigationReader navigation;
std::unique_ptr<satnav::NavigationData> navigation_data;
std::unique_ptr<satnav::NavigationLoad> navigation_load;
std::vector<satnav::NodeId> route;
std::vector<satnav::Point> previous_path;
satnav::RibbonSmoother ribbon_smoother;
std::optional<satnav::Pose> truck;
float truck_speed = 0.0f;
scs_log_t game_log = nullptr;
bool driving = false;
bool render_ready = false;
bool hooks_initialized = false;
bool has_navigation = false;
bool sdk_connected = false;
ULONGLONG last_route_update = 0, last_diagnostic = 0;
std::chrono::steady_clock::time_point last_path_update{};
bool has_last_path_update = false;

satnav::AudioCapture audio_capture;
satnav::TraceWave trace_wave;
satnav::AntiFatigueController anti_fatigue;
#ifndef SATNAV_ENABLE_HUD
float steering = 0.0f, brake = 0.0f;
bool blinker_left = false, blinker_right = false;

SCSAPI_VOID fatigue_float_callback(scs_string_t, scs_u32_t, const scs_value_t* value, scs_context_t context) {
    *static_cast<float*>(context) = value ? value->value_float.value : 0.0f;
}

SCSAPI_VOID fatigue_bool_callback(scs_string_t, scs_u32_t, const scs_value_t* value, scs_context_t context) {
    *static_cast<bool*>(context) = value && value->value_bool.value;
}
#endif
hud::HudConfig hud_config;
std::filesystem::path hud_config_path;
std::filesystem::file_time_type hud_config_mtime{};
bool hud_config_has_mtime = false;
bool hud_config_dirty = false;
ULONGLONG last_hud_config_check = 0;

#ifdef SATNAV_ENABLE_HUD
hud::ScsTelemetryCollector hud_collector;
hud::WindscreenHud windscreen_hud;
ULONGLONG last_hud_hotkey_repeat = 0;
ULONGLONG last_hud_nudge_ms = 0;
bool hud_ready = false;
bool gpu_line_ready = false;

void apply_hud_config() {
    windscreen_hud.set_mount(hud_config.to_mount());
    windscreen_hud.set_palette(hud_config.palette);
    windscreen_hud.set_visibility(hud_config.visibility);
    windscreen_hud.set_media_config(hud_config.media, hud_config.scale);
    windscreen_hud.set_enabled(hud_ready && driving && hud_config.enabled);
}
#endif

bool gpu_line_selected() {
    return hud_config.driving_line.render_mode == satnav::DrivingLineRenderMode::gpu;
}

bool selected_renderer_ready() {
#ifdef SATNAV_ENABLE_HUD
    if (gpu_line_selected()) return gpu_line_ready;
#else
    if (gpu_line_selected()) return false;
#endif
    return render_ready;
}

void apply_render_mode() {
    const bool gpu = gpu_line_selected();
#ifdef SATNAV_ENABLE_HUD
    gpu_line_ready = windscreen_hud.set_driving_line_enabled(gpu && hud_ready);
#endif
    if (gpu) {
        rto::world::release_models();
    } else if (driving) {
        rto::world::resume();
    }
    rto::log::info(std::string("Driving line render mode: ") + (gpu ? "gpu" : "native") +
                   (selected_renderer_ready() ? " (ready)" : " (unavailable)"), true);
}

void apply_audio_config() {
    const auto& line = hud_config.driving_line;
    const bool want_bass = selected_renderer_ready() && line.audio_reactive;
#ifdef SATNAV_ENABLE_HUD
    const auto& media = hud_config.media;
    const bool want_spectrum = hud_ready && hud_config.enabled && media.enabled && media.visualizer;
    audio_capture.configure_spectrum(want_spectrum, media.visualizer_bars,
                                     media.visualizer_sensitivity, media.visualizer_decay);
#else
    const bool want_spectrum = false;
    audio_capture.configure_spectrum(false, 16, 1.0f, 0.85f);
#endif
    if (want_bass || want_spectrum) {
        audio_capture.configure(line.audio_bass_cutoff_hz, line.audio_sensitivity, line.audio_cooldown_s);
        audio_capture.start();
    } else {
        audio_capture.stop();
    }
    if (!want_bass) {
        trace_wave.reset();
    }
}

void refresh_hud_config_mtime() {
    std::error_code ec;
    const auto mtime = std::filesystem::last_write_time(hud_config_path, ec);
    if (!ec) {
        hud_config_mtime = mtime;
        hud_config_has_mtime = true;
    } else {
        hud_config_has_mtime = false;
    }
}

#ifdef SATNAV_ENABLE_HUD
void flush_hud_config() {
    if (!hud_config_dirty) return;
    if (hud::save_hud_config(hud_config_path, hud_config)) {
        refresh_hud_config_mtime();
        hud_config_dirty = false;
        char buf[192]{};
        std::snprintf(buf, sizeof(buf),
                      "Saved HUD config: scale=%.2f offset=(%.3f, %.3f) dist=%.3f pitch=%.1f yaw=%.1f opacity=%.2f",
                      hud_config.scale, hud_config.offset_x_m, hud_config.offset_y_m,
                      hud_config.distance_m, hud_config.pitch_deg, hud_config.yaw_deg,
                      hud_config.opacity);
        rto::log::info(buf);
    }
}
#endif

void poll_hud_config(ULONGLONG now) {
    if (hud_config_dirty || now - last_hud_config_check < 1000) return;
    last_hud_config_check = now;
    std::error_code ec;
    const auto mtime = std::filesystem::last_write_time(hud_config_path, ec);
    if (!ec && (!hud_config_has_mtime || mtime != hud_config_mtime)) {
        std::string report;
        const auto old_mode = hud_config.driving_line.render_mode;
        hud_config = hud::load_hud_config(hud_config_path, &report);
        refresh_hud_config_mtime();
        if (old_mode != hud_config.driving_line.render_mode) apply_render_mode();
        apply_audio_config();
#ifdef SATNAV_ENABLE_HUD
        apply_hud_config();
#endif
        rto::log::info("HUD config reloaded: " + report);
    }
}

#ifdef SATNAV_ENABLE_HUD
void poll_hud_hotkeys(ULONGLONG now) {
    if (hud_config_dirty && now - last_hud_nudge_ms >= 500) {
        flush_hud_config();
    }

    HWND fg = GetForegroundWindow();
    DWORD fg_pid = 0;
    if (!fg || (GetWindowThreadProcessId(fg, &fg_pid), fg_pid != GetCurrentProcessId())) {
        last_hud_hotkey_repeat = 0;
        return;
    }

    const bool ctrl = (GetAsyncKeyState(VK_CONTROL) & 0x8000) != 0;
    const bool alt = (GetAsyncKeyState(VK_MENU) & 0x8000) != 0;
    if (!ctrl || !alt) {
        last_hud_hotkey_repeat = 0;
        return;
    }

    if (last_hud_hotkey_repeat != 0 && now - last_hud_hotkey_repeat < 120) return;

    const auto key_down = [](int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; };
    bool changed = false;
    if (key_down(VK_LEFT)) { hud_config.offset_x_m -= 0.01f; changed = true; }
    if (key_down(VK_RIGHT)) { hud_config.offset_x_m += 0.01f; changed = true; }
    if (key_down(VK_UP)) { hud_config.offset_y_m += 0.01f; changed = true; }
    if (key_down(VK_DOWN)) { hud_config.offset_y_m -= 0.01f; changed = true; }
    if (key_down(VK_PRIOR)) { hud_config.distance_m += 0.02f; changed = true; }
    if (key_down(VK_NEXT)) { hud_config.distance_m -= 0.02f; changed = true; }
    if (key_down(VK_OEM_PLUS) || key_down(VK_ADD)) { hud_config.scale += 0.05f; changed = true; }
    if (key_down(VK_OEM_MINUS) || key_down(VK_SUBTRACT)) { hud_config.scale -= 0.05f; changed = true; }
    if (key_down('0') || key_down(VK_NUMPAD0)) {
        const bool keep_enabled = hud_config.enabled;
        const auto keep_line = hud_config.driving_line;
        const auto keep_palette = hud_config.palette;
        const auto keep_visibility = hud_config.visibility;
        const auto keep_media = hud_config.media;
        hud_config = hud::HudConfig{};
        hud_config.enabled = keep_enabled;
        hud_config.palette = keep_palette;
        hud_config.visibility = keep_visibility;
        hud_config.media = keep_media;
        hud_config.driving_line = keep_line;
        changed = true;
    }

    if (changed) {
        hud::clamp_hud_config(hud_config);
        apply_hud_config();
        hud_config_dirty = true;
        last_hud_nudge_ms = now;
        last_hud_hotkey_repeat = now;
    }
}
#endif

void log_bridge(int type, const char* message) {
    if (game_log) game_log(static_cast<scs_log_type_t>(type), message);
}

std::filesystem::path documents() {
    PWSTR raw = nullptr;
    std::filesystem::path result;
    if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Documents, 0, nullptr, &raw)) && raw)
        result = raw;
    CoTaskMemFree(raw);
    return result / "Euro Truck Simulator 2";
}

std::filesystem::path executable_dir() {
    wchar_t executable[MAX_PATH * 4]{};
    GetModuleFileNameW(nullptr, executable, static_cast<DWORD>(std::size(executable)));
    return std::filesystem::path(executable).parent_path();
}

std::filesystem::path cache_path() {
    return executable_dir() / "plugins" / "satnav" / "navigation.bin";
}

SCSAPI_VOID placement_callback(const scs_string_t, const scs_u32_t, const scs_value_t* value,
                                const scs_context_t) {
#ifdef SATNAV_ENABLE_HUD
    hud_collector.feed_placement(value);
#endif
    if (!value) { truck.reset(); return; }
    const auto& placement = value->value_dplacement;
    const float heading = placement.orientation.heading * 2 * std::numbers::pi_v<float>;
    truck = satnav::Pose{{static_cast<float>(placement.position.x), static_cast<float>(placement.position.y),
                         static_cast<float>(placement.position.z)},
                        {-std::sin(heading), 0, -std::cos(heading)}, truck_speed};
}

SCSAPI_VOID speed_callback(const scs_string_t, const scs_u32_t, const scs_value_t* value,
                            const scs_context_t) {
    truck_speed = value ? std::abs(value->value_float.value) : 0.0f;
#ifdef SATNAV_ENABLE_HUD
    hud_collector.feed_speed(value);
#endif
}

SCSAPI_VOID distance_callback(const scs_string_t, const scs_u32_t, const scs_value_t* value,
                               const scs_context_t) {
#ifdef SATNAV_ENABLE_HUD
    hud_collector.feed_navigation_distance(value);
#endif
    has_navigation = value && value->value_float.value > 0.5f;
}

rto::Band to_world_band(satnav::SegmentBand band) {
    switch (band) {
    case satnav::SegmentBand::red: return rto::Band::red;
    case satnav::SegmentBand::yellow: return rto::Band::yellow;
    case satnav::SegmentBand::green: return rto::Band::green;
    case satnav::SegmentBand::blue:
    default: return rto::Band::blue;
    }
}

rto::world::PieceShape to_world_shape(satnav::SegmentShape shape) {
    switch (shape) {
    case satnav::SegmentShape::left_wing: return rto::world::PieceShape::left_wing;
    case satnav::SegmentShape::right_wing: return rto::world::PieceShape::right_wing;
    case satnav::SegmentShape::full:
    default: return rto::world::PieceShape::full;
    }
}

void poll_navigation_load() {
    if (navigation_data || !navigation_load) return;
    try {
        navigation_data = navigation_load->poll();
    } catch (const std::exception& error) {
        rto::log::error("Navigation load failed: " + std::string(error.what()), true);
        return;
    }
    if (!navigation_data) return;
    rto::log::info("Loaded " + std::to_string(navigation_data->graph.lane_count()) +
                   " directed lanes in " + std::to_string(navigation_data->graph_load_time.count()) +
                   " ms; navigation preparation " + std::to_string(navigation_data->prepare_time.count()) + " ms", true);
#ifdef SATNAV_ENABLE_HUD
    if (hud_ready) windscreen_hud.set_minimap(&navigation_data->minimap);
#endif
}

void update_trace() {
    if (!navigation_data) return;
    if (!driving || !truck || !has_navigation) {
        previous_path.clear();
        ribbon_smoother.reset();
        trace_wave.reset();
        anti_fatigue.reset();
        audio_capture.consume_peak();
        has_last_path_update = false;
#ifdef SATNAV_ENABLE_HUD
        if (gpu_line_selected()) windscreen_hud.clear_driving_line();
        else
#endif
            rto::world::publish({});
        return;
    }
    const ULONGLONG now = GetTickCount64();
    if (now - last_route_update >= 250) {
        last_route_update = now;
        const bool connected = navigation.read(route);
        if (connected != sdk_connected) {
            sdk_connected = connected;
            rto::log::info(connected ? "Connected to native SatNav route" : "Native SatNav route is unavailable");
        }
        if (!connected) route.clear();
    }
    const auto steady_now = std::chrono::steady_clock::now();
    const float elapsed_s = has_last_path_update
        ? std::chrono::duration<float>(steady_now - last_path_update).count()
        : 0.016f;
    if (has_last_path_update && elapsed_s < 0.004f) return;
    const float dt = elapsed_s;
    last_path_update = steady_now;
    has_last_path_update = true;
    truck->speed_mps = truck_speed;
    const float horizon = std::clamp(truck_speed * 12.0f, 150.0f, 400.0f);
    std::vector<satnav::LaneChange> changes;
    satnav::RouteInfo route_info;
    const auto& line = hud_config.driving_line;
    const float kick = audio_capture.consume_peak();
    if (line.audio_reactive) trace_wave.advance(dt, kick, line.audio_wave_speed_mps, horizon + 60.0f);
    auto path = navigation_data->matcher.build_trace(route, *truck, horizon, previous_path, &changes, line, &route_info);
    if (now - last_diagnostic >= 2500) {
        last_diagnostic = now;
        rto::log::info("SatNav nodes=" + std::to_string(route.size()) +
                       " matched path points=" + std::to_string(path.size()) +
                       " lane changes=" + std::to_string(changes.size()) +
                       " truck=" + std::to_string(truck->position.x) + "," +
                       std::to_string(truck->position.y) + "," + std::to_string(truck->position.z) +
                       (route.empty() ? std::string{} : " first=" + std::to_string(route.front())) +
                       (changes.empty() ? std::string{} : " shift=" + std::to_string(changes.front().start.x) + "," +
                        std::to_string(changes.front().start.z) + " to=" + std::to_string(changes.front().end.x) + "," +
                        std::to_string(changes.front().end.z)) + rto::world::take_render_stats());
    }
    previous_path = std::move(path);
    if (!selected_renderer_ready()) return;
    const auto smoothed = ribbon_smoother.update(previous_path, dt, line.arrow_interval_m);
    auto segments = satnav::ribbon_segments(smoothed, ribbon_smoother.phase(), changes, line);
    satnav::AntiFatigueInput fatigue_input;
    fatigue_input.dt_seconds = dt;
    fatigue_input.speed_mps = truck_speed;
    fatigue_input.lateral_offset_m = satnav::signed_lateral_offset(truck->position, smoothed);
    fatigue_input.has_active_lane_change = !segments.empty() && segments.front().lane_change;
    fatigue_input.next_interrupt_m = route_info.next_interrupt_m;
#ifdef SATNAV_ENABLE_HUD
    const auto telemetry = hud_collector.snapshot();
    fatigue_input.steering = telemetry.steering;
    fatigue_input.blinker_left = telemetry.blinker_left_enabled;
    fatigue_input.blinker_right = telemetry.blinker_right_enabled;
    fatigue_input.braking = telemetry.brake > 0.05f;
#else
    fatigue_input.steering = steering;
    fatigue_input.blinker_left = blinker_left;
    fatigue_input.blinker_right = blinker_right;
    fatigue_input.braking = brake > 0.05f;
#endif
    satnav::AudioPulseContext audio_ctx{};
    const satnav::AudioPulseContext* audio_ptr = nullptr;
    if (line.audio_reactive && line.audio_intensity > 0.0f) {
        audio_ctx.wave = &trace_wave;
        audio_ctx.pulse_length_m = line.audio_pulse_length_m;
        audio_ctx.falloff_distance_m = line.audio_falloff_distance_m;
        audio_ctx.intensity = line.audio_intensity;
        audio_ctx.glow_intensity = line.audio_glow_intensity;
        audio_ctx.lift_intensity = line.audio_lift_intensity;
        audio_ctx.pattern_intensity = line.audio_cruise_pattern_intensity;
        audio_ptr = &audio_ctx;
    }
    anti_fatigue.process(segments, fatigue_input, line.anti_fatigue,
                         ribbon_smoother.first_piece_index(), line.arrow_interval_m, audio_ptr);
#ifdef SATNAV_ENABLE_HUD
    if (gpu_line_selected()) {
        windscreen_hud.set_driving_line(hud::build_gpu_driving_line_frame(segments, trace_wave, line));
        return;
    }
#endif
    std::vector<rto::world::TracePiece> pieces;
    pieces.reserve(segments.size() * 2);
    // The cached lane height includes road banking. Leave a small clearance
    // for the physical road model and the strip's flat cross-section.
    const float road_offset = line.road_offset_m;
    for (const auto& segment : segments) {
        const auto& a = segment.start;
        const auto& b = segment.end;
        // Each station is measured from the truck's current matched position,
        // so the emitter and traveling pulse move with the truck.
        const auto wave = line.audio_reactive ? trace_wave.sample(segment.center_distance_m, line.audio_pulse_length_m,
                                                                  line.audio_falloff_distance_m, line.audio_intensity,
                                                                  line.audio_glow_intensity)
                                             : satnav::WaveSample{};
        if (segment.shape == satnav::SegmentShape::center_thread) {
            const float shimmer = std::clamp(segment.center_thread_intensity * (0.67f + 0.33f * wave.intensity * line.audio_thread_intensity),
                                             0.0f, 1.0f);
            const int thread_level = static_cast<int>(std::lround(shimmer * rto::world::center_thread_levels));
            if (thread_level > 0) {
                const float thread_lift = road_offset - 0.01f;
                pieces.push_back({rto::world::piece_transform(a.x, a.y + thread_lift, a.z,
                                                             b.x, b.y + thread_lift, b.z),
                                  rto::Band::blue, 0, 0, rto::world::PieceShape::full, thread_level});
            }
            continue;
        }
        const int drift_level = static_cast<int>(std::lround(segment.drift_glow_intensity * rto::world::drift_glow_levels));
        if (drift_level > 0) {
            const float dx = b.x - a.x, dz = b.z - a.z;
            const float horizontal = std::hypot(dx, dz);
            if (horizontal > 0.0f) {
                // Positive offsets point right in the segment's travel frame.
                const float offset_x = -dz / horizontal * segment.drift_glow_offset_m;
                const float offset_z = dx / horizontal * segment.drift_glow_offset_m;
                const float glow_lift = road_offset - 0.02f;
                pieces.push_back({rto::world::piece_transform(a.x + offset_x, a.y + glow_lift, a.z + offset_z,
                                                             b.x + offset_x, b.y + glow_lift, b.z + offset_z),
                                  rto::Band::green, 0, drift_level});
            }
        }
        if (segment.shape == satnav::SegmentShape::drift_glow) continue;
        if (segment.brightness <= 0.004f) continue;
        const float lift_ceiling = std::max(0.05f, line.anti_fatigue.cruise_transform.lift_ceiling_m);
        const float extra_lift = std::min(
            segment.extra_lift_m + 0.12f * wave.intensity * line.audio_lift_intensity * segment.audio_lift_weight,
            lift_ceiling);
        const float lift = road_offset + std::max(0.0f, extra_lift);
        const float glow_val = wave.intensity * line.audio_glow_intensity * segment.audio_glow_weight;
        const int glow_tier = glow_val >= 0.60f ? 2 : glow_val >= 0.22f ? 1 : 0;
        if (segment.shape == satnav::SegmentShape::stroke ||
            segment.shape == satnav::SegmentShape::point ||
            segment.shape == satnav::SegmentShape::pylon) {
            const float level_f = std::clamp(segment.brightness * (0.67f + 0.33f * std::min(glow_val, 1.0f)), 0.0f, 1.0f);
            const int thread_level = static_cast<int>(std::lround(level_f * rto::world::center_thread_levels));
            if (thread_level > 0) {
                pieces.push_back({rto::world::piece_transform(a.x, a.y + lift, a.z,
                                                             b.x, b.y + lift, b.z,
                                                             segment.roll_rad),
                                  to_world_band(segment.band), 0, 0, rto::world::PieceShape::full, thread_level});
            }
            continue;
        }
        pieces.push_back({rto::world::piece_transform(a.x, a.y + lift, a.z,
                                                     b.x, b.y + lift, b.z,
                                                     segment.roll_rad),
                          to_world_band(segment.band), glow_tier, 0,
                          to_world_shape(segment.shape)});
    }
    rto::world::publish(std::move(pieces), static_cast<std::size_t>(std::round(line.arrow_length_m / 0.45f)) - 1);
}

SCSAPI_VOID event_callback(const scs_event_t event, const void*, const scs_context_t) {
    switch (event) {
    case SCS_TELEMETRY_EVENT_started:
        driving = true;
        last_route_update = 0;
        audio_capture.consume_peak();
        if (!gpu_line_selected()) rto::world::resume();
#ifdef SATNAV_ENABLE_HUD
        apply_hud_config();
#endif
        break;
    case SCS_TELEMETRY_EVENT_paused:
        driving = false;
        truck.reset();
        has_navigation = false;
        route.clear();
        previous_path.clear();
        ribbon_smoother.reset();
        trace_wave.reset();
        anti_fatigue.reset();
#ifndef SATNAV_ENABLE_HUD
        steering = brake = 0.0f;
        blinker_left = blinker_right = false;
#endif
        audio_capture.consume_peak();
        has_last_path_update = false;
        rto::world::release_models();
#ifdef SATNAV_ENABLE_HUD
        flush_hud_config();
        windscreen_hud.clear_driving_line();
        windscreen_hud.set_enabled(false);
        hud_collector.reset_dynamic();
#endif
        break;
    case SCS_TELEMETRY_EVENT_frame_end:
        poll_navigation_load();
        if (driving) poll_hud_config(GetTickCount64());
        update_trace();
#ifdef SATNAV_ENABLE_HUD
        if (driving) {
            const ULONGLONG now = GetTickCount64();
            if (hud_ready) poll_hud_hotkeys(now);
            if (hud_ready && hud_config.enabled) {
                auto telemetry = hud_collector.snapshot();
                if (navigation_data && truck && hud_config.visibility.show_map) {
                    telemetry.gpu_minimap.valid = true;
                    telemetry.gpu_minimap.truck_x = truck->position.x;
                    telemetry.gpu_minimap.truck_z = truck->position.z;
                    telemetry.gpu_minimap.fwd_x = truck->forward.x;
                    telemetry.gpu_minimap.fwd_z = truck->forward.z;
                    if (!previous_path.empty()) {
                        auto route_xz = std::make_shared<std::vector<hud::Vec2>>();
                        route_xz->reserve(previous_path.size());
                        for (const auto& pt : previous_path) {
                            route_xz->push_back({pt.x, pt.z});
                        }
                        telemetry.gpu_minimap.route_xz = std::move(route_xz);
                    }
                }
                if (hud_config.media.enabled && hud_config.media.visualizer) {
                    hud::AudioSpectrumSnapshot spec{};
                    spec.band_count = audio_capture.read_spectrum(spec.bands, spec.peaks);
                    windscreen_hud.set_audio_spectrum(spec);
                }
                windscreen_hud.update(telemetry);
            }
        }
#endif
        break;
    }
}

} // namespace

SCSAPI_RESULT scs_telemetry_init(const scs_u32_t version, const scs_telemetry_init_params_t* params) {
    const auto init_begin = std::chrono::steady_clock::now();
    if (version != SCS_TELEMETRY_VERSION_1_01) return SCS_RESULT_unsupported;
    const auto* api = static_cast<const scs_telemetry_init_params_v101_t*>(params);
    game_log = api->common.log;
    rto::log::init(documents() / "ets2_satnav.log", &log_bridge);
    rto::log::info("ETS2 SatNav driving trace starting", true);
    if (api->register_for_event(SCS_TELEMETRY_EVENT_started, event_callback, nullptr) != SCS_RESULT_ok ||
        api->register_for_event(SCS_TELEMETRY_EVENT_paused, event_callback, nullptr) != SCS_RESULT_ok ||
        api->register_for_event(SCS_TELEMETRY_EVENT_frame_end, event_callback, nullptr) != SCS_RESULT_ok ||
        api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_world_placement, SCS_U32_NIL,
                                  SCS_VALUE_TYPE_dplacement, SCS_TELEMETRY_CHANNEL_FLAG_each_frame,
                                  placement_callback, nullptr) != SCS_RESULT_ok ||
        api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_speed, SCS_U32_NIL,
                                  SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame,
                                  speed_callback, nullptr) != SCS_RESULT_ok ||
        api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_navigation_distance, SCS_U32_NIL,
                                  SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame,
                                  distance_callback, nullptr) != SCS_RESULT_ok) {
        rto::log::error("Could not register driving or navigation telemetry", true);
        return SCS_RESULT_generic_error;
    }
#ifndef SATNAV_ENABLE_HUD
    if (api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_effective_steering, SCS_U32_NIL,
                                  SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame,
                                  fatigue_float_callback, &steering) != SCS_RESULT_ok ||
        api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_effective_brake, SCS_U32_NIL,
                                  SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame,
                                  fatigue_float_callback, &brake) != SCS_RESULT_ok ||
        api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_lblinker, SCS_U32_NIL,
                                  SCS_VALUE_TYPE_bool, SCS_TELEMETRY_CHANNEL_FLAG_each_frame,
                                  fatigue_bool_callback, &blinker_left) != SCS_RESULT_ok ||
        api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_rblinker, SCS_U32_NIL,
                                  SCS_VALUE_TYPE_bool, SCS_TELEMETRY_CHANNEL_FLAG_each_frame,
                                  fatigue_bool_callback, &blinker_right) != SCS_RESULT_ok) {
        rto::log::error("Could not register anti-fatigue telemetry", true);
        return SCS_RESULT_generic_error;
    }
#endif
    // All mandatory registration has succeeded. Start map preparation while
    // resolving engine functions, and publish it only from frame-end.
    // 必需的遥测注册已完成；引擎函数解析期间后台准备地图，仅在帧结束时交付。
    std::unique_ptr<satnav::NavigationLoad> pending_navigation;
    try {
        pending_navigation = std::make_unique<satnav::NavigationLoad>(cache_path());
    } catch (const std::exception& error) {
        rto::log::error("Could not start navigation load: " + std::string(error.what()), true);
    }
    rto::engine::Functions functions;
    const auto resolution = rto::engine::resolve(&functions);
    rto::log::info(resolution.report, true);

    hooks_initialized = MH_Initialize() == MH_OK;
    if (!hooks_initialized) {
        rto::log::error("Could not initialise MinHook", true);
        navigation_load = std::move(pending_navigation);
        return SCS_RESULT_ok;
    }

    if (resolution.ok) {
        std::string error;
        render_ready = rto::world::install(functions, &error);
        if (render_ready) rto::log::info("Native SatNav renderer is ready", true);
        else rto::log::error(error, true);
    }

    hud_config_path = executable_dir() / "ets2_satnav.ini";
    std::string hud_cfg_report;
    hud_config = hud::load_hud_config(hud_config_path, &hud_cfg_report);
    rto::log::info(hud_cfg_report, true);
    refresh_hud_config_mtime();
#ifdef SATNAV_ENABLE_HUD
    windscreen_hud.set_mount(hud_config.to_mount());
    windscreen_hud.set_palette(hud_config.palette);
    windscreen_hud.set_visibility(hud_config.visibility);
    windscreen_hud.set_media_config(hud_config.media, hud_config.scale);

    windscreen_hud.set_logger([](const char* msg) { rto::log::info(msg); });
    if (!hud_collector.register_channels(api, /*register_shared_channels=*/false)) {
        rto::log::error("Could not register windscreen HUD telemetry channels", true);
    } else {
        std::string hud_error;
        hud_ready = windscreen_hud.install(&hud_error);
        if (hud_ready) rto::log::info("Windscreen aircraft-racing HUD ready", true);
        else rto::log::error("Windscreen HUD init failed: " + hud_error, true);
    }
#endif
    apply_render_mode();
    apply_audio_config();
    navigation_load = std::move(pending_navigation);
    const auto init_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - init_begin).count();
    rto::log::info("SDK initialization complete in " + std::to_string(init_ms) + " ms", true);
    return SCS_RESULT_ok;
}

SCSAPI_VOID scs_telemetry_shutdown() {
    driving = false;
    navigation_load.reset();
    audio_capture.stop();
    trace_wave.reset();
    anti_fatigue.reset();
#ifdef SATNAV_ENABLE_HUD
    flush_hud_config();
    windscreen_hud.shutdown();
    hud_ready = false;
    gpu_line_ready = false;
#endif
    navigation_data.reset();
    rto::world::release_models();
    if (rto::world::uninstall() && hooks_initialized) MH_Uninitialize();
    rto::log::shutdown();
    game_log = nullptr;
}
