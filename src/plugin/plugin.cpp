#include <windows.h>
#include <shlobj.h>

#include <algorithm>
#include <array>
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
#include "plugin/world_lines.hpp"
#include "route/route.hpp"

#ifdef SATNAV_ENABLE_HUD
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
satnav::MapGraph map;
std::vector<satnav::NodeId> route;
std::vector<satnav::Point> previous_path;
satnav::RibbonSmoother ribbon_smoother;
std::optional<satnav::Pose> truck;
scs_log_t game_log = nullptr;
bool driving = false;
bool render_ready = false;
bool hooks_initialized = false;
bool has_navigation = false;
bool sdk_connected = false;
ULONGLONG last_route_update = 0, last_path_update = 0, last_diagnostic = 0;

#ifdef SATNAV_ENABLE_HUD
hud::ScsTelemetryCollector hud_collector;
hud::WindscreenHud windscreen_hud;
bool hud_ready = false;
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

std::filesystem::path cache_path() {
    wchar_t executable[MAX_PATH * 4]{};
    GetModuleFileNameW(nullptr, executable, static_cast<DWORD>(std::size(executable)));
    return std::filesystem::path(executable).parent_path() / "plugins" / "satnav" / "navigation.bin";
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
                        {-std::sin(heading), 0, -std::cos(heading)}};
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

void update_trace() {
    if (!driving || !truck || !has_navigation) {
        previous_path.clear();
        ribbon_smoother.reset();
        last_path_update = 0;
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
    if (last_path_update != 0 && now - last_path_update < 16) return;
    const float dt = last_path_update != 0 ? static_cast<float>(now - last_path_update) * 0.001f : 0.016f;
    last_path_update = now;
    auto path = satnav::build_trace(map, route, *truck, 150.0f, previous_path);
    if (now - last_diagnostic >= 2500) {
        last_diagnostic = now;
        rto::log::info("SatNav nodes=" + std::to_string(route.size()) +
                       " matched path points=" + std::to_string(path.size()) +
                       " truck=" + std::to_string(truck->position.x) + "," +
                       std::to_string(truck->position.y) + "," + std::to_string(truck->position.z) +
                       (route.empty() ? std::string{} : " first=" + std::to_string(route.front())));
    }
    previous_path = std::move(path);
    if (!render_ready) return;
    const auto smoothed = ribbon_smoother.update(previous_path, dt);
    const auto segments = satnav::ribbon_segments(smoothed, ribbon_smoother.phase());
    std::vector<rto::world::Piece> pieces;
    pieces.reserve(segments.size());
    // The cached lane height includes road banking. Leave a small clearance
    // for the physical road model and the strip's flat cross-section.
    constexpr float road_offset = 0.12f;
    for (const auto& segment : segments) {
        const auto& a = segment.start;
        const auto& b = segment.end;
        pieces.push_back({rto::world::piece_transform(a.x, a.y + road_offset, a.z,
                                                     b.x, b.y + road_offset, b.z),
                          to_world_band(segment.band)});
    }
    rto::world::publish(std::move(pieces));
}

SCSAPI_VOID event_callback(const scs_event_t event, const void*, const scs_context_t) {
    switch (event) {
    case SCS_TELEMETRY_EVENT_started:
        driving = true;
        last_route_update = 0;
        rto::world::resume();
#ifdef SATNAV_ENABLE_HUD
        if (hud_ready) windscreen_hud.set_enabled(true);
#endif
        break;
    case SCS_TELEMETRY_EVENT_paused:
        driving = false;
        truck.reset();
        has_navigation = false;
        route.clear();
        previous_path.clear();
        ribbon_smoother.reset();
        last_path_update = 0;
        rto::world::release_models();
#ifdef SATNAV_ENABLE_HUD
        windscreen_hud.set_enabled(false);
        hud_collector.reset_dynamic();
#endif
        break;
    case SCS_TELEMETRY_EVENT_frame_end:
        update_trace();
#ifdef SATNAV_ENABLE_HUD
        if (hud_ready && driving) windscreen_hud.update(hud_collector.snapshot());
#endif
        break;
    }
}

} // namespace

SCSAPI_RESULT scs_telemetry_init(const scs_u32_t version, const scs_telemetry_init_params_t* params) {
    if (version != SCS_TELEMETRY_VERSION_1_01) return SCS_RESULT_unsupported;
    const auto* api = static_cast<const scs_telemetry_init_params_v101_t*>(params);
    game_log = api->common.log;
    rto::log::init(documents() / "ets2_satnav.log", &log_bridge);
    rto::log::info("ETS2 SatNav driving trace starting", true);
    try {
        map = satnav::MapGraph::load(cache_path());
        rto::log::info("Loaded " + std::to_string(map.lane_count()) + " directed lanes", true);
    } catch (const std::exception& error) {
        rto::log::error(error.what(), true);
        return SCS_RESULT_generic_error;
    }
    if (api->register_for_event(SCS_TELEMETRY_EVENT_started, event_callback, nullptr) != SCS_RESULT_ok ||
        api->register_for_event(SCS_TELEMETRY_EVENT_paused, event_callback, nullptr) != SCS_RESULT_ok ||
        api->register_for_event(SCS_TELEMETRY_EVENT_frame_end, event_callback, nullptr) != SCS_RESULT_ok ||
        api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_world_placement, SCS_U32_NIL,
                                  SCS_VALUE_TYPE_dplacement, SCS_TELEMETRY_CHANNEL_FLAG_each_frame,
                                  placement_callback, nullptr) != SCS_RESULT_ok ||
        api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_navigation_distance, SCS_U32_NIL,
                                  SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame,
                                  distance_callback, nullptr) != SCS_RESULT_ok) {
        rto::log::error("Could not register driving or navigation telemetry", true);
        return SCS_RESULT_generic_error;
    }
    rto::engine::Functions functions;
    const auto resolution = rto::engine::resolve(&functions);
    rto::log::info(resolution.report, true);

    hooks_initialized = MH_Initialize() == MH_OK;
    if (!hooks_initialized) {
        rto::log::error("Could not initialise MinHook", true);
        return SCS_RESULT_ok;
    }

    if (resolution.ok) {
        std::string error;
        render_ready = rto::world::install(functions, &error);
        if (render_ready) rto::log::info("Native SatNav renderer is ready", true);
        else rto::log::error(error, true);
    }

#ifdef SATNAV_ENABLE_HUD
    windscreen_hud.set_logger([](const char* msg) { rto::log::info(msg); });
    if (!hud_collector.register_channels(api, /*register_shared_channels=*/false)) {
        rto::log::error("Could not register windscreen HUD telemetry channels", true);
    } else {
        std::string hud_error;
        hud_ready = windscreen_hud.install(&hud_error);
        if (hud_ready) rto::log::info("Windscreen aircraft-racing HUD is ready", true);
        else rto::log::error("Windscreen HUD init failed: " + hud_error, true);
    }
#endif
    return SCS_RESULT_ok;
}

SCSAPI_VOID scs_telemetry_shutdown() {
    driving = false;
#ifdef SATNAV_ENABLE_HUD
    windscreen_hud.shutdown();
    hud_ready = false;
#endif
    rto::world::release_models();
    if (rto::world::uninstall() && hooks_initialized) MH_Uninitialize();
    rto::log::shutdown();
    game_log = nullptr;
}
