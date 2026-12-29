#pragma once

#include <scssdk_telemetry.h>

#include "hud/hud_types.hpp"

namespace hud {

// Standby SCS Telemetry SDK collector.
// Not registered by default; when the main plugin opts into the windscreen HUD,
// call `collector.register_channels(api)` inside `scs_telemetry_init` and pass
// `collector.snapshot()` into `WindscreenHud::update(...)` on `frame_end`.
class ScsTelemetryCollector {
public:
    // Set `register_shared_channels = false` when the host plugin already registers
    // `world_placement` (dplacement), `speed` and `navigation_distance` (float) and forwards
    // them via `feed_placement` / `feed_speed` / `feed_navigation_distance` (SCS SDK allows only
    // one callback per channel/type).
    bool register_channels(const scs_telemetry_init_params_v101_t* api,
                           bool register_shared_channels = true);

    void feed_placement(const scs_value_t* val);
    void feed_speed(const scs_value_t* val);
    void feed_navigation_distance(const scs_value_t* val);

    const TelemetrySnapshot& snapshot() const { return state_; }
    void reset_dynamic();

private:
    TelemetrySnapshot state_{};

    static SCSAPI_VOID on_config(scs_event_t event, const void* info, scs_context_t ctx);
    static SCSAPI_VOID on_placement(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx);
    static SCSAPI_VOID on_cabin_offset(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx);
    static SCSAPI_VOID on_fvec(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx);
    static SCSAPI_VOID on_float(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx);
    static SCSAPI_VOID on_s32(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx);
    static SCSAPI_VOID on_u32(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx);
    static SCSAPI_VOID on_bool(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx);
};

} // namespace hud
