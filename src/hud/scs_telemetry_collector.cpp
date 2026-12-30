#include "hud/scs_telemetry_collector.hpp"

#include <common/scssdk_telemetry_common_configs.h>
#include <common/scssdk_telemetry_truck_common_channels.h>

#include <cstring>
#include <numbers>

#include "hud/hud_model.hpp"

namespace hud {

namespace {

constexpr float kTurnToRad = 2.0f * std::numbers::pi_v<float>;

} // namespace

void ScsTelemetryCollector::reset_dynamic() {
    const Vec3 cabin_pos = state_.cabin_position;
    const Vec3 head_pos = state_.head_position;
    const auto config_revision = state_.truck_config_revision;
    const float rpm_limit = state_.rpm_limit;
    const std::uint32_t retarder_steps = state_.retarder_steps;
    state_ = {};
    state_.cabin_position = cabin_pos;
    state_.head_position = head_pos;
    state_.truck_config_revision = config_revision;
    state_.rpm_limit = rpm_limit;
    state_.retarder_steps = retarder_steps;
}

SCSAPI_VOID ScsTelemetryCollector::on_config(scs_event_t, const void* info, scs_context_t ctx) {
    auto* self = static_cast<ScsTelemetryCollector*>(ctx);
    const auto* cfg = static_cast<const scs_telemetry_configuration_t*>(info);
    if (!self || !cfg || !cfg->id || std::strcmp(cfg->id, SCS_TELEMETRY_CONFIG_truck) != 0) return;
    ++self->state_.truck_config_revision;

    for (const scs_named_value_t* attr = cfg->attributes; attr && attr->name; ++attr) {
        if (std::strcmp(attr->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_rpm_limit) == 0 &&
            attr->value.type == SCS_VALUE_TYPE_float) {
            self->state_.rpm_limit = attr->value.value_float.value;
        } else if (std::strcmp(attr->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_retarder_step_count) == 0 &&
                   attr->value.type == SCS_VALUE_TYPE_u32) {
            self->state_.retarder_steps = attr->value.value_u32.value;
        } else if (std::strcmp(attr->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_cabin_position) == 0 &&
                   attr->value.type == SCS_VALUE_TYPE_fvector) {
            const auto& v = attr->value.value_fvector;
            self->state_.cabin_position = {v.x, v.y, v.z};
        } else if (std::strcmp(attr->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_head_position) == 0 &&
                   attr->value.type == SCS_VALUE_TYPE_fvector) {
            const auto& v = attr->value.value_fvector;
            self->state_.head_position = {v.x, v.y, v.z};
        }
    }
}

void ScsTelemetryCollector::feed_placement(const scs_value_t* val) {
    if (!val) return;
    const auto& placement = val->value_dplacement;
    state_.truck_world_position = {static_cast<float>(placement.position.x),
                                   static_cast<float>(placement.position.y),
                                   static_cast<float>(placement.position.z)};
    const auto& ori = placement.orientation;
    // SCS heading is in [0, 1) counterclockwise from North (-Z); convert to clockwise compass degrees.
    state_.heading_deg = wrap_heading_deg(-ori.heading * 360.0f);
    state_.pitch_rad = ori.pitch * kTurnToRad;
    state_.roll_rad = ori.roll * kTurnToRad;
}

void ScsTelemetryCollector::feed_speed(const scs_value_t* val) {
    state_.speed_mps = val ? val->value_float.value : 0.0f;
}

void ScsTelemetryCollector::feed_navigation_distance(const scs_value_t* val) {
    state_.navigation_distance_m = val ? val->value_float.value : 0.0f;
}

SCSAPI_VOID ScsTelemetryCollector::on_placement(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx) {
    auto* self = static_cast<ScsTelemetryCollector*>(ctx);
    if (self) self->feed_placement(val);
}

SCSAPI_VOID ScsTelemetryCollector::on_cabin_offset(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx) {
    auto* self = static_cast<ScsTelemetryCollector*>(ctx);
    if (!self || !val) return;
    const auto& p = val->value_fplacement;
    self->state_.cabin_offset = {p.position.x, p.position.y, p.position.z};
    self->state_.cabin_yaw_rad = p.orientation.heading * kTurnToRad;
    self->state_.cabin_pitch_rad = p.orientation.pitch * kTurnToRad;
    self->state_.cabin_roll_rad = p.orientation.roll * kTurnToRad;
}

SCSAPI_VOID ScsTelemetryCollector::on_fvec(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx) {
    auto* dst = static_cast<Vec3*>(ctx);
    if (!dst || !val) return;
    dst->x = val->value_fvector.x;
    dst->y = val->value_fvector.y;
    dst->z = val->value_fvector.z;
}

SCSAPI_VOID ScsTelemetryCollector::on_float(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx) {
    auto* dst = static_cast<float*>(ctx);
    if (dst && val) *dst = val->value_float.value;
}

SCSAPI_VOID ScsTelemetryCollector::on_s32(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx) {
    auto* dst = static_cast<std::int32_t*>(ctx);
    if (dst && val) *dst = val->value_s32.value;
}

SCSAPI_VOID ScsTelemetryCollector::on_u32(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx) {
    auto* dst = static_cast<std::uint32_t*>(ctx);
    if (dst && val) *dst = val->value_u32.value;
}

SCSAPI_VOID ScsTelemetryCollector::on_bool(scs_string_t, scs_u32_t, const scs_value_t* val, scs_context_t ctx) {
    auto* dst = static_cast<bool*>(ctx);
    if (dst && val) *dst = val->value_bool.value != 0;
}

bool ScsTelemetryCollector::register_channels(const scs_telemetry_init_params_v101_t* api,
                                              bool register_shared_channels) {
    if (!api) return false;
    bool ok = true;
    const auto flags = SCS_TELEMETRY_CHANNEL_FLAG_each_frame;

    ok = ok && api->register_for_event(SCS_TELEMETRY_EVENT_configuration, on_config, this) == SCS_RESULT_ok;
    if (register_shared_channels) {
        ok = ok && api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_world_placement, SCS_U32_NIL,
                                             SCS_VALUE_TYPE_dplacement, flags, on_placement, this) == SCS_RESULT_ok;
    }
    ok = ok && api->register_for_channel(SCS_TELEMETRY_TRUCK_CHANNEL_cabin_offset, SCS_U32_NIL,
                                         SCS_VALUE_TYPE_fplacement, flags, on_cabin_offset, this) == SCS_RESULT_ok;

    auto reg_fvec = [&](const char* name, Vec3* dst) {
        ok = ok && api->register_for_channel(name, SCS_U32_NIL, SCS_VALUE_TYPE_fvector, flags, on_fvec, dst) == SCS_RESULT_ok;
    };
    auto reg_float = [&](const char* name, float* dst) {
        ok = ok && api->register_for_channel(name, SCS_U32_NIL, SCS_VALUE_TYPE_float, flags, on_float, dst) == SCS_RESULT_ok;
    };
    auto reg_s32 = [&](const char* name, std::int32_t* dst) {
        ok = ok && api->register_for_channel(name, SCS_U32_NIL, SCS_VALUE_TYPE_s32, flags, on_s32, dst) == SCS_RESULT_ok;
    };
    auto reg_u32 = [&](const char* name, std::uint32_t* dst) {
        ok = ok && api->register_for_channel(name, SCS_U32_NIL, SCS_VALUE_TYPE_u32, flags, on_u32, dst) == SCS_RESULT_ok;
    };
    auto reg_bool = [&](const char* name, bool* dst) {
        ok = ok && api->register_for_channel(name, SCS_U32_NIL, SCS_VALUE_TYPE_bool, flags, on_bool, dst) == SCS_RESULT_ok;
    };

    reg_fvec(SCS_TELEMETRY_TRUCK_CHANNEL_local_linear_velocity, &state_.local_velocity_mps);
    reg_fvec(SCS_TELEMETRY_TRUCK_CHANNEL_local_linear_acceleration, &state_.local_acceleration_mps2);

    if (register_shared_channels) reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_speed, &state_.speed_mps);
    reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_engine_rpm, &state_.engine_rpm);
    reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_effective_throttle, &state_.throttle);
    reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_effective_brake, &state_.brake);
    reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_effective_steering, &state_.steering);
    reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_cruise_control, &state_.cruise_control_mps);
    reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_navigation_speed_limit, &state_.speed_limit_mps);
    if (register_shared_channels) {
        reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_navigation_distance, &state_.navigation_distance_m);
    }
    reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_navigation_time, &state_.navigation_time_s);
    reg_float(SCS_TELEMETRY_TRUCK_CHANNEL_dashboard_backlight, &state_.dashboard_backlight);

    reg_s32(SCS_TELEMETRY_TRUCK_CHANNEL_displayed_gear, &state_.displayed_gear);
    reg_u32(SCS_TELEMETRY_TRUCK_CHANNEL_retarder_level, &state_.retarder_level);

    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_engine_enabled, &state_.engine_enabled);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_electric_enabled, &state_.electric_enabled);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_parking_brake, &state_.parking_brake);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_motor_brake, &state_.motor_brake);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_light_lblinker, &state_.blinker_left);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_light_rblinker, &state_.blinker_right);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_lblinker, &state_.blinker_left_enabled);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_rblinker, &state_.blinker_right_enabled);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_light_high_beam, &state_.high_beam);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_brake_air_pressure_warning, &state_.air_pressure_warning);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_fuel_warning, &state_.fuel_warning);
    reg_bool(SCS_TELEMETRY_TRUCK_CHANNEL_water_temperature_warning, &state_.water_temp_warning);

    return ok;
}

} // namespace hud
