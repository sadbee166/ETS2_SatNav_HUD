#include "hud/hud_model.hpp"
#include "hud/windscreen_math.hpp"

#include <cmath>
#include <iostream>
#include <numbers>
#include <string>

namespace {

int failures = 0;

void check(bool condition, const char* expr, int line) {
    if (!condition) {
        std::cerr << "FAIL line " << line << ": " << expr << "\n";
        ++failures;
    }
}

bool near(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

#define CHECK(expr) check((expr), #expr, __LINE__)

void test_gear_and_nav_formatting() {
    CHECK(hud::format_gear(0) == "N");
    CHECK(hud::format_gear(1) == "1");
    CHECK(hud::format_gear(12) == "12");
    CHECK(hud::format_gear(-1) == "R");
    CHECK(hud::format_gear(-2) == "R2");

    CHECK(hud::format_nav_distance(450.0f) == "450 m");
    CHECK(hud::format_nav_distance(1250.0f) == "1.3 km");
    CHECK(hud::format_nav_distance(142300.0f) == "142 km");

    CHECK(hud::format_nav_eta(45.0f) == "1m");
    CHECK(hud::format_nav_eta(720.0f) == "12m");
    CHECK(hud::format_nav_eta(6480.0f) == "1h 48m");
}

void test_speed_tape_and_overspeed() {
    hud::TelemetrySnapshot t{};
    t.speed_mps = 25.0f;           // 90.0 km/h
    t.speed_limit_mps = 22.2222f;  // 80.0 km/h
    t.cruise_control_mps = 23.6111f; // 85.0 km/h

    const auto state = hud::build_hud_state(t, 0.0);
    CHECK(near(state.speed.speed_kmh, 90.0f, 0.05f));
    CHECK(!state.speed.reverse);
    CHECK(state.speed.has_speed_limit);
    CHECK(state.speed.overspeed);
    CHECK(state.speed.cruise_active);
    CHECK(state.speed.cruise_offset < 0.0f);       // 85 km/h is below 90 km/h
    CHECK(state.speed.speed_limit_offset < state.speed.cruise_offset);
    CHECK(!state.speed.ticks.empty());

    // Verify no negative speed ticks on the tape when stopped.
    t.speed_mps = 0.0f;
    const auto stopped = hud::build_hud_state(t, 0.0);
    for (const auto& tick : stopped.speed.ticks) {
        CHECK(tick.value >= 0.0f);
    }

    // Reverse flag with positive display magnitude.
    t.speed_mps = -3.0f;
    const auto rev = hud::build_hud_state(t, 0.0);
    CHECK(rev.speed.reverse);
    CHECK(near(rev.speed.speed_kmh, 10.8f, 0.05f));
}

void test_rpm_and_shift_lights() {
    hud::TelemetrySnapshot t{};
    t.rpm_limit = 2400.0f;
    t.displayed_gear = 7;

    // Low RPM: all shift LEDs off.
    t.engine_rpm = 1100.0f;
    auto low = hud::build_hud_state(t, 0.0);
    CHECK(low.powertrain.gear_label == "7");
    CHECK(!low.powertrain.redline);
    for (auto led : low.powertrain.shift_leds) {
        CHECK(led == hud::ShiftLedState::off);
    }

    // Mid-high RPM (~75%): green & amber lit, red off.
    t.engine_rpm = 1920.0f; // 80%
    auto mid = hud::build_hud_state(t, 0.0);
    CHECK(mid.powertrain.shift_leds[0] == hud::ShiftLedState::green);
    CHECK(mid.powertrain.shift_leds[5] == hud::ShiftLedState::amber);
    CHECK(mid.powertrain.shift_leds[11] == hud::ShiftLedState::off);

    // Near redline (>=94%): flash toggles with time.
    t.engine_rpm = 2300.0f;
    auto flash_on = hud::build_hud_state(t, 0.05);
    auto flash_off = hud::build_hud_state(t, 0.16);
    CHECK(flash_on.powertrain.redline);
    CHECK(flash_on.powertrain.shift_flash_on != flash_off.powertrain.shift_flash_on);
    CHECK(flash_on.powertrain.shift_leds[11] == hud::ShiftLedState::flash);
}

void test_heading_wrap_and_attitude() {
    CHECK(near(hud::wrap_heading_deg(-10.0f), 350.0f));
    CHECK(near(hud::wrap_heading_deg(370.0f), 10.0f));

    hud::TelemetrySnapshot t{};
    t.heading_deg = 358.0f;
    t.pitch_rad = 5.0f * std::numbers::pi_v<float> / 180.0f;
    t.roll_rad = 0.1f;
    t.local_velocity_mps = {2.0f, 0.0f, -20.0f}; // moving forward (-Z) with right slip (+X)

    const auto state = hud::build_hud_state(t, 0.0);
    CHECK(state.attitude.heading_text == "358");

    // Heading 0 ("N") must appear slightly to the right (+offset) of 358 deg.
    bool found_north = false;
    for (const auto& tick : state.attitude.heading_ticks) {
        if (tick.label == "N") {
            found_north = true;
            CHECK(tick.normalized_offset > 0.0f);
            CHECK(tick.normalized_offset < 0.2f);
        }
    }
    CHECK(found_north);
    CHECK(state.attitude.flight_path_offset.x > 0.0f);
    CHECK(!state.attitude.pitch_rungs.empty());
}

void test_g_force_clamping() {
    hud::TelemetrySnapshot t{};
    t.local_acceleration_mps2 = {9.81f * 0.5f, 0.0f, 9.81f * 2.5f}; // +0.5g right, heavy braking (+Z in -Z fwd)
    const auto state = hud::build_hud_state(t, 0.0);
    CHECK(near(state.dynamics.lateral_g, 0.5f, 0.02f));
    CHECK(near(state.dynamics.longitudinal_g, -1.5f, 0.02f)); // clamped to -1.5g
}

void test_windscreen_quad_projection_and_lhd_rhd() {
    hud::TelemetrySnapshot t{};
    t.cabin_position = {0.0f, 1.8f, -1.2f};
    t.head_position = {-0.55f, 0.72f, 0.15f}; // LHD driver eye at (-0.55, 2.52, -1.05)

    hud::CameraSnapshot cam{};
    cam.valid = true;
    cam.fov_deg = 65.0f;
    cam.position = {-0.55f, 2.52f, -1.05f}; // camera right at LHD driver eye
    cam.rotation = {1.0f, 0.0f, 0.0f, 0.0f}; // looking along -Z
    cam.projection = hud::make_perspective_rh_zo(65.0f * std::numbers::pi_v<float> / 180.0f,
                                                 16.0f / 9.0f, 0.1f, 500.0f);
    cam.truck_position = {0.0f, 0.0f, 0.0f};
    cam.truck_rotation = {1.0f, 0.0f, 0.0f, 0.0f};

    hud::WindscreenMount mount{};
    mount.head_relative_offset = {0.0f, 0.0f, -0.95f};
    mount.pitch_rake_rad = 0.0f;

    const auto q = hud::project_windscreen_quad(t, cam, mount);
    CHECK(q.visible);
    // Quad should be centered horizontally on screen (TL.x == -TR.x) and symmetric vertically.
    const float tl_x = q.clip_vertices[0].x / q.clip_vertices[0].w;
    const float tr_x = q.clip_vertices[1].x / q.clip_vertices[1].w;
    const float tl_y = q.clip_vertices[0].y / q.clip_vertices[0].w;
    const float bl_y = q.clip_vertices[3].y / q.clip_vertices[3].w;
    CHECK(tl_x < 0.0f && tr_x > 0.0f);
    CHECK(near(tl_x, -tr_x, 1e-3f));
    CHECK(tl_y > 0.0f && bl_y < 0.0f);
    CHECK(near(tl_y, -bl_y, 1e-3f));

    // RHD truck: move both head_position and camera to +0.55 X; quad stays centered!
    t.head_position.x = 0.55f;
    cam.position.x = 0.55f;
    const auto q_rhd = hud::project_windscreen_quad(t, cam, mount);
    CHECK(q_rhd.visible);
    CHECK(near(q_rhd.clip_vertices[0].x / q_rhd.clip_vertices[0].w, tl_x, 1e-3f));

    // Look 180 deg backward: windscreen is behind camera -> culled.
    cam.rotation = hud::quat_from_euler_yxz(std::numbers::pi_v<float>, 0.0f, 0.0f);
    const auto q_behind = hud::project_windscreen_quad(t, cam, mount);
    CHECK(!q_behind.visible);
}

void test_decode_camera_props() {
    hud::RawCameraProps raw{};
    raw.fov = 70.0f;
    raw.cam_x = 10.0f;
    raw.cam_y = 2.5f;
    raw.cam_z = -4.0f;
    raw.cx = 3;
    raw.cy = -2;
    raw.cam_qw = 1.0f;
    // Row-major perspective matrix: row 2 = (0, 0, -1, -0.1), row 3 = (0, 0, -1, 0)
    raw.projection[0] = 1.5f;
    raw.projection[5] = 2.0f;
    raw.projection[10] = -1.0f;
    raw.projection[11] = -0.1f;
    raw.projection[14] = -1.0f;
    raw.truck_x = 1546.0f;
    raw.truck_y = 0.0f;
    raw.truck_z = -1028.0f;
    raw.truck_qw = 1.0f;

    const auto cam = hud::decode_camera_props(raw);
    CHECK(cam.valid);
    CHECK(near(cam.fov_deg, 70.0f));
    CHECK(cam.sector_x == 3 && cam.sector_z == -2);
    CHECK(near(cam.projection.m[11], -1.0f));
    CHECK(near(cam.projection.m[14], -0.1f));
    const auto clip = hud::mat4_mul_vec(cam.projection, {0.0f, 0.0f, -1.0f, 1.0f});
    CHECK(near(clip.w, 1.0f));
    CHECK(near(cam.truck_position.x, 1546.0f));
}

void test_windscreen_uses_telemetry_truck_origin() {
    // Stationary positions and rotations from the ETS2 1.62.4.2 HUD log.
    // Cabin/head anchors approximate the driver eye measured by that camera.
    hud::TelemetrySnapshot t{};
    t.truck_world_position = {-13950.361328f, 41.888245f, 37124.011719f};
    t.cabin_position = {0.0f, 1.8f, -2.1f};
    t.head_position = {-0.76f, 0.87f, 0.135f};

    hud::CameraSnapshot cam{};
    cam.valid = true;
    cam.sector_x = -27;
    cam.sector_z = 73;
    cam.position = {-124.7f, 44.6f, -253.2f};
    cam.rotation = {-0.79f, 0.05f, 0.60f, 0.04f};
    cam.truck_position = {-13950.7f, 43.9f, 37124.1f};
    cam.truck_rotation = {-0.80f, -0.01f, 0.61f, 0.0f};
    cam.projection = hud::make_perspective_rh_zo(60.0f * std::numbers::pi_v<float> / 180.0f,
                                                 16.0f / 9.0f, 0.05f, 500.0f);

    const auto quad = hud::project_windscreen_quad(t, cam, {});
    CHECK(quad.visible);
    for (const auto& corner : quad.clip_vertices) {
        CHECK(corner.w > 0.5f && corner.w < 1.5f);
        CHECK(std::abs(corner.x / corner.w) < 1.0f);
        CHECK(std::abs(corner.y / corner.w) < 1.0f);
    }
}

} // namespace

int main() {
    test_gear_and_nav_formatting();
    test_speed_tape_and_overspeed();
    test_rpm_and_shift_lights();
    test_heading_wrap_and_attitude();
    test_g_force_clamping();
    test_windscreen_quad_projection_and_lhd_rhd();
    test_decode_camera_props();
    test_windscreen_uses_telemetry_truck_origin();

    if (failures != 0) {
        std::cerr << failures << " HUD test assertion(s) failed.\n";
        return 1;
    }
    std::cout << "All HUD core tests passed.\n";
    return 0;
}
