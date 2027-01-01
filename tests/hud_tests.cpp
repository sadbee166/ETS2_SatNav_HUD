#include "hud/hud_config.hpp"
#include "hud/hud_model.hpp"
#include "hud/minimap.hpp"
#include "hud/windscreen_math.hpp"
#include "hud/cab_frame_capture.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>
#include <sstream>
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

void test_minimap() {
    satnav::MapGraph graph;
    graph.add({1, 2, {{-600, 0, -20}, {600, 0, -20}}});
    graph.add({2, 3, {{500, 0, 500}, {501, 0, 500}}});
    hud::Minimap map(graph);
    satnav::Pose truck{{-10, 0, -20}, {1, 0, 0}};
    const satnav::Point path[] = {truck.position, {10, 0, 20}};
    auto view = map.project(truck, path);
    CHECK(view.roads.size() == 1);
    if (!view.roads.empty()) {
        CHECK(near(view.roads[0].a.y, 40));
        CHECK(near(view.roads[0].b.y, -100));
    }
    CHECK(view.route.size() == 1);
    if (!view.route.empty()) {
        CHECK(near(view.route[0].b.x, 40));
        CHECK(near(view.route[0].b.y, -20));
    }
    truck.forward = {0, 0, -1};
    view = map.project(truck, {});
    CHECK(view.route.empty());
    CHECK(view.roads.size() == 1);
    if (!view.roads.empty()) CHECK(near(view.roads[0].b.x, 100));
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

    hud::WindscreenProjector projector;
    const auto q = projector.project(t, cam, mount);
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
    const auto q_rhd = projector.project(t, cam, mount);
    CHECK(q_rhd.visible);
    CHECK(near(q_rhd.clip_vertices[0].x / q_rhd.clip_vertices[0].w, tl_x, 1e-3f));

    // Look 180 deg backward: windscreen is behind camera -> culled.
    cam.rotation = hud::quat_from_euler_yxz(std::numbers::pi_v<float>, 0.0f, 0.0f);
    const auto q_behind = projector.project(t, cam, mount);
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
    // Stationary positions, rotations, and actual cabin/head anchors from the ETS2 1.62.4.2 HUD log.
    hud::TelemetrySnapshot t{};
    t.truck_world_position = {-13518.27f, 54.81f, 37114.85f};
    t.cabin_position = {0.0f, 1.25f, -2.32f};
    t.head_position = {-0.72f, 1.45f, 0.43f};

    hud::CameraSnapshot cam{};
    cam.valid = true;
    cam.sector_x = -26;
    cam.sector_z = 72;
    cam.position = {-204.3f, 57.5f, 251.3f};
    cam.rotation = {-0.49f, 0.03f, 0.87f, 0.06f};
    cam.truck_position = {-13518.6f, 56.8f, 37114.7f};
    cam.truck_rotation = {-0.49f, -0.01f, 0.87f, -0.01f};
    cam.projection = hud::make_perspective_rh_zo(60.0f * std::numbers::pi_v<float> / 180.0f,
                                                 16.0f / 9.0f, 0.05f, 500.0f);

    hud::WindscreenProjector projector;
    const auto quad = projector.project(t, cam, {});
    CHECK(quad.visible);
    for (const auto& corner : quad.clip_vertices) {
        CHECK(corner.w > 0.5f && corner.w < 1.5f);
        CHECK(std::abs(corner.x / corner.w) < 1.0f);
        CHECK(std::abs(corner.y / corner.w) < 1.0f);
    }

    // Translate the render-time camera and truck together while asynchronous SCS
    // telemetry arrives with a later world position and live cabin suspension offsets.
    cam.position.x += 10.0f;
    cam.truck_position.x += 10.0f;
    t.truck_world_position.x += 10.4f;
    t.speed_mps = 20.0f;
    t.cabin_offset = {0.03f, -0.04f, 0.02f};
    t.cabin_pitch_rad = 0.05f;
    t.cabin_roll_rad = -0.04f;
    t.cabin_yaw_rad = 0.02f;
    const auto moving = projector.project(t, cam, {});
    CHECK(moving.visible);
    for (std::size_t i = 0; i < quad.clip_vertices.size(); ++i) {
        const auto& before = quad.clip_vertices[i];
        const auto& after = moving.clip_vertices[i];
        CHECK(near(before.x / before.w, after.x / after.w, 0.001f));
        CHECK(near(before.y / before.w, after.y / after.w, 0.001f));
        CHECK(near(before.w, after.w, 0.001f));
    }
}

void test_cab_frame_capture() {
    hud::CabFrameCapture capture;
    std::array<float, 32> matrices{};
    for (unsigned i = 0; i < 4; ++i) matrices[i * 5] = 1.0f;
    matrices[16] = 0.65f;
    matrices[21] = 1.15f;
    matrices[18] = -0.002f;
    matrices[22] = -0.004f;
    matrices[30] = -1.0f;
    std::array<float, 13> material{};
    capture.observe_cab(matrices, material);
    CHECK(!capture.take());
    material[12] = 1.0f;
    auto unrelated = matrices;
    unrelated[30] = 0.0f;
    capture.observe_cab(unrelated, material);
    CHECK(!capture.has_cab());
    capture.observe_cab(matrices, material);
    capture.observe_taa(0.001f, -0.002f);
    const auto native_taa = capture.take();
    CHECK(native_taa.has_value());
    if (native_taa) {
        CHECK(near(native_taa->model_to_clip[2], 0.0f, 1e-6f));
        CHECK(near(native_taa->model_to_clip[6], 0.0f, 1e-6f));
    }
    CHECK(!capture.take());
    capture.observe_cab(matrices, material);
    auto native_no_taa = capture.take();
    CHECK(native_no_taa.has_value());
    if (native_no_taa) {
        CHECK(native_no_taa->model_to_clip[2] == matrices[18]);
        CHECK(native_no_taa->model_to_clip[6] == matrices[22]);
        // The native TAA shader may already exist when the HUD loads. Recover
        // the projection center from the camera rather than retaining jitter.
        native_no_taa->match_projection_center(0.01f, -0.03f);
        CHECK(near(native_no_taa->model_to_clip[2], 0.01f, 1e-6f));
        CHECK(near(native_no_taa->model_to_clip[6], -0.03f, 1e-6f));
        CHECK(near(native_no_taa->model_to_clip[0], 0.65f, 1e-6f));
        CHECK(near(native_no_taa->model_to_clip[5], 1.15f, 1e-6f));
    }
}

void test_windscreen_cab_projection() {
    // Captured ETS2 cab model->view and unjittered model->clip matrices from fg_cab_vertex_constants.bin.
    const float cab_view[16] = {
        1.0f, -0.00246f, 0.00005f, 0.69241f,
        0.00246f, 0.99777f, -0.06665f, -0.12335f,
        0.00011f, 0.06665f, 0.99778f, -0.62763f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    const float cab_clip[16] = {
        0.62932f, -0.00154f, 0.00021f, 0.43564f,
        0.00275f, 1.11632f, -0.07436f, -0.13814f,
        0.0f, 0.00045f, 0.00670f, 0.09646f,
        -0.00011f, -0.06665f, -0.99778f, 0.62763f
    };

    hud::TelemetrySnapshot t{};
    t.truck_config_revision = 1;
    hud::WindscreenMount mount{};
    hud::WindscreenProjector projector;

    const auto q = projector.project_cab(t, cab_view, cab_clip, mount);
    CHECK(q.visible);
    const float tl_x = q.clip_vertices[0].x / q.clip_vertices[0].w;
    const float tr_x = q.clip_vertices[1].x / q.clip_vertices[1].w;
    CHECK(near(tl_x, -tr_x, 0.01f));
    CHECK(near(q.clip_vertices[0].w, 0.95f, 0.05f));

    // Completely independent of SCS world coordinates and speed.
    t.truck_world_position = {50000.0f, 100.0f, 50000.0f};
    t.speed_mps = 40.0f;
    const auto q_moved = projector.project_cab(t, cab_view, cab_clip, mount);
    CHECK(q_moved.visible);
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(q_moved.clip_vertices[i].x == q.clip_vertices[i].x);
        CHECK(q_moved.clip_vertices[i].y == q.clip_vertices[i].y);
        CHECK(q_moved.clip_vertices[i].z == q.clip_vertices[i].z);
        CHECK(q_moved.clip_vertices[i].w == q.clip_vertices[i].w);
    }

    // Yawing camera left by 25 deg around driver eye shifts quad right in NDC
    // while keeping the calibrated eye anchor fixed.
    const float angle = 25.0f * std::numbers::pi_v<float> / 180.0f;
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    // Eye in cab model space from cab_view: (-R^T * t)
    const hud::Vec3 eye{
        -(cab_view[0] * cab_view[3] + cab_view[4] * cab_view[7] + cab_view[8]  * cab_view[11]),
        -(cab_view[1] * cab_view[3] + cab_view[5] * cab_view[7] + cab_view[9]  * cab_view[11]),
        -(cab_view[2] * cab_view[3] + cab_view[6] * cab_view[7] + cab_view[10] * cab_view[11])
    };
    // Compose Ry(angle) * cab_view (left-multiply upper-left 3x3 rotation, recompute t = -R_yaw * eye).
    float yaw_view[16]{};
    float yaw_clip[16]{};
    // Extract projection P from cab_clip * inverse(cab_view) isn't needed; apply Ry around eye directly.
    const float proj_x = 0.62932f;
    const float proj_y = 1.11881f;
    auto make_yawed = [&](float cv[16], float cc[16]) {
        // R_new = Ry(-angle) * R_old (camera yaws left by `angle`, so world shifts right in view space)
        for (int col = 0; col < 3; ++col) {
            const float x = cab_view[0 * 4 + col];
            const float y = cab_view[1 * 4 + col];
            const float z = cab_view[2 * 4 + col];
            cv[0 * 4 + col] = c * x - s * z;
            cv[1 * 4 + col] = y;
            cv[2 * 4 + col] = s * x + c * z;
        }
        cv[3]  = -(cv[0] * eye.x + cv[1] * eye.y + cv[2]  * eye.z);
        cv[7]  = -(cv[4] * eye.x + cv[5] * eye.y + cv[6]  * eye.z);
        cv[11] = -(cv[8] * eye.x + cv[9] * eye.y + cv[10] * eye.z);
        cv[15] = 1.0f;
        for (int col = 0; col < 4; ++col) {
            cc[0 * 4 + col] = proj_x * cv[0 * 4 + col];
            cc[1 * 4 + col] = proj_y * cv[1 * 4 + col];
            cc[2 * 4 + col] = -cv[2 * 4 + col];
            cc[3 * 4 + col] = -cv[2 * 4 + col];
        }
    };
    make_yawed(yaw_view, yaw_clip);
    const auto q_yaw = projector.project_cab(t, yaw_view, yaw_clip, mount);
    CHECK(q_yaw.visible);
    CHECK((q_yaw.clip_vertices[0].x / q_yaw.clip_vertices[0].w) > tl_x + 0.1f);

    // Config revision change recalibrates for RHD and re-centers horizontally.
    t.truck_config_revision = 2;
    const float rhd_view[16] = {
        1.0f, -0.00246f, 0.00005f, -0.69241f,
        0.00246f, 0.99777f, -0.06665f, -0.12335f,
        0.00011f, 0.06665f, 0.99778f, -0.62763f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    const float rhd_clip[16] = {
        0.62932f, -0.00154f, 0.00021f, -0.43564f,
        0.00275f, 1.11632f, -0.07436f, -0.13814f,
        0.0f, 0.00045f, 0.00670f, 0.09646f,
        -0.00011f, -0.06665f, -0.99778f, 0.62763f
    };
    const auto q_rhd = projector.project_cab(t, rhd_view, rhd_clip, mount);
    CHECK(q_rhd.visible);
    CHECK(near(q_rhd.clip_vertices[0].x / q_rhd.clip_vertices[0].w,
               -(q_rhd.clip_vertices[1].x / q_rhd.clip_vertices[1].w), 0.01f));
}

void test_hud_config_parse_and_roundtrip() {
    // Default mount conversion.
    const hud::HudConfig def{};
    const auto def_mount = def.to_mount();
    CHECK(near(def_mount.width_m, 0.44f));
    CHECK(near(def_mount.height_m, 0.2475f));
    CHECK(near(def_mount.head_relative_offset.x, 0.0f));
    CHECK(near(def_mount.head_relative_offset.y, -0.02f));
    CHECK(near(def_mount.head_relative_offset.z, -0.95f));
    CHECK(near(def_mount.pitch_rake_rad, -0.14f, 0.002f));
    CHECK(near(def_mount.yaw_rad, 0.0f));
    CHECK(near(def_mount.opacity, 0.92f));

    const char* visibility_keys[] = {"show_roll", "show_pitch", "show_heading",
        "show_flight_path_marker", "show_boresight", "show_combiner_brackets", "show_map",
        "level_horizon"};
    for (const char* key : visibility_keys) {
        CHECK(hud::format_hud_config(def).find(std::string(key) + " = 1") != std::string::npos);
        std::string visibility_report;
        const auto hidden = hud::parse_hud_config(std::string("[hud]\n") + key + " = 0\n", &visibility_report);
        CHECK(visibility_report.empty());
        const auto formatted = hud::format_hud_config(hidden);
        for (const char* other : visibility_keys) {
            CHECK(formatted.find(std::string(other) + (std::string_view(other) == key ? " = 0" : " = 1")) != std::string::npos);
        }
        CHECK(hud::format_hud_config(hud::parse_hud_config(formatted)) == formatted);
    }

    // Custom INI with comments, whitespace, mixed case, and an unknown key.
    const std::string ini =
        "; leading comment\n"
        "# hash comment\n"
        "[ HUD ]\n"
        "  Enabled = 0\n"
        "  scale = 1.50 # inline comment\n"
        "  Offset_X_m = 0.12\n"
        "  offset_y_m = 0.05 ; inline\n"
        "  distance_m = 1.2\n"
        "  pitch_deg = -12.5\n"
        "  yaw_deg = 4.0\n"
        "  opacity = 0.75\n"
        "  bogus_key = 123\n";
    std::string report;
    const auto parsed = hud::parse_hud_config(ini, &report);
    CHECK(!parsed.enabled);
    CHECK(near(parsed.scale, 1.5f));
    CHECK(near(parsed.offset_x_m, 0.12f));
    CHECK(near(parsed.offset_y_m, 0.05f));
    CHECK(near(parsed.distance_m, 1.2f));
    CHECK(near(parsed.pitch_deg, -12.5f));
    CHECK(near(parsed.yaw_deg, 4.0f));
    CHECK(near(parsed.opacity, 0.75f));
    CHECK(report.find("hud.bogus_key") != std::string::npos);

    // Clamping out-of-range values.
    const auto low = hud::parse_hud_config("[hud]\nscale = 0.01\ndistance_m = 0.05\n");
    CHECK(near(low.scale, 0.25f));
    CHECK(near(low.distance_m, 0.30f));

    const auto high = hud::parse_hud_config("[hud]\nscale = 10.0\nopacity = 2.0\n");
    CHECK(near(high.scale, 3.0f));
    CHECK(near(high.opacity, 1.0f));

    const auto line = hud::parse_hud_config("[driving_line]\nlead_distance_m=320\nlane_change_distance_m=75\narrow_length_m=1.35\narrow_interval_m=2.0\n"
                                            "audio_reactive=0\naudio_sensitivity=1.5\naudio_wave_speed_mps=70\n"
                                            "audio_bass_cutoff_hz=85\naudio_intensity=0.6\naudio_pulse_length_m=9.5\n"
                                            "audio_falloff_distance_m=180\naudio_cooldown_s=0.18\n"
                                            "audio_glow_intensity=0\naudio_lift_intensity=2.5\naudio_thread_intensity=0.5\n");
    const auto saved = hud::format_hud_config(line);
    CHECK(saved.find("lead_distance_m = 320") != std::string::npos);
    CHECK(saved.find("lane_change_distance_m = 75") != std::string::npos);
    CHECK(near(line.driving_line.arrow_length_m, 1.35f));
    CHECK(near(line.driving_line.arrow_interval_m, 2.0f));
    const auto saved_line = hud::parse_hud_config(saved);
    CHECK(near(saved_line.driving_line.arrow_length_m, 1.35f));
    CHECK(near(saved_line.driving_line.arrow_interval_m, 2.0f));
    CHECK(!line.driving_line.audio_reactive);
    CHECK(near(line.driving_line.audio_sensitivity, 1.5f));
    CHECK(near(line.driving_line.audio_wave_speed_mps, 70.0f));
    CHECK(!saved_line.driving_line.audio_reactive);
    CHECK(near(saved_line.driving_line.audio_sensitivity, 1.5f));
    CHECK(near(saved_line.driving_line.audio_wave_speed_mps, 70.0f));
    CHECK(near(line.driving_line.audio_bass_cutoff_hz, 85.0f));
    CHECK(near(line.driving_line.audio_intensity, 0.6f));
    CHECK(near(line.driving_line.audio_pulse_length_m, 9.5f));
    CHECK(near(line.driving_line.audio_falloff_distance_m, 180.0f));
    CHECK(near(line.driving_line.audio_cooldown_s, 0.18f));
    CHECK(near(saved_line.driving_line.audio_bass_cutoff_hz, 85.0f));
    CHECK(near(saved_line.driving_line.audio_intensity, 0.6f));
    CHECK(near(line.driving_line.audio_glow_intensity, 0.0f));
    CHECK(near(line.driving_line.audio_lift_intensity, 2.5f));
    CHECK(near(line.driving_line.audio_thread_intensity, 0.5f));
    CHECK(near(saved_line.driving_line.audio_glow_intensity, 0.0f));
    CHECK(near(saved_line.driving_line.audio_lift_intensity, 2.5f));
    CHECK(near(saved_line.driving_line.audio_thread_intensity, 0.5f));
    CHECK(near(saved_line.driving_line.audio_pulse_length_m, 9.5f));
    CHECK(near(saved_line.driving_line.audio_falloff_distance_m, 180.0f));
    CHECK(near(saved_line.driving_line.audio_cooldown_s, 0.18f));
    std::string legacy_audio_report;
    const auto legacy_audio = hud::parse_hud_config("[driving_line]\naudio_pulse_duration_s=0.35\naudio_falloff_distance_m=0\n",
                                                    &legacy_audio_report);
    CHECK(legacy_audio_report.empty());
    CHECK(near(legacy_audio.driving_line.audio_glow_intensity, 1.0f));
    CHECK(near(legacy_audio.driving_line.audio_lift_intensity, 1.0f));
    CHECK(near(legacy_audio.driving_line.audio_thread_intensity, 1.0f));
    CHECK(near(legacy_audio.driving_line.audio_falloff_distance_m, 0.0f));

    const auto fatigue = hud::parse_hud_config("[driving_line]\n"
        "anti_fatigue=0\ncruise_speed_mps=20\n"
        "lane_drift_alert=0\ndrift_threshold_m=0.9\ndrift_clear_m=0.5\n"
        "drift_debounce_s=0.6\ndrift_glow_distance_m=40\ndrift_glow_period_s=1.4\n"
        "[cruise_transform]\n"
        "enabled=0\nmode=condense\ncruise_speed_mps=19.5\nenter_delay_s=3.5\n"
        "steering_threshold=0.25\ninterrupt_lookahead_m=180\nwave_speed_mps=95\n"
        "transition_s=0.55\nsplit_offset_m=1.60\nwing_roll_deg=18.0\n"
        "condense_stride=8\ncondense_lift_m=0.12\ncenter_thread=0\n");
    const auto fatigue_formatted = hud::format_hud_config(fatigue);
    const auto fatigue_saved = hud::parse_hud_config(fatigue_formatted);
    const auto shared = fatigue_formatted.find("master and shared speed settings");
    const auto drift = fatigue_formatted.find("lane-drift alert\n");
    const auto ct_section = fatigue_formatted.find("[cruise_transform]\n");
    CHECK(shared < drift && drift < ct_section);
    CHECK(fatigue_formatted.find("drift_glow_period_s =") > drift);
    CHECK(fatigue_formatted.find("drift_flash_hz =") == std::string::npos);
    CHECK(fatigue_formatted.find("near_cutout =") == std::string::npos);
    CHECK(fatigue_formatted.find("cruise_cadence =") == std::string::npos);
    CHECK(fatigue_formatted.find("monotony_pulse =") == std::string::npos);
    const auto& anti = fatigue_saved.driving_line.anti_fatigue;
    CHECK(!anti.enabled && !anti.lane_drift_alert);
    CHECK(near(anti.cruise_speed_mps, 20.0f));
    CHECK(near(anti.drift_threshold_m, 0.9f) && near(anti.drift_clear_m, 0.5f));
    CHECK(near(anti.drift_debounce_s, 0.6f) && near(anti.drift_glow_distance_m, 40.0f) && near(anti.drift_glow_period_s, 1.4f));
    const auto& ct = anti.cruise_transform;
    CHECK(!ct.enabled && ct.mode == satnav::CruiseTransformMode::condense);
    CHECK(near(ct.cruise_speed_mps, 19.5f) && near(ct.enter_delay_s, 3.5f));
    CHECK(near(ct.steering_threshold, 0.25f) && near(ct.interrupt_lookahead_m, 180.0f));
    CHECK(near(ct.wave_speed_mps, 95.0f) && near(ct.transition_s, 0.55f));
    CHECK(near(ct.split_offset_m, 1.60f) && near(ct.wing_roll_deg, 18.0f));
    CHECK(ct.condense_stride == 8 && near(ct.condense_lift_m, 0.12f) && !ct.center_thread);

    // Mode parsing for unzip & split_wing, plus clamping and invalid value handling.
    std::string ct_mode_report;
    const auto ct_unzip = hud::parse_hud_config("[cruise_transform]\nmode=unzip\ncondense_stride=1\nwing_roll_deg=90\n",
                                                &ct_mode_report);
    CHECK(ct_mode_report.empty());
    CHECK(ct_unzip.driving_line.anti_fatigue.cruise_transform.mode == satnav::CruiseTransformMode::unzip);
    CHECK(ct_unzip.driving_line.anti_fatigue.cruise_transform.condense_stride == 2);
    CHECK(near(ct_unzip.driving_line.anti_fatigue.cruise_transform.wing_roll_deg, 60.0f));
    const auto ct_high = hud::parse_hud_config("[cruise_transform]\ncondense_stride=99\nsplit_offset_m=-2\n");
    CHECK(ct_high.driving_line.anti_fatigue.cruise_transform.condense_stride == 30);
    CHECK(near(ct_high.driving_line.anti_fatigue.cruise_transform.split_offset_m, 0.0f));
    std::string bad_ct_report;
    const auto bad_ct = hud::parse_hud_config("[cruise_transform]\nmode=bogus\ncondense_stride=abc\n", &bad_ct_report);
    CHECK(bad_ct_report.find("cruise_transform.mode") != std::string::npos);
    CHECK(bad_ct_report.find("cruise_transform.condense_stride") != std::string::npos);
    CHECK(bad_ct.driving_line.anti_fatigue.cruise_transform.mode == satnav::CruiseTransformMode::split_wing);
    CHECK(bad_ct.driving_line.anti_fatigue.cruise_transform.condense_stride == 6);

    std::string multi_ct_report;
    const auto multi_ct = hud::parse_hud_config(
        "[cruise_transform]\nmode=split_wing, unzip, condense, unzip\n"
        "hold_min_s=4\nhold_max_s=9\nswitch_min_s=1.5\nswitch_max_s=3\n", &multi_ct_report);
    CHECK(multi_ct_report.empty());
    const auto multi_saved = hud::parse_hud_config(hud::format_hud_config(multi_ct));
    const auto& multi = multi_saved.driving_line.anti_fatigue.cruise_transform;
    CHECK(multi.mode == (satnav::CruiseTransformMode::split_wing | satnav::CruiseTransformMode::unzip |
                         satnav::CruiseTransformMode::condense));
    CHECK(near(multi.hold_min_s, 4.0f) && near(multi.hold_max_s, 9.0f));
    CHECK(near(multi.switch_min_s, 1.5f) && near(multi.switch_max_s, 3.0f));
    const auto invalid_modes = hud::parse_hud_config("[cruise_transform]\nmode=unzip, bogus\n", &multi_ct_report);
    CHECK(multi_ct_report.find("cruise_transform.mode") != std::string::npos);
    CHECK(invalid_modes.driving_line.anti_fatigue.cruise_transform.mode == satnav::CruiseTransformMode::split_wing);
    const auto reversed_times = hud::parse_hud_config(
        "[cruise_transform]\nhold_min_s=12\nhold_max_s=2\nswitch_min_s=1.5\nswitch_max_s=0.1\n");
    const auto& reversed = reversed_times.driving_line.anti_fatigue.cruise_transform;
    CHECK(near(reversed.hold_min_s, 12.0f) && near(reversed.hold_max_s, 12.0f));
    CHECK(near(reversed.switch_min_s, 1.5f) && near(reversed.switch_max_s, 1.5f));

    std::string manual_report;
    const auto manual = hud::parse_hud_config(
        "[cruise_transform]\nmode=unzip\nsequence_override=1\nsequence=condense, split_wing, condense, unzip\n",
        &manual_report);
    CHECK(manual_report.empty());
    const auto manual_saved = hud::parse_hud_config(hud::format_hud_config(manual));
    const auto& manual_ct = manual_saved.driving_line.anti_fatigue.cruise_transform;
    const std::vector expected_sequence{satnav::CruiseTransformMode::condense, satnav::CruiseTransformMode::split_wing,
                                        satnav::CruiseTransformMode::condense, satnav::CruiseTransformMode::unzip};
    CHECK(manual_ct.sequence_override && manual_ct.sequence == expected_sequence);
    CHECK(manual_ct.mode == satnav::CruiseTransformMode::unzip);
    const auto invalid_sequence = hud::parse_hud_config("[cruise_transform]\nsequence=condense, bogus\n", &manual_report);
    CHECK(manual_report.find("cruise_transform.sequence") != std::string::npos);
    CHECK(!invalid_sequence.driving_line.anti_fatigue.cruise_transform.sequence_override);

    // All 13 cruise modes and extended parameters round-trip cleanly.
    std::string all13_report;
    const auto all13 = hud::parse_hud_config(
        "[driving_line]\n"
        "audio_3d_intensity=1.75\nnormal_arrow_3d=0.60\n"
        "[cruise_transform]\n"
        "mode=condense, comet, morse, constellation, double_helix, unzip, runway, maglev, split_wing, origami, breathing, heartbeat, ripple\n"
        "sequence_override=1\n"
        "sequence=ripple, condense, comet, comet, origami, double_helix\n"
        "switch_sweep_fraction=0.40\nlift_ceiling_m=1.25\n"
        "stereo_depth_scale=1.35\nground_reflection=0.65\nnear_taper_m=18.0\naltitude_color_shift=0.50\n"
        "comet_spacing_m=30\ncomet_tail_m=9\ncomet_speed_mps=14\n"
        "morse_unit_m=2.5\nconstellation_spacing_m=5\nconstellation_spread_m=0.50\nconstellation_height_m=1.05\n"
        "helix_wavelength_m=68\nhelix_radius_m=0.80\nhelix_height_m=0.45\nhelix_period_s=10\n"
        "runway_spacing_m=8\nrunway_height_m=0.70\nmaglev_crossbar_m=10\norigami_max_deg=70\norigami_period_s=6\n"
        "origami_wavelength_m=42\norigami_lift_m=0.48\n"
        "breathing_amplitude=0.25\nbreathing_period_s=9\nbreathing_wavelength_m=44\nbreathing_lift_m=0.38\n"
        "heartbeat_spacing_m=40\nheartbeat_lateral_m=1.10\nheartbeat_height_m=0.92\n"
        "ripple_wavelength_m=20\nripple_height_m=0.46\nripple_spread_m=1.30\n", &all13_report);
    CHECK(all13_report.empty());
    const auto all13_saved = hud::parse_hud_config(hud::format_hud_config(all13), &all13_report);
    CHECK(all13_report.empty());
    const auto& c13 = all13_saved.driving_line.anti_fatigue.cruise_transform;
    CHECK(near(all13_saved.driving_line.audio_3d_intensity, 1.75f) &&
          near(all13_saved.driving_line.normal_arrow_3d, 0.60f));
    CHECK(c13.mode == satnav::kAllCruiseTransformModes);
    CHECK(c13.sequence.size() == 6 && c13.sequence[2] == satnav::CruiseTransformMode::comet &&
          c13.sequence[3] == satnav::CruiseTransformMode::comet);
    CHECK(near(c13.switch_sweep_fraction, 0.40f) && near(c13.lift_ceiling_m, 1.25f));
    CHECK(near(c13.stereo_depth_scale, 1.35f) && near(c13.ground_reflection, 0.65f) &&
          near(c13.near_taper_m, 18.0f) && near(c13.altitude_color_shift, 0.50f));
    CHECK(near(c13.comet_spacing_m, 30.0f) && near(c13.morse_unit_m, 2.5f));
    CHECK(near(c13.constellation_height_m, 1.05f) && near(c13.runway_height_m, 0.70f));
    CHECK(near(c13.helix_wavelength_m, 68.0f) && near(c13.helix_height_m, 0.45f) &&
          near(c13.origami_max_deg, 70.0f));
    CHECK(near(c13.origami_wavelength_m, 42.0f) && near(c13.origami_lift_m, 0.48f));
    CHECK(near(c13.breathing_amplitude, 0.25f) && near(c13.breathing_wavelength_m, 44.0f) &&
          near(c13.breathing_lift_m, 0.38f));
    CHECK(near(c13.heartbeat_lateral_m, 1.10f) && near(c13.heartbeat_height_m, 0.92f) &&
          near(c13.ripple_height_m, 0.46f) && near(c13.ripple_spread_m, 1.30f));

    // Retired keys from older INIs are silently skipped without parse warnings.
    std::string legacy_fatigue_report;
    const auto old_drift = hud::parse_hud_config(
        "[driving_line]\ndrift_flash_distance_m=42\ndrift_flash_hz=6\n"
        "near_cutout=1\nnear_cutout_m=12\nspacing_speed_mps=14\n"
        "cruise_cadence=1\ncadence_draw=3\ncadence_skip=2\n"
        "monotony_pulse=1\nmonotony_trigger_s=30\npulse_speed_mps=110\npulse_period_s=2\n",
        &legacy_fatigue_report);
    CHECK(legacy_fatigue_report.empty());
    CHECK(near(old_drift.driving_line.anti_fatigue.drift_glow_distance_m, 42.0f));
    CHECK(near(old_drift.driving_line.anti_fatigue.drift_glow_period_s, 1.0f));
    std::string invalid_fatigue_report;
    const auto invalid_fatigue = hud::parse_hud_config("[driving_line]\ndrift_glow_period_s=0\n", &invalid_fatigue_report);
    CHECK(!invalid_fatigue_report.empty());
    CHECK(near(invalid_fatigue.driving_line.anti_fatigue.drift_glow_period_s, 1.0f));

    const auto old_audio = hud::parse_hud_config("[driving_line]\naudio_wave_speed_mps=140\n");
    CHECK(near(old_audio.driving_line.audio_wave_speed_mps, 45.0f));
    const auto custom_audio = hud::parse_hud_config("[driving_line]\naudio_wave_speed_mps=55\n");
    CHECK(near(custom_audio.driving_line.audio_wave_speed_mps, 55.0f));
    const auto new_audio = hud::parse_hud_config("[driving_line]\naudio_wave_speed_mps=140\naudio_intensity=1\n");
    CHECK(near(new_audio.driving_line.audio_wave_speed_mps, 140.0f));

    // format_hud_config -> parse_hud_config round-trip.
    const std::string formatted = hud::format_hud_config(parsed);
    std::string rt_report;
    const auto roundtrip = hud::parse_hud_config(formatted, &rt_report);
    CHECK(rt_report.empty());
    CHECK(roundtrip.enabled == parsed.enabled);
    CHECK(near(roundtrip.scale, parsed.scale, 0.005f));
    CHECK(near(roundtrip.offset_x_m, parsed.offset_x_m, 0.001f));
    CHECK(near(roundtrip.offset_y_m, parsed.offset_y_m, 0.001f));
    CHECK(near(roundtrip.distance_m, parsed.distance_m, 0.001f));
    CHECK(near(roundtrip.pitch_deg, parsed.pitch_deg, 0.05f));
    CHECK(near(roundtrip.yaw_deg, parsed.yaw_deg, 0.05f));
    CHECK(near(roundtrip.opacity, parsed.opacity, 0.005f));

    // load_hud_config creates default file when missing and reloads cleanly.
    const auto tmp = std::filesystem::temp_directory_path() / "ets2_satnav_hud_config_test.ini";
    std::error_code ec;
    std::filesystem::remove(tmp, ec);
    std::string load_report;
    const auto created = hud::load_hud_config(tmp, &load_report);
    CHECK(std::filesystem::exists(tmp));
    CHECK(created.enabled);
    CHECK(near(created.scale, 1.0f));
    CHECK(load_report.find("wrote default") != std::string::npos);

    const auto reloaded = hud::load_hud_config(tmp, &load_report);
    CHECK(reloaded.enabled);
    CHECK(near(reloaded.scale, 1.0f));
    CHECK(near(reloaded.distance_m, 0.95f));
    CHECK(load_report.find("loaded HUD config") != std::string::npos);
    std::filesystem::remove(tmp, ec);
}

void test_hud_config_projection_scaling_and_offset() {
    hud::TelemetrySnapshot t{};
    t.cabin_position = {0.0f, 1.8f, -1.2f};
    t.head_position = {-0.55f, 0.72f, 0.15f};

    hud::CameraSnapshot cam{};
    cam.valid = true;
    cam.fov_deg = 60.0f;
    cam.position = {-0.55f, 2.52f, -1.05f};
    cam.rotation = {1.0f, 0.0f, 0.0f, 0.0f};
    cam.projection = hud::make_perspective_rh_zo(60.0f * std::numbers::pi_v<float> / 180.0f,
                                                 16.0f / 9.0f, 0.1f, 500.0f);
    cam.truck_position = {0.0f, 0.0f, 0.0f};
    cam.truck_rotation = {1.0f, 0.0f, 0.0f, 0.0f};

    hud::HudConfig base{};
    base.offset_y_m = 0.0f;
    base.pitch_deg = 0.0f;

    hud::HudConfig scaled = base;
    scaled.scale = 1.5f;

    hud::HudConfig shifted = base;
    shifted.offset_x_m = 0.10f;
    shifted.offset_y_m = 0.08f;

    hud::WindscreenProjector projector;
    const auto q_base = projector.project(t, cam, base.to_mount());
    const auto q_scaled = projector.project(t, cam, scaled.to_mount());
    const auto q_shifted = projector.project(t, cam, shifted.to_mount());
    CHECK(q_base.visible && q_scaled.visible && q_shifted.visible);

    auto ndc_bounds = [](const hud::ProjectedQuad& q) {
        const float tl_x = q.clip_vertices[0].x / q.clip_vertices[0].w;
        const float tr_x = q.clip_vertices[1].x / q.clip_vertices[1].w;
        const float tl_y = q.clip_vertices[0].y / q.clip_vertices[0].w;
        const float bl_y = q.clip_vertices[3].y / q.clip_vertices[3].w;
        struct B { float w, h, cx, cy; };
        return B{tr_x - tl_x, tl_y - bl_y, 0.5f * (tl_x + tr_x), 0.5f * (tl_y + bl_y)};
    };

    const auto b_base = ndc_bounds(q_base);
    const auto b_scaled = ndc_bounds(q_scaled);
    const auto b_shifted = ndc_bounds(q_shifted);

    CHECK(near(b_scaled.w / b_base.w, 1.5f, 1e-3f));
    CHECK(near(b_scaled.h / b_base.h, 1.5f, 1e-3f));
    CHECK(b_shifted.cx > b_base.cx + 0.05f);
    CHECK(b_shifted.cy > b_base.cy + 0.05f);
}

void test_hud_config_color_palette() {
    auto rgb = [](int r, int g, int b) {
        return hud::RgbColor{
            static_cast<std::uint8_t>(r),
            static_cast<std::uint8_t>(g),
            static_cast<std::uint8_t>(b)
        };
    };

    // Hex color parse/format helpers.
    hud::RgbColor c{};
    CHECK(hud::parse_hex_color("#40FFA8", c));
    CHECK(c == rgb(64, 255, 168));
    CHECK(hud::format_hex_color(c) == "#40FFA8");
    CHECK(hud::parse_hex_color("0a1b2c", c));
    CHECK(c == rgb(0x0A, 0x1B, 0x2C));
    CHECK(!hud::parse_hex_color("#12345", c));
    CHECK(!hud::parse_hex_color("#12345G", c));
    CHECK(!hud::parse_hex_color("", c));

    // Explicit [hud.colors] with #RRGGBB, RRGGBB, inline # and ; comments, and an invalid color.
    const std::string ini =
        "[hud]\n"
        "scale = 1.25 # inline comment still works\n"
        "[hud.colors]\n"
        "primary = #FFAA00 # amber primary\n"
        "primary_dim = cc8800 ; bare hex\n"
        "accent = #00ccff\n"
        "caution = #FFEE33\n"
        "alert = #FF2211\n"
        "flash = #FFFFFF\n"
        "shadow = #100A00\n"
        "glass_fill = #1A1204\n";
    std::string report;
    const auto parsed = hud::parse_hud_config(ini, &report);
    CHECK(report.empty());
    CHECK(near(parsed.scale, 1.25f));
    CHECK(parsed.palette.primary == rgb(0xFF, 0xAA, 0x00));
    CHECK(parsed.palette.primary_dim == rgb(0xCC, 0x88, 0x00));
    CHECK(parsed.palette.accent == rgb(0x00, 0xCC, 0xFF));
    CHECK(parsed.palette.caution == rgb(0xFF, 0xEE, 0x33));
    CHECK(parsed.palette.alert == rgb(0xFF, 0x22, 0x11));
    CHECK(parsed.palette.flash == rgb(0xFF, 0xFF, 0xFF));
    CHECK(parsed.palette.shadow == rgb(0x10, 0x0A, 0x00));
    CHECK(parsed.palette.glass_fill == rgb(0x1A, 0x12, 0x04));

    // Lossless format -> parse round-trip of custom palette.
    const std::string formatted = hud::format_hud_config(parsed);
    std::string rt_report;
    const auto roundtrip = hud::parse_hud_config(formatted, &rt_report);
    CHECK(rt_report.empty());
    CHECK(roundtrip.palette == parsed.palette);

    // Invalid hex color keeps default and reports problem.
    std::string bad_report;
    const auto bad = hud::parse_hud_config("[hud.colors]\naccent = #ZZZZZZ\n", &bad_report);
    CHECK(bad.palette.accent == hud::HudPalette{}.accent);
    CHECK(bad_report.find("hud.colors.accent") != std::string::npos);

    // Auto-tint derived tones when only primary is overridden.
    const auto auto_tinted = hud::parse_hud_config("[hud.colors]\nprimary = #FFAA00\n");
    CHECK(auto_tinted.palette.primary == rgb(0xFF, 0xAA, 0x00));
    CHECK(auto_tinted.palette.primary_dim == rgb(204, 136, 0));
    CHECK(auto_tinted.palette.shadow == rgb(15, 10, 0));
    CHECK(auto_tinted.palette.glass_fill == rgb(23, 15, 0));
    CHECK(auto_tinted.palette.accent == hud::HudPalette{}.accent);

    // Explicit glass_fill overrides auto-tint while primary_dim/shadow still auto-tint.
    const auto partial = hud::parse_hud_config(
        "[hud.colors]\nprimary = #FFAA00\nglass_fill = #102030\n");
    CHECK(partial.palette.primary_dim == rgb(204, 136, 0));
    CHECK(partial.palette.shadow == rgb(15, 10, 0));
    CHECK(partial.palette.glass_fill == rgb(0x10, 0x20, 0x30));

    // Default primary keeps exact hand-tuned default tones.
    const auto def_primary = hud::parse_hud_config("[hud.colors]\nprimary = #40FFA8\n");
    CHECK(def_primary.palette == hud::HudPalette{});

    // load_hud_config backfills missing keys into an older [hud]-only file while preserving values.
    const auto tmp = std::filesystem::temp_directory_path() / "ets2_satnav_hud_complete_test.ini";
    std::error_code ec;
    std::filesystem::remove(tmp, ec);
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        out << "[hud]\nenabled = 1\nscale = 2.00\noffset_x_m = 0.000\noffset_y_m = -0.05\n"
               "distance_m = 0.950\npitch_deg = -8.0\nyaw_deg = 0.0\nopacity = 0.8\n";
    }
    std::string rep;
    const auto completed = hud::load_hud_config(tmp, &rep);
    CHECK(rep.find("completed HUD config") != std::string::npos);
    CHECK(near(completed.scale, 2.0f));
    CHECK(near(completed.offset_y_m, -0.05f));
    CHECK(near(completed.opacity, 0.8f));
    CHECK(completed.palette == hud::HudPalette{});
    {
        std::ifstream in(tmp);
        std::ostringstream ss;
        ss << in.rdbuf();
        CHECK(ss.str().find("[hud.colors]") != std::string::npos);
        CHECK(ss.str().find("primary = #40FFA8") != std::string::npos);
        CHECK(ss.str().find("show_roll = 1") != std::string::npos);
        CHECK(ss.str().find("show_combiner_brackets = 1") != std::string::npos);
    }

    // Re-loading the now-complete file does NOT rewrite it.
    const auto mtime_before = std::filesystem::last_write_time(tmp, ec);
    const auto reloaded = hud::load_hud_config(tmp, &rep);
    CHECK(rep.find("loaded HUD config from") != std::string::npos);
    CHECK(std::filesystem::last_write_time(tmp, ec) == mtime_before);
    CHECK(reloaded.palette == hud::HudPalette{});

    // Partial file with only primary = #FFAA00 backfills auto-tinted derived tones.
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        out << "[hud]\nscale = 1.50\n[hud.colors]\nprimary = #FFAA00\n";
    }
    const auto tinted = hud::load_hud_config(tmp, &rep);
    CHECK(rep.find("completed HUD config") != std::string::npos);
    CHECK(tinted.palette.primary == rgb(0xFF, 0xAA, 0x00));
    CHECK(tinted.palette.primary_dim == rgb(204, 136, 0));
    CHECK(tinted.palette.shadow == rgb(15, 10, 0));
    CHECK(tinted.palette.glass_fill == rgb(23, 15, 0));

    // File with an unknown/invalid entry is NOT overwritten on load.
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        out << "[hud]\nscale = 1.50\nbogus = 1\n";
    }
    const auto untouched = hud::load_hud_config(tmp, &rep);
    CHECK(rep.find("completed HUD config") == std::string::npos);
    CHECK(rep.find("hud.bogus") != std::string::npos);
    CHECK(near(untouched.scale, 1.50f));
    {
        std::ifstream in(tmp);
        std::ostringstream ss;
        ss << in.rdbuf();
        CHECK(ss.str().find("bogus = 1") != std::string::npos);
    }
    std::filesystem::remove(tmp, ec);
}

void test_world_pass_gate() {
    hud::WorldPassGate gate;
    int world_depth, mirror_depth, world_color, mirror_color;
    CHECK(!gate.claim(&world_color, &world_depth, true));
    gate.observe_depth(&world_depth);
    gate.observe_lighting(&mirror_depth);
    gate.observe_composition(&world_color, &world_depth);
    CHECK(!gate.observe_composition_draw(&world_color, &world_depth, true));
    gate.observe_lighting(&world_depth);
    gate.observe_composition(&mirror_color, &mirror_depth);
    CHECK(!gate.claim(&mirror_color, &mirror_depth, true));
    gate.observe_composition(&world_color, &world_depth);
    CHECK(!gate.claim(&world_color, &world_depth, true));
    CHECK(!gate.observe_composition_draw(&world_color, &world_depth, false));
    CHECK(gate.observe_composition_draw(&world_color, &world_depth, true));
    CHECK(!gate.claim(&world_color, &world_depth, false)); // cab viewport
    CHECK(!gate.claim(&mirror_color, &world_depth, true));
    CHECK(!gate.claim(&world_color, &mirror_depth, true));
    CHECK(gate.claim(&world_color, &world_depth, true));
    CHECK(!gate.claim(&world_color, &world_depth, true));
    gate.reset();
    CHECK(!gate.claim(&world_color, &world_depth, true));
    gate.observe_depth(&world_depth);
    gate.observe_lighting(&world_depth);
    gate.observe_composition(&world_color, &world_depth);
    CHECK(gate.observe_composition_draw(&world_color, &world_depth, true));
    CHECK(gate.claim(&world_color, &world_depth, true));
}

void test_media_wing_geometry_and_model() {
    // 1. Wing mount geometry: right side hinges at main right edge + gap and rotates toward driver (+Z, -X normal).
    hud::HudConfig cfg{};
    cfg.scale = 2.0f;
    cfg.yaw_deg = 0.0f;
    cfg.pitch_deg = 0.0f;
    cfg.media.side = hud::MediaPanelSide::right;
    cfg.media.layout = hud::MediaPanelLayout::portrait;
    cfg.media.gap_m = 0.03f;
    cfg.media.yaw_deg = 25.0f;

    const auto main_m = cfg.to_mount();
    const auto wing_r = cfg.to_media_mount();
    CHECK(wing_r.yaw_rad < 0.0f); // Negative yaw turns right wing inward toward driver.
    const hud::Quat q_r = hud::quat_from_euler_yxz(wing_r.yaw_rad, wing_r.pitch_rake_rad, 0.0f);
    // Inner (-X) edge of right wing must sit exactly at main content edge (0.81 * half_w) + gap_m.
    const hud::Vec3 inner_r = hud::rotate_vec(q_r, {-wing_r.width_m * 0.5f, 0.0f, 0.0f});
    const float inner_r_x = wing_r.head_relative_offset.x + inner_r.x;
    const float inner_r_z = wing_r.head_relative_offset.z + inner_r.z;
    CHECK(near(inner_r_x, main_m.head_relative_offset.x + main_m.width_m * 0.5f * 0.81f + cfg.media.gap_m, 1e-4f));
    CHECK(near(inner_r_z, main_m.head_relative_offset.z, 1e-4f));
    // Outer (+X) edge must be closer to driver (larger Z) than the hinge.
    const hud::Vec3 outer_r = hud::rotate_vec(q_r, {wing_r.width_m * 0.5f, 0.0f, 0.0f});
    CHECK(wing_r.head_relative_offset.z + outer_r.z > main_m.head_relative_offset.z + 0.01f);
    // Normal (+Z in local frame) must point left (-X) and toward driver (+Z).
    const hud::Vec3 normal_r = hud::rotate_vec(q_r, {0.0f, 0.0f, 1.0f});
    CHECK(normal_r.x < -0.3f && normal_r.z > 0.8f);

    // Left side mirrors cleanly with positive yaw and +X inward normal.
    cfg.media.side = hud::MediaPanelSide::left;
    cfg.media.layout = hud::MediaPanelLayout::landscape;
    const auto wing_l = cfg.to_media_mount();
    CHECK(wing_l.yaw_rad > 0.0f);
    CHECK(wing_l.width_m > wing_l.height_m); // Landscape aspect
    const hud::Quat q_l = hud::quat_from_euler_yxz(wing_l.yaw_rad, wing_l.pitch_rake_rad, 0.0f);
    const hud::Vec3 normal_l = hud::rotate_vec(q_l, {0.0f, 0.0f, 1.0f});
    CHECK(normal_l.x > 0.3f && normal_l.z > 0.8f);

    // 2. Media panel model: time formatting, timeline interpolation, auto-hide & night brightness.
    CHECK(hud::format_media_time(0.0) == "0:00");
    CHECK(hud::format_media_time(125.0) == "2:05");
    CHECK(hud::format_media_time(3661.0) == "1:01:01");

    hud::MediaSnapshot snap{};
    snap.has_session = true;
    snap.status = hud::MediaPlaybackStatus::playing;
    snap.title = "Track";
    snap.artist = "Artist";
    snap.duration_s = 200.0;
    snap.position_s = 50.0;
    snap.timeline_updated_steady_s = 10.0;
    snap.playback_rate = 1.0;

    hud::MediaPanelConfig mcfg{};
    mcfg.cover_art_brightness = 0.80f;
    mcfg.auto_hide_paused_s = 5.0f;

    const auto playing_state = hud::build_media_panel_state(snap, mcfg, 35.0, 0.75f);
    CHECK(playing_state.visible);
    CHECK(playing_state.has_duration);
    CHECK(near(playing_state.progress, 75.0f / 200.0f, 1e-3f));
    CHECK(playing_state.elapsed_text == "1:15");
    CHECK(playing_state.duration_text == "3:20");
    CHECK(near(playing_state.cover_art_brightness, 0.60f, 1e-3f)); // 0.80 * 0.75 night dimming

    // Paused auto-hide: visible at 2s, fading at 4.7s, hidden at 5.1s.
    snap.status = hud::MediaPlaybackStatus::paused;
    snap.status_changed_steady_s = 100.0;
    const auto p_vis = hud::build_media_panel_state(snap, mcfg, 102.0, 1.0f);
    CHECK(p_vis.visible && near(p_vis.alpha_scale, 1.0f, 1e-3f));
    const auto p_fade = hud::build_media_panel_state(snap, mcfg, 104.7, 1.0f);
    CHECK(p_fade.visible && p_fade.alpha_scale > 0.1f && p_fade.alpha_scale < 0.9f);
    const auto p_hid = hud::build_media_panel_state(snap, mcfg, 105.1, 1.0f);
    CHECK(!p_hid.visible);

    // auto_hide_paused_s = 0 keeps paused panel visible indefinitely.
    mcfg.auto_hide_paused_s = 0.0f;
    const auto p_stay = hud::build_media_panel_state(snap, mcfg, 999.0, 1.0f);
    CHECK(p_stay.visible && near(p_stay.alpha_scale, 1.0f, 1e-3f));

    // Spectrum propagation into MediaPanelState.
    hud::AudioSpectrumSnapshot spec{};
    spec.band_count = 20;
    spec.bands[3] = 0.72f;
    spec.peaks[3] = 0.91f;
    mcfg.visualizer = true;
    const auto with_viz = hud::build_media_panel_state(snap, mcfg, 999.0, 1.0f, &spec);
    CHECK(with_viz.show_visualizer);
    CHECK(with_viz.visualizer_bar_count == 20);
    CHECK(near(with_viz.visualizer_bands[3], 0.72f));
    CHECK(near(with_viz.visualizer_peaks[3], 0.91f));
    mcfg.visualizer = false;
    const auto no_viz = hud::build_media_panel_state(snap, mcfg, 999.0, 1.0f, &spec);
    CHECK(!no_viz.show_visualizer);
}

void test_media_config_roundtrip() {
    std::string report;
    const auto parsed = hud::parse_hud_config(
        "[hud.media]\n"
        "enabled = 1\n"
        "layout = landscape\n"
        "side = left\n"
        "scale = 1.25\n"
        "gap_m = 0.045\n"
        "offset_y_m = -0.080\n"
        "yaw_deg = 30.0\n"
        "opacity = 0.80\n"
        "show_cover_art = 0\n"
        "cover_art_brightness = 0.70\n"
        "auto_hide_paused_s = 12.5\n"
        "visualizer = 0\n"
        "visualizer_bars = 24\n"
        "visualizer_sensitivity = 1.75\n"
        "visualizer_decay = 0.92\n",
        &report);
    CHECK(report.empty());
    CHECK(parsed.media.enabled);
    CHECK(parsed.media.layout == hud::MediaPanelLayout::landscape);
    CHECK(parsed.media.side == hud::MediaPanelSide::left);
    CHECK(near(parsed.media.scale, 1.25f));
    CHECK(near(parsed.media.gap_m, 0.045f));
    CHECK(near(parsed.media.offset_y_m, -0.080f));
    CHECK(near(parsed.media.yaw_deg, 30.0f));
    CHECK(near(parsed.media.opacity, 0.80f));
    CHECK(!parsed.media.show_cover_art);
    CHECK(near(parsed.media.cover_art_brightness, 0.70f));
    CHECK(near(parsed.media.auto_hide_paused_s, 12.5f));
    CHECK(!parsed.media.visualizer);
    CHECK(parsed.media.visualizer_bars == 24);
    CHECK(near(parsed.media.visualizer_sensitivity, 1.75f));
    CHECK(near(parsed.media.visualizer_decay, 0.92f));

    const std::string formatted = hud::format_hud_config(parsed);
    const auto roundtrip = hud::parse_hud_config(formatted, &report);
    CHECK(report.empty());
    CHECK(roundtrip.media == parsed.media);

    // Out-of-range clamping.
    const auto clamped = hud::parse_hud_config(
        "[hud.media]\nscale = 9.0\nyaw_deg = 120.0\ncover_art_brightness = 0.01\nauto_hide_paused_s = -5.0\n"
        "visualizer_bars = 100\nvisualizer_sensitivity = 10.0\nvisualizer_decay = 0.01\n");
    CHECK(near(clamped.media.scale, 2.50f));
    CHECK(near(clamped.media.yaw_deg, 60.0f));
    CHECK(near(clamped.media.cover_art_brightness, 0.10f));
    CHECK(near(clamped.media.auto_hide_paused_s, 0.0f));
    CHECK(clamped.media.visualizer_bars == 32);
    CHECK(near(clamped.media.visualizer_sensitivity, 4.00f));
    CHECK(near(clamped.media.visualizer_decay, 0.10f));
}

} // namespace

int main() {
    test_world_pass_gate();
    CHECK(hud::HudConfig{}.driving_line.render_mode == satnav::DrivingLineRenderMode::native);
    const auto line_cfg = hud::parse_hud_config("[driving_line]\nrender_mode=gpu\nroad_offset_m=0.04\nworld_luminance=0.015\n");
    CHECK(line_cfg.driving_line.render_mode == satnav::DrivingLineRenderMode::gpu);
    CHECK(near(line_cfg.driving_line.road_offset_m, 0.04f));
    CHECK(near(line_cfg.driving_line.world_luminance, 0.015f));
    const auto line_saved = hud::parse_hud_config(hud::format_hud_config(line_cfg));
    CHECK(line_saved.driving_line.render_mode == satnav::DrivingLineRenderMode::gpu);
    CHECK(near(line_saved.driving_line.road_offset_m, 0.04f));
    CHECK(near(line_saved.driving_line.world_luminance, 0.015f));
    std::string bad_mode;
    const auto invalid_mode = hud::parse_hud_config("[driving_line]\nrender_mode=unknown\n", &bad_mode);
    CHECK(invalid_mode.driving_line.render_mode == satnav::DrivingLineRenderMode::native);
    CHECK(bad_mode.find("render_mode") != std::string::npos);
    test_gear_and_nav_formatting();
    test_speed_tape_and_overspeed();
    test_rpm_and_shift_lights();
    test_minimap();
    test_heading_wrap_and_attitude();
    test_g_force_clamping();
    test_windscreen_quad_projection_and_lhd_rhd();
    test_decode_camera_props();
    test_windscreen_uses_telemetry_truck_origin();
    test_cab_frame_capture();
    test_windscreen_cab_projection();
    test_hud_config_parse_and_roundtrip();
    test_hud_config_projection_scaling_and_offset();
    test_hud_config_color_palette();
    test_media_wing_geometry_and_model();
    test_media_config_roundtrip();

    if (failures != 0) {
        std::cerr << failures << " HUD test assertion(s) failed.\n";
        return 1;
    }
    std::cout << "All HUD core tests passed.\n";
    return 0;
}
