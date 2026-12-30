#include "route/anti_fatigue.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace satnav;

static void require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

static std::vector<Segment> straight() {
    const Point road[] = {{0, 0, 0}, {0, 0, -200}};
    return ribbon_segments(road);
}

static bool visible_at(const std::vector<Segment>& segments, float distance) {
    return std::any_of(segments.begin(), segments.end(), [distance](const Segment& s) {
        return std::abs(s.center_distance_m - distance) < 0.01f;
    });
}

static float first_pulse(const std::vector<Segment>& segments) {
    const auto it = std::find_if(segments.begin(), segments.end(), [](const Segment& s) {
        return s.extra_lift_m > 0.0f;
    });
    return it == segments.end() ? -1.0f : it->center_distance_m;
}

int main() {
    AntiFatigueController controller;
    AntiFatigueConfig config;
    AntiFatigueInput input;
    input.speed_mps = 80.0f / 3.6f;
    input.all_straight_cruise = true;
    config.cruise_cadence = false;
    auto segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(segments.size() == 188 && segments.front().center_distance_m == 12.5f,
            "highway cutout removes the first twelve meters");
    input.speed_mps = 30.0f / 3.6f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(segments.size() == 200, "low-speed guidance remains complete");

    input.speed_mps = 25.0f;
    config.near_cutout = false;
    config.cruise_cadence = true;
    segments = straight();
    segments[3].band = SegmentBand::yellow;
    segments[4].band = SegmentBand::red;
    segments[8].band = SegmentBand::green;
    segments[9].lane_change = true;
    controller.process(segments, input, config, 0, 1.0f);
    require(visible_at(segments, 3.5f) && visible_at(segments, 4.5f) &&
            visible_at(segments, 8.5f) && visible_at(segments, 9.5f),
            "curves and lane changes retain complete guidance");
    require(visible_at(segments, 10.5f) && visible_at(segments, 11.5f) &&
            visible_at(segments, 12.5f) && !visible_at(segments, 13.5f) && !visible_at(segments, 14.5f),
            "the cruise pattern draws three arrows and skips two");

    RibbonSmoother smoother;
    const Point initial[] = {{0, 0, 0}, {0, 0, -30}};
    auto path = smoother.update(initial, 0.016f);
    auto initial_pieces = ribbon_segments(path, smoother.phase());
    controller.process(initial_pieces, input, config, smoother.first_piece_index(), 1.0f);
    const Point advanced[] = {{0, 0, -6.25f}, {0, 0, -36.25f}};
    path = smoother.update(advanced, 0.016f);
    auto advanced_pieces = ribbon_segments(path, smoother.phase());
    controller.process(advanced_pieces, input, config, smoother.first_piece_index(), 1.0f);
    for (const auto& piece : advanced_pieces) {
        if (piece.start.z < -28.0f) continue;
        require(std::any_of(initial_pieces.begin(), initial_pieces.end(), [&](const auto& previous) {
            return std::abs(previous.start.z - piece.start.z) < 0.01f;
        }), "cadence stays anchored to the same world arrows as the truck advances");
    }

    const LaneChange shifts[] = {{{0, 0, 0}, {0, 0, -10}}};
    auto shift_pieces = ribbon_segments(initial, 0.0f, shifts);
    require(shift_pieces.front().lane_change, "ribbon marks a lane change at the truck");
    config.near_cutout = true;
    controller.process(shift_pieces, input, config, 0, 1.0f);
    require(visible_at(shift_pieces, 0.5f) && visible_at(shift_pieces, 9.5f),
            "the near-hood cutout cannot remove planned lane-change arrows");

    controller.reset();
    config.cruise_cadence = false;
    input.dt_seconds = 119.0f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(first_pulse(segments) < 0.0f, "monotony takes two minutes to trigger");
    input.dt_seconds = 1.1f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    const float first = first_pulse(segments);
    require(first > 18.0f && first < 24.0f, "first pulse launches from the cutout edge");
    input.dt_seconds = 0.2f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(first_pulse(segments) > first + 20.0f && first_pulse(segments) < first + 24.0f,
            "the three-arrow packet advances at 110 m/s");
    require(std::count_if(segments.begin(), segments.end(), [](const Segment& s) { return s.extra_lift_m > 0.0f; }) == 3,
            "the moving packet illuminates three consecutive arrows");
    input.dt_seconds = 1.8f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(first_pulse(segments) > 18.0f && first_pulse(segments) < 24.0f,
            "a fresh pulse launches two seconds after the first");
    input.steering = 0.06f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(first_pulse(segments) < 0.0f, "steering interrupts the pulse immediately");
    input.steering = 0.0f;
    input.dt_seconds = 119.0f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(first_pulse(segments) < 0.0f, "steering resets sustained-cruise time");
    input.all_straight_cruise = false;
    input.dt_seconds = 2.0f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(first_pulse(segments) < 0.0f, "a curve or exit ahead stops monotony effects");
    input.all_straight_cruise = true;
    input.braking = true;
    input.dt_seconds = 121.0f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(first_pulse(segments) < 0.0f, "braking interrupts monotony even at highway speed");
    input.braking = false;

    const Point north[] = {{0, 0, 0}, {0, 0, -50}};
    require(std::abs(signed_lateral_offset({0.8f, 1.0f, -20.0f}, north) - 0.8f) < 0.01f,
            "offset is positive to the right of the trace regardless of truck height");
    require(std::abs(signed_lateral_offset({-0.8f, 1.0f, -20.0f}, north) + 0.8f) < 0.01f,
            "offset is negative to the left of the trace");

    controller.reset();
    config.cruise_cadence = true;
    input.lateral_offset_m = 0.8f;
    input.dt_seconds = 0.2f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(!visible_at(segments, 0.5f), "the cutout stays in effect during drift debounce");
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(segments.front().center_distance_m == 0.5f && segments.front().band == SegmentBand::yellow &&
            visible_at(segments, 34.5f) && !visible_at(segments, 38.5f),
            "sustained drift restores nearby arrows at full density and flashes only the near trace");
    input.dt_seconds = 0.1f;
    input.lateral_offset_m = 0.6f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(segments.front().band == SegmentBand::red, "the alert flashes red and persists inside the hysteresis band");
    input.lateral_offset_m = 0.4f;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(!visible_at(segments, 0.5f), "the alert clears once centered below 0.45 m");
    input.lateral_offset_m = -0.9f;
    input.dt_seconds = 1.0f;
    for (int i = 0; i < 3; ++i) {
        input.blinker_left = i == 0;
        input.blinker_right = i == 1;
        input.has_active_lane_change = i == 2;
        segments = straight();
        controller.process(segments, input, config, 0, 1.0f);
        require(!visible_at(segments, 0.5f), "either signal or a planned lane change suppresses drift warnings");
    }
    input.has_active_lane_change = false;
    input.dt_seconds = 1.0f;
    config.lane_drift_alert = false;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(!visible_at(segments, 0.5f), "the drift alert can be independently disabled");
    config.enabled = false;
    segments = straight();
    controller.process(segments, input, config, 0, 1.0f);
    require(segments.size() == 200, "the master switch restores the original trace");
}
