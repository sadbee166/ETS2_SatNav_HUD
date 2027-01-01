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

static bool near(float a, float b, float eps = 0.02f) {
    return std::abs(a - b) <= eps;
}

static std::vector<Segment> straight(float length_m = 200.0f) {
    const Point road[] = {{0, 0, 0}, {0, 0, -length_m}};
    return ribbon_segments(road);
}

static void test_moving_comet(float radius = 0.0f) {
    const CruiseTransformConfig ct;
    std::vector<Point> road{{0, 0, 0}, {0, 0, -128.0f}};
    if (radius > 0.0f) {
        road.clear();
        for (int d = 0; d <= 128; ++d) {
            const float angle = static_cast<float>(d) / radius;
            road.push_back({radius * (1.0f - std::cos(angle)), 0.0f, -radius * std::sin(angle)});
        }
    }
    const auto midpoint_distance = [radius](const Segment& s) {
        const float x = 0.5f * (s.start.x + s.end.x);
        const float z = 0.5f * (s.start.z + s.end.z);
        return radius > 0.0f ? radius * std::atan2(-z, radius - x) : -z;
    };
    for (const float speed : {20.0f, 25.0f, 30.0f}) {
        for (const int fps : {60, 120, 180}) {
            float previous_head = 0.0f;
            for (int frame = 0; frame <= fps * 3; ++frame) {
                const double time = static_cast<double>(frame) / fps;
                const double travel = speed * time;
                const auto first = static_cast<std::int64_t>(std::ceil(travel));
                const auto base = ribbon_segments(road, static_cast<float>(first - travel));
                std::vector<Segment> out;
                for (std::size_t i = 0; i < base.size(); ++i) {
                    const StationEvalContext ctx{first + static_cast<std::int64_t>(i), 1.0f,
                                                 base[i].center_distance_m, time, 1.0f, nullptr};
                    emit_station_pose(evaluate_mode_pose(CruiseTransformMode::comet, ctx, ct),
                                      base, i, 1.0f, ct, out);
                }

                const float expected = 32.0f + 12.0f * static_cast<float>(time);
                int heads = 0;
                float head = 0.0f;
                for (const auto& s : out) {
                    const float midpoint = midpoint_distance(s);
                    if (s.shape == SegmentShape::full && std::abs(midpoint - expected) < 16.0f) {
                        ++heads;
                        head = midpoint;
                        if (radius > 0.0f) {
                            const float x = 0.5f * (s.start.x + s.end.x);
                            const float z = 0.5f * (s.start.z + s.end.z);
                            require(near(std::hypot(radius - x, z), radius, 0.01f),
                                    "Comet head continues following the road through a bend");
                        }
                    }
                }
                require(heads == 1, "one Comet head survives each fully visible period");
                if (frame > 0) {
                    require(head > previous_head && near(head - previous_head, 12.0f / fps, 0.01f),
                            "Comet advances smoothly at its configured speed across cell handoffs");
                }
                require(near(head, expected, 0.01f), "Comet head follows its continuous target");
                previous_head = head;

                int tail_cells = 0;
                const Segment* previous_tail = nullptr;
                for (const auto& s : out) {
                    const float midpoint = midpoint_distance(s);
                    if (s.shape != SegmentShape::stroke || midpoint <= expected - 8.0f || midpoint >= expected)
                        continue;
                    require(near(midpoint, expected - 7.0f + tail_cells, 0.01f),
                            "Comet tail follows the head at a fixed offset");
                    if (previous_tail) {
                        require(near(previous_tail->end.x, s.start.x, 1e-4f) &&
                                near(previous_tail->end.z, s.start.z, 1e-4f) &&
                                near(previous_tail->end.y, s.start.y, 1e-4f),
                                "Comet tail strokes share endpoints through handoffs");
                    }
                    previous_tail = &s;
                    ++tail_cells;
                }
                require(tail_cells == 7, "Comet tail retains a stable number of strokes");
            }
        }
    }
}

int main() {
    test_moving_comet();
    test_moving_comet(100.0f);
    // 1. Relaxed cruise entry, wavefront sweep, and split_wing mode.
    {
        AntiFatigueController controller;
        AntiFatigueConfig config;
        AntiFatigueInput input;
        input.speed_mps = 22.0f;
        input.dt_seconds = 1.0f;

        auto segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(!controller.cruise_active() && segs.size() == 200,
                "cruise transform waits for enter_delay_s before launching");
        require(segs.front().shape == SegmentShape::full && near(segs.front().start.x, 0.0f),
                "arrows remain full and centered prior to cruise entry");

        // Enter cruise at t = 2.0 s, then advance 0.5 s so wave is at 60 m.
        input.dt_seconds = 1.0f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "cruise activates after enter_delay_s");

        input.dt_seconds = 0.5f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        // Wavefront is at 60 m, ramp_m = 120 * 0.4 = 48 m.
        // Piece at 0.5 m has raw_t > 1 -> center_thread + left_wing + right_wing; piece at 100 m is still full!
        require(segs[0].shape == SegmentShape::center_thread && near(segs[0].start.x, 0.0f) &&
                segs[0].center_thread_intensity > 0.95f,
                "center_thread sits along x=0 with intensity matching transform progress");
        require(segs[1].shape == SegmentShape::left_wing &&
                segs[2].shape == SegmentShape::right_wing,
                "split_wing splits near arrows into left_wing and right_wing pairs");
        require(near(segs[1].start.x, -config.cruise_transform.split_offset_m) &&
                near(segs[2].start.x, config.cruise_transform.split_offset_m),
                "split_wing glides left/right wings to +-split_offset_m");
        require(segs[1].roll_rad < -0.4f && segs[2].roll_rad > 0.4f,
                "split_wing applies opposite inward roll to left and right wings");
        require(segs.back().shape == SegmentShape::full && near(segs.back().start.x, 0.0f),
                "arrows ahead of the zipper wavefront remain full until the wave arrives");

        // Advance so wave covers all 200 m.
        input.dt_seconds = 2.5f;
        segs = straight();
        segs[180].band = SegmentBand::yellow; // beyond 150 m interrupt_lookahead_m
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "yellow curve beyond interrupt_lookahead_m does not end cruise");
        bool saw_full_yellow = false;
        for (const auto& s : segs) {
            if (s.band == SegmentBand::yellow) {
                saw_full_yellow = (s.shape == SegmentShape::full && near(s.start.x, 0.0f));
            }
        }
        require(saw_full_yellow, "yellow/red segments remain full and centered even when cruise is active");

        // Blinkers, planned lane change, gentle steering, and green bends do NOT end cruise.
        input.blinker_left = true;
        input.has_active_lane_change = true;
        input.steering = 0.15f; // < 0.20 steering_threshold
        input.dt_seconds = 0.5f;
        segs = straight();
        for (auto& s : segs) { s.band = SegmentBand::green; s.lane_change = true; }
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active() && segs.size() == 600,
                "blinkers, lane changes, gentle steering, and green bends keep cruise active");
        input.blinker_left = false;
        input.has_active_lane_change = false;

        // Brief moderate steering (0.20 <= |steer| < 0.35) holds cruise up to 0.8 s, exits > 0.8 s.
        input.steering = 0.28f;
        input.dt_seconds = 0.7f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "brief moderate steering (<= 0.8 s) keeps active cruise");
        input.dt_seconds = 0.15f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(!controller.cruise_active(), "sustained moderate steering (> 0.8 s) ends active cruise");
        // Immediately after interruption, collapse eases smoothly instead of snapping to 0.
        require(segs[0].shape == SegmentShape::center_thread && segs[0].center_thread_intensity < 1.0f &&
                segs[1].shape == SegmentShape::left_wing &&
                std::abs(segs[1].start.x) < config.cruise_transform.split_offset_m &&
                std::abs(segs[1].start.x) > 0.05f,
                "cruise break smoothly reassembles active pieces and fades center_thread instead of snapping");

        // After transition_s, pieces finish reassembling cleanly back to full.
        input.dt_seconds = 0.5f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(segs.size() == 200 && segs.front().shape == SegmentShape::full &&
                near(segs.front().start.x, 0.0f),
                "pieces return to full centered arrows after transition_s");

        // Disabling center_thread emits only the wing pairs (no center_thread segments).
        config.cruise_transform.center_thread = false;
        input.steering = 0.0f;
        input.dt_seconds = 2.0f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        input.dt_seconds = 2.5f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(segs.size() == 400 &&
                std::none_of(segs.begin(), segs.end(), [](const Segment& s) {
                    return s.shape == SegmentShape::center_thread;
                }),
                "center_thread can be independently disabled");
    }

    // 2. Entry timer decay on moderate steering vs hard steering / route / curve / brake interrupts.
    {
        AntiFatigueController controller;
        AntiFatigueConfig config;
        AntiFatigueInput input;
        input.speed_mps = 22.0f;

        // Accumulate 1.5 s of entry delay.
        input.dt_seconds = 1.5f;
        auto segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(!controller.cruise_active(), "1.5 s < 2.0 s delay");

        // 0.2 s of moderate steering decays by 3 * 0.2 = 0.6 s -> 0.9 s remaining (not wiped to 0).
        input.steering = 0.25f;
        input.dt_seconds = 0.2f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        input.steering = 0.0f;
        input.dt_seconds = 1.2f; // 0.9 + 1.2 = 2.1 >= 2.0 -> enters cruise!
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "brief moderate steering decays entry timer instead of wiping it");

        // Hard steering (>= 0.35) interrupts immediately.
        input.steering = 0.36f;
        input.dt_seconds = 0.05f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(!controller.cruise_active(), "hard steering (>= 0.35) ends cruise immediately");

        // Re-enter and test route interruption within interrupt_lookahead_m.
        input.steering = 0.0f;
        input.dt_seconds = 2.5f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "re-enters cruise cleanly");

        input.next_interrupt_m = 120.0f;
        input.dt_seconds = 0.05f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(!controller.cruise_active(), "upcoming exit/prefab within interrupt_lookahead_m ends cruise");

        // Yellow curve inside interrupt_lookahead_m ends cruise.
        input.next_interrupt_m = std::numeric_limits<float>::infinity();
        input.dt_seconds = 2.5f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "re-enters cruise when route is clear");
        segs = straight();
        segs[80].band = SegmentBand::yellow;
        input.dt_seconds = 0.05f;
        controller.process(segs, input, config, 0, 1.0f);
        require(!controller.cruise_active(), "yellow/red segment within interrupt_lookahead_m ends cruise");

        // Braking and speed decrease above cruise_speed_mps do NOT end cruise.
        input.dt_seconds = 2.5f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "cruise active before brake");
        input.braking = true;
        input.speed_mps = config.cruise_transform.cruise_speed_mps + 0.5f;
        input.dt_seconds = 0.2f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "braking/deceleration above cruise_speed_mps keeps cruise active");

        // Dropping below cruise_speed_mps ends cruise immediately.
        input.speed_mps = config.cruise_transform.cruise_speed_mps - 0.5f;
        input.dt_seconds = 0.05f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(!controller.cruise_active(), "dropping below cruise_speed_mps ends cruise immediately");
    }

    // 3. Unzip mode: world-anchored alternating left/right rails.
    {
        AntiFatigueController controller;
        AntiFatigueConfig config;
        config.cruise_transform.mode = CruiseTransformMode::unzip;
        AntiFatigueInput input;
        input.speed_mps = 22.0f;
        input.dt_seconds = 2.0f;
        auto segs = straight(40.0f);
        controller.process(segs, input, config, 10, 1.0f);
        input.dt_seconds = 2.0f;
        segs = straight(40.0f);
        controller.process(segs, input, config, 10, 1.0f);
        require(segs.size() == 80 && segs[0].shape == SegmentShape::center_thread &&
                segs[1].shape == SegmentShape::full, "unzip emits center_thread plus full arrows");
        require(near(segs[1].start.x, -config.cruise_transform.split_offset_m) &&
                near(segs[3].start.x, config.cruise_transform.split_offset_m),
                "unzip alternates even/odd world-anchored pieces to -offset/+offset");

        // Advancing first_piece_index by 1 swaps parity of slot 0 so world piece 11 stays on +offset.
        segs = straight(40.0f);
        controller.process(segs, input, config, 11, 1.0f);
        require(near(segs[1].start.x, config.cruise_transform.split_offset_m) &&
                near(segs[3].start.x, -config.cruise_transform.split_offset_m),
                "unzip parity remains anchored to world piece index");
    }

    // 4. Condense mode: pace gates lift, intermediates slide forward & tuck, then unfold on break.
    {
        AntiFatigueController controller;
        AntiFatigueConfig config;
        config.cruise_transform.mode = CruiseTransformMode::condense;
        config.cruise_transform.condense_stride = 6;
        config.cruise_transform.condense_lift_m = 0.08f;
        AntiFatigueInput input;
        input.speed_mps = 22.0f;
        input.dt_seconds = 2.0f;
        auto segs = straight(60.0f);
        controller.process(segs, input, config, 0, 1.0f);

        // Mid-wave: intermediate piece 1 should slide forward toward gate 6.
        input.dt_seconds = 0.2f;
        segs = straight(60.0f);
        controller.process(segs, input, config, 0, 1.0f);
        std::vector<Segment> arrows;
        for (const auto& s : segs) if (s.shape == SegmentShape::full) arrows.push_back(s);
        require(arrows.size() == 60, "mid-transition intermediates are still visible while sliding");
        require(arrows[0].extra_lift_m > 0.0f && arrows[0].extra_lift_m < 0.08f,
                "gate arrows lift smoothly during condense transition");
        require(arrows[1].center_distance_m > 1.5f && arrows[1].center_distance_m < 6.5f,
                "intermediate arrows slide longitudinally forward toward the next gate");

        // Fully condensed: 10 pace gates survive plus 60 continuous center_thread pieces.
        input.dt_seconds = 2.0f;
        segs = straight(60.0f);
        controller.process(segs, input, config, 0, 1.0f);
        arrows.clear();
        std::size_t thread_count = 0;
        for (const auto& s : segs) {
            if (s.shape == SegmentShape::full) arrows.push_back(s);
            else if (s.shape == SegmentShape::center_thread) ++thread_count;
        }
        require(arrows.size() == 10 && near(arrows[0].extra_lift_m, 0.08f, 0.005f),
                "fully condensed trace keeps 1 in every N pace gates with full lift");
        require(thread_count == 60, "continuous center_thread links all condense pace gates");

        // Interrupt cruise: intermediates reappear and unfold back out.
        input.speed_mps = 10.0f;
        input.dt_seconds = 0.1f;
        segs = straight(60.0f);
        controller.process(segs, input, config, 0, 1.0f);
        arrows.clear();
        for (const auto& s : segs) if (s.shape == SegmentShape::full) arrows.push_back(s);
        require(arrows.size() == 60, "breaking cruise unfolds condensed intermediates back out");
    }

    // 5. Lateral offset helper and lane-drift alert (simultaneous with cruise transform).
    const Point north[] = {{0, 0, 0}, {0, 0, -50}};
    require(std::abs(signed_lateral_offset({0.8f, 1.0f, -20.0f}, north) - 0.8f) < 0.01f,
            "offset is positive to the right of the trace regardless of truck height");
    require(std::abs(signed_lateral_offset({-0.8f, 1.0f, -20.0f}, north) + 0.8f) < 0.01f,
            "offset is negative to the left of the trace");

    {
        AntiFatigueController controller;
        AntiFatigueConfig config;
        AntiFatigueInput input;
        input.speed_mps = 25.0f;
        input.dt_seconds = 3.0f;
        auto segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "cruise active before drift");

        input.lateral_offset_m = 0.8f;
        input.dt_seconds = 0.2f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "drift debounce does not interrupt cruise");

        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "active lane-drift alert keeps cruise transform active");

        input.dt_seconds = 0.05f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "cruise stays active as drift glow sweeps in");
        require(segs.size() > 3 &&
                segs[0].shape == SegmentShape::drift_glow && near(segs[0].start.x, 0.0f) &&
                segs[1].shape == SegmentShape::center_thread &&
                segs[2].shape == SegmentShape::left_wing &&
                near(segs[2].start.x, -config.cruise_transform.split_offset_m) &&
                segs[3].shape == SegmentShape::right_wing &&
                near(segs[3].start.x, config.cruise_transform.split_offset_m),
                "simultaneous drift alert emits centered drift_glow alongside split_wing cruise pieces");
        const float start_offset = segs[0].drift_glow_offset_m;
        require(start_offset > 1.0f, "right drift launches the glow on the right of the trace");
        const std::size_t drift_glow_count = static_cast<std::size_t>(std::count_if(
            segs.begin(), segs.end(), [](const Segment& s) { return s.shape == SegmentShape::drift_glow; }));
        require(drift_glow_count == 35, "drift glow covers only segments within drift_glow_distance_m");

        // Drift glow sweeps inward and persists in hysteresis band while cruise stays active.
        input.dt_seconds = 0.3f;
        input.lateral_offset_m = 0.6f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active(), "cruise stays active throughout drift alert");
        require(segs[0].shape == SegmentShape::drift_glow &&
                segs[0].drift_glow_offset_m > 0.0f &&
                segs[0].drift_glow_offset_m < start_offset &&
                segs[0].drift_glow_intensity > 0.5f,
                "visible glow flows toward the center and persists inside the hysteresis band");
        require(segs.back().drift_glow_intensity == 0.0f,
                "the glow feathers out before the end of the trace");

        // Unzip mode with simultaneous drift glow keeps glow centered while alternating arrows.
        config.cruise_transform.mode = CruiseTransformMode::unzip;
        input.dt_seconds = 0.05f;
        segs = straight(40.0f);
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active() &&
                segs[0].shape == SegmentShape::drift_glow && near(segs[0].start.x, 0.0f) &&
                segs[1].shape == SegmentShape::center_thread &&
                segs[2].shape == SegmentShape::full &&
                near(segs[2].start.x, -config.cruise_transform.split_offset_m),
                "unzip renders centered drift_glow alongside alternating offset arrows");

        // Condense mode with simultaneous drift glow keeps all drift_glow segments even when intermediates tuck.
        config.cruise_transform.mode = CruiseTransformMode::condense;
        config.cruise_transform.center_thread = false;
        input.dt_seconds = 0.05f;
        segs = straight(60.0f);
        controller.process(segs, input, config, 0, 1.0f);
        std::size_t condense_glow = 0, condense_arrows = 0;
        for (const auto& s : segs) {
            if (s.shape == SegmentShape::drift_glow) ++condense_glow;
            else if (s.shape == SegmentShape::full) ++condense_arrows;
        }
        require(controller.cruise_active() && condense_glow == 35 && condense_arrows == 10,
                "condense retains continuous drift_glow segments even for tucked intermediates");
        config.cruise_transform.mode = CruiseTransformMode::split_wing;
        config.cruise_transform.center_thread = true;

        // Recentering fades out drift glow while keeping cruise active.
        input.lateral_offset_m = 0.4f;
        input.dt_seconds = 0.1f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active() &&
                segs[0].shape == SegmentShape::drift_glow &&
                segs[0].drift_glow_intensity > 0.0f && segs[0].drift_glow_intensity < 1.0f,
                "the glow fades out upon recentering while cruise remains active");
        input.dt_seconds = 0.3f;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(controller.cruise_active() && segs[0].shape == SegmentShape::center_thread &&
                segs[0].drift_glow_intensity == 0.0f,
                "release leaves no glow on the trace while keeping cruise active");

        // Left drift and non-cruise (braking segment) glow preservation.
        input.lateral_offset_m = -0.9f;
        input.dt_seconds = 1.0f;
        segs = straight();
        segs[1].band = SegmentBand::red;
        controller.process(segs, input, config, 0, 1.0f);
        input.dt_seconds = 0.2f;
        segs = straight();
        segs[1].band = SegmentBand::red;
        controller.process(segs, input, config, 0, 1.0f);
        require(!controller.cruise_active(), "upcoming red braking segment still interrupts cruise");
        bool saw_red_drift = false;
        for (const auto& s : segs) {
            if (s.band == SegmentBand::red && s.shape == SegmentShape::full) {
                saw_red_drift = s.drift_glow_offset_m < -1.0f && s.drift_glow_intensity > 0.5f;
            }
        }
        require(saw_red_drift, "left drift glow preserves braking color on untransformed red segments");

        for (int i = 0; i < 3; ++i) {
            input.blinker_left = i == 0;
            input.blinker_right = i == 1;
            input.has_active_lane_change = i == 2;
            segs = straight();
            controller.process(segs, input, config, 0, 1.0f);
            require(std::none_of(segs.begin(), segs.end(), [](const Segment& s) {
                return s.drift_glow_intensity > 0.0f;
            }), "either signal or a planned lane change suppresses drift warnings");
        }
        input.has_active_lane_change = false;
        config.lane_drift_alert = false;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(std::none_of(segs.begin(), segs.end(), [](const Segment& s) {
            return s.drift_glow_intensity > 0.0f;
        }), "drift alert can be independently disabled");

        config.enabled = false;
        segs = straight();
        controller.process(segs, input, config, 0, 1.0f);
        require(segs.size() == 200 && segs.front().shape == SegmentShape::full,
                "master switch restores original trace");
    }

    // 6. Random mode order, staggered direct morphing and interruption during a switch.
    {
        AntiFatigueController controller;
        AntiFatigueConfig config;
        auto& ct = config.cruise_transform;
        ct.mode = CruiseTransformMode::split_wing | CruiseTransformMode::unzip | CruiseTransformMode::condense;
        ct.enter_delay_s = 0.0f;
        ct.wave_speed_mps = 100.0f;
        ct.transition_s = 0.1f;
        ct.hold_min_s = ct.hold_max_s = 2.0f;
        ct.switch_min_s = ct.switch_max_s = 2.0f;
        ct.switch_sweep_fraction = 0.35f;
        ct.center_thread = true;
        AntiFatigueInput input;
        input.speed_mps = 22.0f;
        const auto frame = [&](float dt) {
            input.dt_seconds = dt;
            auto segs = straight(20.0f);
            controller.process(segs, input, config, 0, 1.0f);
            return segs;
        };
        auto segs = frame(0.35f); // cover 20 m + 10 m ramp
        auto current = controller.active_mode();
        auto visited = current;
        for (int i = 0; i < 3; ++i) {
            // Advance into switch (2.0 s hold + 0.70 s = 35% of 2.0 s switch).
            segs = frame(2.70f);
            require(controller.cruise_active() && controller.is_switching(),
                    "controller enters staggered switch after hold");
            require(controller.switch_from_mode() == current &&
                    controller.switch_to_mode() != current,
                    "switch transitions directly from outgoing to a different incoming mode");
            // Center thread remains uninterrupted during the entire switch.
            const std::size_t threads = static_cast<std::size_t>(std::count_if(
                segs.begin(), segs.end(), [](const Segment& s) {
                    return s.shape == SegmentShape::center_thread && s.center_thread_intensity > 0.99f;
                }));
            require(threads == 20, "center_thread stays uninterrupted at full intensity during mode switches");

            // Complete the remaining 1.30 s of the switch.
            segs = frame(1.30f);
            require(!controller.is_switching(), "switch finishes cleanly at exact duration");
            const auto next = controller.active_mode();
            require(next != current, "switch completes in a different enabled mode");
            if (i < 2) visited = visited | next;
            current = next;
        }
        require(visited == ct.mode, "each enabled mode is visited in every shuffled cycle");

        // Interrupt mid-switch: rotation stops, mixed pose eases back to normal over transition_s.
        segs = frame(2.70f);
        require(controller.is_switching(), "mid-switch before interruption");
        const float frozen_frac = controller.switch_fraction();
        input.speed_mps = 0.0f;
        segs = frame(0.05f);
        require(!controller.cruise_active() && near(controller.switch_fraction(), frozen_frac, 1e-4f),
                "interruption stops rotation and retains current switch blend fraction");
        segs = frame(0.10f);
        require(segs.size() == 20 && segs.front().shape == SegmentShape::full && near(segs.front().start.x, 0.0f),
                "interruption during switching returns cleanly to the ordinary trace");

        // Re-entry during collapse preserves smooth transition without crashing.
        input.speed_mps = 22.0f;
        frame(0.35f);
        input.speed_mps = 0.0f;
        frame(0.04f); // mid-collapse
        input.speed_mps = 22.0f;
        segs = frame(0.05f);
        require(controller.cruise_active() && !segs.empty(), "re-entry during collapse resumes cruise smoothly");
    }

    // 7. Both hold and switch times stay in their independently configured random ranges.
    {
        AntiFatigueController controller;
        AntiFatigueConfig config;
        auto& ct = config.cruise_transform;
        ct.mode = CruiseTransformMode::split_wing | CruiseTransformMode::unzip;
        ct.enter_delay_s = 0.0f;
        ct.wave_speed_mps = 100.0f;
        ct.transition_s = 0.1f;
        ct.center_thread = false;
        ct.hold_min_s = 0.3f;
        ct.hold_max_s = 0.8f;
        ct.switch_min_s = 0.2f;
        ct.switch_max_s = 0.5f;
        AntiFatigueInput input;
        input.speed_mps = 22.0f;
        input.dt_seconds = 0.215f;
        auto segs = straight(12.0f);
        controller.process(segs, input, config, 0, 1.0f);

        constexpr float step = 0.005f;
        float hold = 0.0f, switching = 0.0f;
        bool was_switching = false;
        int completed = 0;
        float first_hold = 0.0f, first_switch = 0.0f;
        bool varied_hold = false, varied_switch = false;
        for (int frame = 0; frame < 4000 && completed < 12; ++frame) {
            input.dt_seconds = step;
            segs = straight(12.0f);
            controller.process(segs, input, config, 0, 1.0f);
            const bool now_switching = controller.is_switching();
            if (!was_switching) {
                hold += step;
                if (now_switching) {
                    require(hold >= ct.hold_min_s - 0.02f && hold <= ct.hold_max_s + 0.02f,
                            "random hold stays within configured range");
                    if (completed == 0) first_hold = hold;
                    else varied_hold |= std::abs(hold - first_hold) > step * 2;
                    hold = 0.0f;
                }
            } else {
                switching += step;
                if (!now_switching) {
                    require(switching >= ct.switch_min_s - 0.02f && switching <= ct.switch_max_s + 0.02f,
                            "random switch stays within configured range");
                    if (completed == 0) first_switch = switching;
                    else varied_switch |= std::abs(switching - first_switch) > step * 2;
                    switching = 0.0f;
                    ++completed;
                }
            }
            was_switching = now_switching;
        }
        require(completed == 12 && varied_hold && varied_switch, "independently randomized holds and switches vary over time");
    }

    // 8. An enabled manual sequence determines the starting mode, order, repeats and wraparound.
    {
        AntiFatigueController controller;
        AntiFatigueConfig config;
        auto& ct = config.cruise_transform;
        ct.mode = CruiseTransformMode::split_wing;
        ct.sequence_override = true;
        ct.sequence = {CruiseTransformMode::condense, CruiseTransformMode::unzip,
                       CruiseTransformMode::condense, CruiseTransformMode::split_wing};
        ct.enter_delay_s = 0.0f;
        ct.wave_speed_mps = 100.0f;
        ct.transition_s = 0.1f;
        ct.center_thread = false;
        ct.hold_min_s = ct.hold_max_s = 1.0f;
        ct.switch_min_s = ct.switch_max_s = 1.0f;
        AntiFatigueInput input;
        input.speed_mps = 22.0f;
        const auto frame = [&](float dt) {
            input.dt_seconds = dt;
            auto segs = straight(12.0f);
            controller.process(segs, input, config, 0, 1.0f);
            return segs;
        };
        auto segs = frame(0.215f);
        require(controller.active_mode() == ct.sequence.front(),
                "manual sequence starts with its first mode even if absent from mode mask");
        for (std::size_t i = 1; i <= ct.sequence.size() * 2; ++i) {
            segs = frame(1.5f);
            require(controller.is_switching(), "manual sequence is mid-switch at t=1.5s");
            segs = frame(0.5f);
            require(!controller.is_switching() &&
                    controller.active_mode() == ct.sequence[i % ct.sequence.size()],
                    "manual sequence repeats all entries in exact order");
        }
        segs = frame(2.0f);
        require(controller.active_mode() == CruiseTransformMode::unzip, "manual sequence reaches a noninitial mode before interruption");
        input.speed_mps = 0.0f;
        frame(0.2f);
        input.speed_mps = 22.0f;
        segs = frame(0.215f);
        require(controller.active_mode() == ct.sequence.front(), "manual sequence restarts at the first mode after a cruise interruption");

        ct.sequence = {CruiseTransformMode::unzip};
        segs = frame(10.0f);
        require(segs.size() == 12 && near(segs.front().start.x, -ct.split_offset_m), "one-entry manual sequence stays in that mode");
        ct.sequence = {CruiseTransformMode::unzip, CruiseTransformMode::unzip, CruiseTransformMode::condense};
        frame(0.0f);
        segs = frame(1.5f);
        require(!controller.is_switching() && controller.active_mode() == CruiseTransformMode::unzip,
                "consecutive identical sequence entries each get a hold");
        segs = frame(1.5f);
        require(controller.active_mode() == CruiseTransformMode::condense, "switch follows both repeated holds");
        ct.sequence_override = false;
        segs = frame(10.0f);
        require(controller.active_mode() == CruiseTransformMode::split_wing, "disabling override restores the mode setting");
    }

    // 9. All 156 ordered mode transitions, exact endpoints, staggered wave timing,
    //    continuous endpoint sharing, negative indices, shuffle boundary, and frame-rate independence.
    {
        CruiseTransformConfig ct;
        const auto base_segs = straight(80.0f);
        int pair_count = 0;
        for (const auto from_mode : cruise_transform_modes) {
            for (const auto to_mode : cruise_transform_modes) {
                if (from_mode == to_mode) continue;
                ++pair_count;
                for (const std::int64_t world_idx : {std::int64_t{-37}, std::int64_t{0}, std::int64_t{12}}) {
                    StationEvalContext ctx{};
                    ctx.world_idx = world_idx;
                    ctx.interval_m = 1.0f;
                    ctx.distance_m = 12.5f;
                    ctx.anim_time_s = 3.25;
                    ctx.entry_progress = 1.0f;

                    const StationPose p_from = evaluate_mode_pose(from_mode, ctx, ct);
                    const StationPose p_to = evaluate_mode_pose(to_mode, ctx, ct);
                    const StationPose b0 = blend_station_pose(p_from, p_to, 0.0f);
                    const StationPose b5 = blend_station_pose(p_from, p_to, 0.5f);
                    const StationPose b1 = blend_station_pose(p_from, p_to, 1.0f);

                    std::vector<Segment> out_from, out_b0, out_b5, out_b1, out_to;
                    emit_station_pose(p_from, base_segs, 12, 1.0f, ct, out_from);
                    emit_station_pose(b0, base_segs, 12, 1.0f, ct, out_b0);
                    emit_station_pose(b5, base_segs, 12, 1.0f, ct, out_b5);
                    emit_station_pose(b1, base_segs, 12, 1.0f, ct, out_b1);
                    emit_station_pose(p_to, base_segs, 12, 1.0f, ct, out_to);

                    require(out_b0.size() == out_from.size() && out_b1.size() == out_to.size(),
                            "blend endpoints must match outgoing and incoming modes exactly");
                    for (const auto& s : out_b5) {
                        require(std::isfinite(s.start.x) && std::isfinite(s.start.y) && std::isfinite(s.start.z) &&
                                std::isfinite(s.end.x) && std::isfinite(s.end.y) && std::isfinite(s.end.z) &&
                                s.start.y >= -0.001f && s.end.y >= -0.001f &&
                                s.extra_lift_m >= 0.0f && s.extra_lift_m <= ct.lift_ceiling_m + 1e-4f,
                                "mid-blend geometry must be finite, above road, and within lift ceiling");
                    }
                }
            }
        }
        require(pair_count == 156, "verified all 156 directed transitions");

        // Continuous modes must share exact 3D endpoints between adjacent stations.
        for (const auto cont_mode : {CruiseTransformMode::double_helix, CruiseTransformMode::maglev,
                                     CruiseTransformMode::heartbeat, CruiseTransformMode::ripple}) {
            std::vector<Segment> s10, s11;
            StationEvalContext c10{10, 1.0f, base_segs[10].center_distance_m, 2.5, 1.0f, nullptr};
            StationEvalContext c11{11, 1.0f, base_segs[11].center_distance_m, 2.5, 1.0f, nullptr};
            emit_station_pose(evaluate_mode_pose(cont_mode, c10, ct), base_segs, 10, 1.0f, ct, s10);
            emit_station_pose(evaluate_mode_pose(cont_mode, c11, ct), base_segs, 11, 1.0f, ct, s11);
            require(!s10.empty() && !s11.empty(), "continuous mode emits segments");
            const std::size_t shared_strands = (cont_mode == CruiseTransformMode::ripple) ? 3u : 1u;
            require(s10.size() >= shared_strands && s11.size() >= shared_strands,
                    "continuous mode emits expected strand count");
            for (std::size_t strand = 0; strand < shared_strands; ++strand) {
                require(near(s10[strand].end.x, s11[strand].start.x, 1e-4f) &&
                        near(s10[strand].end.y, s11[strand].start.y, 1e-4f) &&
                        near(s10[strand].end.z, s11[strand].start.z, 1e-4f),
                        "adjacent continuous segments must share exact 3D endpoints");
            }
        }

        // Expressive dynamics for heartbeat, ripple, breathing, and origami.
        {
            float max_hb_lat = 0.0f, min_hb_br = 10.0f, max_hb_br = 0.0f;
            bool saw_hb_flare = false;
            for (int d = 0; d < 40; ++d) {
                const StationPose p = evaluate_mode_pose(
                    CruiseTransformMode::heartbeat, {d, 1.0f, static_cast<float>(d) + 0.5f, 1.0, 1.0f, nullptr}, ct);
                max_hb_lat = std::max(max_hb_lat, std::abs(p.center.lateral_m));
                min_hb_br = std::min(min_hb_br, p.center.brightness);
                max_hb_br = std::max(max_hb_br, p.center.brightness);
                if (p.aux.active && p.aux.shape == SegmentShape::point) saw_hb_flare = true;
            }
            require(max_hb_lat > 0.5f && (max_hb_br - min_hb_br) > 0.8f && saw_hb_flare,
                    "heartbeat exhibits lateral ECG deflection, high brightness contrast, and peak flare");

            // Stereoscopic 3D depth checks across redesigned cruise modes.
            float max_hb_lift = 0.0f;
            for (const double sample_t : {1.0, 1.022}) {
                for (int d = 0; d < 40; ++d) {
                    const StationPose p = evaluate_mode_pose(
                        CruiseTransformMode::heartbeat, {d, 1.0f, static_cast<float>(d) + 0.5f, sample_t, 1.0f, nullptr}, ct);
                    max_hb_lift = std::max(max_hb_lift, std::max(p.center.start_lift_m, p.center.end_lift_m));
                }
            }
            require(max_hb_lift > 0.70f, "heartbeat R-peak shoots vertically in 3D");

            float min_star_y = 10.0f, max_star_y = 0.0f;
            bool saw_tether = false;
            for (int d = 0; d < 80; ++d) {
                const StationPose p = evaluate_mode_pose(
                    CruiseTransformMode::constellation, {d, 1.0f, static_cast<float>(d) + 0.5f, 1.0, 1.0f, nullptr}, ct);
                if (p.center.active) {
                    min_star_y = std::min(min_star_y, p.center.lift_m);
                    max_star_y = std::max(max_star_y, p.center.lift_m);
                    if (p.center.ground_tether) saw_tether = true;
                }
            }
            require((max_star_y - min_star_y) > 0.30f && saw_tether,
                    "constellation spreads stars across 3D altitude with ground tethers");

            bool saw_helix_rung = false;
            for (int d = 0; d < 16; ++d) {
                const StationPose p = evaluate_mode_pose(
                    CruiseTransformMode::double_helix, {d, 1.0f, static_cast<float>(d) + 0.5f, 1.0, 1.0f, nullptr}, ct);
                if (p.aux.active && p.aux.tilted_rung) saw_helix_rung = true;
            }
            require(saw_helix_rung, "double_helix emits periodic 3D base-pair cross-rungs");

            const StationPose rw = evaluate_mode_pose(CruiseTransformMode::runway, {0, 1.0f, 10.0f, 1.0, 1.0f, nullptr}, ct);
            require(rw.left.active && rw.left.shape == SegmentShape::pylon &&
                    rw.left.thickness_m > 0.35f && rw.left.roll_rad < 0.0f && rw.right.roll_rad > 0.0f,
                    "runway emits paired inward-canted 3D standing pylons");

            const StationPose ms = evaluate_mode_pose(CruiseTransformMode::morse, {0, 1.0f, 10.0f, 1.0, 1.0f, nullptr}, ct);
            const StationPose mg = evaluate_mode_pose(CruiseTransformMode::maglev, {0, 1.0f, 10.0f, 1.0, 1.0f, nullptr}, ct);
            require(ms.center.active && ms.center.extruded_bar && ms.center.thickness_m > 0.05f &&
                    mg.left.active && mg.left.extruded_bar && mg.aux.active && mg.aux.extruded_bar,
                    "morse and maglev emit 3D extruded prism monoliths/beams");

            const StationPose cd = evaluate_mode_pose(CruiseTransformMode::condense, {0, 1.0f, 10.0f, 1.0, 1.0f, nullptr}, ct);
            const StationPose uz = evaluate_mode_pose(CruiseTransformMode::unzip, {0, 1.0f, 10.0f, 1.0, 1.0f, nullptr}, ct);
            require(cd.center.pitch_rad > 0.05f && cd.center.thickness_m > 0.03f &&
                    std::abs(uz.center.roll_rad) > 0.2f && uz.center.thickness_m > 0.03f,
                    "condense and unzip have 3D pitch/roll and slab thickness");

            float min_rip_lat = 10.0f, max_rip_lat = 0.0f;
            for (int d = 0; d < 30; ++d) {
                const StationPose p = evaluate_mode_pose(
                    CruiseTransformMode::ripple, {d, 1.0f, static_cast<float>(d) + 0.5f, 1.0, 1.0f, nullptr}, ct);
                require(p.center.active && p.left.active && p.right.active,
                        "ripple emits center spine plus paired expanding outer wake strands");
                min_rip_lat = std::min(min_rip_lat, std::abs(p.right.lateral_m));
                max_rip_lat = std::max(max_rip_lat, std::abs(p.right.lateral_m));
            }
            require((max_rip_lat - min_rip_lat) > 0.5f, "ripple outer wake expands and contracts laterally");

            float min_br_w = 10.0f, max_br_w = 0.0f, min_br_l = 10.0f, max_br_l = 0.0f, min_br_b = 10.0f, max_br_b = 0.0f;
            for (int d = 0; d < 40; ++d) {
                const StationPose p = evaluate_mode_pose(
                    CruiseTransformMode::breathing, {d, 1.0f, static_cast<float>(d) + 0.5f, 1.0, 1.0f, nullptr}, ct);
                min_br_w = std::min(min_br_w, p.center.width_scale);
                max_br_w = std::max(max_br_w, p.center.width_scale);
                min_br_l = std::min(min_br_l, p.center.lift_m);
                max_br_l = std::max(max_br_l, p.center.lift_m);
                min_br_b = std::min(min_br_b, p.center.brightness);
                max_br_b = std::max(max_br_b, p.center.brightness);
            }
            require((max_br_w - min_br_w) > 0.5f && (max_br_l - min_br_l) > 0.08f && (max_br_b - min_br_b) > 0.7f,
                    "breathing couples width, lift, and brightness along a rolling wave");

            float min_ori_r = 10.0f, max_ori_r = 0.0f, min_ori_l = 10.0f, max_ori_l = 0.0f;
            for (int d = 0; d < 40; ++d) {
                const StationPose p = evaluate_mode_pose(
                    CruiseTransformMode::origami, {d, 1.0f, static_cast<float>(d) + 0.5f, 1.0, 1.0f, nullptr}, ct);
                min_ori_r = std::min(min_ori_r, p.right.roll_rad);
                max_ori_r = std::max(max_ori_r, p.right.roll_rad);
                min_ori_l = std::min(min_ori_l, p.right.lift_m);
                max_ori_l = std::max(max_ori_l, p.right.lift_m);
            }
            require((max_ori_r - min_ori_r) > 0.8f && (max_ori_l - min_ori_l) > 0.12f,
                    "origami travels spatially along the road with coupled wing fold and lift");
        }

        // Staggered switch timing: at elapsed <= 0.35 * duration, near pieces are mid-morph while far pieces are at 0.
        AntiFatigueController ctrl;
        AntiFatigueConfig cfg;
        cfg.cruise_transform.sequence_override = true;
        cfg.cruise_transform.sequence = {CruiseTransformMode::unzip, CruiseTransformMode::split_wing};
        cfg.cruise_transform.enter_delay_s = 0.0f;
        cfg.cruise_transform.wave_speed_mps = 500.0f;
        cfg.cruise_transform.transition_s = 0.1f;
        cfg.cruise_transform.hold_min_s = cfg.cruise_transform.hold_max_s = 1.0f;
        cfg.cruise_transform.switch_min_s = cfg.cruise_transform.switch_max_s = 2.0f;
        cfg.cruise_transform.switch_sweep_fraction = 0.35f;
        cfg.cruise_transform.center_thread = false;
        AntiFatigueInput in;
        in.speed_mps = 22.0f;
        // Cover 99.5 m + 50 m ramp at 500 m/s = 0.299 s.
        in.dt_seconds = 0.30f;
        auto segs = straight(100.0f);
        ctrl.process(segs, in, cfg, 0, 1.0f);
        // Advance 1.0 s hold + 0.65 s into the 2.0 s switch (32.5% < 35%).
        in.dt_seconds = 1.65f;
        segs = straight(100.0f);
        ctrl.process(segs, in, cfg, 0, 1.0f);
        require(ctrl.is_switching(), "controller is at ~32.5% of switch");
        // Near station (index 0) should already be split into left_wing/right_wing; far station (last) still full unzip!
        require(segs.front().shape == SegmentShape::left_wing && segs.back().shape == SegmentShape::full,
                "staggered switch morphs near stations before far stations start");

        // Frame-rate independence across hold/switch boundary.
        AntiFatigueController c_coarse, c_fine;
        AntiFatigueInput i_coarse, i_fine;
        i_coarse.speed_mps = i_fine.speed_mps = 22.0f;
        i_coarse.dt_seconds = 0.5f;
        auto sc = straight(40.0f);
        c_coarse.process(sc, i_coarse, cfg, 0, 1.0f);
        i_coarse.dt_seconds = 1.8f;
        sc = straight(40.0f);
        c_coarse.process(sc, i_coarse, cfg, 0, 1.0f);

        for (int k = 0; k < 230; ++k) {
            i_fine.dt_seconds = 0.01f;
            auto sf = straight(40.0f);
            c_fine.process(sf, i_fine, cfg, 0, 1.0f);
        }
        require(c_coarse.is_switching() == c_fine.is_switching() &&
                near(c_coarse.switch_fraction(), c_fine.switch_fraction(), 0.01f),
                "controller timing is frame-rate independent across hold and switch boundaries");

        // All 13 modes shuffled round boundary: never repeats across boundary and visits all 13.
        AntiFatigueController shuf;
        AntiFatigueConfig shuf_cfg;
        shuf_cfg.cruise_transform.mode = kAllCruiseTransformModes;
        shuf_cfg.cruise_transform.sequence_override = false;
        shuf_cfg.cruise_transform.enter_delay_s = 0.0f;
        shuf_cfg.cruise_transform.wave_speed_mps = 500.0f;
        shuf_cfg.cruise_transform.transition_s = 0.1f;
        shuf_cfg.cruise_transform.hold_min_s = shuf_cfg.cruise_transform.hold_max_s = 0.5f;
        shuf_cfg.cruise_transform.switch_min_s = shuf_cfg.cruise_transform.switch_max_s = 0.5f;
        shuf_cfg.cruise_transform.center_thread = false;
        AntiFatigueInput shuf_in;
        shuf_in.speed_mps = 22.0f;
        shuf_in.dt_seconds = 0.2f;
        auto shuf_segs = straight(20.0f);
        shuf.process(shuf_segs, shuf_in, shuf_cfg, 0, 1.0f);
        CruiseTransformMode round1 = shuf.active_mode();
        CruiseTransformMode prev_mode = shuf.active_mode();
        for (int step = 0; step < 26; ++step) {
            shuf_in.dt_seconds = 1.0f;
            shuf_segs = straight(20.0f);
            shuf.process(shuf_segs, shuf_in, shuf_cfg, 0, 1.0f);
            const auto cur = shuf.active_mode();
            require(cur != prev_mode, "shuffled 13-mode cycle never repeats across steps or round boundaries");
            if (step < 12) round1 = round1 | cur;
            prev_mode = cur;
        }
        require(round1 == kAllCruiseTransformModes, "shuffled cycle visits all 13 modes once per round");
    }

    // 14. Non-arrow cruise patterns produce strong, seamless audio responses within lift_ceiling_m.
    {
        const CruiseTransformConfig ct;
        const auto base = straight(80.0f);
        TraceWave wave;
        // Spawn a full-strength beat and advance it to ~40 m ahead (10 m emitter + 30 m travel).
        wave.advance(0.016f, 1.0f, 50.0f);
        wave.advance(0.60f, 0.0f, 50.0f);
        std::array<WaveSpot, TraceWave::max_active_spots> spots{};
        const std::size_t spot_count = wave.copy_active_spots(spots.data(), spots.size());
        require(spot_count == 1 && near(spots[0].distance_m, 40.8f, 1.0f),
                "test bass spot is positioned near 40 m");

        AudioPulseContext audio{};
        audio.wave = &wave;
        audio.spots = spots.data();
        audio.spot_count = spot_count;
        audio.pulse_length_m = 6.0f;
        audio.falloff_distance_m = 250.0f;
        audio.intensity = 1.0f;
        audio.glow_intensity = 1.0f;
        audio.lift_intensity = 1.5f;
        audio.pattern_intensity = 1.0f;

        AudioPulseContext audio_zero = audio;
        audio_zero.pattern_intensity = 0.0f;

        auto eval_all = [&](CruiseTransformMode mode, const AudioPulseContext* a) {
            std::vector<Segment> out;
            for (std::size_t i = 0; i < base.size(); ++i) {
                const StationEvalContext ctx{static_cast<std::int64_t>(i), 1.0f,
                                             base[i].center_distance_m, 1.25, 1.0f, a};
                emit_station_pose(evaluate_mode_pose(mode, ctx, ct), base, i, 1.0f, ct, out);
            }
            return out;
        };

        // Discrete/symbol modes carry non-zero lift, strong glow & width weights; runway stretches on beat.
        for (const auto mode : {CruiseTransformMode::morse, CruiseTransformMode::constellation, CruiseTransformMode::runway}) {
            const auto segs = eval_all(mode, &audio);
            require(!segs.empty(), "non-arrow mode emits segments");
            for (const auto& s : segs) {
                require(s.audio_glow_weight >= 1.5f && s.audio_width_weight >= 0.9f && s.audio_lift_weight >= 0.8f,
                        "morse/constellation/runway carry strong glow, width, and lift audio weights");
            }
        }
        {
            const auto r_silent = eval_all(CruiseTransformMode::runway, nullptr);
            const auto r_audio = eval_all(CruiseTransformMode::runway, &audio);
            float max_len_delta = 0.0f;
            for (std::size_t i = 0; i < r_audio.size() && i < r_silent.size(); ++i)
                max_len_delta = std::max(max_len_delta, r_audio[i].length_scale - r_silent[i].length_scale);
            require(max_len_delta > 0.15f, "runway strobes stretch along-track on bass hits");
        }

        // Continuous strand modes deform seamlessly on bass hits and respect lift_ceiling_m.
        for (const auto mode : {CruiseTransformMode::double_helix, CruiseTransformMode::maglev,
                                CruiseTransformMode::heartbeat, CruiseTransformMode::ripple}) {
            const auto silent = eval_all(mode, nullptr);
            const auto zero_pat = eval_all(mode, &audio_zero);
            const auto loud = eval_all(mode, &audio);
            require(silent.size() == zero_pat.size(), "pattern_intensity=0 matches silent geometry count");
            float max_y_diff = 0.0f;
            float max_x_diff = 0.0f;
            for (const auto& s : loud) {
                require(s.start.y <= ct.lift_ceiling_m + 1e-4f && s.end.y <= ct.lift_ceiling_m + 1e-4f,
                        "continuous mode audio lift stays within lift_ceiling_m");
                require(s.extra_lift_m <= ct.lift_ceiling_m + 1e-4f,
                        "aux piece lift stays within lift_ceiling_m");
            }
            for (std::size_t i = 0; i < std::min(silent.size(), loud.size()); ++i) {
                max_y_diff = std::max(max_y_diff, std::abs(loud[i].start.y - silent[i].start.y));
                max_x_diff = std::max(max_x_diff, std::abs(loud[i].start.x - silent[i].start.x));
            }
            require(max_y_diff > 0.05f, "continuous non-arrow mode lifts visibly on bass pulse");
            if (mode == CruiseTransformMode::double_helix || mode == CruiseTransformMode::ripple) {
                require(max_x_diff > 0.10f, "double_helix and ripple expand laterally on bass pulse");
            }

            // Verify adjacent continuous strand segments at stations 39 and 40 share exact 3D endpoints.
            const StationEvalContext c39{39, 1.0f, base[39].center_distance_m, 1.25, 1.0f, &audio};
            const StationEvalContext c40{40, 1.0f, base[40].center_distance_m, 1.25, 1.0f, &audio};
            std::vector<Segment> s39, s40;
            emit_station_pose(evaluate_mode_pose(mode, c39, ct), base, 39, 1.0f, ct, s39);
            emit_station_pose(evaluate_mode_pose(mode, c40, ct), base, 40, 1.0f, ct, s40);
            require(!s39.empty() && !s40.empty(), "adjacent stations emit continuous strand");
            require(near(s39[0].end.x, s40[0].start.x, 1e-4f) &&
                    near(s39[0].end.y, s40[0].start.y, 1e-4f) &&
                    near(s39[0].end.z, s40[0].start.z, 1e-4f),
                    "adjacent continuous strand stations share exact 3D endpoints across bass wave");
        }
    }

    // 15. Smooth geometry size animations across incompatible & unmatched transitions (no instant size pops).
    {
        const CruiseTransformConfig ct;
        const auto base = straight(40.0f);
        const StationPose neutral = normal_station_pose();

        auto emit_blend = [&](const StationPose& a, const StationPose& b, std::size_t idx, float t) {
            std::vector<Segment> out;
            emit_station_pose(blend_station_pose(a, b, t), base, idx, 1.0f, ct, out);
            return out;
        };
        auto find_shape = [](const std::vector<Segment>& segs, SegmentShape shape) -> const Segment* {
            for (const auto& s : segs) if (s.shape == shape) return &s;
            return nullptr;
        };

        // 15a. normal -> constellation (star station): arrow shrinks smoothly to 0, orb grows smoothly from 0.
        const StationEvalContext star_ctx{0, 1.0f, base[0].center_distance_m, 1.0, 1.0f, nullptr};
        const StationPose star_pose = evaluate_mode_pose(CruiseTransformMode::constellation, star_ctx, ct);
        const float full_star_w = star_pose.center.width_scale;
        float prev_arrow_w = 2.0f, prev_arrow_l = 2.0f, prev_orb_w = 0.0f;
        for (const float t : {0.05f, 0.25f, 0.50f, 0.75f, 0.95f}) {
            const auto segs = emit_blend(neutral, star_pose, 0, t);
            const Segment* arrow = find_shape(segs, SegmentShape::full);
            const Segment* orb = find_shape(segs, SegmentShape::point);
            require(arrow && orb, "star station crossfades full chevron and constellation orb");
            require(arrow->width_scale < prev_arrow_w && arrow->length_scale < prev_arrow_l,
                    "outgoing chevron width and length shrink monotonically into constellation star");
            require(orb->width_scale > prev_orb_w,
                    "incoming constellation orb grows monotonically");
            if (t <= 0.06f) {
                require(orb->width_scale < 0.10f * full_star_w,
                        "constellation orb starts near zero size instead of popping at full radius");
            }
            if (t >= 0.94f) {
                require(arrow->width_scale < 0.10f && arrow->length_scale < 0.10f,
                        "outgoing chevron shrinks near zero before disappearing");
            }
            prev_arrow_w = arrow->width_scale;
            prev_arrow_l = arrow->length_scale;
            prev_orb_w = orb->width_scale;
        }

        // 15b. normal -> constellation (non-star station): unmatched chevron shrinks smoothly past old 25% floor.
        const StationEvalContext non_star_ctx{1, 1.0f, base[1].center_distance_m, 1.0, 1.0f, nullptr};
        const StationPose non_star_pose = evaluate_mode_pose(CruiseTransformMode::constellation, non_star_ctx, ct);
        const auto near_end = emit_blend(neutral, non_star_pose, 1, 0.95f);
        require(near_end.size() == 1 && near_end[0].width_scale < 0.10f && near_end[0].length_scale < 0.10f,
                "unmatched non-star chevrons shrink smoothly below 10% instead of flooring at 25%");

        // 15c. normal -> runway (pylon station): pylon height, width, and length grow smoothly from near 0.
        const StationPose rw_pose = evaluate_mode_pose(CruiseTransformMode::runway, star_ctx, ct);
        const float full_pylon_h = rw_pose.left.thickness_m;
        const float full_pylon_w = rw_pose.left.width_scale;
        const float full_pylon_l = rw_pose.left.length_scale;
        const auto rw_early = emit_blend(neutral, rw_pose, 0, 0.05f);
        const auto rw_mid = emit_blend(neutral, rw_pose, 0, 0.50f);
        const Segment* py_early = find_shape(rw_early, SegmentShape::pylon);
        const Segment* py_mid = find_shape(rw_mid, SegmentShape::pylon);
        require(py_early && py_mid, "runway transition emits pylons");
        require(py_early->thickness_m < 0.10f * full_pylon_h &&
                py_early->width_scale < 0.10f * full_pylon_w &&
                py_early->length_scale < 0.10f * full_pylon_l &&
                py_mid->thickness_m > py_early->thickness_m &&
                py_mid->thickness_m < full_pylon_h,
                "runway pylons grow smoothly from near-zero height, width, and length");

        // 15d. normal -> maglev & double_helix: extruded bars, crossbars, and tilted rungs animate smoothly.
        const StationPose mg_pose = evaluate_mode_pose(CruiseTransformMode::maglev, star_ctx, ct);
        const StationPose dh_pose = evaluate_mode_pose(CruiseTransformMode::double_helix, star_ctx, ct);
        const auto mg_early = emit_blend(neutral, mg_pose, 0, 0.05f);
        const auto mg_full = emit_blend(neutral, mg_pose, 0, 1.0f);
        float early_cb_span = 0.0f, full_cb_span = 0.0f, early_rail_h = 10.0f;
        for (const auto& s : mg_early) {
            if (s.shape == SegmentShape::stroke && s.extruded_bar) {
                const float span = std::abs(s.end.x - s.start.x);
                if (span > 0.01f) early_cb_span = span;
                else early_rail_h = std::min(early_rail_h, s.thickness_m);
            }
        }
        for (const auto& s : mg_full) {
            if (s.shape == SegmentShape::stroke && s.extruded_bar) {
                const float span = std::abs(s.end.x - s.start.x);
                if (span > 0.5f) full_cb_span = span;
            }
        }
        require(early_cb_span > 0.0f && early_cb_span < 0.10f * full_cb_span &&
                early_rail_h < 0.10f * mg_pose.left.thickness_m,
                "maglev rails and crossbars grow smoothly from near-zero thickness and span");

        // Crossfading maglev (crossbar) -> double_helix (tilted_rung) keeps crossbar centered and scales both spans.
        const auto mg_dh_early = emit_blend(mg_pose, dh_pose, 0, 0.10f);
        bool saw_centered_cb = false, saw_small_rung = false;
        const float full_rung_span = std::hypot(dh_pose.aux.end_lateral_m - dh_pose.aux.start_lateral_m,
                                                dh_pose.aux.end_lift_m - dh_pose.aux.start_lift_m);
        for (const auto& s : mg_dh_early) {
            if (s.shape == SegmentShape::stroke && s.extruded_bar && std::abs(s.end.x - s.start.x) > 0.5f) {
                saw_centered_cb = near(0.5f * (s.start.x + s.end.x), 0.0f, 1e-3f);
            }
            if (s.shape == SegmentShape::stroke && !s.extruded_bar && s.transverse &&
                near(s.start.z, s.end.z, 1e-3f)) {
                const float span = std::hypot(s.end.x - s.start.x, s.end.y - s.start.y);
                if (span < 0.20f * full_rung_span) saw_small_rung = true;
            }
        }
        require(saw_centered_cb && saw_small_rung,
                "maglev crossbar stays centered and helix tilted rung grows smoothly from midpoint during switch");
    }

    std::cout << "Anti-fatigue and cruise transform tests passed\n";
    return 0;
}
