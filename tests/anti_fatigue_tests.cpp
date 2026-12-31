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

int main() {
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

    // 6. Random mode order, nonlinear reassembly and interruption during a switch.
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
        ct.center_thread = false;
        AntiFatigueInput input;
        input.speed_mps = 22.0f;
        const auto frame = [&](float dt) {
            input.dt_seconds = dt;
            auto segs = straight(12.0f);
            controller.process(segs, input, config, 0, 1.0f);
            return segs;
        };
        const auto mode = [](const std::vector<Segment>& segs) {
            if (segs.front().shape == SegmentShape::left_wing) return CruiseTransformMode::split_wing;
            if (segs.size() == 2) return CruiseTransformMode::condense;
            return CruiseTransformMode::unzip;
        };
        const auto amplitude = [&](const std::vector<Segment>& segs, CruiseTransformMode m) {
            return m == CruiseTransformMode::condense ? segs.front().extra_lift_m / ct.condense_lift_m
                : std::abs(segs.front().start.x) / ct.split_offset_m;
        };
        auto segs = frame(0.215f); // 11.5 m trace + 10 m easing ramp.
        auto current = mode(segs);
        auto visited = current;
        for (int i = 0; i < 3; ++i) {
            segs = frame(2.25f);
            require(controller.cruise_active() && near(amplitude(segs, current), 0.896484375f, 0.005f),
                    "outgoing shape follows quintic easing during the random-duration switch");
            segs = frame(0.75f);
            require(segs.size() == 12 && std::all_of(segs.begin(), segs.end(), [](const Segment& s) {
                return s.shape == SegmentShape::full && near(s.start.x, 0.0f) && near(s.extra_lift_m, 0.0f);
            }), "all modes pass smoothly through centered arrows at the switch midpoint");
            segs = frame(1.0f);
            const auto next = mode(segs);
            require(next != current && near(amplitude(segs, next), 1.0f), "switch completes in a different enabled mode");
            if (i < 2) visited = visited | next;
            current = next;
        }
        require(visited == ct.mode, "each enabled mode is visited in every shuffled cycle");
        segs = frame(2.25f);
        const float before_interrupt = amplitude(segs, current);
        input.speed_mps = 0.0f;
        segs = frame(0.025f);
        require(!controller.cruise_active() && amplitude(segs, current) < before_interrupt &&
                amplitude(segs, current) > 0.0f, "cruise interruption fades the currently displayed shape");
        segs = frame(0.1f);
        require(segs.size() == 12 && segs.front().shape == SegmentShape::full && near(segs.front().start.x, 0.0f),
                "interruption during switching returns to the ordinary trace");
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
        bool full = true;
        int completed = 0;
        float first_hold = 0.0f, first_switch = 0.0f;
        bool varied_hold = false, varied_switch = false;
        for (int frame = 0; frame < 4000 && completed < 12; ++frame) {
            input.dt_seconds = step;
            segs = straight(12.0f);
            controller.process(segs, input, config, 0, 1.0f);
            const bool now_full = std::abs(segs.front().start.x) >= ct.split_offset_m * 0.9995f;
            if (full) {
                hold += step;
                if (!now_full) {
                    require(hold >= ct.hold_min_s - 0.03f && hold <= ct.hold_max_s + 0.04f,
                            "random hold stays within configured range");
                    if (completed == 0) first_hold = hold;
                    else varied_hold |= std::abs(hold - first_hold) > step * 2;
                    hold = 0.0f;
                }
            } else {
                switching += step;
                if (now_full) {
                    require(switching >= ct.switch_min_s - 0.04f && switching <= ct.switch_max_s + step,
                            "random switch stays within configured range");
                    if (completed == 0) first_switch = switching;
                    else varied_switch |= std::abs(switching - first_switch) > step * 2;
                    switching = 0.0f;
                    ++completed;
                }
            }
            full = now_full;
        }
        require(completed == 12 && varied_hold && varied_switch, "independently randomized holds and switches vary over time");
    }

    // 8. An enabled manual sequence determines the starting mode, order and wraparound.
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
        const auto mode = [](const std::vector<Segment>& segs) {
            if (segs.front().shape == SegmentShape::left_wing) return CruiseTransformMode::split_wing;
            if (segs.size() == 2) return CruiseTransformMode::condense;
            return CruiseTransformMode::unzip;
        };
        auto segs = frame(0.215f);
        require(mode(segs) == ct.sequence.front(), "manual sequence starts with its first mode even if absent from mode mask");
        for (std::size_t i = 1; i <= ct.sequence.size() * 2; ++i) {
            segs = frame(1.5f);
            require(segs.size() == 12 && near(segs.front().start.x, 0.0f), "manual sequence retains the eased switch midpoint");
            segs = frame(0.5f);
            require(mode(segs) == ct.sequence[i % ct.sequence.size()], "manual sequence repeats all entries in exact order");
        }
        segs = frame(2.0f);
        require(mode(segs) == CruiseTransformMode::unzip, "manual sequence reaches a noninitial mode before interruption");
        input.speed_mps = 0.0f;
        frame(0.2f);
        input.speed_mps = 22.0f;
        segs = frame(0.215f);
        require(mode(segs) == ct.sequence.front(), "manual sequence restarts at the first mode after a cruise interruption");

        ct.sequence = {CruiseTransformMode::unzip};
        segs = frame(10.0f);
        require(segs.size() == 12 && near(segs.front().start.x, -ct.split_offset_m), "one-entry manual sequence stays in that mode");
        ct.sequence = {CruiseTransformMode::unzip, CruiseTransformMode::unzip, CruiseTransformMode::condense};
        frame(0.0f);
        segs = frame(1.5f);
        require(near(segs.front().start.x, -ct.split_offset_m), "consecutive identical sequence entries each get a hold");
        segs = frame(1.5f);
        require(mode(segs) == CruiseTransformMode::condense, "switch follows both repeated holds");
        ct.sequence_override = false;
        segs = frame(10.0f);
        require(mode(segs) == CruiseTransformMode::split_wing, "disabling override restores the mode setting");
    }

    std::cout << "Anti-fatigue and cruise transform tests passed\n";
    return 0;
}
