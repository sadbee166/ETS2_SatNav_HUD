#include "route/route.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>

using namespace satnav;

static void require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

static bool near(float a, float b) { return std::abs(a - b) < 0.01f; }

int main(int argc, char** argv) {
    // Optional replay of a locally recorded navigation buffer against a map
    // cache. This runs the same path matcher the DLL uses at runtime.
    if (argc >= 8 && argc <= 10) {
        struct Entry { NodeId uid; float distance, time; };
        static_assert(sizeof(Entry) == 16);
        std::ifstream input(argv[2], std::ios::binary);
        std::vector<NodeId> route;
        Entry entry{};
        while (input.read(reinterpret_cast<char*>(&entry), sizeof(entry)))
            if (entry.uid && (route.empty() || route.back() != entry.uid)) route.push_back(entry.uid);
        const auto map = MapGraph::load(argv[1]);
        const Pose pose{{std::stof(argv[3]), std::stof(argv[4]), std::stof(argv[5])},
                        {std::stof(argv[6]), 0, std::stof(argv[7])},
                        argc >= 9 ? std::stof(argv[8]) : 15.0f};
        std::vector<LaneChange> maneuvers;
        const float horizon = argc == 10 ? std::stof(argv[9]) : 150.0f;
        const auto path = build_trace(map, route, pose, horizon, {}, &maneuvers);
        require(path.size() >= 2, "recorded game route must have a forward path");
        const auto pieces = ribbon_segments(path);
        require(pieces.size() >= static_cast<std::size_t>(horizon),
                "recorded open-road route should fill the lookahead through lane transitions");
        const auto dx = path.front().x - pose.position.x;
        const auto dy = path.front().y - pose.position.y;
        const auto dz = path.front().z - pose.position.z;
        require(std::sqrt(dx * dx + dy * dy + dz * dz) < 3.5f,
                "recorded route should stay on the truck's carriageway");
        require(std::abs(dy) < 0.12f, "bank-aware lane height should track the recorded truck ground level");
        std::cout << "Recorded route: " << route.size() << " nodes, " << path.size()
                  << " path points, " << pieces.size() << " ribbon segments\n";
        std::cout << "Trace starts at " << path.front().x << ',' << path.front().y << ',' << path.front().z
                  << " and ends at " << path.back().x << ',' << path.back().y << ',' << path.back().z << '\n';
        for (const auto& maneuver : maneuvers)
            std::cout << "Lane change from " << maneuver.start.x << ',' << maneuver.start.y << ',' << maneuver.start.z
                      << " to " << maneuver.end.x << ',' << maneuver.end.y << ',' << maneuver.end.z << '\n';
        return 0;
    }
    MapGraph map;
    map.add({1, 2, {{0, 0, 0}, {0, 0, 50}}});
    map.add({2, 3, {{0, 0, 50}, {10, 0, 60}, {50, 0, 60}}});
    map.add({2, 4, {{0, 0, 50}, {0, 0, 100}}});
    const NodeId turning[] = {1, 2, 3};
    const Pose truck{{1, 0, 20}, {0, 0, 1}};
    {
        MapGraph roads;
        roads.add({1, 2, {{0, 0, -100}, {0, 0, 100}}});
        roads.add({1, 3, {{4, 0, -100}, {4, 0, 100}}});
        roads.add({3, 4, {{2000, 0, 0}, {2000, 0, 100}}});
        RouteMatcher matcher(roads);
        NodeId nodes[]{1, 2, 4};
        auto path = matcher.build_trace(nodes, truck, 30);
        require(!path.empty() && near(path.front().x, 0), "match the interior of a long lane");
        nodes[1] = 3;
        path = matcher.build_trace(nodes, truck, 30);
        require(!path.empty() && near(path.front().x, 4), "same-length reroute replaces cached lanes");
        path = matcher.build_trace(nodes, {{2015, 0, 25}, {0, 0, 1}}, 30);
        require(!path.empty() && near(path.front().x, 2000), "jump to another lane at the 15 m limit");
        require(matcher.build_trace({}, truck, 30).empty(), "clearing GPS drops old matches");
    }
    const auto trace = build_trace(map, turning, truck, 150);
    require(trace.size() >= 4, "GPS route should continue through the selected turn");
    require(near(trace.front().z, 20) && near(trace.front().x, 0), "trace should start at truck progress on the lane");
    require(near(trace.back().x, 50) && near(trace.back().z, 60), "trace should select GPS exit 3 instead of exit 4");
    const NodeId rerouted[] = {1, 2, 4};
    const auto new_trace = build_trace(map, rerouted, truck, 150, trace);
    require(!new_trace.empty() && near(new_trace.back().x, 0) && near(new_trace.back().z, 100),
            "a changed SatNav destination should replace the previous turn");
    const auto short_trace = build_trace(map, turning, truck, 10);
    require(short_trace.size() == 2 && near(short_trace.back().z, 30), "lookahead must end at the specified distance");
    require(build_trace(map, {}, truck, 150).empty(), "a cancelled GPS route has no trace");
    require(build_trace(map, turning, {{1, 50, 20}, {0, 0, 1}}, 150).empty(), "do not select a road on another elevation");
    const NodeId route_starts_ahead[] = {2, 3};
    require(!build_trace(map, route_starts_ahead, truck, 150).empty(), "trace should find the approach to the first GPS node");

    const Point slope[] = {{0, 0, 0}, {0, 3, 4}};
    const auto segments = ribbon_segments(slope);
    require(segments.size() == 5, "ribbon samples true 3D length with non-overlapping 1 m pieces");
    require(near(segments[0].end.y, 0.6f) && near(segments[0].end.z, 0.8f), "segment tangents preserve grade");
    require(near(segments[1].start.y, segments[0].end.y) && near(segments[1].start.z, segments[0].end.z),
            "consecutive segments meet edge-to-edge without overlap");
    for (const auto& s : segments)
        require(s.band == SegmentBand::blue, "straight road uses Forza cruise blue band");

    const Point custom_road[] = {{0, 0, 0}, {0, 0, 12}};
    {
        // Each pair of 6-8-10 triangles advances 16 cm for 20 cm of travel.
        std::vector<Point> dense;
        for (int i = 0; i <= 4000; ++i)
            dense.push_back({i % 2 ? 0.06f : 0.0f, 0, i * 0.08f});
        const auto arrows = ribbon_segments(dense);
        require(arrows.size() >= 399 && std::abs(arrows[398].start.z - 318.4f) < 0.002f,
                "dense path sampling preserves distance at the far end of the ribbon");
        RibbonSmoother smooth;
        const auto points = smooth.update(dense, 0.016f, 1.0f);
        require(points.size() >= 800 && std::abs(points[780].z - 312.0f) < 0.002f,
                "uniform resampling preserves distance across many short edges");
    }
    DrivingLine custom_line;
    custom_line.arrow_length_m = 1.35f;
    custom_line.arrow_interval_m = 2.0f;
    const auto custom_arrows = ribbon_segments(custom_road, 0.0f, {}, custom_line);
    require(custom_arrows.size() == 6 && near(custom_arrows[0].end.z, 1.5f) &&
            near(custom_arrows[1].start.z, 2.0f), "custom arrow length and interval are independent");
    RibbonSmoother custom_smoother;
    custom_smoother.update(custom_road, 0.016f, custom_line.arrow_interval_m);
    const Point moved_road[] = {{0, 0, 0.35f}, {0, 0, 12.35f}};
    const auto moved_custom = custom_smoother.update(moved_road, 0.016f, custom_line.arrow_interval_m);
    const auto anchored = ribbon_segments(moved_custom, custom_smoother.phase(), {}, custom_line);
    require(!anchored.empty() && near(anchored[0].start.z, 2.0f), "custom interval remains world anchored");

    // World-anchored phase-locking: advancing the path start keeps arrows stationary on the road.
    RibbonSmoother smoother;
    const Point road0[] = {{0, 0, 0}, {0, 0, 30}};
    const auto sm0 = smoother.update(road0, 0.016f);
    const auto seg0 = ribbon_segments(sm0, smoother.phase());
    require(seg0.size() >= 25 && near(seg0[1].start.z, 1.0f), "initial arrow sits at z=1.0");

    const Point road1[] = {{0, 0, 0.35f}, {0, 0, 30.35f}};
    const auto sm1 = smoother.update(road1, 0.016f);
    const auto seg1 = ribbon_segments(sm1, smoother.phase());
    require(!seg1.empty() && near(seg1[0].start.z, 1.0f),
            "advancing 0.35 m keeps the arrow anchored at world z=1.0");

    const Point road2[] = {{0, 0, 1.25f}, {0, 0, 31.25f}};
    const auto sm2 = smoother.update(road2, 0.016f);
    const auto seg2 = ribbon_segments(sm2, smoother.phase());
    require(!seg2.empty() && near(seg2[0].start.z, 2.0f),
            "passing z=1.0 wraps phase cleanly so the next arrow stays anchored at world z=2.0");

    // Temporal + spatial jitter damping: a sudden 0.4 m vertical/lateral spike is damped.
    std::vector<Point> jittered;
    for (int i = 0; i <= 30; ++i) {
        const float z = 1.25f + static_cast<float>(i);
        const float bump = (i == 10) ? 0.40f : 0.0f;
        jittered.push_back({bump, bump, z});
    }
    const auto sm_jitter = smoother.update(jittered, 0.016f);
    float max_y = 0.0f, max_x = 0.0f;
    for (const auto& p : sm_jitter) {
        max_x = std::max(max_x, std::abs(p.x));
        max_y = std::max(max_y, std::abs(p.y));
    }
    require(max_x < 0.15f && max_y < 0.12f, "placement smoother must damp sudden lateral and vertical spikes");

    // Genuine reroute snaps immediately instead of ghost-blending.
    const Point rerouted_road[] = {{12.0f, 0.0f, 5.0f}, {12.0f, 0.0f, 35.0f}};
    const auto sm_reroute = smoother.update(rerouted_road, 0.016f);
    require(!sm_reroute.empty() && near(sm_reroute.front().x, 12.0f),
            "a large reroute discontinuity snaps immediately");

    // Forza curvature color coding: straight lead-in + tight 20 m radius turn triggers yellow/red.
    std::vector<Point> tight_turn;
    for (int i = 0; i <= 30; ++i) tight_turn.push_back({0.0f, 0.0f, static_cast<float>(i)});
    constexpr float radius = 20.0f;
    for (int deg = 5; deg <= 90; deg += 5) {
        const float rad = static_cast<float>(deg) * 3.14159265f / 180.0f;
        tight_turn.push_back({radius * (1.0f - std::cos(rad)), 0.0f, 30.0f + radius * std::sin(rad)});
    }
    const auto turn_segs = ribbon_segments(tight_turn);
    bool saw_blue = false, saw_red = false, saw_leadin = false;
    for (std::size_t i = 0; i < turn_segs.size(); ++i) {
        if (turn_segs[i].band == SegmentBand::blue) saw_blue = true;
        if (turn_segs[i].band == SegmentBand::red) saw_red = true;
        if (i >= 18 && i < 29 &&
            (turn_segs[i].band == SegmentBand::yellow || turn_segs[i].band == SegmentBand::red))
            saw_leadin = true;
    }
    require(saw_blue && saw_red && saw_leadin,
            "tight corner must transition from blue cruise through braking lead-in to red apex");

    MapGraph parallel;
    parallel.add({1, 2, {{0, 0, 0}, {0, 0, 100}}});
    parallel.add({1, 2, {{4, 0, 0}, {4, 0, 100}}});
    const NodeId straight[] = {1, 2};
    const Point previous[] = {{0, 0, 15}, {0, 0, 100}};
    const auto centered = build_trace(parallel, straight, {{2.2f, 0, 20}, {0, 0, 1}}, 50, previous);
    require(!centered.empty() && near(centered.front().x, 0), "minor drift across a lane midpoint should retain the selected lane");
    const auto changed = build_trace(parallel, straight, {{4, 0, 20}, {0, 0, 1}}, 50, previous);
    require(!changed.empty() && near(changed.front().x, 4), "a completed lane change should move the trace to the new lane");
    MapGraph exit;
    exit.add({10, 11, {{0, 0, 0}, {0, 0, 100}}});
    exit.add({10, 11, {{4, 0, 0}, {4, 0, 100}}});
    exit.add({11, 12, {{0, 0, 100}, {0, 0, 200}}});
    exit.add({11, 12, {{4, 0, 100}, {4, 0, 200}}});
    exit.add({12, 13, {{4, 0, 200}, {8, 0, 220}, {30, 0, 240}}});
    const NodeId exit_route[] = {10, 11, 12, 13};
    std::vector<LaneChange> changes;
    MapGraph highway;
    for (float x : {0.f, 4.f})
        highway.add({10, 11, {{x, 0, 0}, {x, 0, 400}}});
    highway.add({11, 12, {{4, 0, 400}, {25, 0, 440}}, false});
    const NodeId highway_route[] = {10, 11, 12};
    const auto preview = build_trace(highway, highway_route, {{0, 0, 100}, {0, 0, 1}, 8}, 150, {}, &changes);
    require(changes.size() == 1 && near(changes.front().start.z, 201) &&
            std::abs(preview.back().x - 2) < 0.01f, "preview a diagonal 200 m before an offscreen exit");
    const auto preview_changes = changes;
    const auto forecast = build_trace(exit, exit_route, {{0, 0, 80}, {0, 0, 1}}, 180, {}, &changes);
    bool early_shift = false, settled = false;
    for (const auto& p : forecast) {
        if (p.z < 155 && p.x > 0.5f && p.x < 3.5f) early_shift = true;
        if (p.z > 175 && p.z < 195 && near(p.x, 4)) settled = true;
    }
    require(early_shift && settled, "exit preview must shift gradually across road edges and settle before the junction");
    require(changes.size() == 1, "one connected lane change produces one advance cue");
    const auto marked = ribbon_segments(preview, 0.0f, preview_changes);
    bool advance_cue = false;
    for (const auto& segment : marked)
        if (segment.band == SegmentBand::green && segment.start.z < preview_changes.front().start.z)
            advance_cue = true;
    require(advance_cue, "green guidance precedes the lane change");
    std::vector<LaneChange> fast_changes, slow_changes;
    build_trace(highway, highway_route, {{0, 0, 40}, {0, 0, 1}, 25}, 300, {}, &fast_changes);
    build_trace(highway, highway_route, {{0, 0, 40}, {0, 0, 1}, 8}, 300, {}, &slow_changes);
    require(fast_changes.size() == 1 && slow_changes.size() == 1 &&
            fast_changes.front().start.z + 30 < slow_changes.front().start.z,
            "highway speed begins lane changes earlier than urban speed");
    const auto diagonal = build_trace(highway, highway_route, {{0, 0, 40}, {0, 0, 1}, 8}, 320, {}, &changes, {300, 80});
    require(changes.size() == 1 && near(changes.front().end.z, 180) && near(diagonal[80].x, 1),
            "custom lead and length give a quarter-lane offset after 20 of 80 meters");
    const auto underway = build_trace(highway, highway_route, {{3, 0, 160}, {0, 0, 1}, 8}, 200, std::span(diagonal).subspan(119), &changes, {300, 80});
    require(near(underway.front().x, 3) && changes.size() == 1 && near(changes.front().end.z, 180),
            "crossing the lane midpoint must preserve the rest of the diagonal");
    MapGraph bend;
    for (float x : {0.f, 4.f, 8.f})
        bend.add({10, 11, {{x, 0, 0}, {x, 0, 100}, {x + 20, 0, 200}, {x + 20, 0, 300}}});
    bend.add({11, 12, {{28, 0, 300}, {60, 0, 310}}, false});
    const auto curved = build_trace(bend, highway_route, {{0, 0, 10}, {0, 0, 1}, 10}, 320, {}, &changes);
    require(changes.size() == 1 && changes.front().start.z < 105 && changes.front().end.z < 205,
            "a two-lane turn uses one diagonal before the intersection");
    for (const auto& p : curved)
        if (p.z >= 100 && p.z <= 200)
            require(p.x >= (p.z - 100) / 5 - 0.01f && p.x <= (p.z - 100) / 5 + 8.01f,
                    "the diagonal follows the bend between the outer lanes");
    // The inner and outer lanes have different lengths but share radial cross-sections.
    MapGraph arc;
    Lane inner{10, 11, {}}, outer{10, 11, {}};
    for (int deg = 0; deg <= 90; deg += 5) {
        const float angle = deg * 3.14159265f / 180.0f;
        inner.points.push_back({40 * std::cos(angle), 0, 40 * std::sin(angle)});
        outer.points.push_back({44 * std::cos(angle), 0.5f, 44 * std::sin(angle)});
    }
    arc.add({10, 11, {inner.points.begin(), inner.points.begin()+10}});
    arc.add({11, 12, {inner.points.begin()+9, inner.points.end()}});
    arc.add({10, 11, {outer.points.begin(), outer.points.begin()+10}});
    arc.add({11, 12, {outer.points.begin()+9, outer.points.end()}});
    arc.add({12, 13, {outer.points.back(), {-50, 0.5f, 44}}, false});
    const NodeId arc_route[] = {10, 11, 12};
    const Pose arc_pose{inner.points.front(), {0, 0, 1}, 5};
    const auto keep_arc = build_trace(arc, arc_route, arc_pose, 100, {}, &changes, {50, 30});
    require(changes.empty() && keep_arc.size() == inner.points.size(), "following a curved road is not a lane change");
    for (std::size_t k = 0; k < keep_arc.size(); ++k)
        require(near(keep_arc[k].x, inner.points[k].x) && near(keep_arc[k].z, inner.points[k].z),
                "an unrestricted curve follows the selected road lane");
    const auto shift_arc = build_trace(arc, exit_route, arc_pose, 120, {}, &changes, {50, 30});
    require(changes.size() == 1, "a genuine curved-road lane change has one advance cue");
    require(std::abs(std::hypot(changes.front().start.x, changes.front().start.z) - 40) < 0.2f &&
            std::abs(std::hypot(changes.front().end.x, changes.front().end.z) - 44) < 0.2f,
            "the configured maneuver reaches the adjacent curved lane");
    for (const auto& p : shift_arc) {
        if (p.x < 0) break;
        const float angle = std::atan2(p.z, p.x);
        const float station = angle * 40;
        const float blend = std::clamp((station - (62.83f - 50)) / 30, 0.0f, 1.0f);
        require(std::abs(std::hypot(p.x, p.z) - (40 + 4 * blend)) < 0.1f &&
                std::abs(p.y - 0.5f * blend) < 0.01f,
                "the diagonal uses reference-lane stationing and interpolates banking");
    }
    const auto late = build_trace(exit, exit_route, {{0, 0, 175}, {0, 0, 1}, 25}, 100);
    require(!late.empty() && near(late.front().x, 0),
            "a missed planned shift must still begin in the truck's actual lane");
    MapGraph prefab;
    prefab.add({20, 21, {{0, 0, 0}, {0, 0, 100}}, false});
    prefab.add({20, 21, {{4, 0, 0}, {4, 0, 100}}, false});
    prefab.add({21, 22, {{4, 0, 100}, {4, 0, 150}}, false});
    const NodeId prefab_route[] = {20, 21, 22};
    build_trace(prefab, prefab_route, {{0, 0, 20}, {0, 0, 1}}, 150, {}, &changes);
    require(changes.empty(), "parallel prefab curves must not be treated as lane-change corridors");
    // Only one connector exists. Its sideways jog cannot be avoided by lane selection.
    MapGraph jog;
    jog.add({20, 21, {{0, 0, 0}, {0, 0, 250}}});
    jog.add({21, 22, {{0, 0, 250}, {0, 0, 300}, {2, 0, 303}, {4, 0, 306},
                      {4, 0, 350}, {4, 0, 500}}, false});
    const auto early = build_trace(jog, prefab_route, {{0, 0, 0}, {0, 0, 1}, 10}, 150);
    require(std::abs(early.back().x - 2) < 0.01f,
            "an offscreen junction jog should be halfway across after 50 m of diagonal");
    // A roundabout entry can look exactly like a merge until the circulating
    // lane begins to turn. Test the same entry with three different exits.
    MapGraph roundabout;
    roundabout.add({20, 21, {{0, 0, 0}, {0, 0, 250}}});
    for (int exit_turn : {90, 180, 270}) {
        Lane exit_lane{21, static_cast<NodeId>(exit_turn),
                       {{0, 0, 250}, {2, 0, 253}, {4, 0, 256}, {4, 0, 270}}, false};
        for (int deg = 5; deg <= exit_turn; deg += 5) {
            const float angle = deg * 3.14159265f / 180.0f;
            exit_lane.points.push_back({4 + 20 * (1 - std::cos(angle)), 0, 270 + 20 * std::sin(angle)});
        }
        roundabout.add(exit_lane);
        const NodeId round_route[] = {20, 21, exit_lane.to};
        const auto approach = build_trace(roundabout, round_route, {{0, 0, 0}, {0, 0, 1}, 10}, 200, {}, &changes);
        require(near(approach.back().x, 0) && changes.empty(),
                "roundabout entry deflection must never trigger an approach lane change");
        const auto round_trace = build_trace(roundabout, round_route, {{0, 0, 0}, {0, 0, 1}, 10}, 450, {}, &changes);
        require(round_trace.size() == exit_lane.points.size() + 1 && changes.empty(),
                "retain the selected roundabout lane through the entire exit");
        for (std::size_t k = 0; k < exit_lane.points.size(); ++k)
            require(near(round_trace[k+1].x, exit_lane.points[k].x) && near(round_trace[k+1].z, exit_lane.points[k].z),
                    "roundabout trace must follow every mapped lane sample");
        const auto& circulating = exit_lane.points[8];
        const float angle = 25 * 3.14159265f / 180.0f;
        const auto remaining_round = build_trace(roundabout, round_route,
            {circulating, {std::sin(angle), 0, std::cos(angle)}, 8}, 300, round_trace, &changes);
        require(remaining_round.size() == exit_lane.points.size() - 8 &&
                near(remaining_round.front().x, circulating.x) && changes.empty(),
                "the same mapped lane is retained while circulating");
        for (std::size_t k = 1; k < remaining_round.size(); ++k)
            require(near(remaining_round[k].x, exit_lane.points[k+8].x) && near(remaining_round[k].z, exit_lane.points[k+8].z),
                    "the remaining circulating lane must be protected after matching mid-curve");
    }
    // The first exit can resume the incoming heading without much circulation.
    // Its geometry alone resembles the single-path jog above, but the other
    // routes from the same entrance establish that this is a branching junction.
    roundabout.add({21, 22, {{0, 0, 250}, {2, 0, 253}, {4, 0, 256}, {4, 0, 270}, {4, 0, 340}}, false});
    const auto short_exit = build_trace(roundabout, prefab_route, {{0, 0, 0}, {0, 0, 1}, 10}, 200, {}, &changes);
    require(near(short_exit.back().x, 0) && changes.empty(),
            "a shallow exit in a branching junction must keep its mapped entry bend");
    roundabout.add({90, 91, {{24, 0, 290}, {40, 0, 290}, {43, 0, 292}, {46, 0, 294}, {80, 0, 294}}});
    const NodeId round_departure_route[] = {20, 21, 90, 91};
    const auto after_round = build_trace(roundabout, round_departure_route, {{0, 0, 0}, {0, 0, 1}, 10}, 450);
    const auto& round_exit = roundabout.outgoing(21).front().points;
    require(after_round.size() > round_exit.size() + 1, "retain the roundabout and its connected departure");
    for (std::size_t k = 0; k < round_exit.size(); ++k)
        require(near(after_round[k+1].x, round_exit[k].x) && near(after_round[k+1].z, round_exit[k].z),
                "a maneuver on the departure must not rewrite the protected roundabout span");
    bool departure_shift = false;
    for (const auto& p : after_round)
        if (near(p.x, 40) && near(p.z, 294)) departure_shift = true;
    require(departure_shift, "the connected departure jog is still anticipated");
    MapGraph two_lane_roundabout;
    for (float radius : {20.0f, 24.0f}) {
        const float x = 20 - radius;
        two_lane_roundabout.add({20, 21, {{x, 0, 0}, {x, 0, 250}}});
        Lane lane{21, 22, {{x, 0, 250}, {x+2, 0, 253}, {x+4, 0, 256}, {x+4, 0, 270}}, false};
        for (int deg = 5; deg <= 180; deg += 5) {
            const float angle = deg * 3.14159265f / 180.0f;
            lane.points.push_back({24 - radius * std::cos(angle), 0, 270 + radius * std::sin(angle)});
        }
        two_lane_roundabout.add(lane);
    }
    for (float radius : {20.0f, 24.0f}) {
        const auto multi = build_trace(two_lane_roundabout, prefab_route, {{20-radius, 0, 0}, {0, 0, 1}, 10}, 450, {}, &changes);
        require(!multi.empty() && changes.empty() && near(multi.front().x, 20-radius) && near(multi.back().x, 24+radius),
                "the roundabout matches and retains either connected circulating lane");
        for (std::size_t k = 5; k < multi.size(); ++k)
            require(near(std::hypot(multi[k].x - 24, multi[k].z - 270), radius),
                    "neither circulating lane is straightened or moved across the other");
    }
    const auto corrected = build_trace(jog, prefab_route, {{0, 0, 0}, {0, 0, 1}, 10}, 400);
    for (std::size_t i = 1; i < corrected.size(); ++i) {
        const auto a = corrected[i-1], b = corrected[i];
        require(std::abs(b.x-a.x) <= 0.041f * (b.z-a.z), "no last-second jog or counter-steer");
    }
    require(near(corrected.back().x, 4) && near(corrected.back().z, 399.92f),
            "clip to the visible distance after correcting the path");
    const auto moving = build_trace(jog, prefab_route, {{2, 0, 150}, {0, 0, 1}, 10}, 60, corrected);
    require(near(moving.front().x, 2) && near(moving.back().x, 4),
            "following the diagonal must not push its endpoint down the road");
    build_trace(highway, highway_route, {{0, 0, 0}, {0, 0, 1}, 10}, 180, {}, &changes);
    require(changes.empty(), "offscreen lane changes must not paint the end of the visible line green");
    MapGraph sampled;
    sampled.add({20, 21, {{0, 0, 0}, {300, 0, 0}}});
    Lane connector{21, 22, {{300, 0, 0}}, false};
    for (float dz : {0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.4f, 0.3f, 0.2f, 0.1f}) {
        const auto last = connector.points.back();
        connector.points.push_back({last.x + 2, 0, last.z - dz});
    }
    connector.points.push_back({400, 0, -2.5f});
    sampled.add(connector);
    const auto left = build_trace(sampled, prefab_route, {{0, 0, 0}, {1, 0, 0}, 25}, 90, {}, nullptr, {120, 80});
    require(std::abs(left.back().z + 1.25f) < 0.01f,
            "detect cumulative sideways motion on dense left merges with speed extension and custom shift");
    MapGraph successive;
    successive.add({20, 21, {{0, 0, 0}, {0, 0, 150}, {4, 0, 150}, {4, 0, 320},
                             {0, 0, 325}, {0, 0, 350}}, false});
    successive.add({21, 22, {{0, 0, 350}, {2, 0, 355}, {7, 0, 357}, {70, 0, 357}}, false});
    const auto sequence = build_trace(successive, prefab_route, {{0, 0, 0}, {0, 0, 1}, 8},
                                      500, {}, nullptr, {100, 50});
    bool first_shift = false, second_shift = false, corner = false;
    for (const auto& p : sequence) {
        if (near(p.z, 100) && near(p.x, 4)) first_shift = true;
        if (near(p.z, 270) && near(p.x, 0)) second_shift = true;
        if (near(p.z, 355) && near(p.x, 2)) corner = true;
    }
    require(first_shift && second_shift && corner,
            "advance both lateral steps while retaining the mapped right turn");
    MapGraph crest;
    crest.add({20, 21, {{0, 0, 0}, {0, 0, 200}, {2, 0.5f, 210}, {4, 0, 220}, {4, 0, 300}}});
    const auto graded = build_trace(crest, prefab_route, {{0, 0, 0}, {0, 0, 1}, 10}, 260);
    bool kept_crest = false;
    for (const auto& p : graded)
        if (near(p.z, 210) && near(p.x, 4) && near(p.y, 0.5f)) kept_crest = true;
    require(kept_crest, "correct only the lateral component of an elevated connector");
    // ETS2 exports a late merge as a fully connected prefab curve. The
    // driver should use the through lane before reaching the prefab.
    MapGraph merge;
    merge.add({30, 31, {{0, 0, 0}, {0, 0, 150}}});
    merge.add({30, 31, {{4.5f, 0, 0}, {4.5f, 0, 150}}});
    merge.add({31, 32, {{0, 0, 150}, {0, 0, 210}}, false});
    merge.add({31, 32, {{4.5f, 0, 150}, {4.5f, 0, 190}, {2.25f, 0, 200}, {0, 0, 210}, {0, 0, 211}}, false});
    merge.add({32, 33, {{0, 0, 210}, {0, 0, 320}}});
    const NodeId merge_route[] = {30, 31, 32, 33};
    const auto merge_trace = build_trace(merge, merge_route, {{4.5f, 0, 10}, {0, 0, 1}, 25}, 300, {}, &changes);
    require(changes.size() == 1 && changes.front().start.z < 80 && changes.front().end.z < 140,
            "a fully connected prefab merge must be anticipated on the approach road");
    bool through_lane = false;
    for (const auto& p : merge_trace)
        if (p.z >= 135 && p.z < 150 && near(p.x, 0)) through_lane = true;
    require(through_lane, "merge path must occupy the through lane before the prefab begins");
    // A short road between two prefabs is too late to prepare for the second
    // prefab's required merge. The route must select its lane before the first.
    MapGraph interchange;
    for (float x : {0.0f, 4.5f}) {
        interchange.add({40, 41, {{x, 0, 0}, {x, 0, 250}}});
        interchange.add({41, 42, {{x, 0, 250}, {x, 0, 290}}, false});
        interchange.add({42, 43, {{x, 0, 290}, {x, 0, 310}}});
    }
    interchange.add({43, 44, {{0, 0, 310}, {0, 0, 370}}, false});
    interchange.add({43, 44, {{4.5f, 0, 310}, {4.5f, 0, 350}, {0, 0, 365}, {0, 0, 370}}, false});
    interchange.add({44, 45, {{0, 0, 370}, {0, 0, 450}}});
    const NodeId interchange_route[] = {40, 41, 42, 43, 44, 45};
    build_trace(interchange, interchange_route, {{4.5f, 0, 40}, {0, 0, 1}, 25}, 400, {}, &changes);
    require(changes.size() == 1 && changes.front().end.z < 250,
            "lane selection must propagate through a junction to an earlier approach road");
    const NodeId keep_lane[] = {10, 11, 12};
    build_trace(exit, keep_lane, {{0, 0, 80}, {0, 0, 1}}, 180, forecast, &changes);
    require(changes.empty(), "rerouting to an unrestricted road cancels the planned maneuver");

    // Route interruption detection for cruise transform:
    // 1. Motorway interchange with straight-through prefab and shallow diverging off-ramp (~10 deg).
    MapGraph motorway;
    motorway.add({100, 101, {{0, 0, 0}, {0, 0, 200}}});
    motorway.add({100, 101, {{4, 0, 0}, {4, 0, 200}}});
    // Straight-through prefab at z = 200..260, plus continuation road to z = 800.
    motorway.add({101, 102, {{0, 0, 200}, {0, 0, 260}}, false});
    motorway.add({101, 102, {{4, 0, 200}, {4, 0, 260}}, false});
    motorway.add({102, 103, {{0, 0, 260}, {0, 0, 800}}});
    motorway.add({102, 103, {{4, 0, 260}, {4, 0, 800}}});
    // Shallow ~10 deg off-ramp prefab sharing entrance node 101.
    motorway.add({101, 104, {{4, 0, 200}, {4 + 10.6f, 0, 260}}, false});
    motorway.add({104, 105, {{4 + 10.6f, 0, 260}, {4 + 50.0f, 0, 480}}});

    RouteInfo info;
    const NodeId straight_interchange[] = {100, 101, 102, 103};
    build_trace(motorway, straight_interchange, {{0, 0, 100}, {0, 0, 1}, 22}, 250, {}, &changes, {}, &info);
    require(!std::isfinite(info.next_interrupt_m),
            "straight-through motorway prefab must not trigger a cruise interruption");

    // Diverging off-ramp at z=200: 100 m ahead when truck is at z=100, 200 m ahead at z=0.
    const NodeId exit_ramp[] = {100, 101, 104, 105};
    build_trace(motorway, exit_ramp, {{4, 0, 100}, {0, 0, 1}, 22}, 250, {}, &changes, {}, &info);
    require(near(info.next_interrupt_m, 100.0f),
            "shallow diverging exit ramp prefab interrupts at prefab start (100 m ahead)");
    build_trace(motorway, exit_ramp, {{4, 0, 0}, {0, 0, 1}, 22}, 250, {}, &changes, {}, &info);
    require(near(info.next_interrupt_m, 200.0f),
            "diverging exit ramp beyond 150 m lookahead reports true distance (200 m)");

    // Turning prefab (>= 15 deg) with no straighter alternative.
    MapGraph turning_prefab;
    turning_prefab.add({200, 201, {{0, 0, 0}, {0, 0, 120}}});
    turning_prefab.add({201, 202, {{0, 0, 120}, {25, 0, 170}}, false}); // ~26.5 deg turn
    turning_prefab.add({202, 203, {{25, 0, 170}, {125, 0, 370}}});
    const NodeId turn_route[] = {200, 201, 202, 203};
    build_trace(turning_prefab, turn_route, {{0, 0, 40}, {0, 0, 1}, 22}, 200, {}, &changes, {}, &info);
    require(near(info.next_interrupt_m, 80.0f),
            "turning prefab (>= 15 deg) interrupts at prefab entrance");

    // Parallel lane change on straight highway without interrupting prefab.
    MapGraph straight_shift;
    for (float x : {0.0f, 4.0f}) {
        straight_shift.add({300, 301, {{x, 0, 0}, {x, 0, 300}}});
    }
    straight_shift.add({301, 302, {{4, 0, 300}, {4, 0, 700}}});
    const NodeId shift_route[] = {300, 301, 302};
    build_trace(straight_shift, shift_route, {{0, 0, 50}, {0, 0, 1}, 22}, 250, {}, &changes, {}, &info);
    require(!changes.empty() && !std::isfinite(info.next_interrupt_m),
            "parallel highway lane change does not trigger a route interruption");

    // Approaching route termination within lookahead reports distance to route end.
    MapGraph short_end;
    short_end.add({400, 401, {{0, 0, 0}, {0, 0, 120}}});
    const NodeId end_route[] = {400, 401};
    build_trace(short_end, end_route, {{0, 0, 20}, {0, 0, 1}, 22}, 200, {}, &changes, {}, &info);
    require(near(info.next_interrupt_m, 100.0f),
            "route terminating within lookahead interrupts at route end");

    std::cout << "Route and ribbon tests passed\n";
}
