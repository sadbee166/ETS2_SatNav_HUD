#include "route/route.hpp"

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
    if (argc == 8) {
        struct Entry { NodeId uid; float distance, time; };
        static_assert(sizeof(Entry) == 16);
        std::ifstream input(argv[2], std::ios::binary);
        std::vector<NodeId> route;
        Entry entry{};
        while (input.read(reinterpret_cast<char*>(&entry), sizeof(entry)))
            if (entry.uid && (route.empty() || route.back() != entry.uid)) route.push_back(entry.uid);
        const auto map = MapGraph::load(argv[1]);
        const Pose pose{{std::stof(argv[3]), std::stof(argv[4]), std::stof(argv[5])},
                        {std::stof(argv[6]), 0, std::stof(argv[7])}};
        const auto path = build_trace(map, route, pose, 150);
        require(path.size() >= 2, "recorded game route must have a forward path");
        const auto pieces = ribbon_segments(path);
        require(pieces.size() >= 150, "recorded open-road route should fill the 150 m lookahead through lane transitions");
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
        return 0;
    }
    MapGraph map;
    map.add({1, 2, {{0, 0, 0}, {0, 0, 50}}});
    map.add({2, 3, {{0, 0, 50}, {10, 0, 60}, {50, 0, 60}}});
    map.add({2, 4, {{0, 0, 50}, {0, 0, 100}}});
    const NodeId turning[] = {1, 2, 3};
    const Pose truck{{1, 0, 20}, {0, 0, 1}};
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
    std::cout << "Route and ribbon tests passed\n";
}
