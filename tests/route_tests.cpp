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
    require(segments.size() >= 5, "ribbon samples true 3D length");
    require(near(segments[0].end.y, 0.6f) && near(segments[0].end.z, 0.8f), "segment tangents preserve grade");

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
