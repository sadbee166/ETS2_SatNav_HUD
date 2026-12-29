#pragma once

#include <cstdint>
#include <filesystem>
#include <span>
#include <unordered_map>
#include <vector>

namespace satnav {

using NodeId = std::uint64_t;

struct Point {
    float x, y, z;
};

struct Pose {
    Point position;
    Point forward;
};

struct Lane {
    NodeId from, to;
    std::vector<Point> points;
};

class MapGraph {
public:
    static MapGraph load(const std::filesystem::path& path);
    void add(Lane lane);
    const std::vector<Lane>& outgoing(NodeId from) const;
    const std::vector<NodeId>& predecessors(NodeId to) const;
    std::size_t lane_count() const { return lane_count_; }

private:
    std::unordered_map<NodeId, std::vector<Lane>> lanes_;
    std::unordered_map<NodeId, std::vector<NodeId>> predecessors_;
    std::size_t lane_count_ = 0;
};

// Reconstruct the forward, ordered portion of the SatNav route in world meters.
std::vector<Point> build_trace(const MapGraph& map, std::span<const NodeId> route,
                               Pose truck, float lookahead, std::span<const Point> previous = {});

struct Segment { Point start, end; };

// The model is one meter long. Positions and tangents follow the route geometry.
std::vector<Segment> ribbon_segments(std::span<const Point> path);

} // namespace satnav
