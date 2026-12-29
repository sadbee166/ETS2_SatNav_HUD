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

enum class SegmentBand {
    blue,
    green,
    yellow,
    red,
};

struct Segment {
    Point start, end;
    SegmentBand band = SegmentBand::blue;
};

// Spatially smooths raw map polylines, damps frame-to-frame placement jitter,
// and maintains a world-anchored phase so arrows stay stationary on the road.
class RibbonSmoother {
public:
    void reset();
    std::vector<Point> update(std::span<const Point> raw_path, float dt_seconds);
    float phase() const { return phase_; }

private:
    std::vector<Point> smoothed_;
    float phase_ = 0.0f;
};

// The model is one meter long. Positions, tangents, and curvature bands follow
// the route geometry with non-overlapping 1.0 m spacing.
std::vector<Segment> ribbon_segments(std::span<const Point> path, float phase = 0.0f);

} // namespace satnav
