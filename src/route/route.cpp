#include "route/route.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace satnav {
namespace {

Point operator+(Point a, Point b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Point operator*(Point p, float s) { return {p.x * s, p.y * s, p.z * s}; }
float dot(Point a, Point b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float length(Point p) { return std::sqrt(dot(p, p)); }
float distance(Point a, Point b) { return length(a - b); }

struct Match {
    const Lane* lane = nullptr;
    std::size_t segment = 0;
    std::size_t next_node = 0;
    Point position{};
    float score = std::numeric_limits<float>::infinity();
};

float distance_to_path(Point position, std::span<const Point> path) {
    float result = std::numeric_limits<float>::infinity();
    for (std::size_t i = 1; i < path.size(); ++i) {
        const auto line = path[i] - path[i - 1];
        const float squared = dot(line, line);
        if (squared < 0.0001f) continue;
        const float t = std::clamp(dot(position - path[i - 1], line) / squared, 0.0f, 1.0f);
        result = std::min(result, distance(position, path[i - 1] + line * t));
    }
    return result;
}

void match_lane(Match& best, const Lane& lane, std::size_t next_node, Pose truck,
                std::span<const Point> previous) {
    for (std::size_t i = 1; i < lane.points.size(); ++i) {
        const Point a = lane.points[i - 1];
        const Point line = lane.points[i] - a;
        const float squared = dot(line, line);
        if (squared < 0.0001f) continue;
        const float heading = dot(line, truck.forward) / std::sqrt(squared);
        if (heading < 0.2f) continue;
        const float t = std::clamp(dot(truck.position - a, line) / squared, 0.0f, 1.0f);
        const Point position = a + line * t;
        const float separation = distance(position, truck.position);
        if (separation > 15.0f || std::abs(position.y - truck.position.y) > 4.0f) continue;
        float score = separation + 3.0f * (1.0f - heading);
        // Hold the current lane through minor steering corrections. A real
        // lane change wins once it brings the truck closer to the new lane.
        if (distance_to_path(position, previous) < 1.5f) score -= 1.3f;
        if (score < best.score) best = {&lane, i, next_node, position, score};
    }
}

// Junction lanes are directed. Follow the connected entrance closest to the
// chosen lane's exit, and stop at a genuine gap in the navigable geometry.
const Lane* next_lane(const MapGraph& map, NodeId from, NodeId to, Point previous) {
    const Lane* best = nullptr;
    float best_distance = 6.0f;
    for (const auto& lane : map.outgoing(from)) {
        if (lane.to != to) continue;
        const float gap = distance(previous, lane.points.front());
        if (gap < best_distance) {
            best = &lane;
            best_distance = gap;
        }
    }
    return best;
}

bool append_point(std::vector<Point>& path, Point point, float& remaining) {
    const Point last = path.back();
    const float gap = distance(last, point);
    if (gap < 0.001f) return remaining > 0;
    if (gap >= remaining) {
        path.push_back(last + (point - last) * (remaining / gap));
        remaining = 0;
        return false;
    }
    path.push_back(point);
    remaining -= gap;
    return true;
}

Point sample(std::span<const Point> path, float distance_along) {
    for (std::size_t i = 1; i < path.size(); ++i) {
        const float gap = distance(path[i - 1], path[i]);
        if (gap > 0.001f && distance_along <= gap)
            return path[i - 1] + (path[i] - path[i - 1]) * (distance_along / gap);
        distance_along -= gap;
    }
    return path.back();
}

template<class T> T read(std::istream& stream) {
    T value{};
    if (!stream.read(reinterpret_cast<char*>(&value), sizeof(value)))
        throw std::runtime_error("Incomplete navigation cache");
    return value;
}

} // namespace

void MapGraph::add(Lane lane) {
    if (lane.points.size() < 2 || lane.from == lane.to) return;
    auto& sources = predecessors_[lane.to];
    if (std::find(sources.begin(), sources.end(), lane.from) == sources.end())
        sources.push_back(lane.from);
    lanes_[lane.from].push_back(std::move(lane));
    ++lane_count_;
}

const std::vector<Lane>& MapGraph::outgoing(NodeId from) const {
    static const std::vector<Lane> empty;
    const auto it = lanes_.find(from);
    return it == lanes_.end() ? empty : it->second;
}

const std::vector<NodeId>& MapGraph::predecessors(NodeId to) const {
    static const std::vector<NodeId> empty;
    const auto it = predecessors_.find(to);
    return it == predecessors_.end() ? empty : it->second;
}

MapGraph MapGraph::load(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    char magic[8]{};
    input.read(magic, sizeof(magic));
    if (!input || std::string_view(magic, sizeof(magic)) != "ETS2NAV1")
        throw std::runtime_error("Navigation cache missing or incompatible; run MapPrep");
    const auto count = read<std::uint32_t>(input);
    MapGraph map;
    for (std::uint32_t i = 0; i < count; ++i) {
        Lane lane;
        lane.from = read<NodeId>(input);
        lane.to = read<NodeId>(input);
        const auto size = read<std::uint32_t>(input);
        lane.points.reserve(size);
        for (std::uint32_t j = 0; j < size; ++j)
            lane.points.push_back({read<float>(input), read<float>(input), read<float>(input)});
        map.add(std::move(lane));
    }
    return map;
}

std::vector<Point> build_trace(const MapGraph& map, std::span<const NodeId> route,
                               Pose truck, float lookahead, std::span<const Point> previous) {
    if (route.empty() || lookahead <= 0) return {};
    Match best;
    for (std::size_t i = 1; i < route.size(); ++i) {
        for (const auto& lane : map.outgoing(route[i - 1])) {
            if (lane.to == route[i]) match_lane(best, lane, i, truck, previous);
        }
    }
    // The game can begin its route at the first node ahead of the truck.
    if (!best.lane) {
        for (NodeId from : map.predecessors(route.front())) {
            for (const auto& lane : map.outgoing(from)) {
                if (lane.to == route.front()) match_lane(best, lane, 0, truck, previous);
            }
        }
    }
    if (!best.lane) return {};

    std::vector<Point> path{best.position};
    for (std::size_t i = best.segment; i < best.lane->points.size(); ++i)
        if (!append_point(path, best.lane->points[i], lookahead)) return path;

    for (std::size_t i = best.next_node + 1; i < route.size(); ++i) {
        const Lane* lane = next_lane(map, route[i - 1], route[i], path.back());
        if (!lane) break;
        for (Point point : lane->points)
            if (!append_point(path, point, lookahead)) return path;
    }
    return path;
}

std::vector<Segment> ribbon_segments(std::span<const Point> path) {
    if (path.size() < 2) return {};
    float total = 0;
    for (std::size_t i = 1; i < path.size(); ++i) total += distance(path[i - 1], path[i]);
    if (total < 0.5f) return {};
    std::vector<Segment> segments;
    for (float offset = 0; offset < total; offset += 0.9f) {
        const float start = std::min(offset, std::max(0.0f, total - 1.0f));
        segments.push_back({sample(path, start), sample(path, std::min(start + 1.0f, total))});
        if (start + 1.0f >= total) break;
    }
    return segments;
}

} // namespace satnav
