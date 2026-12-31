#include "hud/minimap.hpp"

#include <algorithm>
#include <cmath>

namespace hud {
namespace {

int cell(float m) { return static_cast<int>(std::floor(m / 256.0f)); }

std::uint64_t pack_cell(int x, int z) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) |
           static_cast<std::uint32_t>(z);
}

// Clip the parametric segment to the visible interval on both axes.
void append(std::vector<MapView::Segment>& lines, Vec2 a, Vec2 b) {
    float start = 0, end = 1;
    auto clip = [&](float origin, float delta, float lo, float hi) {
        if (delta == 0) return origin >= lo && origin <= hi;
        if (delta < 0) std::swap(lo, hi);
        start = std::max(start, (lo - origin) / delta);
        end = std::min(end, (hi - origin) / delta);
        return start < end;
    };
    const float dx = b.x - a.x, dy = b.y - a.y;
    if (clip(a.x, dx, -MapView::half_width, MapView::half_width) &&
        clip(a.y, dy, -MapView::ahead, MapView::behind))
        lines.push_back({{a.x + dx * start, a.y + dy * start},
                         {a.x + dx * end, a.y + dy * end}});
}

} // namespace

Minimap::Minimap(const satnav::MapGraph& graph) {
    std::unordered_map<std::uint64_t, std::vector<GpuMapSegment>> buckets;
    std::size_t total_segments = 0;

    for (const auto& [node, lanes] : graph.lanes_by_node()) {
        for (const auto& lane : lanes) {
            if (lane.points.empty()) continue;
            auto lo = lane.points.front(), hi = lo;
            for (auto p : lane.points) {
                lo.x = std::min(lo.x, p.x);
                lo.z = std::min(lo.z, p.z);
                hi.x = std::max(hi.x, p.x);
                hi.z = std::max(hi.z, p.z);
            }
            for (int x = cell(lo.x); x <= cell(hi.x); ++x)
                for (int z = cell(lo.z); z <= cell(hi.z); ++z)
                    cells_[{x, z}].push_back(&lane);

            for (std::size_t i = 1; i < lane.points.size(); ++i) {
                const auto& a = lane.points[i - 1];
                const auto& b = lane.points[i];
                const std::uint64_t key = pack_cell(cell((a.x + b.x) * 0.5f), cell((a.z + b.z) * 0.5f));
                buckets[key].push_back({a.x, a.z, b.x, b.z});
                ++total_segments;
            }
        }
    }

    gpu_segments_.reserve(total_segments);
    cell_ranges_.reserve(buckets.size());
    for (auto& [key, segs] : buckets) {
        const auto first = static_cast<std::uint32_t>(gpu_segments_.size());
        const auto count = static_cast<std::uint32_t>(segs.size());
        gpu_segments_.insert(gpu_segments_.end(), segs.begin(), segs.end());
        cell_ranges_.emplace(key, GpuMapCellRange{first, count});
    }
}

void Minimap::visible_ranges(float truck_x, float truck_z, std::vector<GpuMapCellRange>& out) const {
    out.clear();
    const float radius = std::hypot(MapView::half_width, MapView::ahead);
    const int min_x = cell(truck_x - radius) - 1;
    const int max_x = cell(truck_x + radius) + 1;
    const int min_z = cell(truck_z - radius) - 1;
    const int max_z = cell(truck_z + radius) + 1;
    for (int x = min_x; x <= max_x; ++x) {
        for (int z = min_z; z <= max_z; ++z) {
            if (const auto it = cell_ranges_.find(pack_cell(x, z)); it != cell_ranges_.end()) {
                out.push_back(it->second);
            }
        }
    }
}

MapView Minimap::project(const satnav::Pose& truck, std::span<const satnav::Point> route) const {
    const auto pos = truck.position, f = truck.forward;
    const float radius = std::hypot(MapView::half_width, MapView::ahead);
    std::vector<const satnav::Lane*> nearby;
    for (int x = cell(pos.x - radius); x <= cell(pos.x + radius); ++x) {
        for (int z = cell(pos.z - radius); z <= cell(pos.z + radius); ++z) {
            const auto it = cells_.find({x, z});
            if (it != cells_.end())
                nearby.insert(nearby.end(), it->second.begin(), it->second.end());
        }
    }
    std::sort(nearby.begin(), nearby.end(), std::less<>{});
    const auto last = std::unique(nearby.begin(), nearby.end());
    auto local = [&](satnav::Point p) {
        const float x = p.x - pos.x, z = p.z - pos.z;
        return Vec2{-f.z * x + f.x * z, -f.x * x - f.z * z};
    };
    auto trace = [&](auto& lines, std::span<const satnav::Point> points) {
        for (size_t i = 1; i < points.size(); ++i)
            append(lines, local(points[i - 1]), local(points[i]));
    };
    MapView view;
    for (auto it = nearby.begin(); it != last; ++it) trace(view.roads, (*it)->points);
    trace(view.route, route);
    return view;
}

} // namespace hud
