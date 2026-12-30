#include "hud/minimap.hpp"

#include <algorithm>
#include <cmath>

namespace hud {
namespace {

int cell(float m) { return static_cast<int>(std::floor(m / 256.0f)); }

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
    for (const auto& [node, lanes] : graph.lanes_by_node()) {
        for (const auto& lane : lanes) {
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
