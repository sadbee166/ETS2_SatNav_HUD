#pragma once

#include "hud/hud_types.hpp"
#include "route/route.hpp"

#include <cstdint>
#include <map>
#include <span>
#include <unordered_map>
#include <vector>

namespace hud {

// Truck-relative metres, positive right and down.
struct MapView {
    static constexpr float half_width = 100, ahead = 100, behind = 40;
    struct Segment { Vec2 a, b; };
    std::vector<Segment> roads, route;
};

struct GpuMapSegment {
    float ax = 0.0f;
    float az = 0.0f;
    float bx = 0.0f;
    float bz = 0.0f;
};
static_assert(sizeof(GpuMapSegment) == 16);

struct GpuMapCellRange {
    std::uint32_t first = 0;
    std::uint32_t count = 0;
};

// The indexed graph must remain alive and unchanged.
class Minimap {
public:
    explicit Minimap(const satnav::MapGraph& graph);
    MapView project(const satnav::Pose& truck, std::span<const satnav::Point> route) const;

    // Flat GPU-ready road segment array grouped by 256 m midpoint cell.
    std::span<const GpuMapSegment> gpu_segments() const { return gpu_segments_; }

    // Appends the cell ranges overlapping the visible minimap window around (truck_x, truck_z).
    void visible_ranges(float truck_x, float truck_z, std::vector<GpuMapCellRange>& out) const;

private:
    std::map<std::pair<int, int>, std::vector<const satnav::Lane*>> cells_;
    std::vector<GpuMapSegment> gpu_segments_;
    std::unordered_map<std::uint64_t, GpuMapCellRange> cell_ranges_;
};

} // namespace hud
