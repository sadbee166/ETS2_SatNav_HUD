#pragma once

#include "hud/hud_types.hpp"
#include "route/route.hpp"

#include <map>

namespace hud {

// Truck-relative metres, positive right and down.
struct MapView {
    static constexpr float half_width = 100, ahead = 100, behind = 40;
    struct Segment { Vec2 a, b; };
    std::vector<Segment> roads, route;
};

// The indexed graph must remain alive and unchanged.
class Minimap {
public:
    explicit Minimap(const satnav::MapGraph& graph);
    MapView project(const satnav::Pose& truck, std::span<const satnav::Point> route) const;

private:
    std::map<std::pair<int, int>, std::vector<const satnav::Lane*>> cells_;
};

} // namespace hud
