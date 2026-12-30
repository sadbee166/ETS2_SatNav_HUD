#pragma once

#include "plugin/world_lines.hpp"

namespace rto::world {
struct TracePiece {
    engine::PrismTransform transform;
    Band band = Band::green;
    int glow_tier = 0;
};

// Selects one of the four packaged arrow-length presets for all published pieces.
void publish(std::vector<TracePiece> pieces, std::size_t length_index);
}
