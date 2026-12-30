#pragma once

#include "plugin/world_lines.hpp"

namespace rto::world {
inline constexpr int drift_glow_levels = 12;

struct TracePiece {
    engine::PrismTransform transform;
    Band band = Band::green;
    int glow_tier = 0;
    int drift_glow_level = 0; // Positive levels select the separate amber glow model.
};

// Selects one of the four packaged arrow-length presets for all published pieces.
void publish(std::vector<TracePiece> pieces, std::size_t length_index);
}
