#pragma once

#include "plugin/world_lines.hpp"

namespace rto::world {
inline constexpr int drift_glow_levels = 12;
inline constexpr int center_thread_levels = 6;

enum class PieceShape {
    full = 0,
    left_wing = 1,
    right_wing = 2,
};

struct TracePiece {
    engine::PrismTransform transform;
    Band band = Band::green;
    int glow_tier = 0;
    int drift_glow_level = 0; // Positive levels select the separate amber glow model.
    PieceShape shape = PieceShape::full;
    int center_thread_level = 0; // Positive levels select the hairline center thread model.
};

// Builds the transform for one line piece between two world points with an
// optional local roll (positive tilts the right edge upward).
engine::PrismTransform piece_transform(double x0, double y0, double z0, double x1, double y1,
                                       double z1, double roll_rad);

// Selects one of the four packaged arrow-length presets for all published pieces.
void publish(std::vector<TracePiece> pieces, std::size_t length_index);
std::string take_render_stats();
}
