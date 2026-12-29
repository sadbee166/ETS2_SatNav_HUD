#pragma once

#include "plugin/world_lines.hpp"

namespace rto::world {
// Selects one of the four packaged arrow-length presets for all published pieces.
void publish(std::vector<Piece> pieces, std::size_t length_index);
}
