#pragma once

#include <array>
#include <optional>
#include <span>

namespace hud {

struct CabTransform {
    std::array<float, 16> model_to_view{};
    std::array<float, 16> model_to_clip{};

    // Match the unjittered camera projection's horizontal/vertical center,
    // preserving the cab draw's view transform and projection scale.
    void match_projection_center(float x, float y);
};

// Collects the main cab draw and native TAA's normalized jitter within one frame.
class CabFrameCapture {
public:
    void observe_cab(std::span<const float> matrices, std::span<const float> material);
    void observe_taa(float x, float y);
    std::optional<CabTransform> take();
    bool has_cab() const { return cab_.has_value(); }

private:
    std::optional<CabTransform> cab_;
    float jitter_x_ = 0.0f;
    float jitter_y_ = 0.0f;
};

// The main-view AO depth pass, lighting composition and forward draw must share
// the captured depth target. A frame can claim its world injection only once.
class WorldPassGate {
public:
    void observe_depth(const void* depth) {
        if (!claimed_ && depth && depth != depth_) {
            depth_ = depth;
            color_ = nullptr;
        }
    }
    void observe_composition(const void* color, const void* depth) {
        if (!claimed_ && depth_ && depth == depth_) color_ = color;
    }
    bool has_depth() const { return depth_ && !claimed_; }
    bool has_composition() const { return has_depth() && color_; }
    bool claim(const void* color, const void* depth, bool world_viewport) {
        if (!has_composition() || !world_viewport || color != color_ || depth != depth_) return false;
        claimed_ = true;
        return true;
    }
    void reset() { *this = {}; }
private:
    const void* depth_ = nullptr;
    const void* color_ = nullptr;
    bool claimed_ = false;
};

} // namespace hud
