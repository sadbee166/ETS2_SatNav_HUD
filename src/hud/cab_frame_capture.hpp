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

// The main-view G-buffer, lighting and composition use the same depth texture.
// A full-screen composition draw must finish before a forward draw can claim it.
class WorldPassGate {
public:
    void observe_depth(const void* depth) {
        if (!claimed_ && depth && depth != depth_) {
            depth_ = depth;
            lighting_ = false;
            color_ = nullptr;
            composed_ = false;
        }
    }
    void observe_lighting(const void* depth) {
        if (!claimed_ && depth_ && depth == depth_) lighting_ = true;
    }
    void observe_composition(const void* color, const void* depth) {
        if (!claimed_ && lighting_ && depth == depth_ && color_ != color) {
            color_ = color;
            composed_ = false;
        }
    }
    bool has_depth() const { return depth_ && !claimed_; }
    bool matches_depth(const void* depth) const { return has_depth() && depth_ == depth; }
    bool matches_composition(const void* color, const void* depth) const {
        return matches_depth(depth) && color_ && color == color_;
    }
    bool observe_composition_draw(const void* color, const void* depth, bool fullscreen) {
        if (!composed_ && fullscreen && matches_composition(color, depth)) {
            composed_ = true;
            return true;
        }
        return false;
    }
    bool claim(const void* color, const void* depth, bool world_viewport) {
        if (!composed_ || !world_viewport || !matches_composition(color, depth)) return false;
        claimed_ = true;
        return true;
    }
    bool claimed() const { return claimed_; }
    void reset() { *this = {}; }
private:
    const void* depth_ = nullptr;
    const void* color_ = nullptr;
    bool lighting_ = false;
    bool composed_ = false;
    bool claimed_ = false;
};

} // namespace hud
