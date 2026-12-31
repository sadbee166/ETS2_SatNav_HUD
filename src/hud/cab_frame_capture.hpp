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

} // namespace hud
