#include "hud/cab_frame_capture.hpp"

#include <algorithm>
#include <cmath>

namespace hud {
namespace {

float dot3(const float* a, const float* b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// The cab pixel shader can be paired with an existing vertex shader whose
// CreateVertexShader call predates plugin installation. Confirm the matrix
// layout against the rigid view and perspective clip transforms it requires.
bool cab_matrix_layout(std::span<const float> matrices) {
    const float* view = matrices.data();
    const float* clip = view + 16;
    const auto close = [](float a, float b) { return std::abs(a - b) < 0.01f; };
    for (unsigned row = 0; row < 3; ++row) {
        if (!close(dot3(view + row * 4, view + row * 4), 1.0f)) return false;
        for (unsigned other = row + 1; other < 3; ++other)
            if (!close(dot3(view + row * 4, view + other * 4), 0.0f)) return false;
    }
    for (unsigned col = 0; col < 4; ++col) {
        if (!close(view[12 + col], col == 3 ? 1.0f : 0.0f) ||
            !close(clip[12 + col], -view[8 + col])) return false;
    }
    return dot3(clip, view) > 0.0f && dot3(clip + 4, view + 4) > 0.0f &&
        close(dot3(clip, view + 4), 0.0f) && close(dot3(clip + 4, view), 0.0f);
}

} // namespace

void CabTransform::match_projection_center(float x, float y) {
    const float* view_z = model_to_view.data() + 8;
    const float inv_length_squared = 1.0f / dot3(view_z, view_z);
    const float dx = x - dot3(model_to_clip.data(), view_z) * inv_length_squared;
    const float dy = y - dot3(model_to_clip.data() + 4, view_z) * inv_length_squared;
    for (unsigned col = 0; col < 4; ++col) {
        model_to_clip[col] += dx * view_z[col];
        model_to_clip[4 + col] += dy * view_z[col];
    }
}

void CabFrameCapture::observe_cab(std::span<const float> matrices, std::span<const float> material) {
    if (cab_ || matrices.size() < 32 || material.size() < 13 || material[12] != 1.0f ||
        !cab_matrix_layout(matrices)) return;
    cab_.emplace();
    std::copy_n(matrices.begin(), 16, cab_->model_to_view.begin());
    std::copy_n(matrices.begin() + 16, 16, cab_->model_to_clip.begin());
}

void CabFrameCapture::observe_taa(float x, float y) {
    jitter_x_ = x;
    jitter_y_ = y;
}

std::optional<CabTransform> CabFrameCapture::take() {
    auto result = cab_;
    if (result) {
        auto& clip = result->model_to_clip;
        for (unsigned i = 0; i < 4; ++i) {
            clip[i] -= 2.0f * jitter_x_ * clip[12 + i];
            clip[4 + i] += 2.0f * jitter_y_ * clip[12 + i];
        }
    }
    *this = {};
    return result;
}

} // namespace hud
