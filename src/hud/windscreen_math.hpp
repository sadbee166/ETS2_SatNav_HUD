#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "hud/hud_types.hpp"

namespace hud {

// Raw binary layout of Local\ETS2LACameraProps (128 bytes).
#pragma pack(push, 1)
struct RawCameraProps {
    float fov;
    float cam_x, cam_y, cam_z;
    std::int16_t cx, cy;
    float cam_qw, cam_qx, cam_qy, cam_qz;
    float projection[16];
    float truck_x, truck_y, truck_z;
    float truck_qw, truck_qx, truck_qy, truck_qz;
};
#pragma pack(pop)
static_assert(sizeof(RawCameraProps) == 128);

struct ProjectedQuad {
    bool visible = false;
    // Ordered TL, TR, BR, BL in NDC (-1..+1, +Y up) with clip-space W > 0.
    std::array<Vec4, 4> clip_vertices{};
    std::array<Vec3, 4> world_vertices{};
};

Quat normalize_quat(Quat q);
Quat conjugate_quat(Quat q);
Quat mul_quat(Quat a, Quat b);
Quat quat_from_euler_yxz(float yaw_rad, float pitch_rad, float roll_rad);
Vec3 rotate_vec(Quat q, Vec3 v);

Mat4 mat4_mul(const Mat4& a, const Mat4& b);
Vec4 mat4_mul_vec(const Mat4& m, Vec4 v);
Mat4 make_perspective_rh_zo(float fov_y_rad, float aspect, float near_z, float far_z);
Mat4 make_view_matrix(Vec3 camera_pos, Quat camera_rot);

// Computes the 3D cab-space mount for the hinged side-wing media panel,
// anchored to the left or right edge of `main_mount` and angled inward
// toward the driver's seat.
WindscreenMount compute_media_wing_mount(const WindscreenMount& main_mount,
                                         const MediaPanelConfig& media_cfg,
                                         float hud_scale);

CameraSnapshot decode_camera_props(const RawCameraProps& raw);

// Retains the alignment between the SCS vehicle origin and the truck pose
// synchronized to the camera frame for each configured truck.
class WindscreenProjector {
public:
    ProjectedQuad project(const TelemetrySnapshot& telemetry,
                          const CameraSnapshot& camera,
                          const WindscreenMount& mount);

    // Projects directly in GPU cabin-model space using ETS2's captured
    // row-major model->view and unjittered model->clip matrices.
    ProjectedQuad project_cab(const TelemetrySnapshot& telemetry,
                              const float cab_view[16],
                              const float cab_clip[16],
                              const WindscreenMount& mount);

private:
    Vec3 truck_origin_offset_{};
    Vec3 cab_eye_anchor_{};
    std::uint32_t config_revision_ = 0;
    bool aligned_ = false;
    bool aligned_at_rest_ = false;
    bool cab_eye_aligned_ = false;
    bool cab_eye_forward_aligned_ = false;
};

} // namespace hud
