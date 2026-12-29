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

CameraSnapshot decode_camera_props(const RawCameraProps& raw);

// Builds the 4 corners (TL, TR, BR, BL) of the windscreen HUD quad in camera
// sector-local world coordinates, then projects them through View * Projection.
ProjectedQuad project_windscreen_quad(const TelemetrySnapshot& telemetry,
                                      const CameraSnapshot& camera,
                                      const WindscreenMount& mount);

} // namespace hud
