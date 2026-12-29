#include "hud/windscreen_math.hpp"

#include <cmath>

namespace hud {

namespace {

constexpr float kSectorSize = 512.0f;
constexpr float kMinClipW = 0.05f;

Vec3 vec_add(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 vec_sub(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

} // namespace

Quat normalize_quat(Quat q) {
    const float len = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (len < 1e-6f) return {1.0f, 0.0f, 0.0f, 0.0f};
    const float inv = 1.0f / len;
    return {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

Quat conjugate_quat(Quat q) {
    return {q.w, -q.x, -q.y, -q.z};
}

Quat mul_quat(Quat a, Quat b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

Quat quat_from_euler_yxz(float yaw_rad, float pitch_rad, float roll_rad) {
    const float cy = std::cos(yaw_rad * 0.5f);
    const float sy = std::sin(yaw_rad * 0.5f);
    const float cp = std::cos(pitch_rad * 0.5f);
    const float sp = std::sin(pitch_rad * 0.5f);
    const float cr = std::cos(roll_rad * 0.5f);
    const float sr = std::sin(roll_rad * 0.5f);

    const Quat qy{cy, 0.0f, sy, 0.0f};
    const Quat qp{cp, sp, 0.0f, 0.0f};
    const Quat qr{cr, 0.0f, 0.0f, sr};
    return normalize_quat(mul_quat(mul_quat(qy, qp), qr));
}

Vec3 rotate_vec(Quat q, Vec3 v) {
    // v' = q * (0, v) * q^-1
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t{
        2.0f * (u.y * v.z - u.z * v.y),
        2.0f * (u.z * v.x - u.x * v.z),
        2.0f * (u.x * v.y - u.y * v.x)
    };
    return {
        v.x + q.w * t.x + (u.y * t.z - u.z * t.y),
        v.y + q.w * t.y + (u.z * t.x - u.x * t.z),
        v.z + q.w * t.z + (u.x * t.y - u.y * t.x)
    };
}

Mat4 mat4_mul(const Mat4& a, const Mat4& b) {
    Mat4 r{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += a.m[k * 4 + row] * b.m[col * 4 + k];
            }
            r.m[col * 4 + row] = sum;
        }
    }
    return r;
}

Vec4 mat4_mul_vec(const Mat4& m, Vec4 v) {
    return {
        m.m[0] * v.x + m.m[4] * v.y + m.m[8]  * v.z + m.m[12] * v.w,
        m.m[1] * v.x + m.m[5] * v.y + m.m[9]  * v.z + m.m[13] * v.w,
        m.m[2] * v.x + m.m[6] * v.y + m.m[10] * v.z + m.m[14] * v.w,
        m.m[3] * v.x + m.m[7] * v.y + m.m[11] * v.z + m.m[15] * v.w
    };
}

Mat4 make_perspective_rh_zo(float fov_y_rad, float aspect, float near_z, float far_z) {
    const float f = 1.0f / std::tan(fov_y_rad * 0.5f);
    Mat4 p{};
    p.m.fill(0.0f);
    p.m[0] = f / aspect;
    p.m[5] = f;
    p.m[10] = far_z / (near_z - far_z);
    p.m[11] = -1.0f;
    p.m[14] = (far_z * near_z) / (near_z - far_z);
    return p;
}

Mat4 make_view_matrix(Vec3 camera_pos, Quat camera_rot) {
    const Quat q = normalize_quat(camera_rot);
    const Vec3 right = rotate_vec(q, {1.0f, 0.0f, 0.0f});
    const Vec3 up    = rotate_vec(q, {0.0f, 1.0f, 0.0f});
    const Vec3 back  = rotate_vec(q, {0.0f, 0.0f, 1.0f});

    Mat4 v{};
    // Row 0 = right, Row 1 = up, Row 2 = back (inverse of orthonormal rotation)
    v.m[0] = right.x; v.m[4] = right.y; v.m[8]  = right.z;
    v.m[1] = up.x;    v.m[5] = up.y;    v.m[9]  = up.z;
    v.m[2] = back.x;  v.m[6] = back.y;  v.m[10] = back.z;
    v.m[3] = 0.0f;    v.m[7] = 0.0f;    v.m[11] = 0.0f;

    v.m[12] = -(right.x * camera_pos.x + right.y * camera_pos.y + right.z * camera_pos.z);
    v.m[13] = -(up.x    * camera_pos.x + up.y    * camera_pos.y + up.z    * camera_pos.z);
    v.m[14] = -(back.x  * camera_pos.x + back.y  * camera_pos.y + back.z  * camera_pos.z);
    v.m[15] = 1.0f;
    return v;
}

CameraSnapshot decode_camera_props(const RawCameraProps& raw) {
    CameraSnapshot cam{};
    if (std::fabs(raw.projection[0]) < 1e-4f || std::fabs(raw.projection[5]) < 1e-4f) {
        return cam;
    }
    cam.valid = true;
    cam.fov_deg = raw.fov;
    cam.position = {raw.cam_x, raw.cam_y, raw.cam_z};
    cam.sector_x = raw.cx;
    cam.sector_z = raw.cy;
    cam.rotation = normalize_quat({raw.cam_qw, raw.cam_qx, raw.cam_qy, raw.cam_qz});
    // ETS2LACameraProps stores projection in row-major order (row * 4 + col);
    // transpose into our column-major Mat4 (col * 4 + row).
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            cam.projection.m[col * 4 + row] = raw.projection[row * 4 + col];
        }
    }
    cam.truck_position = {raw.truck_x, raw.truck_y, raw.truck_z};
    cam.truck_rotation = normalize_quat({raw.truck_qw, raw.truck_qx, raw.truck_qy, raw.truck_qz});
    return cam;
}

ProjectedQuad project_windscreen_quad(const TelemetrySnapshot& telemetry,
                                      const CameraSnapshot& camera,
                                      const WindscreenMount& mount) {
    ProjectedQuad out{};
    if (!camera.valid) return out;

    // Anchor quad in cabin-local space relative to default driver head position,
    // then apply live cabin suspension offset and rotation into truck space.
    const Quat cabin_rot = quat_from_euler_yxz(telemetry.cabin_yaw_rad,
                                               telemetry.cabin_pitch_rad,
                                               telemetry.cabin_roll_rad);
    const Quat mount_rot = quat_from_euler_yxz(mount.yaw_rad, mount.pitch_rake_rad, 0.0f);
    const Quat truck_rot = normalize_quat(camera.truck_rotation);

    const Vec3 cabin_anchor = vec_add(telemetry.head_position, mount.head_relative_offset);
    // Cabin and head positions are relative to the SCS vehicle origin. The
    // ETS2LA truck position uses a different origin in the game renderer.
    const Vec3 truck_origin_in_sector{
        telemetry.truck_world_position.x - static_cast<float>(camera.sector_x) * kSectorSize,
        telemetry.truck_world_position.y,
        telemetry.truck_world_position.z - static_cast<float>(camera.sector_z) * kSectorSize
    };

    const float hw = mount.width_m * 0.5f;
    const float hh = mount.height_m * 0.5f;
    const std::array<Vec3, 4> local_corners{{
        {-hw,  hh, 0.0f}, // TL
        { hw,  hh, 0.0f}, // TR
        { hw, -hh, 0.0f}, // BR
        {-hw, -hh, 0.0f}  // BL
    }};

    const Mat4 view = make_view_matrix(camera.position, camera.rotation);
    const Mat4 vp = mat4_mul(camera.projection, view);

    bool all_in_front = true;
    for (std::size_t i = 0; i < 4; ++i) {
        const Vec3 in_cabin = vec_add(cabin_anchor, rotate_vec(mount_rot, local_corners[i]));
        const Vec3 in_truck = vec_add(vec_add(telemetry.cabin_position, telemetry.cabin_offset),
                                      rotate_vec(cabin_rot, in_cabin));
        const Vec3 world = vec_add(truck_origin_in_sector, rotate_vec(truck_rot, in_truck));
        out.world_vertices[i] = world;

        const Vec4 clip = mat4_mul_vec(vp, {world.x, world.y, world.z, 1.0f});
        out.clip_vertices[i] = clip;
        if (clip.w <= kMinClipW) {
            all_in_front = false;
        }
    }

    if (!all_in_front) {
        out.visible = false;
        return out;
    }

    // Reject if completely outside NDC [-1.25, 1.25] frustum bounds.
    float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f;
    for (const auto& c : out.clip_vertices) {
        const float nx = c.x / c.w;
        const float ny = c.y / c.w;
        if (nx < min_x) min_x = nx;
        if (nx > max_x) max_x = nx;
        if (ny < min_y) min_y = ny;
        if (ny > max_y) max_y = ny;
    }
    out.visible = !(max_x < -1.25f || min_x > 1.25f || max_y < -1.25f || min_y > 1.25f);
    return out;
}

} // namespace hud
