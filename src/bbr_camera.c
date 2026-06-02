#include "bbr_camera.h"

#include <math.h>

void bbr_camera_basis_from_yaw_pitch(f32 yaw, f32 pitch, BBR_CameraBasis *basis) {
    const f32 cam_cy = cosf(yaw);
    const f32 cam_sy = sinf(yaw);
    const f32 cam_cp = cosf(pitch);
    const f32 cam_sp = sinf(pitch);
    basis->fwd_x = cam_sy * cam_cp;
    basis->fwd_y = cam_sp;
    basis->fwd_z = cam_cy * cam_cp;
    basis->right_x = cam_cy;
    basis->right_z = -cam_sy;
    basis->up_x = -cam_sp * cam_sy;
    basis->up_y = cam_cp;
    basis->up_z = -cam_sp * cam_cy;
}

void bbr_world_to_camera(const BBR_CameraBasis *basis,
                         f32 cam_x,
                         f32 cam_y,
                         f32 cam_z,
                         f32 world_x,
                         f32 world_y,
                         f32 world_z,
                         f32 *out_cam_x,
                         f32 *out_cam_y,
                         f32 *out_cam_z) {
    const f32 rel_x = world_x - cam_x;
    const f32 rel_y = world_y - cam_y;
    const f32 rel_z = world_z - cam_z;
    *out_cam_x = rel_x * basis->right_x + rel_z * basis->right_z;
    *out_cam_y = rel_x * basis->up_x + rel_y * basis->up_y + rel_z * basis->up_z;
    *out_cam_z = rel_x * basis->fwd_x + rel_y * basis->fwd_y + rel_z * basis->fwd_z;
}

void bbr_camera_to_world(const BBR_CameraBasis *basis,
                         f32 cam_x,
                         f32 cam_y,
                         f32 cam_z,
                         f32 cam_space_x,
                         f32 cam_space_y,
                         f32 cam_space_z,
                         BBR_Vec3 *out_world) {
    const f32 rel_x = cam_space_x * basis->right_x + cam_space_y * basis->up_x + cam_space_z * basis->fwd_x;
    const f32 rel_y = cam_space_y * basis->up_y + cam_space_z * basis->fwd_y;
    const f32 rel_z = cam_space_x * basis->right_z + cam_space_y * basis->up_z + cam_space_z * basis->fwd_z;
    out_world->x = cam_x + rel_x;
    out_world->y = cam_y + rel_y;
    out_world->z = cam_z + rel_z;
}

void bbr_perspective_frustum_from_viewport(s32 width,
                                           s32 height,
                                           f32 focal_length,
                                           f32 near_plane,
                                           f32 far_plane,
                                           BBR_PerspectiveFrustum *out) {
    out->near_plane = near_plane;
    out->far_plane = far_plane;
    out->tan_half_x = ((f32)width * 0.5f) / focal_length;
    out->tan_half_y = ((f32)height * 0.5f) / focal_length;
    out->x_plane_scale = sqrtf(1.0f + out->tan_half_x * out->tan_half_x);
    out->y_plane_scale = sqrtf(1.0f + out->tan_half_y * out->tan_half_y);
}

bool bbr_sphere_intersects_perspective_frustum(f32 cam_x,
                                               f32 cam_y,
                                               f32 cam_z,
                                               f32 radius,
                                               const BBR_PerspectiveFrustum *frustum) {
    if (cam_z + radius < frustum->near_plane) {
        return false;
    }
    if (cam_z - radius > frustum->far_plane) {
        return false;
    }
    if ((cam_x - cam_z * frustum->tan_half_x) > radius * frustum->x_plane_scale) {
        return false;
    }
    if ((-cam_x - cam_z * frustum->tan_half_x) > radius * frustum->x_plane_scale) {
        return false;
    }
    if ((cam_y - cam_z * frustum->tan_half_y) > radius * frustum->y_plane_scale) {
        return false;
    }
    if ((-cam_y - cam_z * frustum->tan_half_y) > radius * frustum->y_plane_scale) {
        return false;
    }
    return true;
}

void bbr_perspective_frustum_corner_world(const BBR_Vec3 *plane_center,
                                          const BBR_CameraBasis *basis,
                                          f32 half_extent_x,
                                          f32 half_extent_y,
                                          f32 sign_right,
                                          f32 sign_up,
                                          BBR_Vec3 *out) {
    out->x = plane_center->x + basis->right_x * half_extent_x * sign_right +
             basis->up_x * half_extent_y * sign_up;
    out->y = plane_center->y + basis->up_y * half_extent_y * sign_up;
    out->z = plane_center->z + basis->right_z * half_extent_x * sign_right +
             basis->up_z * half_extent_y * sign_up;
}
