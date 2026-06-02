#ifndef BBR_CAMERA_H
#define BBR_CAMERA_H

#include "common.h"

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct BBR_Vec3 {
    f32 x;
    f32 y;
    f32 z;
} BBR_Vec3;

typedef struct BBR_CameraBasis {
    f32 fwd_x;
    f32 fwd_y;
    f32 fwd_z;
    f32 right_x;
    f32 right_z;
    f32 up_x;
    f32 up_y;
    f32 up_z;
} BBR_CameraBasis;

typedef struct BBR_PerspectiveFrustum {
    f32 near_plane;
    f32 far_plane;
    f32 tan_half_x;
    f32 tan_half_y;
    f32 x_plane_scale;
    f32 y_plane_scale;
} BBR_PerspectiveFrustum;

void bbr_camera_basis_from_yaw_pitch(f32 yaw, f32 pitch, BBR_CameraBasis *basis);

void bbr_world_to_camera(const BBR_CameraBasis *basis,
                         f32 cam_x,
                         f32 cam_y,
                         f32 cam_z,
                         f32 world_x,
                         f32 world_y,
                         f32 world_z,
                         f32 *out_cam_x,
                         f32 *out_cam_y,
                         f32 *out_cam_z);

void bbr_camera_to_world(const BBR_CameraBasis *basis,
                         f32 cam_x,
                         f32 cam_y,
                         f32 cam_z,
                         f32 cam_space_x,
                         f32 cam_space_y,
                         f32 cam_space_z,
                         BBR_Vec3 *out_world);

void bbr_perspective_frustum_from_viewport(s32 width,
                                           s32 height,
                                           f32 focal_length,
                                           f32 near_plane,
                                           f32 far_plane,
                                           BBR_PerspectiveFrustum *out);

bool bbr_sphere_intersects_perspective_frustum(f32 cam_x,
                                               f32 cam_y,
                                               f32 cam_z,
                                               f32 radius,
                                               const BBR_PerspectiveFrustum *frustum);

void bbr_perspective_frustum_corner_world(const BBR_Vec3 *plane_center,
                                          const BBR_CameraBasis *basis,
                                          f32 half_extent_x,
                                          f32 half_extent_y,
                                          f32 sign_right,
                                          f32 sign_up,
                                          BBR_Vec3 *out);

#if defined(__cplusplus)
}
#endif

#endif
