#ifndef BBR_TRANSFORM_INTERNAL_H
#define BBR_TRANSFORM_INTERNAL_H

#include "common.h"

/* Layout must match private vertex types in bbraster.c */
typedef struct BBR_ModelSpaceVertex {
    f32 x;
    f32 y;
    f32 z;
    u32 color_rgba8;
} BBR_ModelSpaceVertex;

typedef struct BBR_CameraVertex {
    f32 x;
    f32 y;
    f32 z;
    u32 color_rgba8;
} BBR_CameraVertex;

typedef struct BBR_CameraTransform {
    f32 offset_x;
    f32 offset_y;
    f32 offset_z;
    f32 row0_rx;
    f32 row0_rz;
    f32 row1_rx;
    f32 row1_ry;
    f32 row1_rz;
    f32 row2_rx;
    f32 row2_ry;
    f32 row2_rz;
} BBR_CameraTransform;

enum { BBR_TRANSFORM_BATCH_TRIANGLES = 16 };

typedef void (*BBR_TransformTrianglesFn)(const BBR_CameraTransform *xf,
                                         const BBR_ModelSpaceVertex *verts,
                                         const u32 *indices,
                                         u32 triangle_count,
                                         BBR_CameraVertex *out_vertices);

void bbr_camera_transform_build(BBR_CameraTransform *out,
                                f32 translation_x,
                                f32 translation_y,
                                f32 translation_z,
                                f32 cam_x,
                                f32 cam_y,
                                f32 cam_z,
                                f32 right_x,
                                f32 right_z,
                                f32 up_x,
                                f32 up_y,
                                f32 up_z,
                                f32 fwd_x,
                                f32 fwd_y,
                                f32 fwd_z);

void bbr_transform_tris_scalar(const BBR_CameraTransform *xf,
                               const BBR_ModelSpaceVertex *verts,
                               const u32 *indices,
                               u32 triangle_count,
                               BBR_CameraVertex *out_vertices);

#endif
