#include "bbr_transform_internal.h"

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
                                f32 fwd_z) {
    out->offset_x = translation_x - cam_x;
    out->offset_y = translation_y - cam_y;
    out->offset_z = translation_z - cam_z;
    out->row0_rx = right_x;
    out->row0_rz = right_z;
    out->row1_rx = up_x;
    out->row1_ry = up_y;
    out->row1_rz = up_z;
    out->row2_rx = fwd_x;
    out->row2_ry = fwd_y;
    out->row2_rz = fwd_z;
}

void bbr_transform_tris_scalar(const BBR_CameraTransform *xf,
                               const BBR_ModelSpaceVertex *verts,
                               const u32 *indices,
                               u32 triangle_count,
                               BBR_CameraVertex *out_vertices) {
    const u32 vertex_count = triangle_count * 3u;
    for (u32 i = 0u; i < vertex_count; ++i) {
        const BBR_ModelSpaceVertex *src = &verts[indices[i]];
        BBR_CameraVertex *dst = &out_vertices[i];
        const f32 rel_x = src->x + xf->offset_x;
        const f32 rel_y = src->y + xf->offset_y;
        const f32 rel_z = src->z + xf->offset_z;
        dst->x = rel_x * xf->row0_rx + rel_z * xf->row0_rz;
        dst->y = rel_x * xf->row1_rx + rel_y * xf->row1_ry + rel_z * xf->row1_rz;
        dst->z = rel_x * xf->row2_rx + rel_y * xf->row2_ry + rel_z * xf->row2_rz;
        dst->color_rgba8 = src->color_rgba8;
    }
}
