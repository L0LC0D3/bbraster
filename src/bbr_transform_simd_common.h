#ifndef BBR_TRANSFORM_SIMD_COMMON_H
#define BBR_TRANSFORM_SIMD_COMMON_H

#include "bbr_transform_internal.h"

static inline void bbr_transform_vertex_scalar(const BBR_CameraTransform *xf,
                                               const BBR_ModelSpaceVertex *src,
                                               BBR_CameraVertex *dst) {
    const f32 rel_x = src->x + xf->offset_x;
    const f32 rel_y = src->y + xf->offset_y;
    const f32 rel_z = src->z + xf->offset_z;
    dst->x = rel_x * xf->row0_rx + rel_z * xf->row0_rz;
    dst->y = rel_x * xf->row1_rx + rel_y * xf->row1_ry + rel_z * xf->row1_rz;
    dst->z = rel_x * xf->row2_rx + rel_y * xf->row2_ry + rel_z * xf->row2_rz;
    dst->color_rgba8 = src->color_rgba8;
}

static inline void bbr_transform_vertices_scalar_tail(const BBR_CameraTransform *xf,
                                                      const BBR_ModelSpaceVertex *verts,
                                                      const u32 *indices,
                                                      u32 start,
                                                      u32 vertex_count,
                                                      BBR_CameraVertex *out_vertices) {
    for (u32 i = start; i < vertex_count; ++i) {
        bbr_transform_vertex_scalar(xf, &verts[indices[i]], &out_vertices[i]);
    }
}

#endif
