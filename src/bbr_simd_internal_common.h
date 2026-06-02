#ifndef BBR_SIMD_INTERNAL_COMMON_H
#define BBR_SIMD_INTERNAL_COMMON_H

#include "bbr_simd_internal.h"

#include <string.h>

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

static inline bool mesh_cull_sphere_visible_camera(const MeshCullFrameCtx *frame,
                                                   f32 cam_x,
                                                   f32 cam_y,
                                                   f32 cam_z,
                                                   f32 radius) {
    if (cam_z + radius < frame->near_plane) {
        return false;
    }
    if (cam_z - radius > frame->far_plane) {
        return false;
    }
    const f32 z_tan_x = cam_z * frame->tan_half_x;
    const f32 z_tan_y = cam_z * frame->tan_half_y;
    const f32 r_x = radius * frame->x_plane_scale;
    const f32 r_y = radius * frame->y_plane_scale;
    if ((cam_x - z_tan_x) > r_x) {
        return false;
    }
    if ((-cam_x - z_tan_x) > r_x) {
        return false;
    }
    if ((cam_y - z_tan_y) > r_y) {
        return false;
    }
    if ((-cam_y - z_tan_y) > r_y) {
        return false;
    }
    return true;
}

static inline bool mesh_cull_sphere_fully_inside_camera(const MeshCullFrameCtx *frame,
                                                        f32 cam_x,
                                                        f32 cam_y,
                                                        f32 cam_z,
                                                        f32 cam_r) {
    if (cam_z - cam_r < frame->near_plane) {
        return false;
    }
    if (cam_z + cam_r > frame->far_plane) {
        return false;
    }
    const f32 z_tan_x = cam_z * frame->tan_half_x;
    const f32 z_tan_y = cam_z * frame->tan_half_y;
    const f32 r_x = cam_r * frame->x_plane_scale;
    const f32 r_y = cam_r * frame->y_plane_scale;
    if ((cam_x - z_tan_x) > r_x) {
        return false;
    }
    if ((-cam_x - z_tan_x) > r_x) {
        return false;
    }
    if ((cam_y - z_tan_y) > r_y) {
        return false;
    }
    if ((-cam_y - z_tan_y) > r_y) {
        return false;
    }
    return true;
}

static inline void mesh_cull_model_sphere_to_camera(const MeshCullInstanceCtx *inst,
                                                    const MeshCullFrameCtx *frame,
                                                    f32 mx,
                                                    f32 my,
                                                    f32 mz,
                                                    f32 mr,
                                                    f32 *out_cx,
                                                    f32 *out_cy,
                                                    f32 *out_cz,
                                                    f32 *out_cr) {
    const f32 sx = mx * inst->scale;
    const f32 sy = my * inst->scale;
    const f32 sz = mz * inst->scale;
    const f32 x_yaw = inst->cy * sx + inst->sy * sz;
    const f32 z_yaw = -inst->sy * sx + inst->cy * sz;
    const f32 y_pitch = inst->cx * sy - inst->sx * z_yaw;
    const f32 z_pitch = inst->sx * sy + inst->cx * z_yaw;
    const f32 wx = x_yaw + inst->tx;
    const f32 wy = y_pitch + inst->ty;
    const f32 wz = z_pitch + inst->tz;

    const f32 rel_x = wx - frame->cam_x;
    const f32 rel_y = wy - frame->cam_y;
    const f32 rel_z = wz - frame->cam_z;
    *out_cx = rel_x * frame->right_x + rel_z * frame->right_z;
    *out_cy = rel_x * frame->up_x + rel_y * frame->up_y + rel_z * frame->up_z;
    *out_cz = rel_x * frame->fwd_x + rel_y * frame->fwd_y + rel_z * frame->fwd_z;
    *out_cr = mr * inst->abs_scale;
}

static inline bool mesh_cull_append_cluster_indices(const MeshCuller *culler,
                                                    const MeshCullCluster *cluster,
                                                    u32 *out_indices,
                                                    u32 out_capacity,
                                                    u32 *out_index_count) {
    if (*out_index_count > out_capacity - cluster->index_count) {
        return false;
    }
    memcpy(out_indices + *out_index_count,
           culler->indices_u32 + cluster->index_begin,
           (size_t)cluster->index_count * sizeof(u32));
    *out_index_count += cluster->index_count;
    return true;
}

#endif
