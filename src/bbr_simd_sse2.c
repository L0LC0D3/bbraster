#include "bbr_simd_internal.h"
#include "bbr_simd_internal_common.h"

#include <emmintrin.h>

void bbr_transform_tris_sse2(const BBR_CameraTransform *xf,
                             const BBR_ModelSpaceVertex *verts,
                             const u32 *indices,
                             u32 triangle_count,
                             BBR_CameraVertex *out_vertices) {
    const u32 vertex_count = triangle_count * 3u;

    const __m128 off_x = _mm_set1_ps(xf->offset_x);
    const __m128 off_y = _mm_set1_ps(xf->offset_y);
    const __m128 off_z = _mm_set1_ps(xf->offset_z);
    const __m128 row0_rx = _mm_set1_ps(xf->row0_rx);
    const __m128 row0_rz = _mm_set1_ps(xf->row0_rz);
    const __m128 row1_rx = _mm_set1_ps(xf->row1_rx);
    const __m128 row1_ry = _mm_set1_ps(xf->row1_ry);
    const __m128 row1_rz = _mm_set1_ps(xf->row1_rz);
    const __m128 row2_rx = _mm_set1_ps(xf->row2_rx);
    const __m128 row2_ry = _mm_set1_ps(xf->row2_ry);
    const __m128 row2_rz = _mm_set1_ps(xf->row2_rz);

    u32 i = 0u;
    for (; i + 4u <= vertex_count; i += 4u) {
        f32 mx[4];
        f32 my[4];
        f32 mz[4];
        u32 colors[4];
        for (u32 k = 0u; k < 4u; ++k) {
            const BBR_ModelSpaceVertex *src = &verts[indices[i + k]];
            mx[k] = src->x;
            my[k] = src->y;
            mz[k] = src->z;
            colors[k] = src->color_rgba8;
        }

        const __m128 rel_x = _mm_add_ps(_mm_loadu_ps(mx), off_x);
        const __m128 rel_y = _mm_add_ps(_mm_loadu_ps(my), off_y);
        const __m128 rel_z = _mm_add_ps(_mm_loadu_ps(mz), off_z);

        const __m128 cam_x = _mm_add_ps(_mm_mul_ps(rel_x, row0_rx), _mm_mul_ps(rel_z, row0_rz));
        const __m128 cam_y =
            _mm_add_ps(_mm_add_ps(_mm_mul_ps(rel_x, row1_rx), _mm_mul_ps(rel_y, row1_ry)), _mm_mul_ps(rel_z, row1_rz));
        const __m128 cam_z =
            _mm_add_ps(_mm_add_ps(_mm_mul_ps(rel_x, row2_rx), _mm_mul_ps(rel_y, row2_ry)), _mm_mul_ps(rel_z, row2_rz));

        f32 out_x[4];
        f32 out_y[4];
        f32 out_z[4];
        _mm_storeu_ps(out_x, cam_x);
        _mm_storeu_ps(out_y, cam_y);
        _mm_storeu_ps(out_z, cam_z);

        for (u32 k = 0u; k < 4u; ++k) {
            BBR_CameraVertex *dst = &out_vertices[i + k];
            dst->x = out_x[k];
            dst->y = out_y[k];
            dst->z = out_z[k];
            dst->color_rgba8 = colors[k];
        }
    }

    bbr_transform_vertices_scalar_tail(xf, verts, indices, i, vertex_count, out_vertices);
}

static __m128 mesh_cull_load4(const f32 *src) {
    return _mm_set_ps(src[3], src[2], src[1], src[0]);
}

static u32 mesh_cull_frustum_mask4(const MeshCullFrameCtx *frame,
                                   __m128 cam_x,
                                   __m128 cam_y,
                                   __m128 cam_z,
                                   __m128 cam_r) {
    const __m128 near_p = _mm_set1_ps(frame->near_plane);
    const __m128 far_p = _mm_set1_ps(frame->far_plane);
    const __m128 tan_x = _mm_set1_ps(frame->tan_half_x);
    const __m128 tan_y = _mm_set1_ps(frame->tan_half_y);
    const __m128 r_x_scale = _mm_set1_ps(frame->x_plane_scale);
    const __m128 r_y_scale = _mm_set1_ps(frame->y_plane_scale);
    const __m128 zero = _mm_setzero_ps();

    __m128 visible = _mm_castsi128_ps(_mm_set1_epi32(-1));

    visible = _mm_and_ps(visible, _mm_cmpge_ps(_mm_add_ps(cam_z, cam_r), near_p));
    visible = _mm_and_ps(visible, _mm_cmple_ps(_mm_sub_ps(cam_z, cam_r), far_p));

    const __m128 z_tan_x = _mm_mul_ps(cam_z, tan_x);
    const __m128 z_tan_y = _mm_mul_ps(cam_z, tan_y);
    const __m128 r_x = _mm_mul_ps(cam_r, r_x_scale);
    const __m128 r_y = _mm_mul_ps(cam_r, r_y_scale);

    visible = _mm_and_ps(visible, _mm_cmple_ps(_mm_sub_ps(cam_x, z_tan_x), r_x));
    visible = _mm_and_ps(visible, _mm_cmple_ps(_mm_add_ps(_mm_sub_ps(zero, cam_x), z_tan_x), r_x));
    visible = _mm_and_ps(visible, _mm_cmple_ps(_mm_sub_ps(cam_y, z_tan_y), r_y));
    visible = _mm_and_ps(visible, _mm_cmple_ps(_mm_add_ps(_mm_sub_ps(zero, cam_y), z_tan_y), r_y));

    return (u32)_mm_movemask_ps(visible);
}

static void mesh_cull_model_spheres_to_camera4(const MeshCullInstanceCtx *inst,
                                               const MeshCullFrameCtx *frame,
                                               __m128 mx,
                                               __m128 my,
                                               __m128 mz,
                                               __m128 mr,
                                               __m128 *out_cx,
                                               __m128 *out_cy,
                                               __m128 *out_cz,
                                               __m128 *out_cr) {
    const __m128 scale = _mm_set1_ps(inst->scale);
    const __m128 sx = _mm_mul_ps(mx, scale);
    const __m128 sy = _mm_mul_ps(my, scale);
    const __m128 sz = _mm_mul_ps(mz, scale);

    const __m128 cy = _mm_set1_ps(inst->cy);
    const __m128 sy_r = _mm_set1_ps(inst->sy);
    const __m128 cx = _mm_set1_ps(inst->cx);
    const __m128 sx_r = _mm_set1_ps(inst->sx);

    const __m128 x_yaw = _mm_add_ps(_mm_mul_ps(sx, cy), _mm_mul_ps(sz, sy_r));
    const __m128 z_yaw = _mm_add_ps(_mm_mul_ps(_mm_sub_ps(_mm_setzero_ps(), sx), sy_r), _mm_mul_ps(sz, cy));
    const __m128 y_pitch = _mm_sub_ps(_mm_mul_ps(sy, cx), _mm_mul_ps(z_yaw, sx_r));
    const __m128 z_pitch = _mm_add_ps(_mm_mul_ps(sy, sx_r), _mm_mul_ps(z_yaw, cx));

    const __m128 wx = _mm_add_ps(x_yaw, _mm_set1_ps(inst->tx));
    const __m128 wy = _mm_add_ps(y_pitch, _mm_set1_ps(inst->ty));
    const __m128 wz = _mm_add_ps(z_pitch, _mm_set1_ps(inst->tz));

    const __m128 rel_x = _mm_sub_ps(wx, _mm_set1_ps(frame->cam_x));
    const __m128 rel_y = _mm_sub_ps(wy, _mm_set1_ps(frame->cam_y));
    const __m128 rel_z = _mm_sub_ps(wz, _mm_set1_ps(frame->cam_z));

    const __m128 right_x = _mm_set1_ps(frame->right_x);
    const __m128 right_z = _mm_set1_ps(frame->right_z);
    const __m128 up_x = _mm_set1_ps(frame->up_x);
    const __m128 up_y = _mm_set1_ps(frame->up_y);
    const __m128 up_z = _mm_set1_ps(frame->up_z);
    const __m128 fwd_x = _mm_set1_ps(frame->fwd_x);
    const __m128 fwd_y = _mm_set1_ps(frame->fwd_y);
    const __m128 fwd_z = _mm_set1_ps(frame->fwd_z);

    *out_cx = _mm_add_ps(_mm_mul_ps(rel_x, right_x), _mm_mul_ps(rel_z, right_z));
    *out_cy = _mm_add_ps(_mm_add_ps(_mm_mul_ps(rel_x, up_x), _mm_mul_ps(rel_y, up_y)), _mm_mul_ps(rel_z, up_z));
    *out_cz = _mm_add_ps(_mm_add_ps(_mm_mul_ps(rel_x, fwd_x), _mm_mul_ps(rel_y, fwd_y)), _mm_mul_ps(rel_z, fwd_z));
    *out_cr = _mm_mul_ps(mr, _mm_set1_ps(inst->abs_scale));
}

static void mesh_cull_process_leaf_sse2(const MeshCuller *culler,
                                        const MeshCullFrameCtx *frame,
                                        const MeshCullInstanceCtx *instance,
                                        u32 order_begin,
                                        u32 order_count,
                                        MeshCullCollectState *state) {
    u32 i = 0u;
    while (i + 4u <= order_count) {
        f32 mx[4];
        f32 my[4];
        f32 mz[4];
        f32 mr[4];
        const u32 cluster_indices[4] = {
            culler->cluster_order[order_begin + i + 0u],
            culler->cluster_order[order_begin + i + 1u],
            culler->cluster_order[order_begin + i + 2u],
            culler->cluster_order[order_begin + i + 3u],
        };
        for (u32 lane = 0u; lane < 4u; ++lane) {
            const MeshCullCluster *cluster = &culler->clusters[cluster_indices[lane]];
            mx[lane] = cluster->cx;
            my[lane] = cluster->cy;
            mz[lane] = cluster->cz;
            mr[lane] = cluster->radius;
        }

        if (state->result != NULL) {
            state->result->tested_clusters += 4u;
        }

        __m128 cam_x = _mm_setzero_ps();
        __m128 cam_y = _mm_setzero_ps();
        __m128 cam_z = _mm_setzero_ps();
        __m128 cam_r = _mm_setzero_ps();
        mesh_cull_model_spheres_to_camera4(instance,
                                           frame,
                                           mesh_cull_load4(mx),
                                           mesh_cull_load4(my),
                                           mesh_cull_load4(mz),
                                           mesh_cull_load4(mr),
                                           &cam_x,
                                           &cam_y,
                                           &cam_z,
                                           &cam_r);

        const u32 visible_mask = mesh_cull_frustum_mask4(frame, cam_x, cam_y, cam_z, cam_r);
        for (u32 lane = 0u; lane < 4u; ++lane) {
            if ((visible_mask & (1u << lane)) == 0u) {
                continue;
            }
            const MeshCullCluster *cluster = &culler->clusters[cluster_indices[lane]];
            if (!mesh_cull_append_cluster_indices(culler,
                                                  cluster,
                                                  state->out_indices,
                                                  state->out_capacity,
                                                  &state->out_index_count)) {
                state->out_index_count = 0xffffffffu;
                return;
            }
            if (state->result != NULL) {
                ++state->result->visible_clusters;
                state->result->visible_triangles += cluster->index_count / 3u;
            }
        }
        i += 4u;
    }

    if (i < order_count) {
        mesh_cull_process_leaf_scalar(culler, frame, instance, order_begin + i, order_count - i, state);
    }
}

bool mesh_cull_collect_sse2(const MeshCuller *culler,
                            const MeshCullFrameCtx *frame,
                            const MeshCullInstanceCtx *instance,
                            u32 *out_indices,
                            u32 out_capacity,
                            u32 *out_index_count,
                            MeshCullResult *out_result) {
    return mesh_cull_collect_with_leaf(culler,
                                       frame,
                                       instance,
                                       mesh_cull_process_leaf_sse2,
                                       out_indices,
                                       out_capacity,
                                       out_index_count,
                                       out_result);
}
