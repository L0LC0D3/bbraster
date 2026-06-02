#include "mesh_cull_internal.h"
#include "mesh_culler_simd_common.h"

#include <immintrin.h>

static __m256 mesh_cull_load8(const f32 *src) {
    return _mm256_set_ps(src[7],
                         src[6],
                         src[5],
                         src[4],
                         src[3],
                         src[2],
                         src[1],
                         src[0]);
}

static u32 mesh_cull_frustum_mask8(const MeshCullFrameCtx *frame,
                                   __m256 cam_x,
                                   __m256 cam_y,
                                   __m256 cam_z,
                                   __m256 cam_r) {
    const __m256 near_p = _mm256_set1_ps(frame->near_plane);
    const __m256 far_p = _mm256_set1_ps(frame->far_plane);
    const __m256 tan_x = _mm256_set1_ps(frame->tan_half_x);
    const __m256 tan_y = _mm256_set1_ps(frame->tan_half_y);
    const __m256 r_x_scale = _mm256_set1_ps(frame->x_plane_scale);
    const __m256 r_y_scale = _mm256_set1_ps(frame->y_plane_scale);
    const __m256 zero = _mm256_setzero_ps();

    __m256 visible = _mm256_castsi256_ps(_mm256_set1_epi32(-1));

    visible = _mm256_and_ps(visible, _mm256_cmp_ps(_mm256_add_ps(cam_z, cam_r), near_p, _CMP_GE_OQ));
    visible = _mm256_and_ps(visible, _mm256_cmp_ps(_mm256_sub_ps(cam_z, cam_r), far_p, _CMP_LE_OQ));

    const __m256 z_tan_x = _mm256_mul_ps(cam_z, tan_x);
    const __m256 z_tan_y = _mm256_mul_ps(cam_z, tan_y);
    const __m256 r_x = _mm256_mul_ps(cam_r, r_x_scale);
    const __m256 r_y = _mm256_mul_ps(cam_r, r_y_scale);

    visible = _mm256_and_ps(visible, _mm256_cmp_ps(_mm256_sub_ps(cam_x, z_tan_x), r_x, _CMP_LE_OQ));
    visible = _mm256_and_ps(visible, _mm256_cmp_ps(_mm256_add_ps(_mm256_sub_ps(zero, cam_x), z_tan_x), r_x, _CMP_LE_OQ));
    visible = _mm256_and_ps(visible, _mm256_cmp_ps(_mm256_sub_ps(cam_y, z_tan_y), r_y, _CMP_LE_OQ));
    visible = _mm256_and_ps(visible, _mm256_cmp_ps(_mm256_add_ps(_mm256_sub_ps(zero, cam_y), z_tan_y), r_y, _CMP_LE_OQ));

    return (u32)_mm256_movemask_ps(visible);
}

static void mesh_cull_model_spheres_to_camera8(const MeshCullInstanceCtx *inst,
                                               const MeshCullFrameCtx *frame,
                                               __m256 mx,
                                               __m256 my,
                                               __m256 mz,
                                               __m256 mr,
                                               __m256 *out_cx,
                                               __m256 *out_cy,
                                               __m256 *out_cz,
                                               __m256 *out_cr) {
    const __m256 scale = _mm256_set1_ps(inst->scale);
    const __m256 sx = _mm256_mul_ps(mx, scale);
    const __m256 sy = _mm256_mul_ps(my, scale);
    const __m256 sz = _mm256_mul_ps(mz, scale);

    const __m256 cy = _mm256_set1_ps(inst->cy);
    const __m256 sy_r = _mm256_set1_ps(inst->sy);
    const __m256 cx = _mm256_set1_ps(inst->cx);
    const __m256 sx_r = _mm256_set1_ps(inst->sx);

    const __m256 x_yaw = _mm256_add_ps(_mm256_mul_ps(sx, cy), _mm256_mul_ps(sz, sy_r));
    const __m256 z_yaw = _mm256_add_ps(_mm256_mul_ps(_mm256_sub_ps(_mm256_setzero_ps(), sx), sy_r), _mm256_mul_ps(sz, cy));
    const __m256 y_pitch = _mm256_sub_ps(_mm256_mul_ps(sy, cx), _mm256_mul_ps(z_yaw, sx_r));
    const __m256 z_pitch = _mm256_add_ps(_mm256_mul_ps(sy, sx_r), _mm256_mul_ps(z_yaw, cx));

    const __m256 wx = _mm256_add_ps(x_yaw, _mm256_set1_ps(inst->tx));
    const __m256 wy = _mm256_add_ps(y_pitch, _mm256_set1_ps(inst->ty));
    const __m256 wz = _mm256_add_ps(z_pitch, _mm256_set1_ps(inst->tz));

    const __m256 rel_x = _mm256_sub_ps(wx, _mm256_set1_ps(frame->cam_x));
    const __m256 rel_y = _mm256_sub_ps(wy, _mm256_set1_ps(frame->cam_y));
    const __m256 rel_z = _mm256_sub_ps(wz, _mm256_set1_ps(frame->cam_z));

    const __m256 right_x = _mm256_set1_ps(frame->right_x);
    const __m256 right_z = _mm256_set1_ps(frame->right_z);
    const __m256 up_x = _mm256_set1_ps(frame->up_x);
    const __m256 up_y = _mm256_set1_ps(frame->up_y);
    const __m256 up_z = _mm256_set1_ps(frame->up_z);
    const __m256 fwd_x = _mm256_set1_ps(frame->fwd_x);
    const __m256 fwd_y = _mm256_set1_ps(frame->fwd_y);
    const __m256 fwd_z = _mm256_set1_ps(frame->fwd_z);

    *out_cx = _mm256_add_ps(_mm256_mul_ps(rel_x, right_x), _mm256_mul_ps(rel_z, right_z));
    *out_cy = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(rel_x, up_x), _mm256_mul_ps(rel_y, up_y)),
                            _mm256_mul_ps(rel_z, up_z));
    *out_cz = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(rel_x, fwd_x), _mm256_mul_ps(rel_y, fwd_y)),
                            _mm256_mul_ps(rel_z, fwd_z));
    *out_cr = _mm256_mul_ps(mr, _mm256_set1_ps(inst->abs_scale));
}

static void mesh_cull_process_leaf_avx(const MeshCuller *culler,
                                       const MeshCullFrameCtx *frame,
                                       const MeshCullInstanceCtx *instance,
                                       u32 order_begin,
                                       u32 order_count,
                                       MeshCullCollectState *state) {
    u32 i = 0u;
    while (i + 8u <= order_count) {
        f32 mx[8];
        f32 my[8];
        f32 mz[8];
        f32 mr[8];
        u32 cluster_indices[8];
        for (u32 lane = 0u; lane < 8u; ++lane) {
            cluster_indices[lane] = culler->cluster_order[order_begin + i + lane];
            const MeshCullCluster *cluster = &culler->clusters[cluster_indices[lane]];
            mx[lane] = cluster->cx;
            my[lane] = cluster->cy;
            mz[lane] = cluster->cz;
            mr[lane] = cluster->radius;
        }

        if (state->result != NULL) {
            state->result->tested_clusters += 8u;
        }

        __m256 cam_x = _mm256_setzero_ps();
        __m256 cam_y = _mm256_setzero_ps();
        __m256 cam_z = _mm256_setzero_ps();
        __m256 cam_r = _mm256_setzero_ps();
        mesh_cull_model_spheres_to_camera8(instance,
                                           frame,
                                           mesh_cull_load8(mx),
                                           mesh_cull_load8(my),
                                           mesh_cull_load8(mz),
                                           mesh_cull_load8(mr),
                                           &cam_x,
                                           &cam_y,
                                           &cam_z,
                                           &cam_r);

        const u32 visible_mask = mesh_cull_frustum_mask8(frame, cam_x, cam_y, cam_z, cam_r);
        for (u32 lane = 0u; lane < 8u; ++lane) {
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
        i += 8u;
    }

    if (i < order_count) {
        mesh_cull_process_leaf_scalar(culler, frame, instance, order_begin + i, order_count - i, state);
    }
}

bool mesh_cull_collect_avx(const MeshCuller *culler,
                           const MeshCullFrameCtx *frame,
                           const MeshCullInstanceCtx *instance,
                           u32 *out_indices,
                           u32 out_capacity,
                           u32 *out_index_count,
                           MeshCullResult *out_result) {
    return mesh_cull_collect_with_leaf(culler,
                                       frame,
                                       instance,
                                       mesh_cull_process_leaf_avx,
                                       out_indices,
                                       out_capacity,
                                       out_index_count,
                                       out_result);
}
