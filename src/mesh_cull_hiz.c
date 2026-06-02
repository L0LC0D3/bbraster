#include "mesh_cull_hiz.h"

#include "bbr_simd_internal_common.h"

#include <math.h>

static f32 mesh_cull_linearize_camera_depth(f32 z_cam, f32 near_plane, f32 far_plane) {
    f32 depth = (z_cam - near_plane) / (far_plane - near_plane);
    if (depth < 0.0f) {
        depth = 0.0f;
    }
    if (depth > 1.0f) {
        depth = 1.0f;
    }
    return depth;
}

static void mesh_cull_model_point_to_camera(const MeshCullInstanceCtx *inst,
                                              const MeshCullFrameCtx *frame,
                                              f32 mx,
                                              f32 my,
                                              f32 mz,
                                              f32 *out_cx,
                                              f32 *out_cy,
                                              f32 *out_cz) {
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
}

bool mesh_cull_project_cluster_bounds(const MeshCullFrameCtx *frame,
                                      const MeshCullInstanceCtx *instance,
                                      const MeshCullCluster *cluster,
                                      s32 viewport_width,
                                      s32 viewport_height,
                                      f32 focal_length,
                                      MeshCullScreenBounds *out_bounds) {
    return mesh_cull_project_aabb_bounds(frame,
                                         instance,
                                         cluster->min_x,
                                         cluster->min_y,
                                         cluster->min_z,
                                         cluster->max_x,
                                         cluster->max_y,
                                         cluster->max_z,
                                         viewport_width,
                                         viewport_height,
                                         focal_length,
                                         out_bounds);
}

bool mesh_cull_project_aabb_bounds(const MeshCullFrameCtx *frame,
                                   const MeshCullInstanceCtx *instance,
                                   f32 min_x,
                                   f32 min_y,
                                   f32 min_z,
                                   f32 max_x,
                                   f32 max_y,
                                   f32 max_z,
                                   s32 viewport_width,
                                   s32 viewport_height,
                                   f32 focal_length,
                                   MeshCullScreenBounds *out_bounds) {
    if (frame == NULL || instance == NULL || out_bounds == NULL) {
        return false;
    }
    if (viewport_width <= 0 || viewport_height <= 0 || focal_length <= 0.0f) {
        return false;
    }

    const f32 corners_x[8] = {
        min_x, max_x, max_x, min_x,
        min_x, max_x, max_x, min_x,
    };
    const f32 corners_y[8] = {
        min_y, min_y, max_y, max_y,
        min_y, min_y, max_y, max_y,
    };
    const f32 corners_z[8] = {
        min_z, min_z, min_z, min_z,
        max_z, max_z, max_z, max_z,
    };

    const f32 half_w = (f32)viewport_width * 0.5f;
    const f32 half_h = (f32)viewport_height * 0.5f;
    bool any_valid = false;
    f32 min_sx = 0.0f;
    f32 min_sy = 0.0f;
    f32 max_sx = 0.0f;
    f32 max_sy = 0.0f;
    f32 min_depth = 1.0f;

    for (u32 i = 0u; i < 8u; ++i) {
        f32 cam_x = 0.0f;
        f32 cam_y = 0.0f;
        f32 cam_z = 0.0f;
        mesh_cull_model_point_to_camera(instance, frame, corners_x[i], corners_y[i], corners_z[i], &cam_x, &cam_y, &cam_z);
        if (cam_z <= frame->near_plane || cam_z >= frame->far_plane) {
            continue;
        }

        const f32 inv_z = 1.0f / cam_z;
        const f32 sx = half_w + cam_x * inv_z * focal_length;
        const f32 sy = half_h - cam_y * inv_z * focal_length;
        const f32 linear_depth = mesh_cull_linearize_camera_depth(cam_z, frame->near_plane, frame->far_plane);

        if (!any_valid) {
            min_sx = sx;
            max_sx = sx;
            min_sy = sy;
            max_sy = sy;
            min_depth = linear_depth;
            any_valid = true;
        } else {
            if (sx < min_sx) {
                min_sx = sx;
            }
            if (sx > max_sx) {
                max_sx = sx;
            }
            if (sy < min_sy) {
                min_sy = sy;
            }
            if (sy > max_sy) {
                max_sy = sy;
            }
            if (linear_depth < min_depth) {
                min_depth = linear_depth;
            }
        }
    }

    out_bounds->valid = any_valid;
    if (!any_valid) {
        out_bounds->min_x = 0;
        out_bounds->min_y = 0;
        out_bounds->max_x = 0;
        out_bounds->max_y = 0;
        out_bounds->min_depth = 1.0f;
        return false;
    }

    s32 rect_min_x = (s32)floorf(min_sx);
    s32 rect_min_y = (s32)floorf(min_sy);
    s32 rect_max_x = (s32)ceilf(max_sx);
    s32 rect_max_y = (s32)ceilf(max_sy);
    if (rect_min_x < 0) {
        rect_min_x = 0;
    }
    if (rect_min_y < 0) {
        rect_min_y = 0;
    }
    if (rect_max_x > viewport_width) {
        rect_max_x = viewport_width;
    }
    if (rect_max_y > viewport_height) {
        rect_max_y = viewport_height;
    }

    out_bounds->min_x = rect_min_x;
    out_bounds->min_y = rect_min_y;
    out_bounds->max_x = rect_max_x;
    out_bounds->max_y = rect_max_y;
    out_bounds->min_depth = min_depth;
    return true;
}

bool mesh_cull_try_emit_cluster(const MeshCuller *culler,
                                const MeshCullCluster *cluster,
                                const MeshCullFrameCtx *frame,
                                const MeshCullInstanceCtx *instance,
                                MeshCullCollectState *state) {
    if (state->hiz != NULL) {
        MeshCullScreenBounds bounds;
        if (mesh_cull_project_cluster_bounds(frame,
                                             instance,
                                             cluster,
                                             state->viewport_width,
                                             state->viewport_height,
                                             state->focal_length,
                                             &bounds) &&
            bounds.valid) {
            if (!bbr_hiz_test_rect(state->hiz,
                                   bounds.min_x,
                                   bounds.min_y,
                                   bounds.max_x,
                                   bounds.max_y,
                                   bounds.min_depth)) {
                if (state->result != NULL) {
                    ++state->result->occluded_clusters;
                    state->result->occluded_triangles += cluster->index_count / 3u;
                }
                return true;
            }
        }
    }

    if (!mesh_cull_append_cluster_indices(culler,
                                          cluster,
                                          state->out_indices,
                                          state->out_capacity,
                                          &state->out_index_count)) {
        return false;
    }
    if (state->result != NULL) {
        ++state->result->visible_clusters;
        state->result->visible_triangles += cluster->index_count / 3u;
    }
    return true;
}
