#ifndef BBR_MESH_CULL_HIZ_H
#define BBR_MESH_CULL_HIZ_H

#include "bbr_hiz.h"
#include "mesh_cull_internal.h"

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct MeshCullScreenBounds {
    s32 min_x;
    s32 min_y;
    s32 max_x;
    s32 max_y;
    f32 min_depth;
    bool valid;
} MeshCullScreenBounds;

bool mesh_cull_project_cluster_bounds(const MeshCullFrameCtx *frame,
                                    const MeshCullInstanceCtx *instance,
                                    const MeshCullCluster *cluster,
                                    s32 viewport_width,
                                    s32 viewport_height,
                                    f32 focal_length,
                                    MeshCullScreenBounds *out_bounds);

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
                                   MeshCullScreenBounds *out_bounds);

/*
 * Append cluster indices when frustum-visible and not Hi-Z occluded.
 * Returns false on output buffer overflow.
 */
bool mesh_cull_try_emit_cluster(const MeshCuller *culler,
                                const MeshCullCluster *cluster,
                                const MeshCullFrameCtx *frame,
                                const MeshCullInstanceCtx *instance,
                                MeshCullCollectState *state);

#if defined(__cplusplus)
}
#endif

#endif
