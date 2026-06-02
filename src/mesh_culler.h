#ifndef BBR_MESH_CULLER_H
#define BBR_MESH_CULLER_H

#include "bbr_camera.h"
#include "bbr_hiz.h"
#include "bbraster.h"

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct MeshCullBuildDesc {
    const BBR_Vertex3D *vertices;
    u32 vertex_count;
    const u32 *indices_u32;
    u32 index_count;
    u32 cluster_triangle_count;
} MeshCullBuildDesc;

typedef struct MeshCullView {
    f32 cam_x;
    f32 cam_y;
    f32 cam_z;
    f32 near_plane;
    f32 far_plane;
    f32 tan_half_x;
    f32 tan_half_y;
    f32 x_plane_scale;
    f32 y_plane_scale;
    f32 fwd_x;
    f32 fwd_y;
    f32 fwd_z;
    f32 right_x;
    f32 right_z;
    f32 up_x;
    f32 up_y;
    f32 up_z;
} MeshCullView;

typedef struct MeshCullInstance {
    f32 tx;
    f32 ty;
    f32 tz;
    f32 scale;
    f32 yaw;
    f32 pitch;
} MeshCullInstance;

typedef struct MeshCullResult {
    u32 tested_nodes;
    u32 tested_clusters;
    u32 visible_clusters;
    u32 visible_triangles;
    u32 occluded_clusters;
    u32 occluded_triangles;
    bool draw_original_indices;
} MeshCullResult;

/* Precomputed per-frame camera/frustum state for BVH traversal (reuse across instances). */
typedef struct MeshCullFrame {
    f32 cam_x;
    f32 cam_y;
    f32 cam_z;
    f32 near_plane;
    f32 far_plane;
    f32 tan_half_x;
    f32 tan_half_y;
    f32 x_plane_scale;
    f32 y_plane_scale;
    f32 right_x;
    f32 right_z;
    f32 up_x;
    f32 up_y;
    f32 up_z;
    f32 fwd_x;
    f32 fwd_y;
    f32 fwd_z;
} MeshCullFrame;

typedef struct MeshCuller MeshCuller;

void mesh_cull_view_from_perspective(MeshCullView *out,
                                     f32 cam_x,
                                     f32 cam_y,
                                     f32 cam_z,
                                     f32 near_plane,
                                     f32 far_plane,
                                     s32 viewport_width,
                                     s32 viewport_height,
                                     f32 focal_length,
                                     const BBR_CameraBasis *basis);

void mesh_cull_frame_from_view(const MeshCullView *view, MeshCullFrame *out_frame);

void mesh_culler_runtime_init(void);

bool mesh_culler_build(MeshCuller **out_culler, const MeshCullBuildDesc *desc);
void mesh_culler_destroy(MeshCuller *culler);

const char *mesh_culler_simd_level_name(void);

bool mesh_culler_collect_visible_indices(const MeshCuller *culler,
                                         const MeshCullView *view,
                                         const MeshCullInstance *instance,
                                         u32 *out_indices,
                                         u32 out_capacity,
                                         u32 *out_index_count,
                                         MeshCullResult *out_result);

bool mesh_culler_collect_visible_indices_frame(const MeshCuller *culler,
                                               const MeshCullFrame *frame,
                                               const MeshCullInstance *instance,
                                               u32 *out_indices,
                                               u32 out_capacity,
                                               u32 *out_index_count,
                                               MeshCullResult *out_result);

bool mesh_culler_collect_visible_indices_hiz_frame(const MeshCuller *culler,
                                                   const MeshCullFrame *frame,
                                                   const MeshCullInstance *instance,
                                                   const BBR_HiZ *hiz,
                                                   s32 viewport_width,
                                                   s32 viewport_height,
                                                   f32 focal_length,
                                                   u32 *out_indices,
                                                   u32 out_capacity,
                                                   u32 *out_index_count,
                                                   MeshCullResult *out_result);

#if defined(__cplusplus)
}
#endif

#endif
