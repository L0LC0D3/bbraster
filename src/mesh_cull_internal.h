#ifndef BBR_MESH_CULL_INTERNAL_H
#define BBR_MESH_CULL_INTERNAL_H

#include "mesh_culler.h"

typedef MeshCullFrame MeshCullFrameCtx;

typedef struct MeshCullCluster {
    u32 index_begin;
    u32 index_count;
    f32 cx;
    f32 cy;
    f32 cz;
    f32 radius;
} MeshCullCluster;

typedef struct MeshCullBvhNode {
    f32 cx;
    f32 cy;
    f32 cz;
    f32 radius;
    u32 order_begin;
    u32 order_count;
    s32 child_left;
    s32 child_right;
    u8 is_leaf;
    u8 _pad[3];
} MeshCullBvhNode;

typedef struct MeshCullInstanceCtx {
    f32 tx;
    f32 ty;
    f32 tz;
    f32 scale;
    f32 abs_scale;
    f32 cy;
    f32 sy;
    f32 cx;
    f32 sx;
} MeshCullInstanceCtx;

struct MeshCuller {
    const BBR_Vertex3D *vertices;
    u32 vertex_count;
    const u32 *indices_u32;
    u32 index_count;
    MeshCullCluster *clusters;
    u32 cluster_count;
    u32 *cluster_order;
    MeshCullBvhNode *nodes;
    u32 node_count;
    u32 node_capacity;
    s32 root_node;
};

typedef enum MeshCullSimdLevel {
    MESH_CULL_SIMD_SCALAR = 0,
    MESH_CULL_SIMD_SSE2,
    MESH_CULL_SIMD_AVX,
} MeshCullSimdLevel;

typedef struct MeshCullCollectState {
    u32 *out_indices;
    u32 out_capacity;
    u32 out_index_count;
    MeshCullResult *result;
} MeshCullCollectState;

typedef void (*MeshCullLeafProcessor)(const MeshCuller *culler,
                                      const MeshCullFrameCtx *frame,
                                      const MeshCullInstanceCtx *instance,
                                      u32 order_begin,
                                      u32 order_count,
                                      MeshCullCollectState *state);

typedef bool (*MeshCullCollectFn)(const MeshCuller *culler,
                                  const MeshCullFrameCtx *frame,
                                  const MeshCullInstanceCtx *instance,
                                  u32 *out_indices,
                                  u32 out_capacity,
                                  u32 *out_index_count,
                                  MeshCullResult *out_result);

void mesh_cull_frame_ctx_from_view(const MeshCullView *view, MeshCullFrameCtx *out);
void mesh_cull_instance_ctx_from_instance(const MeshCullInstance *instance, MeshCullInstanceCtx *out);

bool mesh_cull_traverse(const MeshCuller *culler,
                        const MeshCullFrameCtx *frame,
                        const MeshCullInstanceCtx *instance,
                        MeshCullLeafProcessor leaf_fn,
                        MeshCullCollectState *state);

void mesh_cull_process_leaf_scalar(const MeshCuller *culler,
                                   const MeshCullFrameCtx *frame,
                                   const MeshCullInstanceCtx *instance,
                                   u32 order_begin,
                                   u32 order_count,
                                   MeshCullCollectState *state);

bool mesh_cull_try_collect_fast_path(const MeshCuller *culler,
                                     const MeshCullFrameCtx *frame,
                                     const MeshCullInstanceCtx *instance,
                                     u32 *out_index_count,
                                     MeshCullResult *out_result);

bool mesh_cull_collect_with_leaf(const MeshCuller *culler,
                                 const MeshCullFrameCtx *frame,
                                 const MeshCullInstanceCtx *instance,
                                 MeshCullLeafProcessor leaf_fn,
                                 u32 *out_indices,
                                 u32 out_capacity,
                                 u32 *out_index_count,
                                 MeshCullResult *out_result);

void mesh_cull_runtime_init(void);
MeshCullCollectFn mesh_cull_collect_fn(void);
MeshCullSimdLevel mesh_cull_simd_level(void);

bool mesh_cull_collect_scalar(const MeshCuller *culler,
                              const MeshCullFrameCtx *frame,
                              const MeshCullInstanceCtx *instance,
                              u32 *out_indices,
                              u32 out_capacity,
                              u32 *out_index_count,
                              MeshCullResult *out_result);

#if defined(BBR_MESH_CULL_HAVE_SSE2)
bool mesh_cull_collect_sse2(const MeshCuller *culler,
                            const MeshCullFrameCtx *frame,
                            const MeshCullInstanceCtx *instance,
                            u32 *out_indices,
                            u32 out_capacity,
                            u32 *out_index_count,
                            MeshCullResult *out_result);
#endif

#if defined(BBR_MESH_CULL_HAVE_AVX)
bool mesh_cull_collect_avx(const MeshCuller *culler,
                           const MeshCullFrameCtx *frame,
                           const MeshCullInstanceCtx *instance,
                           u32 *out_indices,
                           u32 out_capacity,
                           u32 *out_index_count,
                           MeshCullResult *out_result);
#endif

#endif
