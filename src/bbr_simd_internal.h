#ifndef BBR_SIMD_INTERNAL_H
#define BBR_SIMD_INTERNAL_H

#include "bbr_transform_internal.h"
#include "mesh_cull_internal.h"

#ifndef BBR_SIMD_HAVE_SSE2
#define BBR_SIMD_HAVE_SSE2 0
#endif

#ifndef BBR_SIMD_HAVE_AVX
#define BBR_SIMD_HAVE_AVX 0
#endif

#ifndef BBR_SIMD_HAVE_AVX512
#define BBR_SIMD_HAVE_AVX512 0
#endif

typedef enum BBR_SimdLevel {
    BBR_SIMD_SCALAR = 0,
    BBR_SIMD_SSE2,
    BBR_SIMD_AVX,
    BBR_SIMD_AVX2,
    BBR_SIMD_AVX512,
} BBR_SimdLevel;

typedef BBR_SimdLevel BBR_TransformSimdLevel;

#define BBR_TRANSFORM_SIMD_SCALAR BBR_SIMD_SCALAR
#define BBR_TRANSFORM_SIMD_SSE2 BBR_SIMD_SSE2
#define BBR_TRANSFORM_SIMD_AVX BBR_SIMD_AVX
#define BBR_TRANSFORM_SIMD_AVX2 BBR_SIMD_AVX2
#define BBR_TRANSFORM_SIMD_AVX512 BBR_SIMD_AVX512

void bbr_simd_runtime_init(void);
BBR_SimdLevel bbr_simd_level(void);
const char *bbr_simd_level_name(void);

void bbr_transform_runtime_init(void);
BBR_TransformTrianglesFn bbr_transform_triangles_fn(void);
BBR_TransformSimdLevel bbr_transform_simd_level(void);
const char *bbr_transform_simd_level_name(void);

MeshCullCollectFn mesh_cull_collect_fn(void);
MeshCullLeafProcessor mesh_cull_leaf_processor_fn(void);

#if BBR_SIMD_HAVE_SSE2
void bbr_transform_tris_sse2(const BBR_CameraTransform *xf,
                             const BBR_ModelSpaceVertex *verts,
                             const u32 *indices,
                             u32 triangle_count,
                             BBR_CameraVertex *out_vertices);

void mesh_cull_process_leaf_sse2(const MeshCuller *culler,
                                 const MeshCullFrameCtx *frame,
                                 const MeshCullInstanceCtx *instance,
                                 u32 order_begin,
                                 u32 order_count,
                                 MeshCullCollectState *state);

bool mesh_cull_collect_sse2(const MeshCuller *culler,
                            const MeshCullFrameCtx *frame,
                            const MeshCullInstanceCtx *instance,
                            u32 *out_indices,
                            u32 out_capacity,
                            u32 *out_index_count,
                            MeshCullResult *out_result);
#endif

#if BBR_SIMD_HAVE_AVX
void bbr_transform_tris_avx(const BBR_CameraTransform *xf,
                            const BBR_ModelSpaceVertex *verts,
                            const u32 *indices,
                            u32 triangle_count,
                            BBR_CameraVertex *out_vertices);
void bbr_transform_tris_avx2(const BBR_CameraTransform *xf,
                             const BBR_ModelSpaceVertex *verts,
                             const u32 *indices,
                             u32 triangle_count,
                             BBR_CameraVertex *out_vertices);

void mesh_cull_process_leaf_avx(const MeshCuller *culler,
                                const MeshCullFrameCtx *frame,
                                const MeshCullInstanceCtx *instance,
                                u32 order_begin,
                                u32 order_count,
                                MeshCullCollectState *state);

bool mesh_cull_collect_avx(const MeshCuller *culler,
                           const MeshCullFrameCtx *frame,
                           const MeshCullInstanceCtx *instance,
                           u32 *out_indices,
                           u32 out_capacity,
                           u32 *out_index_count,
                           MeshCullResult *out_result);
#endif

#if BBR_SIMD_HAVE_AVX512
void bbr_transform_tris_avx512(const BBR_CameraTransform *xf,
                               const BBR_ModelSpaceVertex *verts,
                               const u32 *indices,
                               u32 triangle_count,
                               BBR_CameraVertex *out_vertices);
#endif

#endif
