#include "mesh_cull_internal.h"
#include "mesh_culler_simd_common.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#if defined(_MSC_VER)
#include <intrin.h>
#elif defined(__GNUC__) || defined(__clang__)
#if defined(__x86_64__) || defined(__i386__) || defined(_M_IX86) || defined(_M_X64)
#include <cpuid.h>
#define BBR_MESH_CULL_CPUID 1
#endif
#endif

#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
#define BBR_MESH_CULL_X86 1
#else
#define BBR_MESH_CULL_X86 0
#endif

static MeshCullCollectFn g_mesh_cull_collect = mesh_cull_collect_scalar;
static MeshCullSimdLevel g_mesh_cull_simd_level = MESH_CULL_SIMD_SCALAR;
static bool g_mesh_cull_runtime_initialized = false;

#if BBR_MESH_CULL_X86

typedef struct MeshCullCpuFeatures {
    bool sse2;
    bool avx;
} MeshCullCpuFeatures;

static void mesh_cull_cpuid_leaf(u32 leaf, u32 *eax, u32 *ebx, u32 *ecx, u32 *edx) {
#if defined(_MSC_VER)
    int regs[4] = {0};
    __cpuidex(regs, (int)leaf, 0);
    *eax = (u32)regs[0];
    *ebx = (u32)regs[1];
    *ecx = (u32)regs[2];
    *edx = (u32)regs[3];
#elif defined(BBR_MESH_CULL_CPUID)
    unsigned int a = 0u;
    unsigned int b = 0u;
    unsigned int c = 0u;
    unsigned int d = 0u;
    if (!__get_cpuid(leaf, &a, &b, &c, &d)) {
        a = 0u;
        b = 0u;
        c = 0u;
        d = 0u;
    }
    *eax = a;
    *ebx = b;
    *ecx = c;
    *edx = d;
#else
    *eax = 0u;
    *ebx = 0u;
    *ecx = 0u;
    *edx = 0u;
    BBR_UNUSED(leaf);
#endif
}

static u32 mesh_cull_read_xcr0(void) {
#if defined(_MSC_VER)
    return (u32)_xgetbv(0);
#elif defined(__GNUC__) || defined(__clang__)
    u32 eax = 0u;
    u32 edx = 0u;
#if defined(__i386__) && defined(__GNUC__) && !defined(__clang__)
    __asm__ volatile("xgetbv" : "=a"(eax), "=d"(edx) : "c"(0) :);
#else
    eax = (u32)__builtin_ia32_xgetbv(0);
    edx = 0u;
#endif
    BBR_UNUSED(edx);
    return eax;
#else
    return 0u;
#endif
}

static bool mesh_cull_os_supports_avx(void) {
    return (mesh_cull_read_xcr0() & 0x6u) == 0x6u;
}

static void mesh_cull_cpu_detect_simd(MeshCullCpuFeatures *out) {
    memset(out, 0, sizeof(*out));

    u32 max_leaf = 0u;
    u32 eax = 0u;
    u32 ebx = 0u;
    u32 ecx = 0u;
    u32 edx = 0u;
    mesh_cull_cpuid_leaf(0u, &max_leaf, &ebx, &ecx, &edx);
    if (max_leaf < 1u) {
        return;
    }

    mesh_cull_cpuid_leaf(1u, &eax, &ebx, &ecx, &edx);
    out->sse2 = (edx & (1u << 26)) != 0u;
    const bool cpu_avx = (ecx & (1u << 28)) != 0u;
    out->avx = cpu_avx && mesh_cull_os_supports_avx();
}

#endif /* BBR_MESH_CULL_X86 */

void mesh_cull_frame_ctx_from_view(const MeshCullView *view, MeshCullFrameCtx *out) {
    out->cam_x = view->cam_x;
    out->cam_y = view->cam_y;
    out->cam_z = view->cam_z;
    out->near_plane = view->near_plane;
    out->far_plane = view->far_plane;
    out->tan_half_x = view->tan_half_x;
    out->tan_half_y = view->tan_half_y;
    out->x_plane_scale = view->x_plane_scale;
    out->y_plane_scale = view->y_plane_scale;
    out->right_x = view->right_x;
    out->right_z = view->right_z;
    out->up_x = view->up_x;
    out->up_y = view->up_y;
    out->up_z = view->up_z;
    out->fwd_x = view->fwd_x;
    out->fwd_y = view->fwd_y;
    out->fwd_z = view->fwd_z;
}

void mesh_cull_instance_ctx_from_instance(const MeshCullInstance *instance, MeshCullInstanceCtx *out) {
    out->tx = instance->tx;
    out->ty = instance->ty;
    out->tz = instance->tz;
    out->scale = instance->scale;
    out->abs_scale = (instance->scale < 0.0f) ? -instance->scale : instance->scale;
    out->cy = cosf(instance->yaw);
    out->sy = sinf(instance->yaw);
    out->cx = cosf(instance->pitch);
    out->sx = sinf(instance->pitch);
}

MeshCullCollectFn mesh_cull_collect_fn(void) {
    return g_mesh_cull_collect;
}

MeshCullSimdLevel mesh_cull_simd_level(void) {
    return g_mesh_cull_simd_level;
}

const char *mesh_culler_simd_level_name(void) {
    switch (g_mesh_cull_simd_level) {
    case MESH_CULL_SIMD_AVX:
        return "avx";
    case MESH_CULL_SIMD_SSE2:
        return "sse2";
    default:
        return "scalar";
    }
}

void mesh_cull_runtime_init(void) {
    if (g_mesh_cull_runtime_initialized) {
        return;
    }
    g_mesh_cull_runtime_initialized = true;

    g_mesh_cull_collect = mesh_cull_collect_scalar;
    g_mesh_cull_simd_level = MESH_CULL_SIMD_SCALAR;

#if BBR_MESH_CULL_X86
    MeshCullCpuFeatures features;
    mesh_cull_cpu_detect_simd(&features);

#if defined(BBR_MESH_CULL_HAVE_SSE2)
#if defined(__x86_64__) || defined(_M_X64)
    /* SSE2 is baseline on x64; still probe for wider SIMD. */
    g_mesh_cull_collect = mesh_cull_collect_sse2;
    g_mesh_cull_simd_level = MESH_CULL_SIMD_SSE2;
#else
    if (features.sse2) {
        g_mesh_cull_collect = mesh_cull_collect_sse2;
        g_mesh_cull_simd_level = MESH_CULL_SIMD_SSE2;
    }
#endif
#endif

#if defined(BBR_MESH_CULL_HAVE_AVX)
    if (features.avx) {
        g_mesh_cull_collect = mesh_cull_collect_avx;
        g_mesh_cull_simd_level = MESH_CULL_SIMD_AVX;
    }
#endif
#endif /* BBR_MESH_CULL_X86 */
}

void mesh_culler_runtime_init(void) {
    mesh_cull_runtime_init();
}

static f32 mesh_cull_node_near_depth(const MeshCullFrameCtx *frame,
                                     const MeshCullInstanceCtx *instance,
                                     const MeshCullBvhNode *node) {
    f32 cam_x = 0.0f;
    f32 cam_y = 0.0f;
    f32 cam_z = 0.0f;
    f32 cam_r = 0.0f;
    mesh_cull_model_sphere_to_camera(instance,
                                     frame,
                                     node->cx,
                                     node->cy,
                                     node->cz,
                                     node->radius,
                                     &cam_x,
                                     &cam_y,
                                     &cam_z,
                                     &cam_r);
    BBR_UNUSED(cam_x);
    BBR_UNUSED(cam_y);
    BBR_UNUSED(cam_r);
    return cam_z;
}

bool mesh_cull_try_collect_fast_path(const MeshCuller *culler,
                                     const MeshCullFrameCtx *frame,
                                     const MeshCullInstanceCtx *instance,
                                     u32 *out_index_count,
                                     MeshCullResult *out_result) {
    if (culler->root_node < 0) {
        return false;
    }

    const MeshCullBvhNode *root = &culler->nodes[(u32)culler->root_node];
    f32 cam_x = 0.0f;
    f32 cam_y = 0.0f;
    f32 cam_z = 0.0f;
    f32 cam_r = 0.0f;
    mesh_cull_model_sphere_to_camera(instance,
                                     frame,
                                     root->cx,
                                     root->cy,
                                     root->cz,
                                     root->radius,
                                     &cam_x,
                                     &cam_y,
                                     &cam_z,
                                     &cam_r);

    if (out_result != NULL) {
        out_result->tested_nodes = 1u;
    }

    if (!mesh_cull_sphere_visible_camera(frame, cam_x, cam_y, cam_z, cam_r)) {
        *out_index_count = 0u;
        return true;
    }

    if (!mesh_cull_sphere_fully_inside_camera(frame, cam_x, cam_y, cam_z, cam_r)) {
        return false;
    }

    *out_index_count = culler->index_count;
    if (out_result != NULL) {
        out_result->tested_clusters = culler->cluster_count;
        out_result->visible_clusters = culler->cluster_count;
        out_result->visible_triangles = culler->index_count / 3u;
        out_result->draw_original_indices = true;
    }
    return true;
}

static void mesh_cull_emit_subtree(const MeshCuller *culler, s32 node_index, MeshCullCollectState *state) {
    if (node_index < 0) {
        return;
    }

    const MeshCullBvhNode *node = &culler->nodes[(u32)node_index];
    if (node->is_leaf != 0u) {
        for (u32 i = 0u; i < node->order_count; ++i) {
            const u32 cluster_index = culler->cluster_order[node->order_begin + i];
            const MeshCullCluster *cluster = &culler->clusters[cluster_index];
            if (state->result != NULL) {
                ++state->result->tested_clusters;
            }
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
        return;
    }

    mesh_cull_emit_subtree(culler, node->child_left, state);
    if (state->out_index_count != 0xffffffffu) {
        mesh_cull_emit_subtree(culler, node->child_right, state);
    }
}

void mesh_cull_process_leaf_scalar(const MeshCuller *culler,
                                   const MeshCullFrameCtx *frame,
                                   const MeshCullInstanceCtx *instance,
                                   u32 order_begin,
                                   u32 order_count,
                                   MeshCullCollectState *state) {
    for (u32 i = 0u; i < order_count; ++i) {
        const u32 cluster_index = culler->cluster_order[order_begin + i];
        const MeshCullCluster *cluster = &culler->clusters[cluster_index];
        if (state->result != NULL) {
            ++state->result->tested_clusters;
        }

        f32 cam_x = 0.0f;
        f32 cam_y = 0.0f;
        f32 cam_z = 0.0f;
        f32 cam_r = 0.0f;
        mesh_cull_model_sphere_to_camera(instance,
                                         frame,
                                         cluster->cx,
                                         cluster->cy,
                                         cluster->cz,
                                         cluster->radius,
                                         &cam_x,
                                         &cam_y,
                                         &cam_z,
                                         &cam_r);
        if (!mesh_cull_sphere_visible_camera(frame, cam_x, cam_y, cam_z, cam_r)) {
            continue;
        }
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
}

bool mesh_cull_traverse(const MeshCuller *culler,
                               const MeshCullFrameCtx *frame,
                               const MeshCullInstanceCtx *instance,
                               MeshCullLeafProcessor leaf_fn,
                               MeshCullCollectState *state) {
    s32 stack[512];
    s32 stack_top = 0;
    stack[stack_top++] = culler->root_node;

    while (stack_top > 0) {
        const s32 node_index = stack[--stack_top];
        if (node_index < 0) {
            continue;
        }

        const MeshCullBvhNode *node = &culler->nodes[(u32)node_index];
        f32 cam_x = 0.0f;
        f32 cam_y = 0.0f;
        f32 cam_z = 0.0f;
        f32 cam_r = 0.0f;
        mesh_cull_model_sphere_to_camera(instance,
                                         frame,
                                         node->cx,
                                         node->cy,
                                         node->cz,
                                         node->radius,
                                         &cam_x,
                                         &cam_y,
                                         &cam_z,
                                         &cam_r);
        if (state->result != NULL) {
            ++state->result->tested_nodes;
        }
        if (!mesh_cull_sphere_visible_camera(frame, cam_x, cam_y, cam_z, cam_r)) {
            continue;
        }

        if (mesh_cull_sphere_fully_inside_camera(frame, cam_x, cam_y, cam_z, cam_r)) {
            mesh_cull_emit_subtree(culler, node_index, state);
            if (state->out_index_count == 0xffffffffu) {
                return false;
            }
            continue;
        }

        if (node->is_leaf == 0u) {
            const s32 left = node->child_left;
            const s32 right = node->child_right;
            if (left >= 0 && right >= 0 && stack_top + 2 <= (s32)BBR_ARRAY_COUNT(stack)) {
                const MeshCullBvhNode *left_node = &culler->nodes[(u32)left];
                const MeshCullBvhNode *right_node = &culler->nodes[(u32)right];
                const f32 left_near = mesh_cull_node_near_depth(frame, instance, left_node);
                const f32 right_near = mesh_cull_node_near_depth(frame, instance, right_node);
                if (left_near <= right_near) {
                    stack[stack_top++] = right;
                    stack[stack_top++] = left;
                } else {
                    stack[stack_top++] = left;
                    stack[stack_top++] = right;
                }
            } else if (stack_top + 2 <= (s32)BBR_ARRAY_COUNT(stack)) {
                stack[stack_top++] = left;
                stack[stack_top++] = right;
            }
            continue;
        }

        leaf_fn(culler, frame, instance, node->order_begin, node->order_count, state);
        if (state->out_index_count == 0xffffffffu) {
            return false;
        }
    }
    return true;
}

bool mesh_cull_collect_with_leaf(const MeshCuller *culler,
                                 const MeshCullFrameCtx *frame,
                                 const MeshCullInstanceCtx *instance,
                                 MeshCullLeafProcessor leaf_fn,
                                 u32 *out_indices,
                                 u32 out_capacity,
                                 u32 *out_index_count,
                                 MeshCullResult *out_result) {
    if (mesh_cull_try_collect_fast_path(culler, frame, instance, out_index_count, out_result)) {
        return true;
    }

    MeshCullCollectState state = {
        .out_indices = out_indices,
        .out_capacity = out_capacity,
        .out_index_count = 0u,
        .result = out_result,
    };
    if (!mesh_cull_traverse(culler, frame, instance, leaf_fn, &state)) {
        return false;
    }
    if (state.out_index_count == 0xffffffffu) {
        return false;
    }
    *out_index_count = state.out_index_count;
    if (out_result != NULL && state.out_index_count == culler->index_count) {
        out_result->draw_original_indices = true;
    }
    return true;
}

bool mesh_cull_collect_scalar(const MeshCuller *culler,
                              const MeshCullFrameCtx *frame,
                              const MeshCullInstanceCtx *instance,
                              u32 *out_indices,
                              u32 out_capacity,
                              u32 *out_index_count,
                              MeshCullResult *out_result) {
    return mesh_cull_collect_with_leaf(culler,
                                       frame,
                                       instance,
                                       mesh_cull_process_leaf_scalar,
                                       out_indices,
                                       out_capacity,
                                       out_index_count,
                                       out_result);
}

static bool build_cluster_bounds(MeshCuller *culler,
                                 u32 cluster_index,
                                 const BBR_Vertex3D *vertices,
                                 const u32 *indices) {
    const u32 index_count = culler->clusters[cluster_index].index_count;
    if (index_count == 0u) {
        return false;
    }
    const u32 start_index = culler->clusters[cluster_index].index_begin;
    const u32 first_index = indices[start_index];
    f32 min_x = vertices[first_index].x;
    f32 min_y = vertices[first_index].y;
    f32 min_z = vertices[first_index].z;
    f32 max_x = min_x;
    f32 max_y = min_y;
    f32 max_z = min_z;
    for (u32 i = 0u; i < index_count; ++i) {
        const u32 vi = indices[start_index + i];
        const BBR_Vertex3D *v = &vertices[vi];
        if (v->x < min_x) min_x = v->x;
        if (v->y < min_y) min_y = v->y;
        if (v->z < min_z) min_z = v->z;
        if (v->x > max_x) max_x = v->x;
        if (v->y > max_y) max_y = v->y;
        if (v->z > max_z) max_z = v->z;
    }
    const f32 cx = (min_x + max_x) * 0.5f;
    const f32 cy = (min_y + max_y) * 0.5f;
    const f32 cz = (min_z + max_z) * 0.5f;
    f32 r2 = 0.0f;
    for (u32 i = 0u; i < index_count; ++i) {
        const u32 vi = indices[start_index + i];
        const BBR_Vertex3D *v = &vertices[vi];
        const f32 dx = v->x - cx;
        const f32 dy = v->y - cy;
        const f32 dz = v->z - cz;
        const f32 d2 = dx * dx + dy * dy + dz * dz;
        if (d2 > r2) {
            r2 = d2;
        }
    }
    MeshCullCluster *cluster = &culler->clusters[cluster_index];
    cluster->cx = cx;
    cluster->cy = cy;
    cluster->cz = cz;
    cluster->radius = sqrtf(r2);
    return true;
}

static void compute_range_bounds(const MeshCuller *culler,
                                 u32 start,
                                 u32 count,
                                 f32 *out_cx,
                                 f32 *out_cy,
                                 f32 *out_cz,
                                 f32 *out_r) {
    f32 min_x = 1.0e30f;
    f32 min_y = 1.0e30f;
    f32 min_z = 1.0e30f;
    f32 max_x = -1.0e30f;
    f32 max_y = -1.0e30f;
    f32 max_z = -1.0e30f;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const MeshCullCluster *cluster = &culler->clusters[ci];
        const f32 cxc = cluster->cx;
        const f32 cyc = cluster->cy;
        const f32 czc = cluster->cz;
        const f32 rc = cluster->radius;
        if (cxc - rc < min_x) min_x = cxc - rc;
        if (cyc - rc < min_y) min_y = cyc - rc;
        if (czc - rc < min_z) min_z = czc - rc;
        if (cxc + rc > max_x) max_x = cxc + rc;
        if (cyc + rc > max_y) max_y = cyc + rc;
        if (czc + rc > max_z) max_z = czc + rc;
    }
    const f32 cx = (min_x + max_x) * 0.5f;
    const f32 cy = (min_y + max_y) * 0.5f;
    const f32 cz = (min_z + max_z) * 0.5f;
    f32 radius = 0.0f;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const MeshCullCluster *cluster = &culler->clusters[ci];
        const f32 dx = cluster->cx - cx;
        const f32 dy = cluster->cy - cy;
        const f32 dz = cluster->cz - cz;
        const f32 d = sqrtf(dx * dx + dy * dy + dz * dz) + cluster->radius;
        if (d > radius) {
            radius = d;
        }
    }
    *out_cx = cx;
    *out_cy = cy;
    *out_cz = cz;
    *out_r = radius;
}

static s32 build_bvh_node(MeshCuller *culler, u32 start, u32 count) {
    if (count == 0u || culler->node_count >= culler->node_capacity) {
        return -1;
    }
    const u32 node_index = culler->node_count++;
    MeshCullBvhNode *node = &culler->nodes[node_index];
    compute_range_bounds(culler, start, count, &node->cx, &node->cy, &node->cz, &node->radius);
    node->order_begin = start;
    node->order_count = count;
    node->child_left = -1;
    node->child_right = -1;
    node->is_leaf = (u8)(count <= 4u);
    if (node->is_leaf != 0u) {
        return (s32)node_index;
    }

    f32 min_cx = 1.0e30f;
    f32 min_cy = 1.0e30f;
    f32 min_cz = 1.0e30f;
    f32 max_cx = -1.0e30f;
    f32 max_cy = -1.0e30f;
    f32 max_cz = -1.0e30f;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const MeshCullCluster *cluster = &culler->clusters[ci];
        if (cluster->cx < min_cx) min_cx = cluster->cx;
        if (cluster->cy < min_cy) min_cy = cluster->cy;
        if (cluster->cz < min_cz) min_cz = cluster->cz;
        if (cluster->cx > max_cx) max_cx = cluster->cx;
        if (cluster->cy > max_cy) max_cy = cluster->cy;
        if (cluster->cz > max_cz) max_cz = cluster->cz;
    }
    const f32 ex = max_cx - min_cx;
    const f32 ey = max_cy - min_cy;
    const f32 ez = max_cz - min_cz;
    const s32 axis = (ex >= ey && ex >= ez) ? 0 : ((ey >= ez) ? 1 : 2);
    const f32 mid = (axis == 0) ? ((min_cx + max_cx) * 0.5f) : ((axis == 1) ? ((min_cy + max_cy) * 0.5f) : ((min_cz + max_cz) * 0.5f));

    u32 left_count = 0u;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const f32 v = (axis == 0) ? culler->clusters[ci].cx : ((axis == 1) ? culler->clusters[ci].cy : culler->clusters[ci].cz);
        if (v < mid) {
            const u32 dst = start + left_count;
            const u32 tmp = culler->cluster_order[dst];
            culler->cluster_order[dst] = ci;
            culler->cluster_order[start + i] = tmp;
            ++left_count;
        }
    }
    if (left_count == 0u || left_count == count) {
        left_count = count / 2u;
    }
    const u32 right_count = count - left_count;
    node->child_left = build_bvh_node(culler, start, left_count);
    node->child_right = build_bvh_node(culler, start + left_count, right_count);
    if (node->child_left < 0 || node->child_right < 0) {
        node->is_leaf = 1u;
        node->child_left = -1;
        node->child_right = -1;
    }
    return (s32)node_index;
}

void mesh_cull_view_from_perspective(MeshCullView *out,
                                     f32 cam_x,
                                     f32 cam_y,
                                     f32 cam_z,
                                     f32 near_plane,
                                     f32 far_plane,
                                     s32 viewport_width,
                                     s32 viewport_height,
                                     f32 focal_length,
                                     const BBR_CameraBasis *basis) {
    BBR_PerspectiveFrustum frustum;
    bbr_perspective_frustum_from_viewport(viewport_width,
                                          viewport_height,
                                          focal_length,
                                          near_plane,
                                          far_plane,
                                          &frustum);
    out->cam_x = cam_x;
    out->cam_y = cam_y;
    out->cam_z = cam_z;
    out->near_plane = near_plane;
    out->far_plane = far_plane;
    out->tan_half_x = frustum.tan_half_x;
    out->tan_half_y = frustum.tan_half_y;
    out->x_plane_scale = frustum.x_plane_scale;
    out->y_plane_scale = frustum.y_plane_scale;
    out->fwd_x = basis->fwd_x;
    out->fwd_y = basis->fwd_y;
    out->fwd_z = basis->fwd_z;
    out->right_x = basis->right_x;
    out->right_z = basis->right_z;
    out->up_x = basis->up_x;
    out->up_y = basis->up_y;
    out->up_z = basis->up_z;
}

bool mesh_culler_build(MeshCuller **out_culler, const MeshCullBuildDesc *desc) {
    if (out_culler == NULL || desc == NULL) {
        return false;
    }
    *out_culler = NULL;
    if (desc->vertices == NULL || desc->indices_u32 == NULL || desc->vertex_count == 0u || desc->index_count == 0u) {
        return false;
    }
    if ((desc->index_count % 3u) != 0u) {
        return false;
    }

    mesh_cull_runtime_init();

    const u32 cluster_tris = (desc->cluster_triangle_count == 0u) ? 128u : desc->cluster_triangle_count;
    const u32 cluster_indices = cluster_tris * 3u;
    const u32 cluster_count = (desc->index_count + cluster_indices - 1u) / cluster_indices;
    if (cluster_count == 0u) {
        return false;
    }

    MeshCuller *culler = (MeshCuller *)calloc(1u, sizeof(MeshCuller));
    if (culler == NULL) {
        return false;
    }

    culler->clusters = (MeshCullCluster *)malloc((size_t)cluster_count * sizeof(MeshCullCluster));
    culler->cluster_order = (u32 *)malloc((size_t)cluster_count * sizeof(u32));
    culler->node_capacity = cluster_count * 2u;
    culler->nodes = (MeshCullBvhNode *)malloc((size_t)culler->node_capacity * sizeof(MeshCullBvhNode));
    if (culler->clusters == NULL || culler->cluster_order == NULL || culler->nodes == NULL) {
        mesh_culler_destroy(culler);
        return false;
    }

    culler->vertices = desc->vertices;
    culler->vertex_count = desc->vertex_count;
    culler->indices_u32 = desc->indices_u32;
    culler->index_count = desc->index_count;
    culler->cluster_count = cluster_count;

    for (u32 i = 0u; i < cluster_count; ++i) {
        MeshCullCluster *cluster = &culler->clusters[i];
        cluster->index_begin = i * cluster_indices;
        cluster->index_count = cluster_indices;
        if (cluster->index_begin + cluster->index_count > desc->index_count) {
            cluster->index_count = desc->index_count - cluster->index_begin;
        }
        if (!build_cluster_bounds(culler, i, desc->vertices, desc->indices_u32)) {
            mesh_culler_destroy(culler);
            return false;
        }
        culler->cluster_order[i] = i;
    }

    culler->root_node = build_bvh_node(culler, 0u, cluster_count);
    if (culler->root_node < 0) {
        mesh_culler_destroy(culler);
        return false;
    }

    *out_culler = culler;
    return true;
}

void mesh_culler_destroy(MeshCuller *culler) {
    if (culler == NULL) {
        return;
    }
    free(culler->nodes);
    free(culler->cluster_order);
    free(culler->clusters);
    free(culler);
}

void mesh_cull_frame_from_view(const MeshCullView *view, MeshCullFrame *out_frame) {
    mesh_cull_frame_ctx_from_view(view, out_frame);
}

bool mesh_culler_collect_visible_indices_frame(const MeshCuller *culler,
                                               const MeshCullFrame *frame,
                                               const MeshCullInstance *instance,
                                               u32 *out_indices,
                                               u32 out_capacity,
                                               u32 *out_index_count,
                                               MeshCullResult *out_result) {
    if (culler == NULL || frame == NULL || instance == NULL || out_indices == NULL || out_index_count == NULL) {
        return false;
    }
    *out_index_count = 0u;
    if (out_result != NULL) {
        memset(out_result, 0, sizeof(*out_result));
    }

    MeshCullInstanceCtx instance_ctx;
    mesh_cull_instance_ctx_from_instance(instance, &instance_ctx);
    return mesh_cull_collect_fn()(culler, frame, &instance_ctx, out_indices, out_capacity, out_index_count, out_result);
}

bool mesh_culler_collect_visible_indices(const MeshCuller *culler,
                                         const MeshCullView *view,
                                         const MeshCullInstance *instance,
                                         u32 *out_indices,
                                         u32 out_capacity,
                                         u32 *out_index_count,
                                         MeshCullResult *out_result) {
    if (culler == NULL || view == NULL || instance == NULL || out_indices == NULL || out_index_count == NULL) {
        return false;
    }
    *out_index_count = 0u;
    if (out_result != NULL) {
        memset(out_result, 0, sizeof(*out_result));
    }

    MeshCullFrameCtx frame;
    MeshCullInstanceCtx instance_ctx;
    mesh_cull_frame_ctx_from_view(view, &frame);
    mesh_cull_instance_ctx_from_instance(instance, &instance_ctx);
    return mesh_cull_collect_fn()(culler, &frame, &instance_ctx, out_indices, out_capacity, out_index_count, out_result);
}
