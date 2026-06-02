#include "mesh_culler.h"

#include <stdlib.h>
#include <string.h>
#include <math.h>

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

/* Model-space BVH bounds and traversal use Q12 fixed-point (1/4096 per unit). */
#define MESH_CULL_FRAC 12
#define MESH_CULL_ONE (1 << MESH_CULL_FRAC)
#define MESH_CULL_TRIG_FRAC 15
#define MESH_CULL_TRIG_ONE (1 << MESH_CULL_TRIG_FRAC)

typedef struct MeshCullClustersSoA {
    u32 *start_index;
    u32 *index_count;
    s32 *cx;
    s32 *cy;
    s32 *cz;
    s32 *radius;
} MeshCullClustersSoA;

typedef struct MeshCullNodesSoA {
    s32 *cx;
    s32 *cy;
    s32 *cz;
    s32 *radius;
    u32 *start;
    u32 *count;
    s32 *left;
    s32 *right;
    u8 *leaf;
} MeshCullNodesSoA;

typedef struct MeshCullViewFixed {
    s32 cam_x;
    s32 cam_y;
    s32 cam_z;
    s32 near_plane;
    s32 far_plane;
    s32 tan_half_x;
    s32 tan_half_y;
    s32 x_plane_scale;
    s32 y_plane_scale;
    s32 fwd_x;
    s32 fwd_y;
    s32 fwd_z;
    s32 right_x;
    s32 right_z;
    s32 up_x;
    s32 up_y;
    s32 up_z;
} MeshCullViewFixed;

typedef struct MeshCullInstanceFixed {
    s32 tx;
    s32 ty;
    s32 tz;
    s32 scale;
    s32 abs_scale;
    s32 cy;
    s32 sy;
    s32 cx;
    s32 sx;
} MeshCullInstanceFixed;

struct MeshCuller {
    const BBR_Vertex3D *vertices;
    u32 vertex_count;
    const u32 *indices_u32;
    u32 index_count;
    MeshCullClustersSoA clusters;
    u32 cluster_count;
    u32 *cluster_order;
    MeshCullNodesSoA nodes;
    u32 node_count;
    s32 root_node;
};

static s32 mesh_cull_f32_to_fixed(f32 v) {
    return (s32)lrintf(v * (f32)MESH_CULL_ONE);
}

static s32 mesh_cull_f32_to_trig(f32 v) {
    return (s32)lrintf(v * (f32)MESH_CULL_TRIG_ONE);
}

static u32 mesh_cull_isqrt_u64(u64 n) {
    if (n == 0u) {
        return 0u;
    }
    u64 x = n;
    u64 y = (x + 1u) / 2u;
    while (y < x) {
        x = y;
        y = (x + n / x) / 2u;
    }
    return (u32)x;
}

static s32 mesh_cull_isqrt_ceil_u64(u64 n) {
    const u32 r = mesh_cull_isqrt_u64(n);
    if ((u64)r * (u64)r < n) {
        return (s32)(r + 1u);
    }
    return (s32)r;
}

static s32 mesh_cull_abs_s32(s32 v) {
    return (v < 0) ? -v : v;
}

static s32 mesh_cull_mul_fixed(s32 a, s32 b) {
    return (s32)(((s64)a * (s64)b) >> MESH_CULL_FRAC);
}

static void mesh_cull_view_to_fixed(const MeshCullView *view, MeshCullViewFixed *out) {
    out->cam_x = mesh_cull_f32_to_fixed(view->cam_x);
    out->cam_y = mesh_cull_f32_to_fixed(view->cam_y);
    out->cam_z = mesh_cull_f32_to_fixed(view->cam_z);
    out->near_plane = mesh_cull_f32_to_fixed(view->near_plane);
    out->far_plane = mesh_cull_f32_to_fixed(view->far_plane);
    out->tan_half_x = mesh_cull_f32_to_fixed(view->tan_half_x);
    out->tan_half_y = mesh_cull_f32_to_fixed(view->tan_half_y);
    out->x_plane_scale = mesh_cull_f32_to_fixed(view->x_plane_scale);
    out->y_plane_scale = mesh_cull_f32_to_fixed(view->y_plane_scale);
    out->fwd_x = mesh_cull_f32_to_fixed(view->fwd_x);
    out->fwd_y = mesh_cull_f32_to_fixed(view->fwd_y);
    out->fwd_z = mesh_cull_f32_to_fixed(view->fwd_z);
    out->right_x = mesh_cull_f32_to_fixed(view->right_x);
    out->right_z = mesh_cull_f32_to_fixed(view->right_z);
    out->up_x = mesh_cull_f32_to_fixed(view->up_x);
    out->up_y = mesh_cull_f32_to_fixed(view->up_y);
    out->up_z = mesh_cull_f32_to_fixed(view->up_z);
}

static void mesh_cull_instance_to_fixed(const MeshCullInstance *instance, MeshCullInstanceFixed *out) {
    out->tx = mesh_cull_f32_to_fixed(instance->tx);
    out->ty = mesh_cull_f32_to_fixed(instance->ty);
    out->tz = mesh_cull_f32_to_fixed(instance->tz);
    out->scale = mesh_cull_f32_to_fixed(instance->scale);
    out->abs_scale = mesh_cull_abs_s32(out->scale);
    out->cy = mesh_cull_f32_to_trig(cosf(instance->yaw));
    out->sy = mesh_cull_f32_to_trig(sinf(instance->yaw));
    out->cx = mesh_cull_f32_to_trig(cosf(instance->pitch));
    out->sx = mesh_cull_f32_to_trig(sinf(instance->pitch));
}

static void rotate_model_point_fixed(s32 x,
                                     s32 y,
                                     s32 z,
                                     s32 cy,
                                     s32 sy,
                                     s32 cx,
                                     s32 sx,
                                     s32 *out_x,
                                     s32 *out_y,
                                     s32 *out_z) {
    const s64 x_yaw = ((s64)cy * (s64)x + (s64)sy * (s64)z) >> MESH_CULL_TRIG_FRAC;
    const s64 z_yaw = (-(s64)sy * (s64)x + (s64)cy * (s64)z) >> MESH_CULL_TRIG_FRAC;
    const s64 y_pitch = ((s64)cx * (s64)y - (s64)sx * z_yaw) >> MESH_CULL_TRIG_FRAC;
    const s64 z_pitch = ((s64)sx * (s64)y + (s64)cx * z_yaw) >> MESH_CULL_TRIG_FRAC;
    *out_x = (s32)x_yaw;
    *out_y = (s32)y_pitch;
    *out_z = (s32)z_pitch;
}

static void transform_model_sphere_fixed(const MeshCullInstanceFixed *instance,
                                         s32 mx,
                                         s32 my,
                                         s32 mz,
                                         s32 mr,
                                         s32 *out_wx,
                                         s32 *out_wy,
                                         s32 *out_wz,
                                         s32 *out_wr) {
    const s32 sx = mesh_cull_mul_fixed(mx, instance->scale);
    const s32 sy = mesh_cull_mul_fixed(my, instance->scale);
    const s32 sz = mesh_cull_mul_fixed(mz, instance->scale);
    rotate_model_point_fixed(sx,
                             sy,
                             sz,
                             instance->cy,
                             instance->sy,
                             instance->cx,
                             instance->sx,
                             out_wx,
                             out_wy,
                             out_wz);
    *out_wx += instance->tx;
    *out_wy += instance->ty;
    *out_wz += instance->tz;
    *out_wr = mesh_cull_mul_fixed(mr, instance->abs_scale);
}

static bool sphere_intersects_frustum_camera_fixed(const MeshCullViewFixed *view,
                                                   s32 x,
                                                   s32 y,
                                                   s32 z,
                                                   s32 radius) {
    if (z + radius < view->near_plane) {
        return false;
    }
    if (z - radius > view->far_plane) {
        return false;
    }
    const s64 z_tan_x = ((s64)z * (s64)view->tan_half_x) >> MESH_CULL_FRAC;
    const s64 z_tan_y = ((s64)z * (s64)view->tan_half_y) >> MESH_CULL_FRAC;
    const s64 r_x_scale = ((s64)radius * (s64)view->x_plane_scale) >> MESH_CULL_FRAC;
    const s64 r_y_scale = ((s64)radius * (s64)view->y_plane_scale) >> MESH_CULL_FRAC;
    if ((s64)x - z_tan_x > r_x_scale) {
        return false;
    }
    if (-(s64)x - z_tan_x > r_x_scale) {
        return false;
    }
    if ((s64)y - z_tan_y > r_y_scale) {
        return false;
    }
    if (-(s64)y - z_tan_y > r_y_scale) {
        return false;
    }
    return true;
}

static bool sphere_intersects_frustum_world_fixed(const MeshCullViewFixed *view,
                                                  s32 wx,
                                                  s32 wy,
                                                  s32 wz,
                                                  s32 radius) {
    const s32 rel_x = wx - view->cam_x;
    const s32 rel_y = wy - view->cam_y;
    const s32 rel_z = wz - view->cam_z;
    const s32 cx = (s32)((((s64)rel_x * (s64)view->right_x) + ((s64)rel_z * (s64)view->right_z)) >> MESH_CULL_FRAC);
    const s32 cy = (s32)((((s64)rel_x * (s64)view->up_x) +
                          ((s64)rel_y * (s64)view->up_y) +
                          ((s64)rel_z * (s64)view->up_z)) >>
                         MESH_CULL_FRAC);
    const s32 cz = (s32)((((s64)rel_x * (s64)view->fwd_x) +
                          ((s64)rel_y * (s64)view->fwd_y) +
                          ((s64)rel_z * (s64)view->fwd_z)) >>
                         MESH_CULL_FRAC);
    return sphere_intersects_frustum_camera_fixed(view, cx, cy, cz, radius);
}

static s32 world_to_camera_z_fixed(const MeshCullViewFixed *view, s32 wx, s32 wy, s32 wz) {
    const s32 rel_x = wx - view->cam_x;
    const s32 rel_y = wy - view->cam_y;
    const s32 rel_z = wz - view->cam_z;
    return (s32)((((s64)rel_x * (s64)view->fwd_x) +
                  ((s64)rel_y * (s64)view->fwd_y) +
                  ((s64)rel_z * (s64)view->fwd_z)) >>
                 MESH_CULL_FRAC);
}

static bool build_cluster_bounds(MeshCuller *culler,
                                 u32 cluster_index,
                                 const BBR_Vertex3D *vertices,
                                 const u32 *indices) {
    if (culler->clusters.index_count[cluster_index] == 0u) {
        return false;
    }
    const u32 start_index = culler->clusters.start_index[cluster_index];
    const u32 index_count = culler->clusters.index_count[cluster_index];
    const u32 first_index = indices[start_index];
    s32 min_x = mesh_cull_f32_to_fixed(vertices[first_index].x);
    s32 min_y = mesh_cull_f32_to_fixed(vertices[first_index].y);
    s32 min_z = mesh_cull_f32_to_fixed(vertices[first_index].z);
    s32 max_x = min_x;
    s32 max_y = min_y;
    s32 max_z = min_z;
    for (u32 i = 0u; i < index_count; ++i) {
        const u32 vi = indices[start_index + i];
        const BBR_Vertex3D *v = &vertices[vi];
        const s32 vx = mesh_cull_f32_to_fixed(v->x);
        const s32 vy = mesh_cull_f32_to_fixed(v->y);
        const s32 vz = mesh_cull_f32_to_fixed(v->z);
        if (vx < min_x) min_x = vx;
        if (vy < min_y) min_y = vy;
        if (vz < min_z) min_z = vz;
        if (vx > max_x) max_x = vx;
        if (vy > max_y) max_y = vy;
        if (vz > max_z) max_z = vz;
    }
    const s32 cx = (min_x + max_x) / 2;
    const s32 cy = (min_y + max_y) / 2;
    const s32 cz = (min_z + max_z) / 2;
    u64 r2 = 0u;
    for (u32 i = 0u; i < index_count; ++i) {
        const u32 vi = indices[start_index + i];
        const BBR_Vertex3D *v = &vertices[vi];
        const s32 vx = mesh_cull_f32_to_fixed(v->x);
        const s32 vy = mesh_cull_f32_to_fixed(v->y);
        const s32 vz = mesh_cull_f32_to_fixed(v->z);
        const s64 dx = (s64)vx - (s64)cx;
        const s64 dy = (s64)vy - (s64)cy;
        const s64 dz = (s64)vz - (s64)cz;
        const u64 d2 = (u64)(dx * dx + dy * dy + dz * dz);
        if (d2 > r2) {
            r2 = d2;
        }
    }
    culler->clusters.cx[cluster_index] = cx;
    culler->clusters.cy[cluster_index] = cy;
    culler->clusters.cz[cluster_index] = cz;
    culler->clusters.radius[cluster_index] = mesh_cull_isqrt_ceil_u64(r2);
    return true;
}

static void compute_range_bounds(const MeshCuller *culler,
                                 u32 start,
                                 u32 count,
                                 s32 *out_cx,
                                 s32 *out_cy,
                                 s32 *out_cz,
                                 s32 *out_r) {
    s32 min_x = 0x7fffffff;
    s32 min_y = 0x7fffffff;
    s32 min_z = 0x7fffffff;
    s32 max_x = (s32)0x80000000;
    s32 max_y = (s32)0x80000000;
    s32 max_z = (s32)0x80000000;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const s32 cxc = culler->clusters.cx[ci];
        const s32 cyc = culler->clusters.cy[ci];
        const s32 czc = culler->clusters.cz[ci];
        const s32 rc = culler->clusters.radius[ci];
        if (cxc - rc < min_x) min_x = cxc - rc;
        if (cyc - rc < min_y) min_y = cyc - rc;
        if (czc - rc < min_z) min_z = czc - rc;
        if (cxc + rc > max_x) max_x = cxc + rc;
        if (cyc + rc > max_y) max_y = cyc + rc;
        if (czc + rc > max_z) max_z = czc + rc;
    }
    const s32 cx = (min_x + max_x) / 2;
    const s32 cy = (min_y + max_y) / 2;
    const s32 cz = (min_z + max_z) / 2;
    s32 radius = 0;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const s64 dx = (s64)culler->clusters.cx[ci] - (s64)cx;
        const s64 dy = (s64)culler->clusters.cy[ci] - (s64)cy;
        const s64 dz = (s64)culler->clusters.cz[ci] - (s64)cz;
        const s32 d = mesh_cull_isqrt_ceil_u64((u64)(dx * dx + dy * dy + dz * dz)) + culler->clusters.radius[ci];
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
    if (count == 0u || culler->node_count >= (culler->cluster_count * 2u)) {
        return -1;
    }
    const s32 node_index = (s32)culler->node_count++;
    compute_range_bounds(culler,
                         start,
                         count,
                         &culler->nodes.cx[node_index],
                         &culler->nodes.cy[node_index],
                         &culler->nodes.cz[node_index],
                         &culler->nodes.radius[node_index]);
    culler->nodes.start[node_index] = start;
    culler->nodes.count[node_index] = count;
    culler->nodes.left[node_index] = -1;
    culler->nodes.right[node_index] = -1;
    culler->nodes.leaf[node_index] = (u8)(count <= 4u);
    if (culler->nodes.leaf[node_index]) {
        return node_index;
    }

    s32 min_cx = 0x7fffffff, min_cy = 0x7fffffff, min_cz = 0x7fffffff;
    s32 max_cx = (s32)0x80000000, max_cy = (s32)0x80000000, max_cz = (s32)0x80000000;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const s32 cxc = culler->clusters.cx[ci];
        const s32 cyc = culler->clusters.cy[ci];
        const s32 czc = culler->clusters.cz[ci];
        if (cxc < min_cx) min_cx = cxc;
        if (cyc < min_cy) min_cy = cyc;
        if (czc < min_cz) min_cz = czc;
        if (cxc > max_cx) max_cx = cxc;
        if (cyc > max_cy) max_cy = cyc;
        if (czc > max_cz) max_cz = czc;
    }
    const s32 ex = max_cx - min_cx;
    const s32 ey = max_cy - min_cy;
    const s32 ez = max_cz - min_cz;
    const s32 axis = (ex >= ey && ex >= ez) ? 0 : ((ey >= ez) ? 1 : 2);
    const s32 mid = (axis == 0) ? ((min_cx + max_cx) / 2) : ((axis == 1) ? ((min_cy + max_cy) / 2) : ((min_cz + max_cz) / 2));

    u32 left_count = 0u;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const s32 v = (axis == 0) ? culler->clusters.cx[ci] : ((axis == 1) ? culler->clusters.cy[ci] : culler->clusters.cz[ci]);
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
    culler->nodes.left[node_index] = build_bvh_node(culler, start, left_count);
    culler->nodes.right[node_index] = build_bvh_node(culler, start + left_count, right_count);
    if (culler->nodes.left[node_index] < 0 || culler->nodes.right[node_index] < 0) {
        culler->nodes.leaf[node_index] = 1u;
        culler->nodes.left[node_index] = -1;
        culler->nodes.right[node_index] = -1;
    }
    return node_index;
}

bool mesh_culler_build(MeshCuller **out_culler, const MeshCullBuildDesc *desc) {
    if (out_culler == NULL || desc == NULL) return false;
    *out_culler = NULL;
    if (desc->vertices == NULL || desc->indices_u32 == NULL || desc->vertex_count == 0u || desc->index_count == 0u) return false;
    if ((desc->index_count % 3u) != 0u) return false;
    const u32 cluster_tris = (desc->cluster_triangle_count == 0u) ? 128u : desc->cluster_triangle_count;
    const u32 cluster_indices = cluster_tris * 3u;
    const u32 cluster_count = (desc->index_count + cluster_indices - 1u) / cluster_indices;
    if (cluster_count == 0u) return false;

    MeshCuller *culler = (MeshCuller *)calloc(1u, sizeof(MeshCuller));
    if (culler == NULL) return false;
    culler->clusters.start_index = (u32 *)malloc((size_t)cluster_count * sizeof(u32));
    culler->clusters.index_count = (u32 *)malloc((size_t)cluster_count * sizeof(u32));
    culler->clusters.cx = (s32 *)malloc((size_t)cluster_count * sizeof(s32));
    culler->clusters.cy = (s32 *)malloc((size_t)cluster_count * sizeof(s32));
    culler->clusters.cz = (s32 *)malloc((size_t)cluster_count * sizeof(s32));
    culler->clusters.radius = (s32 *)malloc((size_t)cluster_count * sizeof(s32));
    culler->cluster_order = (u32 *)malloc((size_t)cluster_count * sizeof(u32));
    const u32 node_capacity = cluster_count * 2u;
    culler->nodes.cx = (s32 *)malloc((size_t)node_capacity * sizeof(s32));
    culler->nodes.cy = (s32 *)malloc((size_t)node_capacity * sizeof(s32));
    culler->nodes.cz = (s32 *)malloc((size_t)node_capacity * sizeof(s32));
    culler->nodes.radius = (s32 *)malloc((size_t)node_capacity * sizeof(s32));
    culler->nodes.start = (u32 *)malloc((size_t)node_capacity * sizeof(u32));
    culler->nodes.count = (u32 *)malloc((size_t)node_capacity * sizeof(u32));
    culler->nodes.left = (s32 *)malloc((size_t)node_capacity * sizeof(s32));
    culler->nodes.right = (s32 *)malloc((size_t)node_capacity * sizeof(s32));
    culler->nodes.leaf = (u8 *)malloc((size_t)node_capacity * sizeof(u8));
    if (culler->clusters.start_index == NULL ||
        culler->clusters.index_count == NULL ||
        culler->clusters.cx == NULL ||
        culler->clusters.cy == NULL ||
        culler->clusters.cz == NULL ||
        culler->clusters.radius == NULL ||
        culler->cluster_order == NULL ||
        culler->nodes.cx == NULL ||
        culler->nodes.cy == NULL ||
        culler->nodes.cz == NULL ||
        culler->nodes.radius == NULL ||
        culler->nodes.start == NULL ||
        culler->nodes.count == NULL ||
        culler->nodes.left == NULL ||
        culler->nodes.right == NULL ||
        culler->nodes.leaf == NULL) {
        mesh_culler_destroy(culler);
        return false;
    }
    culler->vertices = desc->vertices;
    culler->vertex_count = desc->vertex_count;
    culler->indices_u32 = desc->indices_u32;
    culler->index_count = desc->index_count;
    culler->cluster_count = cluster_count;

    for (u32 i = 0u; i < cluster_count; ++i) {
        culler->clusters.start_index[i] = i * cluster_indices;
        culler->clusters.index_count[i] = cluster_indices;
        if (culler->clusters.start_index[i] + culler->clusters.index_count[i] > desc->index_count) {
            culler->clusters.index_count[i] = desc->index_count - culler->clusters.start_index[i];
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
    if (culler == NULL) return;
    free(culler->nodes.leaf);
    free(culler->nodes.right);
    free(culler->nodes.left);
    free(culler->nodes.count);
    free(culler->nodes.start);
    free(culler->nodes.radius);
    free(culler->nodes.cz);
    free(culler->nodes.cy);
    free(culler->nodes.cx);
    free(culler->cluster_order);
    free(culler->clusters.radius);
    free(culler->clusters.cz);
    free(culler->clusters.cy);
    free(culler->clusters.cx);
    free(culler->clusters.index_count);
    free(culler->clusters.start_index);
    free(culler);
}

bool mesh_culler_collect_visible_indices(const MeshCuller *culler,
                                         const MeshCullView *view,
                                         const MeshCullInstance *instance,
                                         u32 *out_indices,
                                         u32 out_capacity,
                                         u32 *out_index_count,
                                         MeshCullResult *out_result) {
    if (culler == NULL || view == NULL || instance == NULL || out_indices == NULL || out_index_count == NULL) return false;
    *out_index_count = 0u;
    if (out_result != NULL) memset(out_result, 0, sizeof(*out_result));

    MeshCullViewFixed view_fixed;
    MeshCullInstanceFixed instance_fixed;
    mesh_cull_view_to_fixed(view, &view_fixed);
    mesh_cull_instance_to_fixed(instance, &instance_fixed);

    s32 stack[512];
    s32 stack_top = 0;
    stack[stack_top++] = culler->root_node;
    while (stack_top > 0) {
        const s32 ni = stack[--stack_top];
        if (ni < 0) continue;

        s32 nx, ny, nz, nr;
        transform_model_sphere_fixed(&instance_fixed,
                                     culler->nodes.cx[ni],
                                     culler->nodes.cy[ni],
                                     culler->nodes.cz[ni],
                                     culler->nodes.radius[ni],
                                     &nx,
                                     &ny,
                                     &nz,
                                     &nr);
        if (out_result != NULL) ++out_result->tested_nodes;
        if (!sphere_intersects_frustum_world_fixed(&view_fixed, nx, ny, nz, nr)) continue;

        if (culler->nodes.leaf[ni] == 0u) {
            const s32 left = culler->nodes.left[ni];
            const s32 right = culler->nodes.right[ni];
            if (left >= 0 && right >= 0 && stack_top + 2 <= (s32)BBR_ARRAY_COUNT(stack)) {
                s32 lwx, lwy, lwz, lwr;
                s32 rwx, rwy, rwz, rwr;
                transform_model_sphere_fixed(&instance_fixed,
                                             culler->nodes.cx[left],
                                             culler->nodes.cy[left],
                                             culler->nodes.cz[left],
                                             culler->nodes.radius[left],
                                             &lwx,
                                             &lwy,
                                             &lwz,
                                             &lwr);
                transform_model_sphere_fixed(&instance_fixed,
                                             culler->nodes.cx[right],
                                             culler->nodes.cy[right],
                                             culler->nodes.cz[right],
                                             culler->nodes.radius[right],
                                             &rwx,
                                             &rwy,
                                             &rwz,
                                             &rwr);
                BBR_UNUSED(lwr);
                BBR_UNUSED(rwr);

                const s32 left_near = world_to_camera_z_fixed(&view_fixed, lwx, lwy, lwz) -
                                      mesh_cull_mul_fixed(culler->nodes.radius[left], instance_fixed.abs_scale);
                const s32 right_near = world_to_camera_z_fixed(&view_fixed, rwx, rwy, rwz) -
                                       mesh_cull_mul_fixed(culler->nodes.radius[right], instance_fixed.abs_scale);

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

        for (u32 i = 0u; i < culler->nodes.count[ni]; ++i) {
            const u32 ci = culler->cluster_order[culler->nodes.start[ni] + i];
            s32 cx, cy, cz, cr;
            transform_model_sphere_fixed(&instance_fixed,
                                         culler->clusters.cx[ci],
                                         culler->clusters.cy[ci],
                                         culler->clusters.cz[ci],
                                         culler->clusters.radius[ci],
                                         &cx,
                                         &cy,
                                         &cz,
                                         &cr);
            if (out_result != NULL) ++out_result->tested_clusters;
            if (!sphere_intersects_frustum_world_fixed(&view_fixed, cx, cy, cz, cr)) {
                continue;
            }
            const u32 cluster_index_count = culler->clusters.index_count[ci];
            if (*out_index_count > out_capacity - cluster_index_count) {
                return false;
            }
            memcpy(out_indices + *out_index_count,
                   culler->indices_u32 + culler->clusters.start_index[ci],
                   (size_t)cluster_index_count * sizeof(u32));
            *out_index_count += cluster_index_count;
            if (out_result != NULL) {
                ++out_result->visible_clusters;
                out_result->visible_triangles += cluster_index_count / 3u;
            }
        }
    }
    return true;
}
