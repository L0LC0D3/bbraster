#include "mesh_culler.h"

#include <stdlib.h>
#include <string.h>
#include <math.h>

typedef struct MeshCullClustersSoA {
    u32 *start_index;
    u32 *index_count;
    f32 *cx;
    f32 *cy;
    f32 *cz;
    f32 *radius;
} MeshCullClustersSoA;

typedef struct MeshCullNodesSoA {
    f32 *cx;
    f32 *cy;
    f32 *cz;
    f32 *radius;
    u32 *start;
    u32 *count;
    s32 *left;
    s32 *right;
    u8 *leaf;
} MeshCullNodesSoA;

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

static void rotate_model_point_precomputed(f32 x,
                                           f32 y,
                                           f32 z,
                                           f32 cy,
                                           f32 sy,
                                           f32 cx,
                                           f32 sx,
                                           f32 *out_x,
                                           f32 *out_y,
                                           f32 *out_z) {
    const f32 x_yaw = cy * x + sy * z;
    const f32 z_yaw = -sy * x + cy * z;
    const f32 y_pitch = cx * y - sx * z_yaw;
    const f32 z_pitch = sx * y + cx * z_yaw;
    *out_x = x_yaw;
    *out_y = y_pitch;
    *out_z = z_pitch;
}

static bool sphere_intersects_frustum_camera(const MeshCullView *view, f32 x, f32 y, f32 z, f32 radius) {
    if (z + radius < view->near_plane) return false;
    if (z - radius > view->far_plane) return false;
    if ((x - z * view->tan_half_x) > radius * view->x_plane_scale) return false;
    if ((-x - z * view->tan_half_x) > radius * view->x_plane_scale) return false;
    if ((y - z * view->tan_half_y) > radius * view->y_plane_scale) return false;
    if ((-y - z * view->tan_half_y) > radius * view->y_plane_scale) return false;
    return true;
}

static bool sphere_intersects_frustum_world(const MeshCullView *view,
                                            f32 wx,
                                            f32 wy,
                                            f32 wz,
                                            f32 radius) {
    const f32 rel_x = wx - view->cam_x;
    const f32 rel_y = wy - view->cam_y;
    const f32 rel_z = wz - view->cam_z;
    const f32 cx = rel_x * view->right_x + rel_z * view->right_z;
    const f32 cy = rel_x * view->up_x + rel_y * view->up_y + rel_z * view->up_z;
    const f32 cz = rel_x * view->fwd_x + rel_y * view->fwd_y + rel_z * view->fwd_z;
    return sphere_intersects_frustum_camera(view, cx, cy, cz, radius);
}

static f32 world_to_camera_z(const MeshCullView *view, f32 wx, f32 wy, f32 wz) {
    const f32 rel_x = wx - view->cam_x;
    const f32 rel_y = wy - view->cam_y;
    const f32 rel_z = wz - view->cam_z;
    return rel_x * view->fwd_x + rel_y * view->fwd_y + rel_z * view->fwd_z;
}

static bool build_cluster_bounds(MeshCuller *culler, u32 cluster_index, const BBR_Vertex3D *vertices, const u32 *indices) {
    if (culler->clusters.index_count[cluster_index] == 0u) {
        return false;
    }
    const u32 start_index = culler->clusters.start_index[cluster_index];
    const u32 index_count = culler->clusters.index_count[cluster_index];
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
        if (d2 > r2) r2 = d2;
    }
    culler->clusters.cx[cluster_index] = cx;
    culler->clusters.cy[cluster_index] = cy;
    culler->clusters.cz[cluster_index] = cz;
    culler->clusters.radius[cluster_index] = sqrtf(r2);
    return true;
}

static void compute_range_bounds(const MeshCuller *culler, u32 start, u32 count, f32 *out_cx, f32 *out_cy, f32 *out_cz, f32 *out_r) {
    f32 min_x = 1.0e30f;
    f32 min_y = 1.0e30f;
    f32 min_z = 1.0e30f;
    f32 max_x = -1.0e30f;
    f32 max_y = -1.0e30f;
    f32 max_z = -1.0e30f;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const f32 cxc = culler->clusters.cx[ci];
        const f32 cyc = culler->clusters.cy[ci];
        const f32 czc = culler->clusters.cz[ci];
        const f32 rc = culler->clusters.radius[ci];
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
        const f32 dx = culler->clusters.cx[ci] - cx;
        const f32 dy = culler->clusters.cy[ci] - cy;
        const f32 dz = culler->clusters.cz[ci] - cz;
        const f32 d = sqrtf(dx * dx + dy * dy + dz * dz) + culler->clusters.radius[ci];
        if (d > radius) radius = d;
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

    f32 min_cx = 1.0e30f, min_cy = 1.0e30f, min_cz = 1.0e30f;
    f32 max_cx = -1.0e30f, max_cy = -1.0e30f, max_cz = -1.0e30f;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const f32 cxc = culler->clusters.cx[ci];
        const f32 cyc = culler->clusters.cy[ci];
        const f32 czc = culler->clusters.cz[ci];
        if (cxc < min_cx) min_cx = cxc;
        if (cyc < min_cy) min_cy = cyc;
        if (czc < min_cz) min_cz = czc;
        if (cxc > max_cx) max_cx = cxc;
        if (cyc > max_cy) max_cy = cyc;
        if (czc > max_cz) max_cz = czc;
    }
    const f32 ex = max_cx - min_cx;
    const f32 ey = max_cy - min_cy;
    const f32 ez = max_cz - min_cz;
    const s32 axis = (ex >= ey && ex >= ez) ? 0 : ((ey >= ez) ? 1 : 2);
    const f32 mid = (axis == 0) ? (min_cx + max_cx) * 0.5f : ((axis == 1) ? (min_cy + max_cy) * 0.5f : (min_cz + max_cz) * 0.5f);

    u32 left_count = 0u;
    for (u32 i = 0u; i < count; ++i) {
        const u32 ci = culler->cluster_order[start + i];
        const f32 v = (axis == 0) ? culler->clusters.cx[ci] : ((axis == 1) ? culler->clusters.cy[ci] : culler->clusters.cz[ci]);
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
    culler->clusters.cx = (f32 *)malloc((size_t)cluster_count * sizeof(f32));
    culler->clusters.cy = (f32 *)malloc((size_t)cluster_count * sizeof(f32));
    culler->clusters.cz = (f32 *)malloc((size_t)cluster_count * sizeof(f32));
    culler->clusters.radius = (f32 *)malloc((size_t)cluster_count * sizeof(f32));
    culler->cluster_order = (u32 *)malloc((size_t)cluster_count * sizeof(u32));
    const u32 node_capacity = cluster_count * 2u;
    culler->nodes.cx = (f32 *)malloc((size_t)node_capacity * sizeof(f32));
    culler->nodes.cy = (f32 *)malloc((size_t)node_capacity * sizeof(f32));
    culler->nodes.cz = (f32 *)malloc((size_t)node_capacity * sizeof(f32));
    culler->nodes.radius = (f32 *)malloc((size_t)node_capacity * sizeof(f32));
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
    const f32 abs_scale = fabsf(instance->scale);
    const f32 model_cy = cosf(instance->yaw);
    const f32 model_sy = sinf(instance->yaw);
    const f32 model_cx = cosf(instance->pitch);
    const f32 model_sx = sinf(instance->pitch);

    s32 stack[512];
    s32 stack_top = 0;
    stack[stack_top++] = culler->root_node;
    while (stack_top > 0) {
        const s32 ni = stack[--stack_top];
        if (ni < 0) continue;
        f32 nx, ny, nz;
        rotate_model_point_precomputed(culler->nodes.cx[ni] * instance->scale,
                                       culler->nodes.cy[ni] * instance->scale,
                                       culler->nodes.cz[ni] * instance->scale,
                                       model_cy,
                                       model_sy,
                                       model_cx,
                                       model_sx,
                                       &nx,
                                       &ny,
                                       &nz);
        nx += instance->tx;
        ny += instance->ty;
        nz += instance->tz;
        const f32 nr = culler->nodes.radius[ni] * abs_scale;
        if (out_result != NULL) ++out_result->tested_nodes;
        if (!sphere_intersects_frustum_world(view, nx, ny, nz, nr)) continue;

        if (culler->nodes.leaf[ni] == 0u) {
            const s32 left = culler->nodes.left[ni];
            const s32 right = culler->nodes.right[ni];
            if (left >= 0 && right >= 0 && stack_top + 2 <= (s32)BBR_ARRAY_COUNT(stack)) {
                f32 lwx, lwy, lwz;
                f32 rwx, rwy, rwz;
                rotate_model_point_precomputed(culler->nodes.cx[left] * instance->scale,
                                               culler->nodes.cy[left] * instance->scale,
                                               culler->nodes.cz[left] * instance->scale,
                                               model_cy,
                                               model_sy,
                                               model_cx,
                                               model_sx,
                                               &lwx,
                                               &lwy,
                                               &lwz);
                rotate_model_point_precomputed(culler->nodes.cx[right] * instance->scale,
                                               culler->nodes.cy[right] * instance->scale,
                                               culler->nodes.cz[right] * instance->scale,
                                               model_cy,
                                               model_sy,
                                               model_cx,
                                               model_sx,
                                               &rwx,
                                               &rwy,
                                               &rwz);
                lwx += instance->tx;
                lwy += instance->ty;
                lwz += instance->tz;
                rwx += instance->tx;
                rwy += instance->ty;
                rwz += instance->tz;

                const f32 left_near = world_to_camera_z(view, lwx, lwy, lwz) - culler->nodes.radius[left] * abs_scale;
                const f32 right_near = world_to_camera_z(view, rwx, rwy, rwz) - culler->nodes.radius[right] * abs_scale;

                if (left_near <= right_near) {
                    stack[stack_top++] = right; /* far first so near pops first */
                    stack[stack_top++] = left;
                } else {
                    stack[stack_top++] = left; /* far first so near pops first */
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
            f32 cx, cy, cz;
            rotate_model_point_precomputed(culler->clusters.cx[ci] * instance->scale,
                                           culler->clusters.cy[ci] * instance->scale,
                                           culler->clusters.cz[ci] * instance->scale,
                                           model_cy,
                                           model_sy,
                                           model_cx,
                                           model_sx,
                                           &cx,
                                           &cy,
                                           &cz);
            cx += instance->tx;
            cy += instance->ty;
            cz += instance->tz;
            const f32 cr = culler->clusters.radius[ci] * abs_scale;
            if (out_result != NULL) ++out_result->tested_clusters;
            if (!sphere_intersects_frustum_world(view, cx, cy, cz, cr)) {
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
