#include "windowapi.h"
#include "helpers.h"
#include "bbraster.h"
#include "model_loader.h"
#include "mesh_culler.h"

#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

static const BBR_Vertex3D k_cube_vertices[8] = {
    {-1.0f, -1.0f, -1.0f, 0xff4040ffu},
    { 1.0f, -1.0f, -1.0f, 0x40ff40ffu},
    { 1.0f,  1.0f, -1.0f, 0x4040ffffu},
    {-1.0f,  1.0f, -1.0f, 0xffff40ffu},
    {-1.0f, -1.0f,  1.0f, 0xff40ffffu},
    { 1.0f, -1.0f,  1.0f, 0x40ffffffu},
    { 1.0f,  1.0f,  1.0f, 0xffffffffu},
    {-1.0f,  1.0f,  1.0f, 0x8090ffffu},
};

static const u32 k_cube_indices_u32[36] = {
    0u, 1u, 2u,  0u, 2u, 3u,
    4u, 6u, 5u,  4u, 7u, 6u,
    0u, 4u, 5u,  0u, 5u, 1u,
    3u, 2u, 6u,  3u, 6u, 7u,
    1u, 5u, 6u,  1u, 6u, 2u,
    0u, 3u, 7u,  0u, 7u, 4u,
};

static const char *cull_mode_name(BBR_CullMode mode) {
    switch (mode) {
        case BBR_CULL_NONE: return "NONE";
        case BBR_CULL_FRONT: return "FRONT";
        case BBR_CULL_BACK: return "BACK";
        default: return "?";
    }
}

static const char *front_face_name(BBR_FrontFace face) {
    switch (face) {
        case BBR_FRONT_FACE_CCW: return "CCW";
        case BBR_FRONT_FACE_CW: return "CW";
        default: return "?";
    }
}

typedef struct ModelBounds {
    f32 min_x;
    f32 min_y;
    f32 min_z;
    f32 max_x;
    f32 max_y;
    f32 max_z;
    f32 center_x;
    f32 center_y;
    f32 center_z;
    f32 radius;
} ModelBounds;

typedef struct DrawInstance {
    f32 tx;
    f32 ty;
    f32 tz;
    f32 sort_key;
    bool visible;
} DrawInstance;

static ModelBounds compute_model_bounds(const BBR_Vertex3D *vertices, u32 vertex_count) {
    ModelBounds bounds = {0};
    if (vertices == NULL || vertex_count == 0u) {
        return bounds;
    }
    f32 min_x = vertices[0].x;
    f32 min_y = vertices[0].y;
    f32 min_z = vertices[0].z;
    f32 max_x = vertices[0].x;
    f32 max_y = vertices[0].y;
    f32 max_z = vertices[0].z;
    for (u32 i = 1u; i < vertex_count; ++i) {
        if (vertices[i].x < min_x) min_x = vertices[i].x;
        if (vertices[i].y < min_y) min_y = vertices[i].y;
        if (vertices[i].z < min_z) min_z = vertices[i].z;
        if (vertices[i].x > max_x) max_x = vertices[i].x;
        if (vertices[i].y > max_y) max_y = vertices[i].y;
        if (vertices[i].z > max_z) max_z = vertices[i].z;
    }
    bounds.min_x = min_x;
    bounds.min_y = min_y;
    bounds.min_z = min_z;
    bounds.max_x = max_x;
    bounds.max_y = max_y;
    bounds.max_z = max_z;
    bounds.center_x = (min_x + max_x) * 0.5f;
    bounds.center_y = (min_y + max_y) * 0.5f;
    bounds.center_z = (min_z + max_z) * 0.5f;
    f32 radius_sq = 0.0f;
    for (u32 i = 0u; i < vertex_count; ++i) {
        const f32 dx = vertices[i].x - bounds.center_x;
        const f32 dy = vertices[i].y - bounds.center_y;
        const f32 dz = vertices[i].z - bounds.center_z;
        const f32 d2 = dx * dx + dy * dy + dz * dz;
        if (d2 > radius_sq) {
            radius_sq = d2;
        }
    }
    bounds.radius = sqrtf(radius_sq);
    return bounds;
}

static bool sphere_intersects_camera_frustum(f32 cam_x,
                                             f32 cam_y,
                                             f32 cam_z,
                                             f32 radius,
                                             f32 near_plane,
                                             f32 far_plane,
                                             f32 tan_half_x,
                                             f32 tan_half_y,
                                             f32 x_plane_scale,
                                             f32 y_plane_scale) {
    if (cam_z + radius < near_plane) return false;
    if (cam_z - radius > far_plane) return false;
    if ((cam_x - cam_z * tan_half_x) > radius * x_plane_scale) return false;
    if ((-cam_x - cam_z * tan_half_x) > radius * x_plane_scale) return false;
    if ((cam_y - cam_z * tan_half_y) > radius * y_plane_scale) return false;
    if ((-cam_y - cam_z * tan_half_y) > radius * y_plane_scale) return false;
    return true;
}

static void occlusion_clear(f32 *depth, s32 width, s32 height) {
    const s32 texel_count = width * height;
    for (s32 i = 0; i < texel_count; ++i) {
        depth[i] = 1.0f;
    }
}

static void world_to_camera(f32 world_x,
                            f32 world_y,
                            f32 world_z,
                            f32 cam_x,
                            f32 cam_y,
                            f32 cam_z,
                            f32 right_x,
                            f32 right_z,
                            f32 up_x,
                            f32 up_y,
                            f32 up_z,
                            f32 fwd_x,
                            f32 fwd_y,
                            f32 fwd_z,
                            f32 *out_x,
                            f32 *out_y,
                            f32 *out_z) {
    const f32 rel_x = world_x - cam_x;
    const f32 rel_y = world_y - cam_y;
    const f32 rel_z = world_z - cam_z;
    *out_x = rel_x * right_x + rel_z * right_z;
    *out_y = rel_x * up_x + rel_y * up_y + rel_z * up_z;
    *out_z = rel_x * fwd_x + rel_y * fwd_y + rel_z * fwd_z;
}

static bool project_instance_aabb_to_occlusion_rect(const ModelBounds *bounds,
                                                    f32 tx,
                                                    f32 ty,
                                                    f32 tz,
                                                    f32 scale,
                                                    f32 cam_x,
                                                    f32 cam_y,
                                                    f32 cam_z,
                                                    f32 right_x,
                                                    f32 right_z,
                                                    f32 up_x,
                                                    f32 up_y,
                                                    f32 up_z,
                                                    f32 fwd_x,
                                                    f32 fwd_y,
                                                    f32 fwd_z,
                                                    f32 near_plane,
                                                    f32 far_plane,
                                                    f32 tan_half_x,
                                                    f32 tan_half_y,
                                                    s32 occlusion_width,
                                                    s32 occlusion_height,
                                                    s32 *out_x0,
                                                    s32 *out_y0,
                                                    s32 *out_x1,
                                                    s32 *out_y1,
                                                    f32 *out_near_depth,
                                                    f32 *out_far_depth) {
    const f32 min_x = bounds->min_x * scale + tx;
    const f32 min_y = bounds->min_y * scale + ty;
    const f32 min_z = bounds->min_z * scale + tz;
    const f32 max_x = bounds->max_x * scale + tx;
    const f32 max_y = bounds->max_y * scale + ty;
    const f32 max_z = bounds->max_z * scale + tz;
    const f32 corner_x[8] = {min_x, max_x, min_x, max_x, min_x, max_x, min_x, max_x};
    const f32 corner_y[8] = {min_y, min_y, max_y, max_y, min_y, min_y, max_y, max_y};
    const f32 corner_z[8] = {min_z, min_z, min_z, min_z, max_z, max_z, max_z, max_z};
    f32 min_sx = (f32)occlusion_width;
    f32 min_sy = (f32)occlusion_height;
    f32 max_sx = 0.0f;
    f32 max_sy = 0.0f;
    f32 nearest_z = far_plane;
    f32 farthest_z = near_plane;
    bool has_projected = false;

    for (u32 i = 0u; i < 8u; ++i) {
        f32 cx, cy, cz;
        world_to_camera(corner_x[i],
                        corner_y[i],
                        corner_z[i],
                        cam_x,
                        cam_y,
                        cam_z,
                        right_x,
                        right_z,
                        up_x,
                        up_y,
                        up_z,
                        fwd_x,
                        fwd_y,
                        fwd_z,
                        &cx,
                        &cy,
                        &cz);
        if (cz <= near_plane || cz >= far_plane) {
            continue;
        }
        const f32 ndc_x = cx / (cz * tan_half_x);
        const f32 ndc_y = cy / (cz * tan_half_y);
        const f32 sx = (ndc_x * 0.5f + 0.5f) * (f32)occlusion_width;
        const f32 sy = (-ndc_y * 0.5f + 0.5f) * (f32)occlusion_height;
        if (sx < min_sx) min_sx = sx;
        if (sy < min_sy) min_sy = sy;
        if (sx > max_sx) max_sx = sx;
        if (sy > max_sy) max_sy = sy;
        if (cz < nearest_z) nearest_z = cz;
        if (cz > farthest_z) farthest_z = cz;
        has_projected = true;
    }
    if (!has_projected) {
        return false;
    }

    s32 x0 = (s32)floorf(min_sx);
    s32 y0 = (s32)floorf(min_sy);
    s32 x1 = (s32)ceilf(max_sx);
    s32 y1 = (s32)ceilf(max_sy);
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > occlusion_width) x1 = occlusion_width;
    if (y1 > occlusion_height) y1 = occlusion_height;
    if (x0 >= x1 || y0 >= y1) {
        return false;
    }

    *out_x0 = x0;
    *out_y0 = y0;
    *out_x1 = x1;
    *out_y1 = y1;
    *out_near_depth = (nearest_z - near_plane) / (far_plane - near_plane);
    if (*out_near_depth < 0.0f) *out_near_depth = 0.0f;
    if (*out_near_depth > 1.0f) *out_near_depth = 1.0f;
    *out_far_depth = (farthest_z - near_plane) / (far_plane - near_plane);
    if (*out_far_depth < 0.0f) *out_far_depth = 0.0f;
    if (*out_far_depth > 1.0f) *out_far_depth = 1.0f;
    return true;
}

static bool occlusion_rect_fully_occluded(const f32 *depth,
                                          s32 width,
                                          s32 x0,
                                          s32 y0,
                                          s32 x1,
                                          s32 y1,
                                          f32 near_depth) {
    const f32 eps = 1.0e-5f;
    for (s32 y = y0; y < y1; ++y) {
        const f32 *row = depth + (size_t)y * (size_t)width;
        for (s32 x = x0; x < x1; ++x) {
            if (near_depth <= row[x] + eps) {
                return false;
            }
        }
    }
    return true;
}

static void occlusion_write_rect(f32 *depth,
                                 s32 width,
                                 s32 x0,
                                 s32 y0,
                                 s32 x1,
                                 s32 y1,
                                 f32 near_depth) {
    for (s32 y = y0; y < y1; ++y) {
        f32 *row = depth + (size_t)y * (size_t)width;
        for (s32 x = x0; x < x1; ++x) {
            if (near_depth < row[x]) {
                row[x] = near_depth;
            }
        }
    }
}

typedef struct DebugCameraParams {
    f32 x;
    f32 y;
    f32 z;
    f32 yaw;
    f32 pitch;
    f32 focal;
    f32 near_plane;
    f32 far_plane;
    s32 target_width;
    s32 target_height;
} DebugCameraParams;

typedef struct WorldPoint3 {
    f32 x;
    f32 y;
    f32 z;
} WorldPoint3;

static void draw_line_bgra8_clipped(u32 *pixels,
                                    s32 width,
                                    s32 height,
                                    s32 x0,
                                    s32 y0,
                                    s32 x1,
                                    s32 y1,
                                    u32 color) {
    s32 dx = x1 - x0;
    s32 sx = (dx >= 0) ? 1 : -1;
    if (dx < 0) dx = -dx;
    s32 dy = y1 - y0;
    s32 sy = (dy >= 0) ? 1 : -1;
    if (dy < 0) dy = -dy;
    dy = -dy;
    s32 err = dx + dy;
    for (;;) {
        if (x0 >= 0 && x0 < width && y0 >= 0 && y0 < height) {
            pixels[(size_t)y0 * (size_t)width + (size_t)x0] = color;
        }
        if (x0 == x1 && y0 == y1) {
            break;
        }
        const s32 e2 = err + err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static bool project_world_to_debug_screen(const DebugCameraParams *cam,
                                          f32 world_x,
                                          f32 world_y,
                                          f32 world_z,
                                          f32 *out_sx,
                                          f32 *out_sy) {
    const f32 cam_cy = cosf(cam->yaw);
    const f32 cam_sy = sinf(cam->yaw);
    const f32 cam_cp = cosf(cam->pitch);
    const f32 cam_sp = sinf(cam->pitch);
    const f32 fwd_x = cam_sy * cam_cp;
    const f32 fwd_y = cam_sp;
    const f32 fwd_z = cam_cy * cam_cp;
    const f32 right_x = cam_cy;
    const f32 right_z = -cam_sy;
    const f32 up_x = -cam_sp * cam_sy;
    const f32 up_y = cam_cp;
    const f32 up_z = -cam_sp * cam_cy;

    const f32 rel_x = world_x - cam->x;
    const f32 rel_y = world_y - cam->y;
    const f32 rel_z = world_z - cam->z;
    const f32 cx = rel_x * right_x + rel_z * right_z;
    const f32 cy = rel_x * up_x + rel_y * up_y + rel_z * up_z;
    const f32 cz = rel_x * fwd_x + rel_y * fwd_y + rel_z * fwd_z;
    if (cz <= cam->near_plane || cz >= cam->far_plane) {
        return false;
    }
    const f32 half_w = (f32)cam->target_width * 0.5f;
    const f32 half_h = (f32)cam->target_height * 0.5f;
    const f32 inv_z = 1.0f / cz;
    *out_sx = half_w + cx * inv_z * cam->focal;
    *out_sy = half_h - cy * inv_z * cam->focal;
    return true;
}

int main(int argc, char **argv) {
    Window *window = NULL;
    BBR_Context *raster = NULL;
    u32 *canvas_color = NULL;
    f32 *canvas_depth = NULL;
    u32 *debug_color = NULL;
    f32 *debug_depth = NULL;
    s32 canvas_width = 0;
    s32 canvas_height = 0;
    s32 debug_width = 0;
    s32 debug_height = 0;
    bool canvas_recreate = true;
    bool key_w = false;
    bool key_a = false;
    bool key_s = false;
    bool key_d = false;
    bool key_q = false;
    bool key_e = false;
    bool use_external_model = false;
    const char *external_model_path = NULL;
    BBR_ModelMesh external_mesh = {0};
    BBR_ModelMesh wall_mesh = {0};
    bool wall_mesh_loaded = false;
    BBR_ModelMesh tonnel_mesh = {0};
    bool tonnel_mesh_loaded = false;
    u32 external_first_nonwhite_color = 0xffffffffu;
    u32 external_nonwhite_vertex_count = 0u;
    s32 grid_cols = 3;
    s32 grid_rows = 3;
    DrawInstance *instance_buffer = NULL;
    u32 instance_buffer_capacity = 0u;
    f32 *occlusion_depth = NULL;
    s32 occlusion_width = 0;
    s32 occlusion_height = 0;
    MeshCuller *mesh_culler = NULL;
    u32 *culled_indices = NULL;
    u32 culled_indices_capacity = 0u;
    if (argc >= 2) {
        external_model_path = argv[1];
        if (model_load_obj(external_model_path, &external_mesh)) {
            use_external_model = true;
            for (u32 i = 0u; i < external_mesh.vertex_count; ++i) {
                if (external_mesh.vertices[i].color_rgba8 != 0xffffffffu) {
                    if (external_nonwhite_vertex_count == 0u) {
                        external_first_nonwhite_color = external_mesh.vertices[i].color_rgba8;
                    }
                    ++external_nonwhite_vertex_count;
                }
            }
        } else {
            fprintf(stderr, "failed to load obj model: %s\n", external_model_path);
        }
    }
    if (argc >= 3) {
        const int parsed_cols = atoi(argv[2]);
        if (parsed_cols > 0) {
            grid_cols = (s32)parsed_cols;
        } else {
            fprintf(stderr, "invalid grid cols '%s', using default %d\n", argv[2], (int)grid_cols);
        }
    }
    if (argc >= 4) {
        const int parsed_rows = atoi(argv[3]);
        if (parsed_rows > 0) {
            grid_rows = (s32)parsed_rows;
        } else {
            fprintf(stderr, "invalid grid rows '%s', using default %d\n", argv[3], (int)grid_rows);
        }
    }
    const BBR_Vertex3D *active_vertices = use_external_model ? external_mesh.vertices : k_cube_vertices;
    const u32 active_vertex_count = use_external_model ? external_mesh.vertex_count : BBR_ARRAY_COUNT(k_cube_vertices);
    const u32 *active_indices_u32 = use_external_model ? external_mesh.indices : k_cube_indices_u32;
    const u32 active_index_count = use_external_model ? external_mesh.index_count : BBR_ARRAY_COUNT(k_cube_indices_u32);
    const u32 active_triangle_count = active_index_count / 3u;
    const ModelBounds model_bounds = compute_model_bounds(active_vertices, active_vertex_count);
    ModelBounds wall_bounds = {0};
    BBR_Vertex3D *wall_draw_vertices = NULL;
    if (model_load_obj(".\\models\\cube.obj", &wall_mesh)) {
        wall_mesh_loaded = true;
        wall_bounds = compute_model_bounds(wall_mesh.vertices, wall_mesh.vertex_count);
        wall_draw_vertices = (BBR_Vertex3D *)malloc((size_t)wall_mesh.vertex_count * sizeof(BBR_Vertex3D));
        if (wall_draw_vertices == NULL) {
            fprintf(stderr, "failed to allocate wall draw buffer\n");
            wall_mesh_loaded = false;
        }
    } else {
        fprintf(stderr, "failed to load wall mesh: .\\models\\cube.obj\n");
    }
    ModelBounds tonnel_bounds = {0};
    if (model_load_obj(".\\models\\tonnel1.obj", &tonnel_mesh)) {
        tonnel_mesh_loaded = true;
        tonnel_bounds = compute_model_bounds(tonnel_mesh.vertices, tonnel_mesh.vertex_count);
    } else {
        fprintf(stderr, "failed to load tonnel mesh: .\\models\\tonnel1.obj\n");
    }
    {
        MeshCullBuildDesc cdesc = {
            .vertices = active_vertices,
            .vertex_count = active_vertex_count,
            .indices_u32 = active_indices_u32,
            .index_count = active_index_count,
            .cluster_triangle_count = 128u,
        };
        if (!mesh_culler_build(&mesh_culler, &cdesc)) {
            fprintf(stderr, "failed to build mesh culler\n");
        }
    }


    /* Camera state in world space. */
    f32 cam_x = 2.0f;
    f32 cam_y = 0.0f;
    f32 cam_z = -2.0f;
    f64 cam_yaw = 0.0;
    f64 cam_pitch = 0.0;

    s32 client_width = 0;
    s32 client_height = 0;
    WindowDesc desc = {
        .title = "bbraster",
        .width = 1024,
        .height = 768,
    };
    client_width = desc.width;
    client_height = desc.height;

    if (!window_create(&window, &desc)) {
        fprintf(stderr, "failed to create window\n");
        return 1;
    }
    (void)window_set_cursor_lock(window, true);
    (void)window_center_cursor(window);

    BBR_CreateDesc create_desc = {
        .worker_count = 0u,
        .flags = 0u,
    };
    if (bbr_create(&raster, &create_desc) != BBR_OK) {
        fprintf(stderr, "failed to create raster context\n");
        window_destroy(window);
        return 1;
    }

    BBR_PipelineState pipeline = {
        .cull_mode = BBR_CULL_BACK,
        /*
         * Screen-space projection flips Y (half_h - y), so visible faces become CW.
         * Match that here so back-face culling removes internal/back polygons.
         */
        .front_face = BBR_FRONT_FACE_CCW,
        .blend_mode = BBR_BLEND_OFF,
        .depth = {
            .test_enable = true,
            .write_enable = true,
            .compare_op = BBR_COMPARE_LESS,
        },
        .sampler = {
            .min_filter = BBR_FILTER_NEAREST,
            .mag_filter = BBR_FILTER_NEAREST,
            .address_u = BBR_ADDRESS_CLAMP,
            .address_v = BBR_ADDRESS_CLAMP,
        },
    };
    if (bbr_set_pipeline(raster, &pipeline) != BBR_OK) {
        fprintf(stderr, "failed to set raster pipeline\n");
        bbr_destroy(raster);
        window_destroy(window);
        return 1;
    }

    f64 frame_begin_seconds = helpers_time_now_seconds();
    f64 frame_time_avg_ms = 0.0;
    bool frame_time_avg_initialized = false;
    f64 main_pass_time_avg_ms = 0.0;
    bool main_pass_time_avg_initialized = false;
    u32 frame_instance_total = 0u;
    u32 frame_instance_visible = 0u;
    u32 frame_instance_culled = 0u;
    u32 frame_instance_triangles_tested = 0u;
    u32 frame_clusters_tested = 0u;
    u32 frame_clusters_visible = 0u;
    BBR_FrameStats frame_stats = {0};
    while (!window_should_close(window)) {
        WindowEvent event;
        while (window_poll_event(window, &event)) {
            if (event.type == WINDOW_EVENT_CLOSE) {
                window_request_close(window);
                continue;
            }
            if (event.type == WINDOW_EVENT_RESIZE) {
                client_width = event.data.resize.width;
                client_height = event.data.resize.height;
                continue;
            }

            if (event.type == WINDOW_EVENT_KEY_DOWN) {
                if (event.data.key.key == KEY_ESCAPE) {
                    window_request_close(window);
                    continue;
                }
                if (event.data.key.key == KEY_1) {
                    if (pipeline.cull_mode == BBR_CULL_NONE) pipeline.cull_mode = BBR_CULL_FRONT;
                    else if (pipeline.cull_mode == BBR_CULL_FRONT) pipeline.cull_mode = BBR_CULL_BACK;
                    else pipeline.cull_mode = BBR_CULL_NONE;
                    (void)bbr_set_pipeline(raster, &pipeline);
                    continue;
                }
                if (event.data.key.key == KEY_2) {
                    pipeline.front_face = (pipeline.front_face == BBR_FRONT_FACE_CW) ? BBR_FRONT_FACE_CCW : BBR_FRONT_FACE_CW;
                    (void)bbr_set_pipeline(raster, &pipeline);
                    continue;
                }
                if (event.data.key.key == KEY_3) {
                    pipeline.depth.test_enable = !pipeline.depth.test_enable;
                    if (!pipeline.depth.test_enable) {
                        pipeline.depth.write_enable = false;
                    }
                    (void)bbr_set_pipeline(raster, &pipeline);
                    continue;
                }
                if (event.data.key.key == KEY_4) {
                    if (pipeline.depth.test_enable) {
                        pipeline.depth.write_enable = !pipeline.depth.write_enable;
                        (void)bbr_set_pipeline(raster, &pipeline);
                    }
                    continue;
                }
                if (event.data.key.key == KEY_0) {
                    pipeline.debug_triangle_colors = !pipeline.debug_triangle_colors;
                    (void)bbr_set_pipeline(raster, &pipeline);
                    continue;
                }
                if (event.data.key.key == KEY_W) key_w = true;
                if (event.data.key.key == KEY_A) key_a = true;
                if (event.data.key.key == KEY_S) key_s = true;
                if (event.data.key.key == KEY_D) key_d = true;
                if (event.data.key.key == KEY_Q) key_q = true;
                if (event.data.key.key == KEY_E) key_e = true;
                continue;
            }

            if (event.type == WINDOW_EVENT_KEY_UP) {
                if (event.data.key.key == KEY_W) key_w = false;
                if (event.data.key.key == KEY_A) key_a = false;
                if (event.data.key.key == KEY_S) key_s = false;
                if (event.data.key.key == KEY_D) key_d = false;
                if (event.data.key.key == KEY_Q) key_q = false;
                if (event.data.key.key == KEY_E) key_e = false;
                continue;
            }

            if (event.type == WINDOW_EVENT_MOUSE_MOVE) {
                if (!window_is_cursor_locked(window)) {
                    continue;
                }
                if (client_width <= 0 || client_height <= 0) {
                    continue;
                }

                const s32 center_x = client_width / 2;
                const s32 center_y = client_height / 2;
                const f64 dx = (f64)(event.data.mouse_move.x - center_x);
                const f64 dy = (f64)(event.data.mouse_move.y - center_y);

                const f64 sensitivity = 0.0022; /* radians per pixel */
                cam_yaw += dx * sensitivity;
                cam_pitch -= dy * sensitivity; /* mouse up -> look up */

                const f64 pitch_limit = 1.45;
                if (cam_pitch > pitch_limit) cam_pitch = pitch_limit;
                if (cam_pitch < -pitch_limit) cam_pitch = -pitch_limit;

                if (dx != 0.0 || dy != 0.0) {
                    (void)window_center_cursor(window);
                }
                continue;
            }

            if (event.type == WINDOW_EVENT_MOUSE_BUTTON_DOWN) {
                if (event.data.mouse_button.button == MOUSE_BUTTON_MIDDLE) {
                    (void)window_set_cursor_lock(window, false);
                    continue;
                }
                if (!window_is_cursor_locked(window)) {
                    (void)window_set_cursor_lock(window, true);
                    (void)window_center_cursor(window);
                    continue;
                }
            }
        }

        WindowBackbuffer backbuffer;
        if (window_backbuffer_begin(window, &backbuffer)) {
            const s32 desired_canvas_width = 480;
            s32 desired_canvas_height = 270;
            if (backbuffer.width > 0) {
                desired_canvas_height = (s32)(((s64)desired_canvas_width * (s64)backbuffer.height) / (s64)backbuffer.width);
            }
            if (desired_canvas_height < 1) {
                desired_canvas_height = 1;
            }
            if (canvas_recreate ||
                desired_canvas_width != canvas_width ||
                desired_canvas_height != canvas_height) {
                free(canvas_color);
                free(canvas_depth);
                free(debug_color);
                free(debug_depth);
                free(occlusion_depth);
                canvas_color = NULL;
                canvas_depth = NULL;
                debug_color = NULL;
                debug_depth = NULL;
                occlusion_depth = NULL;
                canvas_width = 0;
                canvas_height = 0;
                debug_width = 0;
                debug_height = 0;
                occlusion_width = 0;
                occlusion_height = 0;

                canvas_color = (u32 *)malloc((size_t)desired_canvas_width * (size_t)desired_canvas_height * sizeof(u32));
                canvas_depth = (f32 *)malloc((size_t)desired_canvas_width * (size_t)desired_canvas_height * sizeof(f32));
                debug_width = desired_canvas_width / 3;
                debug_height = desired_canvas_height / 3;
                if (debug_width < 1) debug_width = 1;
                if (debug_height < 1) debug_height = 1;
                debug_color = (u32 *)malloc((size_t)debug_width * (size_t)debug_height * sizeof(u32));
                debug_depth = (f32 *)malloc((size_t)debug_width * (size_t)debug_height * sizeof(f32));
                occlusion_width = desired_canvas_width / 8;
                occlusion_height = desired_canvas_height / 8;
                if (occlusion_width < 1) occlusion_width = 1;
                if (occlusion_height < 1) occlusion_height = 1;
                occlusion_depth = (f32 *)malloc((size_t)occlusion_width * (size_t)occlusion_height * sizeof(f32));
                if (canvas_color == NULL || canvas_depth == NULL || debug_color == NULL || debug_depth == NULL || occlusion_depth == NULL) {
                    free(canvas_color);
                    free(canvas_depth);
                    free(debug_color);
                    free(debug_depth);
                    free(occlusion_depth);
                    canvas_color = NULL;
                    canvas_depth = NULL;
                    debug_color = NULL;
                    debug_depth = NULL;
                    occlusion_depth = NULL;
                    fprintf(stderr, "failed to allocate canvas buffers\n");
                    window_request_close(window);
                    window_backbuffer_present(window);
                    continue;
                }
                canvas_width = desired_canvas_width;
                canvas_height = desired_canvas_height;
                canvas_recreate = false;
            }

            const f64 frame_end_seconds = helpers_time_now_seconds();
            const f64 frame_time_ms = (frame_end_seconds - frame_begin_seconds) * 1000.0;
            const f64 frame_dt_seconds = frame_time_ms * 0.001;
            frame_begin_seconds = frame_end_seconds;
            if (!frame_time_avg_initialized) {
                frame_time_avg_ms = frame_time_ms;
                frame_time_avg_initialized = true;
            } else {
                const f64 alpha = 0.05;
                frame_time_avg_ms = frame_time_avg_ms + alpha * (frame_time_ms - frame_time_avg_ms);
            }

            const f32 half_h = (f32)canvas_height * 0.5f;

            /* Camera motion (WASDQE) in world space. */
            const f32 dt_seconds = (f32)frame_dt_seconds;
            const f32 move_speed = 3.0f;
            const f32 cam_yaw_f = (f32)cam_yaw;
            const f32 cam_pitch_f = (f32)cam_pitch;
            const f32 cam_cy = cosf(cam_yaw_f);
            const f32 cam_sy = sinf(cam_yaw_f);
            const f32 cam_cp = cosf(cam_pitch_f);
            const f32 cam_sp = sinf(cam_pitch_f);
            /* forward = (sy*cp, sp, cy*cp) */
            const f32 fwd_x = cam_sy * cam_cp;
            const f32 fwd_y = cam_sp;
            const f32 fwd_z = cam_cy * cam_cp;
            /* right = (cy, 0, -sy), up = cross(forward,right) */
            const f32 right_x = cam_cy;
            const f32 right_z = -cam_sy;
            const f32 up_x = -cam_sp * cam_sy;
            const f32 up_y = cam_cp;
            const f32 up_z = -cam_sp * cam_cy;

            if (key_w) { cam_x += fwd_x * move_speed * dt_seconds; cam_y += fwd_y * move_speed * dt_seconds; cam_z += fwd_z * move_speed * dt_seconds; }
            if (key_s) { cam_x -= fwd_x * move_speed * dt_seconds; cam_y -= fwd_y * move_speed * dt_seconds; cam_z -= fwd_z * move_speed * dt_seconds; }
            if (key_a) { cam_x -= right_x * move_speed * dt_seconds; cam_z -= right_z * move_speed * dt_seconds; }
            if (key_d) { cam_x += right_x * move_speed * dt_seconds; cam_z += right_z * move_speed * dt_seconds; }
            if (key_q) { cam_x -= up_x * move_speed * dt_seconds; cam_y -= up_y * move_speed * dt_seconds; cam_z -= up_z * move_speed * dt_seconds; }
            if (key_e) { cam_x += up_x * move_speed * dt_seconds; cam_y += up_y * move_speed * dt_seconds; cam_z += up_z * move_speed * dt_seconds; }

            const f32 focal = half_h * 1.25f;

            BBR_FrameTarget target = {
                .color = {
                    .pixels = (u8 *)canvas_color,
                    .width = canvas_width,
                    .height = canvas_height,
                    .pitch_bytes = (s32)((size_t)canvas_width * sizeof(u32)),
                    .format = BBR_FORMAT_BGRA8_UNORM,
                },
                .depth = {
                    .pixels = canvas_depth,
                    .width = canvas_width,
                    .height = canvas_height,
                    .pitch_bytes = (s32)((size_t)canvas_width * sizeof(f32)),
                    .format = BBR_FORMAT_D32F,
                },
            };

            const f64 main_pass_begin_seconds = helpers_time_now_seconds();
            if (bbr_begin_frame(raster, &target) == BBR_OK) {
                const BBR_Viewport viewport = {
                    .x = 0.0f,
                    .y = 0.0f,
                    .width = (f32)canvas_width,
                    .height = (f32)canvas_height,
                    .min_depth = 0.0f,
                    .max_depth = 1.0f,
                };
                const BBR_ScissorRect scissor = {
                    .x = 0,
                    .y = 0,
                    .width = canvas_width,
                    .height = canvas_height,
                };
                const BBR_DrawMesh3DDesc draw_cube = {
                    .vertices = use_external_model ? external_mesh.vertices : k_cube_vertices,
                    .vertex_count = use_external_model ? external_mesh.vertex_count : BBR_ARRAY_COUNT(k_cube_vertices),
                    .indices = (const void *)active_indices_u32,
                    .index_count = active_index_count,
                    .index_type = BBR_INDEX_U32,
                    .camera = {
                        .x = cam_x,
                        .y = cam_y,
                        .z = cam_z,
                        .yaw = cam_yaw_f,
                        .pitch = cam_pitch_f,
                        .near_plane = 0.1f,
                        .far_plane = 200.0f,
                        .focal_length = focal,
                    },
                    .model = {
                        .translation_x = 0.0f,
                        .translation_y = 0.0f,
                        .translation_z = 0.0f,
                        .scale = 10.0f,
                        .yaw = 0.0f,
                        .pitch = 0.0f,
                    },
                    .target_width = canvas_width,
                    .target_height = canvas_height,
                };
                (void)bbr_set_viewport(raster, &viewport);
                (void)bbr_set_scissor(raster, &scissor);
                (void)bbr_clear_color(raster, 0x00121216u);
                (void)bbr_clear_depth(raster, 1.0f);
                {
                    const f32 spacing = 1.0f;
                    const f32 half_cols = ((f32)grid_cols - 1.0f) * 0.5f;
                    const f32 half_rows = ((f32)grid_rows - 1.0f) * 0.5f;
                    frame_instance_total = (u32)grid_rows * (u32)grid_cols;
                    frame_instance_visible = 0u;
                    frame_instance_culled = 0u;
                    frame_instance_triangles_tested = 0u;
                    frame_clusters_tested = 0u;
                    frame_clusters_visible = 0u;
                    memset(&frame_stats, 0, sizeof(frame_stats));

                    if (frame_instance_total > instance_buffer_capacity) {
                        DrawInstance *next = (DrawInstance *)realloc(instance_buffer,
                                                                      (size_t)frame_instance_total * sizeof(DrawInstance));
                        if (next == NULL) {
                            fprintf(stderr, "failed to allocate instance buffer\n");
                            window_request_close(window);
                            bbr_end_frame(raster);
                            continue;
                        }
                        instance_buffer = next;
                        instance_buffer_capacity = frame_instance_total;
                    }

                    const f32 tan_half_x = ((f32)canvas_width * 0.5f) / focal;
                    const f32 tan_half_y = ((f32)canvas_height * 0.5f) / focal;
                    const f32 x_plane_scale = sqrtf(1.0f + tan_half_x * tan_half_x);
                    const f32 y_plane_scale = sqrtf(1.0f + tan_half_y * tan_half_y);
                    const f32 model_radius_world = model_bounds.radius * draw_cube.model.scale;
                    const f32 model_center_x_local = model_bounds.center_x * draw_cube.model.scale;
                    const f32 model_center_y_local = model_bounds.center_y * draw_cube.model.scale;
                    const f32 model_center_z_local = model_bounds.center_z * draw_cube.model.scale;
                    const f32 wall_center_x = (half_cols + 1.5f) * spacing;
                    const f32 wall_center_y = 0.0f;
                    const f32 wall_center_z = 0.0f;
                    const f32 wall_target_w = 5.0f;
                    const f32 wall_target_h = 2.0f;
                    const f32 wall_target_t = 0.5f;
                    const f32 wall_half_w = wall_target_w * 0.5f;
                    const f32 wall_half_h = wall_target_h * 0.5f;
                    const f32 wall_half_t = wall_target_t * 0.5f;
                    const f32 wall_src_extent_x = wall_bounds.max_x - wall_bounds.min_x;
                    const f32 wall_src_extent_y = wall_bounds.max_y - wall_bounds.min_y;
                    const f32 wall_src_extent_z = wall_bounds.max_z - wall_bounds.min_z;
                    const f32 wall_src_inv_x = (fabsf(wall_src_extent_x) > 1.0e-6f) ? (1.0f / wall_src_extent_x) : 0.0f;
                    const f32 wall_src_inv_y = (fabsf(wall_src_extent_y) > 1.0e-6f) ? (1.0f / wall_src_extent_y) : 0.0f;
                    const f32 wall_src_inv_z = (fabsf(wall_src_extent_z) > 1.0e-6f) ? (1.0f / wall_src_extent_z) : 0.0f;
                    const ModelBounds wall_occluder_bounds = {
                        .min_x = -wall_half_w,
                        .min_y = -wall_half_h,
                        .min_z = -wall_half_t,
                        .max_x = wall_half_w,
                        .max_y = wall_half_h,
                        .max_z = wall_half_t,
                        .center_x = 0.0f,
                        .center_y = 0.0f,
                        .center_z = 0.0f,
                        .radius = sqrtf(wall_half_w * wall_half_w + wall_half_h * wall_half_h + wall_half_t * wall_half_t),
                    };

                    if (wall_mesh_loaded) {
                        BBR_PipelineState wall_pipeline = pipeline;
                        wall_pipeline.cull_mode = BBR_CULL_NONE;
                        (void)bbr_set_pipeline(raster, &wall_pipeline);

                        for (u32 wi = 0u; wi < wall_mesh.vertex_count; ++wi) {
                            const BBR_Vertex3D *src = &wall_mesh.vertices[wi];
                            BBR_Vertex3D *dst = &wall_draw_vertices[wi];
                            const f32 nx = (src->x - wall_bounds.center_x) * wall_src_inv_x;
                            const f32 ny = (src->y - wall_bounds.center_y) * wall_src_inv_y;
                            const f32 nz = (src->z - wall_bounds.center_z) * wall_src_inv_z;
                            dst->x = wall_center_x + nx * wall_target_w;
                            dst->y = wall_center_y + ny * wall_target_h;
                            dst->z = wall_center_z + nz * wall_target_t;
                            dst->color_rgba8 = 0xffffffffu;
                        }

                        BBR_DrawMesh3DDesc draw_wall = draw_cube;
                        draw_wall.vertices = wall_draw_vertices;
                        draw_wall.vertex_count = wall_mesh.vertex_count;
                        draw_wall.indices = (const void *)wall_mesh.indices;
                        draw_wall.index_count = wall_mesh.index_count;
                        draw_wall.index_type = BBR_INDEX_U32;
                        draw_wall.model.translation_x = 0.0f;
                        draw_wall.model.translation_y = 0.0f;
                        draw_wall.model.translation_z = 0.0f;
                        draw_wall.model.scale = 1.0f;
                        draw_wall.model.yaw = 0.0f;
                        draw_wall.model.pitch = 0.0f;
                        // (void)bbr_draw_mesh_3d(raster, &draw_wall);

                        (void)bbr_set_pipeline(raster, &pipeline);
                    }

                    if (tonnel_mesh_loaded) {
                        BBR_DrawMesh3DDesc draw_tonnel = draw_cube;
                        draw_tonnel.vertices = tonnel_mesh.vertices;
                        draw_tonnel.vertex_count = tonnel_mesh.vertex_count;
                        draw_tonnel.indices = (const void *)tonnel_mesh.indices;
                        draw_tonnel.index_count = tonnel_mesh.index_count;
                        draw_tonnel.index_type = BBR_INDEX_U32;
                        draw_tonnel.model.translation_x = -tonnel_bounds.center_x;
                        draw_tonnel.model.translation_y = -tonnel_bounds.center_y;
                        draw_tonnel.model.translation_z = -tonnel_bounds.center_z;
                        draw_tonnel.model.scale = 1.0f;
                        draw_tonnel.model.yaw = 0.0f;
                        draw_tonnel.model.pitch = 0.0f;
                        (void)bbr_draw_mesh_3d(raster, &draw_tonnel);
                    }

                    for (s32 row = 0; row < grid_rows; ++row) {
                        for (s32 col = 0; col < grid_cols; ++col) {
                            const f32 tx = ((f32)col - half_cols) * spacing;
                            const f32 ty = 0.0f;
                            const f32 tz = (half_rows - (f32)row) * spacing;

                            const f32 world_x = tx + model_center_x_local;
                            const f32 world_y = ty + model_center_y_local;
                            const f32 world_z = tz + model_center_z_local;
                            const f32 rel_x = world_x - cam_x;
                            const f32 rel_y = world_y - cam_y;
                            const f32 rel_z = world_z - cam_z;
                            const f32 center_cam_x = rel_x * right_x + rel_z * right_z;
                            const f32 center_cam_y = rel_x * up_x + rel_y * up_y + rel_z * up_z;
                            const f32 center_cam_z = rel_x * fwd_x + rel_y * fwd_y + rel_z * fwd_z;

                            if (!sphere_intersects_camera_frustum(center_cam_x,
                                                                  center_cam_y,
                                                                  center_cam_z,
                                                                  model_radius_world,
                                                                  draw_cube.camera.near_plane,
                                                                  draw_cube.camera.far_plane,
                                                                  tan_half_x,
                                                                  tan_half_y,
                                                                  x_plane_scale,
                                                                  y_plane_scale)) {
                                ++frame_instance_culled;
                                continue;
                            }

                            DrawInstance instance = {
                                .tx = tx,
                                .ty = ty,
                                .tz = tz,
                                .sort_key = center_cam_z,
                                .visible = true,
                            };
                            instance_buffer[frame_instance_visible] = instance;
                            ++frame_instance_visible;
                        }
                    }

                    /* Front-to-back instance order for conservative software occlusion. */
                    for (u32 i = 1u; i < frame_instance_visible; ++i) {
                        DrawInstance key = instance_buffer[i];
                        u32 j = i;
                        while (j > 0u && instance_buffer[j - 1u].sort_key > key.sort_key) {
                            instance_buffer[j] = instance_buffer[j - 1u];
                            --j;
                        }
                        instance_buffer[j] = key;
                    }

                    if (occlusion_depth != NULL && occlusion_width > 0 && occlusion_height > 0) {
                        occlusion_clear(occlusion_depth, occlusion_width, occlusion_height);

                        if (wall_mesh_loaded) {
                            s32 wx0, wy0, wx1, wy1;
                            f32 wnear;
                            f32 wfar;
                            if (project_instance_aabb_to_occlusion_rect(&wall_occluder_bounds,
                                                                        wall_center_x,
                                                                        wall_center_y,
                                                                        wall_center_z,
                                                                        1.0f,
                                                                        cam_x,
                                                                        cam_y,
                                                                        cam_z,
                                                                        right_x,
                                                                        right_z,
                                                                        up_x,
                                                                        up_y,
                                                                        up_z,
                                                                        fwd_x,
                                                                        fwd_y,
                                                                        fwd_z,
                                                                        draw_cube.camera.near_plane,
                                                                        draw_cube.camera.far_plane,
                                                                        tan_half_x,
                                                                        tan_half_y,
                                                                        occlusion_width,
                                                                        occlusion_height,
                                                                        &wx0,
                                                                        &wy0,
                                                                        &wx1,
                                                                        &wy1,
                                                                        &wnear,
                                                                        &wfar)) {
                                occlusion_write_rect(occlusion_depth, occlusion_width, wx0, wy0, wx1, wy1, wfar);
                            }
                        }

                        for (u32 i = 0u; i < frame_instance_visible; ++i) {
                            s32 x0, y0, x1, y1;
                            f32 near_depth = 0.0f;
                            f32 far_depth = 0.0f;
                            if (!project_instance_aabb_to_occlusion_rect(&model_bounds,
                                                                         instance_buffer[i].tx,
                                                                         instance_buffer[i].ty,
                                                                         instance_buffer[i].tz,
                                                                         draw_cube.model.scale,
                                                                         cam_x,
                                                                         cam_y,
                                                                         cam_z,
                                                                         right_x,
                                                                         right_z,
                                                                         up_x,
                                                                         up_y,
                                                                         up_z,
                                                                         fwd_x,
                                                                         fwd_y,
                                                                         fwd_z,
                                                                         draw_cube.camera.near_plane,
                                                                         draw_cube.camera.far_plane,
                                                                         tan_half_x,
                                                                         tan_half_y,
                                                                         occlusion_width,
                                                                         occlusion_height,
                                                                         &x0,
                                                                         &y0,
                                                                         &x1,
                                                                         &y1,
                                                                         &near_depth,
                                                                         &far_depth)) {
                                instance_buffer[i].visible = false;
                                ++frame_instance_culled;
                                continue;
                            }

                            if (occlusion_rect_fully_occluded(occlusion_depth, occlusion_width, x0, y0, x1, y1, near_depth)) {
                                instance_buffer[i].visible = false;
                                ++frame_instance_culled;
                                continue;
                            }

                            instance_buffer[i].visible = true;
                            BBR_UNUSED(far_depth);
                        }
                    }

                    for (u32 i = 0u; i < frame_instance_visible; ++i) {
                        if (!instance_buffer[i].visible) {
                            continue;
                        }
                        BBR_DrawMesh3DDesc draw_instance = draw_cube;
                        draw_instance.model.translation_x = instance_buffer[i].tx;
                        draw_instance.model.translation_y = instance_buffer[i].ty;
                        draw_instance.model.translation_z = instance_buffer[i].tz;
                        if (mesh_culler != NULL) {
                            if (culled_indices_capacity < active_index_count) {
                                u32 *next_indices = (u32 *)realloc(culled_indices, (size_t)active_index_count * sizeof(u32));
                                if (next_indices == NULL) {
                                    fprintf(stderr, "failed to allocate culled index buffer\n");
                                    window_request_close(window);
                                    break;
                                }
                                culled_indices = next_indices;
                                culled_indices_capacity = active_index_count;
                            }
                            MeshCullView view = {
                                .cam_x = cam_x,
                                .cam_y = cam_y,
                                .cam_z = cam_z,
                                .near_plane = draw_cube.camera.near_plane,
                                .far_plane = draw_cube.camera.far_plane,
                                .tan_half_x = tan_half_x,
                                .tan_half_y = tan_half_y,
                                .x_plane_scale = x_plane_scale,
                                .y_plane_scale = y_plane_scale,
                                .fwd_x = fwd_x,
                                .fwd_y = fwd_y,
                                .fwd_z = fwd_z,
                                .right_x = right_x,
                                .right_z = right_z,
                                .up_x = up_x,
                                .up_y = up_y,
                                .up_z = up_z,
                            };
                            MeshCullInstance inst = {
                                .tx = draw_instance.model.translation_x,
                                .ty = draw_instance.model.translation_y,
                                .tz = draw_instance.model.translation_z,
                                .scale = draw_instance.model.scale,
                                .yaw = draw_instance.model.yaw,
                                .pitch = draw_instance.model.pitch,
                            };
                            MeshCullResult cres = {0};
                            u32 visible_index_count = 0u;
                            if (mesh_culler_collect_visible_indices(mesh_culler,
                                                                    &view,
                                                                    &inst,
                                                                    culled_indices,
                                                                    culled_indices_capacity,
                                                                    &visible_index_count,
                                                                    &cres)) {
                                frame_clusters_tested += cres.tested_clusters;
                                frame_clusters_visible += cres.visible_clusters;
                                frame_instance_triangles_tested += cres.visible_triangles;
                                if (visible_index_count == 0u) {
                                    continue;
                                }
                                draw_instance.indices = culled_indices;
                                draw_instance.index_count = visible_index_count;
                                draw_instance.index_type = BBR_INDEX_U32;
                            }
                        } else {
                            frame_instance_triangles_tested += active_triangle_count;
                        }
                        (void)bbr_draw_mesh_3d(raster, &draw_instance);
                    }
                    (void)bbr_get_frame_stats(raster, &frame_stats);
                }
                bbr_end_frame(raster);
                {
                    const f64 main_pass_end_seconds = helpers_time_now_seconds();
                    const f64 main_pass_ms = (main_pass_end_seconds - main_pass_begin_seconds) * 1000.0;
                    if (!main_pass_time_avg_initialized) {
                        main_pass_time_avg_ms = main_pass_ms;
                        main_pass_time_avg_initialized = true;
                    } else {
                        const f64 alpha = 0.05;
                        main_pass_time_avg_ms = main_pass_time_avg_ms + alpha * (main_pass_ms - main_pass_time_avg_ms);
                    }
                }

                {
                    BBR_FrameTarget debug_target = {
                        .color = {
                            .pixels = (u8 *)debug_color,
                            .width = debug_width,
                            .height = debug_height,
                            .pitch_bytes = (s32)((size_t)debug_width * sizeof(u32)),
                            .format = BBR_FORMAT_BGRA8_UNORM,
                        },
                        .depth = {
                            .pixels = debug_depth,
                            .width = debug_width,
                            .height = debug_height,
                            .pitch_bytes = (s32)((size_t)debug_width * sizeof(f32)),
                            .format = BBR_FORMAT_D32F,
                        },
                    };
                    if (bbr_begin_frame(raster, &debug_target) == BBR_OK) {
                        const BBR_Viewport debug_viewport = {
                            .x = 0.0f,
                            .y = 0.0f,
                            .width = (f32)debug_width,
                            .height = (f32)debug_height,
                            .min_depth = 0.0f,
                            .max_depth = 1.0f,
                        };
                        const BBR_ScissorRect debug_scissor = {
                            .x = 0,
                            .y = 0,
                            .width = debug_width,
                            .height = debug_height,
                        };
                        const f32 debug_half_h = (f32)debug_height * 0.5f;
                        const f32 debug_focal = debug_half_h * 1.1f;
                        BBR_DrawMesh3DDesc draw_debug = {
                            .vertices = use_external_model ? external_mesh.vertices : k_cube_vertices,
                            .vertex_count = use_external_model ? external_mesh.vertex_count : BBR_ARRAY_COUNT(k_cube_vertices),
                            .indices = (const void *)active_indices_u32,
                            .index_count = active_index_count,
                            .index_type = BBR_INDEX_U32,
                            .camera = {
                                .x = cam_x,
                                .y = cam_y + 8.0f,
                                .z = cam_z,
                                .yaw = 0.0f,
                                .pitch = -1.45f,
                                .near_plane = 0.1f,
                                .far_plane = 300.0f,
                                .focal_length = debug_focal,
                            },
                            .model = {
                                .translation_x = 0.0f,
                                .translation_y = 0.0f,
                                .translation_z = 0.0f,
                                .scale = 10.0f,
                                .yaw = 0.0f,
                                .pitch = 0.0f,
                            },
                            .target_width = debug_width,
                            .target_height = debug_height,
                        };
                        const f32 spacing = 1.0f;
                        const f32 half_cols = ((f32)grid_cols - 1.0f) * 0.5f;
                        const f32 half_rows = ((f32)grid_rows - 1.0f) * 0.5f;

                        (void)bbr_set_viewport(raster, &debug_viewport);
                        (void)bbr_set_scissor(raster, &debug_scissor);
                        (void)bbr_clear_color(raster, 0x00202024u);
                        (void)bbr_clear_depth(raster, 1.0f);
                        if (tonnel_mesh_loaded) {
                            BBR_DrawMesh3DDesc draw_tonnel = draw_debug;
                            draw_tonnel.vertices = tonnel_mesh.vertices;
                            draw_tonnel.vertex_count = tonnel_mesh.vertex_count;
                            draw_tonnel.indices = (const void *)tonnel_mesh.indices;
                            draw_tonnel.index_count = tonnel_mesh.index_count;
                            draw_tonnel.index_type = BBR_INDEX_U32;
                            draw_tonnel.model.translation_x = -tonnel_bounds.center_x;
                            draw_tonnel.model.translation_y = -tonnel_bounds.center_y;
                            draw_tonnel.model.translation_z = -tonnel_bounds.center_z;
                            draw_tonnel.model.scale = 1.0f;
                            draw_tonnel.model.yaw = 0.0f;
                            draw_tonnel.model.pitch = 0.0f;
                            (void)bbr_draw_mesh_3d(raster, &draw_tonnel);
                        }
                        for (s32 row = 0; row < grid_rows; ++row) {
                            for (s32 col = 0; col < grid_cols; ++col) {
                                BBR_DrawMesh3DDesc draw_instance = draw_debug;
                                draw_instance.model.translation_x = ((f32)col - half_cols) * spacing;
                                draw_instance.model.translation_y = 0.0f;
                                draw_instance.model.translation_z = (half_rows - (f32)row) * spacing;
                                (void)bbr_draw_mesh_3d(raster, &draw_instance);
                            }
                        }
                        bbr_end_frame(raster);

                        {
                            const DebugCameraParams dbg_cam = {
                                .x = draw_debug.camera.x,
                                .y = draw_debug.camera.y,
                                .z = draw_debug.camera.z,
                                .yaw = draw_debug.camera.yaw,
                                .pitch = draw_debug.camera.pitch,
                                .focal = draw_debug.camera.focal_length,
                                .near_plane = draw_debug.camera.near_plane,
                                .far_plane = draw_debug.camera.far_plane,
                                .target_width = debug_width,
                                .target_height = debug_height,
                            };
                            const f32 main_near = 0.1f;
                            const f32 main_far = 200.0f;
                            const f32 tan_half_x = ((f32)canvas_width * 0.5f) / focal;
                            const f32 tan_half_y = ((f32)canvas_height * 0.5f) / focal;
                            const f32 near_half_x = main_near * tan_half_x;
                            const f32 near_half_y = main_near * tan_half_y;
                            const f32 far_half_x = main_far * tan_half_x;
                            const f32 far_half_y = main_far * tan_half_y;
                            WorldPoint3 ncenter = { cam_x + fwd_x * main_near, cam_y + fwd_y * main_near, cam_z + fwd_z * main_near };
                            WorldPoint3 fcenter = { cam_x + fwd_x * main_far, cam_y + fwd_y * main_far, cam_z + fwd_z * main_far };
                            WorldPoint3 fc[8];
                            fc[0].x = ncenter.x - right_x * near_half_x - up_x * near_half_y;
                            fc[0].y = ncenter.y - up_y * near_half_y;
                            fc[0].z = ncenter.z - right_z * near_half_x - up_z * near_half_y;
                            fc[1].x = ncenter.x + right_x * near_half_x - up_x * near_half_y;
                            fc[1].y = ncenter.y - up_y * near_half_y;
                            fc[1].z = ncenter.z + right_z * near_half_x - up_z * near_half_y;
                            fc[2].x = ncenter.x + right_x * near_half_x + up_x * near_half_y;
                            fc[2].y = ncenter.y + up_y * near_half_y;
                            fc[2].z = ncenter.z + right_z * near_half_x + up_z * near_half_y;
                            fc[3].x = ncenter.x - right_x * near_half_x + up_x * near_half_y;
                            fc[3].y = ncenter.y + up_y * near_half_y;
                            fc[3].z = ncenter.z - right_z * near_half_x + up_z * near_half_y;
                            fc[4].x = fcenter.x - right_x * far_half_x - up_x * far_half_y;
                            fc[4].y = fcenter.y - up_y * far_half_y;
                            fc[4].z = fcenter.z - right_z * far_half_x - up_z * far_half_y;
                            fc[5].x = fcenter.x + right_x * far_half_x - up_x * far_half_y;
                            fc[5].y = fcenter.y - up_y * far_half_y;
                            fc[5].z = fcenter.z + right_z * far_half_x - up_z * far_half_y;
                            fc[6].x = fcenter.x + right_x * far_half_x + up_x * far_half_y;
                            fc[6].y = fcenter.y + up_y * far_half_y;
                            fc[6].z = fcenter.z + right_z * far_half_x + up_z * far_half_y;
                            fc[7].x = fcenter.x - right_x * far_half_x + up_x * far_half_y;
                            fc[7].y = fcenter.y + up_y * far_half_y;
                            fc[7].z = fcenter.z - right_z * far_half_x + up_z * far_half_y;
                            const s32 edges[12][2] = {
                                {0, 1}, {1, 2}, {2, 3}, {3, 0},
                                {4, 5}, {5, 6}, {6, 7}, {7, 4},
                                {0, 4}, {1, 5}, {2, 6}, {3, 7},
                            };
                            for (u32 ei = 0u; ei < 12u; ++ei) {
                                const WorldPoint3 a = fc[edges[ei][0]];
                                const WorldPoint3 b = fc[edges[ei][1]];
                                f32 sx0, sy0, sx1, sy1;
                                if (!project_world_to_debug_screen(&dbg_cam, a.x, a.y, a.z, &sx0, &sy0)) continue;
                                if (!project_world_to_debug_screen(&dbg_cam, b.x, b.y, b.z, &sx1, &sy1)) continue;
                                draw_line_bgra8_clipped(debug_color,
                                                        debug_width,
                                                        debug_height,
                                                        (s32)lroundf(sx0),
                                                        (s32)lroundf(sy0),
                                                        (s32)lroundf(sx1),
                                                        (s32)lroundf(sy1),
                                                        0xff00ffffu);
                            }
                        }

                        {
                            const s32 inset_x = canvas_width * 2 / 3;
                            const s32 inset_y = 0;
                            const s32 inset_w = canvas_width - inset_x;
                            const s32 inset_h = canvas_height / 3;
                            const s32 copy_w = (debug_width < inset_w) ? debug_width : inset_w;
                            const s32 copy_h = (debug_height < inset_h) ? debug_height : inset_h;
                            for (s32 y = 0; y < copy_h; ++y) {
                                u32 *dst = canvas_color + (size_t)(inset_y + y) * (size_t)canvas_width + (size_t)inset_x;
                                const u32 *src = debug_color + (size_t)y * (size_t)debug_width;
                                memcpy(dst, src, (size_t)copy_w * sizeof(u32));
                            }
                        }
                    }
                }
            }
            window_debug_text_clear(window);
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(0), 0x00ffffffu, "ESC to quit");
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(1), 0x00ffffffu, "WASDQE move, click lock, MMB unlock");
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(2), 0x00ffffffu, "0 DebugTris 1 Cull 2 FrontFace 3 DepthTest 4 DepthWrite");
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(3),
                                     0x00ffffffu,
                                     "DebugTris:%s Cull:%s Front:%s DepthTest:%s DepthWrite:%s",
                                     pipeline.debug_triangle_colors ? "ON" : "OFF",
                                     cull_mode_name(pipeline.cull_mode),
                                     front_face_name(pipeline.front_face),
                                     pipeline.depth.test_enable ? "ON" : "OFF",
                                     pipeline.depth.write_enable ? "ON" : "OFF");
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(4),
                                     0x00ffd060u,
                                     "Backbuffer: %d x %d | Canvas: %d x %d",
                                     backbuffer.width,
                                     backbuffer.height,
                                     canvas_width,
                                     canvas_height);
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(5),
                                     0x00c0c0ffu,
                                     "Camera pos: %.2f %.2f %.2f",
                                     (double)cam_x,
                                     (double)cam_y,
                                     (double)cam_z);
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(6),
                                     0x00ffc080u,
                                     "Model: %s",
                                     use_external_model ? external_model_path : "builtin cube");
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(7),
                                     0x0080d0ffu,
                                     "Mesh colors: nonwhite=%u first=0x%08x",
                                     (unsigned)external_nonwhite_vertex_count,
                                     (unsigned)external_first_nonwhite_color);
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(8),
                                     0x00ffe080u,
                                     "Grid: %d x %d (argv[2], argv[3]) Scale: 10.0",
                                     grid_cols,
                                     grid_rows);
            {
                window_debug_text_printf(window,
                                         8,
                                         WINDOW_DEBUG_TEXT_Y(9),
                                         0x00ffb0b0u,
                                         "Tri tested (cluster visible): %u",
                                         (unsigned)frame_instance_triangles_tested);
                window_debug_text_printf(window,
                                         8,
                                         WINDOW_DEBUG_TEXT_Y(10),
                                         0x00b0d0ffu,
                                         "Cull: instance-sphere + mesh BVH clusters");
                window_debug_text_printf(window,
                                         8,
                                         WINDOW_DEBUG_TEXT_Y(11),
                                         0x00b0ffc0u,
                                         "Raster in:%u frust:%u scrn:%u hzb:%u sub:%u",
                                         (unsigned)frame_stats.triangles_input,
                                         (unsigned)frame_stats.triangles_frustum_culled,
                                         (unsigned)frame_stats.triangles_screen_culled,
                                         (unsigned)frame_stats.triangles_hzb_predicted_occluded,
                                         (unsigned)frame_stats.triangles_submitted);
            }
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(12),
                                     0x00a0ffd0u,
                                     "Instances total:%u frustumVisible:%u culled:%u clusters vis/test:%u/%u",
                                     (unsigned)frame_instance_total,
                                     (unsigned)frame_instance_visible,
                                     (unsigned)frame_instance_culled,
                                     (unsigned)frame_clusters_visible,
                                     (unsigned)frame_clusters_tested);
#if BBR_ENABLE_STAGE_TIMING
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(13),
                                     0x00c0ffc0u,
                                     "Stage ms~ xform:%.1f clip:%.1f hzbB:%.1f hzbT:%.1f rast:%.1f (sampled)",
                                     frame_stats.stage_transform_cull_ms,
                                     frame_stats.stage_near_clip_project_ms,
                                     frame_stats.stage_hzb_build_ms,
                                     frame_stats.stage_hzb_test_ms,
                                     frame_stats.stage_raster_ms);
#endif
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(14), 0x00a0ff80u, "Main pass time: %.3f ms", main_pass_time_avg_ms);
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(15), 0x0080d0a0u, "Total frame time: %.3f ms", frame_time_avg_ms);
            (void)window_present_canvas(window,
                                        (const u8 *)canvas_color,
                                        canvas_width,
                                        canvas_height,
                                        (s32)((size_t)canvas_width * sizeof(u32)));
        }
    }

    free(instance_buffer);
    free(culled_indices);
    free(occlusion_depth);
    free(wall_draw_vertices);
    mesh_culler_destroy(mesh_culler);
    free(canvas_color);
    free(canvas_depth);
    free(debug_color);
    free(debug_depth);
    model_free(&wall_mesh);
    model_free(&tonnel_mesh);
    model_free(&external_mesh);
    bbr_destroy(raster);
    window_destroy(window);
    return 0;
}
