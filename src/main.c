#include "windowapi.h"
#include "helpers.h"
#include "bbr_camera.h"
#include "bbraster.h"
#include "model_loader.h"
#include "mesh_culler.h"
#include "bbr_hiz.h"
#include "mesh_cull_hiz.h"
#include "bbr_simd_internal.h"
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

typedef struct DrawInstance {
    f32 tx;
    f32 ty;
    f32 tz;
    f32 sort_cam_z;
} DrawInstance;

static int draw_instance_cmp_front_to_back(const void *a, const void *b) {
    const DrawInstance *ia = (const DrawInstance *)a;
    const DrawInstance *ib = (const DrawInstance *)b;
    if (ia->sort_cam_z < ib->sort_cam_z) {
        return -1;
    }
    if (ia->sort_cam_z > ib->sort_cam_z) {
        return 1;
    }
    return 0;
}

#define HIZ_UPDATE_INSTANCE_INTERVAL 4u

typedef struct HizBatchState {
    bool dirty;
    s32 min_x;
    s32 min_y;
    s32 max_x;
    s32 max_y;
    u32 pending_instances;
} HizBatchState;

static void hiz_batch_reset(HizBatchState *batch) {
    batch->dirty = false;
    batch->min_x = 0;
    batch->min_y = 0;
    batch->max_x = 0;
    batch->max_y = 0;
    batch->pending_instances = 0u;
}

static void hiz_batch_extend_rect(HizBatchState *batch, s32 min_x, s32 min_y, s32 max_x, s32 max_y) {
    if (min_x >= max_x || min_y >= max_y) {
        return;
    }
    if (!batch->dirty) {
        batch->min_x = min_x;
        batch->min_y = min_y;
        batch->max_x = max_x;
        batch->max_y = max_y;
        batch->dirty = true;
    } else {
        if (min_x < batch->min_x) {
            batch->min_x = min_x;
        }
        if (min_y < batch->min_y) {
            batch->min_y = min_y;
        }
        if (max_x > batch->max_x) {
            batch->max_x = max_x;
        }
        if (max_y > batch->max_y) {
            batch->max_y = max_y;
        }
    }
}

static void hiz_flush_rect_timed(BBR_HiZ *hiz,
                                 const f32 *full_depth,
                                 s32 full_pitch_floats,
                                 s32 rect_min_x,
                                 s32 rect_min_y,
                                 s32 rect_max_x,
                                 s32 rect_max_y,
                                 f64 *out_build_ms,
                                 u32 *out_update_count) {
    const f64 t0 = helpers_time_now_seconds();
    bbr_hiz_update_from_depth_rect(hiz, full_depth, full_pitch_floats, rect_min_x, rect_min_y, rect_max_x, rect_max_y);
    *out_build_ms += (helpers_time_now_seconds() - t0) * 1000.0;
    ++*out_update_count;
}

static void hiz_batch_flush(HizBatchState *batch,
                          BBR_HiZ *hiz,
                          const f32 *full_depth,
                          s32 full_pitch_floats,
                          f64 *out_build_ms,
                          u32 *out_update_count) {
    if (!batch->dirty) {
        return;
    }
    hiz_flush_rect_timed(hiz,
                         full_depth,
                         full_pitch_floats,
                         batch->min_x,
                         batch->min_y,
                         batch->max_x,
                         batch->max_y,
                         out_build_ms,
                         out_update_count);
    hiz_batch_reset(batch);
}

static void hiz_track_instance_draw(HizBatchState *batch,
                                    const MeshCullFrame *frame,
                                    const MeshCullInstance *instance,
                                    f32 bounds_min_x,
                                    f32 bounds_min_y,
                                    f32 bounds_min_z,
                                    f32 bounds_max_x,
                                    f32 bounds_max_y,
                                    f32 bounds_max_z,
                                    s32 viewport_width,
                                    s32 viewport_height,
                                    f32 focal_length) {
    MeshCullInstanceCtx instance_ctx;
    mesh_cull_instance_ctx_from_instance(instance, &instance_ctx);
    MeshCullScreenBounds screen_bounds;
    ++batch->pending_instances;
    if (mesh_cull_project_aabb_bounds(frame,
                                      &instance_ctx,
                                      bounds_min_x,
                                      bounds_min_y,
                                      bounds_min_z,
                                      bounds_max_x,
                                      bounds_max_y,
                                      bounds_max_z,
                                      viewport_width,
                                      viewport_height,
                                      focal_length,
                                      &screen_bounds) &&
        screen_bounds.valid) {
        hiz_batch_extend_rect(batch,
                              screen_bounds.min_x,
                              screen_bounds.min_y,
                              screen_bounds.max_x,
                              screen_bounds.max_y);
    } else {
        hiz_batch_extend_rect(batch, 0, 0, viewport_width, viewport_height);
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

static bool try_load_model_mesh(const char *path,
                                const char *label,
                                BBR_ModelMesh *mesh,
                                BBR_ModelBounds *bounds) {
    if (!model_load_obj(path, mesh)) {
        fprintf(stderr, "failed to load %s mesh: %s\n", label, path);
        return false;
    }
    *bounds = model_compute_bounds(mesh->vertices, mesh->vertex_count);
    return true;
}

static void draw_mesh_desc_from_template(BBR_DrawMesh3DDesc *dst,
                                         const BBR_DrawMesh3DDesc *src,
                                         const BBR_ModelMesh *mesh) {
    *dst = *src;
    dst->vertices = mesh->vertices;
    dst->vertex_count = mesh->vertex_count;
    dst->indices = (const void *)mesh->indices;
    dst->index_count = mesh->index_count;
    dst->index_type = BBR_INDEX_U32;
}

static void draw_mesh_desc_set_model(BBR_DrawMesh3DDesc *draw,
                                     f32 tx,
                                     f32 ty,
                                     f32 tz,
                                     f32 scale,
                                     f32 yaw,
                                     f32 pitch) {
    draw->model.translation_x = tx;
    draw->model.translation_y = ty;
    draw->model.translation_z = tz;
    draw->model.scale = scale;
    draw->model.yaw = yaw;
    draw->model.pitch = pitch;
}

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
                                          f32 *out_sy,
                                          f32 *out_cam_z) {
    BBR_CameraBasis basis;
    bbr_camera_basis_from_yaw_pitch(cam->yaw, cam->pitch, &basis);
    f32 cx = 0.0f;
    f32 cy = 0.0f;
    f32 cz = 0.0f;
    bbr_world_to_camera(&basis, cam->x, cam->y, cam->z, world_x, world_y, world_z, &cx, &cy, &cz);
    if (cz <= cam->near_plane || cz >= cam->far_plane) {
        return false;
    }
    const f32 half_w = (f32)cam->target_width * 0.5f;
    const f32 half_h = (f32)cam->target_height * 0.5f;
    const f32 inv_z = 1.0f / cz;
    *out_sx = half_w + cx * inv_z * cam->focal;
    *out_sy = half_h - cy * inv_z * cam->focal;
    if (out_cam_z != NULL) {
        *out_cam_z = cz;
    }
    return true;
}

static void build_debug_view_from_main_pass(u32 *debug_color,
                                            f32 *debug_depth,
                                            s32 debug_width,
                                            s32 debug_height,
                                            const u32 *main_color,
                                            const f32 *main_depth,
                                            s32 main_width,
                                            s32 main_height,
                                            f32 cam_x,
                                            f32 cam_y,
                                            f32 cam_z,
                                            const BBR_CameraBasis *main_basis,
                                            f32 main_focal,
                                            f32 main_near,
                                            f32 main_far,
                                            const BBR_PerspectiveFrustum *main_frustum) {
    const f32 debug_half_h = (f32)debug_height * 0.5f;
    const DebugCameraParams dbg_cam = {
        .x = cam_x,
        .y = cam_y + 16.0f,
        .z = cam_z,
        .yaw = 0.0f,
        .pitch = -1.45f,
        .focal = debug_half_h * 1.1f,
        .near_plane = 0.1f,
        .far_plane = 300.0f,
        .target_width = debug_width,
        .target_height = debug_height,
    };
    const f32 debug_depth_clear = dbg_cam.far_plane;

    const size_t debug_pixel_count = (size_t)debug_width * (size_t)debug_height;
    for (size_t i = 0u; i < debug_pixel_count; ++i) {
        debug_color[i] = 0x00202024u;
        debug_depth[i] = debug_depth_clear;
    }

    const f32 main_half_w = (f32)main_width * 0.5f;
    const f32 main_half_h = (f32)main_height * 0.5f;
    const s32 sample_stride = 2;

    for (s32 py = 0; py < main_height; py += sample_stride) {
        for (s32 px = 0; px < main_width; px += sample_stride) {
            const size_t main_idx = (size_t)py * (size_t)main_width + (size_t)px;
            const f32 depth01 = main_depth[main_idx];
            if (!(depth01 < 1.0f)) {
                continue;
            }

            BBR_Vec3 world;
            {
                const f32 z_cam = main_near + depth01 * (main_far - main_near);
                const f32 cam_vx = ((f32)px + 0.5f - main_half_w) / main_focal * z_cam;
                const f32 cam_vy = (main_half_h - ((f32)py + 0.5f)) / main_focal * z_cam;
                bbr_camera_to_world(main_basis, cam_x, cam_y, cam_z, cam_vx, cam_vy, z_cam, &world);
            }

            f32 sx = 0.0f;
            f32 sy = 0.0f;
            f32 dbg_z = 0.0f;
            if (!project_world_to_debug_screen(&dbg_cam, world.x, world.y, world.z, &sx, &sy, &dbg_z)) {
                continue;
            }

            const s32 ix0 = (s32)lroundf(sx);
            const s32 iy0 = (s32)lroundf(sy);
            const u32 sample_color = main_color[main_idx];
            for (s32 dy = 0; dy < sample_stride; ++dy) {
                const s32 iy = iy0 + dy;
                if (iy < 0 || iy >= debug_height) {
                    continue;
                }
                for (s32 dx = 0; dx < sample_stride; ++dx) {
                    const s32 ix = ix0 + dx;
                    if (ix < 0 || ix >= debug_width) {
                        continue;
                    }
                    const size_t dbg_idx = (size_t)iy * (size_t)debug_width + (size_t)ix;
                    if (dbg_z < debug_depth[dbg_idx]) {
                        debug_depth[dbg_idx] = dbg_z;
                        debug_color[dbg_idx] = sample_color;
                    }
                }
            }
        }
    }

    const f32 near_half_x = main_near * main_frustum->tan_half_x;
    const f32 near_half_y = main_near * main_frustum->tan_half_y;
    const f32 far_half_x = main_far * main_frustum->tan_half_x;
    const f32 far_half_y = main_far * main_frustum->tan_half_y;
    const BBR_Vec3 ncenter = {
        cam_x + main_basis->fwd_x * main_near,
        cam_y + main_basis->fwd_y * main_near,
        cam_z + main_basis->fwd_z * main_near,
    };
    const BBR_Vec3 fcenter = {
        cam_x + main_basis->fwd_x * main_far,
        cam_y + main_basis->fwd_y * main_far,
        cam_z + main_basis->fwd_z * main_far,
    };
    static const f32 k_corner_signs[4][2] = {
        {-1.0f, -1.0f},
        { 1.0f, -1.0f},
        { 1.0f,  1.0f},
        {-1.0f,  1.0f},
    };
    BBR_Vec3 fc[8];
    for (u32 i = 0u; i < 4u; ++i) {
        bbr_perspective_frustum_corner_world(&ncenter,
                                             main_basis,
                                             near_half_x,
                                             near_half_y,
                                             k_corner_signs[i][0],
                                             k_corner_signs[i][1],
                                             &fc[i]);
        bbr_perspective_frustum_corner_world(&fcenter,
                                             main_basis,
                                             far_half_x,
                                             far_half_y,
                                             k_corner_signs[i][0],
                                             k_corner_signs[i][1],
                                             &fc[i + 4u]);
    }
    const s32 edges[12][2] = {
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7},
    };
    for (u32 ei = 0u; ei < 12u; ++ei) {
        const BBR_Vec3 a = fc[edges[ei][0]];
        const BBR_Vec3 b = fc[edges[ei][1]];
        f32 sx0 = 0.0f;
        f32 sy0 = 0.0f;
        f32 sx1 = 0.0f;
        f32 sy1 = 0.0f;
        if (!project_world_to_debug_screen(&dbg_cam, a.x, a.y, a.z, &sx0, &sy0, NULL)) {
            continue;
        }
        if (!project_world_to_debug_screen(&dbg_cam, b.x, b.y, b.z, &sx1, &sy1, NULL)) {
            continue;
        }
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
    BBR_ModelMesh tonnel_mesh = {0};
    bool tonnel_mesh_loaded = false;
    u32 external_first_nonwhite_color = 0xffffffffu;
    u32 external_nonwhite_vertex_count = 0u;
    s32 grid_cols = 3;
    s32 grid_rows = 3;
    DrawInstance *instance_buffer = NULL;
    u32 instance_buffer_capacity = 0u;
    MeshCuller *mesh_culler = NULL;
    BBR_HiZ *mesh_hiz = NULL;
    bool mesh_bvh_enabled = true;
    bool mesh_hiz_enabled = true;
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
    const BBR_ModelBounds model_bounds = model_compute_bounds(active_vertices, active_vertex_count);
    BBR_ModelBounds tonnel_bounds = {0};
    tonnel_mesh_loaded = try_load_model_mesh(".\\models\\tonnel1.obj", "tonnel", &tonnel_mesh, &tonnel_bounds);
    mesh_culler_runtime_init();
    {
        MeshCullBuildDesc cdesc = {
            .vertices = active_vertices,
            .vertex_count = active_vertex_count,
            .indices_u32 = active_indices_u32,
            .index_count = active_index_count,
            .cluster_triangle_count = 4096u,
        };
        if (!mesh_culler_build(&mesh_culler, &cdesc)) {
            fprintf(stderr, "failed to build mesh culler\n");
        }
    }

    /* Camera state in world space. */
    f32 cam_x = -35.0f;
    f32 cam_y = 0.0f;
    f32 cam_z = 40.0f;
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
    u32 frame_instance_triangles_drawn = 0u;
    u32 frame_clusters_tested = 0u;
    u32 frame_clusters_visible = 0u;
    u32 frame_clusters_occluded = 0u;
    u32 frame_occluded_triangles = 0u;
    f64 frame_hiz_build_ms = 0.0;
    f64 frame_hiz_cull_ms = 0.0;
    u32 frame_hiz_update_count = 0u;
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
                if (event.data.key.key == KEY_5) {
                    mesh_bvh_enabled = !mesh_bvh_enabled;
                    continue;
                }
                if (event.data.key.key == KEY_6) {
                    mesh_hiz_enabled = !mesh_hiz_enabled;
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
                bbr_hiz_destroy(mesh_hiz);
                mesh_hiz = NULL;
                canvas_color = NULL;
                canvas_depth = NULL;
                debug_color = NULL;
                debug_depth = NULL;
                canvas_width = 0;
                canvas_height = 0;
                debug_width = 0;
                debug_height = 0;

                canvas_color = (u32 *)malloc((size_t)desired_canvas_width * (size_t)desired_canvas_height * sizeof(u32));
                canvas_depth = (f32 *)malloc((size_t)desired_canvas_width * (size_t)desired_canvas_height * sizeof(f32));
                debug_width = desired_canvas_width / 3;
                debug_height = desired_canvas_height / 3;
                if (debug_width < 1) debug_width = 1;
                if (debug_height < 1) debug_height = 1;
                debug_color = (u32 *)malloc((size_t)debug_width * (size_t)debug_height * sizeof(u32));
                debug_depth = (f32 *)malloc((size_t)debug_width * (size_t)debug_height * sizeof(f32));
                if (canvas_color == NULL || canvas_depth == NULL || debug_color == NULL || debug_depth == NULL) {
                    free(canvas_color);
                    free(canvas_depth);
                    free(debug_color);
                    free(debug_depth);
                    canvas_color = NULL;
                    canvas_depth = NULL;
                    debug_color = NULL;
                    debug_depth = NULL;
                    fprintf(stderr, "failed to allocate canvas buffers\n");
                    window_request_close(window);
                    window_backbuffer_present(window);
                    continue;
                }
                canvas_width = desired_canvas_width;
                canvas_height = desired_canvas_height;
                canvas_recreate = false;

                {
                    BBR_HiZDesc hiz_desc = {
                        .full_width = canvas_width,
                        .full_height = canvas_height,
                    };
                    if (!bbr_hiz_create(&mesh_hiz, &hiz_desc)) {
                        fprintf(stderr, "failed to create Hi-Z buffer\n");
                    }
                }
            }

            const f64 frame_end_seconds = helpers_time_now_seconds();
            const f64 frame_time_ms = (frame_end_seconds - frame_begin_seconds) * 1000.0;
            const f64 frame_dt_seconds = frame_time_ms * 0.001;
            frame_begin_seconds = frame_end_seconds;
            helpers_ema_update(&frame_time_avg_ms, frame_time_ms, &frame_time_avg_initialized, 0.05);

            const f32 half_h = (f32)canvas_height * 0.5f;

            /* Camera motion (WASDQE) in world space. */
            const f32 dt_seconds = (f32)frame_dt_seconds;
            const f32 move_speed = 3.0f;
            const f32 cam_yaw_f = (f32)cam_yaw;
            const f32 cam_pitch_f = (f32)cam_pitch;
            BBR_CameraBasis cam_basis;
            bbr_camera_basis_from_yaw_pitch(cam_yaw_f, cam_pitch_f, &cam_basis);

            if (key_w) { cam_x += cam_basis.fwd_x * move_speed * dt_seconds; cam_y += cam_basis.fwd_y * move_speed * dt_seconds; cam_z += cam_basis.fwd_z * move_speed * dt_seconds; }
            if (key_s) { cam_x -= cam_basis.fwd_x * move_speed * dt_seconds; cam_y -= cam_basis.fwd_y * move_speed * dt_seconds; cam_z -= cam_basis.fwd_z * move_speed * dt_seconds; }
            if (key_a) { cam_x -= cam_basis.right_x * move_speed * dt_seconds; cam_z -= cam_basis.right_z * move_speed * dt_seconds; }
            if (key_d) { cam_x += cam_basis.right_x * move_speed * dt_seconds; cam_z += cam_basis.right_z * move_speed * dt_seconds; }
            if (key_q) { cam_x -= cam_basis.up_x * move_speed * dt_seconds; cam_y -= cam_basis.up_y * move_speed * dt_seconds; cam_z -= cam_basis.up_z * move_speed * dt_seconds; }
            if (key_e) { cam_x += cam_basis.up_x * move_speed * dt_seconds; cam_y += cam_basis.up_y * move_speed * dt_seconds; cam_z += cam_basis.up_z * move_speed * dt_seconds; }

            const f32 focal = half_h * 1.25f;
            const f32 main_near_plane = 0.1f;
            const f32 main_far_plane = 200.0f;
            BBR_PerspectiveFrustum main_frustum;
            bbr_perspective_frustum_from_viewport(canvas_width,
                                                  canvas_height,
                                                  focal,
                                                  main_near_plane,
                                                  main_far_plane,
                                                  &main_frustum);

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
                        .near_plane = main_near_plane,
                        .far_plane = main_far_plane,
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
                    frame_instance_triangles_drawn = 0u;
                    frame_clusters_tested = 0u;
                    frame_clusters_visible = 0u;
                    frame_clusters_occluded = 0u;
                    frame_occluded_triangles = 0u;
                    frame_hiz_build_ms = 0.0;
                    frame_hiz_cull_ms = 0.0;
                    frame_hiz_update_count = 0u;
                    memset(&frame_stats, 0, sizeof(frame_stats));

                    if (mesh_hiz != NULL && mesh_hiz_enabled && pipeline.depth.test_enable) {
                        bbr_hiz_reset(mesh_hiz);
                    }

                    MeshCullView mesh_cull_view;
                    MeshCullFrame mesh_cull_frame;
                    HizBatchState hiz_batch;
                    hiz_batch_reset(&hiz_batch);
                    const bool use_mesh_bvh = mesh_bvh_enabled && mesh_culler != NULL;
                    const bool use_mesh_hiz = mesh_hiz_enabled && use_mesh_bvh && mesh_hiz != NULL && pipeline.depth.test_enable;
                    if (use_mesh_bvh) {
                        mesh_cull_view_from_perspective(&mesh_cull_view,
                                                        cam_x,
                                                        cam_y,
                                                        cam_z,
                                                        draw_cube.camera.near_plane,
                                                        draw_cube.camera.far_plane,
                                                        canvas_width,
                                                        canvas_height,
                                                        focal,
                                                        &cam_basis);
                        mesh_cull_frame_from_view(&mesh_cull_view, &mesh_cull_frame);
                    }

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

                    const f32 model_radius_world = model_bounds.radius * draw_cube.model.scale;
                    const f32 model_center_x_local = model_bounds.center_x * draw_cube.model.scale;
                    const f32 model_center_y_local = model_bounds.center_y * draw_cube.model.scale;
                    const f32 model_center_z_local = model_bounds.center_z * draw_cube.model.scale;

                    if (tonnel_mesh_loaded) {
                        BBR_DrawMesh3DDesc draw_tonnel;
                        draw_mesh_desc_from_template(&draw_tonnel, &draw_cube, &tonnel_mesh);
                        draw_mesh_desc_set_model(&draw_tonnel,
                                                 -tonnel_bounds.center_x - 10,
                                                 -tonnel_bounds.center_y,
                                                 -tonnel_bounds.center_z + 10,
                                                 1.0f,
                                                 0.0f,
                                                 0.0f);
                        (void)bbr_draw_mesh_3d(raster, &draw_tonnel);
                        if (mesh_hiz != NULL && mesh_hiz_enabled && pipeline.depth.test_enable && use_mesh_bvh) {
                            MeshCullInstance tonnel_inst = {
                                .tx = -tonnel_bounds.center_x,
                                .ty = -tonnel_bounds.center_y,
                                .tz = -tonnel_bounds.center_z,
                                .scale = 1.0f,
                                .yaw = 0.0f,
                                .pitch = 0.0f,
                            };
                            MeshCullScreenBounds tonnel_screen;
                            MeshCullInstanceCtx tonnel_inst_ctx;
                            mesh_cull_instance_ctx_from_instance(&tonnel_inst, &tonnel_inst_ctx);
                            if (mesh_cull_project_aabb_bounds(&mesh_cull_frame,
                                                              &tonnel_inst_ctx,
                                                              tonnel_bounds.min_x,
                                                              tonnel_bounds.min_y,
                                                              tonnel_bounds.min_z,
                                                              tonnel_bounds.max_x,
                                                              tonnel_bounds.max_y,
                                                              tonnel_bounds.max_z,
                                                              canvas_width,
                                                              canvas_height,
                                                              focal,
                                                              &tonnel_screen) &&
                                tonnel_screen.valid) {
                                hiz_flush_rect_timed(mesh_hiz,
                                                     canvas_depth,
                                                     canvas_width,
                                                     tonnel_screen.min_x,
                                                     tonnel_screen.min_y,
                                                     tonnel_screen.max_x,
                                                     tonnel_screen.max_y,
                                                     &frame_hiz_build_ms,
                                                     &frame_hiz_update_count);
                            }
                        }
                    }

                    for (s32 row = 0; row < grid_rows; ++row) {
                        for (s32 col = 0; col < grid_cols; ++col) {
                            const f32 tx = ((f32)col - half_cols) * spacing;
                            const f32 ty = 0.0f;
                            const f32 tz = (half_rows - (f32)row) * spacing;

                            const f32 world_x = tx + model_center_x_local;
                            const f32 world_y = ty + model_center_y_local;
                            const f32 world_z = tz + model_center_z_local;
                            f32 center_cam_x = 0.0f;
                            f32 center_cam_y = 0.0f;
                            f32 center_cam_z = 0.0f;
                            bbr_world_to_camera(&cam_basis,
                                                cam_x,
                                                cam_y,
                                                cam_z,
                                                world_x,
                                                world_y,
                                                world_z,
                                                &center_cam_x,
                                                &center_cam_y,
                                                &center_cam_z);

                            if (!bbr_sphere_intersects_perspective_frustum(center_cam_x,
                                                                         center_cam_y,
                                                                         center_cam_z,
                                                                         model_radius_world,
                                                                         &main_frustum)) {
                                ++frame_instance_culled;
                                continue;
                            }

                            const DrawInstance instance = {
                                .tx = tx,
                                .ty = ty,
                                .tz = tz,
                                .sort_cam_z = center_cam_z,
                            };
                            instance_buffer[frame_instance_visible] = instance;
                            ++frame_instance_visible;
                        }
                    }

                    if (frame_instance_visible > 1u) {
                        qsort(instance_buffer,
                              (size_t)frame_instance_visible,
                              sizeof(DrawInstance),
                              draw_instance_cmp_front_to_back);
                    }

                    for (u32 i = 0u; i < frame_instance_visible; ++i) {
                        BBR_DrawMesh3DDesc draw_instance = draw_cube;
                        draw_instance.model.translation_x = instance_buffer[i].tx;
                        draw_instance.model.translation_y = instance_buffer[i].ty;
                        draw_instance.model.translation_z = instance_buffer[i].tz;
                        if (use_mesh_bvh) {
                            if (culled_indices_capacity < active_index_count) {
                                u32 *next_indices = (u32 *)realloc(culled_indices,
                                                                   (size_t)active_index_count * sizeof(u32));
                                if (next_indices == NULL) {
                                    fprintf(stderr, "failed to allocate culled index buffer\n");
                                    window_request_close(window);
                                    break;
                                }
                                culled_indices = next_indices;
                                culled_indices_capacity = active_index_count;
                            }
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
                            bool collected = false;
                            if (use_mesh_hiz) {
                                const f64 hiz_cull_t0 = helpers_time_now_seconds();
                                collected = mesh_culler_collect_visible_indices_hiz_frame(mesh_culler,
                                                                                          &mesh_cull_frame,
                                                                                          &inst,
                                                                                          mesh_hiz,
                                                                                          canvas_width,
                                                                                          canvas_height,
                                                                                          focal,
                                                                                          culled_indices,
                                                                                          culled_indices_capacity,
                                                                                          &visible_index_count,
                                                                                          &cres);
                                frame_hiz_cull_ms += (helpers_time_now_seconds() - hiz_cull_t0) * 1000.0;
                            } else {
                                collected = mesh_culler_collect_visible_indices_frame(mesh_culler,
                                                                                      &mesh_cull_frame,
                                                                                      &inst,
                                                                                      culled_indices,
                                                                                      culled_indices_capacity,
                                                                                      &visible_index_count,
                                                                                      &cres);
                            }
                            if (collected) {
                                frame_clusters_tested += cres.tested_clusters;
                                frame_clusters_visible += cres.visible_clusters;
                                frame_clusters_occluded += cres.occluded_clusters;
                                frame_occluded_triangles += cres.occluded_triangles;
                                frame_instance_triangles_drawn += cres.visible_triangles;
                                if (visible_index_count == 0u) {
                                    continue;
                                }
                                if (!cres.draw_original_indices) {
                                    draw_instance.indices = culled_indices;
                                    draw_instance.index_count = visible_index_count;
                                    draw_instance.index_type = BBR_INDEX_U32;
                                }
                            }
                        } else {
                            frame_instance_triangles_drawn += active_triangle_count;
                        }
                        (void)bbr_draw_mesh_3d(raster, &draw_instance);
                        if (use_mesh_hiz) {
                            MeshCullInstance inst = {
                                .tx = draw_instance.model.translation_x,
                                .ty = draw_instance.model.translation_y,
                                .tz = draw_instance.model.translation_z,
                                .scale = draw_instance.model.scale,
                                .yaw = draw_instance.model.yaw,
                                .pitch = draw_instance.model.pitch,
                            };
                            hiz_track_instance_draw(&hiz_batch,
                                                    &mesh_cull_frame,
                                                    &inst,
                                                    model_bounds.min_x,
                                                    model_bounds.min_y,
                                                    model_bounds.min_z,
                                                    model_bounds.max_x,
                                                    model_bounds.max_y,
                                                    model_bounds.max_z,
                                                    canvas_width,
                                                    canvas_height,
                                                    focal);
                            if (hiz_batch.pending_instances >= HIZ_UPDATE_INSTANCE_INTERVAL) {
                                hiz_batch_flush(&hiz_batch,
                                                mesh_hiz,
                                                canvas_depth,
                                                canvas_width,
                                                &frame_hiz_build_ms,
                                                &frame_hiz_update_count);
                            }
                        }
                    }
                    if (use_mesh_hiz) {
                        hiz_batch_flush(&hiz_batch,
                                        mesh_hiz,
                                        canvas_depth,
                                        canvas_width,
                                        &frame_hiz_build_ms,
                                        &frame_hiz_update_count);
                    }
                    (void)bbr_get_frame_stats(raster, &frame_stats);
                }
                bbr_end_frame(raster);
                {
                    const f64 main_pass_end_seconds = helpers_time_now_seconds();
                    const f64 main_pass_ms = (main_pass_end_seconds - main_pass_begin_seconds) * 1000.0;
                    helpers_ema_update(&main_pass_time_avg_ms, main_pass_ms, &main_pass_time_avg_initialized, 0.05);
                }

                {
                    build_debug_view_from_main_pass(debug_color,
                                                    debug_depth,
                                                    debug_width,
                                                    debug_height,
                                                    canvas_color,
                                                    canvas_depth,
                                                    canvas_width,
                                                    canvas_height,
                                                    cam_x,
                                                    cam_y,
                                                    cam_z,
                                                    &cam_basis,
                                                    focal,
                                                    draw_cube.camera.near_plane,
                                                    draw_cube.camera.far_plane,
                                                    &main_frustum);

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
            window_debug_text_clear(window);
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(0), 0x00ffffffu, "ESC to quit");
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(1), 0x00ffffffu, "WASDQE move, click lock, MMB unlock");
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(2), 0x00ffffffu, "0 DebugTris 1 Cull 2 FrontFace 3 DepthTest 4 DepthWrite 5 MeshBVH 6 Hi-Z");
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
                                         "Tri drawn (cluster visible): %u",
                                         (unsigned)frame_instance_triangles_drawn);
                window_debug_text_printf(window,
                                         8,
                                         WINDOW_DEBUG_TEXT_Y(10),
                                         0x00b0d0ffu,
                                         "Cull: BVH:%s Hi-Z:%s (%s) | xform:%s",
                                         use_external_model && mesh_culler != NULL && mesh_bvh_enabled ? "ON" : "OFF",
                                         use_external_model && mesh_culler != NULL && mesh_hiz_enabled ? "ON" : "OFF",
                                         mesh_culler_simd_level_name(),
                                         bbr_transform_simd_level_name());
                window_debug_text_printf(window,
                                         8,
                                         WINDOW_DEBUG_TEXT_Y(11),
                                         0x00b0ffc0u,
                                         "Raster in:%u frust:%u scrn:%u sub:%u",
                                         (unsigned)frame_stats.triangles_input,
                                         (unsigned)frame_stats.triangles_frustum_culled,
                                         (unsigned)frame_stats.triangles_screen_culled,
                                         (unsigned)frame_stats.triangles_submitted);
            }
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(12),
                                     0x00a0ffd0u,
                                     "Instances total:%u frustumVisible:%u culled:%u clusters vis/test/occl:%u/%u/%u",
                                     (unsigned)frame_instance_total,
                                     (unsigned)frame_instance_visible,
                                     (unsigned)frame_instance_culled,
                                     (unsigned)frame_clusters_visible,
                                     (unsigned)frame_clusters_tested,
                                     (unsigned)frame_clusters_occluded);
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(13),
                                     0x00ffd0a0u,
                                     "Hi-Z occl tris:%u build:%.2fms cull:%.2fms upd:%u",
                                     (unsigned)frame_occluded_triangles,
                                     frame_hiz_build_ms,
                                     frame_hiz_cull_ms,
                                     (unsigned)frame_hiz_update_count);
#if BBR_ENABLE_STAGE_TIMING
            window_debug_text_printf(window,
                                     8,
                                     WINDOW_DEBUG_TEXT_Y(14),
                                     0x00c0ffc0u,
                                     "Stage ms~ xform:%.1f near:%.1f proj:%.1f scrn:%.1f rast:%.1f",
                                     frame_stats.stage_transform_cull_ms,
                                     frame_stats.stage_near_clip_ms,
                                     frame_stats.stage_project_ms,
                                     frame_stats.stage_screen_cull_ms,
                                     frame_stats.stage_raster_ms);
#endif
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(15), 0x00a0ff80u, "Main pass time: %.3f ms", main_pass_time_avg_ms);
            window_debug_text_printf(window, 8, WINDOW_DEBUG_TEXT_Y(16), 0x0080d0a0u, "Total frame time: %.3f ms", frame_time_avg_ms);
            (void)window_present_canvas(window,
                                        (const u8 *)canvas_color,
                                        canvas_width,
                                        canvas_height,
                                        (s32)((size_t)canvas_width * sizeof(u32)));
        }
    }

    free(instance_buffer);
    free(culled_indices);
    mesh_culler_destroy(mesh_culler);
    bbr_hiz_destroy(mesh_hiz);
    free(canvas_color);
    free(canvas_depth);
    free(debug_color);
    free(debug_depth);
    model_free(&tonnel_mesh);
    model_free(&external_mesh);
    bbr_destroy(raster);
    window_destroy(window);
    return 0;
}
