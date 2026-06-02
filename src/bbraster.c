#include "bbraster.h"

#if BBR_ENABLE_STAGE_TIMING
#include "helpers.h"
#endif

#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct BBR_VertexDecoded {
    f32 x;
    f32 y;
    f32 z;
    u32 color_bgra8;
} BBR_VertexDecoded;

typedef struct BBR_CameraVertex {
    f32 x;
    f32 y;
    f32 z;
    u32 color_rgba8;
} BBR_CameraVertex;

typedef struct BBR_ModelSpaceVertex {
    f32 x;
    f32 y;
    f32 z;
    u32 color_rgba8;
} BBR_ModelSpaceVertex;

typedef struct BBR_FrustumCullParams {
    f32 near_plane;
    f32 far_plane;
    f32 tan_half_x;
    f32 tan_half_y;
} BBR_FrustumCullParams;

typedef struct BBR_HZB {
    f32 *max_depth;
    u32 *level_offsets;
    s32 width;
    s32 height;
    u32 level_count;
    u32 texel_count;
    bool valid;
} BBR_HZB;

struct BBR_Context {
    bool frame_active;
    BBR_FrameTarget frame_target;
    BBR_Viewport viewport;
    BBR_ScissorRect scissor;
    BBR_PipelineState pipeline;
    const BBR_Texture2D *textures[BBR_MAX_TEXTURE_SLOTS];
    BBR_HZB hzb;
    BBR_FrameStats stats;
    BBR_ModelSpaceVertex *model_space_verts;
    u32 model_space_verts_capacity;
    const BBR_Vertex3D *model_space_src_vertices;
    u32 model_space_src_vertex_count;
    f32 model_space_scale;
    f32 model_space_yaw;
    f32 model_space_pitch;
    bool hzb_refresh_pending;
    /* Set during bbr_draw_mesh_3d for perspective-correct depth in raster. */
    bool mesh_perspective_depth;
    f32 mesh_depth_near;
    f32 mesh_depth_far;
};

static void bbr_compute_effective_rect(const BBR_Context *ctx, s32 *out_x0, s32 *out_y0, s32 *out_x1, s32 *out_y1);

static f32 bbr_linearize_camera_depth(f32 z_cam, f32 near_plane, f32 far_plane) {
    f32 depth = (z_cam - near_plane) / (far_plane - near_plane);
    if (depth < 0.0f) {
        depth = 0.0f;
    }
    if (depth > 1.0f) {
        depth = 1.0f;
    }
    return depth;
}

static f32 bbr_interpolate_fragment_depth(const BBR_Context *ctx, f32 w0, f32 w1, f32 w2, f32 z0, f32 z1, f32 z2) {
    if (ctx->mesh_perspective_depth) {
        if (z0 <= 1.0e-8f || z1 <= 1.0e-8f || z2 <= 1.0e-8f) {
            return 1.0f;
        }
        const f32 inv_z = w0 / z0 + w1 / z1 + w2 / z2;
        if (inv_z <= 1.0e-8f) {
            return 1.0f;
        }
        return bbr_linearize_camera_depth(1.0f / inv_z, ctx->mesh_depth_near, ctx->mesh_depth_far);
    }
    return w0 * z0 + w1 * z1 + w2 * z2;
}

#if BBR_ENABLE_STAGE_TIMING
enum { BBR_STAGE_TIME_SAMPLE_STRIDE = 1024u };

static bool bbr_stage_time_should_sample(u32 triangle_index) {
    return (triangle_index % BBR_STAGE_TIME_SAMPLE_STRIDE) == 0u;
}

static void bbr_stage_time_add_sampled(f64 *accum_ms, f64 elapsed_seconds) {
    *accum_ms += elapsed_seconds * 1000.0 * (f64)BBR_STAGE_TIME_SAMPLE_STRIDE;
}

static void bbr_stage_time_add_ms(f64 *accum_ms, f64 elapsed_seconds) {
    *accum_ms += elapsed_seconds * 1000.0;
}
#endif

static bool bbr_triangle_trivially_culled_camera(const BBR_CameraVertex tri[3], const BBR_FrustumCullParams *frustum) {
    const BBR_CameraVertex *v0 = &tri[0];
    const BBR_CameraVertex *v1 = &tri[1];
    const BBR_CameraVertex *v2 = &tri[2];

    if (v0->z < frustum->near_plane && v1->z < frustum->near_plane && v2->z < frustum->near_plane) {
        return true;
    }
    if (v0->z > frustum->far_plane && v1->z > frustum->far_plane && v2->z > frustum->far_plane) {
        return true;
    }

    if ((v0->x + v0->z * frustum->tan_half_x) < 0.0f &&
        (v1->x + v1->z * frustum->tan_half_x) < 0.0f &&
        (v2->x + v2->z * frustum->tan_half_x) < 0.0f) {
        return true;
    }
    if ((-v0->x + v0->z * frustum->tan_half_x) < 0.0f &&
        (-v1->x + v1->z * frustum->tan_half_x) < 0.0f &&
        (-v2->x + v2->z * frustum->tan_half_x) < 0.0f) {
        return true;
    }
    if ((v0->y + v0->z * frustum->tan_half_y) < 0.0f &&
        (v1->y + v1->z * frustum->tan_half_y) < 0.0f &&
        (v2->y + v2->z * frustum->tan_half_y) < 0.0f) {
        return true;
    }
    if ((-v0->y + v0->z * frustum->tan_half_y) < 0.0f &&
        (-v1->y + v1->z * frustum->tan_half_y) < 0.0f &&
        (-v2->y + v2->z * frustum->tan_half_y) < 0.0f) {
        return true;
    }
    return false;
}

static u32 bbr_lerp_color_rgba8(u32 color_a, u32 color_b, f32 t) {
    const f32 ia = 1.0f - t;
    const f32 ar = (f32)((color_a >> 24) & 0xffu);
    const f32 ag = (f32)((color_a >> 16) & 0xffu);
    const f32 ab = (f32)((color_a >> 8) & 0xffu);
    const f32 aa = (f32)(color_a & 0xffu);
    const f32 br = (f32)((color_b >> 24) & 0xffu);
    const f32 bg = (f32)((color_b >> 16) & 0xffu);
    const f32 bb = (f32)((color_b >> 8) & 0xffu);
    const f32 ba = (f32)(color_b & 0xffu);
    const u32 rr = (u32)lroundf(ar * ia + br * t);
    const u32 rg = (u32)lroundf(ag * ia + bg * t);
    const u32 rb = (u32)lroundf(ab * ia + bb * t);
    const u32 ra = (u32)lroundf(aa * ia + ba * t);
    return ((rr & 0xffu) << 24) | ((rg & 0xffu) << 16) | ((rb & 0xffu) << 8) | (ra & 0xffu);
}

static BBR_CameraVertex bbr_intersect_edge_with_near(const BBR_CameraVertex *a,
                                                     const BBR_CameraVertex *b,
                                                     f32 near_plane) {
    BBR_CameraVertex out = *a;
    const f32 denom = b->z - a->z;
    if (fabsf(denom) < 1.0e-8f) {
        out.z = near_plane;
        return out;
    }
    const f32 t = (near_plane - a->z) / denom;
    out.x = a->x + (b->x - a->x) * t;
    out.y = a->y + (b->y - a->y) * t;
    out.z = near_plane;
    out.color_rgba8 = bbr_lerp_color_rgba8(a->color_rgba8, b->color_rgba8, t);
    return out;
}

static u32 bbr_clip_triangle_near_plane(const BBR_CameraVertex tri[3],
                                        f32 near_plane,
                                        BBR_CameraVertex out_poly[4]) {
    BBR_CameraVertex in_poly[4];
    u32 in_count = 3u;
    memcpy(in_poly, tri, 3u * sizeof(BBR_CameraVertex));
    u32 out_count = 0u;
    for (u32 i = 0u; i < in_count; ++i) {
        const BBR_CameraVertex cur = in_poly[i];
        const BBR_CameraVertex next = in_poly[(i + 1u) % in_count];
        const bool cur_inside = (cur.z >= near_plane);
        const bool next_inside = (next.z >= near_plane);
        if (cur_inside && next_inside) {
            out_poly[out_count++] = next;
            continue;
        }
        if (cur_inside && !next_inside) {
            out_poly[out_count++] = bbr_intersect_edge_with_near(&cur, &next, near_plane);
            continue;
        }
        if (!cur_inside && next_inside) {
            out_poly[out_count++] = bbr_intersect_edge_with_near(&cur, &next, near_plane);
            out_poly[out_count++] = next;
        }
    }
    return out_count;
}

static u32 bbr_hzb_level_count_for_extent(s32 width, s32 height) {
    u32 levels = 1u;
    s32 w = width;
    s32 h = height;
    while (w > 1 || h > 1) {
        w = (w + 1) / 2;
        h = (h + 1) / 2;
        ++levels;
    }
    return levels;
}

static bool bbr_hzb_ensure_capacity(BBR_Context *ctx, s32 width, s32 height) {
    if (width <= 0 || height <= 0) {
        return false;
    }
    const u32 levels = bbr_hzb_level_count_for_extent(width, height);
    u32 texel_count = 0u;
    s32 w = width;
    s32 h = height;
    for (u32 level = 0u; level < levels; ++level) {
        if ((u64)texel_count + (u64)((u32)w * (u32)h) > (u64)UINT32_MAX) {
            return false;
        }
        texel_count += (u32)w * (u32)h;
        w = (w + 1) / 2;
        h = (h + 1) / 2;
    }

    if (ctx->hzb.width == width &&
        ctx->hzb.height == height &&
        ctx->hzb.level_count == levels &&
        ctx->hzb.max_depth != NULL &&
        ctx->hzb.level_offsets != NULL) {
        return true;
    }

    u32 *next_offsets = (u32 *)malloc((size_t)levels * sizeof(u32));
    if (next_offsets == NULL) {
        return false;
    }
    f32 *next_depth = (f32 *)malloc((size_t)texel_count * sizeof(f32));
    if (next_depth == NULL) {
        free(next_offsets);
        return false;
    }
    free(ctx->hzb.level_offsets);
    free(ctx->hzb.max_depth);

    ctx->hzb.max_depth = next_depth;
    ctx->hzb.level_offsets = next_offsets;
    ctx->hzb.width = width;
    ctx->hzb.height = height;
    ctx->hzb.level_count = levels;
    ctx->hzb.texel_count = texel_count;
    ctx->hzb.valid = false;

    u32 offset = 0u;
    w = width;
    h = height;
    for (u32 level = 0u; level < levels; ++level) {
        ctx->hzb.level_offsets[level] = offset;
        offset += (u32)w * (u32)h;
        w = (w + 1) / 2;
        h = (h + 1) / 2;
    }
    return true;
}

static bool bbr_hzb_build_from_depth(BBR_Context *ctx) {
    if (ctx->frame_target.depth.pixels == NULL ||
        ctx->frame_target.depth.format != BBR_FORMAT_D32F ||
        ctx->frame_target.depth.width <= 0 ||
        ctx->frame_target.depth.height <= 0) {
        return false;
    }
    const s32 width = ctx->frame_target.depth.width;
    const s32 height = ctx->frame_target.depth.height;
    if (!bbr_hzb_ensure_capacity(ctx, width, height)) {
        return false;
    }

    f32 *hzb_data = ctx->hzb.max_depth;
    const u32 level0_offset = ctx->hzb.level_offsets[0];
    for (s32 y = 0; y < height; ++y) {
        const u8 *src_row = (const u8 *)ctx->frame_target.depth.pixels + (size_t)y * (size_t)ctx->frame_target.depth.pitch_bytes;
        const f32 *src = (const f32 *)src_row;
        f32 *dst = hzb_data + level0_offset + (size_t)y * (size_t)width;
        memcpy(dst, src, (size_t)width * sizeof(f32));
    }

    s32 src_w = width;
    s32 src_h = height;
    for (u32 level = 1u; level < ctx->hzb.level_count; ++level) {
        const u32 src_offset = ctx->hzb.level_offsets[level - 1u];
        const u32 dst_offset = ctx->hzb.level_offsets[level];
        const s32 dst_w = (src_w + 1) / 2;
        const s32 dst_h = (src_h + 1) / 2;

        for (s32 y = 0; y < dst_h; ++y) {
            for (s32 x = 0; x < dst_w; ++x) {
                const s32 sx = x * 2;
                const s32 sy = y * 2;
                f32 max_d = hzb_data[src_offset + (u32)sy * (u32)src_w + (u32)sx];
                if (sx + 1 < src_w) {
                    const f32 d = hzb_data[src_offset + (u32)sy * (u32)src_w + (u32)(sx + 1)];
                    if (d > max_d) max_d = d;
                }
                if (sy + 1 < src_h) {
                    const f32 d = hzb_data[src_offset + (u32)(sy + 1) * (u32)src_w + (u32)sx];
                    if (d > max_d) max_d = d;
                    if (sx + 1 < src_w) {
                        const f32 d2 = hzb_data[src_offset + (u32)(sy + 1) * (u32)src_w + (u32)(sx + 1)];
                        if (d2 > max_d) max_d = d2;
                    }
                }
                hzb_data[dst_offset + (u32)y * (u32)dst_w + (u32)x] = max_d;
            }
        }
        src_w = dst_w;
        src_h = dst_h;
    }

    ctx->hzb.valid = true;
    ctx->hzb_refresh_pending = false;
    return true;
}

static void bbr_hzb_invalidate(BBR_Context *ctx) {
    ctx->hzb.valid = false;
    ctx->hzb_refresh_pending = true;
}

static bool bbr_hzb_ensure_for_occlusion(BBR_Context *ctx, bool can_use_occlusion) {
    if (!can_use_occlusion) {
        return true;
    }
    if (ctx->hzb.valid) {
        return true;
    }
    return bbr_hzb_build_from_depth(ctx);
}

static void bbr_hzb_after_draw_depth_writes(BBR_Context *ctx, bool can_use_occlusion, bool wrote_depth) {
    if (!can_use_occlusion || !wrote_depth) {
        return;
    }
    ctx->hzb_refresh_pending = true;
    ctx->hzb.valid = false;
}

static bool bbr_ensure_model_space_cache(BBR_Context *ctx, u32 vertex_count) {
    if (vertex_count > ctx->model_space_verts_capacity) {
        BBR_ModelSpaceVertex *next =
            (BBR_ModelSpaceVertex *)realloc(ctx->model_space_verts, (size_t)vertex_count * sizeof(BBR_ModelSpaceVertex));
        if (next == NULL) {
            return false;
        }
        ctx->model_space_verts = next;
        ctx->model_space_verts_capacity = vertex_count;
    }
    return true;
}

static bool bbr_model_space_cache_matches(const BBR_Context *ctx, const BBR_DrawMesh3DDesc *draw) {
    return ctx->model_space_src_vertices == draw->vertices &&
           ctx->model_space_src_vertex_count == draw->vertex_count &&
           ctx->model_space_scale == draw->model.scale &&
           ctx->model_space_yaw == draw->model.yaw &&
           ctx->model_space_pitch == draw->model.pitch;
}

static bool bbr_build_model_space_cache(BBR_Context *ctx, const BBR_DrawMesh3DDesc *draw) {
    if (!bbr_ensure_model_space_cache(ctx, draw->vertex_count)) {
        return false;
    }
    if (bbr_model_space_cache_matches(ctx, draw)) {
        return true;
    }

    const f32 model_cy = cosf(draw->model.yaw);
    const f32 model_sy = sinf(draw->model.yaw);
    const f32 model_cx = cosf(draw->model.pitch);
    const f32 model_sx = sinf(draw->model.pitch);
    const f32 scale = draw->model.scale;

    for (u32 i = 0u; i < draw->vertex_count; ++i) {
        const BBR_Vertex3D *src = &draw->vertices[i];
        const f32 sx = src->x * scale;
        const f32 sy = src->y * scale;
        const f32 sz = src->z * scale;
        const f32 x_yaw = model_cy * sx + model_sy * sz;
        const f32 z_yaw = -model_sy * sx + model_cy * sz;
        const f32 y_pitch = model_cx * sy - model_sx * z_yaw;
        const f32 z_pitch = model_sx * sy + model_cx * z_yaw;
        BBR_ModelSpaceVertex *dst = &ctx->model_space_verts[i];
        dst->x = x_yaw;
        dst->y = y_pitch;
        dst->z = z_pitch;
        dst->color_rgba8 = src->color_rgba8;
    }

    ctx->model_space_src_vertices = draw->vertices;
    ctx->model_space_src_vertex_count = draw->vertex_count;
    ctx->model_space_scale = draw->model.scale;
    ctx->model_space_yaw = draw->model.yaw;
    ctx->model_space_pitch = draw->model.pitch;
    return true;
}

static void bbr_model_space_to_camera(const BBR_ModelSpaceVertex *src,
                                      f32 translation_x,
                                      f32 translation_y,
                                      f32 translation_z,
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
                                      BBR_CameraVertex *out) {
    const f32 world_x = src->x + translation_x;
    const f32 world_y = src->y + translation_y;
    const f32 world_z = src->z + translation_z;
    const f32 rel_x = world_x - cam_x;
    const f32 rel_y = world_y - cam_y;
    const f32 rel_z = world_z - cam_z;
    out->x = rel_x * right_x + rel_z * right_z;
    out->y = rel_x * up_x + rel_y * up_y + rel_z * up_z;
    out->z = rel_x * fwd_x + rel_y * fwd_y + rel_z * fwd_z;
    out->color_rgba8 = src->color_rgba8;
}

static bool bbr_screen_triangle_fully_outside(s32 min_x, s32 min_y, s32 max_x, s32 max_y, s32 clip_x0, s32 clip_y0, s32 clip_x1, s32 clip_y1) {
    return (max_x <= clip_x0 || max_y <= clip_y0 || min_x >= clip_x1 || min_y >= clip_y1);
}

static void bbr_screen_triangle_pixel_bounds(const BBR_VertexDecoded *v0,
                                             const BBR_VertexDecoded *v1,
                                             const BBR_VertexDecoded *v2,
                                             s32 *out_min_x,
                                             s32 *out_min_y,
                                             s32 *out_max_x,
                                             s32 *out_max_y,
                                             f32 *out_near_depth) {
    const f32 min_sx = fminf(v0->x, fminf(v1->x, v2->x));
    const f32 min_sy = fminf(v0->y, fminf(v1->y, v2->y));
    const f32 max_sx = fmaxf(v0->x, fmaxf(v1->x, v2->x));
    const f32 max_sy = fmaxf(v0->y, fmaxf(v1->y, v2->y));
    *out_min_x = (s32)floorf(min_sx);
    *out_min_y = (s32)floorf(min_sy);
    *out_max_x = (s32)ceilf(max_sx);
    *out_max_y = (s32)ceilf(max_sy);
    *out_near_depth = fminf(v0->z, fminf(v1->z, v2->z));
}

enum { BBR_HZB_AABB_MAX_TILES = 4 };

static void bbr_hzb_level_extent(s32 full_w, s32 full_h, u32 level, s32 *out_w, s32 *out_h) {
    s32 w = full_w;
    s32 h = full_h;
    for (u32 i = 0u; i < level; ++i) {
        w = (w + 1) / 2;
        h = (h + 1) / 2;
    }
    *out_w = w;
    *out_h = h;
}

static u32 bbr_hzb_pick_level(const BBR_HZB *hzb, s32 pixel_w, s32 pixel_h) {
    u32 level = 0u;
    while (level + 1u < hzb->level_count) {
        const s32 tiles_w = (pixel_w + (1 << (s32)level) - 1) >> (s32)level;
        const s32 tiles_h = (pixel_h + (1 << (s32)level) - 1) >> (s32)level;
        if (tiles_w <= BBR_HZB_AABB_MAX_TILES && tiles_h <= BBR_HZB_AABB_MAX_TILES) {
            break;
        }
        ++level;
    }
    return level;
}

/* Fast path: all on-screen vertices behind depth at their pixel (dense overlap). */
static bool bbr_hzb_vertices_occluded(const BBR_Context *ctx,
                                     const BBR_Vertex3D *v0,
                                     const BBR_Vertex3D *v1,
                                     const BBR_Vertex3D *v2) {
    if (!ctx->hzb.valid || ctx->hzb.max_depth == NULL || ctx->hzb.level_offsets == NULL) {
        return false;
    }
    const s32 width = ctx->hzb.width;
    const s32 height = ctx->hzb.height;
    if (width <= 0 || height <= 0) {
        return false;
    }

    const u32 base = ctx->hzb.level_offsets[0];
    const f32 *hzb = ctx->hzb.max_depth + base;
    const f32 eps = 1.0e-5f;
    const BBR_Vertex3D *verts[3] = {v0, v1, v2};

    for (u32 i = 0u; i < 3u; ++i) {
        const f32 sx = verts[i]->x;
        const f32 sy = verts[i]->y;
        if (sx < 0.0f || sy < 0.0f || sx >= (f32)width || sy >= (f32)height) {
            return false;
        }
        const s32 px = (s32)floorf(sx);
        const s32 py = (s32)floorf(sy);
        const f32 buffer_depth = hzb[(u32)py * (u32)width + (u32)px];
        if (verts[i]->z <= buffer_depth + eps) {
            return false;
        }
    }

    return true;
}

/* Returns true when the triangle's screen AABB is fully behind the HZB (LESS depth test). */
static bool bbr_hzb_aabb_occluded(const BBR_Context *ctx,
                                  s32 min_x,
                                  s32 min_y,
                                  s32 max_x,
                                  s32 max_y,
                                  f32 tri_near_depth) {
    if (!ctx->hzb.valid || ctx->hzb.max_depth == NULL || ctx->hzb.level_offsets == NULL) {
        return false;
    }
    const s32 width = ctx->hzb.width;
    const s32 height = ctx->hzb.height;
    if (width <= 0 || height <= 0 || max_x <= min_x || max_y <= min_y) {
        return false;
    }

    if (min_x < 0) {
        min_x = 0;
    }
    if (min_y < 0) {
        min_y = 0;
    }
    if (max_x > width) {
        max_x = width;
    }
    if (max_y > height) {
        max_y = height;
    }
    if (max_x <= min_x || max_y <= min_y) {
        return false;
    }

    const s32 pixel_w = max_x - min_x;
    const s32 pixel_h = max_y - min_y;
    const u32 level = bbr_hzb_pick_level(&ctx->hzb, pixel_w, pixel_h);
    s32 level_w = 0;
    s32 level_h = 0;
    bbr_hzb_level_extent(width, height, level, &level_w, &level_h);
    if (level_w <= 0 || level_h <= 0) {
        return false;
    }

    const u32 offset = ctx->hzb.level_offsets[level];
    const f32 *hzb = ctx->hzb.max_depth + offset;
    const s32 tx0 = min_x >> (s32)level;
    const s32 ty0 = min_y >> (s32)level;
    const s32 tx1 = (max_x - 1) >> (s32)level;
    const s32 ty1 = (max_y - 1) >> (s32)level;
    const f32 eps = 1.0e-5f;

    for (s32 ty = ty0; ty <= ty1; ++ty) {
        if (ty < 0 || ty >= level_h) {
            continue;
        }
        for (s32 tx = tx0; tx <= tx1; ++tx) {
            if (tx < 0 || tx >= level_w) {
                continue;
            }
            const f32 block_max_depth = hzb[(u32)ty * (u32)level_w + (u32)tx];
            if (tri_near_depth <= block_max_depth + eps) {
                return false;
            }
        }
    }

    return true;
}

static bool bbr_hzb_triangle_occluded(const BBR_Context *ctx,
                                      s32 min_x,
                                      s32 min_y,
                                      s32 max_x,
                                      s32 max_y,
                                      f32 tri_near_depth,
                                      const BBR_Vertex3D *v0,
                                      const BBR_Vertex3D *v1,
                                      const BBR_Vertex3D *v2) {
    if (bbr_hzb_vertices_occluded(ctx, v0, v1, v2)) {
        return true;
    }
    return bbr_hzb_aabb_occluded(ctx, min_x, min_y, max_x, max_y, tri_near_depth);
}

static bool bbr_is_supported_color_format(BBR_Format format) {
    return format == BBR_FORMAT_BGRA8_UNORM;
}

static bool bbr_is_supported_depth_format(BBR_Format format) {
    return format == BBR_FORMAT_D32F;
}

static bool bbr_validate_viewport(const BBR_Viewport *viewport) {
    if (viewport == NULL) {
        return false;
    }
    if (viewport->width <= 0.0f || viewport->height <= 0.0f) {
        return false;
    }
    if (viewport->min_depth > viewport->max_depth) {
        return false;
    }
    return true;
}

static bool bbr_validate_scissor(const BBR_ScissorRect *scissor) {
    if (scissor == NULL) {
        return false;
    }
    if (scissor->width < 0 || scissor->height < 0) {
        return false;
    }
    return true;
}

static bool bbr_validate_vertex_layout(const BBR_VertexLayout *layout) {
    if (layout == NULL) {
        return false;
    }
    if (layout->stride_bytes == 0u) {
        return false;
    }

    const s32 stride = (s32)layout->stride_bytes;
    const s32 required_bytes_f32x2 = 8;
    const s32 required_bytes_f32 = 4;
    const s32 required_bytes_u32 = 4;

    if (layout->position_xy_offset_bytes < 0) {
        return false;
    }
    if (layout->position_xy_offset_bytes > stride - required_bytes_f32x2) {
        return false;
    }
    if (layout->position_z_offset_bytes >= 0 && layout->position_z_offset_bytes > stride - required_bytes_f32) {
        return false;
    }
    if (layout->uv_offset_bytes >= 0 && layout->uv_offset_bytes > stride - required_bytes_f32x2) {
        return false;
    }
    if (layout->color_rgba8_offset_bytes >= 0 && layout->color_rgba8_offset_bytes > stride - required_bytes_u32) {
        return false;
    }
    return true;
}

static BBR_Result bbr_validate_color_target(const BBR_ColorTarget *color) {
    if (color == NULL || color->pixels == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (color->width <= 0 || color->height <= 0 || color->pitch_bytes <= 0) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (!bbr_is_supported_color_format(color->format)) {
        return BBR_ERROR_UNSUPPORTED;
    }
    if (color->pitch_bytes < (s32)sizeof(u32) * color->width) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    return BBR_OK;
}

static BBR_Result bbr_validate_depth_target(const BBR_DepthTarget *depth, s32 width, s32 height) {
    if (depth == NULL || depth->pixels == NULL) {
        return BBR_OK;
    }
    if (depth->width != width || depth->height != height) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (depth->pitch_bytes <= 0) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (!bbr_is_supported_depth_format(depth->format)) {
        return BBR_ERROR_UNSUPPORTED;
    }
    if (depth->pitch_bytes < (s32)sizeof(f32) * depth->width) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    return BBR_OK;
}

static BBR_Result bbr_validate_pipeline(const BBR_PipelineState *pipeline) {
    if (pipeline == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (pipeline->cull_mode < BBR_CULL_NONE || pipeline->cull_mode > BBR_CULL_BACK) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (pipeline->front_face < BBR_FRONT_FACE_CCW || pipeline->front_face > BBR_FRONT_FACE_CW) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (pipeline->blend_mode < BBR_BLEND_OFF || pipeline->blend_mode > BBR_BLEND_ALPHA_PREMULTIPLIED) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (pipeline->depth.compare_op < BBR_COMPARE_NEVER || pipeline->depth.compare_op > BBR_COMPARE_ALWAYS) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (pipeline->sampler.min_filter < BBR_FILTER_NEAREST || pipeline->sampler.min_filter > BBR_FILTER_LINEAR) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (pipeline->sampler.mag_filter < BBR_FILTER_NEAREST || pipeline->sampler.mag_filter > BBR_FILTER_LINEAR) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (pipeline->sampler.address_u < BBR_ADDRESS_CLAMP || pipeline->sampler.address_u > BBR_ADDRESS_WRAP) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (pipeline->sampler.address_v < BBR_ADDRESS_CLAMP || pipeline->sampler.address_v > BBR_ADDRESS_WRAP) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    return BBR_OK;
}

static BBR_PipelineState bbr_default_pipeline(void) {
    BBR_PipelineState pipeline;
    pipeline.cull_mode = BBR_CULL_NONE;
    pipeline.front_face = BBR_FRONT_FACE_CCW;
    pipeline.blend_mode = BBR_BLEND_OFF;
    pipeline.depth.test_enable = false;
    pipeline.depth.write_enable = false;
    pipeline.depth.compare_op = BBR_COMPARE_LESS;
    pipeline.sampler.min_filter = BBR_FILTER_NEAREST;
    pipeline.sampler.mag_filter = BBR_FILTER_NEAREST;
    pipeline.sampler.address_u = BBR_ADDRESS_CLAMP;
    pipeline.sampler.address_v = BBR_ADDRESS_CLAMP;
    pipeline.debug_triangle_colors = false;
    return pipeline;
}

static bool bbr_depth_compare(BBR_CompareOp op, f32 incoming, f32 current) {
    switch (op) {
        case BBR_COMPARE_NEVER: return false;
        case BBR_COMPARE_LESS: return incoming < current;
        case BBR_COMPARE_LESS_EQUAL: return incoming <= current;
        case BBR_COMPARE_EQUAL: return incoming == current;
        case BBR_COMPARE_GREATER_EQUAL: return incoming >= current;
        case BBR_COMPARE_GREATER: return incoming > current;
        case BBR_COMPARE_NOT_EQUAL: return incoming != current;
        case BBR_COMPARE_ALWAYS: return true;
        default: return false;
    }
}

static f32 bbr_read_f32_unaligned(const u8 *src) {
    f32 value = 0.0f;
    memcpy(&value, src, sizeof(value));
    return value;
}

static u32 bbr_read_u32_unaligned(const u8 *src) {
    u32 value = 0u;
    memcpy(&value, src, sizeof(value));
    return value;
}

static u32 bbr_rgba8_to_bgra8(u32 color_rgba8) {
    const u32 r = (color_rgba8 >> 24) & 0xffu;
    const u32 g = (color_rgba8 >> 16) & 0xffu;
    const u32 b = (color_rgba8 >> 8) & 0xffu;
    const u32 a = color_rgba8 & 0xffu;
    return (a << 24) | (r << 16) | (g << 8) | b;
}

static void bbr_sort3_u32(u32 *a, u32 *b, u32 *c) {
    if (*a > *b) {
        const u32 t = *a;
        *a = *b;
        *b = t;
    }
    if (*b > *c) {
        const u32 t = *b;
        *b = *c;
        *c = t;
    }
    if (*a > *b) {
        const u32 t = *a;
        *a = *b;
        *b = t;
    }
}

/* Stable per mesh triangle (vertex index triple), not draw submission order. */
static u32 bbr_debug_triangle_color_rgba8_from_indices(u32 i0, u32 i1, u32 i2) {
    u32 a = i0;
    u32 b = i1;
    u32 c = i2;
    bbr_sort3_u32(&a, &b, &c);
    u32 h = a * 747796405u + b * 2891336453u + c * 3832397531u;
    h ^= h >> 16;
    h *= 2246822519u;
    h ^= h >> 13;
    const u32 r = (h >> 16) & 0xffu;
    const u32 g = (h >> 8) & 0xffu;
    const u32 bchan = h & 0xffu;
    return 0xff000000u | (r << 24) | (g << 16) | (bchan << 8);
}

static u32 bbr_debug_triangle_color_bgra8_from_indices(u32 i0, u32 i1, u32 i2) {
    return bbr_rgba8_to_bgra8(bbr_debug_triangle_color_rgba8_from_indices(i0, i1, i2));
}

static BBR_VertexDecoded bbr_decode_vertex(const void *vertices, u32 index, const BBR_VertexLayout *layout) {
    const u8 *base = (const u8 *)vertices + (size_t)index * (size_t)layout->stride_bytes;
    BBR_VertexDecoded out;
    out.x = bbr_read_f32_unaligned(base + layout->position_xy_offset_bytes);
    out.y = bbr_read_f32_unaligned(base + layout->position_xy_offset_bytes + (s32)sizeof(f32));
    out.z = 0.0f;
    if (layout->position_z_offset_bytes >= 0) {
        out.z = bbr_read_f32_unaligned(base + layout->position_z_offset_bytes);
    }
    out.color_bgra8 = 0x00ffffffu;
    if (layout->color_rgba8_offset_bytes >= 0) {
        const u32 color_rgba8 = bbr_read_u32_unaligned(base + layout->color_rgba8_offset_bytes);
        const u32 r = (color_rgba8 >> 24) & 0xffu;
        const u32 g = (color_rgba8 >> 16) & 0xffu;
        const u32 b = (color_rgba8 >> 8) & 0xffu;
        const u32 a = color_rgba8 & 0xffu;
        out.color_bgra8 = (a << 24) | (r << 16) | (g << 8) | b;
    }
    return out;
}

static void bbr_unpack_color(u32 color_bgra8, f32 *out_b, f32 *out_g, f32 *out_r, f32 *out_a) {
    *out_b = (f32)(color_bgra8 & 0xffu);
    *out_g = (f32)((color_bgra8 >> 8) & 0xffu);
    *out_r = (f32)((color_bgra8 >> 16) & 0xffu);
    *out_a = (f32)((color_bgra8 >> 24) & 0xffu);
}

static u32 bbr_pack_color_clamped(f32 b, f32 g, f32 r, f32 a) {
    if (b < 0.0f) b = 0.0f;
    if (g < 0.0f) g = 0.0f;
    if (r < 0.0f) r = 0.0f;
    if (a < 0.0f) a = 0.0f;
    if (b > 255.0f) b = 255.0f;
    if (g > 255.0f) g = 255.0f;
    if (r > 255.0f) r = 255.0f;
    if (a > 255.0f) a = 255.0f;
    return ((u32)(a + 0.5f) << 24) | ((u32)(r + 0.5f) << 16) | ((u32)(g + 0.5f) << 8) | (u32)(b + 0.5f);
}

static void bbr_compute_effective_rect(const BBR_Context *ctx, s32 *out_x0, s32 *out_y0, s32 *out_x1, s32 *out_y1) {
    s32 x0 = (s32)floorf(ctx->viewport.x);
    s32 y0 = (s32)floorf(ctx->viewport.y);
    s32 x1 = (s32)ceilf(ctx->viewport.x + ctx->viewport.width);
    s32 y1 = (s32)ceilf(ctx->viewport.y + ctx->viewport.height);

    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > ctx->frame_target.color.width) x1 = ctx->frame_target.color.width;
    if (y1 > ctx->frame_target.color.height) y1 = ctx->frame_target.color.height;

    const s32 sx0 = ctx->scissor.x;
    const s32 sy0 = ctx->scissor.y;
    const s32 sx1 = ctx->scissor.x + ctx->scissor.width;
    const s32 sy1 = ctx->scissor.y + ctx->scissor.height;

    if (x0 < sx0) x0 = sx0;
    if (y0 < sy0) y0 = sy0;
    if (x1 > sx1) x1 = sx1;
    if (y1 > sy1) y1 = sy1;

    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > ctx->frame_target.color.width) x1 = ctx->frame_target.color.width;
    if (y1 > ctx->frame_target.color.height) y1 = ctx->frame_target.color.height;

    *out_x0 = x0;
    *out_y0 = y0;
    *out_x1 = x1;
    *out_y1 = y1;
}

static BBR_Result bbr_rasterize_triangle(BBR_Context *ctx,
                                         const BBR_VertexDecoded *v0,
                                         const BBR_VertexDecoded *v1,
                                         const BBR_VertexDecoded *v2) {
    const f32 area = (v1->x - v0->x) * (v2->y - v0->y) - (v1->y - v0->y) * (v2->x - v0->x);
    if (area == 0.0f) {
        return BBR_OK;
    }

    const bool is_front_ccw = area > 0.0f;
    const bool is_front = (ctx->pipeline.front_face == BBR_FRONT_FACE_CCW) ? is_front_ccw : !is_front_ccw;
    if (ctx->pipeline.cull_mode == BBR_CULL_FRONT && is_front) {
        return BBR_OK;
    }
    if (ctx->pipeline.cull_mode == BBR_CULL_BACK && !is_front) {
        return BBR_OK;
    }

    s32 clip_x0;
    s32 clip_y0;
    s32 clip_x1;
    s32 clip_y1;
    bbr_compute_effective_rect(ctx, &clip_x0, &clip_y0, &clip_x1, &clip_y1);
    if (clip_x0 >= clip_x1 || clip_y0 >= clip_y1) {
        return BBR_OK;
    }

    s32 min_x = (s32)floorf(fminf(v0->x, fminf(v1->x, v2->x)));
    s32 min_y = (s32)floorf(fminf(v0->y, fminf(v1->y, v2->y)));
    s32 max_x = (s32)ceilf(fmaxf(v0->x, fmaxf(v1->x, v2->x)));
    s32 max_y = (s32)ceilf(fmaxf(v0->y, fmaxf(v1->y, v2->y)));

    if (min_x < clip_x0) min_x = clip_x0;
    if (min_y < clip_y0) min_y = clip_y0;
    if (max_x > clip_x1) max_x = clip_x1;
    if (max_y > clip_y1) max_y = clip_y1;
    if (min_x >= max_x || min_y >= max_y) {
        return BBR_OK;
    }

    const f32 inv_area = 1.0f / area;

    f32 v0_b;
    f32 v0_g;
    f32 v0_r;
    f32 v0_a;
    f32 v1_b;
    f32 v1_g;
    f32 v1_r;
    f32 v1_a;
    f32 v2_b;
    f32 v2_g;
    f32 v2_r;
    f32 v2_a;
    bbr_unpack_color(v0->color_bgra8, &v0_b, &v0_g, &v0_r, &v0_a);
    bbr_unpack_color(v1->color_bgra8, &v1_b, &v1_g, &v1_r, &v1_a);
    bbr_unpack_color(v2->color_bgra8, &v2_b, &v2_g, &v2_r, &v2_a);

    for (s32 py = min_y; py < max_y; ++py) {
        u8 *color_row = ctx->frame_target.color.pixels + (size_t)py * (size_t)ctx->frame_target.color.pitch_bytes;
        u32 *color_pixels = (u32 *)color_row;

        f32 *depth_pixels = NULL;
        if (ctx->frame_target.depth.pixels != NULL) {
            u8 *depth_row = (u8 *)ctx->frame_target.depth.pixels + (size_t)py * (size_t)ctx->frame_target.depth.pitch_bytes;
            depth_pixels = (f32 *)depth_row;
        }

        for (s32 px = min_x; px < max_x; ++px) {
            const f32 sample_x = (f32)px + 0.5f;
            const f32 sample_y = (f32)py + 0.5f;

            const f32 w0 = ((v1->x - sample_x) * (v2->y - sample_y) - (v1->y - sample_y) * (v2->x - sample_x)) * inv_area;
            const f32 w1 = ((v2->x - sample_x) * (v0->y - sample_y) - (v2->y - sample_y) * (v0->x - sample_x)) * inv_area;
            const f32 w2 = 1.0f - w0 - w1;

            const f32 eps = 1.0e-6f;
            if (w0 < -eps || w1 < -eps || w2 < -eps) {
                continue;
            }

            const f32 depth_value =
                bbr_interpolate_fragment_depth(ctx, w0, w1, w2, v0->z, v1->z, v2->z);
            if (ctx->pipeline.depth.test_enable) {
                if (depth_pixels == NULL) {
                    return BBR_ERROR_INVALID_STATE;
                }
                const f32 current_depth = depth_pixels[px];
                if (!bbr_depth_compare(ctx->pipeline.depth.compare_op, depth_value, current_depth)) {
                    continue;
                }
                if (ctx->pipeline.depth.write_enable) {
                    depth_pixels[px] = depth_value;
                }
            }

            const f32 out_b = w0 * v0_b + w1 * v1_b + w2 * v2_b;
            const f32 out_g = w0 * v0_g + w1 * v1_g + w2 * v2_g;
            const f32 out_r = w0 * v0_r + w1 * v1_r + w2 * v2_r;
            const f32 out_a = w0 * v0_a + w1 * v1_a + w2 * v2_a;
            color_pixels[px] = bbr_pack_color_clamped(out_b, out_g, out_r, out_a);
        }
    }

    return BBR_OK;
}

BBR_Result bbr_create(BBR_Context **out_ctx, const BBR_CreateDesc *desc) {
    if (out_ctx == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    *out_ctx = NULL;
    if (desc == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    BBR_UNUSED(desc);

    BBR_Context *ctx = (BBR_Context *)calloc(1u, sizeof(BBR_Context));
    if (ctx == NULL) {
        return BBR_ERROR_OUT_OF_MEMORY;
    }

    ctx->pipeline = bbr_default_pipeline();
    *out_ctx = ctx;
    return BBR_OK;
}

void bbr_destroy(BBR_Context *ctx) {
    if (ctx == NULL) {
        return;
    }
    free(ctx->hzb.max_depth);
    free(ctx->hzb.level_offsets);
    free(ctx->model_space_verts);
    free(ctx);
}

BBR_Result bbr_get_caps(BBR_Caps *out_caps) {
    if (out_caps == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    memset(out_caps, 0, sizeof(*out_caps));
    out_caps->supports_bgra8_unorm = true;
    out_caps->supports_depth_d32f = true;
    out_caps->supports_blend_alpha = false;
    out_caps->supports_simd = false;
    out_caps->supports_multithreading = false;
    out_caps->max_texture_slots = BBR_MAX_TEXTURE_SLOTS;
    return BBR_OK;
}

BBR_Result bbr_get_frame_stats(BBR_Context *ctx, BBR_FrameStats *out_stats) {
    if (ctx == NULL || out_stats == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    *out_stats = ctx->stats;
    return BBR_OK;
}

BBR_Result bbr_begin_frame(BBR_Context *ctx, const BBR_FrameTarget *target) {
    if (ctx == NULL || target == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (ctx->frame_active) {
        return BBR_ERROR_INVALID_STATE;
    }

    BBR_Result result = bbr_validate_color_target(&target->color);
    if (result != BBR_OK) {
        return result;
    }
    result = bbr_validate_depth_target(&target->depth, target->color.width, target->color.height);
    if (result != BBR_OK) {
        return result;
    }

    ctx->frame_target = *target;
    ctx->viewport.x = 0.0f;
    ctx->viewport.y = 0.0f;
    ctx->viewport.width = (f32)target->color.width;
    ctx->viewport.height = (f32)target->color.height;
    ctx->viewport.min_depth = 0.0f;
    ctx->viewport.max_depth = 1.0f;
    ctx->scissor.x = 0;
    ctx->scissor.y = 0;
    ctx->scissor.width = target->color.width;
    ctx->scissor.height = target->color.height;
    ctx->frame_active = true;
    bbr_hzb_invalidate(ctx);
    ctx->model_space_src_vertices = NULL;
    ctx->model_space_src_vertex_count = 0u;
    memset(&ctx->stats, 0, sizeof(ctx->stats));
    return BBR_OK;
}

void bbr_end_frame(BBR_Context *ctx) {
    if (ctx == NULL) {
        return;
    }
    ctx->frame_active = false;
}

BBR_Result bbr_set_viewport(BBR_Context *ctx, const BBR_Viewport *viewport) {
    if (ctx == NULL || !ctx->frame_active) {
        return BBR_ERROR_INVALID_STATE;
    }
    if (!bbr_validate_viewport(viewport)) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    ctx->viewport = *viewport;
    return BBR_OK;
}

BBR_Result bbr_set_scissor(BBR_Context *ctx, const BBR_ScissorRect *scissor) {
    if (ctx == NULL || !ctx->frame_active) {
        return BBR_ERROR_INVALID_STATE;
    }
    if (!bbr_validate_scissor(scissor)) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    ctx->scissor = *scissor;
    return BBR_OK;
}

BBR_Result bbr_set_pipeline(BBR_Context *ctx, const BBR_PipelineState *pipeline) {
    if (ctx == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    BBR_Result result = bbr_validate_pipeline(pipeline);
    if (result != BBR_OK) {
        return result;
    }
    ctx->pipeline = *pipeline;
    return BBR_OK;
}

BBR_Result bbr_set_texture(BBR_Context *ctx, u32 slot, const BBR_Texture2D *texture) {
    if (ctx == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (slot >= BBR_MAX_TEXTURE_SLOTS) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (texture != NULL) {
        if (texture->pixels == NULL || texture->width <= 0 || texture->height <= 0 || texture->pitch_bytes <= 0) {
            return BBR_ERROR_INVALID_ARGUMENT;
        }
    }
    ctx->textures[slot] = texture;
    return BBR_OK;
}

BBR_Result bbr_clear_color(BBR_Context *ctx, u32 color_bgra8) {
    if (ctx == NULL || !ctx->frame_active) {
        return BBR_ERROR_INVALID_STATE;
    }

    for (s32 y = 0; y < ctx->frame_target.color.height; ++y) {
        u8 *row = ctx->frame_target.color.pixels + (size_t)y * (size_t)ctx->frame_target.color.pitch_bytes;
        u32 *pixels = (u32 *)row;
        for (s32 x = 0; x < ctx->frame_target.color.width; ++x) {
            pixels[x] = color_bgra8;
        }
    }
    return BBR_OK;
}

BBR_Result bbr_clear_depth(BBR_Context *ctx, f32 depth_value) {
    if (ctx == NULL || !ctx->frame_active) {
        return BBR_ERROR_INVALID_STATE;
    }
    if (ctx->frame_target.depth.pixels == NULL) {
        return BBR_ERROR_INVALID_STATE;
    }
    if (!bbr_is_supported_depth_format(ctx->frame_target.depth.format)) {
        return BBR_ERROR_UNSUPPORTED;
    }

    for (s32 y = 0; y < ctx->frame_target.depth.height; ++y) {
        u8 *row = (u8 *)ctx->frame_target.depth.pixels + (size_t)y * (size_t)ctx->frame_target.depth.pitch_bytes;
        f32 *pixels = (f32 *)row;
        for (s32 x = 0; x < ctx->frame_target.depth.width; ++x) {
            pixels[x] = depth_value;
        }
    }
    bbr_hzb_invalidate(ctx);
    return BBR_OK;
}

BBR_Result bbr_draw_triangles(BBR_Context *ctx, const BBR_DrawTrianglesDesc *draw) {
    if (ctx == NULL || draw == NULL || draw->vertices == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (!ctx->frame_active) {
        return BBR_ERROR_INVALID_STATE;
    }
    if ((draw->vertex_count % 3u) != 0u) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (!bbr_validate_vertex_layout(&draw->vertex_layout)) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (ctx->pipeline.depth.test_enable && ctx->frame_target.depth.pixels == NULL) {
        return BBR_ERROR_INVALID_STATE;
    }

    for (u32 i = 0; i < draw->vertex_count; i += 3u) {
        BBR_VertexDecoded v0 = bbr_decode_vertex(draw->vertices, i + 0u, &draw->vertex_layout);
        BBR_VertexDecoded v1 = bbr_decode_vertex(draw->vertices, i + 1u, &draw->vertex_layout);
        BBR_VertexDecoded v2 = bbr_decode_vertex(draw->vertices, i + 2u, &draw->vertex_layout);
        if (ctx->pipeline.debug_triangle_colors) {
            const u32 c = bbr_debug_triangle_color_bgra8_from_indices(i, i + 1u, i + 2u);
            v0.color_bgra8 = c;
            v1.color_bgra8 = c;
            v2.color_bgra8 = c;
        }
        BBR_Result result = bbr_rasterize_triangle(ctx, &v0, &v1, &v2);
        if (result != BBR_OK) {
            return result;
        }
    }

    bbr_hzb_after_draw_depth_writes(ctx,
                                    ctx->pipeline.depth.test_enable &&
                                        ctx->pipeline.depth.write_enable &&
                                        ctx->pipeline.depth.compare_op == BBR_COMPARE_LESS &&
                                        ctx->frame_target.depth.pixels != NULL &&
                                        ctx->frame_target.depth.format == BBR_FORMAT_D32F,
                                    true);
    return BBR_OK;
}

BBR_Result bbr_draw_indexed(BBR_Context *ctx, const BBR_DrawIndexedDesc *draw) {
    if (ctx == NULL || draw == NULL || draw->vertices == NULL || draw->indices == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (!ctx->frame_active) {
        return BBR_ERROR_INVALID_STATE;
    }
    if ((draw->index_count % 3u) != 0u) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (!bbr_validate_vertex_layout(&draw->vertex_layout)) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (ctx->pipeline.depth.test_enable && ctx->frame_target.depth.pixels == NULL) {
        return BBR_ERROR_INVALID_STATE;
    }

    for (u32 i = 0; i < draw->index_count; i += 3u) {
        ++ctx->stats.triangles_input;
        u32 i0 = 0u;
        u32 i1 = 0u;
        u32 i2 = 0u;
        if (draw->index_type == BBR_INDEX_U16) {
            const u16 *indices = (const u16 *)draw->indices;
            i0 = (u32)indices[i + 0u];
            i1 = (u32)indices[i + 1u];
            i2 = (u32)indices[i + 2u];
        } else if (draw->index_type == BBR_INDEX_U32) {
            const u32 *indices = (const u32 *)draw->indices;
            i0 = indices[i + 0u];
            i1 = indices[i + 1u];
            i2 = indices[i + 2u];
        } else {
            return BBR_ERROR_INVALID_ARGUMENT;
        }

        if (i0 >= draw->vertex_count || i1 >= draw->vertex_count || i2 >= draw->vertex_count) {
            return BBR_ERROR_INVALID_ARGUMENT;
        }

        BBR_VertexDecoded v0 = bbr_decode_vertex(draw->vertices, i0, &draw->vertex_layout);
        BBR_VertexDecoded v1 = bbr_decode_vertex(draw->vertices, i1, &draw->vertex_layout);
        BBR_VertexDecoded v2 = bbr_decode_vertex(draw->vertices, i2, &draw->vertex_layout);
        if (ctx->pipeline.debug_triangle_colors) {
            const u32 c = bbr_debug_triangle_color_bgra8_from_indices(i0, i1, i2);
            v0.color_bgra8 = c;
            v1.color_bgra8 = c;
            v2.color_bgra8 = c;
        }
        BBR_Result result = bbr_rasterize_triangle(ctx, &v0, &v1, &v2);
        if (result != BBR_OK) {
            return result;
        }
    }

    bbr_hzb_after_draw_depth_writes(ctx,
                                    ctx->pipeline.depth.test_enable &&
                                        ctx->pipeline.depth.write_enable &&
                                        ctx->pipeline.depth.compare_op == BBR_COMPARE_LESS &&
                                        ctx->frame_target.depth.pixels != NULL &&
                                        ctx->frame_target.depth.format == BBR_FORMAT_D32F,
                                    true);
    return BBR_OK;
}

BBR_Result bbr_draw_mesh_3d(BBR_Context *ctx, const BBR_DrawMesh3DDesc *draw) {
    if (ctx == NULL || draw == NULL || draw->vertices == NULL || draw->indices == NULL) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (!ctx->frame_active) {
        return BBR_ERROR_INVALID_STATE;
    }
    if (draw->vertex_count == 0u || (draw->index_count % 3u) != 0u) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (draw->target_width <= 0 || draw->target_height <= 0) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (draw->camera.near_plane <= 0.0f || draw->camera.far_plane <= draw->camera.near_plane) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (draw->camera.focal_length <= 0.0f) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }
    if (draw->model.scale == 0.0f) {
        return BBR_ERROR_INVALID_ARGUMENT;
    }

    const f32 half_w = (f32)draw->target_width * 0.5f;
    const f32 half_h = (f32)draw->target_height * 0.5f;
    const f32 near_plane = draw->camera.near_plane;
    const f32 far_plane = draw->camera.far_plane;
    const BBR_FrustumCullParams frustum = {
        .near_plane = near_plane,
        .far_plane = far_plane,
        .tan_half_x = half_w / draw->camera.focal_length,
        .tan_half_y = half_h / draw->camera.focal_length,
    };
    const f32 cam_cy = cosf(draw->camera.yaw);
    const f32 cam_sy = sinf(draw->camera.yaw);
    const f32 cam_cp = cosf(draw->camera.pitch);
    const f32 cam_sp = sinf(draw->camera.pitch);
    const f32 fwd_x = cam_sy * cam_cp;
    const f32 fwd_y = cam_sp;
    const f32 fwd_z = cam_cy * cam_cp;
    const f32 right_x = cam_cy;
    const f32 right_z = -cam_sy;
    const f32 up_x = -cam_sp * cam_sy;
    const f32 up_y = cam_cp;
    const f32 up_z = -cam_sp * cam_cy;
    const bool can_use_occlusion =
        ctx->pipeline.depth.test_enable &&
        ctx->pipeline.depth.write_enable &&
        ctx->pipeline.depth.compare_op == BBR_COMPARE_LESS &&
        ctx->frame_target.depth.pixels != NULL &&
        ctx->frame_target.depth.format == BBR_FORMAT_D32F;

    if (!bbr_build_model_space_cache(ctx, draw)) {
        return BBR_ERROR_OUT_OF_MEMORY;
    }

    ctx->mesh_perspective_depth = true;
    ctx->mesh_depth_near = near_plane;
    ctx->mesh_depth_far = far_plane;

#if BBR_ENABLE_STAGE_TIMING
    f64 stage_transform_cull_ms = 0.0;
    f64 stage_near_clip_project_ms = 0.0;
    f64 stage_hzb_build_ms = 0.0;
    f64 stage_hzb_test_ms = 0.0;
    f64 stage_raster_ms = 0.0;
    if (can_use_occlusion && !ctx->hzb.valid) {
        const f64 hzb_build_begin = helpers_time_now_seconds();
        if (!bbr_hzb_ensure_for_occlusion(ctx, can_use_occlusion)) {
            return BBR_ERROR_OUT_OF_MEMORY;
        }
        bbr_stage_time_add_ms(&stage_hzb_build_ms, helpers_time_now_seconds() - hzb_build_begin);
    } else
#endif
    if (!bbr_hzb_ensure_for_occlusion(ctx, can_use_occlusion)) {
        return BBR_ERROR_OUT_OF_MEMORY;
    }

    const BBR_ModelSpaceVertex *const model_verts = ctx->model_space_verts;
    const f32 translation_x = draw->model.translation_x;
    const f32 translation_y = draw->model.translation_y;
    const f32 translation_z = draw->model.translation_z;
    const f32 cam_x = draw->camera.x;
    const f32 cam_y = draw->camera.y;
    const f32 cam_z = draw->camera.z;
    bool wrote_depth = false;
    s32 clip_x0 = 0;
    s32 clip_y0 = 0;
    s32 clip_x1 = draw->target_width;
    s32 clip_y1 = draw->target_height;
    bbr_compute_effective_rect(ctx, &clip_x0, &clip_y0, &clip_x1, &clip_y1);

    for (u32 i = 0; i < draw->index_count; i += 3u) {
#if BBR_ENABLE_STAGE_TIMING
        const u32 triangle_index = i / 3u;
        const bool sample_stage_time = bbr_stage_time_should_sample(triangle_index);
        f64 transform_begin = 0.0;
        if (sample_stage_time) {
            transform_begin = helpers_time_now_seconds();
        }
#endif
        ++ctx->stats.triangles_input;
        u32 i0 = 0u;
        u32 i1 = 0u;
        u32 i2 = 0u;
        if (draw->index_type == BBR_INDEX_U16) {
            const u16 *indices = (const u16 *)draw->indices;
            i0 = (u32)indices[i + 0u];
            i1 = (u32)indices[i + 1u];
            i2 = (u32)indices[i + 2u];
        } else if (draw->index_type == BBR_INDEX_U32) {
            const u32 *indices = (const u32 *)draw->indices;
            i0 = indices[i + 0u];
            i1 = indices[i + 1u];
            i2 = indices[i + 2u];
        } else {
            return BBR_ERROR_INVALID_ARGUMENT;
        }
        if (i0 >= draw->vertex_count || i1 >= draw->vertex_count || i2 >= draw->vertex_count) {
            return BBR_ERROR_INVALID_ARGUMENT;
        }

        BBR_CameraVertex tri_camera[3];
        bbr_model_space_to_camera(&model_verts[i0],
                                  translation_x,
                                  translation_y,
                                  translation_z,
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
                                  &tri_camera[0]);
        bbr_model_space_to_camera(&model_verts[i1],
                                  translation_x,
                                  translation_y,
                                  translation_z,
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
                                  &tri_camera[1]);
        bbr_model_space_to_camera(&model_verts[i2],
                                  translation_x,
                                  translation_y,
                                  translation_z,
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
                                  &tri_camera[2]);

        if (bbr_triangle_trivially_culled_camera(tri_camera, &frustum)) {
#if BBR_ENABLE_STAGE_TIMING
            if (sample_stage_time) {
                bbr_stage_time_add_sampled(&stage_transform_cull_ms, helpers_time_now_seconds() - transform_begin);
            }
#endif
            ++ctx->stats.triangles_frustum_culled;
            continue;
        }
#if BBR_ENABLE_STAGE_TIMING
        if (sample_stage_time) {
            bbr_stage_time_add_sampled(&stage_transform_cull_ms, helpers_time_now_seconds() - transform_begin);
        }
#endif

        BBR_CameraVertex clipped_poly[4];
        u32 clipped_count = 3u;
#if BBR_ENABLE_STAGE_TIMING
        f64 near_clip_begin = 0.0;
        if (sample_stage_time) {
            near_clip_begin = helpers_time_now_seconds();
        }
#endif
        bool need_near_clip = (tri_camera[0].z < near_plane || tri_camera[1].z < near_plane || tri_camera[2].z < near_plane);
        if (need_near_clip) {
            clipped_count = bbr_clip_triangle_near_plane(tri_camera, near_plane, clipped_poly);
            if (clipped_count < 3u) {
#if BBR_ENABLE_STAGE_TIMING
                if (sample_stage_time) {
                    bbr_stage_time_add_sampled(&stage_near_clip_project_ms, helpers_time_now_seconds() - near_clip_begin);
                }
#endif
                ++ctx->stats.triangles_frustum_culled;
                continue;
            }
        } else {
            memcpy(clipped_poly, tri_camera, 3u * sizeof(BBR_CameraVertex));
        }
        if (ctx->pipeline.debug_triangle_colors) {
            const u32 tri_color = bbr_debug_triangle_color_rgba8_from_indices(i0, i1, i2);
            for (u32 clip_i = 0u; clip_i < clipped_count; ++clip_i) {
                clipped_poly[clip_i].color_rgba8 = tri_color;
            }
        }
#if BBR_ENABLE_STAGE_TIMING
        if (sample_stage_time) {
            bbr_stage_time_add_sampled(&stage_near_clip_project_ms, helpers_time_now_seconds() - near_clip_begin);
        }
#endif

        for (u32 tri_i = 1u; tri_i + 1u < clipped_count; ++tri_i) {
#if BBR_ENABLE_STAGE_TIMING
            f64 project_begin = 0.0;
            if (sample_stage_time) {
                project_begin = helpers_time_now_seconds();
            }
#endif
            const BBR_CameraVertex tri_work[3] = {
                clipped_poly[0],
                clipped_poly[tri_i],
                clipped_poly[tri_i + 1u]
            };
            BBR_VertexDecoded tri_screen[3];
            BBR_Vertex3D tri_depth[3];
            for (u32 vi = 0; vi < 3u; ++vi) {
                const BBR_CameraVertex *cv = &tri_work[vi];
                const f32 inv_z = 1.0f / cv->z;
                tri_screen[vi].x = half_w + cv->x * inv_z * draw->camera.focal_length;
                tri_screen[vi].y = half_h - cv->y * inv_z * draw->camera.focal_length;
                tri_screen[vi].z = cv->z;
                tri_screen[vi].color_bgra8 = bbr_rgba8_to_bgra8(cv->color_rgba8);
                tri_depth[vi].x = tri_screen[vi].x;
                tri_depth[vi].y = tri_screen[vi].y;
                tri_depth[vi].z = bbr_linearize_camera_depth(cv->z, near_plane, far_plane);
                tri_depth[vi].color_rgba8 = cv->color_rgba8;
            }
#if BBR_ENABLE_STAGE_TIMING
            if (sample_stage_time) {
                bbr_stage_time_add_sampled(&stage_near_clip_project_ms, helpers_time_now_seconds() - project_begin);
            }
#endif

            s32 screen_min_x = 0;
            s32 screen_min_y = 0;
            s32 screen_max_x = 0;
            s32 screen_max_y = 0;
            f32 screen_near_depth = 0.0f;
            bbr_screen_triangle_pixel_bounds(&tri_screen[0],
                                             &tri_screen[1],
                                             &tri_screen[2],
                                             &screen_min_x,
                                             &screen_min_y,
                                             &screen_max_x,
                                             &screen_max_y,
                                             &screen_near_depth);
            screen_near_depth = fminf(tri_depth[0].z, fminf(tri_depth[1].z, tri_depth[2].z));
            if (bbr_screen_triangle_fully_outside(screen_min_x,
                                                  screen_min_y,
                                                  screen_max_x,
                                                  screen_max_y,
                                                  clip_x0,
                                                  clip_y0,
                                                  clip_x1,
                                                  clip_y1)) {
                ++ctx->stats.triangles_screen_culled;
                continue;
            }

            if (can_use_occlusion) {
                ++ctx->stats.triangles_hzb_tested;
#if BBR_ENABLE_STAGE_TIMING
                f64 hzb_test_begin = 0.0;
                if (sample_stage_time) {
                    hzb_test_begin = helpers_time_now_seconds();
                }
#endif
                if (bbr_hzb_triangle_occluded(ctx,
                                                screen_min_x,
                                                screen_min_y,
                                                screen_max_x,
                                                screen_max_y,
                                                screen_near_depth,
                                                &tri_depth[0],
                                                &tri_depth[1],
                                                &tri_depth[2])) {
#if BBR_ENABLE_STAGE_TIMING
                    if (sample_stage_time) {
                        bbr_stage_time_add_sampled(&stage_hzb_test_ms, helpers_time_now_seconds() - hzb_test_begin);
                    }
#endif
                    ++ctx->stats.triangles_hzb_predicted_occluded;
                    ++ctx->stats.triangles_exact_occluded;
                    continue;
                }
#if BBR_ENABLE_STAGE_TIMING
                if (sample_stage_time) {
                    bbr_stage_time_add_sampled(&stage_hzb_test_ms, helpers_time_now_seconds() - hzb_test_begin);
                }
#endif
            }

            ++ctx->stats.triangles_submitted;
            wrote_depth = true;
#if BBR_ENABLE_STAGE_TIMING
            f64 raster_begin = 0.0;
            if (sample_stage_time) {
                raster_begin = helpers_time_now_seconds();
            }
#endif
            const BBR_Result tri_result = bbr_rasterize_triangle(ctx, &tri_screen[0], &tri_screen[1], &tri_screen[2]);
#if BBR_ENABLE_STAGE_TIMING
            if (sample_stage_time) {
                bbr_stage_time_add_sampled(&stage_raster_ms, helpers_time_now_seconds() - raster_begin);
            }
#endif
            if (tri_result != BBR_OK) {
                return tri_result;
            }
        }
    }
#if BBR_ENABLE_STAGE_TIMING
    ctx->stats.stage_transform_cull_ms += stage_transform_cull_ms;
    ctx->stats.stage_near_clip_project_ms += stage_near_clip_project_ms;
    ctx->stats.stage_hzb_build_ms += stage_hzb_build_ms;
    ctx->stats.stage_hzb_test_ms += stage_hzb_test_ms;
    ctx->stats.stage_raster_ms += stage_raster_ms;
#endif
    bbr_hzb_after_draw_depth_writes(ctx, can_use_occlusion, wrote_depth);
    ctx->mesh_perspective_depth = false;
    return BBR_OK;
}
