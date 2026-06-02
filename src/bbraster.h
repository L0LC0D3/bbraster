#ifndef BBR_BBRASTER_H
#define BBR_BBRASTER_H

#include "common.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* Set to 1 to enable additional runtime validation in implementation units. */
#ifndef BBR_ENABLE_VALIDATION
#define BBR_ENABLE_VALIDATION 0
#endif

/* Per-triangle stage timers are sampled; keep off in normal runs (QPC per tri is very costly). */
#ifndef BBR_ENABLE_STAGE_TIMING
#define BBR_ENABLE_STAGE_TIMING  1
#endif

#define BBR_MAX_TEXTURE_SLOTS 8u

typedef enum BBR_Result {
    BBR_OK = 0,
    BBR_ERROR_INVALID_ARGUMENT,
    BBR_ERROR_UNSUPPORTED,
    BBR_ERROR_OUT_OF_MEMORY,
    BBR_ERROR_INVALID_STATE,
    BBR_ERROR_NOT_IMPLEMENTED,
} BBR_Result;

typedef enum BBR_Format {
    BBR_FORMAT_UNKNOWN = 0,
    BBR_FORMAT_BGRA8_UNORM,
    BBR_FORMAT_RGBA8_UNORM,
    BBR_FORMAT_R8_UNORM,
    BBR_FORMAT_D32F,
    BBR_FORMAT_D24S8,
} BBR_Format;

typedef enum BBR_CompareOp {
    BBR_COMPARE_NEVER = 0,
    BBR_COMPARE_LESS,
    BBR_COMPARE_LESS_EQUAL,
    BBR_COMPARE_EQUAL,
    BBR_COMPARE_GREATER_EQUAL,
    BBR_COMPARE_GREATER,
    BBR_COMPARE_NOT_EQUAL,
    BBR_COMPARE_ALWAYS,
} BBR_CompareOp;

typedef enum BBR_CullMode {
    BBR_CULL_NONE = 0,
    BBR_CULL_FRONT,
    BBR_CULL_BACK,
} BBR_CullMode;

typedef enum BBR_FrontFace {
    BBR_FRONT_FACE_CCW = 0,
    BBR_FRONT_FACE_CW,
} BBR_FrontFace;

typedef enum BBR_BlendMode {
    BBR_BLEND_OFF = 0,
    BBR_BLEND_ALPHA_STRAIGHT,
    BBR_BLEND_ALPHA_PREMULTIPLIED,
} BBR_BlendMode;

typedef enum BBR_FilterMode {
    BBR_FILTER_NEAREST = 0,
    BBR_FILTER_LINEAR,
} BBR_FilterMode;

typedef enum BBR_AddressMode {
    BBR_ADDRESS_CLAMP = 0,
    BBR_ADDRESS_WRAP,
} BBR_AddressMode;

typedef enum BBR_IndexType {
    BBR_INDEX_U16 = 0,
    BBR_INDEX_U32,
} BBR_IndexType;

typedef struct BBR_CreateDesc {
    u32 worker_count;
    u32 flags;
} BBR_CreateDesc;

typedef struct BBR_Texture2D {
    /*
     * Non-owning pixel view.
     * Memory must stay valid and unchanged for the full duration of draws that sample it.
     */
    const u8 *pixels;
    s32 width;
    s32 height;
    s32 pitch_bytes;
    BBR_Format format;
} BBR_Texture2D;

typedef struct BBR_ColorTarget {
    /*
     * Non-owning color target.
     * For window backbuffers use width/height/pitch from WindowBackbuffer directly.
     */
    u8 *pixels;
    s32 width;
    s32 height;
    s32 pitch_bytes;
    BBR_Format format;
} BBR_ColorTarget;

typedef struct BBR_DepthTarget {
    /* Non-owning depth target; may be NULL to disable depth test/write. */
    void *pixels;
    s32 width;
    s32 height;
    s32 pitch_bytes;
    BBR_Format format;
} BBR_DepthTarget;

typedef struct BBR_Viewport {
    f32 x;
    f32 y;
    f32 width;
    f32 height;
    f32 min_depth;
    f32 max_depth;
} BBR_Viewport;

typedef struct BBR_ScissorRect {
    s32 x;
    s32 y;
    s32 width;
    s32 height;
} BBR_ScissorRect;

typedef struct BBR_DepthState {
    bool test_enable;
    bool write_enable;
    BBR_CompareOp compare_op;
} BBR_DepthState;

typedef struct BBR_SamplerState {
    BBR_FilterMode min_filter;
    BBR_FilterMode mag_filter;
    BBR_AddressMode address_u;
    BBR_AddressMode address_v;
} BBR_SamplerState;

typedef struct BBR_PipelineState {
    BBR_CullMode cull_mode;
    BBR_FrontFace front_face;
    BBR_BlendMode blend_mode;
    BBR_DepthState depth;
    BBR_SamplerState sampler;
    /* Flat random color per triangle (toggle with KEY_0 in demo). */
    bool debug_triangle_colors;
} BBR_PipelineState;

typedef struct BBR_VertexLayout {
    u32 stride_bytes;
    /* Set optional offsets to -1 when the corresponding attribute is absent. */
    s32 position_xy_offset_bytes;
    s32 position_z_offset_bytes;
    s32 uv_offset_bytes;
    s32 color_rgba8_offset_bytes;
} BBR_VertexLayout;

typedef struct BBR_FrameTarget {
    BBR_ColorTarget color;
    BBR_DepthTarget depth;
} BBR_FrameTarget;

typedef struct BBR_DrawTrianglesDesc {
    const void *vertices;
    u32 vertex_count;
    BBR_VertexLayout vertex_layout;
} BBR_DrawTrianglesDesc;

typedef struct BBR_DrawIndexedDesc {
    const void *vertices;
    u32 vertex_count;
    BBR_VertexLayout vertex_layout;
    const void *indices;
    u32 index_count;
    BBR_IndexType index_type;
} BBR_DrawIndexedDesc;

typedef struct BBR_Vertex3D {
    f32 x;
    f32 y;
    f32 z;
    u32 color_rgba8;
} BBR_Vertex3D;

typedef struct BBR_Camera3D {
    f32 x;
    f32 y;
    f32 z;
    f32 yaw;
    f32 pitch;
    f32 near_plane;
    f32 far_plane;
    f32 focal_length;
} BBR_Camera3D;

typedef struct BBR_ModelTransform3D {
    f32 translation_x;
    f32 translation_y;
    f32 translation_z;
    f32 scale;
    f32 yaw;
    f32 pitch;
} BBR_ModelTransform3D;

typedef struct BBR_DrawMesh3DDesc {
    const BBR_Vertex3D *vertices;
    u32 vertex_count;
    const void *indices;
    u32 index_count;
    BBR_IndexType index_type;
    BBR_Camera3D camera;
    BBR_ModelTransform3D model;
    s32 target_width;
    s32 target_height;
} BBR_DrawMesh3DDesc;

typedef struct BBR_Caps {
    bool supports_bgra8_unorm;
    bool supports_depth_d32f;
    bool supports_blend_alpha;
    bool supports_simd;
    bool supports_multithreading;
    u32 max_texture_slots;
} BBR_Caps;

typedef struct BBR_FrameStats {
    u64 triangles_input;
    u64 triangles_frustum_culled;
    u64 triangles_screen_culled;
    u64 triangles_hzb_tested;
    u64 triangles_hzb_predicted_occluded;
    u64 triangles_exact_occluded;
    u64 triangles_submitted;
    f64 stage_transform_cull_ms;
    f64 stage_near_clip_project_ms;
    f64 stage_hzb_build_ms;
    f64 stage_hzb_test_ms;
    f64 stage_raster_ms;
} BBR_FrameStats;

typedef struct BBR_Context BBR_Context;

BBR_Result bbr_create(BBR_Context **out_ctx, const BBR_CreateDesc *desc);
void bbr_destroy(BBR_Context *ctx);

BBR_Result bbr_get_caps(BBR_Caps *out_caps);
BBR_Result bbr_get_frame_stats(BBR_Context *ctx, BBR_FrameStats *out_stats);

/* Current implementation target format for swapchain/backbuffer is BGRA8_UNORM. */
BBR_Result bbr_begin_frame(BBR_Context *ctx, const BBR_FrameTarget *target);
void bbr_end_frame(BBR_Context *ctx);

/* Viewport/scissor are in pixel space with origin at top-left. */
BBR_Result bbr_set_viewport(BBR_Context *ctx, const BBR_Viewport *viewport);
BBR_Result bbr_set_scissor(BBR_Context *ctx, const BBR_ScissorRect *scissor);

BBR_Result bbr_set_pipeline(BBR_Context *ctx, const BBR_PipelineState *pipeline);
BBR_Result bbr_set_texture(BBR_Context *ctx, u32 slot, const BBR_Texture2D *texture);

BBR_Result bbr_clear_color(BBR_Context *ctx, u32 color_bgra8);
BBR_Result bbr_clear_depth(BBR_Context *ctx, f32 depth_value);

/* UVs are normalized [0..1] and sampled according to the currently bound sampler state. */
BBR_Result bbr_draw_triangles(BBR_Context *ctx, const BBR_DrawTrianglesDesc *draw);
BBR_Result bbr_draw_indexed(BBR_Context *ctx, const BBR_DrawIndexedDesc *draw);
/*
 * Draw indexed 3D mesh with model transform, camera transform, near clipping,
 * perspective projection, and depth normalization.
 */
BBR_Result bbr_draw_mesh_3d(BBR_Context *ctx, const BBR_DrawMesh3DDesc *draw);

#if defined(__cplusplus)
}
#endif

#endif
