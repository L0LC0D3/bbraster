#include "bbr_hiz.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define BBR_HIZ_DEPTH_EPSILON 1.0e-5f

/* Forward-Z (LESS test, clear=1.0): store farthest visible depth per tile. */

typedef struct BBR_HiZMipLevel {
    s32 width;
    s32 height;
    u32 offset;
} BBR_HiZMipLevel;

struct BBR_HiZ {
    s32 full_width;
    s32 full_height;
    s32 hiz_width;
    s32 hiz_height;
    s32 mip_count;
    BBR_HiZMipLevel *mips;
    f32 *levels;
    u32 levels_float_count;
};

static u32 bbr_hiz_mip_storage_count(s32 width, s32 height) {
    u32 total = 0u;
    while (width > 0 && height > 0) {
        total += (u32)(width * height);
        if (width == 1 && height == 1) {
            break;
        }
        width = (width + 1) / 2;
        height = (height + 1) / 2;
    }
    return total;
}

static s32 bbr_hiz_mip_count_for_size(s32 width, s32 height) {
    s32 count = 0;
    while (width > 0 && height > 0) {
        ++count;
        if (width == 1 && height == 1) {
            break;
        }
        width = (width + 1) / 2;
        height = (height + 1) / 2;
    }
    return count;
}

static f32 bbr_hiz_sample_max_rect(const BBR_HiZ *hiz, s32 mip, s32 min_x, s32 min_y, s32 max_x, s32 max_y) {
    const BBR_HiZMipLevel *level = &hiz->mips[mip];
    if (min_x < 0) {
        min_x = 0;
    }
    if (min_y < 0) {
        min_y = 0;
    }
    if (max_x > level->width) {
        max_x = level->width;
    }
    if (max_y > level->height) {
        max_y = level->height;
    }
    if (min_x >= max_x || min_y >= max_y) {
        return 1.0f;
    }

    f32 max_depth = 0.0f;
    const f32 *base = hiz->levels + level->offset;
    for (s32 y = min_y; y < max_y; ++y) {
        const f32 *row = base + (size_t)y * (size_t)level->width;
        for (s32 x = min_x; x < max_x; ++x) {
            const f32 depth = row[x];
            if (depth > max_depth) {
                max_depth = depth;
            }
        }
    }
    return max_depth;
}

static void bbr_hiz_build_mip_level(const f32 *src,
                                    s32 src_w,
                                    s32 src_h,
                                    f32 *dst,
                                    s32 dst_w,
                                    s32 dst_h) {
    for (s32 y = 0; y < dst_h; ++y) {
        for (s32 x = 0; x < dst_w; ++x) {
            const s32 x0 = x * 2;
            const s32 y0 = y * 2;
            const s32 x1 = (x0 + 1 < src_w) ? (x0 + 1) : x0;
            const s32 y1 = (y0 + 1 < src_h) ? (y0 + 1) : y0;

            f32 max_depth = src[(size_t)y0 * (size_t)src_w + (size_t)x0];
            const f32 d01 = src[(size_t)y0 * (size_t)src_w + (size_t)x1];
            const f32 d10 = src[(size_t)y1 * (size_t)src_w + (size_t)x0];
            const f32 d11 = src[(size_t)y1 * (size_t)src_w + (size_t)x1];
            if (d01 > max_depth) {
                max_depth = d01;
            }
            if (d10 > max_depth) {
                max_depth = d10;
            }
            if (d11 > max_depth) {
                max_depth = d11;
            }
            dst[(size_t)y * (size_t)dst_w + (size_t)x] = max_depth;
        }
    }
}

static void bbr_hiz_rebuild_mips(BBR_HiZ *hiz) {
    for (s32 mip = 1; mip < hiz->mip_count; ++mip) {
        const BBR_HiZMipLevel *src_level = &hiz->mips[mip - 1];
        const BBR_HiZMipLevel *dst_level = &hiz->mips[mip];
        bbr_hiz_build_mip_level(hiz->levels + src_level->offset,
                                src_level->width,
                                src_level->height,
                                hiz->levels + dst_level->offset,
                                dst_level->width,
                                dst_level->height);
    }
}

static f32 bbr_hiz_downsample_block_max(const f32 *full_depth,
                                        s32 full_pitch_floats,
                                        s32 fx0,
                                        s32 fy0,
                                        s32 fx1,
                                        s32 fy1) {
    f32 max_depth = full_depth[(size_t)fy0 * (size_t)full_pitch_floats + (size_t)fx0];
    const f32 d01 = full_depth[(size_t)fy0 * (size_t)full_pitch_floats + (size_t)fx1];
    const f32 d10 = full_depth[(size_t)fy1 * (size_t)full_pitch_floats + (size_t)fx0];
    const f32 d11 = full_depth[(size_t)fy1 * (size_t)full_pitch_floats + (size_t)fx1];
    if (d01 > max_depth) {
        max_depth = d01;
    }
    if (d10 > max_depth) {
        max_depth = d10;
    }
    if (d11 > max_depth) {
        max_depth = d11;
    }
    return max_depth;
}

void bbr_hiz_reset(BBR_HiZ *hiz) {
    if (hiz == NULL || hiz->levels == NULL) {
        return;
    }
    for (u32 i = 0u; i < hiz->levels_float_count; ++i) {
        hiz->levels[i] = 1.0f;
    }
}

bool bbr_hiz_create(BBR_HiZ **out, const BBR_HiZDesc *desc) {
    if (out == NULL || desc == NULL || desc->full_width <= 0 || desc->full_height <= 0) {
        return false;
    }

    BBR_HiZ *hiz = (BBR_HiZ *)calloc(1u, sizeof(BBR_HiZ));
    if (hiz == NULL) {
        return false;
    }

    hiz->full_width = desc->full_width;
    hiz->full_height = desc->full_height;
    hiz->hiz_width = (desc->full_width + 1) / 2;
    hiz->hiz_height = (desc->full_height + 1) / 2;
    hiz->mip_count = bbr_hiz_mip_count_for_size(hiz->hiz_width, hiz->hiz_height);
    if (hiz->mip_count <= 0) {
        bbr_hiz_destroy(hiz);
        return false;
    }

    hiz->mips = (BBR_HiZMipLevel *)calloc((size_t)hiz->mip_count, sizeof(BBR_HiZMipLevel));
    if (hiz->mips == NULL) {
        bbr_hiz_destroy(hiz);
        return false;
    }

    hiz->levels_float_count = bbr_hiz_mip_storage_count(hiz->hiz_width, hiz->hiz_height);
    hiz->levels = (f32 *)malloc((size_t)hiz->levels_float_count * sizeof(f32));
    if (hiz->levels == NULL) {
        bbr_hiz_destroy(hiz);
        return false;
    }
    for (u32 i = 0u; i < hiz->levels_float_count; ++i) {
        hiz->levels[i] = 1.0f;
    }

    s32 mip_w = hiz->hiz_width;
    s32 mip_h = hiz->hiz_height;
    u32 offset = 0u;
    for (s32 mip = 0; mip < hiz->mip_count; ++mip) {
        hiz->mips[mip].width = mip_w;
        hiz->mips[mip].height = mip_h;
        hiz->mips[mip].offset = offset;
        offset += (u32)(mip_w * mip_h);
        if (mip_w == 1 && mip_h == 1) {
            break;
        }
        mip_w = (mip_w + 1) / 2;
        mip_h = (mip_h + 1) / 2;
    }

    *out = hiz;
    return true;
}

void bbr_hiz_destroy(BBR_HiZ *hiz) {
    if (hiz == NULL) {
        return;
    }
    free(hiz->levels);
    free(hiz->mips);
    free(hiz);
}

s32 bbr_hiz_full_width(const BBR_HiZ *hiz) {
    return (hiz != NULL) ? hiz->full_width : 0;
}

s32 bbr_hiz_full_height(const BBR_HiZ *hiz) {
    return (hiz != NULL) ? hiz->full_height : 0;
}

void bbr_hiz_update_from_depth(BBR_HiZ *hiz, const f32 *full_depth, s32 full_pitch_floats) {
    if (hiz == NULL || full_depth == NULL || full_pitch_floats <= 0) {
        return;
    }

    f32 *base = hiz->levels + hiz->mips[0].offset;
    for (s32 y = 0; y < hiz->hiz_height; ++y) {
        for (s32 x = 0; x < hiz->hiz_width; ++x) {
            const s32 fx0 = x * 2;
            const s32 fy0 = y * 2;
            const s32 fx1 = (fx0 + 1 < hiz->full_width) ? (fx0 + 1) : fx0;
            const s32 fy1 = (fy0 + 1 < hiz->full_height) ? (fy0 + 1) : fy0;
            base[(size_t)y * (size_t)hiz->hiz_width + (size_t)x] =
                bbr_hiz_downsample_block_max(full_depth, full_pitch_floats, fx0, fy0, fx1, fy1);
        }
    }

    bbr_hiz_rebuild_mips(hiz);
}

void bbr_hiz_update_from_depth_rect(BBR_HiZ *hiz,
                                    const f32 *full_depth,
                                    s32 full_pitch_floats,
                                    s32 rect_min_x,
                                    s32 rect_min_y,
                                    s32 rect_max_x,
                                    s32 rect_max_y) {
    if (hiz == NULL || full_depth == NULL || full_pitch_floats <= 0) {
        return;
    }
    if (rect_min_x >= rect_max_x || rect_min_y >= rect_max_y) {
        return;
    }

    if (rect_min_x < 0) {
        rect_min_x = 0;
    }
    if (rect_min_y < 0) {
        rect_min_y = 0;
    }
    if (rect_max_x > hiz->full_width) {
        rect_max_x = hiz->full_width;
    }
    if (rect_max_y > hiz->full_height) {
        rect_max_y = hiz->full_height;
    }
    if (rect_min_x >= rect_max_x || rect_min_y >= rect_max_y) {
        return;
    }

    const s32 rect_w = rect_max_x - rect_min_x;
    const s32 rect_h = rect_max_y - rect_min_y;
    if (rect_w >= hiz->full_width && rect_h >= hiz->full_height) {
        bbr_hiz_update_from_depth(hiz, full_depth, full_pitch_floats);
        return;
    }

    s32 fx0 = rect_min_x & ~1;
    s32 fy0 = rect_min_y & ~1;
    s32 fx1 = rect_max_x;
    s32 fy1 = rect_max_y;
    if ((fx1 & 1) != 0) {
        ++fx1;
    }
    if ((fy1 & 1) != 0) {
        ++fy1;
    }
    if (fx1 > hiz->full_width) {
        fx1 = hiz->full_width;
    }
    if (fy1 > hiz->full_height) {
        fy1 = hiz->full_height;
    }

    const s32 hiz_x0 = fx0 / 2;
    const s32 hiz_y0 = fy0 / 2;
    const s32 hiz_x1 = (fx1 + 1) / 2;
    const s32 hiz_y1 = (fy1 + 1) / 2;

    f32 *base = hiz->levels + hiz->mips[0].offset;
    for (s32 hy = hiz_y0; hy < hiz_y1; ++hy) {
        for (s32 hx = hiz_x0; hx < hiz_x1; ++hx) {
            const s32 block_fx0 = hx * 2;
            const s32 block_fy0 = hy * 2;
            const s32 block_fx1 = (block_fx0 + 1 < hiz->full_width) ? (block_fx0 + 1) : block_fx0;
            const s32 block_fy1 = (block_fy0 + 1 < hiz->full_height) ? (block_fy0 + 1) : block_fy0;
            base[(size_t)hy * (size_t)hiz->hiz_width + (size_t)hx] = bbr_hiz_downsample_block_max(full_depth,
                                                                                                  full_pitch_floats,
                                                                                                  block_fx0,
                                                                                                  block_fy0,
                                                                                                  block_fx1,
                                                                                                  block_fy1);
        }
    }

    bbr_hiz_rebuild_mips(hiz);
}

bool bbr_hiz_test_rect(const BBR_HiZ *hiz,
                       s32 rect_min_x,
                       s32 rect_min_y,
                       s32 rect_max_x,
                       s32 rect_max_y,
                       f32 cluster_min_depth) {
    if (hiz == NULL || hiz->mip_count <= 0) {
        return true;
    }
    if (rect_min_x >= rect_max_x || rect_min_y >= rect_max_y) {
        return true;
    }

    s32 hiz_min_x = rect_min_x / 2;
    s32 hiz_min_y = rect_min_y / 2;
    s32 hiz_max_x = (rect_max_x + 1) / 2;
    s32 hiz_max_y = (rect_max_y + 1) / 2;
    if (hiz_max_x <= hiz_min_x) {
        hiz_max_x = hiz_min_x + 1;
    }
    if (hiz_max_y <= hiz_min_y) {
        hiz_max_y = hiz_min_y + 1;
    }

    s32 rect_w = hiz_max_x - hiz_min_x;
    s32 rect_h = hiz_max_y - hiz_min_y;
    s32 size = (rect_w > rect_h) ? rect_w : rect_h;
    s32 mip = 0;
    while (size > 1 && mip < hiz->mip_count - 1) {
        ++mip;
        size = (size + 1) / 2;
    }

    const s32 mip_min_x = hiz_min_x >> mip;
    const s32 mip_min_y = hiz_min_y >> mip;
    const s32 mip_max_x = ((hiz_max_x - 1) >> mip) + 1;
    const s32 mip_max_y = ((hiz_max_y - 1) >> mip) + 1;

    const f32 hiz_depth = bbr_hiz_sample_max_rect(hiz, mip, mip_min_x, mip_min_y, mip_max_x, mip_max_y);
    /* Fully occluded only when the cluster's nearest point is behind the farthest occluder in the tile. */
    return cluster_min_depth <= (hiz_depth + BBR_HIZ_DEPTH_EPSILON);
}
