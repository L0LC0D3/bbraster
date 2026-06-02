#ifndef BBR_HIZ_H
#define BBR_HIZ_H

#include "common.h"

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct BBR_HiZ BBR_HiZ;

typedef struct BBR_HiZDesc {
    s32 full_width;
    s32 full_height;
} BBR_HiZDesc;

bool bbr_hiz_create(BBR_HiZ **out, const BBR_HiZDesc *desc);
void bbr_hiz_destroy(BBR_HiZ *hiz);

/* Rebuild the quarter-res pyramid from a full-resolution D32F depth buffer. */
void bbr_hiz_update_from_depth(BBR_HiZ *hiz, const f32 *full_depth, s32 full_pitch_floats);

/*
 * Rebuild only the quarter-res base level and mips for a full-res screen region.
 * Rect is [min, max) in full-res pixel coordinates. Falls back to a full update when
 * the rect covers the entire target.
 */
void bbr_hiz_update_from_depth_rect(BBR_HiZ *hiz,
                                    const f32 *full_depth,
                                    s32 full_pitch_floats,
                                    s32 rect_min_x,
                                    s32 rect_min_y,
                                    s32 rect_max_x,
                                    s32 rect_max_y);

/* Reset all pyramid texels to far depth (matches a cleared D32F buffer). */
void bbr_hiz_reset(BBR_HiZ *hiz);

/*
 * Test whether a cluster screen rect is visible against the Hi-Z pyramid.
 * Rect is in full-res pixel coordinates [min, max) with origin at top-left.
 * Returns true when the cluster is NOT occluded (should be drawn).
 */
bool bbr_hiz_test_rect(const BBR_HiZ *hiz,
                       s32 rect_min_x,
                       s32 rect_min_y,
                       s32 rect_max_x,
                       s32 rect_max_y,
                       f32 cluster_min_depth);

s32 bbr_hiz_full_width(const BBR_HiZ *hiz);
s32 bbr_hiz_full_height(const BBR_HiZ *hiz);

#if defined(__cplusplus)
}
#endif

#endif
