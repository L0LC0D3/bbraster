#include "bbr_transform_internal.h"
#include "bbr_transform_simd_common.h"

#include <immintrin.h>

void bbr_transform_tris_avx(const BBR_CameraTransform *xf,
                            const BBR_ModelSpaceVertex *verts,
                            const u32 *indices,
                            u32 triangle_count,
                            BBR_CameraVertex *out_vertices) {
    const u32 vertex_count = triangle_count * 3u;

    const __m256 off_x = _mm256_set1_ps(xf->offset_x);
    const __m256 off_y = _mm256_set1_ps(xf->offset_y);
    const __m256 off_z = _mm256_set1_ps(xf->offset_z);
    const __m256 row0_rx = _mm256_set1_ps(xf->row0_rx);
    const __m256 row0_rz = _mm256_set1_ps(xf->row0_rz);
    const __m256 row1_rx = _mm256_set1_ps(xf->row1_rx);
    const __m256 row1_ry = _mm256_set1_ps(xf->row1_ry);
    const __m256 row1_rz = _mm256_set1_ps(xf->row1_rz);
    const __m256 row2_rx = _mm256_set1_ps(xf->row2_rx);
    const __m256 row2_ry = _mm256_set1_ps(xf->row2_ry);
    const __m256 row2_rz = _mm256_set1_ps(xf->row2_rz);

    u32 i = 0u;
    for (; i + 8u <= vertex_count; i += 8u) {
        f32 mx[8];
        f32 my[8];
        f32 mz[8];
        u32 colors[8];
        for (u32 k = 0u; k < 8u; ++k) {
            const BBR_ModelSpaceVertex *src = &verts[indices[i + k]];
            mx[k] = src->x;
            my[k] = src->y;
            mz[k] = src->z;
            colors[k] = src->color_rgba8;
        }

        const __m256 rel_x = _mm256_add_ps(_mm256_loadu_ps(mx), off_x);
        const __m256 rel_y = _mm256_add_ps(_mm256_loadu_ps(my), off_y);
        const __m256 rel_z = _mm256_add_ps(_mm256_loadu_ps(mz), off_z);

        const __m256 cam_x = _mm256_add_ps(_mm256_mul_ps(rel_x, row0_rx), _mm256_mul_ps(rel_z, row0_rz));
        const __m256 cam_y = _mm256_add_ps(
            _mm256_add_ps(_mm256_mul_ps(rel_x, row1_rx), _mm256_mul_ps(rel_y, row1_ry)), _mm256_mul_ps(rel_z, row1_rz));
        const __m256 cam_z = _mm256_add_ps(
            _mm256_add_ps(_mm256_mul_ps(rel_x, row2_rx), _mm256_mul_ps(rel_y, row2_ry)), _mm256_mul_ps(rel_z, row2_rz));

        f32 out_x[8];
        f32 out_y[8];
        f32 out_z[8];
        _mm256_storeu_ps(out_x, cam_x);
        _mm256_storeu_ps(out_y, cam_y);
        _mm256_storeu_ps(out_z, cam_z);

        for (u32 k = 0u; k < 8u; ++k) {
            BBR_CameraVertex *dst = &out_vertices[i + k];
            dst->x = out_x[k];
            dst->y = out_y[k];
            dst->z = out_z[k];
            dst->color_rgba8 = colors[k];
        }
    }

    bbr_transform_vertices_scalar_tail(xf, verts, indices, i, vertex_count, out_vertices);
}

void bbr_transform_tris_avx2(const BBR_CameraTransform *xf,
                             const BBR_ModelSpaceVertex *verts,
                             const u32 *indices,
                             u32 triangle_count,
                             BBR_CameraVertex *out_vertices) {
    /* Same 256-bit kernel; AVX2 path selected when CPU reports AVX2. */
    bbr_transform_tris_avx(xf, verts, indices, triangle_count, out_vertices);
}
