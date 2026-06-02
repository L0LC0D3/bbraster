#include "bbr_transform_internal.h"
#include "bbr_transform_simd_common.h"

#include <immintrin.h>

void bbr_transform_tris_avx512(const BBR_CameraTransform *xf,
                                 const BBR_ModelSpaceVertex *verts,
                                 const u32 *indices,
                                 u32 triangle_count,
                                 BBR_CameraVertex *out_vertices) {
    const u32 vertex_count = triangle_count * 3u;

    const __m512 off_x = _mm512_set1_ps(xf->offset_x);
    const __m512 off_y = _mm512_set1_ps(xf->offset_y);
    const __m512 off_z = _mm512_set1_ps(xf->offset_z);
    const __m512 row0_rx = _mm512_set1_ps(xf->row0_rx);
    const __m512 row0_rz = _mm512_set1_ps(xf->row0_rz);
    const __m512 row1_rx = _mm512_set1_ps(xf->row1_rx);
    const __m512 row1_ry = _mm512_set1_ps(xf->row1_ry);
    const __m512 row1_rz = _mm512_set1_ps(xf->row1_rz);
    const __m512 row2_rx = _mm512_set1_ps(xf->row2_rx);
    const __m512 row2_ry = _mm512_set1_ps(xf->row2_ry);
    const __m512 row2_rz = _mm512_set1_ps(xf->row2_rz);

    u32 i = 0u;
    for (; i + 16u <= vertex_count; i += 16u) {
        f32 mx[16];
        f32 my[16];
        f32 mz[16];
        u32 colors[16];
        for (u32 k = 0u; k < 16u; ++k) {
            const BBR_ModelSpaceVertex *src = &verts[indices[i + k]];
            mx[k] = src->x;
            my[k] = src->y;
            mz[k] = src->z;
            colors[k] = src->color_rgba8;
        }

        const __m512 rel_x = _mm512_add_ps(_mm512_loadu_ps(mx), off_x);
        const __m512 rel_y = _mm512_add_ps(_mm512_loadu_ps(my), off_y);
        const __m512 rel_z = _mm512_add_ps(_mm512_loadu_ps(mz), off_z);

        const __m512 cam_x = _mm512_add_ps(_mm512_mul_ps(rel_x, row0_rx), _mm512_mul_ps(rel_z, row0_rz));
        const __m512 cam_y = _mm512_add_ps(
            _mm512_add_ps(_mm512_mul_ps(rel_x, row1_rx), _mm512_mul_ps(rel_y, row1_ry)), _mm512_mul_ps(rel_z, row1_rz));
        const __m512 cam_z = _mm512_add_ps(
            _mm512_add_ps(_mm512_mul_ps(rel_x, row2_rx), _mm512_mul_ps(rel_y, row2_ry)), _mm512_mul_ps(rel_z, row2_rz));

        f32 out_x[16];
        f32 out_y[16];
        f32 out_z[16];
        _mm512_storeu_ps(out_x, cam_x);
        _mm512_storeu_ps(out_y, cam_y);
        _mm512_storeu_ps(out_z, cam_z);

        for (u32 k = 0u; k < 16u; ++k) {
            BBR_CameraVertex *dst = &out_vertices[i + k];
            dst->x = out_x[k];
            dst->y = out_y[k];
            dst->z = out_z[k];
            dst->color_rgba8 = colors[k];
        }
    }

    bbr_transform_vertices_scalar_tail(xf, verts, indices, i, vertex_count, out_vertices);
}
