#include "bbr_transform_internal.h"

#include <string.h>

#if defined(_MSC_VER)
#include <intrin.h>
#elif defined(__GNUC__) || defined(__clang__)
#if defined(__x86_64__) || defined(__i386__) || defined(_M_IX86) || defined(_M_X64)
#include <cpuid.h>
#define BBR_TRANSFORM_CPUID 1
#endif
#endif

#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
#define BBR_TRANSFORM_X86 1
#else
#define BBR_TRANSFORM_X86 0
#endif

static BBR_TransformTrianglesFn g_transform_tris = bbr_transform_tris_scalar;
static BBR_TransformSimdLevel g_transform_simd_level = BBR_TRANSFORM_SIMD_SCALAR;

#if BBR_TRANSFORM_X86

typedef struct BBR_CpuSimdFeatures {
    bool sse2;
    bool avx;
    bool avx2;
    bool avx512f;
} BBR_CpuSimdFeatures;

static void bbr_cpuid_leaf(u32 leaf, u32 *eax, u32 *ebx, u32 *ecx, u32 *edx) {
#if defined(_MSC_VER)
    int regs[4] = {0};
    __cpuidex(regs, (int)leaf, 0);
    *eax = (u32)regs[0];
    *ebx = (u32)regs[1];
    *ecx = (u32)regs[2];
    *edx = (u32)regs[3];
#elif defined(BBR_TRANSFORM_CPUID)
    unsigned int a = 0u;
    unsigned int b = 0u;
    unsigned int c = 0u;
    unsigned int d = 0u;
    if (!__get_cpuid(leaf, &a, &b, &c, &d)) {
        a = 0u;
        b = 0u;
        c = 0u;
        d = 0u;
    }
    *eax = a;
    *ebx = b;
    *ecx = c;
    *edx = d;
#else
    *eax = 0u;
    *ebx = 0u;
    *ecx = 0u;
    *edx = 0u;
    BBR_UNUSED(leaf);
#endif
}

static u32 bbr_read_xcr0(void) {
#if defined(_MSC_VER)
    return (u32)_xgetbv(0);
#elif defined(__GNUC__) || defined(__clang__)
    u32 eax = 0u;
    u32 edx = 0u;
#if defined(__i386__) && defined(__GNUC__) && !defined(__clang__)
    __asm__ volatile("xgetbv" : "=a"(eax), "=d"(edx) : "c"(0) :);
#else
    eax = (u32)__builtin_ia32_xgetbv(0);
    edx = 0u;
#endif
    BBR_UNUSED(edx);
    return eax;
#else
    return 0u;
#endif
}

static bool bbr_os_supports_avx(void) {
    return (bbr_read_xcr0() & 0x6u) == 0x6u;
}

static bool bbr_os_supports_avx512(void) {
    return (bbr_read_xcr0() & 0xe6u) == 0xe6u;
}

static void bbr_cpu_detect_simd(BBR_CpuSimdFeatures *out) {
    memset(out, 0, sizeof(*out));

    u32 max_leaf = 0u;
    u32 eax = 0u;
    u32 ebx = 0u;
    u32 ecx = 0u;
    u32 edx = 0u;
    bbr_cpuid_leaf(0u, &max_leaf, &ebx, &ecx, &edx);
    if (max_leaf < 1u) {
        return;
    }

    bbr_cpuid_leaf(1u, &eax, &ebx, &ecx, &edx);
    out->sse2 = (edx & (1u << 26)) != 0u;
    const bool cpu_avx = (ecx & (1u << 28)) != 0u;
    out->avx = cpu_avx && bbr_os_supports_avx();

    if (max_leaf < 7u) {
        return;
    }

    bbr_cpuid_leaf(7u, &eax, &ebx, &ecx, &edx);
    if (out->avx) {
        out->avx2 = (ebx & (1u << 5)) != 0u;
        const bool cpu_avx512f = (ebx & (1u << 16)) != 0u;
        out->avx512f = cpu_avx512f && bbr_os_supports_avx512();
    }
}

#endif /* BBR_TRANSFORM_X86 */

void bbr_camera_transform_build(BBR_CameraTransform *out,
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
                                  f32 fwd_z) {
    out->offset_x = translation_x - cam_x;
    out->offset_y = translation_y - cam_y;
    out->offset_z = translation_z - cam_z;
    out->row0_rx = right_x;
    out->row0_rz = right_z;
    out->row1_rx = up_x;
    out->row1_ry = up_y;
    out->row1_rz = up_z;
    out->row2_rx = fwd_x;
    out->row2_ry = fwd_y;
    out->row2_rz = fwd_z;
}

void bbr_transform_tris_scalar(const BBR_CameraTransform *xf,
                               const BBR_ModelSpaceVertex *verts,
                               const u32 *indices,
                               u32 triangle_count,
                               BBR_CameraVertex *out_vertices) {
    const u32 vertex_count = triangle_count * 3u;
    for (u32 i = 0u; i < vertex_count; ++i) {
        const BBR_ModelSpaceVertex *src = &verts[indices[i]];
        BBR_CameraVertex *dst = &out_vertices[i];
        const f32 rel_x = src->x + xf->offset_x;
        const f32 rel_y = src->y + xf->offset_y;
        const f32 rel_z = src->z + xf->offset_z;
        dst->x = rel_x * xf->row0_rx + rel_z * xf->row0_rz;
        dst->y = rel_x * xf->row1_rx + rel_y * xf->row1_ry + rel_z * xf->row1_rz;
        dst->z = rel_x * xf->row2_rx + rel_y * xf->row2_ry + rel_z * xf->row2_rz;
        dst->color_rgba8 = src->color_rgba8;
    }
}

void bbr_transform_runtime_init(void) {
    g_transform_tris = bbr_transform_tris_scalar;
    g_transform_simd_level = BBR_TRANSFORM_SIMD_SCALAR;

#if BBR_TRANSFORM_X86
    BBR_CpuSimdFeatures features;
    bbr_cpu_detect_simd(&features);

#if defined(BBR_TRANSFORM_HAVE_SSE2)
#if defined(__x86_64__) || defined(_M_X64)
    /* SSE2 is baseline on x64; still probe for wider SIMD. */
    g_transform_tris = bbr_transform_tris_sse2;
    g_transform_simd_level = BBR_TRANSFORM_SIMD_SSE2;
#else
    if (features.sse2) {
        g_transform_tris = bbr_transform_tris_sse2;
        g_transform_simd_level = BBR_TRANSFORM_SIMD_SSE2;
    }
#endif
#endif

#if defined(BBR_TRANSFORM_HAVE_AVX512)
    if (features.avx512f) {
        g_transform_tris = bbr_transform_tris_avx512;
        g_transform_simd_level = BBR_TRANSFORM_SIMD_AVX512;
        return;
    }
#endif
#if defined(BBR_TRANSFORM_HAVE_AVX)
    if (features.avx2) {
        g_transform_tris = bbr_transform_tris_avx2;
        g_transform_simd_level = BBR_TRANSFORM_SIMD_AVX2;
        return;
    }
    if (features.avx) {
        g_transform_tris = bbr_transform_tris_avx;
        g_transform_simd_level = BBR_TRANSFORM_SIMD_AVX;
        return;
    }
#endif
#endif /* BBR_TRANSFORM_X86 */
}

BBR_TransformTrianglesFn bbr_transform_triangles_fn(void) {
    return g_transform_tris;
}

BBR_TransformSimdLevel bbr_transform_simd_level(void) {
    return g_transform_simd_level;
}

const char *bbr_transform_simd_level_name(void) {
    switch (g_transform_simd_level) {
        case BBR_TRANSFORM_SIMD_SSE2: return "sse2";
        case BBR_TRANSFORM_SIMD_AVX: return "avx";
        case BBR_TRANSFORM_SIMD_AVX2: return "avx2";
        case BBR_TRANSFORM_SIMD_AVX512: return "avx512";
        case BBR_TRANSFORM_SIMD_SCALAR:
        default: return "scalar";
    }
}
