#include "bbr_simd_internal.h"

#include <string.h>

#if defined(_MSC_VER)
#include <intrin.h>
#elif defined(__GNUC__) || defined(__clang__)
#if defined(__x86_64__) || defined(__i386__) || defined(_M_IX86) || defined(_M_X64)
#include <cpuid.h>
#define BBR_SIMD_CPUID 1
#endif
#endif

#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
#define BBR_SIMD_X86 1
#else
#define BBR_SIMD_X86 0
#endif

static BBR_TransformTrianglesFn g_transform_tris = bbr_transform_tris_scalar;
static MeshCullCollectFn g_mesh_cull_collect = mesh_cull_collect_scalar;
static MeshCullLeafProcessor g_mesh_cull_leaf = mesh_cull_process_leaf_scalar;
static BBR_SimdLevel g_simd_level = BBR_SIMD_SCALAR;
static bool g_simd_runtime_initialized = false;

#if BBR_SIMD_X86

typedef struct BBR_CpuSimdFeatures {
    bool sse2;
    bool avx;
    bool avx2;
    bool avx512f;
} BBR_CpuSimdFeatures;

static void bbr_simd_cpuid_leaf(u32 leaf, u32 *eax, u32 *ebx, u32 *ecx, u32 *edx) {
#if defined(_MSC_VER)
    int regs[4] = {0};
    __cpuidex(regs, (int)leaf, 0);
    *eax = (u32)regs[0];
    *ebx = (u32)regs[1];
    *ecx = (u32)regs[2];
    *edx = (u32)regs[3];
#elif defined(BBR_SIMD_CPUID)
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

static u32 bbr_simd_read_xcr0(void) {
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

static bool bbr_simd_os_supports_avx(void) {
    return (bbr_simd_read_xcr0() & 0x6u) == 0x6u;
}

static bool bbr_simd_os_supports_avx512(void) {
    return (bbr_simd_read_xcr0() & 0xe6u) == 0xe6u;
}

static void bbr_simd_cpu_detect(BBR_CpuSimdFeatures *out) {
    memset(out, 0, sizeof(*out));

    u32 max_leaf = 0u;
    u32 eax = 0u;
    u32 ebx = 0u;
    u32 ecx = 0u;
    u32 edx = 0u;
    bbr_simd_cpuid_leaf(0u, &max_leaf, &ebx, &ecx, &edx);
    if (max_leaf < 1u) {
        return;
    }

    bbr_simd_cpuid_leaf(1u, &eax, &ebx, &ecx, &edx);
    out->sse2 = (edx & (1u << 26)) != 0u;
    const bool cpu_avx = (ecx & (1u << 28)) != 0u;
    out->avx = cpu_avx && bbr_simd_os_supports_avx();

    if (max_leaf < 7u) {
        return;
    }

    bbr_simd_cpuid_leaf(7u, &eax, &ebx, &ecx, &edx);
    if (out->avx) {
        out->avx2 = (ebx & (1u << 5)) != 0u;
        const bool cpu_avx512f = (ebx & (1u << 16)) != 0u;
        out->avx512f = cpu_avx512f && bbr_simd_os_supports_avx512();
    }
}

#endif /* BBR_SIMD_X86 */

void bbr_simd_runtime_init(void) {
    if (g_simd_runtime_initialized) {
        return;
    }
    g_simd_runtime_initialized = true;

    g_transform_tris = bbr_transform_tris_scalar;
    g_mesh_cull_collect = mesh_cull_collect_scalar;
    g_mesh_cull_leaf = mesh_cull_process_leaf_scalar;
    g_simd_level = BBR_SIMD_SCALAR;

#if BBR_SIMD_X86
    BBR_CpuSimdFeatures features;
    bbr_simd_cpu_detect(&features);

#if BBR_SIMD_HAVE_SSE2
#if defined(__x86_64__) || defined(_M_X64)
    g_transform_tris = bbr_transform_tris_sse2;
    g_mesh_cull_collect = mesh_cull_collect_sse2;
    g_mesh_cull_leaf = mesh_cull_process_leaf_sse2;
    g_simd_level = BBR_SIMD_SSE2;
#else
    if (features.sse2) {
        g_transform_tris = bbr_transform_tris_sse2;
        g_mesh_cull_collect = mesh_cull_collect_sse2;
        g_mesh_cull_leaf = mesh_cull_process_leaf_sse2;
        g_simd_level = BBR_SIMD_SSE2;
    }
#endif
#endif

#if BBR_SIMD_HAVE_AVX
    if (features.avx) {
        g_transform_tris = bbr_transform_tris_avx;
        g_mesh_cull_collect = mesh_cull_collect_avx;
        g_mesh_cull_leaf = mesh_cull_process_leaf_avx;
        g_simd_level = BBR_SIMD_AVX;
    }
    if (features.avx2) {
        g_transform_tris = bbr_transform_tris_avx2;
        g_simd_level = BBR_SIMD_AVX2;
    }
#endif

#if BBR_SIMD_HAVE_AVX512
    if (features.avx512f) {
        g_transform_tris = bbr_transform_tris_avx512;
        g_simd_level = BBR_SIMD_AVX512;
    }
#endif
#endif /* BBR_SIMD_X86 */
}

void bbr_transform_runtime_init(void) {
    bbr_simd_runtime_init();
}

BBR_SimdLevel bbr_simd_level(void) {
    return g_simd_level;
}

const char *bbr_simd_level_name(void) {
    switch (g_simd_level) {
    case BBR_SIMD_SSE2:
        return "sse2";
    case BBR_SIMD_AVX:
        return "avx";
    case BBR_SIMD_AVX2:
        return "avx2";
    case BBR_SIMD_AVX512:
        return "avx512";
    case BBR_SIMD_SCALAR:
    default:
        return "scalar";
    }
}

BBR_TransformTrianglesFn bbr_transform_triangles_fn(void) {
    return g_transform_tris;
}

BBR_TransformSimdLevel bbr_transform_simd_level(void) {
    return g_simd_level;
}

const char *bbr_transform_simd_level_name(void) {
    return bbr_simd_level_name();
}

MeshCullCollectFn mesh_cull_collect_fn(void) {
    return g_mesh_cull_collect;
}

MeshCullLeafProcessor mesh_cull_leaf_processor_fn(void) {
    return g_mesh_cull_leaf;
}
