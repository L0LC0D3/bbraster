#ifndef BBR_COMMON_H
#define BBR_COMMON_H

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;
typedef float f32;
typedef double f64;

#if defined(_WIN32) || defined(_WIN64)
#define BBR_PLATFORM_WINDOWS 1
#else
#define BBR_PLATFORM_WINDOWS 0
#endif

#if defined(__linux__)
#define BBR_PLATFORM_LINUX 1
#else
#define BBR_PLATFORM_LINUX 0
#endif

#if defined(__APPLE__) && defined(__MACH__)
#define BBR_PLATFORM_MACOS 1
#else
#define BBR_PLATFORM_MACOS 0
#endif

#if defined(_MSC_VER)
#define BBR_COMPILER_MSVC 1
#else
#define BBR_COMPILER_MSVC 0
#endif

#if defined(__clang__)
#define BBR_COMPILER_CLANG 1
#else
#define BBR_COMPILER_CLANG 0
#endif

#if defined(__GNUC__) && !defined(__clang__)
#define BBR_COMPILER_GCC 1
#else
#define BBR_COMPILER_GCC 0
#endif

#define BBR_ARRAY_COUNT(arr) (sizeof(arr) / sizeof((arr)[0]))
#define BBR_KILOBYTES(v) ((size_t)(v) * 1024u)
#define BBR_MEGABYTES(v) ((size_t)(v) * 1024u * 1024u)
#define BBR_UNUSED(v) ((void)(v))
#define BBR_ASSERT(cond) assert(cond)

#if defined(__GNUC__) || defined(__clang__)
#define BBR_ATTRIBUTE_FORMAT_PRINTF(fmt_arg, variadic_arg) \
    __attribute__((format(printf, fmt_arg, variadic_arg)))
#else
#define BBR_ATTRIBUTE_FORMAT_PRINTF(fmt_arg, variadic_arg)
#endif

#endif
