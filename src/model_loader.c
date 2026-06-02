#include "model_loader.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct ObjPosition {
    f32 x;
    f32 y;
    f32 z;
    u32 color_rgba8;
    bool has_color;
} ObjPosition;

typedef struct ObjPositionArray {
    ObjPosition *items;
    u32 count;
    u32 capacity;
} ObjPositionArray;

typedef struct Vec3f {
    f32 x;
    f32 y;
    f32 z;
} Vec3f;

typedef struct U32Array {
    u32 *items;
    u32 count;
    u32 capacity;
} U32Array;

typedef struct ObjMaterial {
    char *name;
    u32 color_rgba8;
} ObjMaterial;

typedef struct ObjMaterialArray {
    ObjMaterial *items;
    u32 count;
    u32 capacity;
} ObjMaterialArray;

static void model_zero(BBR_ModelMesh *mesh) {
    mesh->vertices = NULL;
    mesh->vertex_count = 0u;
    mesh->indices = NULL;
    mesh->index_count = 0u;
}

static bool reserve_u32(U32Array *arr, u32 additional) {
    if (arr->count > UINT32_MAX - additional) {
        return false;
    }
    const u32 required = arr->count + additional;
    if (required <= arr->capacity) {
        return true;
    }
    u32 next_capacity = (arr->capacity == 0u) ? 64u : arr->capacity;
    while (next_capacity < required) {
        if (next_capacity > UINT32_MAX / 2u) {
            next_capacity = required;
            break;
        }
        next_capacity *= 2u;
    }
    u32 *next = (u32 *)realloc(arr->items, (size_t)next_capacity * sizeof(u32));
    if (next == NULL) {
        return false;
    }
    arr->items = next;
    arr->capacity = next_capacity;
    return true;
}

static bool reserve_materials(ObjMaterialArray *arr, u32 additional) {
    if (arr->count > UINT32_MAX - additional) {
        return false;
    }
    const u32 required = arr->count + additional;
    if (required <= arr->capacity) {
        return true;
    }
    u32 next_capacity = (arr->capacity == 0u) ? 16u : arr->capacity;
    while (next_capacity < required) {
        if (next_capacity > UINT32_MAX / 2u) {
            next_capacity = required;
            break;
        }
        next_capacity *= 2u;
    }
    ObjMaterial *next = (ObjMaterial *)realloc(arr->items, (size_t)next_capacity * sizeof(ObjMaterial));
    if (next == NULL) {
        return false;
    }
    arr->items = next;
    arr->capacity = next_capacity;
    return true;
}

static bool reserve_positions(ObjPositionArray *arr, u32 additional) {
    if (arr->count > UINT32_MAX - additional) {
        return false;
    }
    const u32 required = arr->count + additional;
    if (required <= arr->capacity) {
        return true;
    }
    u32 next_capacity = (arr->capacity == 0u) ? 64u : arr->capacity;
    while (next_capacity < required) {
        if (next_capacity > UINT32_MAX / 2u) {
            next_capacity = required;
            break;
        }
        next_capacity *= 2u;
    }
    ObjPosition *next = (ObjPosition *)realloc(arr->items, (size_t)next_capacity * sizeof(ObjPosition));
    if (next == NULL) {
        return false;
    }
    arr->items = next;
    arr->capacity = next_capacity;
    return true;
}

static f32 color_channel_from_float(f32 value) {
    if (value <= 1.0f) {
        value *= 255.0f;
    }
    if (value < 0.0f) {
        value = 0.0f;
    }
    if (value > 255.0f) {
        value = 255.0f;
    }
    return value;
}

static u32 pack_color_rgba8(f32 r, f32 g, f32 b) {
    const u32 rr = (u32)(color_channel_from_float(r) + 0.5f);
    const u32 gg = (u32)(color_channel_from_float(g) + 0.5f);
    const u32 bb = (u32)(color_channel_from_float(b) + 0.5f);
    return (rr << 24) | (gg << 16) | (bb << 8) | 0xffu;
}

static char *dup_string(const char *src) {
    if (src == NULL) {
        return NULL;
    }
    const size_t len = strlen(src);
    char *dst = (char *)malloc(len + 1u);
    if (dst == NULL) {
        return NULL;
    }
    memcpy(dst, src, len + 1u);
    return dst;
}

static bool starts_with_word(const char *line, const char *word) {
    const size_t n = strlen(word);
    if (strncmp(line, word, n) != 0) {
        return false;
    }
    const char c = line[n];
    return (c == ' ' || c == '\t' || c == '\0' || c == '\r' || c == '\n');
}

static const char *skip_spaces(const char *s) {
    while (*s == ' ' || *s == '\t') {
        ++s;
    }
    return s;
}

static void rstrip_line(char *s) {
    if (s == NULL) {
        return;
    }
    size_t n = strlen(s);
    while (n > 0u) {
        const char c = s[n - 1u];
        if (c == '\r' || c == '\n' || c == ' ' || c == '\t') {
            s[n - 1u] = '\0';
            --n;
            continue;
        }
        break;
    }
}

static bool is_absolute_path(const char *path) {
    if (path == NULL || path[0] == '\0') {
        return false;
    }
    if (path[0] == '/' || path[0] == '\\') {
        return true;
    }
    if (((path[0] >= 'A' && path[0] <= 'Z') || (path[0] >= 'a' && path[0] <= 'z')) &&
        path[1] == ':') {
        return true;
    }
    return false;
}

static bool join_obj_relative_path(const char *obj_path, const char *ref_path, char *out_path, size_t out_size) {
    if (obj_path == NULL || ref_path == NULL || out_path == NULL || out_size == 0u) {
        return false;
    }
    if (is_absolute_path(ref_path)) {
#if BBR_COMPILER_MSVC
        return sprintf_s(out_path, out_size, "%s", ref_path) > 0;
#else
        return snprintf(out_path, out_size, "%s", ref_path) > 0;
#endif
    }

    const char *last_slash = strrchr(obj_path, '/');
    const char *last_backslash = strrchr(obj_path, '\\');
    const char *sep = last_slash;
    if (last_backslash != NULL && (sep == NULL || last_backslash > sep)) {
        sep = last_backslash;
    }
    if (sep == NULL) {
#if BBR_COMPILER_MSVC
        return sprintf_s(out_path, out_size, "%s", ref_path) > 0;
#else
        return snprintf(out_path, out_size, "%s", ref_path) > 0;
#endif
    }
    const size_t dir_len = (size_t)(sep - obj_path + 1);
    if (dir_len + strlen(ref_path) + 1u > out_size) {
        return false;
    }
    memcpy(out_path, obj_path, dir_len);
    out_path[dir_len] = '\0';
#if BBR_COMPILER_MSVC
    return strcat_s(out_path, out_size, ref_path) == 0;
#else
    return strcat(out_path, ref_path) != NULL;
#endif
}

static bool set_material_color(ObjMaterialArray *materials, const char *name, u32 color_rgba8) {
    if (materials == NULL || name == NULL || name[0] == '\0') {
        return false;
    }
    for (u32 i = 0; i < materials->count; ++i) {
        if (strcmp(materials->items[i].name, name) == 0) {
            materials->items[i].color_rgba8 = color_rgba8;
            return true;
        }
    }
    if (!reserve_materials(materials, 1u)) {
        return false;
    }
    char *stored_name = dup_string(name);
    if (stored_name == NULL) {
        return false;
    }
    ObjMaterial material = {0};
    material.name = stored_name;
    material.color_rgba8 = color_rgba8;
    materials->items[materials->count++] = material;
    return true;
}

static bool find_material_color(const ObjMaterialArray *materials, const char *name, u32 *out_color_rgba8) {
    if (materials == NULL || name == NULL || out_color_rgba8 == NULL) {
        return false;
    }
    for (u32 i = 0; i < materials->count; ++i) {
        if (strcmp(materials->items[i].name, name) == 0) {
            *out_color_rgba8 = materials->items[i].color_rgba8;
            return true;
        }
    }
    return false;
}

static void free_materials(ObjMaterialArray *materials) {
    if (materials == NULL) {
        return;
    }
    for (u32 i = 0; i < materials->count; ++i) {
        free(materials->items[i].name);
    }
    free(materials->items);
    materials->items = NULL;
    materials->count = 0u;
    materials->capacity = 0u;
}

static bool load_mtl_library(const char *obj_path, const char *mtl_path_ref, ObjMaterialArray *materials) {
    char mtl_path[2048];
    if (!join_obj_relative_path(obj_path, mtl_path_ref, mtl_path, sizeof(mtl_path))) {
        return false;
    }
    FILE *f = NULL;
#if BBR_COMPILER_MSVC
    if (fopen_s(&f, mtl_path, "rb") != 0) {
        return false;
    }
#else
    f = fopen(mtl_path, "rb");
#endif
    if (f == NULL) {
        return false;
    }

    bool ok = true;
    char line[2048];
    char current_material_name[256];
    current_material_name[0] = '\0';
    while (ok && fgets(line, (int)sizeof(line), f) != NULL) {
        char *cursor = line;
        while (*cursor == ' ' || *cursor == '\t') {
            ++cursor;
        }
        rstrip_line(cursor);
        if (*cursor == '\0' || *cursor == '#') {
            continue;
        }
        if (starts_with_word(cursor, "newmtl")) {
            const char *name = skip_spaces(cursor + 6);
            if (name[0] == '\0') {
                current_material_name[0] = '\0';
                continue;
            }
#if BBR_COMPILER_MSVC
            if (strncpy_s(current_material_name, sizeof(current_material_name), name, _TRUNCATE) != 0) {
                ok = false;
                break;
            }
#else
            strncpy(current_material_name, name, sizeof(current_material_name) - 1u);
            current_material_name[sizeof(current_material_name) - 1u] = '\0';
#endif
            continue;
        }
        if (starts_with_word(cursor, "Kd")) {
            if (current_material_name[0] == '\0') {
                continue;
            }
            f32 r = 1.0f;
            f32 g = 1.0f;
            f32 b = 1.0f;
#if BBR_COMPILER_MSVC
            const int parsed = sscanf_s(cursor + 2, "%f %f %f", &r, &g, &b);
#else
            const int parsed = sscanf(cursor + 2, "%f %f %f", &r, &g, &b);
#endif
            if (parsed >= 3) {
                ok = set_material_color(materials, current_material_name, pack_color_rgba8(r, g, b));
            }
            continue;
        }
    }
    fclose(f);
    return ok;
}

static bool parse_obj_index(const char *token, u32 position_count, u32 *out_zero_based) {
    if (token == NULL || token[0] == '\0') {
        return false;
    }
    char local[64];
    size_t n = 0u;
    while (token[n] != '\0' && token[n] != '/' && n + 1u < sizeof(local)) {
        local[n] = token[n];
        ++n;
    }
    local[n] = '\0';
    if (n == 0u) {
        return false;
    }

    char *end = NULL;
    errno = 0;
    long idx = strtol(local, &end, 10);
    if (errno != 0 || end == local || *end != '\0' || idx == 0) {
        return false;
    }

    long resolved = idx;
    if (idx < 0) {
        resolved = (long)position_count + idx + 1;
    }
    if (resolved <= 0 || (u32)resolved > position_count) {
        return false;
    }
    *out_zero_based = (u32)(resolved - 1);
    return true;
}

static bool append_triangle_indices(U32Array *indices, u32 a, u32 b, u32 c) {
    if (!reserve_u32(indices, 3u)) {
        return false;
    }
    indices->items[indices->count++] = a;
    indices->items[indices->count++] = b;
    indices->items[indices->count++] = c;
    return true;
}

static bool append_triangle_colors(U32Array *colors, u32 color_rgba8) {
    if (!reserve_u32(colors, 3u)) {
        return false;
    }
    colors->items[colors->count++] = color_rgba8;
    colors->items[colors->count++] = color_rgba8;
    colors->items[colors->count++] = color_rgba8;
    return true;
}

static Vec3f vec3_sub(Vec3f a, Vec3f b) {
    Vec3f out = {a.x - b.x, a.y - b.y, a.z - b.z};
    return out;
}

static Vec3f vec3_cross(Vec3f a, Vec3f b) {
    Vec3f out = {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
    return out;
}

static f32 vec3_dot(Vec3f a, Vec3f b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static Vec3f vec3_from_position(const ObjPosition *p) {
    Vec3f out = {p->x, p->y, p->z};
    return out;
}

static f32 triangle_quality_score(Vec3f a, Vec3f b, Vec3f c, Vec3f reference_normal) {
    const Vec3f e0 = vec3_sub(b, a);
    const Vec3f e1 = vec3_sub(c, a);
    const Vec3f n = vec3_cross(e0, e1);
    return vec3_dot(n, reference_normal);
}

static Vec3f polygon_reference_normal(const ObjPositionArray *positions, const u32 *face_indices, u32 face_count) {
    Vec3f n = {0.0f, 0.0f, 0.0f};
    for (u32 i = 0u; i < face_count; ++i) {
        const ObjPosition *p0 = &positions->items[face_indices[i]];
        const ObjPosition *p1 = &positions->items[face_indices[(i + 1u) % face_count]];
        n.x += (p0->y - p1->y) * (p0->z + p1->z);
        n.y += (p0->z - p1->z) * (p0->x + p1->x);
        n.z += (p0->x - p1->x) * (p0->y + p1->y);
    }
    return n;
}

bool model_load_obj(const char *path, BBR_ModelMesh *out_mesh) {
    if (path == NULL || out_mesh == NULL) {
        return false;
    }
    model_zero(out_mesh);

    FILE *f = NULL;
#if BBR_COMPILER_MSVC
    if (fopen_s(&f, path, "rb") != 0) {
        return false;
    }
#else
    f = fopen(path, "rb");
#endif
    if (f == NULL) {
        return false;
    }

    ObjPositionArray positions = {0};
    U32Array face_position_indices = {0};
    U32Array face_material_colors = {0};
    ObjMaterialArray materials = {0};
    u32 active_material_color = 0xffffffffu;
    u32 default_material_color = 0xffffffffu;
    bool has_default_material_color = false;
    bool saw_usemtl = false;
    bool ok = true;
    char line[2048];

    while (ok && fgets(line, (int)sizeof(line), f) != NULL) {
        const char *cursor = line;
        while (*cursor == ' ' || *cursor == '\t') {
            ++cursor;
        }
        if (*cursor == '\0' || *cursor == '\n' || *cursor == '\r' || *cursor == '#') {
            continue;
        }
        if (cursor[0] == 'v' && (cursor[1] == ' ' || cursor[1] == '\t')) {
            f32 x = 0.0f;
            f32 y = 0.0f;
            f32 z = 0.0f;
            f32 r = 1.0f;
            f32 g = 1.0f;
            f32 b = 1.0f;
#if BBR_COMPILER_MSVC
            const int parsed = sscanf_s(cursor + 1, "%f %f %f %f %f %f", &x, &y, &z, &r, &g, &b);
#else
            const int parsed = sscanf(cursor + 1, "%f %f %f %f %f %f", &x, &y, &z, &r, &g, &b);
#endif
            if (parsed < 3) {
                ok = false;
                break;
            }
            if (!reserve_positions(&positions, 1u)) {
                ok = false;
                break;
            }
            ObjPosition pos = {0};
            pos.x = x;
            pos.y = y;
            pos.z = z;
            pos.color_rgba8 = (parsed >= 6) ? pack_color_rgba8(r, g, b) : 0xffffffffu;
            pos.has_color = parsed >= 6;
            positions.items[positions.count++] = pos;
            continue;
        }
        if (starts_with_word(cursor, "mtllib")) {
            const char *mtl_ref = skip_spaces(cursor + 6);
            if (mtl_ref[0] == '\0') {
                continue;
            }
            rstrip_line((char *)mtl_ref);
            if (!load_mtl_library(path, mtl_ref, &materials)) {
                ok = false;
                break;
            }
            if (!has_default_material_color && materials.count > 0u) {
                default_material_color = materials.items[0].color_rgba8;
                has_default_material_color = true;
                if (!saw_usemtl) {
                    active_material_color = default_material_color;
                }
            }
            continue;
        }
        if (starts_with_word(cursor, "usemtl")) {
            saw_usemtl = true;
            const char *name = skip_spaces(cursor + 6);
            rstrip_line((char *)name);
            if (name[0] == '\0') {
                active_material_color = 0xffffffffu;
                continue;
            }
            u32 found_color = 0xffffffffu;
            active_material_color = find_material_color(&materials, name, &found_color) ? found_color : 0xffffffffu;
            continue;
        }
        if (cursor[0] == 'f' && (cursor[1] == ' ' || cursor[1] == '\t')) {
            u32 face_indices[128];
            u32 face_count = 0u;
            char *token_context = NULL;
#if BBR_COMPILER_MSVC
            char *token = strtok_s((char *)(cursor + 1), " \t\r\n", &token_context);
#else
            char *token = strtok((char *)(cursor + 1), " \t\r\n");
#endif
            while (token != NULL) {
                if (face_count >= BBR_ARRAY_COUNT(face_indices)) {
                    ok = false;
                    break;
                }
                u32 idx = 0u;
                if (!parse_obj_index(token, positions.count, &idx)) {
                    ok = false;
                    break;
                }
                face_indices[face_count++] = idx;
#if BBR_COMPILER_MSVC
                token = strtok_s(NULL, " \t\r\n", &token_context);
#else
                token = strtok(NULL, " \t\r\n");
#endif
            }
            if (!ok) {
                break;
            }
            if (face_count < 3u) {
                continue;
            }
            u32 face_color = active_material_color;
            if (face_color == 0xffffffffu && !saw_usemtl && has_default_material_color) {
                face_color = default_material_color;
            }

            if (face_count == 4u) {
                const Vec3f p0 = vec3_from_position(&positions.items[face_indices[0]]);
                const Vec3f p1 = vec3_from_position(&positions.items[face_indices[1]]);
                const Vec3f p2 = vec3_from_position(&positions.items[face_indices[2]]);
                const Vec3f p3 = vec3_from_position(&positions.items[face_indices[3]]);
                const Vec3f ref_n = polygon_reference_normal(&positions, face_indices, face_count);

                const f32 s_a0 = triangle_quality_score(p0, p1, p2, ref_n);
                const f32 s_a1 = triangle_quality_score(p0, p2, p3, ref_n);
                const f32 score_a = fminf(s_a0, s_a1);

                const f32 s_b0 = triangle_quality_score(p0, p1, p3, ref_n);
                const f32 s_b1 = triangle_quality_score(p1, p2, p3, ref_n);
                const f32 score_b = fminf(s_b0, s_b1);

                const bool use_split_a = score_a >= score_b;
                if (use_split_a) {
                    if (!append_triangle_indices(&face_position_indices, face_indices[0], face_indices[1], face_indices[2]) ||
                        !append_triangle_indices(&face_position_indices, face_indices[0], face_indices[2], face_indices[3]) ||
                        !append_triangle_colors(&face_material_colors, face_color) ||
                        !append_triangle_colors(&face_material_colors, face_color)) {
                        ok = false;
                        break;
                    }
                } else {
                    if (!append_triangle_indices(&face_position_indices, face_indices[0], face_indices[1], face_indices[3]) ||
                        !append_triangle_indices(&face_position_indices, face_indices[1], face_indices[2], face_indices[3]) ||
                        !append_triangle_colors(&face_material_colors, face_color) ||
                        !append_triangle_colors(&face_material_colors, face_color)) {
                        ok = false;
                        break;
                    }
                }
            } else {
                for (u32 i = 1u; i + 1u < face_count; ++i) {
                    if (!append_triangle_indices(&face_position_indices, face_indices[0], face_indices[i], face_indices[i + 1u])) {
                        ok = false;
                        break;
                    }
                    if (!append_triangle_colors(&face_material_colors, face_color)) {
                        ok = false;
                        break;
                    }
                }
            }
            continue;
        }
    }

    fclose(f);

    if (!ok || positions.count == 0u || face_position_indices.count == 0u ||
        face_material_colors.count != face_position_indices.count) {
        free(positions.items);
        free(face_position_indices.items);
        free(face_material_colors.items);
        free_materials(&materials);
        return false;
    }

    BBR_Vertex3D *vertices = (BBR_Vertex3D *)malloc((size_t)face_position_indices.count * sizeof(BBR_Vertex3D));
    u32 *indices = (u32 *)malloc((size_t)face_position_indices.count * sizeof(u32));
    if (vertices == NULL || indices == NULL) {
        free(vertices);
        free(indices);
        free(positions.items);
        free(face_position_indices.items);
        free(face_material_colors.items);
        free_materials(&materials);
        return false;
    }

    for (u32 i = 0; i < face_position_indices.count; ++i) {
        const ObjPosition src = positions.items[face_position_indices.items[i]];
        vertices[i].x = src.x;
        vertices[i].y = src.y;
        vertices[i].z = src.z;
        vertices[i].color_rgba8 = src.has_color ? src.color_rgba8 : face_material_colors.items[i];
        indices[i] = i;
    }

    free(positions.items);
    free(face_position_indices.items);
    free(face_material_colors.items);
    free_materials(&materials);

    out_mesh->vertices = vertices;
    out_mesh->vertex_count = face_position_indices.count;
    out_mesh->indices = indices;
    out_mesh->index_count = face_position_indices.count;
    return true;
}

BBR_ModelBounds model_compute_bounds(const BBR_Vertex3D *vertices, u32 vertex_count) {
    BBR_ModelBounds bounds = {0};
    if (vertices == NULL || vertex_count == 0u) {
        return bounds;
    }
    f32 min_x = vertices[0].x;
    f32 min_y = vertices[0].y;
    f32 min_z = vertices[0].z;
    f32 max_x = vertices[0].x;
    f32 max_y = vertices[0].y;
    f32 max_z = vertices[0].z;
    for (u32 i = 1u; i < vertex_count; ++i) {
        if (vertices[i].x < min_x) {
            min_x = vertices[i].x;
        }
        if (vertices[i].y < min_y) {
            min_y = vertices[i].y;
        }
        if (vertices[i].z < min_z) {
            min_z = vertices[i].z;
        }
        if (vertices[i].x > max_x) {
            max_x = vertices[i].x;
        }
        if (vertices[i].y > max_y) {
            max_y = vertices[i].y;
        }
        if (vertices[i].z > max_z) {
            max_z = vertices[i].z;
        }
    }
    bounds.min_x = min_x;
    bounds.min_y = min_y;
    bounds.min_z = min_z;
    bounds.max_x = max_x;
    bounds.max_y = max_y;
    bounds.max_z = max_z;
    bounds.center_x = (min_x + max_x) * 0.5f;
    bounds.center_y = (min_y + max_y) * 0.5f;
    bounds.center_z = (min_z + max_z) * 0.5f;
    f32 radius_sq = 0.0f;
    for (u32 i = 0u; i < vertex_count; ++i) {
        const f32 dx = vertices[i].x - bounds.center_x;
        const f32 dy = vertices[i].y - bounds.center_y;
        const f32 dz = vertices[i].z - bounds.center_z;
        const f32 d2 = dx * dx + dy * dy + dz * dz;
        if (d2 > radius_sq) {
            radius_sq = d2;
        }
    }
    bounds.radius = sqrtf(radius_sq);
    return bounds;
}

void model_free(BBR_ModelMesh *mesh) {
    if (mesh == NULL) {
        return;
    }
    free(mesh->vertices);
    free(mesh->indices);
    model_zero(mesh);
}
