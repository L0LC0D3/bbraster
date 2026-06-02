#ifndef BBR_MODEL_LOADER_H
#define BBR_MODEL_LOADER_H

#include "bbraster.h"

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct BBR_ModelMesh {
    BBR_Vertex3D *vertices;
    u32 vertex_count;
    u32 *indices;
    u32 index_count;
} BBR_ModelMesh;

typedef struct BBR_ModelBounds {
    f32 min_x;
    f32 min_y;
    f32 min_z;
    f32 max_x;
    f32 max_y;
    f32 max_z;
    f32 center_x;
    f32 center_y;
    f32 center_z;
    f32 radius;
} BBR_ModelBounds;

BBR_ModelBounds model_compute_bounds(const BBR_Vertex3D *vertices, u32 vertex_count);

bool model_load_obj(const char *path, BBR_ModelMesh *out_mesh);
void model_free(BBR_ModelMesh *mesh);

#if defined(__cplusplus)
}
#endif

#endif
