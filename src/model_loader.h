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

bool model_load_obj(const char *path, BBR_ModelMesh *out_mesh);
void model_free(BBR_ModelMesh *mesh);

#if defined(__cplusplus)
}
#endif

#endif
