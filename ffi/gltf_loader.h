#ifndef AXM_GLTF_LOADER_H
#define AXM_GLTF_LOADER_H

#include "axm_math.h"
#include "axm_mesh.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AXM_ANIM_STEP = 0,
    AXM_ANIM_LINEAR = 1,
    AXM_ANIM_CUBICSPLINE = 2
} axm_anim_interp;

typedef struct {
    axm_mesh mesh;
    uint16_t* joints;    /* 4 per vertex */
    float* weights;      /* 4 per vertex */
    axm_vec3* morph_pos; /* morph target 0 deltas (1 per vertex) */
    axm_vec3* skinned_pos;
    int joint_count;
    axm_mat4* inv_bind;
    axm_mat4* local_xform;
    axm_mat4* global_xform;
    int* parent;
    float duration_sec;
    axm_anim_interp interp;
    float morph_weight;
    int valid;
} axm_gltf_rig;

typedef struct {
    int loaded;
    int vert_count;
    int tri_count;
    int joint_count;
    int frames_evaluated;
    float max_vertex_displacement;
    float skin_ms;
    axm_aabb bounds_start;
    axm_aabb bounds_end;
} axm_gltf_test_report;

/* Parse binary glTF 2.0 (.glb) header & JSON/BIN chunks cleanly (zero external deps). */
int axm_gltf_load_glb(const char* path, axm_gltf_rig* out);
void axm_gltf_free(axm_gltf_rig* rig);

/* Evaluate skeletal animation (STEP/LINEAR/CUBICSPLINE + morph blend) at time t_sec. */
void axm_gltf_evaluate_skin(axm_gltf_rig* rig, float t_sec, float morph_weight);

/* Generate a valid rigged 2-bone .glb fixture on disk and run deterministic 30-frame skinning test. */
axm_gltf_test_report axm_gltf_run_self_test(const char* fixture_path);

#ifdef __cplusplus
}
#endif

#endif
