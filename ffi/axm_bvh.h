#ifndef AXM_BVH_H
#define AXM_BVH_H

#include "axm_math.h"
#include "axm_mesh.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    axm_aabb bounds;
    uint32_t left_or_first;
    uint32_t tri_count; /* >0 => leaf */
} axm_bvh_node;

typedef struct {
    axm_vec3 v0, e1, e2;
    axm_vec3 n0, n1, n2;
    axm_aabb bounds;
    axm_vec3 centroid;
    int mat_id;
} axm_bvh_tri;

typedef struct {
    axm_bvh_node* nodes;
    uint32_t node_count;
    uint32_t node_cap;
    axm_bvh_tri* tris;
    uint32_t* indices;
    uint32_t tri_count;
} axm_bvh;

typedef struct {
    int hit;
    float t;
    axm_vec3 pos;
    axm_vec3 normal;
    int mat_id;
    uint32_t tri_idx;
} axm_hit;

void axm_bvh_init(axm_bvh* bvh);
void axm_bvh_free(axm_bvh* bvh);
void axm_bvh_add_mesh(axm_bvh* bvh, const axm_mesh* m, int mat_id);
void axm_bvh_build(axm_bvh* bvh);
axm_hit axm_bvh_trace(const axm_bvh* bvh, axm_ray r, float t_max);
int axm_bvh_occluded(const axm_bvh* bvh, axm_ray r, float t_max);

#ifdef __cplusplus
}
#endif

#endif
