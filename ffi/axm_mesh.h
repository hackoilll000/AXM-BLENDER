#ifndef AXM_MESH_H
#define AXM_MESH_H

#include "axm_math.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    axm_vec3 albedo;
    float metallic;
    float roughness;
    float clearcoat;
    float transmission;
    float ior;
    axm_vec3 emission;
    float emission_strength;
    float subsurface;
    axm_vec3 subsurface_color;
} axm_material;

typedef struct {
    uint32_t v0, v1, v2;
} axm_tri;

typedef struct {
    char name[64];
    axm_vec3* pos;
    axm_vec3* norm;
    axm_vec2* uv;
    axm_tri* tris;
    uint32_t vert_count;
    uint32_t vert_cap;
    uint32_t tri_count;
    uint32_t tri_cap;
    axm_aabb bounds;
    axm_material mat;
} axm_mesh;

typedef struct {
    int vert_count;
    int tri_count;
    int open_edges;
    int non_manifold_edges;
    int is_manifold;
    int is_watertight;
} axm_topology;

typedef struct {
    axm_mesh* shards;
    int count;
} axm_fracture_set;

axm_material axm_mat_default(void);
void axm_mesh_init(axm_mesh* m, const char* name);
void axm_mesh_free(axm_mesh* m);
uint32_t axm_mesh_add_vert(axm_mesh* m, axm_vec3 p, axm_vec3 n, axm_vec2 uv);
void axm_mesh_add_tri(axm_mesh* m, uint32_t a, uint32_t b, uint32_t c);
void axm_mesh_recompute_normals_bounds(axm_mesh* m);
void axm_mesh_transform(axm_mesh* m, axm_mat4 xform);
void axm_mesh_ground(axm_mesh* m);
void axm_mesh_append(axm_mesh* dst, const axm_mesh* src, axm_mat4 xform);

/* Primitives (watertight) */
axm_mesh axm_make_box(float w, float h, float d);
axm_mesh axm_make_sphere(float r, int segs, int rings);
axm_mesh axm_make_cylinder(float r, float h, int segs);
axm_mesh axm_make_cone(float r_bot, float r_top, float h, int segs);
axm_mesh axm_make_torus(float R, float r, int maj_segs, int min_segs);
axm_mesh axm_make_plane(float w, float d, int sub_x, int sub_z);

/* Watertight 3D Extruded Text (beveled geometric font glyphs) */
axm_mesh axm_make_text3d(const char* text, float scale, float depth);

/* SDF Smooth-Union / CSG Surface Extractor (marching tetrahedra — watertight & fast) */
axm_mesh axm_make_sdf_smooth_union(float r1, float r2, float sep, float k, int res);

/* Voronoi 3D shard fracture (generates watertight convex shard meshes) */
axm_fracture_set axm_fracture_voronoi(const axm_mesh* src, int num_shards, uint32_t seed);
void axm_fracture_free(axm_fracture_set* fs);

/* Topology & Exporters */
axm_topology axm_check_topology(const axm_mesh* m);
int axm_export_obj(const axm_mesh* m, const char* path);
int axm_export_stl(const axm_mesh* m, const char* path);
int axm_export_glb(const axm_mesh* m, const char* path);

#ifdef __cplusplus
}
#endif

#endif
