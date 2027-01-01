#ifndef AXM_SPH_SIMD_H
#define AXM_SPH_SIMD_H

#include "axm_math.h"
#include "axm_mesh.h"
#include "axm_pool.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AXM_FLUID_WATER = 0,
    AXM_FLUID_LAVA = 1,
    AXM_FLUID_HONEY = 2,
    AXM_FLUID_MERCURY = 3
} axm_fluid_preset;

typedef struct {
    int count;
    float smoothing_h;
    float rest_density;
    float stiffness;
    float viscosity;
    float surface_tension;
    float mass;
    float dt;
    axm_vec3 gravity;
    axm_vec3 domain_min;
    axm_vec3 domain_max;
    axm_fluid_preset preset;

    /* SoA layout for SIMD-friendly SPH updates */
    float *px, *py, *pz;
    float *vx, *vy, *vz;
    float *fx, *fy, *fz;
    float *density;
    float *pressure;

    /* Uniform spatial hash grid */
    int hash_size;
    int* cell_head;
    int* next_particle;
} axm_sph_system;

axm_sph_system* axm_sph_create(int count, axm_fluid_preset preset);
void axm_sph_free(axm_sph_system* s);
void axm_sph_reset_splash(axm_sph_system* s);
void axm_sph_step(axm_sph_system* s, axm_pool* pool);
axm_fluid_preset axm_sph_parse_preset(const char* name);
const char* axm_sph_preset_name(axm_fluid_preset p);

/* Fast surface reconstruction mesh for OBJ/GLB export */
axm_mesh axm_sph_extract_mesh(const axm_sph_system* s, int max_particles);

#ifdef __cplusplus
}
#endif

#endif
