#ifndef AXM_PHYSICS_C11_H
#define AXM_PHYSICS_C11_H

#include "axm_math.h"
#include "axm_mesh.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    char name[48];
    axm_vec3 pos;
    axm_vec3 vel;
    axm_vec3 rot_deg;
    axm_vec3 ang_vel;
    float radius;
    float half_h;
    float mass;
    float restitution;
    float friction;
    int shatter_on_impact;
    int shattered;
    int sleeping;
    int impact_count;
} axm_rigid_body;

typedef struct {
    int cols, rows;
    float width, height;
    axm_vec3* pos;
    axm_vec3* prev;
    uint8_t* pinned;
    float rest_dx, rest_dy;
} axm_cloth;

typedef struct {
    axm_rigid_body* bodies;
    int body_count;
    int body_cap;
    float floor_y;
    axm_vec3 gravity;
    int total_impacts;
    int shatter_events;
    float last_impact_speed;
} axm_physics_world;

void axm_phys_init(axm_physics_world* w);
void axm_phys_free(axm_physics_world* w);
int axm_phys_add_body(axm_physics_world* w, const axm_rigid_body* b);
void axm_phys_step(axm_physics_world* w, float dt, int substeps);

axm_cloth axm_cloth_create(int cols, int rows, float width, float height, axm_vec3 origin);
void axm_cloth_free(axm_cloth* c);
void axm_cloth_step(axm_cloth* c, float dt, axm_vec3 wind, float t);
axm_mesh axm_cloth_to_mesh(const axm_cloth* c);

#ifdef __cplusplus
}
#endif

#endif
