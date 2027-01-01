#include "sph_simd.h"

#include <stdlib.h>
#include <string.h>

axm_fluid_preset axm_sph_parse_preset(const char* name) {
    if (!name) return AXM_FLUID_WATER;
    if (strcmp(name, "lava") == 0) return AXM_FLUID_LAVA;
    if (strcmp(name, "honey") == 0) return AXM_FLUID_HONEY;
    if (strcmp(name, "mercury") == 0) return AXM_FLUID_MERCURY;
    return AXM_FLUID_WATER;
}

const char* axm_sph_preset_name(axm_fluid_preset p) {
    switch (p) {
        case AXM_FLUID_LAVA: return "lava";
        case AXM_FLUID_HONEY: return "honey";
        case AXM_FLUID_MERCURY: return "mercury";
        default: return "water";
    }
}

static uint32_t cell_hash(int cx, int cy, int cz, int mask) {
    uint32_t h = ((uint32_t)cx * 73856093u) ^ ((uint32_t)cy * 19349663u) ^ ((uint32_t)cz * 83492791u);
    return h & (uint32_t)mask;
}

axm_sph_system* axm_sph_create(int count, axm_fluid_preset preset) {
    if (count < 16) count = 16;
    axm_sph_system* s = (axm_sph_system*)calloc(1, sizeof(axm_sph_system));
    if (!s) return NULL;
    s->count = count;
    s->preset = preset;
    s->smoothing_h = 0.24f;
    s->mass = 0.02f;
    s->dt = 0.012f;
    s->gravity = axm_v3(0.0f, -9.81f, 0.0f);
    s->domain_min = axm_v3(-2.6f, 0.0f, -2.6f);
    s->domain_max = axm_v3( 2.6f, 5.5f,  2.6f);

    switch (preset) {
        case AXM_FLUID_LAVA:
            s->rest_density = 2400.0f; s->stiffness = 22.0f; s->viscosity = 4.5f; s->surface_tension = 0.08f; break;
        case AXM_FLUID_HONEY:
            s->rest_density = 1420.0f; s->stiffness = 18.0f; s->viscosity = 7.2f; s->surface_tension = 0.06f; break;
        case AXM_FLUID_MERCURY:
            s->rest_density = 13500.0f; s->stiffness = 40.0f; s->viscosity = 0.4f; s->surface_tension = 0.35f; break;
        default:
            s->rest_density = 1000.0f; s->stiffness = 28.0f; s->viscosity = 0.25f; s->surface_tension = 0.05f; break;
    }

    size_t n = (size_t)count;
    s->px = (float*)calloc(n, sizeof(float));
    s->py = (float*)calloc(n, sizeof(float));
    s->pz = (float*)calloc(n, sizeof(float));
    s->vx = (float*)calloc(n, sizeof(float));
    s->vy = (float*)calloc(n, sizeof(float));
    s->vz = (float*)calloc(n, sizeof(float));
    s->fx = (float*)calloc(n, sizeof(float));
    s->fy = (float*)calloc(n, sizeof(float));
    s->fz = (float*)calloc(n, sizeof(float));
    s->density = (float*)calloc(n, sizeof(float));
    s->pressure = (float*)calloc(n, sizeof(float));

    int hsz = 16384;
    while (hsz < count * 2) hsz *= 2;
    s->hash_size = hsz;
    s->cell_head = (int*)malloc((size_t)hsz * sizeof(int));
    s->next_particle = (int*)malloc(n * sizeof(int));

    if (!s->px || !s->py || !s->pz || !s->vx || !s->vy || !s->vz ||
        !s->fx || !s->fy || !s->fz || !s->density || !s->pressure ||
        !s->cell_head || !s->next_particle) {
        axm_sph_free(s);
        return NULL;
    }

    axm_sph_reset_splash(s);
    return s;
}

void axm_sph_free(axm_sph_system* s) {
    if (!s) return;
    free(s->px); free(s->py); free(s->pz);
    free(s->vx); free(s->vy); free(s->vz);
    free(s->fx); free(s->fy); free(s->fz);
    free(s->density); free(s->pressure);
    free(s->cell_head); free(s->next_particle);
    free(s);
}

void axm_sph_reset_splash(axm_sph_system* s) {
    int side = (int)cbrtf((float)s->count);
    if (side < 2) side = 2;
    float sp = s->smoothing_h * 0.62f;
    uint64_t rng = 0x50484655ULL;
    for (int i = 0; i < s->count; ++i) {
        int ix = i % side;
        int iz = (i / side) % side;
        int iy = i / (side * side);
        s->px[i] = ((float)ix - (float)side * 0.5f) * sp + (axm_randf(&rng) - 0.5f) * 0.02f;
        s->py[i] = 1.15f + (float)iy * sp;
        s->pz[i] = ((float)iz - (float)side * 0.5f) * sp + (axm_randf(&rng) - 0.5f) * 0.02f;
        s->vx[i] = (axm_randf(&rng) - 0.5f) * 0.8f;
        s->vy[i] = -1.2f;
        s->vz[i] = (axm_randf(&rng) - 0.5f) * 0.8f;
    }
}

typedef struct {
    axm_sph_system* s;
    float h, h2, inv_h;
    float poly6, spiky_grad, visc_lap;
} sph_ctx;

static void sph_density_job(int i, int worker_idx, void* ud) {
    (void)worker_idx;
    sph_ctx* c = (sph_ctx*)ud;
    axm_sph_system* s = c->s;
    int mask = s->hash_size - 1;
    float px = s->px[i], py = s->py[i], pz = s->pz[i];
    int cx = (int)floorf(px * c->inv_h);
    int cy = (int)floorf(py * c->inv_h);
    int cz = (int)floorf(pz * c->inv_h);

    float rho = 0.0f;
    int visited = 0;
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                int j = s->cell_head[cell_hash(cx + dx, cy + dy, cz + dz, mask)];
                while (j >= 0 && visited < 48) {
                    float rx = px - s->px[j];
                    float ry = py - s->py[j];
                    float rz = pz - s->pz[j];
                    float r2 = rx*rx + ry*ry + rz*rz;
                    if (r2 < c->h2) {
                        float diff = c->h2 - r2;
                        rho += s->mass * c->poly6 * diff * diff * diff;
                        visited++;
                    }
                    j = s->next_particle[j];
                }
            }
        }
    }
    if (rho < s->rest_density * 0.1f) rho = s->rest_density * 0.1f;
    s->density[i] = rho;
    s->pressure[i] = s->stiffness * (rho - s->rest_density);
}

static void sph_force_job(int i, int worker_idx, void* ud) {
    (void)worker_idx;
    sph_ctx* c = (sph_ctx*)ud;
    axm_sph_system* s = c->s;
    int mask = s->hash_size - 1;
    float px = s->px[i], py = s->py[i], pz = s->pz[i];
    float vx = s->vx[i], vy = s->vy[i], vz = s->vz[i];
    float pi = s->pressure[i];
    int cx = (int)floorf(px * c->inv_h);
    int cy = (int)floorf(py * c->inv_h);
    int cz = (int)floorf(pz * c->inv_h);

    float fx = 0.0f, fy = 0.0f, fz = 0.0f;
    int visited = 0;
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                int j = s->cell_head[cell_hash(cx + dx, cy + dy, cz + dz, mask)];
                while (j >= 0 && visited < 48) {
                    if (j != i) {
                        float rx = px - s->px[j];
                        float ry = py - s->py[j];
                        float rz = pz - s->pz[j];
                        float r2 = rx*rx + ry*ry + rz*rz;
                        if (r2 > 1e-8f && r2 < c->h2) {
                            float r = sqrtf(r2);
                            float inv_r = 1.0f / r;
                            float hr = c->h - r;
                            float rho_j = s->density[j];
                            float fpress = -s->mass * (pi + s->pressure[j]) * 0.5f / rho_j * c->spiky_grad * hr * hr;
                            fx += fpress * rx * inv_r;
                            fy += fpress * ry * inv_r;
                            fz += fpress * rz * inv_r;

                            float fvisc = s->viscosity * s->mass / rho_j * c->visc_lap * hr;
                            fx += fvisc * (s->vx[j] - vx);
                            fy += fvisc * (s->vy[j] - vy);
                            fz += fvisc * (s->vz[j] - vz);

                            /* Simple cohesive surface tension force */
                            float fst = -s->surface_tension * hr;
                            fx += fst * rx * inv_r;
                            fy += fst * ry * inv_r;
                            fz += fst * rz * inv_r;
                            visited++;
                        }
                    }
                    j = s->next_particle[j];
                }
            }
        }
    }
    s->fx[i] = fx + s->gravity.x * s->density[i];
    s->fy[i] = fy + s->gravity.y * s->density[i];
    s->fz[i] = fz + s->gravity.z * s->density[i];
}

void axm_sph_step(axm_sph_system* s, axm_pool* pool) {
    if (!s || s->count <= 0) return;
    float h = s->smoothing_h;
    float h2 = h * h;
    float h6 = h2 * h2 * h2;
    float h9 = h6 * h2 * h;
    sph_ctx ctx;
    ctx.s = s;
    ctx.h = h;
    ctx.h2 = h2;
    ctx.inv_h = 1.0f / h;
    ctx.poly6 = 315.0f / (64.0f * (float)M_PI * h9);
    ctx.spiky_grad = -45.0f / ((float)M_PI * h6);
    ctx.visc_lap = 45.0f / ((float)M_PI * h6);

    /* Rebuild spatial hash grid */
    int mask = s->hash_size - 1;
    memset(s->cell_head, -1, (size_t)s->hash_size * sizeof(int));
    for (int i = 0; i < s->count; ++i) {
        int cx = (int)floorf(s->px[i] * ctx.inv_h);
        int cy = (int)floorf(s->py[i] * ctx.inv_h);
        int cz = (int)floorf(s->pz[i] * ctx.inv_h);
        uint32_t slot = cell_hash(cx, cy, cz, mask);
        s->next_particle[i] = s->cell_head[slot];
        s->cell_head[slot] = i;
    }

    axm_pool_parallel_for(pool, s->count, 64, sph_density_job, &ctx);
    axm_pool_parallel_for(pool, s->count, 64, sph_force_job, &ctx);

    float dt = s->dt;
    float damp = 0.45f;
    for (int i = 0; i < s->count; ++i) {
        float inv_rho = 1.0f / axm_maxf(s->density[i], 1.0f);
        s->vx[i] = axm_clampf(s->vx[i] + s->fx[i] * inv_rho * dt, -14.0f, 14.0f);
        s->vy[i] = axm_clampf(s->vy[i] + s->fy[i] * inv_rho * dt, -14.0f, 14.0f);
        s->vz[i] = axm_clampf(s->vz[i] + s->fz[i] * inv_rho * dt, -14.0f, 14.0f);
        s->px[i] += s->vx[i] * dt;
        s->py[i] += s->vy[i] * dt;
        s->pz[i] += s->vz[i] * dt;

        /* Boundary box collisions */
        if (s->px[i] < s->domain_min.x) { s->px[i] = s->domain_min.x; s->vx[i] = -s->vx[i] * damp; }
        if (s->px[i] > s->domain_max.x) { s->px[i] = s->domain_max.x; s->vx[i] = -s->vx[i] * damp; }
        if (s->py[i] < s->domain_min.y) { s->py[i] = s->domain_min.y; s->vy[i] = -s->vy[i] * damp; s->vx[i] *= 0.96f; s->vz[i] *= 0.96f; }
        if (s->py[i] > s->domain_max.y) { s->py[i] = s->domain_max.y; s->vy[i] = -s->vy[i] * damp; }
        if (s->pz[i] < s->domain_min.z) { s->pz[i] = s->domain_min.z; s->vz[i] = -s->vz[i] * damp; }
        if (s->pz[i] > s->domain_max.z) { s->pz[i] = s->domain_max.z; s->vz[i] = -s->vz[i] * damp; }
    }
}

axm_mesh axm_sph_extract_mesh(const axm_sph_system* s, int max_particles) {
    axm_mesh out;
    axm_mesh_init(&out, "SPHFluidSurface");
    if (!s || s->count == 0) return out;
    int step = 1;
    if (max_particles > 0 && s->count > max_particles) step = (s->count + max_particles - 1) / max_particles;
    axm_mesh drop = axm_make_sphere(s->smoothing_h * 0.65f, 8, 5);
    for (int i = 0; i < s->count; i += step) {
        axm_mat4 xf = axm_mat4_id();
        xf.m[12] = s->px[i];
        xf.m[13] = s->py[i];
        xf.m[14] = s->pz[i];
        axm_mesh_append(&out, &drop, xf);
    }
    axm_mesh_free(&drop);
    if (s->preset == AXM_FLUID_LAVA) {
        out.mat.albedo = axm_v3(1.0f, 0.28f, 0.05f);
        out.mat.emission = axm_v3(1.0f, 0.35f, 0.04f);
        out.mat.emission_strength = 4.0f;
        out.mat.roughness = 0.45f;
    } else if (s->preset == AXM_FLUID_HONEY) {
        out.mat.albedo = axm_v3(0.92f, 0.62f, 0.12f);
        out.mat.roughness = 0.12f;
        out.mat.transmission = 0.65f;
    } else if (s->preset == AXM_FLUID_MERCURY) {
        out.mat.albedo = axm_v3(0.88f, 0.90f, 0.94f);
        out.mat.metallic = 1.0f;
        out.mat.roughness = 0.05f;
    } else {
        out.mat.albedo = axm_v3(0.14f, 0.56f, 0.92f);
        out.mat.roughness = 0.06f;
        out.mat.transmission = 0.80f;
        out.mat.ior = 1.333f;
    }
    return out;
}
