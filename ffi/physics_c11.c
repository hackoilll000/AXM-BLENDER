#include "physics_c11.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void axm_phys_init(axm_physics_world* w) {
    memset(w, 0, sizeof(*w));
    w->floor_y = 0.0f;
    w->gravity = axm_v3(0.0f, -18.0f, 0.0f);
}

void axm_phys_free(axm_physics_world* w) {
    if (!w) return;
    free(w->bodies);
    memset(w, 0, sizeof(*w));
}

int axm_phys_add_body(axm_physics_world* w, const axm_rigid_body* b) {
    if (w->body_count >= w->body_cap) {
        int nc = w->body_cap ? w->body_cap * 2 : 32;
        w->bodies = (axm_rigid_body*)realloc(w->bodies, (size_t)nc * sizeof(axm_rigid_body));
        w->body_cap = nc;
    }
    int id = w->body_count++;
    w->bodies[id] = *b;
    return id;
}

void axm_phys_step(axm_physics_world* w, float dt, int substeps) {
    if (!w || w->body_count <= 0) return;
    if (substeps < 4) substeps = 4;
    float h = dt / (float)substeps;
    for (int s = 0; s < substeps; ++s) {
        for (int i = 0; i < w->body_count; ++i) {
            axm_rigid_body* b = &w->bodies[i];
            if (b->mass <= 0.0f || b->sleeping) continue;
            b->vel = axm_v3_add(b->vel, axm_v3_scale(w->gravity, h));
            b->pos = axm_v3_add(b->pos, axm_v3_scale(b->vel, h));
            b->rot_deg = axm_v3_add(b->rot_deg, axm_v3_scale(b->ang_vel, h));

            float min_y = w->floor_y + b->half_h;
            if (b->pos.y < min_y) {
                float speed = fabsf(b->vel.y);
                b->pos.y = min_y;
                if (speed > 1.2f) {
                    b->impact_count++;
                    w->total_impacts++;
                    if (speed > w->last_impact_speed) w->last_impact_speed = speed;
                    if (b->shatter_on_impact && !b->shattered && speed > 5.0f) {
                        b->shattered = 1;
                        w->shatter_events++;
                    }
                    b->vel.y = speed * b->restitution;
                } else {
                    /* Resting contact stabilization — zero jitter/sinking */
                    b->vel.y = 0.0f;
                    b->vel.x *= (1.0f - b->friction * 0.2f);
                    b->vel.z *= (1.0f - b->friction * 0.2f);
                    b->ang_vel = axm_v3_scale(b->ang_vel, 0.85f);
                    if (axm_v3_len2(b->vel) < 0.002f) b->sleeping = 1;
                }
            }
        }
        /* Pairwise impulse solver */
        for (int i = 0; i < w->body_count; ++i) {
            for (int j = i + 1; j < w->body_count; ++j) {
                axm_rigid_body* a = &w->bodies[i];
                axm_rigid_body* b = &w->bodies[j];
                if (a->mass <= 0.0f && b->mass <= 0.0f) continue;
                axm_vec3 d = axm_v3_sub(b->pos, a->pos);
                float dist = axm_v3_len(d);
                float min_d = a->radius + b->radius;
                if (dist > 1e-5f && dist < min_d) {
                    axm_vec3 n = axm_v3_scale(d, 1.0f / dist);
                    float pen = min_d - dist;
                    float ia = a->mass > 0.0f ? (1.0f / a->mass) : 0.0f;
                    float ib = b->mass > 0.0f ? (1.0f / b->mass) : 0.0f;
                    float inv_sum = ia + ib;
                    if (inv_sum <= 1e-6f) continue;
                    a->pos = axm_v3_sub(a->pos, axm_v3_scale(n, pen * (ia / inv_sum)));
                    b->pos = axm_v3_add(b->pos, axm_v3_scale(n, pen * (ib / inv_sum)));
                    float vn = axm_v3_dot(axm_v3_sub(b->vel, a->vel), n);
                    if (vn < 0.0f) {
                        float e = axm_minf(a->restitution, b->restitution);
                        float jimp = -(1.0f + e) * vn / inv_sum;
                        a->vel = axm_v3_sub(a->vel, axm_v3_scale(n, jimp * ia));
                        b->vel = axm_v3_add(b->vel, axm_v3_scale(n, jimp * ib));
                        a->sleeping = 0; b->sleeping = 0;
                        w->total_impacts++;
                    }
                }
            }
        }
    }
}

axm_cloth axm_cloth_create(int cols, int rows, float width, float height, axm_vec3 origin) {
    axm_cloth c;
    memset(&c, 0, sizeof(c));
    c.cols = cols < 4 ? 4 : cols;
    c.rows = rows < 4 ? 4 : rows;
    c.width = width;
    c.height = height;
    c.rest_dx = width / (float)(c.cols - 1);
    c.rest_dy = height / (float)(c.rows - 1);
    size_t n = (size_t)c.cols * (size_t)c.rows;
    c.pos = (axm_vec3*)calloc(n, sizeof(axm_vec3));
    c.prev = (axm_vec3*)calloc(n, sizeof(axm_vec3));
    c.pinned = (uint8_t*)calloc(n, sizeof(uint8_t));
    for (int r = 0; r < c.rows; ++r) {
        for (int col = 0; col < c.cols; ++col) {
            size_t id = (size_t)(r * c.cols + col);
            axm_vec3 p = axm_v3(origin.x + (float)col * c.rest_dx, origin.y - (float)r * c.rest_dy, origin.z);
            c.pos[id] = p;
            c.prev[id] = p;
            if (col == 0) c.pinned[id] = 1u; /* left edge pinned like a banner */
        }
    }
    return c;
}

void axm_cloth_free(axm_cloth* c) {
    if (!c) return;
    free(c->pos); free(c->prev); free(c->pinned);
    memset(c, 0, sizeof(*c));
}

static void solve_dist(axm_cloth* c, int a, int b, float rest) {
    axm_vec3 d = axm_v3_sub(c->pos[b], c->pos[a]);
    float len = axm_v3_len(d);
    if (len < 1e-6f) return;
    float diff = (len - rest) / len;
    if (!c->pinned[a] && !c->pinned[b]) {
        axm_vec3 corr = axm_v3_scale(d, 0.5f * diff);
        c->pos[a] = axm_v3_add(c->pos[a], corr);
        c->pos[b] = axm_v3_sub(c->pos[b], corr);
    } else if (c->pinned[a] && !c->pinned[b]) {
        c->pos[b] = axm_v3_sub(c->pos[b], axm_v3_scale(d, diff));
    } else if (!c->pinned[a] && c->pinned[b]) {
        c->pos[a] = axm_v3_add(c->pos[a], axm_v3_scale(d, diff));
    }
}

void axm_cloth_step(axm_cloth* c, float dt, axm_vec3 wind, float t) {
    if (!c || !c->pos) return;
    int n = c->cols * c->rows;
    float dt2 = dt * dt;
    for (int i = 0; i < n; ++i) {
        if (c->pinned[i]) continue;
        axm_vec3 vel = axm_v3_scale(axm_v3_sub(c->pos[i], c->prev[i]), 0.985f);
        c->prev[i] = c->pos[i];
        float flutter = sinf(t * 6.5f + c->pos[i].x * 1.4f + c->pos[i].y * 0.8f) * 2.6f;
        axm_vec3 acc = axm_v3(wind.x, wind.y - 9.81f, wind.z + flutter);
        c->pos[i] = axm_v3_add(axm_v3_add(c->pos[i], vel), axm_v3_scale(acc, dt2));
    }
    for (int it = 0; it < 4; ++it) {
        for (int r = 0; r < c->rows; ++r) {
            for (int col = 0; col < c->cols; ++col) {
                int id = r * c->cols + col;
                if (col + 1 < c->cols) solve_dist(c, id, id + 1, c->rest_dx);
                if (r + 1 < c->rows) solve_dist(c, id, id + c->cols, c->rest_dy);
            }
        }
    }
}

axm_mesh axm_cloth_to_mesh(const axm_cloth* c) {
    axm_mesh m;
    axm_mesh_init(&m, "VerletCloth");
    for (int r = 0; r < c->rows; ++r) {
        for (int col = 0; col < c->cols; ++col) {
            axm_vec2 uv = { (float)col / (float)(c->cols - 1), (float)r / (float)(c->rows - 1) };
            axm_mesh_add_vert(&m, c->pos[r * c->cols + col], axm_v3(0.0f, 0.0f, 1.0f), uv);
        }
    }
    for (int r = 0; r < c->rows - 1; ++r) {
        for (int col = 0; col < c->cols - 1; ++col) {
            uint32_t a = (uint32_t)(r * c->cols + col);
            uint32_t b = a + 1u;
            uint32_t cc = (uint32_t)((r + 1) * c->cols + col + 1);
            uint32_t d = (uint32_t)((r + 1) * c->cols + col);
            axm_mesh_add_tri(&m, a, d, cc);
            axm_mesh_add_tri(&m, a, cc, b);
        }
    }
    axm_mesh_recompute_normals_bounds(&m);
    m.mat.albedo = axm_v3(0.92f, 0.36f, 0.14f);
    m.mat.roughness = 0.72f;
    return m;
}
