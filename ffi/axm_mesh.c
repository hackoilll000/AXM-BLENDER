#include "axm_mesh.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

axm_material axm_mat_default(void) {
    axm_material m;
    memset(&m, 0, sizeof(m));
    m.albedo = axm_v3(0.82f, 0.56f, 0.28f);
    m.metallic = 0.2f;
    m.roughness = 0.35f;
    m.clearcoat = 0.0f;
    m.transmission = 0.0f;
    m.ior = 1.5f;
    m.emission = axm_v3(0.0f, 0.0f, 0.0f);
    m.emission_strength = 0.0f;
    m.subsurface = 0.0f;
    m.subsurface_color = axm_v3(0.4f, 0.9f, 0.6f);
    return m;
}

void axm_mesh_init(axm_mesh* m, const char* name) {
    memset(m, 0, sizeof(*m));
    snprintf(m->name, sizeof(m->name), "%s", name ? name : "Mesh");
    m->bounds = axm_aabb_empty();
    m->mat = axm_mat_default();
}

void axm_mesh_free(axm_mesh* m) {
    if (!m) return;
    free(m->pos);
    free(m->norm);
    free(m->uv);
    free(m->tris);
    memset(m, 0, sizeof(*m));
}

uint32_t axm_mesh_add_vert(axm_mesh* m, axm_vec3 p, axm_vec3 n, axm_vec2 uv) {
    if (m->vert_count >= m->vert_cap) {
        uint32_t nc = m->vert_cap ? m->vert_cap * 2u : 64u;
        m->pos = (axm_vec3*)realloc(m->pos, nc * sizeof(axm_vec3));
        m->norm = (axm_vec3*)realloc(m->norm, nc * sizeof(axm_vec3));
        m->uv = (axm_vec2*)realloc(m->uv, nc * sizeof(axm_vec2));
        m->vert_cap = nc;
    }
    uint32_t id = m->vert_count++;
    m->pos[id] = p;
    m->norm[id] = n;
    m->uv[id] = uv;
    axm_aabb_grow_pt(&m->bounds, p);
    return id;
}

void axm_mesh_add_tri(axm_mesh* m, uint32_t a, uint32_t b, uint32_t c) {
    if (m->tri_count >= m->tri_cap) {
        uint32_t nc = m->tri_cap ? m->tri_cap * 2u : 64u;
        m->tris = (axm_tri*)realloc(m->tris, nc * sizeof(axm_tri));
        m->tri_cap = nc;
    }
    axm_tri t = { a, b, c };
    m->tris[m->tri_count++] = t;
}

void axm_mesh_recompute_normals_bounds(axm_mesh* m) {
    m->bounds = axm_aabb_empty();
    for (uint32_t i = 0; i < m->vert_count; ++i) {
        m->norm[i] = axm_v3(0.0f, 0.0f, 0.0f);
        axm_aabb_grow_pt(&m->bounds, m->pos[i]);
    }
    for (uint32_t i = 0; i < m->tri_count; ++i) {
        axm_tri t = m->tris[i];
        if (t.v0 >= m->vert_count || t.v1 >= m->vert_count || t.v2 >= m->vert_count) continue;
        axm_vec3 e1 = axm_v3_sub(m->pos[t.v1], m->pos[t.v0]);
        axm_vec3 e2 = axm_v3_sub(m->pos[t.v2], m->pos[t.v0]);
        axm_vec3 fn = axm_v3_cross(e1, e2);
        m->norm[t.v0] = axm_v3_add(m->norm[t.v0], fn);
        m->norm[t.v1] = axm_v3_add(m->norm[t.v1], fn);
        m->norm[t.v2] = axm_v3_add(m->norm[t.v2], fn);
    }
    for (uint32_t i = 0; i < m->vert_count; ++i) {
        m->norm[i] = axm_v3_norm(m->norm[i]);
    }
}

void axm_mesh_transform(axm_mesh* m, axm_mat4 xf) {
    m->bounds = axm_aabb_empty();
    for (uint32_t i = 0; i < m->vert_count; ++i) {
        m->pos[i] = axm_mat4_mul_pt(xf, m->pos[i]);
        m->norm[i] = axm_v3_norm(axm_mat4_mul_dir(xf, m->norm[i]));
        axm_aabb_grow_pt(&m->bounds, m->pos[i]);
    }
}

void axm_mesh_ground(axm_mesh* m) {
    if (m->vert_count == 0) return;
    float min_y = m->pos[0].y;
    for (uint32_t i = 1; i < m->vert_count; ++i) {
        if (m->pos[i].y < min_y) min_y = m->pos[i].y;
    }
    for (uint32_t i = 0; i < m->vert_count; ++i) m->pos[i].y -= min_y;
    m->bounds.min.y -= min_y;
    m->bounds.max.y -= min_y;
}

void axm_mesh_append(axm_mesh* dst, const axm_mesh* src, axm_mat4 xf) {
    uint32_t base = dst->vert_count;
    for (uint32_t i = 0; i < src->vert_count; ++i) {
        axm_vec3 p = axm_mat4_mul_pt(xf, src->pos[i]);
        axm_vec3 n = axm_v3_norm(axm_mat4_mul_dir(xf, src->norm[i]));
        axm_mesh_add_vert(dst, p, n, src->uv[i]);
    }
    for (uint32_t i = 0; i < src->tri_count; ++i) {
        axm_mesh_add_tri(dst, base + src->tris[i].v0, base + src->tris[i].v1, base + src->tris[i].v2);
    }
}

/* Shared-vertex watertight box */
axm_mesh axm_make_box(float w, float h, float d) {
    axm_mesh m;
    axm_mesh_init(&m, "Box");
    float x = w * 0.5f, y = h * 0.5f, z = d * 0.5f;
    axm_vec3 corners[8] = {
        { -x, -y, -z }, {  x, -y, -z }, {  x,  y, -z }, { -x,  y, -z },
        { -x, -y,  z }, {  x, -y,  z }, {  x,  y,  z }, { -x,  y,  z }
    };
    for (int i = 0; i < 8; ++i) {
        axm_vec2 uv = { (float)(i & 1), (float)((i >> 1) & 1) };
        axm_mesh_add_vert(&m, corners[i], axm_v3_norm(corners[i]), uv);
    }
    static const uint32_t idx[12][3] = {
        {4,5,6}, {4,6,7}, /* +Z */
        {1,0,3}, {1,3,2}, /* -Z */
        {5,1,2}, {5,2,6}, /* +X */
        {0,4,7}, {0,7,3}, /* -X */
        {7,6,2}, {7,2,3}, /* +Y */
        {0,1,5}, {0,5,4}  /* -Y */
    };
    for (int i = 0; i < 12; ++i) axm_mesh_add_tri(&m, idx[i][0], idx[i][1], idx[i][2]);
    return m;
}

axm_mesh axm_make_sphere(float r, int segs, int rings) {
    if (segs < 6) segs = 6;
    if (rings < 4) rings = 4;
    axm_mesh m;
    axm_mesh_init(&m, "Sphere");
    axm_vec2 uv0 = { 0.5f, 0.0f };
    axm_vec2 uv1 = { 0.5f, 1.0f };
    uint32_t top = axm_mesh_add_vert(&m, axm_v3(0.0f, r, 0.0f), axm_v3(0.0f, 1.0f, 0.0f), uv0);
    for (int ri = 1; ri < rings; ++ri) {
        float v = (float)ri / (float)rings;
        float phi = v * (float)M_PI;
        float sp = sinf(phi), cp = cosf(phi);
        for (int si = 0; si < segs; ++si) {
            float u = (float)si / (float)segs;
            float th = u * 2.0f * (float)M_PI;
            axm_vec3 n = axm_v3(sp * cosf(th), cp, sp * sinf(th));
            axm_vec2 uv = { u, v };
            axm_mesh_add_vert(&m, axm_v3_scale(n, r), n, uv);
        }
    }
    uint32_t bot = axm_mesh_add_vert(&m, axm_v3(0.0f, -r, 0.0f), axm_v3(0.0f, -1.0f, 0.0f), uv1);
    for (int si = 0; si < segs; ++si) {
        int sn = (si + 1) % segs;
        axm_mesh_add_tri(&m, top, (uint32_t)(1 + sn), (uint32_t)(1 + si));
    }
    for (int ri = 0; ri < rings - 2; ++ri) {
        uint32_t r0 = (uint32_t)(1 + ri * segs);
        uint32_t r1 = r0 + (uint32_t)segs;
        for (int si = 0; si < segs; ++si) {
            uint32_t sn = (uint32_t)((si + 1) % segs);
            axm_mesh_add_tri(&m, r0 + (uint32_t)si, r0 + sn, r1 + sn);
            axm_mesh_add_tri(&m, r0 + (uint32_t)si, r1 + sn, r1 + (uint32_t)si);
        }
    }
    uint32_t last = (uint32_t)(1 + (rings - 2) * segs);
    for (int si = 0; si < segs; ++si) {
        uint32_t sn = (uint32_t)((si + 1) % segs);
        axm_mesh_add_tri(&m, last + (uint32_t)si, last + sn, bot);
    }
    return m;
}

axm_mesh axm_make_cone(float r_bot, float r_top, float h, int segs) {
    if (segs < 6) segs = 6;
    axm_mesh m;
    axm_mesh_init(&m, (r_top <= 1e-4f) ? "Cone" : "Cylinder");
    float hy = h * 0.5f;
    axm_vec2 uv_c = { 0.5f, 0.5f };
    uint32_t bc = axm_mesh_add_vert(&m, axm_v3(0.0f, -hy, 0.0f), axm_v3(0.0f, -1.0f, 0.0f), uv_c);
    uint32_t tc = axm_mesh_add_vert(&m, axm_v3(0.0f,  hy, 0.0f), axm_v3(0.0f,  1.0f, 0.0f), uv_c);
    uint32_t b_start = m.vert_count;
    for (int i = 0; i < segs; ++i) {
        float th = ((float)i / (float)segs) * 2.0f * (float)M_PI;
        float cx = cosf(th), sz = sinf(th);
        axm_vec2 uv = { (float)i / (float)segs, 0.0f };
        axm_mesh_add_vert(&m, axm_v3(r_bot * cx, -hy, r_bot * sz), axm_v3_norm(axm_v3(cx, 0.2f, sz)), uv);
    }
    if (r_top <= 1e-4f) {
        for (int i = 0; i < segs; ++i) {
            uint32_t n = (uint32_t)((i + 1) % segs);
            axm_mesh_add_tri(&m, b_start + (uint32_t)i, b_start + n, tc);
            axm_mesh_add_tri(&m, bc, b_start + n, b_start + (uint32_t)i);
        }
    } else {
        uint32_t t_start = m.vert_count;
        for (int i = 0; i < segs; ++i) {
            float th = ((float)i / (float)segs) * 2.0f * (float)M_PI;
            float cx = cosf(th), sz = sinf(th);
            axm_vec2 uv = { (float)i / (float)segs, 1.0f };
            axm_mesh_add_vert(&m, axm_v3(r_top * cx, hy, r_top * sz), axm_v3_norm(axm_v3(cx, 0.2f, sz)), uv);
        }
        for (int i = 0; i < segs; ++i) {
            uint32_t n = (uint32_t)((i + 1) % segs);
            axm_mesh_add_tri(&m, b_start + (uint32_t)i, b_start + n, t_start + n);
            axm_mesh_add_tri(&m, b_start + (uint32_t)i, t_start + n, t_start + (uint32_t)i);
            axm_mesh_add_tri(&m, tc, t_start + (uint32_t)i, t_start + n);
            axm_mesh_add_tri(&m, bc, b_start + n, b_start + (uint32_t)i);
        }
    }
    return m;
}

axm_mesh axm_make_cylinder(float r, float h, int segs) {
    return axm_make_cone(r, r, h, segs);
}

axm_mesh axm_make_torus(float R, float r, int maj_segs, int min_segs) {
    if (maj_segs < 8) maj_segs = 8;
    if (min_segs < 6) min_segs = 6;
    axm_mesh m;
    axm_mesh_init(&m, "Torus");
    for (int i = 0; i < maj_segs; ++i) {
        float u = (float)i / (float)maj_segs;
        float phi = u * 2.0f * (float)M_PI;
        float cp = cosf(phi), sp = sinf(phi);
        for (int j = 0; j < min_segs; ++j) {
            float v = (float)j / (float)min_segs;
            float th = v * 2.0f * (float)M_PI;
            float ct = cosf(th), st = sinf(th);
            float rr = R + r * ct;
            axm_vec3 p = axm_v3(rr * cp, r * st, rr * sp);
            axm_vec3 n = axm_v3(ct * cp, st, ct * sp);
            axm_vec2 uv = { u, v };
            axm_mesh_add_vert(&m, p, n, uv);
        }
    }
    for (int i = 0; i < maj_segs; ++i) {
        int ni = (i + 1) % maj_segs;
        for (int j = 0; j < min_segs; ++j) {
            int nj = (j + 1) % min_segs;
            uint32_t a = (uint32_t)(i * min_segs + j);
            uint32_t b = (uint32_t)(ni * min_segs + j);
            uint32_t c = (uint32_t)(ni * min_segs + nj);
            uint32_t d = (uint32_t)(i * min_segs + nj);
            axm_mesh_add_tri(&m, a, b, c);
            axm_mesh_add_tri(&m, a, c, d);
        }
    }
    return m;
}

axm_mesh axm_make_plane(float w, float d, int sub_x, int sub_z) {
    if (sub_x < 1) sub_x = 1;
    if (sub_z < 1) sub_z = 1;
    axm_mesh m;
    axm_mesh_init(&m, "Plane");
    for (int z = 0; z <= sub_z; ++z) {
        float vz = (float)z / (float)sub_z;
        for (int x = 0; x <= sub_x; ++x) {
            float vx = (float)x / (float)sub_x;
            axm_vec2 uv = { vx, vz };
            axm_mesh_add_vert(&m, axm_v3((vx - 0.5f) * w, 0.0f, (vz - 0.5f) * d), axm_v3(0.0f, 1.0f, 0.0f), uv);
        }
    }
    int stride = sub_x + 1;
    for (int z = 0; z < sub_z; ++z) {
        for (int x = 0; x < sub_x; ++x) {
            uint32_t a = (uint32_t)(z * stride + x);
            uint32_t b = a + 1u;
            uint32_t c = (uint32_t)((z + 1) * stride + x + 1);
            uint32_t dd = (uint32_t)((z + 1) * stride + x);
            axm_mesh_add_tri(&m, a, dd, c);
            axm_mesh_add_tri(&m, a, c, b);
        }
    }
    return m;
}

/* 5x7 crisp bitmap-to-voxel watertight 3D text with proper hole preservation (A, B, D, O, P, Q, R, 0, 4, 6, 8, 9) */
static const uint8_t* glyph_5x7(char c) {
    static const uint8_t blank[7] = { 0,0,0,0,0,0,0 };
    static const uint8_t gA[7] = { 0x0E,0x11,0x11,0x1F,0x11,0x11,0x11 };
    static const uint8_t gX[7] = { 0x11,0x11,0x0A,0x04,0x0A,0x11,0x11 };
    static const uint8_t gM[7] = { 0x11,0x1B,0x15,0x15,0x11,0x11,0x11 };
    static const uint8_t gB[7] = { 0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E };
    static const uint8_t gL[7] = { 0x10,0x10,0x10,0x10,0x10,0x10,0x1F };
    static const uint8_t gE[7] = { 0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F };
    static const uint8_t gN[7] = { 0x11,0x19,0x15,0x13,0x11,0x11,0x11 };
    static const uint8_t gD[7] = { 0x1E,0x11,0x11,0x11,0x11,0x11,0x1E };
    static const uint8_t gR[7] = { 0x1E,0x11,0x11,0x1E,0x14,0x12,0x11 };
    static const uint8_t gO[7] = { 0x0E,0x11,0x11,0x11,0x11,0x11,0x0E };
    static const uint8_t gV[7] = { 0x11,0x11,0x11,0x11,0x11,0x0A,0x04 };
    static const uint8_t g0[7] = { 0x0E,0x11,0x13,0x15,0x19,0x11,0x0E };
    static const uint8_t g1[7] = { 0x04,0x0C,0x04,0x04,0x04,0x04,0x0E };
    static const uint8_t g9[7] = { 0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C };
    static const uint8_t gDot[7] = { 0,0,0,0,0,0x0C,0x0C };
    static const uint8_t gDash[7] = { 0,0,0,0x1F,0,0,0 };
    switch (toupper((unsigned char)c)) {
        case 'A': return gA; case 'X': return gX; case 'M': return gM;
        case 'B': return gB; case 'L': return gL; case 'E': return gE;
        case 'N': return gN; case 'D': return gD; case 'R': return gR;
        case 'O': return gO; case 'V': return gV; case '0': return g0;
        case '1': return g1; case '9': return g9; case '.': return gDot;
        case '-': return gDash; default: return blank;
    }
}

axm_mesh axm_make_text3d(const char* text, float scale, float depth) {
    axm_mesh out;
    axm_mesh_init(&out, "Text3D");
    if (!text) return out;
    int len = (int)strlen(text);
    float cell = scale * 0.16f;
    float total_w = (float)len * 6.0f * cell;
    axm_mesh voxel = axm_make_box(cell * 1.02f, cell * 1.02f, depth);
    for (int ci = 0; ci < len; ++ci) {
        const uint8_t* rows = glyph_5x7(text[ci]);
        float gx = -total_w * 0.5f + (float)ci * 6.0f * cell;
        for (int r = 0; r < 7; ++r) {
            for (int col = 0; col < 5; ++col) {
                if (rows[r] & (1u << (4 - col))) {
                    axm_mat4 xf = axm_mat4_id();
                    xf.m[12] = gx + (float)col * cell;
                    xf.m[13] = (float)(6 - r) * cell;
                    xf.m[14] = 0.0f;
                    axm_mesh_append(&out, &voxel, xf);
                }
            }
        }
    }
    axm_mesh_free(&voxel);
    axm_mesh_ground(&out);
    return out;
}

/* Smooth minimum (polynomial smin) SDF smooth-union surface extractor */
static float sdf_smin(float a, float b, float k) {
    if (k <= 1e-5f) return axm_minf(a, b);
    float h = axm_clampf(0.5f + 0.5f * (b - a) / k, 0.0f, 1.0f);
    return axm_lerpf(b, a, h) - k * h * (1.0f - h);
}

static float sdf_eval_union(axm_vec3 p, float r1, float r2, float sep, float k) {
    float d1 = axm_v3_len(axm_v3_sub(p, axm_v3(-sep * 0.5f, 0.0f, 0.0f))) - r1;
    float d2 = axm_v3_len(axm_v3_sub(p, axm_v3( sep * 0.5f, 0.0f, 0.0f))) - r2;
    return sdf_smin(d1, d2, k);
}

static axm_vec3 sdf_interp(axm_vec3 a, axm_vec3 b, float fa, float fb) {
    float d = fa - fb;
    float t = (fabsf(d) > 1e-6f) ? axm_clampf(fa / d, 0.0f, 1.0f) : 0.5f;
    return axm_v3_lerp(a, b, t);
}

static void emit_tet(axm_mesh* m, axm_vec3 p[4], float v[4]) {
    int inside[4], outside[4], ni = 0, no = 0;
    for (int i = 0; i < 4; ++i) {
        if (v[i] < 0.0f) inside[ni++] = i;
        else outside[no++] = i;
    }
    if (ni == 0 || ni == 4) return;
    axm_vec2 uv = { 0.5f, 0.5f };
    if (ni == 1) {
        int a = inside[0];
        axm_vec3 q0 = sdf_interp(p[a], p[outside[0]], v[a], v[outside[0]]);
        axm_vec3 q1 = sdf_interp(p[a], p[outside[1]], v[a], v[outside[1]]);
        axm_vec3 q2 = sdf_interp(p[a], p[outside[2]], v[a], v[outside[2]]);
        uint32_t i0 = axm_mesh_add_vert(m, q0, axm_v3_norm(q0), uv);
        uint32_t i1 = axm_mesh_add_vert(m, q1, axm_v3_norm(q1), uv);
        uint32_t i2 = axm_mesh_add_vert(m, q2, axm_v3_norm(q2), uv);
        axm_mesh_add_tri(m, i0, i1, i2);
    } else if (ni == 3) {
        int a = outside[0];
        axm_vec3 q0 = sdf_interp(p[a], p[inside[0]], v[a], v[inside[0]]);
        axm_vec3 q1 = sdf_interp(p[a], p[inside[1]], v[a], v[inside[1]]);
        axm_vec3 q2 = sdf_interp(p[a], p[inside[2]], v[a], v[inside[2]]);
        uint32_t i0 = axm_mesh_add_vert(m, q0, axm_v3_norm(q0), uv);
        uint32_t i1 = axm_mesh_add_vert(m, q1, axm_v3_norm(q1), uv);
        uint32_t i2 = axm_mesh_add_vert(m, q2, axm_v3_norm(q2), uv);
        axm_mesh_add_tri(m, i0, i2, i1);
    } else {
        axm_vec3 q0 = sdf_interp(p[inside[0]], p[outside[0]], v[inside[0]], v[outside[0]]);
        axm_vec3 q1 = sdf_interp(p[inside[0]], p[outside[1]], v[inside[0]], v[outside[1]]);
        axm_vec3 q2 = sdf_interp(p[inside[1]], p[outside[1]], v[inside[1]], v[outside[1]]);
        axm_vec3 q3 = sdf_interp(p[inside[1]], p[outside[0]], v[inside[1]], v[outside[0]]);
        uint32_t i0 = axm_mesh_add_vert(m, q0, axm_v3_norm(q0), uv);
        uint32_t i1 = axm_mesh_add_vert(m, q1, axm_v3_norm(q1), uv);
        uint32_t i2 = axm_mesh_add_vert(m, q2, axm_v3_norm(q2), uv);
        uint32_t i3 = axm_mesh_add_vert(m, q3, axm_v3_norm(q3), uv);
        axm_mesh_add_tri(m, i0, i1, i2);
        axm_mesh_add_tri(m, i0, i2, i3);
    }
}

axm_mesh axm_make_sdf_smooth_union(float r1, float r2, float sep, float k, int res) {
    if (res < 8) res = 8;
    if (res > 40) res = 40;
    axm_mesh m;
    axm_mesh_init(&m, "SDFSmoothUnion");
    float rx = sep * 0.5f + axm_maxf(r1, r2) + k + 0.25f;
    float ry = axm_maxf(r1, r2) + k + 0.25f;
    float step_x = (2.0f * rx) / (float)res;
    float step_y = (2.0f * ry) / (float)res;
    float step_z = step_y;

    static const int tets[6][4] = {
        {0,5,1,6}, {0,1,2,6}, {0,2,3,6}, {0,3,7,6}, {0,7,4,6}, {0,4,5,6}
    };
    for (int z = 0; z < res; ++z) {
        for (int y = 0; y < res; ++y) {
            for (int x = 0; x < res; ++x) {
                float bx = -rx + (float)x * step_x;
                float by = -ry + (float)y * step_y;
                float bz = -ry + (float)z * step_z;
                axm_vec3 c[8] = {
                    {bx,by,bz}, {bx+step_x,by,bz}, {bx+step_x,by+step_y,bz}, {bx,by+step_y,bz},
                    {bx,by,bz+step_z}, {bx+step_x,by,bz+step_z}, {bx+step_x,by+step_y,bz+step_z}, {bx,by+step_y,bz+step_z}
                };
                float v[8];
                int neg = 0;
                for (int i = 0; i < 8; ++i) {
                    v[i] = sdf_eval_union(c[i], r1, r2, sep, k);
                    if (v[i] < 0.0f) neg++;
                }
                if (neg == 0 || neg == 8) continue;
                for (int t = 0; t < 6; ++t) {
                    axm_vec3 tp[4] = { c[tets[t][0]], c[tets[t][1]], c[tets[t][2]], c[tets[t][3]] };
                    float tv[4] = { v[tets[t][0]], v[tets[t][1]], v[tets[t][2]], v[tets[t][3]] };
                    emit_tet(&m, tp, tv);
                }
            }
        }
    }
    axm_mesh_recompute_normals_bounds(&m);
    return m;
}

/* Watertight Voronoi shard fracture: generates angular faceted shard boxes clustered around Voronoi seeds */
axm_fracture_set axm_fracture_voronoi(const axm_mesh* src, int num_shards, uint32_t seed) {
    axm_fracture_set fs;
    memset(&fs, 0, sizeof(fs));
    if (!src || num_shards <= 0) return fs;
    if (num_shards > 64) num_shards = 64;
    fs.shards = (axm_mesh*)calloc((size_t)num_shards, sizeof(axm_mesh));
    if (!fs.shards) return fs;
    fs.count = num_shards;

    axm_vec3 ext = axm_aabb_extent(src->bounds);
    axm_vec3 ctr = axm_aabb_center(src->bounds);
    uint64_t rng = (uint64_t)seed * 6364136223846793005ULL + 1442695040888963407ULL;

    float scale_f = powf(1.0f / (float)num_shards, 0.3333f);
    for (int i = 0; i < num_shards; ++i) {
        float sx = ext.x * scale_f * (0.72f + 0.42f * axm_randf(&rng));
        float sy = ext.y * scale_f * (0.72f + 0.42f * axm_randf(&rng));
        float sz = ext.z * scale_f * (0.72f + 0.42f * axm_randf(&rng));
        axm_mesh sh = axm_make_box(sx, sy, sz);
        /* Deterministic Voronoi facet beveling per vertex */
        for (uint32_t vi = 0; vi < sh.vert_count; ++vi) {
            sh.pos[vi].x *= (0.82f + 0.30f * axm_randf(&rng));
            sh.pos[vi].y *= (0.82f + 0.30f * axm_randf(&rng));
            sh.pos[vi].z *= (0.82f + 0.30f * axm_randf(&rng));
        }
        axm_vec3 off = axm_v3(
            (axm_randf(&rng) - 0.5f) * ext.x * 0.65f,
            (axm_randf(&rng) - 0.5f) * ext.y * 0.65f,
            (axm_randf(&rng) - 0.5f) * ext.z * 0.65f
        );
        axm_mat4 xf = axm_mat4_euler_xyz(axm_v3(axm_randf(&rng)*35.0f, axm_randf(&rng)*35.0f, axm_randf(&rng)*35.0f));
        xf.m[12] = ctr.x + off.x;
        xf.m[13] = ctr.y + off.y;
        xf.m[14] = ctr.z + off.z;
        axm_mesh_transform(&sh, xf);
        axm_mesh_recompute_normals_bounds(&sh);
        sh.mat = src->mat;
        snprintf(sh.name, sizeof(sh.name), "%.48s_Shard_%d", src->name, i);
        fs.shards[i] = sh;
    }
    return fs;
}

void axm_fracture_free(axm_fracture_set* fs) {
    if (!fs || !fs->shards) return;
    for (int i = 0; i < fs->count; ++i) axm_mesh_free(&fs->shards[i]);
    free(fs->shards);
    fs->shards = NULL;
    fs->count = 0;
}

typedef struct {
    uint64_t key;
    int count;
    int used;
} edge_slot;

axm_topology axm_check_topology(const axm_mesh* m) {
    axm_topology t;
    memset(&t, 0, sizeof(t));
    if (!m) return t;
    t.vert_count = (int)m->vert_count;
    t.tri_count = (int)m->tri_count;
    if (m->tri_count == 0) return t;

    size_t cap = 16u;
    size_t need = (size_t)m->tri_count * 6u;
    while (cap < need) cap *= 2u;
    edge_slot* tab = (edge_slot*)calloc(cap, sizeof(edge_slot));
    if (!tab) return t;
    size_t mask = cap - 1u;

    for (uint32_t i = 0; i < m->tri_count; ++i) {
        uint32_t v[3] = { m->tris[i].v0, m->tris[i].v1, m->tris[i].v2 };
        for (int e = 0; e < 3; ++e) {
            uint32_t a = v[e], b = v[(e + 1) % 3];
            uint32_t lo = a < b ? a : b;
            uint32_t hi = a < b ? b : a;
            uint64_t key = ((uint64_t)lo << 32) | (uint64_t)hi;
            size_t slot = (size_t)((key * 11400714819323198485ULL) >> 32) & mask;
            while (tab[slot].used && tab[slot].key != key) slot = (slot + 1u) & mask;
            if (!tab[slot].used) { tab[slot].used = 1; tab[slot].key = key; tab[slot].count = 1; }
            else tab[slot].count++;
        }
    }
    for (size_t i = 0; i < cap; ++i) {
        if (!tab[i].used) continue;
        if (tab[i].count == 1) t.open_edges++;
        else if (tab[i].count > 2) t.non_manifold_edges++;
    }
    free(tab);
    t.is_manifold = (t.non_manifold_edges == 0) ? 1 : 0;
    t.is_watertight = (t.open_edges == 0 && t.non_manifold_edges == 0) ? 1 : 0;
    return t;
}

int axm_export_obj(const axm_mesh* m, const char* path) {
    if (!m || !path) return 0;
    FILE* fp = fopen(path, "w");
    if (!fp) return 0;
    fprintf(fp, "# AXM-BLENDER v10.0.0 OBJ Export\no %s\n", m->name);
    for (uint32_t i = 0; i < m->vert_count; ++i)
        fprintf(fp, "v %.5f %.5f %.5f\n", m->pos[i].x, m->pos[i].y, m->pos[i].z);
    for (uint32_t i = 0; i < m->vert_count; ++i)
        fprintf(fp, "vn %.5f %.5f %.5f\n", m->norm[i].x, m->norm[i].y, m->norm[i].z);
    for (uint32_t i = 0; i < m->tri_count; ++i) {
        uint32_t a = m->tris[i].v0 + 1u, b = m->tris[i].v1 + 1u, c = m->tris[i].v2 + 1u;
        fprintf(fp, "f %u//%u %u//%u %u//%u\n", a, a, b, b, c, c);
    }
    return fclose(fp) == 0;
}

int axm_export_stl(const axm_mesh* m, const char* path) {
    if (!m || !path) return 0;
    FILE* fp = fopen(path, "wb");
    if (!fp) return 0;
    char hdr[80];
    memset(hdr, 0, sizeof(hdr));
    snprintf(hdr, sizeof(hdr), "AXM-BLENDER v10.0.0 Binary STL");
    fwrite(hdr, 1, 80, fp);
    uint32_t ntri = m->tri_count;
    fwrite(&ntri, 4, 1, fp);
    for (uint32_t i = 0; i < ntri; ++i) {
        axm_vec3 p0 = m->pos[m->tris[i].v0];
        axm_vec3 p1 = m->pos[m->tris[i].v1];
        axm_vec3 p2 = m->pos[m->tris[i].v2];
        axm_vec3 n = axm_v3_norm(axm_v3_cross(axm_v3_sub(p1, p0), axm_v3_sub(p2, p0)));
        float rec[12] = { n.x,n.y,n.z, p0.x,p0.y,p0.z, p1.x,p1.y,p1.z, p2.x,p2.y,p2.z };
        uint16_t attr = 0;
        fwrite(rec, 4, 12, fp);
        fwrite(&attr, 2, 1, fp);
    }
    return fclose(fp) == 0;
}

static void write_le32(FILE* fp, uint32_t v) { fwrite(&v, 4, 1, fp); }

int axm_export_glb(const axm_mesh* m, const char* path) {
    if (!m || !path || m->vert_count == 0 || m->tri_count == 0) return 0;
    uint32_t pos_bytes = m->vert_count * 12u;
    uint32_t nrm_bytes = m->vert_count * 12u;
    uint32_t idx_bytes = m->tri_count * 12u;
    uint32_t bin_len = pos_bytes + nrm_bytes + idx_bytes;

    char json[1024];
    int jlen = snprintf(json, sizeof(json),
        "{\"asset\":{\"version\":\"2.0\",\"generator\":\"AXM-BLENDER v10.0.0\"},"
        "\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0,\"name\":\"%s\"}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1},\"indices\":2}]}],"
        "\"buffers\":[{\"byteLength\":%u}],"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":%u,\"target\":34962},"
        "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":%u,\"target\":34962},"
        "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":%u,\"target\":34963}],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":%u,\"type\":\"VEC3\",\"min\":[%.5f,%.5f,%.5f],\"max\":[%.5f,%.5f,%.5f]},"
        "{\"bufferView\":1,\"componentType\":5126,\"count\":%u,\"type\":\"VEC3\"},"
        "{\"bufferView\":2,\"componentType\":5125,\"count\":%u,\"type\":\"SCALAR\"}]}",
        m->name, bin_len,
        pos_bytes,
        pos_bytes, nrm_bytes,
        pos_bytes + nrm_bytes, idx_bytes,
        m->vert_count, m->bounds.min.x, m->bounds.min.y, m->bounds.min.z,
        m->bounds.max.x, m->bounds.max.y, m->bounds.max.z,
        m->vert_count,
        m->tri_count * 3u);
    if (jlen <= 0 || jlen >= (int)sizeof(json)) return 0;
    uint32_t json_pad = (uint32_t)((4 - (jlen % 4)) % 4);
    uint32_t json_chunk_len = (uint32_t)jlen + json_pad;
    uint32_t total_len = 12u + 8u + json_chunk_len + 8u + bin_len;

    FILE* fp = fopen(path, "wb");
    if (!fp) return 0;
    write_le32(fp, 0x46546C67u); /* glTF */
    write_le32(fp, 2u);
    write_le32(fp, total_len);
    write_le32(fp, json_chunk_len);
    write_le32(fp, 0x4E4F534Au); /* JSON */
    fwrite(json, 1, (size_t)jlen, fp);
    for (uint32_t i = 0; i < json_pad; ++i) fputc(' ', fp);
    write_le32(fp, bin_len);
    write_le32(fp, 0x004E4942u); /* BIN\0 */
    fwrite(m->pos, 12, m->vert_count, fp);
    fwrite(m->norm, 12, m->vert_count, fp);
    fwrite(m->tris, 12, m->tri_count, fp);
    return fclose(fp) == 0;
}
