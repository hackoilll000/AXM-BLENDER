#include "axm_bvh.h"

#include <stdlib.h>
#include <string.h>

void axm_bvh_init(axm_bvh* bvh) {
    memset(bvh, 0, sizeof(*bvh));
}

void axm_bvh_free(axm_bvh* bvh) {
    if (!bvh) return;
    free(bvh->nodes);
    free(bvh->tris);
    free(bvh->indices);
    memset(bvh, 0, sizeof(*bvh));
}

void axm_bvh_add_mesh(axm_bvh* bvh, const axm_mesh* m, int mat_id) {
    if (!bvh || !m || m->tri_count == 0) return;
    uint32_t old_n = bvh->tri_count;
    uint32_t new_n = old_n + m->tri_count;
    bvh->tris = (axm_bvh_tri*)realloc(bvh->tris, new_n * sizeof(axm_bvh_tri));
    bvh->indices = (uint32_t*)realloc(bvh->indices, new_n * sizeof(uint32_t));
    for (uint32_t i = 0; i < m->tri_count; ++i) {
        axm_tri t = m->tris[i];
        axm_bvh_tri bt;
        bt.v0 = m->pos[t.v0];
        bt.e1 = axm_v3_sub(m->pos[t.v1], bt.v0);
        bt.e2 = axm_v3_sub(m->pos[t.v2], bt.v0);
        bt.n0 = m->norm[t.v0];
        bt.n1 = m->norm[t.v1];
        bt.n2 = m->norm[t.v2];
        bt.bounds = axm_aabb_empty();
        axm_aabb_grow_pt(&bt.bounds, m->pos[t.v0]);
        axm_aabb_grow_pt(&bt.bounds, m->pos[t.v1]);
        axm_aabb_grow_pt(&bt.bounds, m->pos[t.v2]);
        bt.centroid = axm_v3_scale(axm_v3_add(axm_v3_add(m->pos[t.v0], m->pos[t.v1]), m->pos[t.v2]), 1.0f / 3.0f);
        bt.mat_id = mat_id;
        bvh->tris[old_n + i] = bt;
        bvh->indices[old_n + i] = old_n + i;
    }
    bvh->tri_count = new_n;
}

static uint32_t alloc_node(axm_bvh* bvh) {
    if (bvh->node_count >= bvh->node_cap) {
        uint32_t nc = bvh->node_cap ? bvh->node_cap * 2u : 64u;
        bvh->nodes = (axm_bvh_node*)realloc(bvh->nodes, nc * sizeof(axm_bvh_node));
        bvh->node_cap = nc;
    }
    uint32_t id = bvh->node_count++;
    memset(&bvh->nodes[id], 0, sizeof(axm_bvh_node));
    return id;
}

static void build_recursive(axm_bvh* bvh, uint32_t node_idx, uint32_t first, uint32_t count) {
    axm_aabb box = axm_aabb_empty();
    axm_aabb cbox = axm_aabb_empty();
    for (uint32_t i = 0; i < count; ++i) {
        axm_bvh_tri* bt = &bvh->tris[bvh->indices[first + i]];
        axm_aabb_grow_box(&box, bt->bounds);
        axm_aabb_grow_pt(&cbox, bt->centroid);
    }
    bvh->nodes[node_idx].bounds = box;
    if (count <= 4u) {
        bvh->nodes[node_idx].left_or_first = first;
        bvh->nodes[node_idx].tri_count = count;
        return;
    }

    axm_vec3 ce = axm_aabb_extent(cbox);
    int axis = 0;
    if (ce.y > ce.x && ce.y >= ce.z) axis = 1;
    else if (ce.z > ce.x && ce.z > ce.y) axis = 2;

    float min_c = (axis == 0) ? cbox.min.x : (axis == 1 ? cbox.min.y : cbox.min.z);
    float ext_c = (axis == 0) ? ce.x : (axis == 1 ? ce.y : ce.z);
    if (ext_c <= 1e-6f) {
        bvh->nodes[node_idx].left_or_first = first;
        bvh->nodes[node_idx].tri_count = count;
        return;
    }

    /* SAH 8-bin split */
    float best_cost = 1e30f;
    float best_pos = min_c + ext_c * 0.5f;
    float parent_area = axm_maxf(axm_aabb_area(box), 1e-6f);
    for (int b = 1; b < 8; ++b) {
        float sp = min_c + ext_c * ((float)b / 8.0f);
        axm_aabb lb = axm_aabb_empty(), rb = axm_aabb_empty();
        uint32_t lc = 0, rc = 0;
        for (uint32_t i = 0; i < count; ++i) {
            axm_bvh_tri* bt = &bvh->tris[bvh->indices[first + i]];
            float cv = (axis == 0) ? bt->centroid.x : (axis == 1 ? bt->centroid.y : bt->centroid.z);
            if (cv < sp) { axm_aabb_grow_box(&lb, bt->bounds); lc++; }
            else { axm_aabb_grow_box(&rb, bt->bounds); rc++; }
        }
        if (lc == 0 || rc == 0) continue;
        float cost = 1.0f + (axm_aabb_area(lb) * (float)lc + axm_aabb_area(rb) * (float)rc) / parent_area;
        if (cost < best_cost) { best_cost = cost; best_pos = sp; }
    }

    uint32_t i = first, j = first + count;
    while (i < j) {
        axm_bvh_tri* bt = &bvh->tris[bvh->indices[i]];
        float cv = (axis == 0) ? bt->centroid.x : (axis == 1 ? bt->centroid.y : bt->centroid.z);
        if (cv < best_pos) i++;
        else {
            j--;
            uint32_t tmp = bvh->indices[i];
            bvh->indices[i] = bvh->indices[j];
            bvh->indices[j] = tmp;
        }
    }
    uint32_t left_count = i - first;
    if (left_count == 0 || left_count == count) left_count = count / 2u;

    uint32_t left_id = alloc_node(bvh);
    uint32_t right_id = alloc_node(bvh);
    (void)right_id;
    bvh->nodes[node_idx].left_or_first = left_id;
    bvh->nodes[node_idx].tri_count = 0;
    build_recursive(bvh, left_id, first, left_count);
    build_recursive(bvh, left_id + 1u, first + left_count, count - left_count);
}

void axm_bvh_build(axm_bvh* bvh) {
    bvh->node_count = 0;
    if (bvh->tri_count == 0) return;
    uint32_t root = alloc_node(bvh);
    build_recursive(bvh, root, 0, bvh->tri_count);
}

static inline int slab_hit(axm_aabb b, axm_ray r, float tmax, float* out_t) {
    float tx1 = (b.min.x - r.orig.x) * r.inv_dir.x;
    float tx2 = (b.max.x - r.orig.x) * r.inv_dir.x;
    float tmin = axm_minf(tx1, tx2);
    float txmax = axm_maxf(tx1, tx2);

    float ty1 = (b.min.y - r.orig.y) * r.inv_dir.y;
    float ty2 = (b.max.y - r.orig.y) * r.inv_dir.y;
    tmin = axm_maxf(tmin, axm_minf(ty1, ty2));
    txmax = axm_minf(txmax, axm_maxf(ty1, ty2));

    float tz1 = (b.min.z - r.orig.z) * r.inv_dir.z;
    float tz2 = (b.max.z - r.orig.z) * r.inv_dir.z;
    tmin = axm_maxf(tmin, axm_minf(tz1, tz2));
    txmax = axm_minf(txmax, axm_maxf(tz1, tz2));

    if (txmax >= axm_maxf(0.0f, tmin) && tmin <= tmax) {
        *out_t = tmin;
        return 1;
    }
    return 0;
}

axm_hit axm_bvh_trace(const axm_bvh* bvh, axm_ray r, float t_max) {
    axm_hit h;
    memset(&h, 0, sizeof(h));
    h.t = t_max;
    h.mat_id = -1;
    if (!bvh || bvh->node_count == 0) return h;

    uint32_t stack[64];
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
        uint32_t ni = stack[--sp];
        const axm_bvh_node* node = &bvh->nodes[ni];
        float nt = 0.0f;
        if (!slab_hit(node->bounds, r, h.t, &nt)) continue;

        if (node->tri_count > 0) {
            for (uint32_t i = 0; i < node->tri_count; ++i) {
                uint32_t ti = bvh->indices[node->left_or_first + i];
                const axm_bvh_tri* tri = &bvh->tris[ti];
                axm_vec3 pvec = axm_v3_cross(r.dir, tri->e2);
                float det = axm_v3_dot(tri->e1, pvec);
                if (fabsf(det) < 1e-8f) continue;
                float inv_det = 1.0f / det;
                axm_vec3 tvec = axm_v3_sub(r.orig, tri->v0);
                float u = axm_v3_dot(tvec, pvec) * inv_det;
                if (u < 0.0f || u > 1.0f) continue;
                axm_vec3 qvec = axm_v3_cross(tvec, tri->e1);
                float v = axm_v3_dot(r.dir, qvec) * inv_det;
                if (v < 0.0f || u + v > 1.0f) continue;
                float tt = axm_v3_dot(tri->e2, qvec) * inv_det;
                if (tt > 1e-4f && tt < h.t) {
                    float w = 1.0f - u - v;
                    h.hit = 1;
                    h.t = tt;
                    h.mat_id = tri->mat_id;
                    h.tri_idx = ti;
                    h.pos = axm_v3_add(r.orig, axm_v3_scale(r.dir, tt));
                    h.normal = axm_v3_norm(axm_v3_add(axm_v3_add(axm_v3_scale(tri->n0, w), axm_v3_scale(tri->n1, u)), axm_v3_scale(tri->n2, v)));
                }
            }
        } else if (sp + 2 < 64) {
            uint32_t l = node->left_or_first;
            uint32_t rr = l + 1u;
            float tl = 0.0f, tr = 0.0f;
            int hl = slab_hit(bvh->nodes[l].bounds, r, h.t, &tl);
            int hr = slab_hit(bvh->nodes[rr].bounds, r, h.t, &tr);
            if (hl && hr) {
                if (tl < tr) { stack[sp++] = rr; stack[sp++] = l; }
                else { stack[sp++] = l; stack[sp++] = rr; }
            } else if (hl) stack[sp++] = l;
            else if (hr) stack[sp++] = rr;
        }
    }
    return h;
}

int axm_bvh_occluded(const axm_bvh* bvh, axm_ray r, float t_max) {
    axm_hit h = axm_bvh_trace(bvh, r, t_max);
    return h.hit;
}
