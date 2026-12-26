#ifndef AXM_BVH_HPP
#define AXM_BVH_HPP

#include "mesh.hpp"
#include <vector>
#include <algorithm>
#include <limits>

namespace axm {

struct HitRecord {
    float t = std::numeric_limits<float>::infinity();
    float u = 0.0f, v = 0.0f;
    int tri_idx = -1;
    Vec3 point;
    Vec3 normal;
    bool hit = false;
};

struct alignas(32) BVHNode {
    AABB bounds;
    int left_or_first = 0;
    int count = 0; // >0 means leaf, 0 means internal (left = left_or_first, right = left_or_first + 1)
};
static_assert(sizeof(BVHNode) == 32, "BVHNode must fit cleanly in half a 64-byte cache line");

class BVH {
public:
    std::vector<BVHNode> nodes;
    std::vector<int> tri_order;
    std::vector<Vec3> smooth_normals;
    const Mesh* mesh = nullptr;

    void build(const Mesh& m, float crease_deg = 48.0f) {
        mesh = &m;
        nodes.clear();
        int n = static_cast<int>(m.tris.size());
        tri_order.resize(n);
        if (n == 0) return;

        // Precompute crease-aware vertex normals per triangle corner (3 per tri)
        smooth_normals.resize(static_cast<size_t>(n) * 3);
        float cos_crease = std::cos(crease_deg * static_cast<float>(PI / 180.0));
        std::vector<std::vector<int>> v2t(m.verts.size());
        for (int i = 0; i < n; ++i) {
            v2t[m.tris[i][0]].push_back(i);
            v2t[m.tris[i][1]].push_back(i);
            v2t[m.tris[i][2]].push_back(i);
        }
        for (int i = 0; i < n; ++i) {
            const Vec3& fn = m.face_normals[i];
            for (int k = 0; k < 3; ++k) {
                int vid = m.tris[i][k];
                Vec3 sum(0, 0, 0);
                for (int nb : v2t[vid]) {
                    if (dot(fn, m.face_normals[nb]) >= cos_crease) {
                        sum += m.face_normals[nb];
                    }
                }
                smooth_normals[static_cast<size_t>(i) * 3 + k] =
                    length_sq(sum) > 1e-8f ? normalize(sum) : fn;
            }
        }

        std::vector<AABB> tri_bounds(n);
        std::vector<Vec3> centroids(n);
        for (int i = 0; i < n; ++i) {
            tri_order[i] = i;
            AABB b;
            b.expand(m.verts[m.tris[i][0]]);
            b.expand(m.verts[m.tris[i][1]]);
            b.expand(m.verts[m.tris[i][2]]);
            tri_bounds[i] = b;
            centroids[i] = b.center();
        }

        nodes.reserve(static_cast<size_t>(n) * 2);
        nodes.emplace_back();
        build_recursive(0, 0, n, tri_bounds, centroids);
    }

    bool trace_ray(const Ray& r, float tmax, HitRecord& rec) const {
        rec.hit = false;
        rec.t = tmax;
        if (nodes.empty() || !mesh) return false;

        float root_t = 0.0f;
        if (!nodes[0].bounds.hit_dist(r, 1e-4f, rec.t, root_t)) return false;

        struct StackEntry { int idx; float t_enter; };
        StackEntry stack[64];
        int sp = 0;
        stack[sp++] = {0, root_t};

        while (sp > 0) {
            const StackEntry entry = stack[--sp];
            if (entry.t_enter >= rec.t) continue;
            const BVHNode& node = nodes[entry.idx];

            if (node.count > 0) {
                for (int i = 0; i < node.count; ++i) {
                    int ti = tri_order[node.left_or_first + i];
                    const auto& t = mesh->tris[ti];
                    float hit_t, u, v;
                    if (ray_triangle(r, mesh->verts[t[0]], mesh->verts[t[1]], mesh->verts[t[2]],
                                     rec.t, hit_t, u, v)) {
                        rec.t = hit_t;
                        rec.u = u;
                        rec.v = v;
                        rec.tri_idx = ti;
                        rec.hit = true;
                    }
                }
            } else {
                int left = node.left_or_first;
                int right = left + 1;
                float tl = 0.0f, tr = 0.0f;
                bool hl = nodes[left].bounds.hit_dist(r, 1e-4f, rec.t, tl);
                bool hr = nodes[right].bounds.hit_dist(r, 1e-4f, rec.t, tr);
                if (hl && hr) {
                    if (tl < tr) {
                        stack[sp++] = {right, tr};
                        stack[sp++] = {left, tl};
                    } else {
                        stack[sp++] = {left, tl};
                        stack[sp++] = {right, tr};
                    }
                } else if (hl) {
                    stack[sp++] = {left, tl};
                } else if (hr) {
                    stack[sp++] = {right, tr};
                }
            }
        }

        if (rec.hit) {
            rec.point = r.origin + r.dir * rec.t;
            float w = 1.0f - rec.u - rec.v;
            size_t base = static_cast<size_t>(rec.tri_idx) * 3;
            rec.normal = normalize(
                smooth_normals[base] * w +
                smooth_normals[base + 1] * rec.u +
                smooth_normals[base + 2] * rec.v
            );
        }
        return rec.hit;
    }

    bool trace_shadow(const Ray& r, float tmax) const {
        if (nodes.empty() || !mesh) return false;
        if (!nodes[0].bounds.hit(r, 1e-4f, tmax)) return false;

        int stack[64];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0) {
            const BVHNode& node = nodes[stack[--sp]];
            if (node.count > 0) {
                for (int i = 0; i < node.count; ++i) {
                    int ti = tri_order[node.left_or_first + i];
                    const auto& t = mesh->tris[ti];
                    float ht, u, v;
                    if (ray_triangle(r, mesh->verts[t[0]], mesh->verts[t[1]], mesh->verts[t[2]],
                                     tmax, ht, u, v)) {
                        return true;
                    }
                }
            } else {
                int left = node.left_or_first;
                int right = left + 1;
                if (nodes[right].bounds.hit(r, 1e-4f, tmax)) stack[sp++] = right;
                if (nodes[left].bounds.hit(r, 1e-4f, tmax)) stack[sp++] = left;
            }
        }
        return false;
    }

private:
    void build_recursive(int node_idx, int first, int count,
                         const std::vector<AABB>& tri_bounds,
                         const std::vector<Vec3>& centroids) {
        AABB total;
        AABB cb;
        for (int i = 0; i < count; ++i) {
            int ti = tri_order[first + i];
            total.expand(tri_bounds[ti]);
            cb.expand(centroids[ti]);
        }
        nodes[node_idx].bounds = total;

        if (count <= 4) {
            nodes[node_idx].left_or_first = first;
            nodes[node_idx].count = count;
            return;
        }

        // Binned SAH (12 bins across X/Y/Z)
        constexpr int BINS = 12;
        float best_cost = std::numeric_limits<float>::infinity();
        int best_axis = -1;
        float best_split = 0.0f;

        float parent_area = std::max(1e-8f, total.surface_area());
        for (int axis = 0; axis < 3; ++axis) {
            float cmin = cb.bmin[axis];
            float cmax = cb.bmax[axis];
            if (cmax - cmin < 1e-6f) continue;

            struct Bin { AABB b; int n = 0; };
            Bin bins[BINS];
            float scale = BINS / (cmax - cmin);
            for (int i = 0; i < count; ++i) {
                int ti = tri_order[first + i];
                int bi = std::clamp(static_cast<int>((centroids[ti][axis] - cmin) * scale), 0, BINS - 1);
                bins[bi].n++;
                bins[bi].b.expand(tri_bounds[ti]);
            }

            float left_area[BINS - 1], right_area[BINS - 1];
            int left_cnt[BINS - 1], right_cnt[BINS - 1];
            AABB lb, rb;
            int lc = 0, rc = 0;
            for (int i = 0; i < BINS - 1; ++i) {
                lc += bins[i].n;
                lb.expand(bins[i].b);
                left_cnt[i] = lc;
                left_area[i] = lb.surface_area();

                int j = BINS - 1 - i;
                rc += bins[j].n;
                rb.expand(bins[j].b);
                right_cnt[j - 1] = rc;
                right_area[j - 1] = rb.surface_area();
            }

            for (int i = 0; i < BINS - 1; ++i) {
                if (left_cnt[i] == 0 || right_cnt[i] == 0) continue;
                float cost = 1.0f + (left_cnt[i] * left_area[i] + right_cnt[i] * right_area[i]) / parent_area;
                if (cost < best_cost) {
                    best_cost = cost;
                    best_axis = axis;
                    best_split = cmin + (i + 1) * (cmax - cmin) / BINS;
                }
            }
        }

        float leaf_cost = static_cast<float>(count);
        if (best_axis < 0 || best_cost >= leaf_cost) {
            nodes[node_idx].left_or_first = first;
            nodes[node_idx].count = count;
            return;
        }

        auto mid_it = std::partition(tri_order.begin() + first, tri_order.begin() + first + count,
            [&](int ti) { return centroids[ti][best_axis] < best_split; });
        int mid = static_cast<int>(mid_it - tri_order.begin());
        if (mid == first || mid == first + count) {
            mid = first + count / 2;
        }

        int left_idx = static_cast<int>(nodes.size());
        nodes.emplace_back();
        nodes.emplace_back();
        nodes[node_idx].left_or_first = left_idx;
        nodes[node_idx].count = 0;

        build_recursive(left_idx, first, mid - first, tri_bounds, centroids);
        build_recursive(left_idx + 1, mid, first + count - mid, tri_bounds, centroids);
    }
};

} // namespace axm

#endif
