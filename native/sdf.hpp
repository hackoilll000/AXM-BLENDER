#ifndef AXM_SDF_HPP
#define AXM_SDF_HPP

#include "bvh.hpp"
#include "cad_ops.hpp"
#include <vector>
#include <cmath>
#include <algorithm>
#include <unordered_map>

namespace axm {

namespace sdf_detail {

inline float hash3(int x, int y, int z) {
    uint32_t h = static_cast<uint32_t>(x) * 374761393u +
                 static_cast<uint32_t>(y) * 668265263u +
                 static_cast<uint32_t>(z) * 2147483647u;
    h = (h ^ (h >> 13u)) * 1274126177u;
    h = h ^ (h >> 16u);
    return (h & 0xFFFFFFu) / static_cast<float>(0x1000000u);
}

inline float vnoise3(const Vec3& p) {
    int ix = static_cast<int>(std::floor(p.x));
    int iy = static_cast<int>(std::floor(p.y));
    int iz = static_cast<int>(std::floor(p.z));
    float fx = p.x - ix, fy = p.y - iy, fz = p.z - iz;
    float ux = fx * fx * (3.0f - 2.0f * fx);
    float uy = fy * fy * (3.0f - 2.0f * fy);
    float uz = fz * fz * (3.0f - 2.0f * fz);
    auto l = [](float a, float b, float t) { return a + (b - a) * t; };
    float c000 = hash3(ix, iy, iz),     c100 = hash3(ix + 1, iy, iz);
    float c010 = hash3(ix, iy + 1, iz), c110 = hash3(ix + 1, iy + 1, iz);
    float c001 = hash3(ix, iy, iz + 1), c101 = hash3(ix + 1, iy, iz + 1);
    float c011 = hash3(ix, iy + 1, iz + 1), c111 = hash3(ix + 1, iy + 1, iz + 1);
    return l(l(l(c000, c100, ux), l(c010, c110, ux), uy),
             l(l(c001, c101, ux), l(c011, c111, ux), uy), uz);
}

inline float fbm3(const Vec3& p, int octaves) {
    float s = 0.0f, amp = 0.5f, freq = 1.0f;
    for (int i = 0; i < octaves; ++i) {
        s += amp * (vnoise3(p * freq) * 2.0f - 1.0f);
        freq *= 2.03f;
        amp *= 0.5f;
    }
    return s;
}

// Closest point on triangle ABC to P
inline float point_tri_dist_sq(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    Vec3 ab = b - a, ac = c - a, ap = p - a;
    float d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) return length_sq(ap);

    Vec3 bp = p - b;
    float d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) return length_sq(bp);

    float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        float v = d1 / (d1 - d3);
        return length_sq(p - (a + ab * v));
    }

    Vec3 cp = p - c;
    float d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) return length_sq(cp);

    float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        float w = d2 / (d2 - d6);
        return length_sq(p - (a + ac * w));
    }

    float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return length_sq(p - (b + (c - b) * w));
    }

    float denom = 1.0f / (va + vb + vc);
    float v = vb * denom;
    float w = vc * denom;
    return length_sq(p - (a + ab * v + ac * w));
}

// Fast BVH-accelerated point-to-mesh AABB lower-bound distance + odd-even ray parity sign
inline float signed_distance_mesh(const BVH& bvh, const Mesh& m, const Vec3& p) {
    if (bvh.nodes.empty()) return 1e6f;

    auto aabb_dist_sq = [](const AABB& b, const Vec3& q) -> float {
        float d2 = 0.0f;
        for (int i = 0; i < 3; ++i) {
            if (q[i] < b.bmin[i]) { float e = b.bmin[i] - q[i]; d2 += e * e; }
            else if (q[i] > b.bmax[i]) { float e = q[i] - b.bmax[i]; d2 += e * e; }
        }
        return d2;
    };

    float best_d2 = 1e20f;
    int stack[64];
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
        const BVHNode& node = bvh.nodes[stack[--sp]];
        if (aabb_dist_sq(node.bounds, p) >= best_d2) continue;
        if (node.count > 0) {
            for (int i = 0; i < node.count; ++i) {
                const auto& t = m.tris[bvh.tri_order[node.left_or_first + i]];
                float d2 = point_tri_dist_sq(p, m.verts[t[0]], m.verts[t[1]], m.verts[t[2]]);
                if (d2 < best_d2) best_d2 = d2;
            }
        } else {
            int l = node.left_or_first, r = l + 1;
            float dl = aabb_dist_sq(bvh.nodes[l].bounds, p);
            float dr = aabb_dist_sq(bvh.nodes[r].bounds, p);
            if (dl < dr) {
                if (dr < best_d2) stack[sp++] = r;
                if (dl < best_d2) stack[sp++] = l;
            } else {
                if (dl < best_d2) stack[sp++] = l;
                if (dr < best_d2) stack[sp++] = r;
            }
        }
    }

    // Check inside/outside via fast skewed ray parity against BVH
    bool inside = false;
    if (p.x >= m.bounds.bmin.x && p.x <= m.bounds.bmax.x &&
        p.y >= m.bounds.bmin.y && p.y <= m.bounds.bmax.y &&
        p.z >= m.bounds.bmin.z && p.z <= m.bounds.bmax.z) {
        Ray r(p, normalize(Vec3(0.731f, 0.517f, 0.443f)));
        int hits = 0;
        sp = 0;
        stack[sp++] = 0;
        while (sp > 0) {
            const BVHNode& node = bvh.nodes[stack[--sp]];
            if (!node.bounds.hit(r, 1e-6f, 1e20f)) continue;
            if (node.count > 0) {
                for (int i = 0; i < node.count; ++i) {
                    const auto& t = m.tris[bvh.tri_order[node.left_or_first + i]];
                    float ht, u, v;
                    if (ray_triangle(r, m.verts[t[0]], m.verts[t[1]], m.verts[t[2]], 1e20f, ht, u, v)) {
                        hits++;
                    }
                }
            } else {
                stack[sp++] = node.left_or_first + 1;
                stack[sp++] = node.left_or_first;
            }
        }
        inside = (hits & 1) == 1;
    }

    float d = std::sqrt(std::max(0.0f, best_d2));
    return inside ? -d : d;
}

inline float smin_poly(float a, float b, float k) {
    if (k <= 1e-5f) return std::min(a, b);
    float h = std::max(k - std::fabs(a - b), 0.0f) / k;
    return std::min(a, b) - h * h * k * 0.25f;
}

inline float smax_poly(float a, float b, float k) {
    return -smin_poly(-a, -b, k);
}

// Surface-Net / Tetrahedralized Marching Extraction (guaranteed watertight manifold with shared corner indices)
// Uses 5-tetrahedra cube decomposition (guaranteed zero ambiguous diagonal faces & watertight manifolds!)
template <typename FieldFn>
inline Mesh extract_isosurface_tet(const AABB& bounds, int res, FieldFn&& eval_sdf) {
    res = std::clamp(res, 16, 80);
    Vec3 ext = bounds.extent();
    float pad = std::max({ext.x, ext.y, ext.z}) * 0.14f + 0.5f;
    Vec3 bmin = bounds.bmin - Vec3(pad, pad, pad);
    Vec3 bmax = bounds.bmax + Vec3(pad, pad, pad);
    Vec3 span = bmax - bmin;
    Vec3 step = span / static_cast<float>(res);

    int G = res + 1;
    std::vector<float> grid(static_cast<size_t>(G) * G * G);

    #pragma omp parallel for schedule(dynamic, 1)
    for (int z = 0; z < G; ++z) {
        for (int y = 0; y < G; ++y) {
            for (int x = 0; x < G; ++x) {
                Vec3 p{bmin.x + x * step.x, bmin.y + y * step.y, bmin.z + z * step.z};
                float val = eval_sdf(p);
                if (std::fabs(val) < 1e-6f) val = (val >= 0.0f) ? 1e-6f : -1e-6f;
                grid[(static_cast<size_t>(z) * G + y) * G + x] = val;
            }
        }
    }

    auto gidx = [&](int x, int y, int z) -> int { return (z * G + y) * G + x; };

    // Marching Tetrahedra edge cache -> shared watertight vertices
    Mesh m;
    std::unordered_map<uint64_t, int> edge_vert;
    edge_vert.reserve(static_cast<size_t>(res) * res * 4);

    auto get_edge_v = [&](int v0, int v1) -> int {
        int a = std::min(v0, v1), b = std::max(v0, v1);
        uint64_t k = (static_cast<uint64_t>(a) << 32) | static_cast<uint32_t>(b);
        auto it = edge_vert.find(k);
        if (it != edge_vert.end()) return it->second;

        float fa = grid[a], fb = grid[b];
        float denom = (fb - fa);
        float t = (std::fabs(denom) > 1e-12f) ? std::clamp(-fa / denom, 1e-4f, 1.0f - 1e-4f) : 0.5f;
        int az = a / (G * G), ay = (a / G) % G, ax = a % G;
        int bz = b / (G * G), by = (b / G) % G, bx = b % G;
        Vec3 pa{bmin.x + ax * step.x, bmin.y + ay * step.y, bmin.z + az * step.z};
        Vec3 pb{bmin.x + bx * step.x, bmin.y + by * step.y, bmin.z + bz * step.z};
        int id = static_cast<int>(m.verts.size());
        m.verts.push_back(lerp(pa, pb, t));
        edge_vert[k] = id;
        return id;
    };

    // 5-tetrahedra decomposition per cell (parity alternating keeps shared cube diagonals consistent!)
    static const int TETS_EVEN[5][4] = {
        {0, 1, 3, 5}, {0, 3, 2, 6}, {3, 7, 5, 6}, {0, 4, 5, 6}, {0, 3, 5, 6}
    };
    static const int TETS_ODD[5][4] = {
        {1, 3, 2, 7}, {0, 1, 2, 4}, {1, 5, 7, 4}, {2, 6, 7, 4}, {1, 2, 4, 7}
    };

    for (int z = 0; z < res; ++z) {
        for (int y = 0; y < res; ++y) {
            for (int x = 0; x < res; ++x) {
                int c[8] = {
                    gidx(x,   y,   z),   gidx(x+1, y,   z),
                    gidx(x,   y+1, z),   gidx(x+1, y+1, z),
                    gidx(x,   y,   z+1), gidx(x+1, y,   z+1),
                    gidx(x,   y+1, z+1), gidx(x+1, y+1, z+1)
                };
                bool any_in = false, any_out = false;
                for (int k = 0; k < 8; ++k) {
                    if (grid[c[k]] < 0.0f) any_in = true;
                    else any_out = true;
                }
                if (!any_in || !any_out) continue;

                const int (*tets)[4] = ((x + y + z) & 1) ? TETS_ODD : TETS_EVEN;
                for (int ti = 0; ti < 5; ++ti) {
                    int iv[4] = {c[tets[ti][0]], c[tets[ti][1]], c[tets[ti][2]], c[tets[ti][3]]};
                    int ins[4], outs[4], ni = 0, no = 0;
                    for (int k = 0; k < 4; ++k) {
                        if (grid[iv[k]] < 0.0f) ins[ni++] = iv[k];
                        else outs[no++] = iv[k];
                    }
                    if (ni == 0 || no == 0) continue;

                    auto grid_pos = [&](int gid) -> Vec3 {
                        int gz = gid / (G * G), gy = (gid / G) % G, gx = gid % G;
                        return {bmin.x + gx * step.x, bmin.y + gy * step.y, bmin.z + gz * step.z};
                    };
                    auto emit_tri_outward = [&](int v0, int v1, int v2, const Vec3& out_pt) {
                        Vec3 p0 = m.verts[v0], p1 = m.verts[v1], p2 = m.verts[v2];
                        Vec3 n = cross(p1 - p0, p2 - p0);
                        if (length_sq(n) < 1e-12f) return;
                        if (dot(n, out_pt - p0) < 0.0f) std::swap(v1, v2);
                        m.tris.push_back({v0, v1, v2});
                    };

                    if (ni == 1) {
                        int v0 = get_edge_v(ins[0], outs[0]);
                        int v1 = get_edge_v(ins[0], outs[1]);
                        int v2 = get_edge_v(ins[0], outs[2]);
                        emit_tri_outward(v0, v1, v2, grid_pos(outs[0]));
                    } else if (ni == 3) {
                        int v0 = get_edge_v(outs[0], ins[0]);
                        int v1 = get_edge_v(outs[0], ins[1]);
                        int v2 = get_edge_v(outs[0], ins[2]);
                        emit_tri_outward(v0, v1, v2, grid_pos(outs[0]));
                    } else { // ni == 2, no == 2 -> Quad split
                        int a = get_edge_v(ins[0], outs[0]);
                        int b = get_edge_v(ins[0], outs[1]);
                        int d = get_edge_v(ins[1], outs[1]);
                        int e = get_edge_v(ins[1], outs[0]);
                        Vec3 out_ref = (grid_pos(outs[0]) + grid_pos(outs[1])) * 0.5f;
                        emit_tri_outward(a, b, d, out_ref);
                        emit_tri_outward(a, d, e, out_ref);
                    }
                }
            }
        }
    }

    weld_mesh(m, 1e-5);
    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

} // namespace sdf_detail

// 1. Smooth Organic SDF Union (`smin(a, b, k)`) between two meshes via Marching Tetrahedra
inline Mesh sdf_smooth_union(const Mesh& a, const Mesh& b, float k = 2.5f, int res = 44) {
    BVH ba, bb;
    ba.build(a);
    bb.build(b);
    AABB comb = a.bounds;
    comb.expand(b.bounds);
    Mesh out = sdf_detail::extract_isosurface_tet(comb, res, [&](const Vec3& p) {
        float da = sdf_detail::signed_distance_mesh(ba, a, p);
        float db = sdf_detail::signed_distance_mesh(bb, b, p);
        return sdf_detail::smin_poly(da, db, k);
    });
    if (out.tris.empty()) return csg_union(a, b);
    out.mat = a.mat;
    out.name = a.name + "_SmoothUnion";
    return out;
}

// 2. Smooth Organic SDF Subtraction (`smax(a, -b, k)`) between two meshes
inline Mesh sdf_smooth_sub(const Mesh& a, const Mesh& b, float k = 2.5f, int res = 44) {
    BVH ba, bb;
    ba.build(a);
    bb.build(b);
    Mesh out = sdf_detail::extract_isosurface_tet(a.bounds, res, [&](const Vec3& p) {
        float da = sdf_detail::signed_distance_mesh(ba, a, p);
        float db = sdf_detail::signed_distance_mesh(bb, b, p);
        return sdf_detail::smax_poly(da, -db, k);
    });
    if (out.tris.empty()) return csg_subtract(a, b);
    out.mat = a.mat;
    out.name = a.name + "_SmoothSub";
    return out;
}

// 3. Procedural 3D FBM Noise Vertex Displacement (terrains, asteroids, organic details)
inline Mesh apply_displace_noise(const Mesh& input, float scale = 0.2f, float amp = 2.0f, int octaves = 4) {
    Mesh m = input;
    if (m.verts.empty() || m.tris.empty()) return m;
    m.recompute_bounds_and_normals();
    octaves = std::clamp(octaves, 1, 8);

    std::vector<Vec3> vnorm(m.verts.size(), Vec3(0, 0, 0));
    for (size_t i = 0; i < m.tris.size(); ++i) {
        const auto& t = m.tris[i];
        const Vec3& fn = m.face_normals[i];
        vnorm[t[0]] += fn;
        vnorm[t[1]] += fn;
        vnorm[t[2]] += fn;
    }

    for (size_t i = 0; i < m.verts.size(); ++i) {
        Vec3 n = length_sq(vnorm[i]) > 1e-8f ? normalize(vnorm[i]) : Vec3(0, 1, 0);
        float disp = sdf_detail::fbm3(m.verts[i] * scale, octaves) * amp;
        m.verts[i] += n * disp;
    }
    m.is_box = false;
    m.is_rounded_box = false;
    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

} // namespace axm

#endif
