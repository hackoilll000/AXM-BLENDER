#ifndef AXM_MODIFIERS_V9_HPP
#define AXM_MODIFIERS_V9_HPP

#include "math3d.hpp"
#include "mesh.hpp"
#include "bvh.hpp"
#include "sdf.hpp"
#include "scene_json.hpp"
#include <vector>
#include <string>
#include <unordered_map>
#include <map>
#include <cmath>
#include <algorithm>
#include <cstdint>

namespace axm {

// Helper: area- and angle-weighted vertex normals (Mesh itself stores face_normals)
inline std::vector<Vec3> compute_weighted_vertex_normals(const Mesh& m) {
    std::vector<Vec3> vn(m.verts.size(), Vec3(0, 0, 0));
    if (m.verts.empty() || m.tris.empty()) return vn;
    auto corner_angle = [](const Vec3& u, const Vec3& v) {
        float lu = length(u), lv = length(v);
        if (lu < 1e-8f || lv < 1e-8f) return 0.0f;
        float cs = std::clamp(dot(u, v) / (lu * lv), -1.0f, 1.0f);
        return std::acos(cs);
    };
    for (const auto& t : m.tris) {
        const Vec3& a = m.verts[t[0]];
        const Vec3& b = m.verts[t[1]];
        const Vec3& c = m.verts[t[2]];
        Vec3 cr = cross(b - a, c - a);
        float area2 = length(cr);
        if (area2 < 1e-10f) continue;
        Vec3 fn = cr / area2;
        vn[t[0]] = vn[t[0]] + fn * (corner_angle(b - a, c - a) * area2);
        vn[t[1]] = vn[t[1]] + fn * (corner_angle(c - b, a - b) * area2);
        vn[t[2]] = vn[t[2]] + fn * (corner_angle(a - c, b - c) * area2);
    }
    for (auto& n : vn) {
        float l = length(n);
        n = l > 1e-8f ? (n / l) : Vec3(0, 1, 0);
    }
    return vn;
}

// =====================================================================
// 1. Weighted Normals Modifier (updates face normals & re-orients bounds)
// =====================================================================
inline Mesh apply_weighted_normals(const Mesh& input) {
    Mesh m = input;
    m.recompute_bounds_and_normals();
    if (m.verts.empty() || m.tris.empty()) return m;
    auto vn = compute_weighted_vertex_normals(m);
    for (size_t i = 0; i < m.tris.size(); ++i) {
        const auto& t = m.tris[i];
        Vec3 avg = vn[t[0]] + vn[t[1]] + vn[t[2]];
        float l = length(avg);
        if (l > 1e-8f) m.face_normals[i] = avg / l;
    }
    return m;
}

// =====================================================================
// 2. Merge Vertices by Distance (Edit Mode Weld)
// =====================================================================
inline Mesh apply_merge_by_distance(const Mesh& input, float eps = 1e-4f) {
    Mesh out;
    out.mat = input.mat;
    float inv_e = 1.0f / std::max(1e-6f, eps);
    auto quant = [&](const Vec3& p) -> int64_t {
        int64_t x = static_cast<int64_t>(std::llround(p.x * inv_e));
        int64_t y = static_cast<int64_t>(std::llround(p.y * inv_e));
        int64_t z = static_cast<int64_t>(std::llround(p.z * inv_e));
        return (x * 73856093LL) ^ (y * 19349663LL) ^ (z * 83492791LL);
    };
    std::unordered_map<int64_t, int> lut;
    std::vector<int> remap(input.verts.size(), 0);
    bool has_uv = input.uvs.size() == input.verts.size();
    for (size_t i = 0; i < input.verts.size(); ++i) {
        int64_t k = quant(input.verts[i]);
        auto it = lut.find(k);
        if (it != lut.end() && length(out.verts[it->second] - input.verts[i]) <= eps * 1.5f) {
            remap[i] = it->second;
        } else {
            int idx = static_cast<int>(out.verts.size());
            out.verts.push_back(input.verts[i]);
            if (has_uv) out.uvs.push_back(input.uvs[i]);
            lut[k] = idx;
            remap[i] = idx;
        }
    }
    for (const auto& t : input.tris) {
        int a = remap[t[0]], b = remap[t[1]], c = remap[t[2]];
        if (a != b && b != c && c != a) {
            out.tris.push_back({a, b, c});
        }
    }
    out.recompute_bounds_and_normals();
    return out;
}

// =====================================================================
// 3. Solidify Modifier (Shell Offset + Boundary Rim Stitching)
// =====================================================================
inline Mesh apply_solidify(const Mesh& input, float thickness = 0.25f) {
    if (input.verts.empty() || input.tris.empty()) return input;
    auto vn = compute_weighted_vertex_normals(input);
    int nv = static_cast<int>(input.verts.size());
    Mesh out;
    out.mat = input.mat;
    out.verts.resize(static_cast<size_t>(nv) * 2);
    bool has_uv = input.uvs.size() == input.verts.size();
    if (has_uv) out.uvs.resize(static_cast<size_t>(nv) * 2);
    for (int i = 0; i < nv; ++i) {
        out.verts[i] = input.verts[i];
        out.verts[nv + i] = input.verts[i] - vn[i] * thickness;
        if (has_uv) {
            out.uvs[i] = input.uvs[i];
            out.uvs[nv + i] = input.uvs[i];
        }
    }
    out.tris.reserve(input.tris.size() * 2 + static_cast<size_t>(nv));
    std::map<std::pair<int, int>, int> edge_count;
    for (const auto& t : input.tris) {
        out.tris.push_back(t);
        out.tris.push_back({nv + t[0], nv + t[2], nv + t[1]});
        edge_count[{t[0], t[1]}]++;
        edge_count[{t[1], t[2]}]++;
        edge_count[{t[2], t[0]}]++;
    }
    for (const auto& kv : edge_count) {
        int a = kv.first.first;
        int b = kv.first.second;
        if (edge_count.count({b, a}) == 0) {
            out.tris.push_back({a, nv + a, nv + b});
            out.tris.push_back({a, nv + b, b});
        }
    }
    out.recompute_bounds_and_normals();
    return out;
}

// =====================================================================
// 4. Decimate Modifier (Error-Minimizing Spatial Grid Clustering)
// =====================================================================
inline Mesh apply_decimate(const Mesh& input, float ratio = 0.5f) {
    float r = std::clamp(ratio, 0.05f, 1.0f);
    if (r >= 0.99f || input.tris.size() < 24) return input;
    Mesh m = input;
    m.recompute_bounds_and_normals();
    Vec3 sz = m.bounds.bmax - m.bounds.bmin;
    float max_dim = std::max({sz.x, sz.y, sz.z, 1e-4f});
    float target_v = std::max(8.0f, static_cast<float>(m.verts.size()) * r);
    int grid_n = std::clamp(static_cast<int>(std::ceil(std::cbrt(target_v * 2.2f))), 3, 64);
    float cell = max_dim / static_cast<float>(grid_n);
    float inv_cell = 1.0f / std::max(cell, 1e-6f);

    struct CellAcc { Vec3 sum{0, 0, 0}; Vec2 uv_sum{0, 0}; int count = 0; int out_idx = 0; };
    std::map<std::tuple<int, int, int>, CellAcc> cells;
    std::vector<std::tuple<int, int, int>> v_key(m.verts.size());
    bool has_uv = m.uvs.size() == m.verts.size();

    for (size_t i = 0; i < m.verts.size(); ++i) {
        Vec3 rel = (m.verts[i] - m.bounds.bmin) * inv_cell;
        auto key = std::make_tuple(
            static_cast<int>(std::floor(rel.x)),
            static_cast<int>(std::floor(rel.y)),
            static_cast<int>(std::floor(rel.z))
        );
        v_key[i] = key;
        auto& acc = cells[key];
        acc.sum = acc.sum + m.verts[i];
        if (has_uv) acc.uv_sum = acc.uv_sum + m.uvs[i];
        acc.count++;
    }

    Mesh out;
    out.mat = m.mat;
    out.verts.reserve(cells.size());
    if (has_uv) out.uvs.reserve(cells.size());
    for (auto& kv : cells) {
        kv.second.out_idx = static_cast<int>(out.verts.size());
        float inv_c = 1.0f / static_cast<float>(kv.second.count);
        out.verts.push_back(kv.second.sum * inv_c);
        if (has_uv) out.uvs.push_back(kv.second.uv_sum * inv_c);
    }
    out.tris.reserve(m.tris.size());
    for (const auto& t : m.tris) {
        int a = cells[v_key[t[0]]].out_idx;
        int b = cells[v_key[t[1]]].out_idx;
        int c = cells[v_key[t[2]]].out_idx;
        if (a != b && b != c && c != a) {
            Vec3 cr = cross(out.verts[b] - out.verts[a], out.verts[c] - out.verts[a]);
            if (length(cr) > 1e-8f) {
                out.tris.push_back({a, b, c});
            }
        }
    }
    if (out.tris.empty()) return input;
    out.recompute_bounds_and_normals();
    return out;
}

// =====================================================================
// 5. Voxel Remesh (Signed Distance Isosurface Reconstruction)
// =====================================================================
inline Mesh apply_voxel_remesh(const Mesh& input, int res = 28) {
    int r = std::clamp(res, 10, 64);
    Mesh m = input;
    m.recompute_bounds_and_normals();
    BVH bvh;
    bvh.build(m);
    Vec3 pad = (m.bounds.bmax - m.bounds.bmin) * 0.14f + Vec3(0.05f, 0.05f, 0.05f);
    AABB box{m.bounds.bmin - pad, m.bounds.bmax + pad};
    Mesh out = sdf_detail::extract_isosurface_tet(box, r, [&](const Vec3& p) {
        return sdf_detail::signed_distance_mesh(bvh, m, p);
    });
    if (out.tris.empty()) return input;
    out.mat = m.mat;
    out.recompute_bounds_and_normals();
    return out;
}

// =====================================================================
// 6. Lattice / FFD Deformers (Twist, Bend, Taper along Y)
// =====================================================================
inline Mesh apply_lattice_twist(const Mesh& input, float total_deg = 90.0f) {
    Mesh m = input;
    m.recompute_bounds_and_normals();
    float h = std::max(1e-4f, m.bounds.bmax.y - m.bounds.bmin.y);
    float rad = total_deg * static_cast<float>(PI) / 180.0f;
    for (auto& v : m.verts) {
        float t = std::clamp((v.y - m.bounds.bmin.y) / h, 0.0f, 1.0f);
        float a = rad * (t - 0.5f);
        float cs = std::cos(a), sn = std::sin(a);
        float nx = v.x * cs - v.z * sn;
        float nz = v.x * sn + v.z * cs;
        v.x = nx;
        v.z = nz;
    }
    m.recompute_bounds_and_normals();
    return m;
}

inline Mesh apply_lattice_bend(const Mesh& input, float total_deg = 45.0f) {
    Mesh m = input;
    if (std::fabs(total_deg) < 0.05f) return m;
    m.recompute_bounds_and_normals();
    float y0 = m.bounds.bmin.y;
    float h = std::max(1e-4f, m.bounds.bmax.y - y0);
    float rad = total_deg * static_cast<float>(PI) / 180.0f;
    float R = h / rad;
    for (auto& v : m.verts) {
        float t = (v.y - y0) / h;
        float ang = t * rad;
        float rx = R - v.x;
        v.x = R - rx * std::cos(ang);
        v.y = y0 + rx * std::sin(ang);
    }
    m.recompute_bounds_and_normals();
    return m;
}

inline Mesh apply_lattice_taper(const Mesh& input, float top_scale = 0.45f) {
    Mesh m = input;
    m.recompute_bounds_and_normals();
    float y0 = m.bounds.bmin.y;
    float h = std::max(1e-4f, m.bounds.bmax.y - y0);
    for (auto& v : m.verts) {
        float t = std::clamp((v.y - y0) / h, 0.0f, 1.0f);
        float s = 1.0f + (top_scale - 1.0f) * t;
        v.x *= s;
        v.z *= s;
    }
    m.recompute_bounds_and_normals();
    return m;
}

// =====================================================================
// 7. Screw / Helical Generator (Watertight)
// =====================================================================
inline Mesh make_screw_profile(float radius = 1.2f, float tube_r = 0.25f, float pitch = 1.2f,
                               float turns = 2.5f, int steps = 48, int profile_segs = 10) {
    steps = std::max(12, steps);
    profile_segs = std::max(6, profile_segs);
    Mesh m;
    float total_h = pitch * turns;
    for (int i = 0; i <= steps; ++i) {
        float u = static_cast<float>(i) / static_cast<float>(steps);
        float theta = u * turns * 2.0f * static_cast<float>(PI);
        float cx = std::cos(theta) * radius;
        float cz = std::sin(theta) * radius;
        float cy = (u - 0.5f) * total_h;
        Vec3 rad_dir(std::cos(theta), 0.0f, std::sin(theta));
        Vec3 up_dir(0.0f, 1.0f, 0.0f);
        for (int j = 0; j < profile_segs; ++j) {
            float phi = (static_cast<float>(j) / static_cast<float>(profile_segs)) * 2.0f * static_cast<float>(PI);
            Vec3 p = Vec3(cx, cy, cz) + rad_dir * (std::cos(phi) * tube_r) + up_dir * (std::sin(phi) * tube_r);
            m.verts.push_back(p);
            m.uvs.push_back({u * turns, static_cast<float>(j) / static_cast<float>(profile_segs)});
        }
    }
    for (int i = 0; i < steps; ++i) {
        int r0 = i * profile_segs;
        int r1 = (i + 1) * profile_segs;
        for (int j = 0; j < profile_segs; ++j) {
            int jn = (j + 1) % profile_segs;
            m.tris.push_back({r0 + j, r1 + jn, r1 + j});
            m.tris.push_back({r0 + j, r0 + jn, r1 + jn});
        }
    }
    int c_start = static_cast<int>(m.verts.size());
    m.verts.push_back(Vec3(radius, -0.5f * total_h, 0.0f));
    m.uvs.push_back({0.5f, 0.5f});
    int c_end = static_cast<int>(m.verts.size());
    float th_end = turns * 2.0f * static_cast<float>(PI);
    m.verts.push_back(Vec3(std::cos(th_end) * radius, 0.5f * total_h, std::sin(th_end) * radius));
    m.uvs.push_back({0.5f, 0.5f});
    int last_ring = steps * profile_segs;
    for (int j = 0; j < profile_segs; ++j) {
        int jn = (j + 1) % profile_segs;
        m.tris.push_back({c_start, jn, j});
        m.tris.push_back({c_end, last_ring + j, last_ring + jn});
    }
    m.recompute_bounds_and_normals();
    return m;
}

// =====================================================================
// 8. Cubic Bezier Curve Tube Extrusion (Watertight)
// =====================================================================
inline Mesh make_bezier_tube(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3,
                             float radius = 0.25f, int steps = 24, int segs = 12) {
    steps = std::max(4, steps);
    segs = std::max(6, segs);
    auto eval_b = [&](float t) {
        float u = 1.0f - t;
        return p0 * (u * u * u) + p1 * (3.0f * u * u * t) + p2 * (3.0f * u * t * t) + p3 * (t * t * t);
    };
    auto eval_t = [&](float t) {
        float u = 1.0f - t;
        Vec3 d = (p1 - p0) * (3.0f * u * u) + (p2 - p1) * (6.0f * u * t) + (p3 - p2) * (3.0f * t * t);
        float l = length(d);
        return l > 1e-6f ? (d / l) : Vec3(0, 1, 0);
    };
    Mesh m;
    Vec3 prev_n(1, 0, 0);
    Vec3 t0 = eval_t(0.0f);
    if (std::fabs(dot(prev_n, t0)) > 0.9f) prev_n = Vec3(0, 0, 1);
    for (int i = 0; i <= steps; ++i) {
        float u = static_cast<float>(i) / static_cast<float>(steps);
        Vec3 c = eval_b(u);
        Vec3 tg = eval_t(u);
        Vec3 n = prev_n - tg * dot(prev_n, tg);
        float nl = length(n);
        n = nl > 1e-6f ? (n / nl) : Vec3(1, 0, 0);
        Vec3 b = normalize(cross(tg, n));
        prev_n = n;
        for (int j = 0; j < segs; ++j) {
            float phi = (static_cast<float>(j) / static_cast<float>(segs)) * 2.0f * static_cast<float>(PI);
            m.verts.push_back(c + n * (std::cos(phi) * radius) + b * (std::sin(phi) * radius));
            m.uvs.push_back({u, static_cast<float>(j) / static_cast<float>(segs)});
        }
    }
    for (int i = 0; i < steps; ++i) {
        int r0 = i * segs, r1 = (i + 1) * segs;
        for (int j = 0; j < segs; ++j) {
            int jn = (j + 1) % segs;
            m.tris.push_back({r0 + j, r1 + jn, r1 + j});
            m.tris.push_back({r0 + j, r0 + jn, r1 + jn});
        }
    }
    int cs = static_cast<int>(m.verts.size());
    m.verts.push_back(p0); m.uvs.push_back({0, 0.5f});
    int ce = static_cast<int>(m.verts.size());
    m.verts.push_back(p3); m.uvs.push_back({1, 0.5f});
    int last = steps * segs;
    for (int j = 0; j < segs; ++j) {
        int jn = (j + 1) % segs;
        m.tris.push_back({cs, jn, j});
        m.tris.push_back({ce, last + j, last + jn});
    }
    m.recompute_bounds_and_normals();
    return m;
}

// =====================================================================
// 9. Edit-Mode Top Extrude / Inset Stretch
// =====================================================================
inline Mesh apply_extrude_top(const Mesh& input, float height = 1.0f, float inset = 0.85f) {
    Mesh m = input;
    m.recompute_bounds_and_normals();
    float ymax = m.bounds.bmax.y;
    float ymin = m.bounds.bmin.y;
    float h = std::max(1e-4f, ymax - ymin);
    float thresh = ymax - h * 0.12f;
    for (auto& v : m.verts) {
        if (v.y >= thresh) {
            v.y += height;
            v.x *= inset;
            v.z *= inset;
        }
    }
    m.recompute_bounds_and_normals();
    return m;
}

// =====================================================================
// 10. UV Chart Unwrap & Shelf Atlas Packing (6-Axis Projection Islands)
// =====================================================================
inline Mesh apply_uv_pack_atlas(const Mesh& input, float padding = 0.02f) {
    Mesh m = input;
    m.recompute_bounds_and_normals();
    auto vn = compute_weighted_vertex_normals(m);
    Vec3 sz = m.bounds.bmax - m.bounds.bmin;
    float max_d = std::max({sz.x, sz.y, sz.z, 1e-4f});
    const float cw = 1.0f / 3.0f;
    const float ch = 1.0f / 2.0f;
    m.uvs.assign(m.verts.size(), Vec2(0.0f, 0.0f));
    for (size_t i = 0; i < m.verts.size(); ++i) {
        const Vec3& p = m.verts[i];
        const Vec3& n = vn[i];
        Vec3 rel = (p - m.bounds.bmin) / max_d;
        float ax = std::fabs(n.x), ay = std::fabs(n.y), az = std::fabs(n.z);
        int chart = 0;
        float u = 0.5f, v = 0.5f;
        if (ax >= ay && ax >= az) {
            chart = n.x >= 0 ? 0 : 1;
            u = rel.z; v = rel.y;
        } else if (ay >= ax && ay >= az) {
            chart = n.y >= 0 ? 2 : 3;
            u = rel.x; v = rel.z;
        } else {
            chart = n.z >= 0 ? 4 : 5;
            u = rel.x; v = rel.y;
        }
        int col = chart % 3, row = chart / 3;
        u = std::clamp(u, 0.0f, 1.0f);
        v = std::clamp(v, 0.0f, 1.0f);
        m.uvs[i] = Vec2(
            col * cw + padding + u * (cw - 2.0f * padding),
            row * ch + padding + v * (ch - 2.0f * padding)
        );
    }
    return m;
}

// =====================================================================
// 11. Real Shader Node Graph JSON Evaluator
// =====================================================================
inline float sg_hash31(int x, int y, int z) {
    uint32_t h = static_cast<uint32_t>(x) * 374761393u +
                 static_cast<uint32_t>(y) * 668265263u +
                 static_cast<uint32_t>(z) * 2147483647u;
    h = (h ^ (h >> 13u)) * 1274126177u;
    h ^= (h >> 16u);
    return (h & 0xFFFFFFu) / static_cast<float>(0x1000000u);
}

inline float sg_noise3(const Vec3& p) {
    int ix = static_cast<int>(std::floor(p.x));
    int iy = static_cast<int>(std::floor(p.y));
    int iz = static_cast<int>(std::floor(p.z));
    float fx = p.x - ix, fy = p.y - iy, fz = p.z - iz;
    float ux = fx * fx * (3.0f - 2.0f * fx);
    float uy = fy * fy * (3.0f - 2.0f * fy);
    float uz = fz * fz * (3.0f - 2.0f * fz);
    auto l = [](float a, float b, float t) { return a + (b - a) * t; };
    float c000 = sg_hash31(ix, iy, iz), c100 = sg_hash31(ix + 1, iy, iz);
    float c010 = sg_hash31(ix, iy + 1, iz), c110 = sg_hash31(ix + 1, iy + 1, iz);
    float c001 = sg_hash31(ix, iy, iz + 1), c101 = sg_hash31(ix + 1, iy, iz + 1);
    float c011 = sg_hash31(ix, iy + 1, iz + 1), c111 = sg_hash31(ix + 1, iy + 1, iz + 1);
    return l(l(l(c000, c100, ux), l(c010, c110, ux), uy),
             l(l(c001, c101, ux), l(c011, c111, ux), uy), uz);
}

inline float sg_voronoi3(const Vec3& p) {
    int ix = static_cast<int>(std::floor(p.x));
    int iy = static_cast<int>(std::floor(p.y));
    int iz = static_cast<int>(std::floor(p.z));
    float best = 9.0f;
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                int cx = ix + dx, cy = iy + dy, cz = iz + dz;
                Vec3 fp(cx + sg_hash31(cx, cy, cz),
                        cy + sg_hash31(cx + 13, cy + 7, cz + 3),
                        cz + sg_hash31(cx + 29, cy + 17, cz + 11));
                float d = length(fp - p);
                if (d < best) best = d;
            }
        }
    }
    return std::clamp(best, 0.0f, 1.0f);
}

struct ShaderGraphOut {
    Vec3 albedo;
    float roughness;
    float metallic;
    bool active = false;
};

inline ShaderGraphOut evaluate_shader_graph_json(const std::string& json_src,
                                                 const Vec3& local_p, const Vec2& uv,
                                                 const Vec3& base_albedo,
                                                 float base_rough, float base_metal) {
    ShaderGraphOut out{base_albedo, base_rough, base_metal, false};
    if (json_src.empty() || json_src.front() != '{') return out;
    try {
        JsonParser parser(json_src);
        JsonValue root = parser.parse();
        if (!root.is_obj() || !root.has("nodes") || !root.get("nodes").is_arr()) return out;
        Vec3 coord = local_p;
        float scalar = 0.5f;
        Vec3 col_a = base_albedo;
        Vec3 col_b = base_albedo * 0.25f;
        Vec3 cur_col = base_albedo;
        float cur_rough = base_rough;
        float cur_metal = base_metal;
        for (const auto& nd : root.get("nodes").arr) {
            if (!nd.is_obj()) continue;
            std::string type = nd.get("type").as_s("");
            if (type == "mapping") {
                float sc = nd.get("scale").as_f(1.0f);
                coord = local_p * sc;
                if (nd.has("offset") && nd.get("offset").is_arr() && nd.get("offset").arr.size() >= 3) {
                    const auto& o = nd.get("offset").arr;
                    coord = coord + Vec3(o[0].as_f(0), o[1].as_f(0), o[2].as_f(0));
                }
            } else if (type == "noise") {
                float sc = nd.get("scale").as_f(1.5f);
                scalar = sg_noise3(coord * sc);
                cur_col = Vec3(scalar, scalar, scalar);
            } else if (type == "voronoi") {
                float sc = nd.get("scale").as_f(2.0f);
                scalar = sg_voronoi3(coord * sc);
                cur_col = Vec3(scalar, scalar, scalar);
            } else if (type == "wave") {
                float sc = nd.get("scale").as_f(4.0f);
                scalar = 0.5f + 0.5f * std::sin((coord.x + coord.z) * sc);
                cur_col = Vec3(scalar, scalar, scalar);
            } else if (type == "checker") {
                float sc = nd.get("scale").as_f(4.0f);
                int ix = static_cast<int>(std::floor(uv.x * sc + coord.x * 0.1f));
                int iy = static_cast<int>(std::floor(uv.y * sc + coord.z * 0.1f));
                scalar = ((ix + iy) & 1) == 0 ? 1.0f : 0.0f;
                cur_col = Vec3(scalar, scalar, scalar);
            } else if (type == "gradient") {
                scalar = std::clamp(uv.y, 0.0f, 1.0f);
                cur_col = Vec3(scalar, scalar, scalar);
            } else if (type == "colorramp") {
                if (nd.has("color_a") && nd.get("color_a").is_arr() && nd.get("color_a").arr.size() >= 3) {
                    const auto& a = nd.get("color_a").arr;
                    col_a = Vec3(a[0].as_f(col_a.x), a[1].as_f(col_a.y), a[2].as_f(col_a.z));
                }
                if (nd.has("color_b") && nd.get("color_b").is_arr() && nd.get("color_b").arr.size() >= 3) {
                    const auto& b = nd.get("color_b").arr;
                    col_b = Vec3(b[0].as_f(col_b.x), b[1].as_f(col_b.y), b[2].as_f(col_b.z));
                }
                cur_col = lerp(col_a, col_b, std::clamp(scalar, 0.0f, 1.0f));
            } else if (type == "math") {
                std::string op = nd.get("op").as_s("multiply");
                float val = nd.get("value").as_f(1.0f);
                if (op == "add") scalar += val;
                else if (op == "subtract") scalar -= val;
                else if (op == "power") scalar = std::pow(std::max(0.0f, scalar), val);
                else scalar *= val;
                scalar = std::clamp(scalar, 0.0f, 1.0f);
            } else if (type == "mix_rgb") {
                float fac = nd.get("fac").as_f(scalar);
                cur_col = lerp(base_albedo, cur_col, std::clamp(fac, 0.0f, 1.0f));
            } else if (type == "principled_bsdf") {
                if (nd.get("use_color_output").as_b(true)) out.albedo = clamp01(cur_col);
                if (nd.has("roughness_from_fac") && nd.get("roughness_from_fac").as_b(false)) {
                    float rmin = nd.get("rough_min").as_f(0.1f);
                    float rmax = nd.get("rough_max").as_f(0.85f);
                    cur_rough = rmin + (rmax - rmin) * std::clamp(scalar, 0.0f, 1.0f);
                }
                out.roughness = std::clamp(cur_rough, 0.04f, 1.0f);
                out.metallic = std::clamp(cur_metal, 0.0f, 1.0f);
                out.active = true;
            }
        }
        if (!out.active) {
            out.albedo = clamp01(cur_col);
            out.roughness = std::clamp(cur_rough, 0.04f, 1.0f);
            out.active = true;
        }
    } catch (...) {
        return out;
    }
    return out;
}

} // namespace axm

#endif
