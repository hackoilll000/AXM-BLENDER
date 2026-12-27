#ifndef AXM_MESH_HPP
#define AXM_MESH_HPP

#include "math3d.hpp"
#include <vector>
#include <array>
#include <unordered_map>
#include <cstdint>
#include <string>

namespace axm {

struct Material {
    std::string name = "AXM_PrincipledBSDF";
    Vec3 albedo{0.82f, 0.52f, 0.22f};
    float metallic = 0.65f;
    float roughness = 0.24f;
    float clearcoat = 0.25f;
    float clearcoat_roughness = 0.08f;
    float sheen = 0.0f;
    float anisotropy = 0.0f;
    float ior = 1.45f;
    float transmission = 0.0f;
    float opacity = 1.0f;
    float subsurface = 0.0f;
    Vec3 subsurface_color{0.92f, 0.36f, 0.24f};
    Vec3 subsurface_radius{1.0f, 0.4f, 0.25f};
    Vec3 emission{0.0f, 0.0f, 0.0f};
    float emission_strength = 0.0f;
    float volume_density = 0.0f;
    float volume_emission = 0.0f;
    bool shadow_catcher = false;
    std::string texture = "none"; // none|wood|brushed_metal|carbon_fiber|marble|concrete|checker|noise_bump|image|city_windows|asphalt|car_paint|tech_panel|brick|water_ripples|fabric
    float texture_scale = 1.0f;
    float bump_strength = 0.0f;
    bool triplanar = false;
    std::string albedo_map;
    std::string normal_map;
    std::string roughness_map;
    std::string shader_graph_json;
};

struct TopologyReport {
    int vert_count = 0;
    int edge_count = 0;
    int tri_count = 0;
    int open_edges = 0;
    int non_manifold_edges = 0;
    int repeated_half_edges = 0;
    int degenerate_count = 0;
    int nan_count = 0;
    int euler_characteristic = 0;
    bool is_manifold = false;
    bool is_watertight = false;
    bool outward_normals_ok = true;
    double signed_volume = 0.0;
};

struct Mesh {
    std::vector<Vec3> verts;
    std::vector<std::array<int, 3>> tris;
    std::vector<Vec3> face_normals;
    std::vector<Vec2> uvs;
    Material mat;
    AABB bounds;
    std::string name = "AXM_Mesh";

    // Optional parametric hints for exact analytic bevel/shell operations
    bool is_box = false;
    Vec3 box_dims{0, 0, 0};
    Vec3 box_center{0, 0, 0};
    bool is_rounded_box = false;
    float bevel_r = 0.0f;
    int bevel_segs = 0;
    int bevel_mask = 0; // 1=top, 2=bottom, 4=vertical, 7=all

    void recompute_bounds_and_normals() {
        bounds = AABB{};
        for (const auto& v : verts) {
            if (is_finite(v)) bounds.expand(v);
        }
        face_normals.resize(tris.size());
        for (size_t i = 0; i < tris.size(); ++i) {
            const auto& t = tris[i];
            if (t[0] >= 0 && t[1] >= 0 && t[2] >= 0 &&
                (size_t)t[0] < verts.size() && (size_t)t[1] < verts.size() && (size_t)t[2] < verts.size()) {
                Vec3 e1 = verts[t[1]] - verts[t[0]];
                Vec3 e2 = verts[t[2]] - verts[t[0]];
                face_normals[i] = normalize(cross(e1, e2));
            } else {
                face_normals[i] = {0, 1, 0};
            }
        }
    }

    // Generate automatic box/triplanar or cylindrical UV coordinates when missing
    void compute_auto_uv(const std::string& mode = "box") {
        if (verts.empty()) return;
        recompute_bounds_and_normals();
        Vec3 ext = bounds.extent();
        Vec3 ctr = bounds.center();
        float inv_x = ext.x > 1e-5f ? 1.0f / ext.x : 1.0f;
        float inv_y = ext.y > 1e-5f ? 1.0f / ext.y : 1.0f;
        float inv_z = ext.z > 1e-5f ? 1.0f / ext.z : 1.0f;

        std::vector<Vec3> vnorm(verts.size(), Vec3(0, 0, 0));
        for (size_t i = 0; i < tris.size(); ++i) {
            const auto& t = tris[i];
            const Vec3& fn = face_normals[i];
            vnorm[t[0]] += fn;
            vnorm[t[1]] += fn;
            vnorm[t[2]] += fn;
        }

        uvs.resize(verts.size());
        for (size_t i = 0; i < verts.size(); ++i) {
            const Vec3& p = verts[i];
            if (mode == "cylindrical") {
                float u = static_cast<float>(std::atan2(p.z - ctr.z, p.x - ctr.x) / (2.0 * PI) + 0.5);
                float v = (p.y - bounds.bmin.y) * inv_y;
                uvs[i] = {u, v};
            } else {
                Vec3 n = length_sq(vnorm[i]) > 1e-8f ? normalize(vnorm[i]) : Vec3(0, 1, 0);
                float ax = std::fabs(n.x), ay = std::fabs(n.y), az = std::fabs(n.z);
                Vec3 rel = p - bounds.bmin;
                if (ay >= ax && ay >= az) uvs[i] = {rel.x * inv_x, rel.z * inv_z};
                else if (ax >= az) uvs[i] = {rel.z * inv_z, rel.y * inv_y};
                else uvs[i] = {rel.x * inv_x, rel.y * inv_y};
            }
        }
    }

    double compute_signed_volume() const {
        double vol = 0.0;
        for (const auto& t : tris) {
            Vec3d a(verts[t[0]]), b(verts[t[1]]), c(verts[t[2]]);
            vol += dot(a, cross(b, c)) / 6.0;
        }
        return vol;
    }

    void ensure_outward_winding() {
        if (tris.empty()) return;
        double vol = compute_signed_volume();
        if (vol < 0.0) {
            for (auto& t : tris) std::swap(t[1], t[2]);
            recompute_bounds_and_normals();
        }
    }

    void move(float dx, float dy, float dz) {
        Vec3 d(dx, dy, dz);
        for (auto& v : verts) v += d;
        box_center += d;
        recompute_bounds_and_normals();
    }

    void rotate(float rx, float ry, float rz) {
        Vec3 deg(rx, ry, rz);
        for (auto& v : verts) v = rotate_euler_deg(v, deg);
        is_box = false;
        is_rounded_box = false;
        recompute_bounds_and_normals();
    }

    void scale(float sx, float sy, float sz) {
        Vec3 s(sx, sy, sz);
        for (auto& v : verts) v *= s;
        if (sx * sy * sz < 0.0f) {
            for (auto& t : tris) std::swap(t[1], t[2]);
        }
        is_box = false;
        is_rounded_box = false;
        recompute_bounds_and_normals();
    }

    void ground() {
        recompute_bounds_and_normals();
        if (std::isfinite(bounds.bmin.y)) {
            move(0.0f, -bounds.bmin.y, 0.0f);
        }
    }
};

// Real Half-Edge / Edge-Hash Manifold & Watertight Validator
inline TopologyReport check_topology(const Mesh& m) {
    TopologyReport rep;
    rep.vert_count = static_cast<int>(m.verts.size());
    rep.tri_count = static_cast<int>(m.tris.size());

    // 1. Check NaN/Inf vertices
    for (const auto& v : m.verts) {
        if (!is_finite(v)) rep.nan_count++;
    }

    // 2. Track undirected edge counts and directed half-edge counts
    auto pack_edge = [](uint32_t a, uint32_t b) -> uint64_t {
        return (static_cast<uint64_t>(a) << 32) | static_cast<uint64_t>(b);
    };

    std::unordered_map<uint64_t, int> undirected_counts;
    std::unordered_map<uint64_t, int> directed_counts;
    undirected_counts.reserve(m.tris.size() * 2);
    directed_counts.reserve(m.tris.size() * 3);

    double vol = 0.0;
    for (const auto& t : m.tris) {
        int i0 = t[0], i1 = t[1], i2 = t[2];
        if (i0 < 0 || i1 < 0 || i2 < 0 ||
            i0 >= rep.vert_count || i1 >= rep.vert_count || i2 >= rep.vert_count) {
            rep.degenerate_count++;
            continue;
        }
        if (i0 == i1 || i1 == i2 || i2 == i0) {
            rep.degenerate_count++;
            continue;
        }
        const Vec3d a(m.verts[i0]), b(m.verts[i1]), c(m.verts[i2]);
        Vec3d cr = cross(b - a, c - a);
        double area2 = length(cr);
        if (!std::isfinite(area2) || area2 < 1e-8) {
            rep.degenerate_count++;
        }
        vol += dot(a, cross(b, c)) / 6.0;

        int verts3[3] = {i0, i1, i2};
        for (int e = 0; e < 3; ++e) {
            uint32_t u = static_cast<uint32_t>(verts3[e]);
            uint32_t v = static_cast<uint32_t>(verts3[(e + 1) % 3]);
            directed_counts[pack_edge(u, v)]++;
            uint32_t lo = std::min(u, v), hi = std::max(u, v);
            undirected_counts[pack_edge(lo, hi)]++;
        }
    }

    rep.edge_count = static_cast<int>(undirected_counts.size());
    for (const auto& kv : undirected_counts) {
        if (kv.second < 2) rep.open_edges++;
        else if (kv.second > 2) rep.non_manifold_edges++;
    }
    for (const auto& kv : directed_counts) {
        if (kv.second > 1) rep.repeated_half_edges++;
    }

    rep.signed_volume = vol;
    rep.euler_characteristic = rep.vert_count - rep.edge_count + rep.tri_count;
    rep.outward_normals_ok = (vol > 0.0) || (rep.open_edges > 0);
    rep.is_manifold = (rep.non_manifold_edges == 0) && (rep.repeated_half_edges == 0);
    rep.is_watertight = rep.is_manifold &&
                        (rep.open_edges == 0) &&
                        (rep.degenerate_count == 0) &&
                        (rep.nan_count == 0) &&
                        (rep.tri_count > 0) &&
                        (vol > 0.0);
    return rep;
}

} // namespace axm

#endif
