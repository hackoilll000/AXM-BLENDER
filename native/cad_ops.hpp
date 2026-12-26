#ifndef AXM_CAD_OPS_HPP
#define AXM_CAD_OPS_HPP

#include "geometry.hpp"
#include <vector>
#include <unordered_map>
#include <cmath>
#include <algorithm>
#include <string>

namespace axm {

namespace cad_detail {

inline double poly_signed_area_2d(const std::vector<Vec2>& pts) {
    double a = 0.0;
    size_t n = pts.size();
    for (size_t i = 0; i < n; ++i) {
        const Vec2& p = pts[i];
        const Vec2& q = pts[(i + 1) % n];
        a += static_cast<double>(p.x) * q.y - static_cast<double>(q.x) * p.y;
    }
    return a * 0.5;
}

inline bool point_in_tri_2d(const Vec2& p, const Vec2& a, const Vec2& b, const Vec2& c) {
    auto cross2 = [](const Vec2& o, const Vec2& u, const Vec2& v) -> double {
        return (static_cast<double>(u.x) - o.x) * (static_cast<double>(v.y) - o.y) -
               (static_cast<double>(u.y) - o.y) * (static_cast<double>(v.x) - o.x);
    };
    double c1 = cross2(a, b, p);
    double c2 = cross2(b, c, p);
    double c3 = cross2(c, a, p);
    return (c1 >= -1e-9 && c2 >= -1e-9 && c3 >= -1e-9);
}

// Robust ear-clipping triangulation for simple CCW 2D polygons (convex or concave)
inline std::vector<std::array<int, 3>> ear_clip_ccw(const std::vector<Vec2>& pts) {
    std::vector<std::array<int, 3>> out;
    int n = static_cast<int>(pts.size());
    if (n < 3) return out;
    std::vector<int> idx(n);
    for (int i = 0; i < n; ++i) idx[i] = i;

    auto cross2 = [](const Vec2& a, const Vec2& b, const Vec2& c) -> double {
        return (static_cast<double>(b.x) - a.x) * (static_cast<double>(c.y) - a.y) -
               (static_cast<double>(b.y) - a.y) * (static_cast<double>(c.x) - a.x);
    };

    int guard = n * n + 16;
    while (idx.size() > 3 && guard-- > 0) {
        bool clipped = false;
        size_t m = idx.size();
        for (size_t i = 0; i < m; ++i) {
            int i_prev = idx[(i + m - 1) % m];
            int i_curr = idx[i];
            int i_next = idx[(i + 1) % m];
            if (cross2(pts[i_prev], pts[i_curr], pts[i_next]) <= 1e-9) continue;
            bool inside = false;
            for (size_t j = 0; j < m; ++j) {
                int ij = idx[j];
                if (ij == i_prev || ij == i_curr || ij == i_next) continue;
                if (point_in_tri_2d(pts[ij], pts[i_prev], pts[i_curr], pts[i_next])) {
                    inside = true;
                    break;
                }
            }
            if (!inside) {
                out.push_back({i_prev, i_curr, i_next});
                idx.erase(idx.begin() + static_cast<long>(i));
                clipped = true;
                break;
            }
        }
        if (!clipped) break;
    }
    if (idx.size() == 3) {
        out.push_back({idx[0], idx[1], idx[2]});
    }
    return out;
}

} // namespace cad_detail

// 1. Extrude arbitrary 2D polygon (in XZ plane) along +Y by height (centered vertically around Y=0)
inline Mesh make_extrude(std::vector<Vec2> pts, float height) {
    // Clean consecutive duplicate points
    std::vector<Vec2> clean;
    for (const auto& p : pts) {
        if (clean.empty() || std::hypot(p.x - clean.back().x, p.y - clean.back().y) > 1e-5f) {
            clean.push_back(p);
        }
    }
    if (clean.size() > 1 && std::hypot(clean.front().x - clean.back().x, clean.front().y - clean.back().y) < 1e-5f) {
        clean.pop_back();
    }
    if (clean.size() < 3) return make_box(10, std::max(0.5f, height), 10);

    // Ensure CCW in 2D (x, z)
    if (cad_detail::poly_signed_area_2d(clean) < 0.0) {
        std::reverse(clean.begin(), clean.end());
    }

    auto cap_tris = cad_detail::ear_clip_ccw(clean);
    if (cap_tris.empty()) return make_box(10, std::max(0.5f, height), 10);

    int n = static_cast<int>(clean.size());
    float hy = std::max(0.05f, std::fabs(height)) * 0.5f;

    Mesh m;
    m.name = "Extrude";
    m.verts.reserve(static_cast<size_t>(n) * 2);
    // Bottom ring: 0..n-1, Top ring: n..2n-1
    for (int i = 0; i < n; ++i) m.verts.push_back({clean[i].x, -hy, clean[i].y});
    for (int i = 0; i < n; ++i) m.verts.push_back({clean[i].x,  hy, clean[i].y});

    // Side walls
    for (int i = 0; i < n; ++i) {
        int next = (i + 1) % n;
        int b0 = i, b1 = next;
        int t0 = n + i, t1 = n + next;
        m.tris.push_back({b0, b1, t1});
        m.tris.push_back({b0, t1, t0});
    }
    // Bottom cap (-Y) & Top cap (+Y)
    for (const auto& ct : cap_tris) {
        m.tris.push_back({ct[0], ct[2], ct[1]});
        m.tris.push_back({n + ct[0], n + ct[1], n + ct[2]});
    }

    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

// 2. Lathe Revolution (revolve 2D (radius, y) profile around Y axis)
// Produces guaranteed watertight solids:
//  - If angle_deg >= 359.9: closes top/bottom rings to axis centers whenever r > eps
//  - If angle_deg < 359.9: closes start & end cross-sections via ear-clipping
inline Mesh make_revolve(std::vector<Vec2> profile, int segs = 32, float angle_deg = 360.0f) {
    segs = std::clamp(segs, 6, 128);
    angle_deg = std::clamp(angle_deg, 15.0f, 360.0f);
    bool full_turn = (angle_deg >= 359.5f);

    // Deduplicate consecutive points and clamp negative radii
    std::vector<Vec2> prof;
    for (auto p : profile) {
        p.x = std::max(0.0f, p.x);
        if (prof.empty() || std::hypot(p.x - prof.back().x, p.y - prof.back().y) > 1e-4f) {
            prof.push_back(p);
        }
    }
    if (prof.size() < 2) return make_cylinder(5, 10, segs);

    // Detect if profile explicitly forms a closed loop (e.g. hollow nozzle wall or vase cross-section)
    bool closed_profile = prof.size() >= 3 &&
        std::hypot(prof.front().x - prof.back().x, prof.front().y - prof.back().y) < 1e-3f;
    if (closed_profile) prof.pop_back();

    // For partial revolution of an open profile, add axis endpoints so the solid wedge is watertight
    const float AXIS_EPS = 1e-3f;
    if (!closed_profile && !full_turn) {
        if (prof.front().x > AXIS_EPS) prof.insert(prof.begin(), Vec2{0.0f, prof.front().y});
        if (prof.back().x > AXIS_EPS)  prof.push_back(Vec2{0.0f, prof.back().y});
    }

    // For open profile on a full turn, cap endpoints cleanly onto the Y axis (r=0)
    bool need_bot_cap = !closed_profile && full_turn && prof.front().x > AXIS_EPS;
    bool need_top_cap = !closed_profile && full_turn && prof.back().x > AXIS_EPS;

    int P = static_cast<int>(prof.size());
    int rings = full_turn ? segs : (segs + 1);
    float max_rad = static_cast<float>(angle_deg * PI / 180.0);

    Mesh m;
    m.name = "Revolve";

    // Build shared axis-vertex IDs for points lying right on the Y axis (r <= AXIS_EPS)
    std::vector<int> axis_vid(P, -1);
    std::vector<std::vector<int>> ring_vid(rings, std::vector<int>(P, -1));

    for (int p = 0; p < P; ++p) {
        if (prof[p].x <= AXIS_EPS) {
            axis_vid[p] = static_cast<int>(m.verts.size());
            m.verts.push_back({0.0f, prof[p].y, 0.0f});
            for (int s = 0; s < rings; ++s) ring_vid[s][p] = axis_vid[p];
        } else {
            for (int s = 0; s < rings; ++s) {
                float theta = full_turn ? static_cast<float>(2.0 * PI * s / segs)
                                        : (max_rad * static_cast<float>(s) / static_cast<float>(segs));
                float r = std::max(0.0f, prof[p].x);
                ring_vid[s][p] = static_cast<int>(m.verts.size());
                m.verts.push_back({r * std::cos(theta), prof[p].y, r * std::sin(theta)});
            }
        }
    }

    int seg_count = closed_profile ? P : (P - 1);
    for (int s = 0; s < segs; ++s) {
        int ns = full_turn ? ((s + 1) % segs) : (s + 1);
        for (int p = 0; p < seg_count; ++p) {
            int np = (p + 1) % P;
            int a = ring_vid[s][p];
            int b = ring_vid[ns][p];
            int c = ring_vid[ns][np];
            int d = ring_vid[s][np];
            if (a != b && b != c && c != a) m.tris.push_back({a, b, c});
            if (a != c && c != d && d != a) m.tris.push_back({a, c, d});
        }
    }

    if (need_bot_cap) {
        int c_id = static_cast<int>(m.verts.size());
        m.verts.push_back({0.0f, prof.front().y, 0.0f});
        for (int s = 0; s < segs; ++s) {
            int ns = (s + 1) % segs;
            m.tris.push_back({c_id, ring_vid[ns][0], ring_vid[s][0]});
        }
    }
    if (need_top_cap) {
        int c_id = static_cast<int>(m.verts.size());
        m.verts.push_back({0.0f, prof.back().y, 0.0f});
        for (int s = 0; s < segs; ++s) {
            int ns = (s + 1) % segs;
            m.tris.push_back({c_id, ring_vid[s][P - 1], ring_vid[ns][P - 1]});
        }
    }

    // For partial revolution (< 360 deg), cap the two flat cut faces with winding opposing side walls
    if (!full_turn) {
        std::vector<Vec2> cap_poly = prof;
        bool flipped = false;
        if (cad_detail::poly_signed_area_2d(cap_poly) < 0.0) {
            std::reverse(cap_poly.begin(), cap_poly.end());
            flipped = true;
        }
        std::vector<int> start_map(cap_poly.size()), end_map(cap_poly.size());
        for (size_t i = 0; i < cap_poly.size(); ++i) {
            int p_idx = flipped ? (P - 1 - static_cast<int>(i)) : static_cast<int>(i);
            start_map[i] = ring_vid[0][p_idx];
            end_map[i]   = ring_vid[segs][p_idx];
        }
        auto ctris = cad_detail::ear_clip_ccw(cap_poly);
        for (const auto& ct : ctris) {
            int s0 = start_map[ct[0]], s1 = start_map[ct[1]], s2 = start_map[ct[2]];
            int e0 = end_map[ct[0]],   e1 = end_map[ct[1]],   e2 = end_map[ct[2]];
            if (!flipped) {
                if (s0 != s1 && s1 != s2 && s2 != s0) m.tris.push_back({s0, s1, s2});
                if (e0 != e1 && e1 != e2 && e2 != e0) m.tris.push_back({e0, e2, e1});
            } else {
                if (s0 != s1 && s1 != s2 && s2 != s0) m.tris.push_back({s0, s2, s1});
                if (e0 != e1 && e1 != e2 && e2 != e0) m.tris.push_back({e0, e1, e2});
            }
        }
    }

    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

// 3. Sweep circular cross-section along 3D Catmull-Rom smoothed spline using Bishop parallel transport
inline Mesh make_sweep(float radius, const std::vector<Vec3>& ctrl_pts, int segs = 16, int spline_samples_per_seg = 6) {
    radius = std::max(0.05f, radius);
    segs = std::clamp(segs, 6, 64);
    if (ctrl_pts.size() < 2) return make_cylinder(radius, 10.0f, segs);

    // Subdivide polyline smoothly with Catmull-Rom when >= 3 points
    std::vector<Vec3> path;
    if (ctrl_pts.size() == 2) {
        path = ctrl_pts;
    } else {
        int sub = std::clamp(spline_samples_per_seg, 2, 16);
        int n = static_cast<int>(ctrl_pts.size());
        for (int i = 0; i < n - 1; ++i) {
            Vec3 p0 = ctrl_pts[std::max(0, i - 1)];
            Vec3 p1 = ctrl_pts[i];
            Vec3 p2 = ctrl_pts[i + 1];
            Vec3 p3 = ctrl_pts[std::min(n - 1, i + 2)];
            int steps = (i == n - 2) ? sub : sub;
            for (int k = 0; k < steps; ++k) {
                float t = static_cast<float>(k) / static_cast<float>(sub);
                float t2 = t * t, t3 = t2 * t;
                Vec3 pt = (p1 * 2.0f + (p2 - p0) * t +
                          (p0 * 2.0f - p1 * 5.0f + p2 * 4.0f - p3) * t2 +
                          (-p0 + p1 * 3.0f - p2 * 3.0f + p3) * t3) * 0.5f;
                if (path.empty() || length(pt - path.back()) > 1e-4f) path.push_back(pt);
            }
        }
        if (length(ctrl_pts.back() - path.back()) > 1e-4f) path.push_back(ctrl_pts.back());
    }

    int N = static_cast<int>(path.size());
    if (N < 2) return make_cylinder(radius, 10.0f, segs);

    Mesh m;
    m.name = "Sweep";
    m.verts.reserve(static_cast<size_t>(N) * segs + 2);

    Vec3 prev_t = normalize(path[1] - path[0]);
    Vec3 normal, binormal;
    build_onb(prev_t, normal, binormal);

    for (int i = 0; i < N; ++i) {
        Vec3 tang;
        if (i == 0) tang = normalize(path[1] - path[0]);
        else if (i == N - 1) tang = normalize(path[N - 1] - path[N - 2]);
        else tang = normalize(path[i + 1] - path[i - 1]);

        if (i > 0) {
            // Parallel transport normal onto new tangent plane
            Vec3 rot_axis = cross(prev_t, tang);
            float sin_a = length(rot_axis);
            if (sin_a > 1e-5f) {
                Vec3 ax = rot_axis / sin_a;
                float cos_a = std::clamp(dot(prev_t, tang), -1.0f, 1.0f);
                normal = normalize(normal * cos_a + cross(ax, normal) * sin_a + ax * (dot(ax, normal) * (1.0f - cos_a)));
            }
            normal = normalize(normal - tang * dot(normal, tang));
            binormal = normalize(cross(tang, normal));
            prev_t = tang;
        }

        for (int s = 0; s < segs; ++s) {
            float a = static_cast<float>(2.0 * PI * s / segs);
            Vec3 offset = (normal * std::cos(a) + binormal * std::sin(a)) * radius;
            m.verts.push_back(path[i] + offset);
        }
    }

    // Side tube quads
    for (int i = 0; i < N - 1; ++i) {
        int r0 = i * segs;
        int r1 = (i + 1) * segs;
        for (int s = 0; s < segs; ++s) {
            int ns = (s + 1) % segs;
            m.tris.push_back({r0 + s, r0 + ns, r1 + ns});
            m.tris.push_back({r0 + s, r1 + ns, r1 + s});
        }
    }

    // Flat watertight end caps
    int start_c = static_cast<int>(m.verts.size());
    m.verts.push_back(path.front());
    int end_c = static_cast<int>(m.verts.size());
    m.verts.push_back(path.back());
    int last_ring = (N - 1) * segs;
    for (int s = 0; s < segs; ++s) {
        int ns = (s + 1) % segs;
        m.tris.push_back({start_c, ns, s});
        m.tris.push_back({end_c, last_ring + s, last_ring + ns});
    }

    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

// 4. Watertight Loop/Catmull-Clark Weighted Subdivision (1->4 triangles per face, preserves manifoldness)
inline Mesh apply_subdivide(const Mesh& input, int levels = 1) {
    levels = std::clamp(levels, 1, 3);
    Mesh cur = input;
    auto pack = [](uint32_t a, uint32_t b) -> uint64_t {
        return (static_cast<uint64_t>(std::min(a, b)) << 32) | static_cast<uint64_t>(std::max(a, b));
    };

    for (int lv = 0; lv < levels; ++lv) {
        int V = static_cast<int>(cur.verts.size());
        int F = static_cast<int>(cur.tris.size());
        if (V == 0 || F == 0) break;

        struct EdgeInfo {
            int v0 = -1, v1 = -1;
            int opp[2] = {-1, -1};
            int count = 0;
            int mid_vid = -1;
        };
        std::unordered_map<uint64_t, EdgeInfo> edges;
        edges.reserve(static_cast<size_t>(F) * 2);

        std::vector<std::vector<int>> adj(V);
        for (const auto& t : cur.tris) {
            for (int e = 0; e < 3; ++e) {
                int a = t[e], b = t[(e + 1) % 3], c = t[(e + 2) % 3];
                uint64_t k = pack(static_cast<uint32_t>(a), static_cast<uint32_t>(b));
                auto& ei = edges[k];
                if (ei.count == 0) {
                    ei.v0 = std::min(a, b);
                    ei.v1 = std::max(a, b);
                    adj[a].push_back(b);
                    adj[b].push_back(a);
                }
                if (ei.count < 2) ei.opp[ei.count] = c;
                ei.count++;
            }
        }

        // Compute new positions for original vertices (Loop / Catmull-Clark smooth weights)
        std::vector<Vec3> next_verts(V);
        for (int i = 0; i < V; ++i) {
            const auto& nbs = adj[i];
            int n = static_cast<int>(nbs.size());
            if (n < 3) {
                next_verts[i] = cur.verts[i];
                continue;
            }
            float beta = (n == 3) ? (3.0f / 16.0f) : (3.0f / (8.0f * static_cast<float>(n)));
            Vec3 sum(0, 0, 0);
            for (int nb : nbs) sum += cur.verts[nb];
            next_verts[i] = cur.verts[i] * (1.0f - static_cast<float>(n) * beta) + sum * beta;
        }

        // Create smooth midpoint vertices on every undirected edge
        for (auto& kv : edges) {
            EdgeInfo& ei = kv.second;
            ei.mid_vid = static_cast<int>(next_verts.size());
            if (ei.count == 2 && ei.opp[0] >= 0 && ei.opp[1] >= 0) {
                Vec3 p = (cur.verts[ei.v0] + cur.verts[ei.v1]) * 0.375f +
                         (cur.verts[ei.opp[0]] + cur.verts[ei.opp[1]]) * 0.125f;
                next_verts.push_back(p);
            } else {
                next_verts.push_back((cur.verts[ei.v0] + cur.verts[ei.v1]) * 0.5f);
            }
        }

        std::vector<std::array<int, 3>> next_tris;
        next_tris.reserve(static_cast<size_t>(F) * 4);
        for (const auto& t : cur.tris) {
            int a = t[0], b = t[1], c = t[2];
            int ab = edges[pack(a, b)].mid_vid;
            int bc = edges[pack(b, c)].mid_vid;
            int ca = edges[pack(c, a)].mid_vid;
            next_tris.push_back({a, ab, ca});
            next_tris.push_back({ab, b, bc});
            next_tris.push_back({ca, bc, c});
            next_tris.push_back({ab, bc, ca});
        }

        cur.verts = std::move(next_verts);
        cur.tris = std::move(next_tris);
        cur.is_box = false;
        cur.is_rounded_box = false;
        cur.ensure_outward_winding();
        cur.recompute_bounds_and_normals();
    }
    return cur;
}

// 5. Hollow (open-face shell or closed internal cavity when open_face == "none")
inline Mesh apply_hollow(const Mesh& m, float thickness, const std::string& open_face = "none") {
    if (open_face == "none" || open_face == "closed" || open_face.empty()) {
        Vec3 ctr = m.bounds.center();
        Vec3 ext = m.bounds.extent();
        float sx = std::max(0.1f, (ext.x - 2.0f * thickness) / std::max(0.01f, ext.x));
        float sy = std::max(0.1f, (ext.y - 2.0f * thickness) / std::max(0.01f, ext.y));
        float sz = std::max(0.1f, (ext.z - 2.0f * thickness) / std::max(0.01f, ext.z));
        Mesh inner = m;
        for (auto& v : inner.verts) {
            Vec3 r = v - ctr;
            v = ctr + Vec3(r.x * sx, r.y * sy, r.z * sz);
        }
        for (auto& t : inner.tris) std::swap(t[1], t[2]);
        Mesh out = merge_meshes({m, inner});
        out.mat = m.mat;
        out.name = m.name + "_Hollow";
        out.recompute_bounds_and_normals();
        return out;
    }
    return apply_shell(m, thickness, open_face);
}

// 6. Chamfer (flat 1-seg bevel or multi-segment chamfer)
inline Mesh apply_chamfer(const Mesh& m, float radius, int segs = 1, int mask = 7) {
    return apply_bevel(m, radius, std::max(1, segs), mask);
}

// 7. Mirror across symmetry plane (x, y, or z) producing a clean manifold twin solid
inline Mesh apply_mirror(const Mesh& m, const std::string& axis = "x") {
    Mesh mir = m;
    int ax = (axis == "y" || axis == "Y") ? 1 : ((axis == "z" || axis == "Z") ? 2 : 0);
    for (auto& v : mir.verts) v[ax] = -v[ax];
    for (auto& t : mir.tris) std::swap(t[1], t[2]);
    mir.recompute_bounds_and_normals();

    // Check if mirroring overlaps original; if intersecting, boolean union keeps it manifold
    Mesh out = csg_union(m, mir);
    out.mat = m.mat;
    out.name = m.name + "_Mirror";
    out.ensure_outward_winding();
    out.recompute_bounds_and_normals();
    return out;
}

// 8. Exact Half-Space Plane Clip + Ear-Clipped Capping (keeps dot(p, n) <= d, produces watertight mesh)
inline Mesh clip_mesh_by_plane(const Mesh& input, const Vec3& plane_n_in, float plane_d) {
    if (input.verts.empty() || input.tris.empty()) return Mesh{};
    Vec3d n_d = normalize(Vec3d(plane_n_in));
    double d_plane = static_cast<double>(plane_d);

    // Compute signed vertex distances and perturb tiny zeros so cuts never graze vertices ambiguously
    size_t V = input.verts.size();
    std::vector<double> sd(V);
    int in_count = 0;
    for (size_t i = 0; i < V; ++i) {
        double s = dot(Vec3d(input.verts[i]), n_d) - d_plane;
        if (std::fabs(s) < 1e-6) s = (s >= 0.0) ? 1e-6 : -1e-6;
        sd[i] = s;
        if (s <= 0.0) in_count++;
    }
    if (in_count == 0) return Mesh{};
    if (in_count == static_cast<int>(V)) {
        Mesh copy = input;
        copy.recompute_bounds_and_normals();
        return copy;
    }

    Mesh out;
    out.mat = input.mat;
    out.name = input.name;
    bool has_uv = (input.uvs.size() == input.verts.size());

    std::vector<int> old_to_new(V, -1);
    auto add_orig = [&](int ov) -> int {
        if (old_to_new[ov] >= 0) return old_to_new[ov];
        int nid = static_cast<int>(out.verts.size());
        out.verts.push_back(input.verts[ov]);
        if (has_uv) out.uvs.push_back(input.uvs[ov]);
        old_to_new[ov] = nid;
        return nid;
    };

    std::unordered_map<uint64_t, int> edge_inter;
    auto edge_key = [](int a, int b) -> uint64_t {
        uint32_t u = static_cast<uint32_t>(std::min(a, b));
        uint32_t v = static_cast<uint32_t>(std::max(a, b));
        return (static_cast<uint64_t>(u) << 32) | static_cast<uint64_t>(v);
    };
    auto intersect_edge = [&](int u, int v) -> int {
        uint64_t k = edge_key(u, v);
        auto it = edge_inter.find(k);
        if (it != edge_inter.end()) return it->second;
        double su = sd[u], sv = sd[v];
        double denom = sv - su;
        double t = std::fabs(denom) > 1e-12 ? (-su / denom) : 0.5;
        t = std::clamp(t, 0.0, 1.0);
        Vec3d pu(input.verts[u]), pv(input.verts[v]);
        Vec3 p = lerp(pu, pv, t).to_f();
        int nid = static_cast<int>(out.verts.size());
        out.verts.push_back(p);
        if (has_uv) {
            Vec2 uva = input.uvs[u], uvb = input.uvs[v];
            out.uvs.push_back({static_cast<float>(uva.x + (uvb.x - uva.x) * t),
                               static_cast<float>(uva.y + (uvb.y - uva.y) * t)});
        }
        edge_inter[k] = nid;
        return nid;
    };

    // Cap boundary directed edges (u -> v) paired opposite to open half-edges along cut plane
    std::vector<std::pair<int, int>> cap_edges;

    for (const auto& t : input.tris) {
        int v[3] = {t[0], t[1], t[2]};
        bool in[3] = {sd[v[0]] <= 0.0, sd[v[1]] <= 0.0, sd[v[2]] <= 0.0};
        int cnt = (in[0] ? 1 : 0) + (in[1] ? 1 : 0) + (in[2] ? 1 : 0);
        if (cnt == 0) continue;
        if (cnt == 3) {
            out.tris.push_back({add_orig(v[0]), add_orig(v[1]), add_orig(v[2])});
            continue;
        }
        // Rotate triangle cyclically so the lone vertex is at idx 0
        int rot = 0;
        if (cnt == 1) {
            rot = in[0] ? 0 : (in[1] ? 1 : 2);
            int a = v[rot], b = v[(rot + 1) % 3], c = v[(rot + 2) % 3];
            int na = add_orig(a);
            int nab = intersect_edge(a, b);
            int nac = intersect_edge(a, c);
            out.tris.push_back({na, nab, nac});
            if (nab != nac) cap_edges.push_back({nac, nab});
        } else { // cnt == 2: rotate so the lone OUT vertex is at index 2 (c)
            int out_i = !in[0] ? 0 : (!in[1] ? 1 : 2);
            int a = v[(out_i + 1) % 3];
            int b = v[(out_i + 2) % 3];
            int c = v[out_i];
            int na = add_orig(a);
            int nb = add_orig(b);
            int nac = intersect_edge(a, c);
            int nbc = intersect_edge(b, c);
            out.tris.push_back({na, nb, nbc});
            out.tris.push_back({na, nbc, nac});
            if (nac != nbc) cap_edges.push_back({nac, nbc});
        }
    }

    if (!out.tris.empty() && cap_edges.size() >= 3) {
        // Build right-handed ONB (u_ax x v_ax = +n) on cut plane
        Vec3 n = normalize(plane_n_in);
        Vec3 u_ax, v_ax;
        build_onb(n, u_ax, v_ax);
        if (dot(cross(u_ax, v_ax), n) < 0.0f) v_ax = -v_ax;

        // Chain directed cap edges into closed loops
        std::unordered_map<int, std::vector<int>> adj;
        for (const auto& e : cap_edges) adj[e.first].push_back(e.second);

        std::unordered_map<uint64_t, bool> used_edge;
        auto dkey = [](int a, int b) -> uint64_t {
            return (static_cast<uint64_t>(static_cast<uint32_t>(a)) << 32) | static_cast<uint32_t>(b);
        };

        struct CapLoop { std::vector<int> vids; std::vector<Vec2> pts; double area; };
        std::vector<CapLoop> loops;

        for (const auto& e0 : cap_edges) {
            if (used_edge[dkey(e0.first, e0.second)]) continue;
            CapLoop lp;
            int start = e0.first;
            int curr = e0.first;
            int next = e0.second;
            int guard = static_cast<int>(cap_edges.size()) + 4;
            while (guard-- > 0) {
                used_edge[dkey(curr, next)] = true;
                lp.vids.push_back(curr);
                const Vec3& p = out.verts[curr];
                lp.pts.push_back({dot(p, u_ax), dot(p, v_ax)});
                if (next == start) break;
                curr = next;
                const auto& cands = adj[curr];
                int picked = -1;
                for (int nx : cands) {
                    if (!used_edge[dkey(curr, nx)]) { picked = nx; break; }
                }
                if (picked < 0) break;
                next = picked;
            }
            if (lp.vids.size() >= 3) {
                lp.area = cad_detail::poly_signed_area_2d(lp.pts);
                loops.push_back(std::move(lp));
            }
        }

        for (auto& lp : loops) {
            if (lp.area > 1e-8) {
                auto ctris = cad_detail::ear_clip_ccw(lp.pts);
                for (const auto& ct : ctris) {
                    int i0 = lp.vids[ct[0]], i1 = lp.vids[ct[1]], i2 = lp.vids[ct[2]];
                    if (i0 != i1 && i1 != i2 && i2 != i0) out.tris.push_back({i0, i1, i2});
                }
            } else if (lp.area < -1e-8) {
                // Reverse interior hole/reversed loop for ear clipping, then flip tri winding to preserve directed boundary
                std::vector<Vec2> rev_pts = lp.pts;
                std::vector<int> rev_vids = lp.vids;
                std::reverse(rev_pts.begin(), rev_pts.end());
                std::reverse(rev_vids.begin(), rev_vids.end());
                auto ctris = cad_detail::ear_clip_ccw(rev_pts);
                for (const auto& ct : ctris) {
                    int i0 = rev_vids[ct[0]], i1 = rev_vids[ct[1]], i2 = rev_vids[ct[2]];
                    if (i0 != i1 && i1 != i2 && i2 != i0) out.tris.push_back({i0, i2, i1});
                }
            }
        }
    }

    weld_mesh(out, 1e-5);
    if (has_uv && out.uvs.size() != out.verts.size()) out.compute_auto_uv("box");
    out.ensure_outward_winding();
    out.recompute_bounds_and_normals();
    return out;
}

// 9. Voronoi-style / Half-Space Binary Partition Mesh Shatter into N Watertight Shards
inline std::vector<Mesh> fracture_mesh(const Mesh& input, int pieces = 6, uint32_t seed = 42u) {
    pieces = std::clamp(pieces, 2, 32);
    Mesh base = input;
    base.recompute_bounds_and_normals();
    std::vector<Mesh> shards;
    shards.push_back(std::move(base));

    Rng rng(static_cast<uint64_t>(seed) * 0x9E3779B97F4A7C15ULL + 12345ULL, 7ULL);
    int attempts = 0;
    while (static_cast<int>(shards.size()) < pieces && attempts < pieces * 8) {
        attempts++;
        // Pick largest shard by bounding box diagonal
        int best_idx = 0;
        float best_diag = -1.0f;
        for (int i = 0; i < static_cast<int>(shards.size()); ++i) {
            float d = length(shards[i].bounds.extent());
            if (d > best_diag) {
                best_diag = d;
                best_idx = i;
            }
        }
        if (best_diag < 1e-4f) break;

        Mesh target = shards[best_idx];
        Vec3 ctr = target.bounds.center();
        Vec3 ext = target.bounds.extent();

        // Random cutting plane biased slightly perpendicular to longest axis
        int max_ax = target.bounds.longest_axis();
        Vec3 rnd_dir(
            (rng.next_f32() - 0.5f) * 1.6f + (max_ax == 0 ? 1.1f : 0.0f),
            (rng.next_f32() - 0.5f) * 1.6f + (max_ax == 1 ? 1.1f : 0.0f),
            (rng.next_f32() - 0.5f) * 1.6f + (max_ax == 2 ? 1.1f : 0.0f)
        );
        Vec3 n = normalize(rnd_dir);
        float offset = (rng.next_f32() - 0.5f) * 0.28f * std::max({ext.x, ext.y, ext.z});
        Vec3 pt = ctr + n * offset;
        float d = dot(pt, n);

        Mesh left = clip_mesh_by_plane(target, n, d);
        Mesh right = clip_mesh_by_plane(target, -n, -d);

        if (left.tris.size() >= 4 && right.tris.size() >= 4) {
            TopologyReport tl = check_topology(left);
            TopologyReport tr = check_topology(right);
            if (tl.is_watertight && tr.is_watertight) {
                left.name = input.name + "_Shard_" + std::to_string(shards.size());
                right.name = input.name + "_Shard_" + std::to_string(shards.size() + 1);
                shards[best_idx] = std::move(left);
                shards.push_back(std::move(right));
                continue;
            }
        }
    }

    for (size_t i = 0; i < shards.size(); ++i) {
        shards[i].mat = input.mat;
        shards[i].name = input.name + "_Shard_" + std::to_string(i);
        shards[i].recompute_bounds_and_normals();
    }
    return shards;
}

// Combined fractured solid (merges N watertight fracture shards slightly separated so DSL inspection / export works)
inline Mesh apply_fracture(const Mesh& input, int pieces = 6, uint32_t seed = 42u, float gap_scale = 0.03f) {
    auto shards = fracture_mesh(input, pieces, seed);
    if (shards.size() <= 1) return input;
    Vec3 ctr = input.bounds.center();
    float diag = std::max(0.5f, length(input.bounds.extent()));
    for (auto& s : shards) {
        Vec3 sctr = s.bounds.center();
        Vec3 dir = length_sq(sctr - ctr) > 1e-6f ? normalize(sctr - ctr) : Vec3(0, 1, 0);
        s.move(dir.x * diag * gap_scale, dir.y * diag * gap_scale, dir.z * diag * gap_scale);
    }
    Mesh merged = merge_meshes(shards);
    merged.mat = input.mat;
    merged.name = input.name + "_Fractured";
    merged.recompute_bounds_and_normals();
    return merged;
}

} // namespace axm

#endif
