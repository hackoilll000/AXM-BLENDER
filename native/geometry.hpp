#ifndef AXM_GEOMETRY_HPP
#define AXM_GEOMETRY_HPP

#include "mesh.hpp"
#include <vector>
#include <unordered_map>
#include <cmath>
#include <algorithm>

namespace axm {

// Spatial hash welding of nearly-coincident vertices
inline void weld_mesh(Mesh& m, double eps = 1e-4) {
    if (m.verts.empty() || m.tris.empty()) return;
    const double inv_eps = 1.0 / eps;

    struct Key {
        int64_t x, y, z;
        bool operator==(const Key& o) const { return x == o.x && y == o.y && z == o.z; }
    };
    struct KeyHash {
        size_t operator()(const Key& k) const {
            size_t h = static_cast<size_t>(k.x) * 73856093u;
            h ^= static_cast<size_t>(k.y) * 19349663u;
            h ^= static_cast<size_t>(k.z) * 83492791u;
            return h;
        }
    };

    bool has_uv = (m.uvs.size() == m.verts.size());
    std::unordered_map<Key, int, KeyHash> map;
    map.reserve(m.verts.size() * 2);
    std::vector<Vec3> new_verts;
    std::vector<Vec2> new_uvs;
    new_verts.reserve(m.verts.size());
    if (has_uv) new_uvs.reserve(m.verts.size());
    std::vector<int> remap(m.verts.size(), -1);

    for (size_t i = 0; i < m.verts.size(); ++i) {
        const Vec3& v = m.verts[i];
        if (!is_finite(v)) continue;
        int64_t kx = static_cast<int64_t>(std::llround(static_cast<double>(v.x) * inv_eps));
        int64_t ky = static_cast<int64_t>(std::llround(static_cast<double>(v.y) * inv_eps));
        int64_t kz = static_cast<int64_t>(std::llround(static_cast<double>(v.z) * inv_eps));
        Key key{kx, ky, kz};

        auto it = map.find(key);
        int id = -1;
        if (it != map.end()) {
            id = it->second;
        } else {
            // Check immediate neighbors to avoid bucket boundary splits
            for (int dx = -1; dx <= 1 && id < 0; ++dx) {
                for (int dy = -1; dy <= 1 && id < 0; ++dy) {
                    for (int dz = -1; dz <= 1 && id < 0; ++dz) {
                        if (dx == 0 && dy == 0 && dz == 0) continue;
                        auto nit = map.find({kx + dx, ky + dy, kz + dz});
                        if (nit != map.end()) {
                            const Vec3& ex = new_verts[nit->second];
                            if (length_sq(v - ex) <= static_cast<float>(eps * eps)) {
                                id = nit->second;
                            }
                        }
                    }
                }
            }
            if (id < 0) {
                id = static_cast<int>(new_verts.size());
                new_verts.push_back(v);
                if (has_uv) new_uvs.push_back(m.uvs[i]);
                map[key] = id;
            }
        }
        remap[i] = id;
    }

    // Filter degenerate triangles
    std::vector<std::array<int, 3>> new_tris;
    new_tris.reserve(m.tris.size());
    for (const auto& t : m.tris) {
        int a = remap[t[0]], b = remap[t[1]], c = remap[t[2]];
        if (a < 0 || b < 0 || c < 0) continue;
        if (a == b || b == c || c == a) continue;
        Vec3d va(new_verts[a]), vb(new_verts[b]), vc(new_verts[c]);
        if (length(cross(vb - va, vc - va)) < 1e-7) continue;
        new_tris.push_back({a, b, c});
    }

    // Cancel exact duplicate opposite triangles
    auto tri_key = [](int a, int b, int c) -> uint64_t {
        int x[3] = {a, b, c};
        std::sort(x, x + 3);
        return (static_cast<uint64_t>(x[0]) * 1000003ULL + static_cast<uint64_t>(x[1])) * 1000003ULL + static_cast<uint64_t>(x[2]);
    };
    std::unordered_map<uint64_t, std::vector<size_t>> dup_map;
    dup_map.reserve(new_tris.size());
    for (size_t i = 0; i < new_tris.size(); ++i) {
        dup_map[tri_key(new_tris[i][0], new_tris[i][1], new_tris[i][2])].push_back(i);
    }
    std::vector<bool> dead(new_tris.size(), false);
    for (const auto& kv : dup_map) {
        const auto& ids = kv.second;
        if (ids.size() < 2) continue;
        for (size_t i = 0; i < ids.size(); ++i) {
            if (dead[ids[i]]) continue;
            auto ti = new_tris[ids[i]];
            for (size_t j = i + 1; j < ids.size(); ++j) {
                if (dead[ids[j]]) continue;
                auto tj = new_tris[ids[j]];
                // Check if opposite orientation
                bool opp = (ti[0] == tj[0] && ti[1] == tj[2] && ti[2] == tj[1]) ||
                           (ti[0] == tj[1] && ti[1] == tj[0] && ti[2] == tj[2]) ||
                           (ti[0] == tj[2] && ti[1] == tj[1] && ti[2] == tj[0]);
                if (opp) {
                    dead[ids[i]] = true;
                    dead[ids[j]] = true;
                    break;
                }
            }
        }
    }

    std::vector<std::array<int, 3>> cleaned;
    cleaned.reserve(new_tris.size());
    for (size_t i = 0; i < new_tris.size(); ++i) {
        if (!dead[i]) cleaned.push_back(new_tris[i]);
    }

    // Compact unused vertices
    std::vector<int> used(new_verts.size(), -1);
    std::vector<Vec3> final_verts;
    std::vector<Vec2> final_uvs;
    final_verts.reserve(new_verts.size());
    if (has_uv) final_uvs.reserve(new_uvs.size());
    for (auto& t : cleaned) {
        for (int k = 0; k < 3; ++k) {
            if (used[t[k]] < 0) {
                used[t[k]] = static_cast<int>(final_verts.size());
                final_verts.push_back(new_verts[t[k]]);
                if (has_uv) final_uvs.push_back(new_uvs[t[k]]);
            }
            t[k] = used[t[k]];
        }
    }

    m.verts = std::move(final_verts);
    m.tris = std::move(cleaned);
    if (has_uv) m.uvs = std::move(final_uvs);
    else m.uvs.clear();
    m.recompute_bounds_and_normals();
}

// Split any T-junctions so every shared edge has exact matching vertex endpoints
inline void fix_tjunctions(Mesh& m, double eps = 2e-3) {
    if (m.tris.empty() || m.verts.empty()) return;

    for (int pass = 0; pass < 4; ++pass) {
        // First find boundary (open) edges to prioritize vertices lying on them
        auto pack = [](uint32_t a, uint32_t b) -> uint64_t {
            return (static_cast<uint64_t>(a) << 32) | static_cast<uint64_t>(b);
        };
        std::unordered_map<uint64_t, int> ec;
        ec.reserve(m.tris.size() * 2);
        for (const auto& t : m.tris) {
            for (int e = 0; e < 3; ++e) {
                uint32_t u = t[e], v = t[(e + 1) % 3];
                ec[pack(std::min(u, v), std::max(u, v))]++;
            }
        }
        bool has_open = false;
        std::unordered_map<int, bool> on_open;
        for (const auto& kv : ec) {
            if (kv.second == 1) {
                has_open = true;
                on_open[static_cast<int>(kv.first >> 32)] = true;
                on_open[static_cast<int>(kv.first & 0xFFFFFFFFu)] = true;
            }
        }
        if (!has_open) break;

        std::vector<int> open_verts;
        open_verts.reserve(on_open.size());
        for (const auto& kv : on_open) open_verts.push_back(kv.first);

        int splits = 0;
        std::vector<std::array<int, 3>> out_tris;
        out_tris.reserve(m.tris.size() + 64);

        for (const auto& t : m.tris) {
            bool did_split = false;
            for (int e = 0; e < 3 && !did_split; ++e) {
                int a = t[e];
                int b = t[(e + 1) % 3];
                int c = t[(e + 2) % 3];
                // Only check edges that are themselves open
                if (ec[pack(std::min(a, b), std::max(a, b))] != 1) continue;

                Vec3d pa(m.verts[a]), pb(m.verts[b]);
                Vec3d ab = pb - pa;
                double ab_len2 = dot(ab, ab);
                if (ab_len2 < 1e-10) continue;
                double ab_len = std::sqrt(ab_len2);

                int best_p = -1;
                double best_dist = eps;
                for (int p : open_verts) {
                    if (p == a || p == b || p == c) continue;
                    Vec3d pp(m.verts[p]);
                    double param = dot(pp - pa, ab) / ab_len2;
                    if (param <= 1e-5 || param >= 1.0 - 1e-5) continue;
                    Vec3d proj = pa + ab * param;
                    double d = length(pp - proj);
                    if (d < best_dist && param * ab_len > 1e-4 && (1.0 - param) * ab_len > 1e-4) {
                        best_dist = d;
                        best_p = p;
                    }
                }
                if (best_p >= 0) {
                    out_tris.push_back({a, best_p, c});
                    out_tris.push_back({best_p, b, c});
                    did_split = true;
                    splits++;
                }
            }
            if (!did_split) out_tris.push_back(t);
        }
        m.tris = std::move(out_tris);
        if (splits == 0) break;
    }
    m.recompute_bounds_and_normals();
}

// =====================================================================
// Exact Watertight Procedural Primitives (Indexed, Outward CCW Winding)
// =====================================================================

inline Mesh make_box(float w, float h, float d) {
    Mesh m;
    m.name = "Box";
    m.is_box = true;
    m.box_dims = {w, h, d};
    m.box_center = {0, 0, 0};
    float hx = w * 0.5f, hy = h * 0.5f, hz = d * 0.5f;
    m.verts = {
        {-hx, -hy, -hz}, { hx, -hy, -hz}, { hx,  hy, -hz}, {-hx,  hy, -hz}, // 0..3 (-Z)
        {-hx, -hy,  hz}, { hx, -hy,  hz}, { hx,  hy,  hz}, {-hx,  hy,  hz}  // 4..7 (+Z)
    };
    m.tris = {
        // +Z front
        {4, 5, 6}, {4, 6, 7},
        // -Z back
        {1, 0, 3}, {1, 3, 2},
        // +X right
        {5, 1, 2}, {5, 2, 6},
        // -X left
        {0, 4, 7}, {0, 7, 3},
        // +Y top
        {7, 6, 2}, {7, 2, 3},
        // -Y bottom
        {0, 1, 5}, {0, 5, 4}
    };
    m.recompute_bounds_and_normals();
    return m;
}

// Exact watertight beveled/rounded box via single-lattice projection onto rounded box SDF
// mask bits: 1=top(+y edges), 2=bottom(-y edges), 4=vertical edges, 7=all
inline Mesh make_rounded_box(float w, float h, float d, float r, int segs, int mask = 7, Vec3 center = {0,0,0}) {
    float hx = w * 0.5f, hy = h * 0.5f, hz = d * 0.5f;
    r = std::clamp(r, 0.0f, std::min({hx, hy, hz}) * 0.95f);
    segs = std::clamp(segs, 1, 12);
    if (r < 1e-4f) {
        Mesh b = make_box(w, h, d);
        b.move(center.x, center.y, center.z);
        return b;
    }

    // Build non-uniform lattice coordinates along each axis:
    // segs steps along [-h, -h+r], 1 flat step, segs steps along [+h-r, +h]
    auto make_axis_coords = [&](float half, bool neg_bevel, bool pos_bevel) -> std::vector<float> {
        std::vector<float> c;
        if (neg_bevel) {
            for (int i = 0; i <= segs; ++i) {
                float t = static_cast<float>(i) / segs;
                float angle = static_cast<float>(PI * 0.5) * t;
                c.push_back((-half + r) - r * std::cos(angle));
            }
        } else {
            c.push_back(-half);
        }
        if (pos_bevel) {
            for (int i = 0; i <= segs; ++i) {
                float t = static_cast<float>(i) / segs;
                float angle = static_cast<float>(PI * 0.5) * t;
                c.push_back((half - r) + r * std::sin(angle));
            }
        } else {
            c.push_back(half);
        }
        return c;
    };

    bool bev_all = (mask & 7) == 7;
    bool bev_x = bev_all || (mask & 4) || (mask & 1) || (mask & 2);
    bool bev_y_neg = bev_all || (mask & 2);
    bool bev_y_pos = bev_all || (mask & 1);
    bool bev_z = bev_all || (mask & 4) || (mask & 1) || (mask & 2);

    std::vector<float> cx = make_axis_coords(hx, bev_x, bev_x);
    std::vector<float> cy = make_axis_coords(hy, bev_y_neg, bev_y_pos);
    std::vector<float> cz = make_axis_coords(hz, bev_z, bev_z);

    int nx = static_cast<int>(cx.size()) - 1;
    int ny = static_cast<int>(cy.size()) - 1;
    int nz = static_cast<int>(cz.size()) - 1;

    // Project lattice boundary point onto rounded box surface
    auto project = [&](float x, float y, float z) -> Vec3 {
        float ix = hx - r, iy = hy - r, iz = hz - r;
        float bx = bev_x ? std::clamp(x, -ix, ix) : std::clamp(x, -hx, hx);
        float by_lo = bev_y_neg ? -iy : -hy;
        float by_hi = bev_y_pos ?  iy :  hy;
        float by = std::clamp(y, by_lo, by_hi);
        float bz = bev_z ? std::clamp(z, -iz, iz) : std::clamp(z, -hz, hz);

        // If selective mask (e.g. only top edges or only vertical edges), relax rounding selectively
        if (!bev_all) {
            if ((mask & 1) && !(mask & 2) && !(mask & 4)) {
                // Only top edges beveled
                if (y < hy - r) return Vec3(x, y, z) + center;
                by = hy - r;
            } else if ((mask & 2) && !(mask & 1) && !(mask & 4)) {
                if (y > -hy + r) return Vec3(x, y, z) + center;
                by = -hy + r;
            } else if ((mask & 4) && !(mask & 1) && !(mask & 2)) {
                by = y;
            }
        }

        Vec3 p(x, y, z);
        Vec3 c(bx, by, bz);
        Vec3 dvec = p - c;
        float dl = length(dvec);
        if (dl > 1e-6f) {
            return c + dvec * (r / dl) + center;
        }
        return p + center;
    };

    // Map 3D lattice index (i, j, k) on surface uniquely to vertex ID
    auto pack_ijk = [](int i, int j, int k) -> uint64_t {
        return (static_cast<uint64_t>(i) << 32) | (static_cast<uint64_t>(j) << 16) | static_cast<uint64_t>(k);
    };
    std::unordered_map<uint64_t, int> vmap;
    Mesh m;
    m.name = "RoundedBox";
    m.is_rounded_box = true;
    m.box_dims = {w, h, d};
    m.box_center = center;
    m.bevel_r = r;
    m.bevel_segs = segs;
    m.bevel_mask = mask;

    auto get_v = [&](int i, int j, int k) -> int {
        uint64_t key = pack_ijk(i, j, k);
        auto it = vmap.find(key);
        if (it != vmap.end()) return it->second;
        int id = static_cast<int>(m.verts.size());
        m.verts.push_back(project(cx[i], cy[j], cz[k]));
        vmap[key] = id;
        return id;
    };

    auto add_quad = [&](int a, int b, int c, int d_) {
        m.tris.push_back({a, b, c});
        m.tris.push_back({a, c, d_});
    };

    // +Z (k = nz)
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
            add_quad(get_v(i, j, nz), get_v(i + 1, j, nz), get_v(i + 1, j + 1, nz), get_v(i, j + 1, nz));
    // -Z (k = 0)
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
            add_quad(get_v(i + 1, j, 0), get_v(i, j, 0), get_v(i, j + 1, 0), get_v(i + 1, j + 1, 0));
    // +X (i = nx)
    for (int j = 0; j < ny; ++j)
        for (int k = 0; k < nz; ++k)
            add_quad(get_v(nx, j, k + 1), get_v(nx, j, k), get_v(nx, j + 1, k), get_v(nx, j + 1, k + 1));
    // -X (i = 0)
    for (int j = 0; j < ny; ++j)
        for (int k = 0; k < nz; ++k)
            add_quad(get_v(0, j, k), get_v(0, j, k + 1), get_v(0, j + 1, k + 1), get_v(0, j + 1, k));
    // +Y (j = ny)
    for (int k = 0; k < nz; ++k)
        for (int i = 0; i < nx; ++i)
            add_quad(get_v(i, ny, k + 1), get_v(i + 1, ny, k + 1), get_v(i + 1, ny, k), get_v(i, ny, k));
    // -Y (j = 0)
    for (int k = 0; k < nz; ++k)
        for (int i = 0; i < nx; ++i)
            add_quad(get_v(i, 0, k), get_v(i + 1, 0, k), get_v(i + 1, 0, k + 1), get_v(i, 0, k + 1));

    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

inline Mesh make_cylinder(float r, float h, int segs = 32) {
    segs = std::max(3, segs);
    float hy = h * 0.5f;
    Mesh m;
    m.name = "Cylinder";
    // Bottom ring: 0..segs-1, Top ring: segs..2*segs-1, Bottom center, Top center
    for (int i = 0; i < segs; ++i) {
        float a = static_cast<float>(2.0 * PI * i / segs);
        m.verts.push_back({r * std::cos(a), -hy, r * std::sin(a)});
    }
    for (int i = 0; i < segs; ++i) {
        float a = static_cast<float>(2.0 * PI * i / segs);
        m.verts.push_back({r * std::cos(a),  hy, r * std::sin(a)});
    }
    int bot_c = static_cast<int>(m.verts.size());
    m.verts.push_back({0.0f, -hy, 0.0f});
    int top_c = static_cast<int>(m.verts.size());
    m.verts.push_back({0.0f,  hy, 0.0f});

    for (int i = 0; i < segs; ++i) {
        int next = (i + 1) % segs;
        int b0 = i, b1 = next;
        int t0 = segs + i, t1 = segs + next;
        // Side (outward CCW)
        m.tris.push_back({b0, t0, t1});
        m.tris.push_back({b0, t1, b1});
        // Bottom cap (-Y)
        m.tris.push_back({bot_c, b0, b1});
        // Top cap (+Y)
        m.tris.push_back({top_c, t1, t0});
    }
    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

inline Mesh make_cone(float r1, float r2, float h, int segs = 32) {
    segs = std::max(3, segs);
    if (r1 < 1e-4f && r2 < 1e-4f) return make_box(1, 1, 1);
    float hy = h * 0.5f;
    Mesh m;
    m.name = "Cone";

    if (r2 < 1e-4f) {
        // Pointed cone (top apex)
        for (int i = 0; i < segs; ++i) {
            float a = static_cast<float>(2.0 * PI * i / segs);
            m.verts.push_back({r1 * std::cos(a), -hy, r1 * std::sin(a)});
        }
        int bot_c = static_cast<int>(m.verts.size());
        m.verts.push_back({0, -hy, 0});
        int apex = static_cast<int>(m.verts.size());
        m.verts.push_back({0,  hy, 0});
        for (int i = 0; i < segs; ++i) {
            int next = (i + 1) % segs;
            m.tris.push_back({i, apex, next});
            m.tris.push_back({bot_c, i, next});
        }
    } else if (r1 < 1e-4f) {
        // Inverted cone (bottom apex)
        for (int i = 0; i < segs; ++i) {
            float a = static_cast<float>(2.0 * PI * i / segs);
            m.verts.push_back({r2 * std::cos(a), hy, r2 * std::sin(a)});
        }
        int top_c = static_cast<int>(m.verts.size());
        m.verts.push_back({0,  hy, 0});
        int apex = static_cast<int>(m.verts.size());
        m.verts.push_back({0, -hy, 0});
        for (int i = 0; i < segs; ++i) {
            int next = (i + 1) % segs;
            m.tris.push_back({apex, i, next});
            m.tris.push_back({top_c, next, i});
        }
    } else {
        // Frustum
        for (int i = 0; i < segs; ++i) {
            float a = static_cast<float>(2.0 * PI * i / segs);
            m.verts.push_back({r1 * std::cos(a), -hy, r1 * std::sin(a)});
        }
        for (int i = 0; i < segs; ++i) {
            float a = static_cast<float>(2.0 * PI * i / segs);
            m.verts.push_back({r2 * std::cos(a),  hy, r2 * std::sin(a)});
        }
        int bot_c = static_cast<int>(m.verts.size());
        m.verts.push_back({0, -hy, 0});
        int top_c = static_cast<int>(m.verts.size());
        m.verts.push_back({0,  hy, 0});
        for (int i = 0; i < segs; ++i) {
            int next = (i + 1) % segs;
            int b0 = i, b1 = next, t0 = segs + i, t1 = segs + next;
            m.tris.push_back({b0, t0, t1});
            m.tris.push_back({b0, t1, b1});
            m.tris.push_back({bot_c, b0, b1});
            m.tris.push_back({top_c, t1, t0});
        }
    }
    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

inline Mesh make_sphere(float r, int segs = 24, int rings = 16) {
    segs = std::max(6, segs);
    rings = std::max(4, rings);
    Mesh m;
    m.name = "Sphere";

    // Single north pole (0) and south pole (last) for zero degenerate triangles
    m.verts.push_back({0, r, 0});
    for (int j = 1; j < rings; ++j) {
        float phi = static_cast<float>(PI * j / rings);
        float sp = std::sin(phi), cp = std::cos(phi);
        for (int i = 0; i < segs; ++i) {
            float theta = static_cast<float>(2.0 * PI * i / segs);
            m.verts.push_back({r * sp * std::cos(theta), r * cp, r * sp * std::sin(theta)});
        }
    }
    int south = static_cast<int>(m.verts.size());
    m.verts.push_back({0, -r, 0});

    // North cap
    for (int i = 0; i < segs; ++i) {
        int next = (i + 1) % segs;
        m.tris.push_back({0, 1 + next, 1 + i});
    }
    // Middle rings
    for (int j = 0; j < rings - 2; ++j) {
        int r0 = 1 + j * segs;
        int r1 = r0 + segs;
        for (int i = 0; i < segs; ++i) {
            int next = (i + 1) % segs;
            m.tris.push_back({r0 + i, r0 + next, r1 + next});
            m.tris.push_back({r0 + i, r1 + next, r1 + i});
        }
    }
    // South cap
    int last_ring = 1 + (rings - 2) * segs;
    for (int i = 0; i < segs; ++i) {
        int next = (i + 1) % segs;
        m.tris.push_back({south, last_ring + i, last_ring + next});
    }
    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

inline Mesh make_torus(float major_r, float minor_r, int maj_segs = 32, int min_segs = 16) {
    maj_segs = std::max(8, maj_segs);
    min_segs = std::max(6, min_segs);
    Mesh m;
    m.name = "Torus";
    for (int i = 0; i < maj_segs; ++i) {
        float u = static_cast<float>(2.0 * PI * i / maj_segs);
        float cu = std::cos(u), su = std::sin(u);
        for (int j = 0; j < min_segs; ++j) {
            float v = static_cast<float>(2.0 * PI * j / min_segs);
            float cv = std::cos(v), sv = std::sin(v);
            m.verts.push_back({(major_r + minor_r * cv) * cu, minor_r * sv, (major_r + minor_r * cv) * su});
        }
    }
    for (int i = 0; i < maj_segs; ++i) {
        int ni = (i + 1) % maj_segs;
        for (int j = 0; j < min_segs; ++j) {
            int nj = (j + 1) % min_segs;
            int a = i * min_segs + j;
            int b = ni * min_segs + j;
            int c = ni * min_segs + nj;
            int d_ = i * min_segs + nj;
            m.tris.push_back({a, c, b});
            m.tris.push_back({a, d_, c});
        }
    }
    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

inline Mesh merge_meshes(const std::vector<Mesh>& parts) {
    Mesh out;
    if (!parts.empty()) out.mat = parts[0].mat;
    for (const auto& p : parts) {
        int base = static_cast<int>(out.verts.size());
        out.verts.insert(out.verts.end(), p.verts.begin(), p.verts.end());
        for (const auto& t : p.tris) {
            out.tris.push_back({t[0] + base, t[1] + base, t[2] + base});
        }
    }
    out.recompute_bounds_and_normals();
    return out;
}

// =====================================================================
// Double-Precision BSP-Tree CSG Boolean Engine (Union / Cut / Intersect)
// =====================================================================

namespace csg_detail {

constexpr double CSG_EPS = 1e-6;

struct Plane {
    Vec3d normal;
    double w = 0.0;
    Plane() = default;
    Plane(const Vec3d& n, double w_) : normal(n), w(w_) {}
    static Plane from_points(const Vec3d& a, const Vec3d& b, const Vec3d& c) {
        Vec3d n = normalize(cross(b - a, c - a));
        return {n, dot(n, a)};
    }
    void flip() { normal = -normal; w = -w; }
};

struct Polygon {
    std::vector<Vec3d> verts;
    Plane plane;
    Polygon() = default;
    explicit Polygon(std::vector<Vec3d> vs) : verts(std::move(vs)) {
        if (verts.size() >= 3) {
            // Pick best non-collinear triple
            Vec3d n(0, 0, 0);
            for (size_t i = 0; i < verts.size(); ++i) {
                const Vec3d& a = verts[i];
                const Vec3d& b = verts[(i + 1) % verts.size()];
                n.x += (a.y - b.y) * (a.z + b.z);
                n.y += (a.z - b.z) * (a.x + b.x);
                n.z += (a.x - b.x) * (a.y + b.y);
            }
            plane.normal = normalize(n);
            plane.w = dot(plane.normal, verts[0]);
        }
    }
    void flip() {
        std::reverse(verts.begin(), verts.end());
        plane.flip();
    }
};

inline void split_polygon(const Plane& plane, const Polygon& poly,
                          std::vector<Polygon>& coplanar_front,
                          std::vector<Polygon>& coplanar_back,
                          std::vector<Polygon>& front,
                          std::vector<Polygon>& back) {
    constexpr int COPLANAR = 0, FRONT = 1, BACK = 2, SPANNING = 3;
    int poly_type = 0;
    std::vector<int> types(poly.verts.size());
    std::vector<double> dists(poly.verts.size());
    for (size_t i = 0; i < poly.verts.size(); ++i) {
        double t = dot(plane.normal, poly.verts[i]) - plane.w;
        dists[i] = t;
        int tp = (t < -CSG_EPS) ? BACK : ((t > CSG_EPS) ? FRONT : COPLANAR);
        poly_type |= tp;
        types[i] = tp;
    }

    if (poly_type == COPLANAR) {
        if (dot(plane.normal, poly.plane.normal) > 0.0) coplanar_front.push_back(poly);
        else coplanar_back.push_back(poly);
    } else if (poly_type == FRONT) {
        front.push_back(poly);
    } else if (poly_type == BACK) {
        back.push_back(poly);
    } else {
        std::vector<Vec3d> f, b;
        f.reserve(poly.verts.size() + 2);
        b.reserve(poly.verts.size() + 2);
        for (size_t i = 0; i < poly.verts.size(); ++i) {
            size_t j = (i + 1) % poly.verts.size();
            int ti = types[i], tj = types[j];
            const Vec3d& vi = poly.verts[i];
            const Vec3d& vj = poly.verts[j];
            if (ti != BACK) f.push_back(vi);
            if (ti != FRONT) b.push_back(vi);
            if ((ti | tj) == SPANNING) {
                // Canonical endpoint ordering guarantees bit-identical split vertices across shared edges
                auto lex_less = [](const Vec3d& a, const Vec3d& b) -> bool {
                    if (a.x != b.x) return a.x < b.x;
                    if (a.y != b.y) return a.y < b.y;
                    return a.z < b.z;
                };
                Vec3d p0 = vi, p1 = vj;
                if (lex_less(p1, p0)) std::swap(p0, p1);
                double denom = dot(plane.normal, p1 - p0);
                Vec3d v;
                if (std::fabs(denom) > 1e-14) {
                    double t = std::clamp((plane.w - dot(plane.normal, p0)) / denom, 0.0, 1.0);
                    v = lerp(p0, p1, t);
                } else {
                    v = lerp(p0, p1, 0.5);
                }
                f.push_back(v);
                b.push_back(v);
            }
        }
        if (f.size() >= 3) { Polygon pf(std::move(f)); pf.plane = poly.plane; front.push_back(std::move(pf)); }
        if (b.size() >= 3) { Polygon pb(std::move(b)); pb.plane = poly.plane; back.push_back(std::move(pb)); }
    }
}

struct Node {
    Plane plane;
    bool has_plane = false;
    Node* front = nullptr;
    Node* back = nullptr;
    std::vector<Polygon> polygons;

    ~Node() { delete front; delete back; }

    void invert() {
        for (auto& p : polygons) p.flip();
        if (has_plane) plane.flip();
        if (front) front->invert();
        if (back) back->invert();
        std::swap(front, back);
    }

    std::vector<Polygon> clip_polygons(const std::vector<Polygon>& polys) const {
        if (!has_plane) return polys;
        std::vector<Polygon> f, b;
        for (const auto& p : polys) {
            split_polygon(plane, p, f, b, f, b);
        }
        if (front) f = front->clip_polygons(f);
        if (back) b = back->clip_polygons(b);
        else b.clear();
        f.insert(f.end(), b.begin(), b.end());
        return f;
    }

    void clip_to(const Node& bsp) {
        polygons = bsp.clip_polygons(polygons);
        if (front) front->clip_to(bsp);
        if (back) back->clip_to(bsp);
    }

    void all_polygons(std::vector<Polygon>& out) const {
        out.insert(out.end(), polygons.begin(), polygons.end());
        if (front) front->all_polygons(out);
        if (back) back->all_polygons(out);
    }

    void build(const std::vector<Polygon>& polys) {
        if (polys.empty()) return;
        size_t start = 0;
        if (!has_plane) {
            // Choose polygon near middle to keep tree reasonably balanced
            plane = polys[polys.size() / 2].plane;
            has_plane = true;
        }
        std::vector<Polygon> f, b;
        for (size_t i = start; i < polys.size(); ++i) {
            split_polygon(plane, polys[i], polygons, polygons, f, b);
        }
        if (!f.empty()) {
            if (!front) front = new Node();
            front->build(f);
        }
        if (!b.empty()) {
            if (!back) back = new Node();
            back->build(b);
        }
    }
};

inline std::vector<Polygon> mesh_to_polys(const Mesh& m) {
    std::vector<Polygon> polys;
    polys.reserve(m.tris.size());
    for (const auto& t : m.tris) {
        Vec3d a(m.verts[t[0]]), b(m.verts[t[1]]), c(m.verts[t[2]]);
        if (length(cross(b - a, c - a)) < 1e-10) continue;
        polys.emplace_back(std::vector<Vec3d>{a, b, c});
    }
    return polys;
}

inline bool tri_tri_intersect_d(const Vec3d& a0, const Vec3d& a1, const Vec3d& a2,
                                const Vec3d& b0, const Vec3d& b1, const Vec3d& b2) {
    // Quick AABB reject
    auto min3 = [](double x, double y, double z) { return std::min(x, std::min(y, z)); };
    auto max3 = [](double x, double y, double z) { return std::max(x, std::max(y, z)); };
    const double pad = 1e-6;
    if (max3(a0.x, a1.x, a2.x) + pad < min3(b0.x, b1.x, b2.x) || min3(a0.x, a1.x, a2.x) - pad > max3(b0.x, b1.x, b2.x)) return false;
    if (max3(a0.y, a1.y, a2.y) + pad < min3(b0.y, b1.y, b2.y) || min3(a0.y, a1.y, a2.y) - pad > max3(b0.y, b1.y, b2.y)) return false;
    if (max3(a0.z, a1.z, a2.z) + pad < min3(b0.z, b1.z, b2.z) || min3(a0.z, a1.z, a2.z) - pad > max3(b0.z, b1.z, b2.z)) return false;

    auto edge_hits_tri = [](const Vec3d& p0, const Vec3d& p1, const Vec3d& v0, const Vec3d& v1, const Vec3d& v2) -> bool {
        Vec3d dir = p1 - p0;
        Vec3d e1 = v1 - v0;
        Vec3d e2 = v2 - v0;
        Vec3d pvec = cross(dir, e2);
        double det = dot(e1, pvec);
        if (std::fabs(det) < 1e-12) return false;
        double inv_det = 1.0 / det;
        Vec3d tvec = p0 - v0;
        double u = dot(tvec, pvec) * inv_det;
        if (u < -1e-6 || u > 1.0 + 1e-6) return false;
        Vec3d qvec = cross(tvec, e1);
        double v = dot(dir, qvec) * inv_det;
        if (v < -1e-6 || u + v > 1.0 + 1e-6) return false;
        double t = dot(e2, qvec) * inv_det;
        return t >= -1e-6 && t <= 1.0 + 1e-6;
    };
    if (edge_hits_tri(a0, a1, b0, b1, b2) || edge_hits_tri(a1, a2, b0, b1, b2) || edge_hits_tri(a2, a0, b0, b1, b2)) return true;
    if (edge_hits_tri(b0, b1, a0, a1, a2) || edge_hits_tri(b1, b2, a0, a1, a2) || edge_hits_tri(b2, b0, a0, a1, a2)) return true;
    return false;
}

inline bool meshes_surfaces_intersect(const Mesh& ma, const Mesh& mb) {
    if (ma.bounds.bmax.x < mb.bounds.bmin.x - 1e-4f || ma.bounds.bmin.x > mb.bounds.bmax.x + 1e-4f ||
        ma.bounds.bmax.y < mb.bounds.bmin.y - 1e-4f || ma.bounds.bmin.y > mb.bounds.bmax.y + 1e-4f ||
        ma.bounds.bmax.z < mb.bounds.bmin.z - 1e-4f || ma.bounds.bmin.z > mb.bounds.bmax.z + 1e-4f) {
        return false;
    }
    for (const auto& ta : ma.tris) {
        Vec3d a0(ma.verts[ta[0]]), a1(ma.verts[ta[1]]), a2(ma.verts[ta[2]]);
        for (const auto& tb : mb.tris) {
            Vec3d b0(mb.verts[tb[0]]), b1(mb.verts[tb[1]]), b2(mb.verts[tb[2]]);
            if (tri_tri_intersect_d(a0, a1, a2, b0, b1, b2)) return true;
        }
    }
    return false;
}

// Robust odd-even ray parity test for whether a point lies inside a closed mesh
inline bool point_in_mesh(const Mesh& m, const Vec3d& p) {
    if (p.x < m.bounds.bmin.x - 1e-4 || p.x > m.bounds.bmax.x + 1e-4 ||
        p.y < m.bounds.bmin.y - 1e-4 || p.y > m.bounds.bmax.y + 1e-4 ||
        p.z < m.bounds.bmin.z - 1e-4 || p.z > m.bounds.bmax.z + 1e-4) {
        return false;
    }
    // Use 3 slightly jittered non-axis-aligned directions and take majority vote
    const Vec3d dirs[3] = {
        normalize(Vec3d(0.91823, 0.27319, 0.28862)),
        normalize(Vec3d(-0.31415, 0.87123, 0.37719)),
        normalize(Vec3d(0.24173, -0.39182, 0.88773))
    };
    int inside_votes = 0;
    for (int d_idx = 0; d_idx < 3; ++d_idx) {
        const Vec3d& dir = dirs[d_idx];
        int hits = 0;
        for (const auto& tri : m.tris) {
            Vec3d v0(m.verts[tri[0]]), v1(m.verts[tri[1]]), v2(m.verts[tri[2]]);
            Vec3d e1 = v1 - v0;
            Vec3d e2 = v2 - v0;
            Vec3d pvec = cross(dir, e2);
            double det = dot(e1, pvec);
            if (std::fabs(det) < 1e-12) continue;
            double inv_det = 1.0 / det;
            Vec3d tvec = p - v0;
            double u = dot(tvec, pvec) * inv_det;
            if (u < 0.0 || u > 1.0) continue;
            Vec3d qvec = cross(tvec, e1);
            double v = dot(dir, qvec) * inv_det;
            if (v < 0.0 || u + v > 1.0) continue;
            double t = dot(e2, qvec) * inv_det;
            if (t > 1e-7) hits++;
        }
        if ((hits & 1) == 1) inside_votes++;
    }
    return inside_votes >= 2;
}

inline Mesh polys_to_mesh(const std::vector<Polygon>& polys, const Material& mat) {
    // 1. Collect triangulated polygons with tight double-precision spatial welding
    std::vector<Vec3d> dverts;
    std::vector<std::array<int, 3>> tris;

    const double weld_eps = 1e-4;
    const double inv_eps = 1.0 / weld_eps;
    struct Key {
        int64_t x, y, z;
        bool operator==(const Key& o) const { return x == o.x && y == o.y && z == o.z; }
    };
    struct KeyHash {
        size_t operator()(const Key& k) const {
            size_t h = static_cast<size_t>(k.x) * 73856093u;
            h ^= static_cast<size_t>(k.y) * 19349663u;
            h ^= static_cast<size_t>(k.z) * 83492791u;
            return h;
        }
    };
    std::unordered_map<Key, int, KeyHash> vmap;
    vmap.reserve(polys.size() * 4);

    auto get_or_add = [&](const Vec3d& v) -> int {
        int64_t kx = static_cast<int64_t>(std::llround(v.x * inv_eps));
        int64_t ky = static_cast<int64_t>(std::llround(v.y * inv_eps));
        int64_t kz = static_cast<int64_t>(std::llround(v.z * inv_eps));
        Key key{kx, ky, kz};
        auto it = vmap.find(key);
        if (it != vmap.end()) return it->second;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    if (dx == 0 && dy == 0 && dz == 0) continue;
                    auto nit = vmap.find({kx + dx, ky + dy, kz + dz});
                    if (nit != vmap.end()) {
                        Vec3d d = v - dverts[nit->second];
                        if (dot(d, d) <= weld_eps * weld_eps) return nit->second;
                    }
                }
            }
        }
        int id = static_cast<int>(dverts.size());
        dverts.push_back(v);
        vmap[key] = id;
        return id;
    };

    for (const auto& p : polys) {
        if (p.verts.size() < 3) continue;
        std::vector<int> ids;
        ids.reserve(p.verts.size());
        for (const auto& v : p.verts) {
            int id = get_or_add(v);
            if (ids.empty() || ids.back() != id) ids.push_back(id);
        }
        while (ids.size() > 1 && ids.front() == ids.back()) ids.pop_back();
        for (size_t i = 2; i < ids.size(); ++i) {
            int a = ids[0], b = ids[i - 1], c = ids[i];
            if (a == b || b == c || c == a) continue;
            tris.push_back({a, b, c});
        }
    }

    // 2. Iteratively split T-junctions on open edges in double precision
    auto pack = [](uint32_t a, uint32_t b) -> uint64_t {
        return (static_cast<uint64_t>(a) << 32) | static_cast<uint64_t>(b);
    };
    for (int pass = 0; pass < 8; ++pass) {
        std::unordered_map<uint64_t, int> ec;
        ec.reserve(tris.size() * 2);
        for (const auto& t : tris) {
            for (int e = 0; e < 3; ++e) {
                uint32_t u = t[e], v = t[(e + 1) % 3];
                ec[pack(std::min(u, v), std::max(u, v))]++;
            }
        }
        std::vector<int> open_verts;
        std::unordered_map<int, bool> seen;
        for (const auto& kv : ec) {
            if (kv.second == 1) {
                int u = static_cast<int>(kv.first >> 32);
                int v = static_cast<int>(kv.first & 0xFFFFFFFFu);
                if (!seen[u]) { seen[u] = true; open_verts.push_back(u); }
                if (!seen[v]) { seen[v] = true; open_verts.push_back(v); }
            }
        }
        if (open_verts.empty()) break;

        int splits = 0;
        std::vector<std::array<int, 3>> next_tris;
        next_tris.reserve(tris.size() + 64);
        for (const auto& t : tris) {
            bool did_split = false;
            for (int e = 0; e < 3 && !did_split; ++e) {
                int a = t[e], b = t[(e + 1) % 3], c = t[(e + 2) % 3];
                if (ec[pack(std::min(a, b), std::max(a, b))] != 1) continue;
                const Vec3d& pa = dverts[a];
                const Vec3d& pb = dverts[b];
                Vec3d ab = pb - pa;
                double ab_len2 = dot(ab, ab);
                if (ab_len2 < 1e-12) continue;
                int best_p = -1;
                double best_d = 5e-3;
                for (int p : open_verts) {
                    if (p == a || p == b || p == c) continue;
                    Vec3d pp = dverts[p];
                    double param = dot(pp - pa, ab) / ab_len2;
                    if (param <= 1e-5 || param >= 1.0 - 1e-5) continue;
                    double d = length(pp - (pa + ab * param));
                    if (d < best_d) {
                        best_d = d;
                        best_p = p;
                    }
                }
                if (best_p >= 0) {
                    next_tris.push_back({a, best_p, c});
                    next_tris.push_back({best_p, b, c});
                    did_split = true;
                    splits++;
                }
            }
            if (!did_split) next_tris.push_back(t);
        }
        tris = std::move(next_tris);
        if (splits == 0) break;
    }

    // 3. Remove any exact degenerate triangles by checking area; collapse near-zero slivers instead of leaving holes
    for (int cpass = 0; cpass < 4; ++cpass) {
        std::vector<int> remap(dverts.size());
        for (size_t i = 0; i < dverts.size(); ++i) remap[i] = static_cast<int>(i);
        auto find_root = [&](int x) {
            while (remap[x] != x) { remap[x] = remap[remap[x]]; x = remap[x]; }
            return x;
        };
        bool collapsed = false;
        for (const auto& t : tris) {
            int a = find_root(t[0]), b = find_root(t[1]), c = find_root(t[2]);
            if (a == b || b == c || c == a) continue;
            Vec3d ab = dverts[b] - dverts[a];
            Vec3d ac = dverts[c] - dverts[a];
            double area2 = length(cross(ab, ac));
            if (area2 < 1e-7) {
                double dab = dot(ab, ab);
                double dbc = dot(dverts[c] - dverts[b], dverts[c] - dverts[b]);
                double dca = dot(ac, ac);
                int u = a, v = b;
                if (dbc <= dab && dbc <= dca) { u = b; v = c; }
                else if (dca <= dab && dca <= dbc) { u = c; v = a; }
                double min_edge = std::sqrt(std::min({dab, dbc, dca}));
                if (min_edge < 5e-3) {
                    remap[std::max(u, v)] = std::min(u, v);
                    collapsed = true;
                }
            }
        }
        if (!collapsed) break;
        for (auto& t : tris) {
            t[0] = find_root(t[0]);
            t[1] = find_root(t[1]);
            t[2] = find_root(t[2]);
        }
    }

    // 4. Filter collapsed/exact opposite duplicates & compact
    Mesh m;
    m.mat = mat;
    m.verts.reserve(dverts.size());
    for (const auto& v : dverts) m.verts.push_back(v.to_f());
    for (const auto& t : tris) {
        if (t[0] == t[1] || t[1] == t[2] || t[2] == t[0]) continue;
        Vec3d va(m.verts[t[0]]), vb(m.verts[t[1]]), vc(m.verts[t[2]]);
        if (length(cross(vb - va, vc - va)) < 1e-10) continue;
        m.tris.push_back(t);
    }
    weld_mesh(m, 1e-4);
    fix_tjunctions(m, 5e-3);
    weld_mesh(m, 1e-4);

    // 5. Remove redundant overlapping BSP sliver flaps (1 open edge + 2 repeated non-manifold directed edges)
    for (int fpass = 0; fpass < 8; ++fpass) {
        std::unordered_map<uint64_t, int> ucnt;
        std::unordered_map<uint64_t, int> dcnt;
        ucnt.reserve(m.tris.size() * 2);
        dcnt.reserve(m.tris.size() * 2);
        for (const auto& t : m.tris) {
            for (int e = 0; e < 3; ++e) {
                uint32_t u = t[e], v = t[(e + 1) % 3];
                ucnt[pack(std::min(u, v), std::max(u, v))]++;
                dcnt[pack(u, v)]++;
            }
        }
        bool removed = false;
        std::vector<std::array<int, 3>> kept;
        kept.reserve(m.tris.size());
        for (const auto& t : m.tris) {
            int open_e = 0, nm_rep_e = 0;
            for (int e = 0; e < 3; ++e) {
                uint32_t u = t[e], v = t[(e + 1) % 3];
                int uc = ucnt[pack(std::min(u, v), std::max(u, v))];
                int dc = dcnt[pack(u, v)];
                if (uc == 1) open_e++;
                else if (uc >= 3 && dc >= 2) nm_rep_e++;
            }
            if (!removed && open_e == 1 && nm_rep_e == 2) {
                removed = true;
                continue;
            }
            kept.push_back(t);
        }
        if (!removed) break;
        m.tris = std::move(kept);
    }
    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

} // namespace csg_detail

inline Mesh csg_union(const Mesh& ma, const Mesh& mb) {
    if (!csg_detail::meshes_surfaces_intersect(ma, mb)) {
        if (!mb.verts.empty() && csg_detail::point_in_mesh(ma, Vec3d(mb.verts[0]))) return ma;
        if (!ma.verts.empty() && csg_detail::point_in_mesh(mb, Vec3d(ma.verts[0]))) return mb;
        return merge_meshes({ma, mb});
    }
    auto pa = csg_detail::mesh_to_polys(ma);
    auto pb = csg_detail::mesh_to_polys(mb);
    csg_detail::Node a, b;
    a.build(pa);
    b.build(pb);
    a.clip_to(b);
    b.clip_to(a);
    b.invert();
    b.clip_to(a);
    b.invert();
    std::vector<csg_detail::Polygon> bpolys;
    b.all_polygons(bpolys);
    a.build(bpolys);
    std::vector<csg_detail::Polygon> res;
    a.all_polygons(res);
    return csg_detail::polys_to_mesh(res, ma.mat);
}

inline Mesh csg_subtract(const Mesh& ma, const Mesh& mb) {
    if (!csg_detail::meshes_surfaces_intersect(ma, mb)) {
        if (!mb.verts.empty() && csg_detail::point_in_mesh(ma, Vec3d(mb.verts[0]))) {
            // mb is completely inside ma -> create clean internal inverted cavity shell
            Mesh cavity = mb;
            for (auto& t : cavity.tris) std::swap(t[1], t[2]);
            Mesh out = merge_meshes({ma, cavity});
            out.mat = ma.mat;
            out.recompute_bounds_and_normals();
            return out;
        }
        // mb is completely outside ma (including inside open cavity air of a shelled box)
        return ma;
    }
    auto pa = csg_detail::mesh_to_polys(ma);
    auto pb = csg_detail::mesh_to_polys(mb);
    csg_detail::Node a, b;
    a.build(pa);
    b.build(pb);
    a.invert();
    a.clip_to(b);
    b.clip_to(a);
    b.invert();
    b.clip_to(a);
    b.invert();
    std::vector<csg_detail::Polygon> bpolys;
    b.all_polygons(bpolys);
    a.build(bpolys);
    a.invert();
    std::vector<csg_detail::Polygon> res;
    a.all_polygons(res);
    return csg_detail::polys_to_mesh(res, ma.mat);
}

inline Mesh csg_intersect(const Mesh& ma, const Mesh& mb) {
    if (!csg_detail::meshes_surfaces_intersect(ma, mb)) {
        if (!mb.verts.empty() && csg_detail::point_in_mesh(ma, Vec3d(mb.verts[0]))) return mb;
        if (!ma.verts.empty() && csg_detail::point_in_mesh(mb, Vec3d(ma.verts[0]))) return ma;
        return Mesh{};
    }
    auto pa = csg_detail::mesh_to_polys(ma);
    auto pb = csg_detail::mesh_to_polys(mb);
    csg_detail::Node a, b;
    a.build(pa);
    b.build(pb);
    a.invert();
    b.clip_to(a);
    b.invert();
    a.clip_to(b);
    b.clip_to(a);
    std::vector<csg_detail::Polygon> bpolys;
    b.all_polygons(bpolys);
    a.build(bpolys);
    a.invert();
    std::vector<csg_detail::Polygon> res;
    a.all_polygons(res);
    return csg_detail::polys_to_mesh(res, ma.mat);
}

// Bevel operator: exact single-lattice rounded box for boxes, or inset/smooth chamfer otherwise
inline Mesh apply_bevel(const Mesh& m, float radius, int segs, int edge_mask) {
    if (m.is_box || m.is_rounded_box) {
        Mesh rb = make_rounded_box(m.box_dims.x, m.box_dims.y, m.box_dims.z, radius, segs, edge_mask, m.box_center);
        rb.mat = m.mat;
        return rb;
    }
    // General closed mesh fallback: slight Catmull/Laplacian edge chamfer preserving manifoldness
    Mesh out = m;
    int n = static_cast<int>(out.verts.size());
    std::vector<Vec3> acc(n, Vec3(0, 0, 0));
    std::vector<int> cnt(n, 0);
    for (const auto& t : out.tris) {
        for (int e = 0; e < 3; ++e) {
            int u = t[e], v = t[(e + 1) % 3];
            acc[u] += out.verts[v]; cnt[u]++;
            acc[v] += out.verts[u]; cnt[v]++;
        }
    }
    float factor = std::clamp(radius * 0.08f, 0.05f, 0.35f);
    for (int it = 0; it < std::max(1, segs); ++it) {
        std::vector<Vec3> next = out.verts;
        for (int i = 0; i < n; ++i) {
            if (cnt[i] > 0) next[i] = lerp(out.verts[i], acc[i] / static_cast<float>(cnt[i]), factor);
        }
        out.verts = std::move(next);
    }
    out.recompute_bounds_and_normals();
    return out;
}

// Helper: exact topological shelling of a closed box or rounded box along any face selector
// Deletes flat triangles on the target opening face, extrudes the ordered boundary loop into the interior cavity,
// and caps the inner floor. Guaranteed watertight (open_edges=0, non_manifold=0, euler=2).
inline bool shell_box_topological(const Mesh& m, float thickness, const std::string& open_face, Mesh& out) {
    Vec3 ext = m.bounds.extent();
    Vec3 ctr = m.bounds.center();

    // Determine outward opening normal axis & sign
    int axis = 1;
    float sign = 1.0f;
    if (open_face == "top" || open_face == "+y") { axis = 1; sign = 1.0f; }
    else if (open_face == "bottom" || open_face == "-y") { axis = 1; sign = -1.0f; }
    else if (open_face == "+x") { axis = 0; sign = 1.0f; }
    else if (open_face == "-x") { axis = 0; sign = -1.0f; }
    else if (open_face == "+z") { axis = 2; sign = 1.0f; }
    else if (open_face == "-z") { axis = 2; sign = -1.0f; }
    else { return false; }

    float face_coord = sign > 0 ? m.bounds.bmax[axis] : m.bounds.bmin[axis];
    float max_depth = ext[axis] - thickness;
    if (max_depth <= 0.2f) return false;

    // 1. Keep all triangles EXCEPT those lying completely on the flat opening face
    auto on_open_face = [&](int tid) -> bool {
        const auto& t = m.tris[tid];
        const Vec3& fn = m.face_normals[tid];
        if (fn[axis] * sign < 0.995f) return false;
        for (int k = 0; k < 3; ++k) {
            if (std::fabs(m.verts[t[k]][axis] - face_coord) > 1e-3f) return false;
        }
        return true;
    };

    out = Mesh{};
    out.mat = m.mat;
    out.name = m.name + "_Shelled";
    out.verts = m.verts;
    for (size_t i = 0; i < m.tris.size(); ++i) {
        if (!on_open_face(static_cast<int>(i))) {
            out.tris.push_back(m.tris[i]);
        }
    }
    if (out.tris.size() == m.tris.size()) return false;

    // 2. Find directed boundary edges of the removed opening (edges used once in remaining mesh).
    // For a manifold mesh with outward CCW winding, an open edge (u -> v) in kept tris means
    // the removed face traversed (v -> u).
    auto pack = [](uint32_t a, uint32_t b) -> uint64_t {
        return (static_cast<uint64_t>(a) << 32) | static_cast<uint64_t>(b);
    };
    std::unordered_map<uint64_t, int> undirected;
    std::unordered_map<uint64_t, std::pair<int, int>> directed_sample;
    for (const auto& t : out.tris) {
        for (int e = 0; e < 3; ++e) {
            uint32_t u = t[e], v = t[(e + 1) % 3];
            uint64_t uk = pack(std::min(u, v), std::max(u, v));
            undirected[uk]++;
            directed_sample[uk] = {static_cast<int>(u), static_cast<int>(v)};
        }
    }

    // Collect boundary edges reversed so they run cleanly around the opening rim
    std::unordered_map<int, int> next_v;
    std::vector<int> loop_start_candidates;
    for (const auto& kv : undirected) {
        if (kv.second == 1) {
            auto dv = directed_sample[kv.first];
            // Kept triangle has u -> v; rim wall quad connects (v -> u) -> (u_in -> v_in)
            if (next_v.count(dv.second)) return false; // non-simple loop
            next_v[dv.second] = dv.first;
            loop_start_candidates.push_back(dv.second);
        }
    }
    if (next_v.size() < 3) return false;

    std::vector<int> rim_loop;
    int start = loop_start_candidates[0];
    int cur = start;
    do {
        rim_loop.push_back(cur);
        auto it = next_v.find(cur);
        if (it == next_v.end()) return false;
        cur = it->second;
        if (rim_loop.size() > next_v.size() + 2) return false;
    } while (cur != start);

    if (rim_loop.size() != next_v.size()) return false;

    // 3. Create inset inner cavity rim + inner floor vertices
    // Compute clean cavity center & inset scale (handles both plain box and beveled box cleanly)
    float bevel_margin = m.is_rounded_box ? m.bevel_r : 0.0f;
    int ax1 = (axis + 1) % 3;
    int ax2 = (axis + 2) % 3;
    float target_h1 = std::max(0.2f, ext[ax1] * 0.5f - thickness);
    float target_h2 = std::max(0.2f, ext[ax2] * 0.5f - thickness);
    float cur_h1 = std::max(0.1f, ext[ax1] * 0.5f - bevel_margin);
    float cur_h2 = std::max(0.1f, ext[ax2] * 0.5f - bevel_margin);

    bool needs_lip = (std::fabs(target_h1 - cur_h1) > 1e-3f) || (std::fabs(target_h2 - cur_h2) > 1e-3f);
    float floor_coord = face_coord - sign * max_depth;

    std::vector<int> lip_loop;
    if (needs_lip) {
        // Connect outer rim -> inner lip on the same opening plane
        float s1 = std::min(1.0f, target_h1 / cur_h1);
        float s2 = std::min(1.0f, target_h2 / cur_h2);
        // Only shrink inward; if bevel_margin >= thickness, keep clean inward lip step
        if (target_h1 >= cur_h1 && target_h2 >= cur_h2) {
            s1 = 0.94f;
            s2 = 0.94f;
        }
        lip_loop.reserve(rim_loop.size());
        for (int vid : rim_loop) {
            Vec3 p = out.verts[vid];
            p[ax1] = ctr[ax1] + (p[ax1] - ctr[ax1]) * s1;
            p[ax2] = ctr[ax2] + (p[ax2] - ctr[ax2]) * s2;
            p[axis] = face_coord;
            int nid = static_cast<int>(out.verts.size());
            out.verts.push_back(p);
            lip_loop.push_back(nid);
        }
        size_t L = rim_loop.size();
        for (size_t i = 0; i < L; ++i) {
            size_t ni = (i + 1) % L;
            // Outer rim traversed (rim_loop[i] -> rim_loop[ni]) = (v -> u), opposite to kept tri (u -> v)
            out.tris.push_back({rim_loop[i], rim_loop[ni], lip_loop[ni]});
            out.tris.push_back({rim_loop[i], lip_loop[ni], lip_loop[i]});
        }
    } else {
        lip_loop = rim_loop;
    }

    // 4. Extrude inner cavity walls straight down to inner floor
    std::vector<int> bot_loop;
    bot_loop.reserve(lip_loop.size());
    for (int vid : lip_loop) {
        Vec3 p = out.verts[vid];
        p[axis] = floor_coord;
        int nid = static_cast<int>(out.verts.size());
        out.verts.push_back(p);
        bot_loop.push_back(nid);
    }
    size_t L = lip_loop.size();
    for (size_t i = 0; i < L; ++i) {
        size_t ni = (i + 1) % L;
        out.tris.push_back({lip_loop[i], lip_loop[ni], bot_loop[ni]});
        out.tris.push_back({lip_loop[i], bot_loop[ni], bot_loop[i]});
    }

    // 5. Cap the inner floor cleanly around its centroid
    Vec3 fc(0, 0, 0);
    for (int vid : bot_loop) fc += out.verts[vid];
    fc = fc / static_cast<float>(bot_loop.size());
    int floor_center = static_cast<int>(out.verts.size());
    out.verts.push_back(fc);
    for (size_t i = 0; i < L; ++i) {
        size_t ni = (i + 1) % L;
        out.tris.push_back({bot_loop[i], bot_loop[ni], floor_center});
    }

    // Compact unused vertices (the removed opening center verts)
    std::vector<int> used(out.verts.size(), -1);
    std::vector<Vec3> cverts;
    cverts.reserve(out.verts.size());
    for (auto& t : out.tris) {
        for (int k = 0; k < 3; ++k) {
            if (used[t[k]] < 0) {
                used[t[k]] = static_cast<int>(cverts.size());
                cverts.push_back(out.verts[t[k]]);
            }
            t[k] = used[t[k]];
        }
    }
    out.verts = std::move(cverts);
    out.ensure_outward_winding();
    out.recompute_bounds_and_normals();
    return true;
}

// Shell / Solidify operator: exact topological shelling for boxes/rounded boxes, CSG fallback otherwise
// open_face: "top" (+y), "bottom" (-y), "+x", "-x", "+y", "-y", "+z", "-z"
inline Mesh apply_shell(const Mesh& m, float thickness, const std::string& open_face) {
    thickness = std::max(0.1f, thickness);
    if (m.is_box || m.is_rounded_box) {
        Mesh shelled;
        if (shell_box_topological(m, thickness, open_face, shelled)) {
            return shelled;
        }
    }

    Vec3 ext = m.bounds.extent();
    Vec3 ctr = m.bounds.center();

    float iw = std::max(0.2f, ext.x - 2.0f * thickness);
    float ih = std::max(0.2f, ext.y - 2.0f * thickness);
    float id = std::max(0.2f, ext.z - 2.0f * thickness);
    Vec3 ictr = ctr;

    float poke = thickness + 2.0f;
    if (open_face == "top" || open_face == "+y") {
        ih += poke;
        ictr.y += poke * 0.5f;
    } else if (open_face == "bottom" || open_face == "-y") {
        ih += poke;
        ictr.y -= poke * 0.5f;
    } else if (open_face == "+x") {
        iw += poke;
        ictr.x += poke * 0.5f;
    } else if (open_face == "-x") {
        iw += poke;
        ictr.x -= poke * 0.5f;
    } else if (open_face == "+z") {
        id += poke;
        ictr.z += poke * 0.5f;
    } else if (open_face == "-z") {
        id += poke;
        ictr.z -= poke * 0.5f;
    }

    Mesh cavity = m;
    float sx = iw / std::max(0.01f, ext.x);
    float sy = ih / std::max(0.01f, ext.y);
    float sz = id / std::max(0.01f, ext.z);
    for (auto& v : cavity.verts) {
        Vec3 rel = v - ctr;
        v = ictr + Vec3(rel.x * sx, rel.y * sy, rel.z * sz);
    }
    cavity.recompute_bounds_and_normals();

    Mesh res = csg_subtract(m, cavity);
    res.mat = m.mat;
    res.name = m.name + "_Shelled";
    return res;
}

inline Mesh apply_array_linear(const Mesh& m, int count, float dx, float dy, float dz) {
    count = std::clamp(count, 1, 64);
    std::vector<Mesh> parts;
    parts.reserve(count);
    for (int i = 0; i < count; ++i) {
        Mesh c = m;
        c.move(dx * i, dy * i, dz * i);
        parts.push_back(std::move(c));
    }
    return merge_meshes(parts);
}

inline Mesh apply_array_radial(const Mesh& m, int count, const std::string& axis) {
    count = std::clamp(count, 1, 64);
    std::vector<Mesh> parts;
    parts.reserve(count);
    for (int i = 0; i < count; ++i) {
        float ang = 360.0f * i / count;
        Mesh c = m;
        if (axis == "x") c.rotate(ang, 0, 0);
        else if (axis == "z") c.rotate(0, 0, ang);
        else c.rotate(0, ang, 0);
        parts.push_back(std::move(c));
    }
    return merge_meshes(parts);
}

} // namespace axm

#endif
