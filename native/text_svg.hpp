#ifndef AXM_TEXT_SVG_HPP
#define AXM_TEXT_SVG_HPP

#include "cad_ops.hpp"
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <cctype>
#include <cmath>
#include <algorithm>
#include <unordered_map>

namespace axm {

namespace text_svg_detail {

// Winding-agnostic polygon signed area
inline double signed_area(const std::vector<Vec2>& poly) {
    return cad_detail::poly_signed_area_2d(poly);
}

// Compute inward/outward offset contour (simple mitering clamped cleanly for bevels)
inline std::vector<Vec2> inset_ccw_polygon(const std::vector<Vec2>& ccw, float inset) {
    size_t n = ccw.size();
    std::vector<Vec2> out(n);
    if (n < 3) return ccw;
    for (size_t i = 0; i < n; ++i) {
        Vec2 prev = ccw[(i + n - 1) % n];
        Vec2 curr = ccw[i];
        Vec2 next = ccw[(i + 1) % n];
        Vec2 e0{curr.x - prev.x, curr.y - prev.y};
        Vec2 e1{next.x - curr.x, next.y - curr.y};
        float l0 = std::hypot(e0.x, e0.y);
        float l1 = std::hypot(e1.x, e1.y);
        if (l0 > 1e-5f) { e0.x /= l0; e0.y /= l0; }
        if (l1 > 1e-5f) { e1.x /= l1; e1.y /= l1; }
        // Left-hand inward normal for CCW is (-ey, ex)
        Vec2 n0{-e0.y, e0.x};
        Vec2 n1{-e1.y, e1.x};
        Vec2 bis{n0.x + n1.x, n0.y + n1.y};
        float bl = std::hypot(bis.x, bis.y);
        if (bl < 1e-4f) {
            out[i] = {curr.x + n0.x * inset, curr.y + n0.y * inset};
        } else {
            bis.x /= bl; bis.y /= bl;
            float dot_n = bis.x * n0.x + bis.y * n0.y;
            float scale = inset / std::max(0.45f, dot_n);
            scale = std::clamp(scale, -std::fabs(inset) * 2.0f, std::fabs(inset) * 2.0f);
            out[i] = {curr.x + bis.x * scale, curr.y + bis.y * scale};
        }
    }
    return out;
}

// Segment intersection check for Eberly hole-bridging visibility
inline bool segs_intersect_proper(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    auto cross2 = [](const Vec2& o, const Vec2& u, const Vec2& v) -> double {
        return (static_cast<double>(u.x) - o.x) * (static_cast<double>(v.y) - o.y) -
               (static_cast<double>(u.y) - o.y) * (static_cast<double>(v.x) - o.x);
    };
    double c1 = cross2(a, b, c), c2 = cross2(a, b, d);
    double c3 = cross2(c, d, a), c4 = cross2(c, d, b);
    return (c1 * c2 < -1e-9) && (c3 * c4 < -1e-9);
}

// Bridge a CW hole into a CCW outer loop using exact Eberly +X ray & reflex-vertex visibility
inline std::vector<std::array<int, 3>> triangulate_poly_with_holes(
    const std::vector<Vec2>& outer_ccw,
    const std::vector<std::vector<Vec2>>& holes_cw,
    std::vector<Vec2>& out_merged_pts) {
    out_merged_pts = outer_ccw;
    std::vector<int> ring;
    ring.reserve(outer_ccw.size() + holes_cw.size() * 16);
    for (int i = 0; i < static_cast<int>(outer_ccw.size()); ++i) ring.push_back(i);

    auto cross2 = [](const Vec2& a, const Vec2& b, const Vec2& c) -> double {
        return (static_cast<double>(b.x) - a.x) * (static_cast<double>(c.y) - a.y) -
               (static_cast<double>(b.y) - a.y) * (static_cast<double>(c.x) - a.x);
    };
    auto same_pt = [](const Vec2& a, const Vec2& b) -> bool {
        double dx = static_cast<double>(a.x) - b.x;
        double dy = static_cast<double>(a.y) - b.y;
        return (dx * dx + dy * dy) < 1e-10;
    };
    auto pt_in_tri_dbl = [&](const Vec2& p, const Vec2& a, const Vec2& b, const Vec2& c) -> bool {
        double d1 = cross2(a, b, p);
        double d2 = cross2(b, c, p);
        double d3 = cross2(c, a, p);
        return (d1 >= -1e-10 && d2 >= -1e-10 && d3 >= -1e-10);
    };

    // Order holes by descending max-X
    std::vector<size_t> horder(holes_cw.size());
    std::vector<float> hmaxx(holes_cw.size(), -1e9f);
    std::vector<size_t> hmax_idx(holes_cw.size(), 0);
    for (size_t hi = 0; hi < holes_cw.size(); ++hi) {
        horder[hi] = hi;
        for (size_t vi = 0; vi < holes_cw[hi].size(); ++vi) {
            if (holes_cw[hi][vi].x > hmaxx[hi]) {
                hmaxx[hi] = holes_cw[hi][vi].x;
                hmax_idx[hi] = vi;
            }
        }
    }
    std::sort(horder.begin(), horder.end(), [&](size_t a, size_t b) { return hmaxx[a] > hmaxx[b]; });

    for (size_t hi : horder) {
        const auto& hole = holes_cw[hi];
        if (hole.size() < 3) continue;
        size_t h_v = hmax_idx[hi];
        Vec2 M = hole[h_v];

        // 1. Cast horizontal +X ray from M to closest ring edge (or vertex)
        size_t rn = ring.size();
        double best_ix = 1e30;
        int hit_edge_a = -1;
        int hit_exact_rp = -1;
        for (size_t rp = 0; rp < rn; ++rp) {
            const Vec2& A = out_merged_pts[ring[rp]];
            const Vec2& B = out_merged_pts[ring[(rp + 1) % rn]];
            // Skip edges that go purely left-to-right below/above or are behind M
            if (std::max(A.x, B.x) < M.x - 1e-6f) continue;

            // Check exact horizontal ray hit on vertex A
            if (std::fabs(static_cast<double>(A.y) - M.y) < 1e-7 && A.x >= M.x - 1e-6f) {
                double ix = A.x;
                if (ix < best_ix - 1e-7) {
                    best_ix = ix;
                    hit_exact_rp = static_cast<int>(rp);
                    hit_edge_a = static_cast<int>(rp);
                }
            }

            // Standard half-open vertical span intersection on segment AB
            bool straddle = ((A.y <= M.y && B.y > M.y) || (B.y <= M.y && A.y > M.y));
            if (!straddle) continue;
            double t = (static_cast<double>(M.y) - A.y) / (static_cast<double>(B.y) - A.y);
            double ix = static_cast<double>(A.x) + t * (static_cast<double>(B.x) - A.x);
            if (ix >= static_cast<double>(M.x) - 1e-6 && ix < best_ix) {
                best_ix = ix;
                hit_edge_a = static_cast<int>(rp);
                hit_exact_rp = -1;
            }
        }

        int best_r_pos = -1;
        if (hit_exact_rp >= 0) {
            best_r_pos = hit_exact_rp;
        } else if (hit_edge_a >= 0) {
            int rA = hit_edge_a;
            int rB = (hit_edge_a + 1) % static_cast<int>(rn);
            const Vec2& A = out_merged_pts[ring[rA]];
            const Vec2& B = out_merged_pts[ring[rB]];
            int p_rp = (A.x >= B.x) ? rA : rB;
            Vec2 P = out_merged_pts[ring[p_rp]];
            Vec2 I{static_cast<float>(best_ix), M.y};

            // Ensure triangle orientation (M, I, P) is CCW for reflex containment test
            Vec2 t0 = M, t1 = I, t2 = P;
            if (cross2(t0, t1, t2) < 0.0) std::swap(t1, t2);

            double best_tan = 1e30;
            double best_d2 = 1e30;
            int best_reflex = -1;
            for (size_t rp = 0; rp < rn; ++rp) {
                if (static_cast<int>(rp) == p_rp) continue;
                const Vec2& R = out_merged_pts[ring[rp]];
                if (R.x < M.x - 1e-6f) continue;
                // Reflex vertex test in CCW ring: cross(prev, curr, next) < 0
                const Vec2& Rp = out_merged_pts[ring[(rp + rn - 1) % rn]];
                const Vec2& Rn = out_merged_pts[ring[(rp + 1) % rn]];
                if (cross2(Rp, R, Rn) >= 1e-9) continue;
                if (!pt_in_tri_dbl(R, t0, t1, t2)) continue;
                double dx = static_cast<double>(R.x) - M.x;
                double dy = std::fabs(static_cast<double>(R.y) - M.y);
                double tan_a = (dx > 1e-9) ? (dy / dx) : 1e20;
                double d2 = dx * dx + dy * dy;
                if (tan_a < best_tan - 1e-9 || (std::fabs(tan_a - best_tan) <= 1e-9 && d2 < best_d2)) {
                    best_tan = tan_a;
                    best_d2 = d2;
                    best_reflex = static_cast<int>(rp);
                }
            }
            best_r_pos = (best_reflex >= 0) ? best_reflex : p_rp;
        } else {
            // Absolute fallback: nearest visible ring vertex
            double best_d2 = 1e30;
            for (size_t rp = 0; rp < rn; ++rp) {
                const Vec2& P = out_merged_pts[ring[rp]];
                bool blocked = false;
                for (size_t rp2 = 0; rp2 < rn; ++rp2) {
                    const Vec2& e0 = out_merged_pts[ring[rp2]];
                    const Vec2& e1 = out_merged_pts[ring[(rp2 + 1) % rn]];
                    if (segs_intersect_proper(M, P, e0, e1)) { blocked = true; break; }
                }
                if (!blocked) {
                    double d2 = (double(P.x) - M.x) * (double(P.x) - M.x) + (double(P.y) - M.y) * (double(P.y) - M.y);
                    if (d2 < best_d2) { best_d2 = d2; best_r_pos = static_cast<int>(rp); }
                }
            }
        }
        if (best_r_pos < 0) continue;

        // If best_r_pos appears multiple times in ring (already bridged), choose the occurrence whose angular sector contains M
        int chosen_rp = best_r_pos;
        const Vec2& target_P = out_merged_pts[ring[best_r_pos]];
        int best_occ_score = -1;
        for (size_t rp = 0; rp < rn; ++rp) {
            if (!same_pt(out_merged_pts[ring[rp]], target_P)) continue;
            const Vec2& prevP = out_merged_pts[ring[(rp + rn - 1) % rn]];
            const Vec2& nextP = out_merged_pts[ring[(rp + 1) % rn]];
            bool is_convex = cross2(prevP, target_P, nextP) >= 0.0;
            bool in_cone = is_convex
                ? (cross2(prevP, target_P, M) >= -1e-9 && cross2(target_P, nextP, M) >= -1e-9)
                : (cross2(prevP, target_P, M) >= -1e-9 || cross2(target_P, nextP, M) >= -1e-9);
            int score = in_cone ? 2 : 1;
            if (score > best_occ_score) {
                best_occ_score = score;
                chosen_rp = static_cast<int>(rp);
            }
        }

        int hole_base = static_cast<int>(out_merged_pts.size());
        out_merged_pts.insert(out_merged_pts.end(), hole.begin(), hole.end());

        std::vector<int> next_ring;
        next_ring.reserve(ring.size() + hole.size() + 2);
        for (int rp = 0; rp <= chosen_rp; ++rp) next_ring.push_back(ring[rp]);
        for (size_t k = 0; k < hole.size(); ++k) {
            next_ring.push_back(hole_base + static_cast<int>((h_v + k) % hole.size()));
        }
        next_ring.push_back(hole_base + static_cast<int>(h_v));
        next_ring.push_back(ring[chosen_rp]);
        for (size_t rp = static_cast<size_t>(chosen_rp) + 1; rp < ring.size(); ++rp) next_ring.push_back(ring[rp]);
        ring.swap(next_ring);
    }

    // Ear clip using ring indices directly (never duplicate vertex positions, keeping topology 100% manifold!)
    std::vector<std::array<int, 3>> out;
    if (ring.size() < 3) return out;

    auto clip_loop = [&](double area_eps, bool allow_zero_area_bridge) {
        int guard = static_cast<int>(ring.size() * ring.size()) + 128;
        while (ring.size() > 3 && guard-- > 0) {
            bool clipped = false;
            size_t m = ring.size();
            for (size_t i = 0; i < m; ++i) {
                int ip = ring[(i + m - 1) % m];
                int ic = ring[i];
                int in = ring[(i + 1) % m];
                if (ip == ic || ic == in || in == ip) continue;
                const Vec2& A = out_merged_pts[ip];
                const Vec2& B = out_merged_pts[ic];
                const Vec2& C = out_merged_pts[in];
                double cr = cross2(A, B, C);
                if (allow_zero_area_bridge) {
                    if (cr < -area_eps) continue;
                } else {
                    if (cr <= area_eps) continue;
                }
                bool inside = false;
                for (size_t j = 0; j < m; ++j) {
                    int ij = ring[j];
                    if (ij == ip || ij == ic || ij == in) continue;
                    const Vec2& Q = out_merged_pts[ij];
                    if (same_pt(Q, A) || same_pt(Q, B) || same_pt(Q, C)) continue;
                    if (pt_in_tri_dbl(Q, A, B, C)) {
                        inside = true;
                        break;
                    }
                }
                if (!inside) {
                    out.push_back({ip, ic, in});
                    ring.erase(ring.begin() + static_cast<long>(i));
                    clipped = true;
                    break;
                }
            }
            if (!clipped) break;
        }
    };

    clip_loop(1e-9, false);
    if (ring.size() > 3) clip_loop(1e-11, false);
    if (ring.size() > 3) clip_loop(1e-9, true);
    if (ring.size() == 3 && ring[0] != ring[1] && ring[1] != ring[2] && ring[2] != ring[0]) {
        out.push_back({ring[0], ring[1], ring[2]});
    }
    return out;
}

// Extrude polygon (CCW outer + optional CW holes) along +Z with optional front/back bevel -> watertight solid
inline Mesh extrude_contours_z(const std::vector<Vec2>& raw_outer,
                               const std::vector<std::vector<Vec2>>& raw_holes,
                               float depth, float bevel) {
    auto clean_loop = [](const std::vector<Vec2>& in) {
        std::vector<Vec2> c;
        for (const auto& p : in) {
            if (c.empty() || std::hypot(p.x - c.back().x, p.y - c.back().y) > 1e-4f) c.push_back(p);
        }
        if (c.size() > 1 && std::hypot(c.front().x - c.back().x, c.front().y - c.back().y) < 1e-4f) c.pop_back();
        return c;
    };

    std::vector<Vec2> outer = clean_loop(raw_outer);
    if (outer.size() < 3) return Mesh{};
    if (signed_area(outer) < 0.0) std::reverse(outer.begin(), outer.end());

    std::vector<std::vector<Vec2>> holes;
    for (const auto& rh : raw_holes) {
        auto h = clean_loop(rh);
        if (h.size() < 3) continue;
        if (signed_area(h) > 0.0) std::reverse(h.begin(), h.end());
        holes.push_back(std::move(h));
    }

    std::vector<Vec2> merged_pts;
    auto cap_tris = triangulate_poly_with_holes(outer, holes, merged_pts);
    if (cap_tris.empty()) return Mesh{};

    // Validate inset polygon stays positive non-degenerate area and zero self-intersections
    auto has_self_intersection = [](const std::vector<Vec2>& poly) -> bool {
        size_t n = poly.size();
        for (size_t i = 0; i < n; ++i) {
            Vec2 a = poly[i], b = poly[(i + 1) % n];
            for (size_t j = i + 2; j < n; ++j) {
                if (i == 0 && j == n - 1) continue;
                Vec2 c = poly[j], d = poly[(j + 1) % n];
                if (segs_intersect_proper(a, b, c, d)) return true;
            }
        }
        return false;
    };

    float half_d = std::max(0.05f, depth) * 0.5f;
    float bev = std::min(std::max(0.0f, bevel), half_d * 0.35f);

    Mesh m;
    if (holes.empty() && bev > 0.01f && outer.size() >= 3) {
        float try_bev = std::min(bev, 0.14f);
        std::vector<Vec2> inset_outer = inset_ccw_polygon(outer, try_bev);
        if (signed_area(inset_outer) > signed_area(outer) * 0.25 && !has_self_intersection(inset_outer)) {
            int n = static_cast<int>(outer.size());
            m.verts.reserve(static_cast<size_t>(n) * 4);
            // Ring 0: back cap inset (-half_d)
            for (const auto& p : inset_outer) m.verts.push_back({p.x, p.y, -half_d});
            // Ring 1: back bevel shoulder (-half_d + bev)
            for (const auto& p : outer) m.verts.push_back({p.x, p.y, -half_d + try_bev});
            // Ring 2: front bevel shoulder (+half_d - bev)
            for (const auto& p : outer) m.verts.push_back({p.x, p.y, half_d - try_bev});
            // Ring 3: front cap inset (+half_d)
            for (const auto& p : inset_outer) m.verts.push_back({p.x, p.y, half_d});

            for (int r = 0; r < 3; ++r) {
                int b0 = r * n, b1 = (r + 1) * n;
                for (int i = 0; i < n; ++i) {
                    int ni = (i + 1) % n;
                    m.tris.push_back({b0 + i, b0 + ni, b1 + ni});
                    m.tris.push_back({b0 + i, b1 + ni, b1 + i});
                }
            }
            auto icaps = cad_detail::ear_clip_ccw(inset_outer);
            if (!icaps.empty()) {
                for (const auto& ct : icaps) {
                    m.tris.push_back({ct[0], ct[2], ct[1]}); // back -Z
                    m.tris.push_back({3 * n + ct[0], 3 * n + ct[1], 3 * n + ct[2]}); // front +Z
                }
                m.ensure_outward_winding();
                m.recompute_bounds_and_normals();
                return m;
            }
            m.verts.clear();
            m.tris.clear();
        }
    }

    int N = static_cast<int>(merged_pts.size());
    m.verts.reserve(static_cast<size_t>(N) * 2);
    for (const auto& p : merged_pts) m.verts.push_back({p.x, p.y, -half_d});
    for (const auto& p : merged_pts) m.verts.push_back({p.x, p.y,  half_d});

    // Extrude outer loop walls
    int out_n = static_cast<int>(outer.size());
    for (int i = 0; i < out_n; ++i) {
        int ni = (i + 1) % out_n;
        m.tris.push_back({i, ni, N + ni});
        m.tris.push_back({i, N + ni, N + i});
    }
    // Extrude hole walls (holes are ordered CW when viewed from +Z -> inner walls face inward)
    int off = out_n;
    for (const auto& h : holes) {
        int hn = static_cast<int>(h.size());
        for (int i = 0; i < hn; ++i) {
            int ni = (i + 1) % hn;
            m.tris.push_back({off + i, off + ni, N + off + ni});
            m.tris.push_back({off + i, N + off + ni, N + off + i});
        }
        off += hn;
    }

    for (const auto& ct : cap_tris) {
        m.tris.push_back({ct[0], ct[2], ct[1]});
        m.tris.push_back({N + ct[0], N + ct[1], N + ct[2]});
    }

    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

// =====================================================================
// Zero-Dependency TrueType SFNT Parser (cmap + loca + glyf + hmtx)
// =====================================================================
struct TrueTypeFont {
    std::vector<uint8_t> data;
    bool loaded = false;
    uint16_t units_per_em = 2048;
    uint16_t num_glyphs = 0;
    uint16_t num_hmetrics = 0;
    int16_t index_to_loc_format = 1;
    uint32_t loca_off = 0, loca_len = 0;
    uint32_t glyf_off = 0, glyf_len = 0;
    uint32_t hmtx_off = 0, hmtx_len = 0;
    uint32_t cmap_sub_off = 0;
    uint16_t cmap_format = 0;

    uint16_t u16(size_t o) const {
        if (o + 2 > data.size()) return 0;
        return static_cast<uint16_t>((data[o] << 8) | data[o + 1]);
    }
    int16_t i16(size_t o) const { return static_cast<int16_t>(u16(o)); }
    uint32_t u32(size_t o) const {
        if (o + 4 > data.size()) return 0;
        return (static_cast<uint32_t>(data[o]) << 24) | (static_cast<uint32_t>(data[o + 1]) << 16) |
               (static_cast<uint32_t>(data[o + 2]) << 8) | static_cast<uint32_t>(data[o + 3]);
    }

    bool init_from_paths() {
        static const char* kPaths[] = {
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
            "/System/Library/Fonts/Helvetica.ttc"
        };
        for (const char* p : kPaths) {
            std::ifstream ifs(p, std::ios::binary | std::ios::ate);
            if (!ifs.is_open()) continue;
            auto sz = ifs.tellg();
            if (sz <= 64 || sz > 16 * 1024 * 1024) continue;
            data.resize(static_cast<size_t>(sz));
            ifs.seekg(0);
            ifs.read(reinterpret_cast<char*>(data.data()), sz);
            if (parse_tables()) {
                loaded = true;
                return true;
            }
            data.clear();
        }
        return false;
    }

    bool parse_tables() {
        if (data.size() < 12) return false;
        uint16_t num_tables = u16(4);
        if (12u + num_tables * 16u > data.size()) return false;
        uint32_t head_off = 0, maxp_off = 0, hhea_off = 0, cmap_off = 0;
        for (uint16_t i = 0; i < num_tables; ++i) {
            size_t rec = 12u + i * 16u;
            uint32_t tag = u32(rec);
            uint32_t off = u32(rec + 8);
            uint32_t len = u32(rec + 12);
            if (off + len > data.size()) continue;
            if (tag == 0x68656164u) head_off = off; // head
            else if (tag == 0x6D617870u) maxp_off = off; // maxp
            else if (tag == 0x68686561u) hhea_off = off; // hhea
            else if (tag == 0x686D7478u) { hmtx_off = off; hmtx_len = len; } // hmtx
            else if (tag == 0x6C6F6361u) { loca_off = off; loca_len = len; } // loca
            else if (tag == 0x676C7966u) { glyf_off = off; glyf_len = len; } // glyf
            else if (tag == 0x636D6170u) cmap_off = off; // cmap
        }
        if (!head_off || !maxp_off || !loca_off || !glyf_off || !cmap_off) return false;
        units_per_em = std::max<uint16_t>(64, u16(head_off + 18));
        index_to_loc_format = i16(head_off + 50);
        num_glyphs = u16(maxp_off + 4);
        if (hhea_off) num_hmetrics = u16(hhea_off + 34);

        uint16_t num_enc = u16(cmap_off + 2);
        uint32_t best_sub = 0;
        int best_pri = -1;
        for (uint16_t i = 0; i < num_enc; ++i) {
            size_t rec = cmap_off + 4u + i * 8u;
            uint16_t pid = u16(rec);
            uint16_t eid = u16(rec + 2);
            uint32_t sub = cmap_off + u32(rec + 4);
            if (sub + 4 > data.size()) continue;
            uint16_t fmt = u16(sub);
            int pri = -1;
            if (pid == 3 && eid == 10 && fmt == 12) pri = 4;
            else if (pid == 3 && eid == 1 && fmt == 4) pri = 3;
            else if (pid == 0 && (eid == 3 || eid == 4) && (fmt == 4 || fmt == 12)) pri = 2;
            if (pri > best_pri) {
                best_pri = pri;
                best_sub = sub;
                cmap_format = fmt;
            }
        }
        cmap_sub_off = best_sub;
        return cmap_sub_off != 0;
    }

    uint16_t codepoint_to_gid(uint32_t cp) const {
        if (!loaded || !cmap_sub_off) return 0;
        if (cmap_format == 4) {
            uint16_t seg_count = u16(cmap_sub_off + 6) / 2;
            size_t end_off = cmap_sub_off + 14u;
            size_t start_off = end_off + seg_count * 2u + 2u;
            size_t delta_off = start_off + seg_count * 2u;
            size_t range_off = delta_off + seg_count * 2u;
            for (uint16_t i = 0; i < seg_count; ++i) {
                uint16_t ec = u16(end_off + i * 2u);
                if (cp > ec) continue;
                uint16_t sc = u16(start_off + i * 2u);
                if (cp < sc) return 0;
                int16_t delta = i16(delta_off + i * 2u);
                uint16_t ro = u16(range_off + i * 2u);
                if (ro == 0) return static_cast<uint16_t>((static_cast<int>(cp) + delta) & 0xFFFF);
                size_t addr = range_off + i * 2u + ro + (cp - sc) * 2u;
                uint16_t gid = u16(addr);
                if (gid == 0) return 0;
                return static_cast<uint16_t>((static_cast<int>(gid) + delta) & 0xFFFF);
            }
            return 0;
        } else if (cmap_format == 12) {
            uint32_t n_groups = u32(cmap_sub_off + 12);
            for (uint32_t i = 0; i < n_groups; ++i) {
                size_t rec = cmap_sub_off + 16u + i * 12u;
                uint32_t sc = u32(rec), ec = u32(rec + 4), sg = u32(rec + 8);
                if (cp >= sc && cp <= ec) return static_cast<uint16_t>(sg + (cp - sc));
            }
        }
        return 0;
    }

    float glyph_advance(uint16_t gid) const {
        if (!hmtx_off || num_hmetrics == 0) return static_cast<float>(units_per_em) * 0.6f;
        uint16_t idx = std::min<uint16_t>(gid, num_hmetrics - 1);
        return static_cast<float>(u16(hmtx_off + idx * 4u));
    }

    bool glyph_range(uint16_t gid, uint32_t& out_off, uint32_t& out_end) const {
        if (gid >= num_glyphs) return false;
        if (index_to_loc_format == 0) {
            uint32_t a = u16(loca_off + gid * 2u) * 2u;
            uint32_t b = u16(loca_off + (gid + 1u) * 2u) * 2u;
            out_off = glyf_off + a;
            out_end = glyf_off + b;
        } else {
            uint32_t a = u32(loca_off + gid * 4u);
            uint32_t b = u32(loca_off + (gid + 1u) * 4u);
            out_off = glyf_off + a;
            out_end = glyf_off + b;
        }
        return out_end > out_off && out_end <= data.size();
    }

    void extract_glyph_contours(uint16_t gid, float m00, float m01, float m10, float m11, float tx, float ty,
                                std::vector<std::vector<Vec2>>& out_loops, int depth = 0) const {
        if (depth > 4) return;
        uint32_t go = 0, ge = 0;
        if (!glyph_range(gid, go, ge)) return;
        int16_t n_contours = i16(go);
        if (n_contours == 0) return;

        if (n_contours > 0) {
            size_t p = go + 10u;
            std::vector<uint16_t> end_pts(n_contours);
            for (int i = 0; i < n_contours; ++i) {
                end_pts[i] = u16(p);
                p += 2u;
            }
            int n_pts = static_cast<int>(end_pts.back()) + 1;
            uint16_t instr_len = u16(p);
            p += 2u + instr_len;
            if (p >= ge || n_pts <= 0 || n_pts > 8192) return;

            std::vector<uint8_t> flags(n_pts, 0);
            for (int i = 0; i < n_pts && p < ge;) {
                uint8_t f = data[p++];
                flags[i++] = f;
                if (f & 8) {
                    uint8_t rep = (p < ge) ? data[p++] : 0;
                    while (rep-- > 0 && i < n_pts) flags[i++] = f;
                }
            }

            std::vector<int> xs(n_pts, 0), ys(n_pts, 0);
            int cx = 0;
            for (int i = 0; i < n_pts; ++i) {
                uint8_t f = flags[i];
                int dx = 0;
                if (f & 2) {
                    uint8_t b = (p < ge) ? data[p++] : 0;
                    dx = (f & 16) ? b : -static_cast<int>(b);
                } else if (!(f & 16)) {
                    dx = i16(p);
                    p += 2u;
                }
                cx += dx;
                xs[i] = cx;
            }
            int cy = 0;
            for (int i = 0; i < n_pts; ++i) {
                uint8_t f = flags[i];
                int dy = 0;
                if (f & 4) {
                    uint8_t b = (p < ge) ? data[p++] : 0;
                    dy = (f & 32) ? b : -static_cast<int>(b);
                } else if (!(f & 32)) {
                    dy = i16(p);
                    p += 2u;
                }
                cy += dy;
                ys[i] = cy;
            }

            int start = 0;
            for (int c = 0; c < n_contours; ++c) {
                int end = static_cast<int>(end_pts[c]);
                int cnt = end - start + 1;
                if (cnt >= 3) {
                    struct Pt { Vec2 p; bool on; };
                    std::vector<Pt> raw;
                    raw.reserve(cnt * 2);
                    for (int k = 0; k < cnt; ++k) {
                        int idx = start + k;
                        float fx = static_cast<float>(xs[idx]);
                        float fy = static_cast<float>(ys[idx]);
                        Vec2 tp{m00 * fx + m01 * fy + tx, m10 * fx + m11 * fy + ty};
                        raw.push_back({tp, (flags[idx] & 1) != 0});
                    }
                    // Expand implicit ON-curve midpoints between adjacent OFF-curve points
                    std::vector<Pt> expanded;
                    expanded.reserve(raw.size() * 2);
                    for (size_t k = 0; k < raw.size(); ++k) {
                        const Pt& cur = raw[k];
                        const Pt& nxt = raw[(k + 1) % raw.size()];
                        expanded.push_back(cur);
                        if (!cur.on && !nxt.on) {
                            expanded.push_back({{(cur.p.x + nxt.p.x) * 0.5f, (cur.p.y + nxt.p.y) * 0.5f}, true});
                        }
                    }
                    // Rotate so expanded[0] is ON-curve
                    size_t rot0 = 0;
                    for (size_t k = 0; k < expanded.size(); ++k) {
                        if (expanded[k].on) { rot0 = k; break; }
                    }
                    if (!expanded[rot0].on) {
                        // All off-curve loop -> emit control midpoints first
                        Vec2 mid0{(expanded.back().p.x + expanded[0].p.x) * 0.5f, (expanded.back().p.y + expanded[0].p.y) * 0.5f};
                        expanded.insert(expanded.begin(), {mid0, true});
                        rot0 = 0;
                    }

                    std::vector<Vec2> poly;
                    size_t m = expanded.size();
                    poly.push_back(expanded[rot0].p);
                    size_t k = 1;
                    while (k <= m) {
                        const Pt& p_cur = expanded[(rot0 + k) % m];
                        if (p_cur.on) {
                            if (k < m) poly.push_back(p_cur.p);
                            k += 1;
                        } else {
                            Vec2 p0 = poly.back();
                            Vec2 ctrl = p_cur.p;
                            Vec2 p2 = expanded[(rot0 + k + 1) % m].p;
                            constexpr int STEPS = 5;
                            for (int s = 1; s <= STEPS; ++s) {
                                float t = static_cast<float>(s) / STEPS;
                                float u = 1.0f - t;
                                if (s < STEPS || (k + 1) < m) {
                                    poly.push_back({
                                        u * u * p0.x + 2.0f * u * t * ctrl.x + t * t * p2.x,
                                        u * u * p0.y + 2.0f * u * t * ctrl.y + t * t * p2.y
                                    });
                                }
                            }
                            k += 2;
                        }
                    }
                    if (poly.size() >= 3) out_loops.push_back(std::move(poly));
                }
                start = end + 1;
            }
        } else {
            // Compound glyph
            size_t p = go + 10u;
            while (p + 4 <= ge) {
                uint16_t flags = u16(p);
                uint16_t sub_gid = u16(p + 2);
                p += 4u;
                float a1 = 0.0f, a2 = 0.0f;
                if (flags & 1) {
                    a1 = static_cast<float>(i16(p));
                    a2 = static_cast<float>(i16(p + 2));
                    p += 4u;
                } else {
                    a1 = static_cast<float>(static_cast<int8_t>(data[p]));
                    a2 = static_cast<float>(static_cast<int8_t>(data[p + 1]));
                    p += 2u;
                }
                float c00 = 1.0f, c01 = 0.0f, c10 = 0.0f, c11 = 1.0f;
                if (flags & 8) {
                    c00 = c11 = static_cast<float>(i16(p)) / 16384.0f;
                    p += 2u;
                } else if (flags & 64) {
                    c00 = static_cast<float>(i16(p)) / 16384.0f;
                    c11 = static_cast<float>(i16(p + 2)) / 16384.0f;
                    p += 4u;
                } else if (flags & 128) {
                    c00 = static_cast<float>(i16(p)) / 16384.0f;
                    c10 = static_cast<float>(i16(p + 2)) / 16384.0f;
                    c01 = static_cast<float>(i16(p + 4)) / 16384.0f;
                    c11 = static_cast<float>(i16(p + 6)) / 16384.0f;
                    p += 8u;
                }
                float dx = (flags & 2) ? a1 : 0.0f;
                float dy = (flags & 2) ? a2 : 0.0f;
                extract_glyph_contours(
                    sub_gid,
                    m00 * c00 + m01 * c10, m00 * c01 + m01 * c11,
                    m10 * c00 + m11 * c10, m10 * c01 + m11 * c11,
                    m00 * dx + m01 * dy + tx, m10 * dx + m11 * dy + ty,
                    out_loops, depth + 1
                );
                if (!(flags & 32)) break;
            }
        }
    }
};

inline const TrueTypeFont& get_system_ttf() {
    static TrueTypeFont font = []() {
        TrueTypeFont f;
        f.init_from_paths();
        return f;
    }();
    return font;
}

inline bool point_in_poly_2d(const Vec2& p, const std::vector<Vec2>& poly) {
    bool inside = false;
    size_t n = poly.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        float yi = poly[i].y, yj = poly[j].y;
        if (((yi > p.y) != (yj > p.y)) &&
            (p.x < (poly[j].x - poly[i].x) * (p.y - yi) / ((yj - yi) + 1e-12f) + poly[i].x)) {
            inside = !inside;
        }
    }
    return inside;
}

// Crisp bitmap-to-contour connected-quad extrusion fallback when system TTF font is unavailable
inline const uint8_t* glyph_bits_5x7(char c) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    static const uint8_t EMPTY[7] = {0,0,0,0,0,0,0};
    static const struct { char ch; uint8_t rows[7]; } FONT[] = {
        {'A',{14,17,17,31,17,17,17}}, {'B',{30,17,17,30,17,17,30}}, {'C',{14,17,16,16,16,17,14}},
        {'D',{30,17,17,17,17,17,30}}, {'E',{31,16,16,30,16,16,31}}, {'F',{31,16,16,30,16,16,16}},
        {'G',{14,17,16,23,17,17,15}}, {'H',{17,17,17,31,17,17,17}}, {'I',{14,4,4,4,4,4,14}},
        {'J',{7,2,2,2,18,18,12}},     {'K',{17,18,20,24,20,18,17}}, {'L',{16,16,16,16,16,16,31}},
        {'M',{17,27,21,21,17,17,17}}, {'N',{17,25,21,19,17,17,17}}, {'O',{14,17,17,17,17,17,14}},
        {'P',{30,17,17,30,16,16,16}}, {'Q',{14,17,17,17,21,18,13}}, {'R',{30,17,17,30,20,18,17}},
        {'S',{15,16,16,14,1,1,30}},   {'T',{31,4,4,4,4,4,4}},       {'U',{17,17,17,17,17,17,14}},
        {'V',{17,17,17,17,17,10,4}},  {'W',{17,17,17,21,21,27,17}}, {'X',{17,17,10,4,10,17,17}},
        {'Y',{17,17,10,4,4,4,4}},     {'Z',{31,1,2,4,8,16,31}},     {'0',{14,17,19,21,25,17,14}},
        {'1',{4,12,4,4,4,4,14}},      {'2',{14,17,1,2,4,8,31}},     {'3',{30,1,1,14,1,1,30}},
        {'4',{2,6,10,18,31,2,2}},     {'5',{31,16,30,1,1,17,14}},   {'6',{14,16,30,17,17,17,14}},
        {'7',{31,1,2,4,8,8,8}},       {'8',{14,17,17,14,17,17,14}}, {'9',{14,17,17,15,1,1,14}},
        {'!',{4,4,4,4,4,0,4}},        {'-',{0,0,0,31,0,0,0}},       {'.',{0,0,0,0,0,12,12}},
        {':',{0,12,12,0,12,12,0}},    {'/',{1,2,2,4,8,8,16}},       {'+',{0,4,4,31,4,4,0}},
        {'_',{0,0,0,0,0,0,31}},       {' ',{0,0,0,0,0,0,0}},
    };
    for (const auto& f : FONT) if (f.ch == c) return f.rows;
    return EMPTY;
}

// Trace exact closed voxel-boundary loop(s) of a 5x7 glyph bitmap and simplify collinear steps -> 100% manifold polygons!
inline void trace_glyph_contours(const uint8_t* rows, float cell_w, float cell_h, float x_off,
                                 std::vector<std::vector<Vec2>>& outers,
                                 std::vector<std::vector<Vec2>>& holes) {
    auto filled = [&](int x, int y) -> bool {
        if (x < 0 || x >= 5 || y < 0 || y >= 7) return false;
        return ((rows[y] >> (4 - x)) & 1) != 0;
    };

    struct Edge { int x0, y0, x1, y1; bool used = false; };
    std::vector<Edge> edges;
    for (int y = 0; y < 7; ++y) {
        int gy = 6 - y;
        for (int x = 0; x < 5; ++x) {
            if (!filled(x, y)) continue;
            if (!filled(x, y + 1)) edges.push_back({x, gy, x + 1, gy});
            if (!filled(x + 1, y)) edges.push_back({x + 1, gy, x + 1, gy + 1});
            if (!filled(x, y - 1)) edges.push_back({x + 1, gy + 1, x, gy + 1});
            if (!filled(x - 1, y)) edges.push_back({x, gy + 1, x, gy});
        }
    }

    auto key = [](int x, int y) -> int { return y * 16 + x; };
    std::unordered_map<int, std::vector<size_t>> start_map;
    for (size_t i = 0; i < edges.size(); ++i) start_map[key(edges[i].x0, edges[i].y0)].push_back(i);

    for (size_t i = 0; i < edges.size(); ++i) {
        if (edges[i].used) continue;
        std::vector<std::pair<int, int>> grid_loop;
        size_t cur_e = i;
        int sx = edges[i].x0, sy = edges[i].y0;
        int prev_dx = edges[i].x1 - edges[i].x0;
        int prev_dy = edges[i].y1 - edges[i].y0;

        while (!edges[cur_e].used) {
            edges[cur_e].used = true;
            grid_loop.push_back({edges[cur_e].x0, edges[cur_e].y0});
            int nx = edges[cur_e].x1, ny = edges[cur_e].y1;
            if (nx == sx && ny == sy) break;

            const auto& cands = start_map[key(nx, ny)];
            size_t next_e = SIZE_MAX;
            int best_score = -999;
            for (size_t ci : cands) {
                if (edges[ci].used) continue;
                int dx = edges[ci].x1 - edges[ci].x0;
                int dy = edges[ci].y1 - edges[ci].y0;
                int turn = prev_dx * dy - prev_dy * dx;
                int dotv = prev_dx * dx + prev_dy * dy;
                int score = (turn == 1) ? 3 : ((dotv == 1) ? 2 : 1);
                if (score > best_score) { best_score = score; next_e = ci; }
            }
            if (next_e == SIZE_MAX) break;
            prev_dx = edges[next_e].x1 - edges[next_e].x0;
            prev_dy = edges[next_e].y1 - edges[next_e].y0;
            cur_e = next_e;
        }

        if (grid_loop.size() < 4) continue;
        std::vector<Vec2> simp;
        size_t n = grid_loop.size();
        for (size_t k = 0; k < n; ++k) {
            auto p = grid_loop[(k + n - 1) % n];
            auto c = grid_loop[k];
            auto q = grid_loop[(k + 1) % n];
            int dx1 = c.first - p.first, dy1 = c.second - p.second;
            int dx2 = q.first - c.first, dy2 = q.second - c.second;
            if (dx1 * dy2 - dy1 * dx2 != 0) {
                simp.push_back({x_off + c.first * cell_w, c.second * cell_h});
            }
        }
        if (simp.size() < 3) continue;
        double area = signed_area(simp);
        if (area > 0.0) outers.push_back(std::move(simp));
        else holes.push_back(std::move(simp));
    }
}

} // namespace text_svg_detail

// 1. Crisp 3D Extruded & Beveled Text Mesh (TrueType smooth Bezier font with bitmap fallback)
inline Mesh make_text_3d(const std::string& str, float depth = 2.5f, float bevel = 0.25f) {
    if (str.empty()) return make_box(4, 4, depth);

    std::vector<Mesh> parts;
    const auto& ttf = text_svg_detail::get_system_ttf();
    if (ttf.loaded) {
        float scale = 14.5f / static_cast<float>(ttf.units_per_em);
        float cursor_x = 0.0f;
        for (unsigned char uc : str) {
            uint16_t gid = ttf.codepoint_to_gid(static_cast<uint32_t>(uc));
            std::vector<std::vector<Vec2>> loops;
            ttf.extract_glyph_contours(gid, scale, 0.0f, 0.0f, scale, cursor_x, 0.0f, loops, 0);
            cursor_x += ttf.glyph_advance(gid) * scale * 1.03f;

            // Clean loops & group by point-in-polygon nesting depth (even=outer, odd=hole)
            std::vector<std::vector<Vec2>> clean;
            for (auto& lp : loops) {
                std::vector<Vec2> c;
                for (const auto& p : lp) {
                    if (c.empty() || std::hypot(p.x - c.back().x, p.y - c.back().y) > 2e-3f) c.push_back(p);
                }
                if (c.size() > 1 && std::hypot(c.front().x - c.back().x, c.front().y - c.back().y) < 2e-3f) c.pop_back();
                if (c.size() >= 3 && std::fabs(text_svg_detail::signed_area(c)) > 1e-4) {
                    clean.push_back(std::move(c));
                }
            }
            if (clean.empty()) continue;

            size_t nc = clean.size();
            std::vector<int> parent(nc, -1);
            std::vector<int> depth_lvl(nc, 0);
            for (size_t i = 0; i < nc; ++i) {
                double ai = std::fabs(text_svg_detail::signed_area(clean[i]));
                double best_parent_area = 1e30;
                for (size_t j = 0; j < nc; ++j) {
                    if (i == j) continue;
                    double aj = std::fabs(text_svg_detail::signed_area(clean[j]));
                    if (aj <= ai) continue;
                    if (text_svg_detail::point_in_poly_2d(clean[i][0], clean[j])) {
                        depth_lvl[i]++;
                        if (aj < best_parent_area) {
                            best_parent_area = aj;
                            parent[i] = static_cast<int>(j);
                        }
                    }
                }
            }

            for (size_t i = 0; i < nc; ++i) {
                if ((depth_lvl[i] & 1) != 0) continue; // only extrude outer islands
                std::vector<std::vector<Vec2>> my_holes;
                for (size_t j = 0; j < nc; ++j) {
                    if ((depth_lvl[j] & 1) == 1 && parent[j] == static_cast<int>(i)) {
                        my_holes.push_back(clean[j]);
                    }
                }
                Mesh pm = text_svg_detail::extrude_contours_z(
                    clean[i], my_holes, depth, my_holes.empty() ? bevel : 0.0f);
                if (!pm.tris.empty()) parts.push_back(std::move(pm));
            }
        }
    } else {
        float cell_w = 1.6f;
        float cell_h = 1.6f;
        float advance = 6.2f * cell_w;
        float total_w = static_cast<float>(str.size()) * advance - 1.2f * cell_w;
        float start_x = -total_w * 0.5f;

        for (size_t ci = 0; ci < str.size(); ++ci) {
            const uint8_t* rows = text_svg_detail::glyph_bits_5x7(str[ci]);
            std::vector<std::vector<Vec2>> outers, holes;
            text_svg_detail::trace_glyph_contours(rows, cell_w, cell_h, start_x + ci * advance, outers, holes);
            for (const auto& outer : outers) {
                std::vector<std::vector<Vec2>> my_holes;
                Vec2 omin{1e9f, 1e9f}, omax{-1e9f, -1e9f};
                for (const auto& p : outer) {
                    omin = {std::min(omin.x, p.x), std::min(omin.y, p.y)};
                    omax = {std::max(omax.x, p.x), std::max(omax.y, p.y)};
                }
                for (const auto& h : holes) {
                    Vec2 hc{0, 0};
                    for (const auto& p : h) { hc.x += p.x; hc.y += p.y; }
                    hc.x /= h.size(); hc.y /= h.size();
                    if (hc.x > omin.x && hc.x < omax.x && hc.y > omin.y && hc.y < omax.y) {
                        my_holes.push_back(h);
                    }
                }
                Mesh pm = text_svg_detail::extrude_contours_z(outer, my_holes, depth, my_holes.empty() ? bevel : 0.0f);
                if (!pm.tris.empty()) parts.push_back(std::move(pm));
            }
        }
    }

    if (parts.empty()) return make_box(8, 8, std::max(0.5f, depth));
    Mesh out = merge_meshes(parts);
    out.name = "Text3D_" + str;
    out.recompute_bounds_and_normals();
    float cx = 0.5f * (out.bounds.bmin.x + out.bounds.bmax.x);
    out.move(-cx, -out.bounds.bmin.y, 0.0f);
    return out;
}

// 2. 2D SVG File or Path-Data Extruder (supports M/m/L/l/H/h/V/v/Q/q/C/c/Z/z)
inline Mesh make_extrude_svg(const std::string& path_or_d, float depth = 4.0f, float bevel = 0.0f) {
    std::string raw_d;
    // Heuristic: if it doesn't look like raw SVG path commands starting with M/m, try loading SVG file
    std::string trimmed = path_or_d;
    while (!trimmed.empty() && std::isspace(static_cast<unsigned char>(trimmed.front()))) trimmed.erase(trimmed.begin());
    bool is_raw_d = (!trimmed.empty() && (trimmed[0] == 'M' || trimmed[0] == 'm'));

    if (!is_raw_d) {
        std::ifstream ifs(path_or_d);
        if (ifs.is_open()) {
            std::ostringstream ss;
            ss << ifs.rdbuf();
            std::string file_txt = ss.str();
            size_t pos = 0;
            while ((pos = file_txt.find("d=", pos)) != std::string::npos) {
                pos += 2;
                while (pos < file_txt.size() && std::isspace(static_cast<unsigned char>(file_txt[pos]))) pos++;
                if (pos < file_txt.size() && (file_txt[pos] == '"' || file_txt[pos] == '\'')) {
                    char q = file_txt[pos++];
                    size_t endq = file_txt.find(q, pos);
                    if (endq != std::string::npos) {
                        raw_d += file_txt.substr(pos, endq - pos) + " ";
                        pos = endq + 1;
                    }
                }
            }
        } else {
            raw_d = path_or_d;
        }
    } else {
        raw_d = path_or_d;
    }

    // Parse SVG path sub-loops
    std::vector<std::vector<Vec2>> loops;
    std::vector<Vec2> cur_loop;
    Vec2 cur{0, 0}, start{0, 0};
    char cmd = 0;
    size_t i = 0;

    auto skip_sep = [&]() {
        while (i < raw_d.size() && (std::isspace(static_cast<unsigned char>(raw_d[i])) || raw_d[i] == ',')) i++;
    };
    auto has_num = [&]() -> bool {
        skip_sep();
        if (i >= raw_d.size()) return false;
        char c = raw_d[i];
        return std::isdigit(static_cast<unsigned char>(c)) || c == '-' || c == '+' || c == '.';
    };
    auto next_num = [&]() -> float {
        skip_sep();
        size_t s = i;
        if (i < raw_d.size() && (raw_d[i] == '+' || raw_d[i] == '-')) i++;
        while (i < raw_d.size() && (std::isdigit(static_cast<unsigned char>(raw_d[i])) || raw_d[i] == '.')) i++;
        if (i < raw_d.size() && (raw_d[i] == 'e' || raw_d[i] == 'E')) {
            i++;
            if (i < raw_d.size() && (raw_d[i] == '+' || raw_d[i] == '-')) i++;
            while (i < raw_d.size() && std::isdigit(static_cast<unsigned char>(raw_d[i]))) i++;
        }
        return static_cast<float>(std::strtod(raw_d.substr(s, i - s).c_str(), nullptr));
    };

    while (i < raw_d.size()) {
        skip_sep();
        if (i >= raw_d.size()) break;
        if (std::isalpha(static_cast<unsigned char>(raw_d[i]))) {
            cmd = raw_d[i++];
        }
        if (cmd == 'Z' || cmd == 'z') {
            if (cur_loop.size() >= 3) loops.push_back(std::move(cur_loop));
            cur_loop.clear();
            cur = start;
            cmd = 0;
            continue;
        }
        if (!has_num()) continue;

        if (cmd == 'M' || cmd == 'm') {
            if (cur_loop.size() >= 3) loops.push_back(std::move(cur_loop));
            cur_loop.clear();
            float x = next_num(), y = next_num();
            cur = (cmd == 'm') ? Vec2{cur.x + x, cur.y + y} : Vec2{x, y};
            start = cur;
            cur_loop.push_back(cur);
            cmd = (cmd == 'm') ? 'l' : 'L';
        } else if (cmd == 'L' || cmd == 'l') {
            float x = next_num(), y = next_num();
            cur = (cmd == 'l') ? Vec2{cur.x + x, cur.y + y} : Vec2{x, y};
            cur_loop.push_back(cur);
        } else if (cmd == 'H' || cmd == 'h') {
            float x = next_num();
            cur.x = (cmd == 'h') ? (cur.x + x) : x;
            cur_loop.push_back(cur);
        } else if (cmd == 'V' || cmd == 'v') {
            float y = next_num();
            cur.y = (cmd == 'v') ? (cur.y + y) : y;
            cur_loop.push_back(cur);
        } else if (cmd == 'Q' || cmd == 'q') {
            float x1 = next_num(), y1 = next_num();
            float x2 = next_num(), y2 = next_num();
            Vec2 p0 = cur;
            Vec2 p1 = (cmd == 'q') ? Vec2{cur.x + x1, cur.y + y1} : Vec2{x1, y1};
            Vec2 p2 = (cmd == 'q') ? Vec2{cur.x + x2, cur.y + y2} : Vec2{x2, y2};
            for (int k = 1; k <= 6; ++k) {
                float t = k / 6.0f, u = 1.0f - t;
                cur_loop.push_back({u*u*p0.x + 2*u*t*p1.x + t*t*p2.x, u*u*p0.y + 2*u*t*p1.y + t*t*p2.y});
            }
            cur = p2;
        } else if (cmd == 'C' || cmd == 'c') {
            float x1 = next_num(), y1 = next_num();
            float x2 = next_num(), y2 = next_num();
            float x3 = next_num(), y3 = next_num();
            Vec2 p0 = cur;
            Vec2 p1 = (cmd == 'c') ? Vec2{cur.x + x1, cur.y + y1} : Vec2{x1, y1};
            Vec2 p2 = (cmd == 'c') ? Vec2{cur.x + x2, cur.y + y2} : Vec2{x2, y2};
            Vec2 p3 = (cmd == 'c') ? Vec2{cur.x + x3, cur.y + y3} : Vec2{x3, y3};
            for (int k = 1; k <= 8; ++k) {
                float t = k / 8.0f, u = 1.0f - t;
                float u2 = u * u, t2 = t * t;
                cur_loop.push_back({
                    u2*u*p0.x + 3*u2*t*p1.x + 3*u*t2*p2.x + t2*t*p3.x,
                    u2*u*p0.y + 3*u2*t*p1.y + 3*u*t2*p2.y + t2*t*p3.y
                });
            }
            cur = p3;
        } else {
            next_num();
        }
    }
    if (cur_loop.size() >= 3) loops.push_back(std::move(cur_loop));
    if (loops.empty()) return make_box(8, 8, std::max(0.5f, depth));

    // Convert SVG +Y-down -> 3D +Y-up & center around XY origin
    Vec2 bmin{1e9f, 1e9f}, bmax{-1e9f, -1e9f};
    for (auto& lp : loops) {
        for (auto& p : lp) {
            p.y = -p.y;
            bmin = {std::min(bmin.x, p.x), std::min(bmin.y, p.y)};
            bmax = {std::max(bmax.x, p.x), std::max(bmax.y, p.y)};
        }
    }
    Vec2 center{(bmin.x + bmax.x) * 0.5f, (bmin.y + bmax.y) * 0.5f};
    for (auto& lp : loops) {
        for (auto& p : lp) { p.x -= center.x; p.y -= center.y; }
    }

    // Group largest loop(s) as outer, interior opposite-area loops as holes
    std::vector<Mesh> parts;
    std::vector<double> areas(loops.size());
    for (size_t k = 0; k < loops.size(); ++k) areas[k] = text_svg_detail::signed_area(loops[k]);
    double max_abs = 0.0;
    int sign_outer = 1;
    for (double a : areas) {
        if (std::fabs(a) > max_abs) { max_abs = std::fabs(a); sign_outer = (a >= 0.0 ? 1 : -1); }
    }

    std::vector<std::vector<Vec2>> holes;
    for (size_t k = 0; k < loops.size(); ++k) {
        if ((areas[k] >= 0 ? 1 : -1) != sign_outer && std::fabs(areas[k]) < max_abs * 0.92) {
            holes.push_back(loops[k]);
        }
    }
    for (size_t k = 0; k < loops.size(); ++k) {
        if ((areas[k] >= 0 ? 1 : -1) == sign_outer || std::fabs(areas[k]) >= max_abs * 0.92) {
            Mesh pm = text_svg_detail::extrude_contours_z(loops[k], holes, depth, holes.empty() ? bevel : 0.0f);
            if (!pm.tris.empty()) parts.push_back(std::move(pm));
            holes.clear();
        }
    }

    if (parts.empty()) return make_box(8, 8, std::max(0.5f, depth));
    Mesh out = merge_meshes(parts);
    out.name = "SVG_Extrude";
    out.recompute_bounds_and_normals();
    out.move(0.0f, -out.bounds.bmin.y, 0.0f);
    return out;
}

} // namespace axm

#endif
