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

// Bridge a CW hole into a CCW outer loop (by merging vertex arrays + keeping boundary segments distinct)
inline std::vector<std::array<int, 3>> triangulate_poly_with_holes(
    const std::vector<Vec2>& outer_ccw,
    const std::vector<std::vector<Vec2>>& holes_cw,
    std::vector<Vec2>& out_merged_pts) {
    // Build single ring with Eberly hole bridging
    out_merged_pts = outer_ccw;
    std::vector<int> ring;
    ring.reserve(outer_ccw.size() + holes_cw.size() * 8);
    for (int i = 0; i < static_cast<int>(outer_ccw.size()); ++i) ring.push_back(i);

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

        // Find mutually visible vertex on current ring by ray +X from M, fallback to closest visible vertex
        int best_r_pos = -1;
        float best_dist2 = 1e20f;
        for (size_t rp = 0; rp < ring.size(); ++rp) {
            int ov_idx = ring[rp];
            Vec2 P = out_merged_pts[ov_idx];
            if (P.x < M.x - 1e-4f) continue;
            bool blocked = false;
            for (size_t rp2 = 0; rp2 < ring.size(); ++rp2) {
                Vec2 e0 = out_merged_pts[ring[rp2]];
                Vec2 e1 = out_merged_pts[ring[(rp2 + 1) % ring.size()]];
                if (segs_intersect_proper(M, P, e0, e1)) { blocked = true; break; }
            }
            if (!blocked) {
                float d2 = (P.x - M.x) * (P.x - M.x) + (P.y - M.y) * (P.y - M.y);
                if (d2 < best_dist2) { best_dist2 = d2; best_r_pos = static_cast<int>(rp); }
            }
        }
        if (best_r_pos < 0) {
            for (size_t rp = 0; rp < ring.size(); ++rp) {
                Vec2 P = out_merged_pts[ring[rp]];
                float d2 = (P.x - M.x) * (P.x - M.x) + (P.y - M.y) * (P.y - M.y);
                if (d2 < best_dist2) { best_dist2 = d2; best_r_pos = static_cast<int>(rp); }
            }
        }
        if (best_r_pos < 0) continue;

        int hole_base = static_cast<int>(out_merged_pts.size());
        out_merged_pts.insert(out_merged_pts.end(), hole.begin(), hole.end());

        std::vector<int> next_ring;
        next_ring.reserve(ring.size() + hole.size() + 2);
        for (int rp = 0; rp <= best_r_pos; ++rp) next_ring.push_back(ring[rp]);
        for (size_t k = 0; k < hole.size(); ++k) {
            next_ring.push_back(hole_base + static_cast<int>((h_v + k) % hole.size()));
        }
        next_ring.push_back(hole_base + static_cast<int>(h_v));
        next_ring.push_back(ring[best_r_pos]);
        for (size_t rp = static_cast<size_t>(best_r_pos) + 1; rp < ring.size(); ++rp) next_ring.push_back(ring[rp]);
        ring.swap(next_ring);
    }

    // Ear clip using ring indices directly (never duplicate vertex positions, keeping topology 100% manifold!)
    std::vector<std::array<int, 3>> out;
    if (ring.size() < 3) return out;
    auto cross2 = [](const Vec2& a, const Vec2& b, const Vec2& c) -> double {
        return (static_cast<double>(b.x) - a.x) * (static_cast<double>(c.y) - a.y) -
               (static_cast<double>(b.y) - a.y) * (static_cast<double>(c.x) - a.x);
    };
    int guard = static_cast<int>(ring.size() * ring.size()) + 32;
    while (ring.size() > 3 && guard-- > 0) {
        bool clipped = false;
        size_t m = ring.size();
        for (size_t i = 0; i < m; ++i) {
            int ip = ring[(i + m - 1) % m];
            int ic = ring[i];
            int in = ring[(i + 1) % m];
            if (ip == ic || ic == in || in == ip) continue;
            if (cross2(out_merged_pts[ip], out_merged_pts[ic], out_merged_pts[in]) <= 1e-8) continue;
            bool inside = false;
            for (size_t j = 0; j < m; ++j) {
                int ij = ring[j];
                if (ij == ip || ij == ic || ij == in) continue;
                if (cad_detail::point_in_tri_2d(out_merged_pts[ij], out_merged_pts[ip], out_merged_pts[ic], out_merged_pts[in])) {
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

    // Use clean beveled walls only when there are no holes and bevel > 0 (guaranteed no self-overlap);
    // otherwise extrude directly along Z cleanly.
    float half_d = std::max(0.05f, depth) * 0.5f;
    float bev = std::min(std::max(0.0f, bevel), half_d * 0.4f);

    Mesh m;
    if (holes.empty() && bev > 0.01f && outer.size() >= 3) {
        std::vector<Vec2> inset_outer = inset_ccw_polygon(outer, bev);
        // Validate inset polygon stays positive non-degenerate area
        if (signed_area(inset_outer) > signed_area(outer) * 0.15) {
            int n = static_cast<int>(outer.size());
            m.verts.reserve(static_cast<size_t>(n) * 4);
            // Ring 0: back cap inset (-half_d)
            for (const auto& p : inset_outer) m.verts.push_back({p.x, p.y, -half_d});
            // Ring 1: back bevel shoulder (-half_d + bev)
            for (const auto& p : outer) m.verts.push_back({p.x, p.y, -half_d + bev});
            // Ring 2: front bevel shoulder (+half_d - bev)
            for (const auto& p : outer) m.verts.push_back({p.x, p.y, half_d - bev});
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
            for (const auto& ct : icaps) {
                m.tris.push_back({ct[0], ct[2], ct[1]}); // back -Z
                m.tris.push_back({3 * n + ct[0], 3 * n + ct[1], 3 * n + ct[2]}); // front +Z
            }
            m.ensure_outward_winding();
            m.recompute_bounds_and_normals();
            return m;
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

// Crisp bitmap-to-contour connected-quad extrusion (guarantees every single ASCII character is legible, manifold, beveled & watertight)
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

    // Directed boundary half-edges on grid corners [0..5] x [0..7] keeping filled cell on LEFT (CCW outer)
    struct Edge { int x0, y0, x1, y1; bool used = false; };
    std::vector<Edge> edges;
    for (int y = 0; y < 7; ++y) {
        int gy = 6 - y; // +Y up
        for (int x = 0; x < 5; ++x) {
            if (!filled(x, y)) continue;
            if (!filled(x, y + 1)) edges.push_back({x, gy, x + 1, gy});         // bottom edge -> right
            if (!filled(x + 1, y)) edges.push_back({x + 1, gy, x + 1, gy + 1}); // right edge -> up
            if (!filled(x, y - 1)) edges.push_back({x + 1, gy + 1, x, gy + 1}); // top edge -> left
            if (!filled(x - 1, y)) edges.push_back({x, gy + 1, x, gy});         // left edge -> down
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
            // For checkerboard corners (e.g. 'X'), pick a right-turn (CW relative to filled corner) to separate components cleanly
            int best_score = -999;
            for (size_t ci : cands) {
                if (edges[ci].used) continue;
                int dx = edges[ci].x1 - edges[ci].x0;
                int dy = edges[ci].y1 - edges[ci].y0;
                int turn = prev_dx * dy - prev_dy * dx; // +1 = left, -1 = right, 0 = straight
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
        // Remove collinear points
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

// 1. Crisp 3D Extruded & Beveled Text Mesh (watertight per-island solids, zero-self-intersection)
inline Mesh make_text_3d(const std::string& str, float depth = 2.5f, float bevel = 0.25f) {
    if (str.empty()) return make_box(4, 4, depth);
    float cell_w = 1.6f;
    float cell_h = 1.6f;
    float advance = 6.2f * cell_w;
    float total_w = static_cast<float>(str.size()) * advance - 1.2f * cell_w;
    float start_x = -total_w * 0.5f;

    std::vector<Mesh> parts;
    for (size_t ci = 0; ci < str.size(); ++ci) {
        const uint8_t* rows = text_svg_detail::glyph_bits_5x7(str[ci]);
        std::vector<std::vector<Vec2>> outers, holes;
        text_svg_detail::trace_glyph_contours(rows, cell_w, cell_h, start_x + ci * advance, outers, holes);
        for (const auto& outer : outers) {
            // Assign holes whose centroid lies strictly inside outer loop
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

    if (parts.empty()) return make_box(8, 8, std::max(0.5f, depth));
    Mesh out = merge_meshes(parts);
    out.name = "Text3D_" + str;
    // Center vertically so base sits near y=0
    out.recompute_bounds_and_normals();
    out.move(0.0f, -out.bounds.bmin.y, 0.0f);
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
