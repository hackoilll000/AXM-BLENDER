#ifndef AXM_AI_VISION_HPP
#define AXM_AI_VISION_HPP

#include "scene.hpp"
#include "scene_renderer.hpp"
#include "png_writer.hpp"
#include <sstream>
#include <iomanip>
#include <array>
#include <cstdio>

namespace axm {

inline bool aabb_overlap_ai(const AABB& a, const AABB& b) {
    return !(a.bmax.x < b.bmin.x || a.bmin.x > b.bmax.x ||
             a.bmax.y < b.bmin.y || a.bmin.y > b.bmax.y ||
             a.bmax.z < b.bmin.z || a.bmin.z > b.bmax.z);
}

inline std::string esc_json_ai(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 4);
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') {}
        else if (c == '\t') out += "\\t";
        else out += c;
    }
    return out;
}

inline std::array<uint8_t, 3> object_id_rgb(int oid) {
    if (oid == -2) return {40, 48, 58}; // Floor
    if (oid < 0) return {8, 10, 14};    // Sky / Background
    // Golden-ratio hue stepping + bit mixing for high-contrast unique semantic segmentation colors
    uint32_t h = static_cast<uint32_t>(oid + 1) * 2654435761u;
    uint8_t r = static_cast<uint8_t>(60 + ((h >> 0) & 0xBF));
    uint8_t g = static_cast<uint8_t>(60 + ((h >> 8) & 0xBF));
    uint8_t b = static_cast<uint8_t>(60 + ((h >> 16) & 0xBF));
    // Ensure strong contrast and uniqueness
    if ((oid % 3) == 0) r = static_cast<uint8_t>(std::max<int>(r, 180));
    else if ((oid % 3) == 1) g = static_cast<uint8_t>(std::max<int>(g, 180));
    else b = static_cast<uint8_t>(std::max<int>(b, 180));
    return {r, g, b};
}

inline std::string rgb_to_hex_ai(const std::array<uint8_t, 3>& c) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "#%02X%02X%02X", c[0], c[1], c[2]);
    return std::string(buf);
}

inline std::string object_id_legend_json(const Scene& sc) {
    std::ostringstream ss;
    ss << "{";
    bool first = true;
    auto emit_entry = [&](const std::string& hex, const std::string& name) {
        if (!first) ss << ", ";
        ss << "\"" << hex << "\": \"" << esc_json_ai(name) << "\"";
        first = false;
    };
    if (sc.show_floor) emit_entry(rgb_to_hex_ai(object_id_rgb(-2)), "__floor__");
    for (size_t i = 0; i < sc.objects.size(); ++i) {
        emit_entry(rgb_to_hex_ai(object_id_rgb(static_cast<int>(i))), sc.objects[i].name);
    }
    ss << "}";
    return ss.str();
}

inline std::string inspect_scene_spatial_json(const Scene& sc, const Camera& cam, int w, int h) {
    (void)w;
    (void)h;
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(4);
    ss << "{\n  \"camera\": {\n"
       << "    \"eye\": [" << cam.origin.x << "," << cam.origin.y << "," << cam.origin.z << "],\n"
       << "    \"target\": [" << (cam.origin + cam.fwd * 20.0f).x << "," << (cam.origin + cam.fwd * 20.0f).y << "," << (cam.origin + cam.fwd * 20.0f).z << "]\n"
       << "  },\n  \"objects\": [\n";

    Frustum frustum = cam.get_frustum(0.05f, 5000.0f);
    for (size_t i = 0; i < sc.objects.size(); ++i) {
        const auto& obj = sc.objects[i];
        AABB wb = obj.world_bounds;
        Vec3 sz = wb.extent();
        Vec3 ctr = wb.center();
        bool in_frust = frustum.intersects_aabb(wb);

        float x0 = 1.0f, y0 = 1.0f, x1 = 0.0f, y1 = 0.0f;
        int visible_pts = 0;
        Vec3 pts[8] = {
            {wb.bmin.x, wb.bmin.y, wb.bmin.z}, {wb.bmax.x, wb.bmin.y, wb.bmin.z},
            {wb.bmin.x, wb.bmax.y, wb.bmin.z}, {wb.bmax.x, wb.bmax.y, wb.bmin.z},
            {wb.bmin.x, wb.bmin.y, wb.bmax.z}, {wb.bmax.x, wb.bmin.y, wb.bmax.z},
            {wb.bmin.x, wb.bmax.y, wb.bmax.z}, {wb.bmax.x, wb.bmax.y, wb.bmax.z}
        };
        for (const auto& pt : pts) {
            float u = 0, v = 0, d = 0;
            if (cam.project_world_to_uv(pt, u, v, d) && d > 0.05f) {
                visible_pts++;
                x0 = std::min(x0, u);
                x1 = std::max(x1, u);
                y0 = std::min(y0, 1.0f - v);
                y1 = std::max(y1, 1.0f - v);
            }
        }

        std::string status = "OUT_OF_FRAME";
        if (in_frust && visible_pts > 0) {
            if (x0 <= 0.005f && x1 >= 0.995f && y0 <= 0.005f && y1 >= 0.995f) status = "IN_FRAME";
            else if (x0 < 0.0f) status = "CLIPPED_LEFT";
            else if (x1 > 1.0f) status = "CLIPPED_RIGHT";
            else if (y0 < 0.0f) status = "CLIPPED_TOP";
            else if (y1 > 1.0f) status = "CLIPPED_BOTTOM";
            else status = "IN_FRAME";
        }
        float vis_pct = static_cast<float>(visible_pts) / 8.0f * 100.0f;
        float gap_floor = wb.bmin.y - sc.floor_y;

        if (i) ss << ",\n";
        ss << "    {\n"
           << "      \"name\": \"" << esc_json_ai(obj.name) << "\",\n"
           << "      \"id_color\": \"" << rgb_to_hex_ai(object_id_rgb(static_cast<int>(i))) << "\",\n"
           << "      \"tri_count\": " << obj.mesh.tris.size() << ",\n"
           << "      \"min\": [" << wb.bmin.x << "," << wb.bmin.y << "," << wb.bmin.z << "],\n"
           << "      \"max\": [" << wb.bmax.x << "," << wb.bmax.y << "," << wb.bmax.z << "],\n"
           << "      \"center\": [" << ctr.x << "," << ctr.y << "," << ctr.z << "],\n"
           << "      \"size\": [" << sz.x << "," << sz.y << "," << sz.z << "],\n"
           << "      \"screen_rect\": [" << x0 << "," << y0 << "," << x1 << "," << y1 << "],\n"
           << "      \"in_frustum\": " << (in_frust ? "true" : "false") << ",\n"
           << "      \"framing_status\": \"" << status << "\",\n"
           << "      \"visible_percent\": " << vis_pct << ",\n"
           << "      \"gap_to_floor\": " << gap_floor << ",\n"
           << "      \"watertight\": " << (obj.topo.is_watertight ? "true" : "false") << ",\n"
           << "      \"material\": {\"texture\": \"" << esc_json_ai(obj.mesh.mat.texture) << "\", \"roughness\": " << obj.mesh.mat.roughness << ", \"metallic\": " << obj.mesh.mat.metallic << ", \"transmission\": " << obj.mesh.mat.transmission << ", \"opacity\": " << obj.mesh.mat.opacity << "}\n"
           << "    }";
    }
    ss << "\n  ],\n  \"overlapping_pairs\": [";
    bool first_overlap = true;
    for (size_t i = 0; i < sc.objects.size(); ++i) {
        for (size_t j = i + 1; j < sc.objects.size(); ++j) {
            if (aabb_overlap_ai(sc.objects[i].world_bounds, sc.objects[j].world_bounds)) {
                if (!first_overlap) ss << ",";
                ss << "[\"" << esc_json_ai(sc.objects[i].name) << "\", \"" << esc_json_ai(sc.objects[j].name) << "\"]";
                first_overlap = false;
            }
        }
    }
    ss << "]\n}\n";
    return ss.str();
}

inline std::string raycast_screen_json(const Scene& sc, const Camera& cam, int w, int h, float nx, float ny) {
    (void)w;
    (void)h;
    float u = std::clamp(nx, 0.0f, 1.0f);
    float v = std::clamp(1.0f - ny, 0.0f, 1.0f);
    Ray r = cam.get_ray(u, v);

    float closest_t = 1e20f;
    int hit_oid = -1;
    Vec3 hit_pt{0, 0, 0};
    Vec3 hit_n{0, 1, 0};

    for (size_t i = 0; i < sc.objects.size(); ++i) {
        const auto& obj = sc.objects[i];
        if (!obj.cur_visible) continue;
        HitRecord rec;
        Vec3 lo = obj.inv_world_mat.transform_point(r.origin);
        Vec3 ld_raw = obj.inv_world_mat.transform_vector(r.dir);
        float ld_len = length(ld_raw);
        if (ld_len < 1e-8f) continue;
        Ray lr(lo, ld_raw / ld_len);
        if (obj.blas.trace_ray(lr, closest_t * ld_len, rec)) {
            float wt = rec.t / ld_len;
            if (wt > 1e-4f && wt < closest_t) {
                closest_t = wt;
                hit_oid = static_cast<int>(i);
                hit_pt = r.origin + r.dir * wt;
                hit_n = obj.inv_world_mat.transform_normal_from_inv(rec.normal);
            }
        }
    }

    std::ostringstream ss;
    ss << std::fixed << std::setprecision(4);
    if (hit_oid >= 0) {
        const auto& obj = sc.objects[hit_oid];
        std::string mat_name = (obj.mesh.mat.texture.empty() || obj.mesh.mat.texture == "none") ? obj.mesh.mat.name : obj.mesh.mat.texture;
        ss << "{\n  \"success\": true,\n  \"hit\": true,\n"
           << "  \"object_name\": \"" << esc_json_ai(obj.name) << "\",\n"
           << "  \"material_name\": \"" << esc_json_ai(mat_name) << "\",\n"
           << "  \"distance\": " << closest_t << ",\n"
           << "  \"world_point\": [" << hit_pt.x << "," << hit_pt.y << "," << hit_pt.z << "],\n"
           << "  \"normal\": [" << hit_n.x << "," << hit_n.y << "," << hit_n.z << "]\n}\n";
    } else {
        ss << "{\n  \"success\": true,\n  \"hit\": false\n}\n";
    }
    return ss.str();
}

inline void draw_bbox_outline_ai(std::vector<uint8_t>& rgb, int w, int h, int x0, int y0, int x1, int y1,
                                 uint8_t r, uint8_t g, uint8_t b, int thick = 2) {
    auto set_px = [&](int x, int y) {
        if (x < 0 || y < 0 || x >= w || y >= h) return;
        size_t i = (static_cast<size_t>(y) * w + x) * 3;
        rgb[i + 0] = r; rgb[i + 1] = g; rgb[i + 2] = b;
    };
    for (int t = 0; t < thick; ++t) {
        for (int x = x0; x <= x1; ++x) { set_px(x, y0 + t); set_px(x, y1 - t); }
        for (int y = y0; y <= y1; ++y) { set_px(x0 + t, y); set_px(x1 - t, y); }
    }
}

inline void draw_crosshair_ai(std::vector<uint8_t>& rgb, int w, int h, int cx, int cy,
                              uint8_t r, uint8_t g, uint8_t b, int arm = 7) {
    auto set_px = [&](int x, int y) {
        if (x < 0 || y < 0 || x >= w || y >= h) return;
        size_t i = (static_cast<size_t>(y) * w + x) * 3;
        rgb[i + 0] = r; rgb[i + 1] = g; rgb[i + 2] = b;
    };
    for (int d = -arm; d <= arm; ++d) {
        set_px(cx + d, cy);
        set_px(cx, cy + d);
    }
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) set_px(cx + dx, cy + dy);
    }
}

inline void render_annotated_overlay(std::vector<uint8_t>& rgb, int w, int h, const Scene& sc, const Camera& cam,
                                     const std::string& focus_only_name = "") {
    Frustum frustum = cam.get_frustum(0.05f, 5000.0f);
    for (size_t i = 0; i < sc.objects.size(); ++i) {
        const auto& obj = sc.objects[i];
        if (!obj.cur_visible) continue;
        if (!focus_only_name.empty() && obj.name != focus_only_name) continue;
        if (!frustum.intersects_aabb(obj.world_bounds)) continue;
        AABB wb = obj.world_bounds;
        Vec3 sz = wb.extent();
        float x0 = 1.0f, y0 = 1.0f, x1 = 0.0f, y1 = 0.0f;
        int visible_pts = 0;
        Vec3 pts[8] = {
            {wb.bmin.x, wb.bmin.y, wb.bmin.z}, {wb.bmax.x, wb.bmin.y, wb.bmin.z},
            {wb.bmin.x, wb.bmax.y, wb.bmin.z}, {wb.bmax.x, wb.bmax.y, wb.bmin.z},
            {wb.bmin.x, wb.bmin.y, wb.bmax.z}, {wb.bmax.x, wb.bmin.y, wb.bmax.z},
            {wb.bmin.x, wb.bmax.y, wb.bmax.z}, {wb.bmax.x, wb.bmax.y, wb.bmax.z}
        };
        for (const auto& pt : pts) {
            float u = 0, v = 0, d = 0;
            if (cam.project_world_to_uv(pt, u, v, d) && d > 0.05f) {
                visible_pts++;
                x0 = std::min(x0, u);
                x1 = std::max(x1, u);
                y0 = std::min(y0, 1.0f - v);
                y1 = std::max(y1, 1.0f - v);
            }
        }
        if (visible_pts > 0 && x1 >= x0 && y1 >= y0) {
            auto idc = object_id_rgb(static_cast<int>(i));
            int px0 = std::clamp(static_cast<int>(x0 * w), 0, w - 1);
            int py0 = std::clamp(static_cast<int>(y0 * h), 0, h - 1);
            int px1 = std::clamp(static_cast<int>(x1 * w), 0, w - 1);
            int py1 = std::clamp(static_cast<int>(y1 * h), 0, h - 1);
            if (px1 - px0 < 4 || py1 - py0 < 4) continue;

            draw_bbox_outline_ai(rgb, w, h, px0, py0, px1, py1, idc[0], idc[1], idc[2], 2);
            float cu = 0, cv = 0, cd = 0;
            int ccx = (px0 + px1) / 2, ccy = (py0 + py1) / 2;
            if (cam.project_world_to_uv(wb.center(), cu, cv, cd) && cd > 0.05f) {
                ccx = std::clamp(static_cast<int>(cu * w), 0, w - 1);
                ccy = std::clamp(static_cast<int>((1.0f - cv) * h), 0, h - 1);
            }
            draw_crosshair_ai(rgb, w, h, ccx, ccy, 255, 255, 255, 5);

            char dim_buf[128];
            if (w >= 480) {
                std::snprintf(dim_buf, sizeof(dim_buf), "%s %.0fX%.0fX%.0f", obj.name.c_str(), sz.x, sz.y, sz.z);
            } else {
                std::snprintf(dim_buf, sizeof(dim_buf), "%s", obj.name.c_str());
            }
            int lbl_w = static_cast<int>(std::strlen(dim_buf)) * 6 + 8;
            int ly = (py0 >= 18) ? (py0 - 15) : std::min(h - 15, py0 + 4);
            int lx = std::clamp(px0, 2, std::max(2, w - lbl_w - 2));
            draw_rect_blend(rgb, w, h, lx, ly, lbl_w, 13, 12, 16, 24, 0.84f);
            draw_text_rgb(rgb, w, h, lx + 4, ly + 3, dim_buf, 1, 245, 250, 255);
        }
    }
}

} // namespace axm

#endif
