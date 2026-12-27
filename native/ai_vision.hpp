#ifndef AXM_AI_VISION_HPP
#define AXM_AI_VISION_HPP

#include "scene.hpp"
#include "scene_renderer.hpp"
#include "png_writer.hpp"
#include <sstream>
#include <iomanip>

namespace axm {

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
        if (!in_frust) {
            // skip object if outside frustum
            continue;
        }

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
        if (visible_pts > 0) {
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
           << "      \"name\": \"" << obj.name << "\",\n"
           << "      \"tri_count\": " << obj.mesh.tris.size() << ",\n"
           << "      \"min\": [" << wb.bmin.x << "," << wb.bmin.y << "," << wb.bmin.z << "],\n"
           << "      \"max\": [" << wb.bmax.x << "," << wb.bmax.y << "," << wb.bmax.z << "],\n"
           << "      \"center\": [" << ctr.x << "," << ctr.y << "," << ctr.z << "],\n"
           << "      \"size\": [" << sz.x << "," << sz.y << "," << sz.z << "],\n"
           << "      \"screen_rect\": [" << x0 << "," << y0 << "," << x1 << "," << y1 << "],\n"
           << "      \"framing_status\": \"" << status << "\",\n"
           << "      \"visible_percent\": " << vis_pct << ",\n"
           << "      \"gap_to_floor\": " << gap_floor << ",\n"
           << "      \"watertight\": " << (obj.topo.is_watertight ? "true" : "false") << "\n"
           << "    }";
    }
    ss << "\n  ]\n}\n";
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
        HitRecord rec;
        if (obj.blas.trace_ray(r, closest_t, rec)) {
            closest_t = rec.t;
            hit_oid = static_cast<int>(i);
            hit_pt = r.origin + r.dir * rec.t;
            hit_n = rec.normal;
        }
    }

    std::ostringstream ss;
    ss << std::fixed << std::setprecision(4);
    if (hit_oid >= 0) {
        const auto& obj = sc.objects[hit_oid];
        ss << "{\n  \"hit\": true,\n"
           << "  \"object_name\": \"" << obj.name << "\",\n"
           << "  \"distance\": " << closest_t << ",\n"
           << "  \"world_point\": [" << hit_pt.x << "," << hit_pt.y << "," << hit_pt.z << "],\n"
           << "  \"normal\": [" << hit_n.x << "," << hit_n.y << "," << hit_n.z << "]\n}\n";
    } else {
        ss << "{\n  \"hit\": false\n}\n";
    }
    return ss.str();
}

inline void render_annotated_overlay(std::vector<uint8_t>& rgb, int w, int h, const Scene& sc, const Camera& cam) {
    Frustum frustum = cam.get_frustum(0.05f, 5000.0f);
    for (const auto& obj : sc.objects) {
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
            int px0 = std::clamp(static_cast<int>(x0 * w), 0, w - 1);
            int py0 = std::clamp(static_cast<int>(y0 * h), 0, h - 1);
            int px1 = std::clamp(static_cast<int>(x1 * w), 0, w - 1);
            int py1 = std::clamp(static_cast<int>(y1 * h), 0, h - 1);
            draw_rect_blend(rgb, w, h, px0, py0, std::max(2, px1 - px0), std::max(2, py1 - py0), 0, 245, 255, 0.8f);
            std::string label = obj.name + " [" + std::to_string(static_cast<int>(sz.x)) + "x" + std::to_string(static_cast<int>(sz.y)) + "x" + std::to_string(static_cast<int>(sz.z)) + "]";
            draw_text_rgb(rgb, w, h, px0 + 4, std::max(4, py0 - 18), label.c_str(), 1, 255, 255, 255);
        }
    }
}

} // namespace axm

#endif
