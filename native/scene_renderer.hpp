#ifndef AXM_SCENE_RENDERER_HPP
#define AXM_SCENE_RENDERER_HPP

#include "scene.hpp"
#include "pathtracer.hpp"
#include "compositor.hpp"
#include "gpu_backend.hpp"
#include <vector>
#include <string>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <limits>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <chrono>
#include <csignal>

namespace axm {

struct RenderStats {
    int visible_draw_items = 0;
    int culled_draw_items = 0;
    int lod0_used = 0;
    int lod1_used = 0;
    int lod2_used = 0;
};

struct TemporalHistory {
    bool valid = false;
    int width = 0;
    int height = 0;
    Camera prev_cam;
    std::vector<Mat4> prev_world_mats;
    std::vector<Vec3> prev_hdr;
    std::vector<float> prev_depth;
    std::vector<Vec3> prev_normal;

    void reset() {
        valid = false;
        width = 0;
        height = 0;
        prev_world_mats.clear();
        prev_hdr.clear();
        prev_depth.clear();
        prev_normal.clear();
    }
};

// Lock-free per-shutter-slice snapshot for OpenMP-safe motion blur, instancing & fluid rendering
struct SceneSlice {
    Camera cam;
    std::vector<Mat4> world_mats;
    std::vector<Mat4> inv_world_mats;
    std::vector<AABB> world_bounds;
    std::vector<uint8_t> cur_visible;
    std::vector<float> cur_emission;
    std::vector<SceneInstance> instances;
    std::vector<TLASNode> tlas_nodes;
    std::vector<TLASRef> tlas_order;
    std::vector<SimulatedParticle> particles;
    FluidFrame cur_fluid;
};

inline Camera make_scene_camera(const Scene& sc, float t_sec, float aspect,
                                float override_aperture = -1.0f, float override_focus = -1.0f) {
    Vec3 eye = sc.camera.anim.eye.evaluate(t_sec, sc.camera.eye);
    Vec3 tgt = sc.camera.anim.target.evaluate(t_sec, sc.camera.target);
    float fov = sc.camera.anim.fov.evaluate(t_sec, sc.camera.fov_deg);
    std::string active_track = sc.camera.track_to;
    // v9.0 Multi-Camera Timeline Switcher
    for (const auto& cut : sc.camera.cuts) {
        if (t_sec + 1e-4f >= cut.t_sec) {
            eye = cut.eye;
            tgt = cut.target;
            fov = cut.fov_deg;
            active_track = cut.track_to;
        }
    }
    if (!active_track.empty()) {
        auto it = sc.name_to_idx.find(active_track);
        if (it != sc.name_to_idx.end() && it->second >= 0 && it->second < static_cast<int>(sc.objects.size())) {
            tgt = sc.objects[it->second].world_bounds.center();
        }
    }
    float ap = (override_aperture >= 0.0f) ? override_aperture : sc.camera.aperture;
    float fd = (override_focus > 0.0f) ? override_focus : sc.camera.focus_distance;
    Camera cam;
    cam.look_at(eye, tgt, sc.camera.up, fov, aspect, ap, fd);
    return cam;
}

inline SceneSlice capture_scene_slice(const Scene& sc, const Camera& cam) {
    SceneSlice s;
    s.cam = cam;
    size_t n = sc.objects.size();
    s.world_mats.resize(n);
    s.inv_world_mats.resize(n);
    s.world_bounds.resize(n);
    s.cur_visible.resize(n);
    s.cur_emission.resize(n);
    for (size_t i = 0; i < n; ++i) {
        const auto& o = sc.objects[i];
        s.world_mats[i] = o.world_mat;
        s.inv_world_mats[i] = o.inv_world_mat;
        s.world_bounds[i] = o.world_bounds;
        s.cur_visible[i] = o.cur_visible ? 1 : 0;
        s.cur_emission[i] = o.cur_emission_strength;
    }
    s.instances = sc.instances;
    s.tlas_nodes = sc.tlas_nodes;
    s.tlas_order = sc.tlas_order;
    s.particles = sc.cur_particles;
    s.cur_fluid = sc.cur_fluid;
    return s;
}

inline int pick_distance_lod(const SceneObject& obj, const AABB& wb, const Vec3& cam_origin) {
    if (!obj.has_lods) return 0;
    float diag = std::max(1.0f, length(wb.extent()));
    float dist = length(wb.center() - cam_origin);
    if (dist > diag * 9.5f) return 2;
    if (dist > diag * 4.5f) return 1;
    return 0;
}

inline bool trace_slice_ray(const Scene& sc, const SceneSlice& sl, const Ray& wr, float tmax,
                            SceneHit& best, bool allow_lod = true) {
    best.hit = false;
    best.t = tmax;
    if (sl.tlas_nodes.empty()) return false;

    float root_t = 0.0f;
    if (!sl.tlas_nodes[0].bounds.hit_dist(wr, 1e-4f, best.t, root_t)) return false;

    struct StackItem { int idx; float t_enter; };
    StackItem stack[64];
    int sp = 0;
    stack[sp++] = {0, root_t};

    while (sp > 0) {
        const StackItem entry = stack[--sp];
        if (entry.t_enter >= best.t) continue;
        const TLASNode& node = sl.tlas_nodes[entry.idx];
        if (node.count > 0) {
            for (int i = 0; i < node.count; ++i) {
                TLASRef ref = sl.tlas_order[node.left_or_first + i];
                int oid = ref.is_inst ? sl.instances[ref.index].master_obj_idx : ref.index;
                if (oid < 0 || oid >= static_cast<int>(sc.objects.size())) continue;
                bool vis = ref.is_inst ? sl.instances[ref.index].cur_visible : (sl.cur_visible[oid] != 0);
                if (!vis) continue;

                const AABB& wb = ref.is_inst ? sl.instances[ref.index].world_bounds : sl.world_bounds[oid];
                if (!wb.hit(wr, 1e-4f, best.t)) continue;

                const SceneObject& obj = sc.objects[oid];
                const Mat4& inv_m = ref.is_inst ? sl.instances[ref.index].inv_world_mat : sl.inv_world_mats[oid];
                int lod = allow_lod ? pick_distance_lod(obj, wb, wr.origin) : 0;
                const BVH& blas = obj.get_lod_blas(lod);
                const Mesh& mref = obj.get_lod_mesh(lod);

                Vec3 lo = inv_m.transform_point(wr.origin);
                Vec3 ld_raw = inv_m.transform_vector(wr.dir);
                float ld_len = length(ld_raw);
                if (ld_len < 1e-8f) continue;
                Ray lr(lo, ld_raw / ld_len);
                float local_tmax = best.t * ld_len;

                HitRecord hr;
                if (blas.trace_ray(lr, local_tmax, hr)) {
                    float world_t = hr.t / ld_len;
                    if (world_t > 1e-4f && world_t < best.t) {
                        best.hit = true;
                        best.t = world_t;
                        best.u = hr.u;
                        best.v = hr.v;
                        best.obj_idx = oid;
                        best.tri_idx = hr.tri_idx;
                        best.local_point = hr.point;
                        best.world_point = wr.origin + wr.dir * world_t;
                        best.world_normal = inv_m.transform_normal_from_inv(hr.normal);

                        if (mref.uvs.size() == mref.verts.size() && hr.tri_idx >= 0 &&
                            static_cast<size_t>(hr.tri_idx) < mref.tris.size()) {
                            const auto& tr = mref.tris[hr.tri_idx];
                            float w = 1.0f - hr.u - hr.v;
                            Vec2 u0 = mref.uvs[tr[0]];
                            Vec2 u1 = mref.uvs[tr[1]];
                            Vec2 u2 = mref.uvs[tr[2]];
                            best.uv = {w * u0.x + hr.u * u1.x + hr.v * u2.x,
                                       w * u0.y + hr.u * u1.y + hr.v * u2.y};
                        } else {
                            Vec3 wn = best.world_normal;
                            if (std::fabs(wn.y) >= std::fabs(wn.x) && std::fabs(wn.y) >= std::fabs(wn.z)) {
                                best.uv = {hr.point.x * 0.1f, hr.point.z * 0.1f};
                            } else if (std::fabs(wn.x) >= std::fabs(wn.z)) {
                                best.uv = {hr.point.z * 0.1f, hr.point.y * 0.1f};
                            } else {
                                best.uv = {hr.point.x * 0.1f, hr.point.y * 0.1f};
                            }
                        }
                    }
                }
            }
        } else {
            int left = node.left_or_first;
            int right = left + 1;
            float tl = 0.0f, tr_d = 0.0f;
            bool hl = sl.tlas_nodes[left].bounds.hit_dist(wr, 1e-4f, best.t, tl);
            bool hr_box = sl.tlas_nodes[right].bounds.hit_dist(wr, 1e-4f, best.t, tr_d);
            if (hl && hr_box) {
                if (tl < tr_d) {
                    stack[sp++] = {right, tr_d};
                    stack[sp++] = {left, tl};
                } else {
                    stack[sp++] = {left, tl};
                    stack[sp++] = {right, tr_d};
                }
            } else if (hl) {
                stack[sp++] = {left, tl};
            } else if (hr_box) {
                stack[sp++] = {right, tr_d};
            }
        }
    }
    return best.hit;
}

inline bool trace_slice_shadow(const Scene& sc, const SceneSlice& sl, const Ray& wr, float tmax) {
    if (sl.tlas_nodes.empty()) return false;
    if (!sl.tlas_nodes[0].bounds.hit(wr, 1e-4f, tmax)) return false;
    int stack[64];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const TLASNode& node = sl.tlas_nodes[stack[--sp]];
        if (node.count > 0) {
            for (int i = 0; i < node.count; ++i) {
                TLASRef ref = sl.tlas_order[node.left_or_first + i];
                int oid = ref.is_inst ? sl.instances[ref.index].master_obj_idx : ref.index;
                if (oid < 0 || oid >= static_cast<int>(sc.objects.size())) continue;
                bool vis = ref.is_inst ? sl.instances[ref.index].cur_visible : (sl.cur_visible[oid] != 0);
                if (!vis) continue;
                const AABB& wb = ref.is_inst ? sl.instances[ref.index].world_bounds : sl.world_bounds[oid];
                if (!wb.hit(wr, 1e-4f, tmax)) continue;
                const SceneObject& obj = sc.objects[oid];
                if (obj.mesh.mat.transmission > 0.7f) continue;
                const Mat4& inv_m = ref.is_inst ? sl.instances[ref.index].inv_world_mat : sl.inv_world_mats[oid];
                Vec3 lo = inv_m.transform_point(wr.origin);
                Vec3 ld_raw = inv_m.transform_vector(wr.dir);
                float ld_len = length(ld_raw);
                if (ld_len < 1e-8f) continue;
                Ray lr(lo, ld_raw / ld_len);
                if (obj.blas.trace_shadow(lr, tmax * ld_len)) return true;
            }
        } else {
            int left = node.left_or_first;
            int right = left + 1;
            if (sl.tlas_nodes[right].bounds.hit(wr, 1e-4f, tmax)) stack[sp++] = right;
            if (sl.tlas_nodes[left].bounds.hit(wr, 1e-4f, tmax)) stack[sp++] = left;
        }
    }
    return false;
}

inline Vec3 evaluate_scene_env(const Scene& sc, const Vec3& dir) {
    bool has_hdri = false;
    Vec3 hdri_tint(1, 1, 1);
    float hdri_int = 1.0f;
    for (const auto& l : sc.lights) {
        if (l.type == LightType::StudioHDRI) {
            has_hdri = true;
            hdri_tint = l.color;
            hdri_int = l.intensity;
            break;
        }
    }
    if (!sc.hdri_env_map.empty()) {
        if (const TextureImage* env = sc.tex_cache.find(sc.hdri_env_map, false)) {
            return env->sample_equirect(dir) * hdri_tint * hdri_int;
        }
    }
    if (sc.sky_mode == SkyMode::Sun) {
        return sample_physical_sky(dir, sc.sun_dir, sc.turbidity, false) * hdri_tint * (has_hdri ? hdri_int : 0.85f);
    }
    if (sc.sky_mode == SkyMode::Night) {
        return sample_physical_sky(dir, sc.sun_dir, sc.turbidity, true) * hdri_tint * (has_hdri ? hdri_int : 0.90f);
    }
    if (sc.lights.empty() || has_hdri) {
        return sample_studio_hdri(dir) * hdri_tint * (has_hdri ? hdri_int : 0.78f);
    }
    float t = std::clamp(dir.y * 0.5f + 0.5f, 0.0f, 1.0f);
    return lerp(Vec3(0.03f, 0.035f, 0.05f), Vec3(0.11f, 0.13f, 0.18f), t);
}

inline Vec3 trace_particles_glow(const SceneSlice& sl, const Ray& r, float tmax) {
    if (sl.particles.empty()) return {0, 0, 0};
    Vec3 glow(0, 0, 0);
    for (const auto& p : sl.particles) {
        if (p.radius <= 1e-4f || p.alpha <= 1e-3f) continue;
        Vec3 oc = p.pos - r.origin;
        float t_proj = dot(oc, r.dir);
        if (t_proj < 0.05f || t_proj > tmax + p.radius) continue;
        Vec3 closest = r.origin + r.dir * t_proj;
        float d2 = length_sq(closest - p.pos);
        float r2 = p.radius * p.radius;
        if (d2 < r2) {
            float falloff = std::pow(1.0f - d2 / r2, 1.35f);
            glow += p.color * (p.emission * p.alpha * falloff * 0.65f);
        }
    }
    return glow;
}

inline void sample_fluid_voxel(const Scene& sc, const SceneSlice& sl, const Vec3& wp,
                               float& out_dens, float& out_temp) {
    out_dens = 0.0f;
    out_temp = 0.0f;
    if (!sc.fluid.enabled || sl.cur_fluid.density.empty()) return;
    const auto& fl = sc.fluid;
    if (wp.x < fl.bounds_min.x || wp.x > fl.bounds_max.x ||
        wp.y < fl.bounds_min.y || wp.y > fl.bounds_max.y ||
        wp.z < fl.bounds_min.z || wp.z > fl.bounds_max.z) return;
    Vec3 ext = fl.bounds_max - fl.bounds_min;
    float fx = std::clamp(((wp.x - fl.bounds_min.x) / std::max(1e-4f, ext.x)) * (fl.nx - 1), 0.0f, static_cast<float>(fl.nx - 1));
    float fy = std::clamp(((wp.y - fl.bounds_min.y) / std::max(1e-4f, ext.y)) * (fl.ny - 1), 0.0f, static_cast<float>(fl.ny - 1));
    float fz = std::clamp(((wp.z - fl.bounds_min.z) / std::max(1e-4f, ext.z)) * (fl.nz - 1), 0.0f, static_cast<float>(fl.nz - 1));
    int x0 = static_cast<int>(fx), y0 = static_cast<int>(fy), z0 = static_cast<int>(fz);
    int x1 = std::min(fl.nx - 1, x0 + 1), y1 = std::min(fl.ny - 1, y0 + 1), z1 = std::min(fl.nz - 1, z0 + 1);
    float tx = fx - x0, ty = fy - y0, tz = fz - z0;
    auto at = [&](int x, int y, int z, const std::vector<uint8_t>& arr) -> float {
        size_t id = (static_cast<size_t>(z) * fl.ny + y) * fl.nx + x;
        return id < arr.size() ? (arr[id] / 255.0f) : 0.0f;
    };
    auto flerp = [](float a, float b, float t) -> float { return a + (b - a) * t; };
    auto tri = [&](const std::vector<uint8_t>& arr) -> float {
        float c00 = flerp(at(x0,y0,z0,arr), at(x1,y0,z0,arr), tx);
        float c10 = flerp(at(x0,y1,z0,arr), at(x1,y1,z0,arr), tx);
        float c01 = flerp(at(x0,y0,z1,arr), at(x1,y0,z1,arr), tx);
        float c11 = flerp(at(x0,y1,z1,arr), at(x1,y1,z1,arr), tx);
        return flerp(flerp(c00, c10, ty), flerp(c01, c11, ty), tz);
    };
    out_dens = tri(sl.cur_fluid.density) * fl.density_scale;
    out_temp = tri(sl.cur_fluid.temp);
}

inline Vec3 eval_direct_lights(const Scene& sc, const SceneSlice& sl, const Vec3& p, const Vec3& n, const Vec3& v,
                               const Vec3& albedo, float metallic, float rough, float clearcoat,
                               float subsurface, const Vec3& sss_color, bool is_floor, Rng& rng) {
    Vec3 total(0, 0, 0);
    float alpha = rough * rough;
    Vec3 f0 = lerp(Vec3(0.04f, 0.04f, 0.04f), albedo, metallic);

    auto shade_light = [&](const Vec3& ldir, float max_dist, const Vec3& rad) {
        float raw_ndl = dot(n, ldir);
        float ndl = std::max(0.0f, raw_ndl);

        if (!is_floor && subsurface > 0.01f) {
            float wrap = subsurface * 0.65f;
            float wrap_ndl = std::clamp((raw_ndl + wrap) / (1.0f + wrap), 0.0f, 1.0f);
            float backlit = std::pow(std::clamp(dot(v, -ldir), 0.0f, 1.0f), 3.0f);
            bool occ_sss = (ndl > 0.0f) && trace_slice_shadow(sc, sl, Ray(p + n * 4e-3f, ldir), max_dist);
            if (!occ_sss) {
                total += sss_color * rad * (wrap_ndl * subsurface * 0.55f / static_cast<float>(PI));
            }
            total += sss_color * rad * (backlit * subsurface * 0.45f);
        }

        if (ndl <= 0.0f) return;
        if (trace_slice_shadow(sc, sl, Ray(p + n * 4e-3f, ldir), max_dist)) return;
        if (is_floor) {
            total += albedo * rad * (ndl / static_cast<float>(PI));
        } else {
            Vec3 h = normalize(v + ldir);
            float ndv = std::max(1e-4f, dot(n, v));
            float ndh = std::max(0.0f, dot(n, h));
            float hdv = std::max(0.0f, dot(h, v));
            float D = ggx_d(ndh, alpha);
            float k = ((rough + 1.0f) * (rough + 1.0f)) * 0.125f;
            float G = smith_g1(ndv, k) * smith_g1(ndl, k);
            Vec3 F = fresnel_schlick(hdv, f0);
            Vec3 spec = F * (D * G / std::max(1e-4f, 4.0f * ndv * ndl));
            if (clearcoat > 0.01f) {
                float Dc = ggx_d(ndh, 0.06f * 0.06f);
                Vec3 Fc = fresnel_schlick(hdv, Vec3(0.04f, 0.04f, 0.04f)) * clearcoat;
                spec += Fc * (Dc * 0.25f);
            }
            Vec3 diff = (Vec3(1, 1, 1) - F) * (1.0f - metallic) * (1.0f - subsurface * 0.35f) * (albedo / static_cast<float>(PI));
            total += (diff + spec) * rad * ndl;
        }
    };

    if (sc.lights.empty()) {
        Vec3 key_dir = normalize(Vec3(0.58f, 0.65f, 0.48f) + Vec3(rng.next_f32() - 0.5f, rng.next_f32() - 0.5f, rng.next_f32() - 0.5f) * 0.14f);
        shade_light(key_dir, 1e20f, Vec3(1.0f, 0.94f, 0.85f) * 3.0f);
        return total;
    }

    for (const auto& l : sc.lights) {
        if (l.type == LightType::StudioHDRI) continue;
        if (l.type == LightType::Sun) {
            Vec3 jitter = Vec3(rng.next_f32() - 0.5f, rng.next_f32() - 0.5f, rng.next_f32() - 0.5f) * (l.radius * 0.015f);
            Vec3 ldir = normalize(-l.direction + jitter);
            shade_light(ldir, 1e20f, l.color * l.intensity);
        } else if (l.type == LightType::Point) {
            Vec3 lp = l.position + Vec3(rng.next_f32() - 0.5f, rng.next_f32() - 0.5f, rng.next_f32() - 0.5f) * (l.radius * 0.2f);
            Vec3 to_l = lp - p;
            float dist = length(to_l);
            if (dist < 1e-3f) continue;
            float atten = 1.0f / std::max(1.0f, dist * dist * 0.0025f);
            shade_light(to_l / dist, dist - 2e-2f, l.color * (l.intensity * atten));
        } else if (l.type == LightType::Spot) {
            Vec3 to_l = l.position - p;
            float dist = length(to_l);
            if (dist < 1e-3f) continue;
            Vec3 ldir = to_l / dist;
            float cos_ang = dot(-ldir, l.direction);
            float cos_cut = std::cos(l.spot_angle_deg * static_cast<float>(PI / 180.0));
            if (cos_ang <= cos_cut) continue;
            float cone = std::clamp((cos_ang - cos_cut) / std::max(1e-4f, 1.0f - cos_cut), 0.0f, 1.0f);
            float atten = (cone * cone) / std::max(1.0f, dist * dist * 0.0022f);
            shade_light(ldir, dist - 2e-2f, l.color * (l.intensity * atten));
        } else if (l.type == LightType::AreaRect) {
            Vec3 b1, b2;
            build_onb(l.direction, b1, b2);
            float sx = (rng.next_f32() - 0.5f) * l.width;
            float sy = (rng.next_f32() - 0.5f) * l.height;
            Vec3 lp = l.position + b1 * sx + b2 * sy;
            Vec3 to_l = lp - p;
            float dist = length(to_l);
            if (dist < 1e-3f) continue;
            Vec3 ldir = to_l / dist;
            float atten = 1.0f / std::max(1.0f, dist * dist * 0.0018f);
            shade_light(ldir, dist - 2e-2f, l.color * (l.intensity * atten));
        }
    }
    return total;
}

// Single-scattering Volumetric + 3D Smoke/Fire Fluid Grid Ray March
inline void accumulate_volumetric_fog(const Scene& sc, const SceneSlice& sl, const Ray& r, float max_t, Rng& rng,
                                      Vec3& out_inscatter, float& out_transmittance, bool with_shadows = true) {
    out_inscatter = {0, 0, 0};
    out_transmittance = 1.0f;
    bool has_fog = sc.fog.enabled && sc.fog.density > 1e-6f;
    bool has_fluid = sc.fluid.enabled && !sl.cur_fluid.density.empty();
    if (!has_fog && !has_fluid) return;

    float march_dist = std::min(max_t, 160.0f);
    if (!has_fluid && (sc.fog.volumetric_steps <= 0 || sc.lights.empty())) {
        out_transmittance = std::exp(-march_dist * sc.fog.density);
        out_inscatter = sc.fog.color * (1.0f - out_transmittance);
        return;
    }

    int steps = has_fluid ? std::max(20, sc.fog.volumetric_steps) : std::clamp(sc.fog.volumetric_steps, 4, 24);
    float dt = march_dist / static_cast<float>(steps);
    float trans = 1.0f;
    Vec3 accum(0, 0, 0);

    for (int s = 0; s < steps; ++s) {
        float jitter_s = has_fluid ? (0.35f + 0.30f * rng.next_f32()) : rng.next_f32();
        float dist = (static_cast<float>(s) + jitter_s) * dt;
        Vec3 wp = r.origin + r.dir * dist;
        float h_rel = std::max(0.0f, wp.y - sc.floor_y);
        float sigma_fog = has_fog ? sc.fog.density * std::exp(-h_rel * sc.fog.height_falloff) : 0.0f;
        float fl_d = 0.0f, fl_t = 0.0f;
        if (has_fluid) sample_fluid_voxel(sc, sl, wp, fl_d, fl_t);
        float sigma = sigma_fog + fl_d;
        if (sigma <= 1e-6f && fl_t <= 1e-4f) continue;

        float step_t = std::exp(-sigma * dt);

        Vec3 in_light(0, 0, 0);
        if (has_fog || fl_d > 1e-4f) {
            for (const auto& l : sc.lights) {
                if (l.type == LightType::StudioHDRI) continue;
                Vec3 ldir{0, 1, 0};
                float ldist = 1e20f;
                Vec3 lrad{0, 0, 0};
                if (l.type == LightType::Sun) {
                    ldir = normalize(-l.direction);
                    lrad = l.color * l.intensity * 0.65f;
                } else if (l.type == LightType::Point) {
                    Vec3 to_l = l.position - wp;
                    float d = length(to_l);
                    if (d < 1e-3f) continue;
                    ldir = to_l / d;
                    ldist = d;
                    lrad = l.color * (l.intensity / std::max(1.0f, d * d * 0.0025f));
                } else if (l.type == LightType::Spot) {
                    Vec3 to_l = l.position - wp;
                    float d = length(to_l);
                    if (d < 1e-3f) continue;
                    ldir = to_l / d;
                    ldist = d;
                    float cos_ang = dot(-ldir, l.direction);
                    float cos_cut = std::cos(l.spot_angle_deg * static_cast<float>(PI / 180.0));
                    if (cos_ang <= cos_cut) continue;
                    float cone = std::clamp((cos_ang - cos_cut) / std::max(1e-4f, 1.0f - cos_cut), 0.0f, 1.0f);
                    lrad = l.color * (l.intensity * (cone * cone) / std::max(1.0f, d * d * 0.0018f));
                } else if (l.type == LightType::AreaRect) {
                    Vec3 to_l = l.position - wp;
                    float d = length(to_l);
                    if (d < 1e-3f) continue;
                    ldir = to_l / d;
                    ldist = d;
                    lrad = l.color * (l.intensity / std::max(1.0f, d * d * 0.0022f));
                }
                if (!with_shadows || !trace_slice_shadow(sc, sl, Ray(wp, ldir), ldist)) {
                    float phase = hg_phase(dot(r.dir, ldir), sc.fog.anisotropy);
                    in_light += lrad * phase * 4.5f;
                }
            }
        }

        Vec3 step_scatter = (in_light * sc.fog.scatter_albedo + sc.fog.color * 0.45f) * (sigma_fog * dt);
        if (has_fluid) {
            step_scatter += (in_light * 0.45f + sc.fluid.smoke_color * 0.9f) * (fl_d * dt);
            step_scatter += sc.fluid.fire_color * (fl_t * sc.fluid.fire_intensity * 0.22f * dt);
        }
        accum += step_scatter * trans;
        trans *= step_t;
    }

    out_inscatter = accum;
    out_transmittance = trans;
}

struct PrimaryGuide {
    Vec3 normal{0, 1, 0};
    float depth = 500.0f;
    Vec3 albedo{0.1f, 0.1f, 0.1f};
    int obj_idx = -1;
    Vec3 world_pos{0, 0, 0};
    Vec3 local_pos{0, 0, 0};
};

// Trace remaining bounces starting from an already-located mesh intersection (used by PathTrace AND Hybrid)
inline Vec3 shade_scene_surface_path(const Ray& primary_ray, const SceneHit& first_hit,
                                     const Scene& sc, const SceneSlice& sl, int max_bounces, Rng& rng,
                                     bool secondary_ray_for_all = true) {
    Vec3 throughput(1, 1, 1);
    Vec3 radiance(0, 0, 0);
    Ray r = primary_ray;
    SceneHit hit = first_hit;

    for (int bounce = 0; bounce < max_bounces; ++bounce) {
        if (bounce > 0) {
            bool hit_mesh = trace_slice_ray(sc, sl, r, 1e20f, hit);
            float floor_t = 1e20f;
            bool hit_floor = false;
            if (sc.show_floor && std::fabs(r.dir.y) > 1e-6f) {
                float t = (sc.floor_y - r.origin.y) / r.dir.y;
                if (t > 1e-3f && t < 600.0f && t < (hit_mesh ? hit.t : 1e20f)) {
                    floor_t = t;
                    hit_floor = true;
                }
            }
            if (!hit_mesh && !hit_floor) {
                radiance += throughput * evaluate_scene_env(sc, r.dir);
                break;
            }
            if (hit_floor) {
                Vec3 p = r.origin + r.dir * floor_t;
                Vec3 n(0, 1, 0);
                Vec3 ext = sc.scene_bounds.extent();
                float grid_step = std::max(4.0f, std::round(std::max(ext.x, ext.z) / 8.0f));
                float gx = std::fabs(std::fmod(std::fabs(p.x) + grid_step * 0.5f, grid_step) - grid_step * 0.5f);
                float gz = std::fabs(std::fmod(std::fabs(p.z) + grid_step * 0.5f, grid_step) - grid_step * 0.5f);
                float dist_fade = std::exp(-length(Vec3(p.x, 0, p.z)) / std::max(25.0f, grid_step * 18.0f));
                bool on_line = sc.show_grid && (gx < grid_step * 0.02f || gz < grid_step * 0.02f);
                Vec3 floor_alb = on_line ? (sc.floor_color * 1.65f + Vec3(0.05f, 0.06f, 0.08f)) : sc.floor_color;
                floor_alb = lerp(sc.floor_color * 0.55f, floor_alb, dist_fade);
                Vec3 direct = eval_direct_lights(sc, sl, p, n, -r.dir, floor_alb, 0.0f, 0.65f, 0.0f, 0.0f, {0, 0, 0}, true, rng);
                radiance += throughput * direct;
                throughput *= floor_alb * 0.85f;
                r = Ray(p + n * 2e-3f, sample_cosine_hemisphere(n, rng));
                continue;
            }
        }

        const SceneObject& obj = sc.objects[hit.obj_idx];
        const Material& mat = obj.mesh.mat;
        EvaluatedSurface surf = evaluate_material_texture(&sc.tex_cache, mat, hit.local_point, hit.uv, hit.world_normal);

        Vec3 p = hit.world_point;
        Vec3 n = surf.normal;
        bool front_face = dot(r.dir, n) < 0.0f;
        if (!front_face) n = -n;
        Vec3 v = -r.dir;

        if (sl.cur_emission[hit.obj_idx] > 0.0f) {
            radiance += throughput * mat.emission * sl.cur_emission[hit.obj_idx];
        }

        if (mat.transmission > 0.05f && rng.next_f32() < mat.transmission) {
            float ior = std::max(1.01f, mat.ior);
            float eta = front_face ? (1.0f / ior) : ior;
            float cos_i = std::min(1.0f, dot(v, n));
            float sin_t2 = eta * eta * (1.0f - cos_i * cos_i);
            float r0 = (1.0f - ior) / (1.0f + ior); r0 *= r0;
            float schlick = r0 + (1.0f - r0) * std::pow(1.0f - cos_i, 5.0f);
            Vec3 next_dir;
            Vec3 offset_n = n;
            if (sin_t2 > 1.0f || rng.next_f32() < schlick) {
                next_dir = reflect(-v, n);
            } else {
                float cos_t = std::sqrt(1.0f - sin_t2);
                next_dir = normalize((-v) * eta + n * (eta * cos_i - cos_t));
                offset_n = -n;
            }
            throughput *= lerp(Vec3(1, 1, 1), surf.albedo, front_face ? 0.15f : 0.35f);
            r = Ray(p + offset_n * 4e-3f, next_dir);
            continue;
        }

        float rough = std::clamp(surf.roughness, 0.04f, 1.0f);
        float alpha = rough * rough;
        Vec3 f0 = lerp(Vec3(0.04f, 0.04f, 0.04f), surf.albedo, mat.metallic);
        Vec3 F_view = fresnel_schlick(std::max(0.0f, dot(n, v)), f0);

        Vec3 direct = eval_direct_lights(sc, sl, p, n, v, surf.albedo, mat.metallic, rough, mat.clearcoat,
                                         mat.subsurface, mat.subsurface_color, false, rng);
        radiance += throughput * direct;

        // In selective Hybrid mode, rough non-metals skip secondary BVH rays and use fast Studio IBL!
        if (!secondary_ray_for_all && bounce == 0 && mat.metallic <= 0.15f && rough >= 0.48f && mat.transmission <= 0.05f) {
            Vec3 env_diff = evaluate_scene_env(sc, n) * (1.0f - mat.metallic) * surf.albedo * 0.45f;
            Vec3 refl_dir = reflect(-v, n);
            Vec3 env_spec = evaluate_scene_env(sc, refl_dir) * F_view * (1.0f - rough * 0.65f);
            radiance += throughput * (env_diff + env_spec);
            break;
        }

        float spec_prob = std::clamp(0.5f * mat.metallic + 0.35f * (1.0f - rough) + 0.15f * F_view.x, 0.1f, 0.92f);
        if (rng.next_f32() < spec_prob) {
            Vec3 h = sample_ggx_vndf(n, v, alpha, rng);
            Vec3 next_dir = reflect(-v, h);
            float ndl_b = dot(next_dir, n);
            if (ndl_b <= 0.0f) break;
            float k = ((rough + 1.0f) * (rough + 1.0f)) * 0.125f;
            float g2_ratio = smith_g1(ndl_b, k);
            Vec3 F = fresnel_schlick(std::max(0.0f, dot(h, v)), f0);
            throughput *= F * (g2_ratio / spec_prob);
            r = Ray(p + n * 4e-3f, next_dir);
        } else {
            Vec3 alb_indirect = (mat.subsurface > 0.05f) ? lerp(surf.albedo, mat.subsurface_color, mat.subsurface * 0.45f) : surf.albedo;
            Vec3 diff_w = (Vec3(1, 1, 1) - F_view) * (1.0f - mat.metallic) * alb_indirect;
            throughput *= diff_w / std::max(0.08f, 1.0f - spec_prob);
            r = Ray(p + n * 4e-3f, sample_cosine_hemisphere(n, rng));
        }

        if (bounce >= 2) {
            float p_surv = std::clamp(std::max({throughput.x, throughput.y, throughput.z}), 0.05f, 0.95f);
            if (rng.next_f32() > p_surv) break;
            throughput *= (1.0f / p_surv);
        }
    }
    return radiance;
}

inline Vec3 trace_scene_path(Ray r, const Scene& sc, const SceneSlice& sl, int max_bounces, Rng& rng, PrimaryGuide* out_guide) {
    Vec3 throughput(1, 1, 1);
    Vec3 radiance(0, 0, 0);

    SceneHit hit;
    bool hit_mesh = trace_slice_ray(sc, sl, r, 1e20f, hit);

    float floor_t = 1e20f;
    bool hit_floor = false;
    if (sc.show_floor && std::fabs(r.dir.y) > 1e-6f) {
        float t = (sc.floor_y - r.origin.y) / r.dir.y;
        if (t > 1e-3f && t < 600.0f && t < (hit_mesh ? hit.t : 1e20f)) {
            floor_t = t;
            hit_floor = true;
        }
    }

    float closest_t = hit_floor ? floor_t : (hit_mesh ? hit.t : 160.0f);

    Vec3 p_glow = trace_particles_glow(sl, r, closest_t);
    if (length_sq(p_glow) > 1e-6f) radiance += p_glow;

    if (sc.fog.enabled || (sc.fluid.enabled && !sl.cur_fluid.density.empty())) {
        Vec3 vol_inscatter;
        float vol_trans = 1.0f;
        accumulate_volumetric_fog(sc, sl, r, closest_t, rng, vol_inscatter, vol_trans, true);
        radiance += vol_inscatter;
        throughput *= vol_trans;
    }

    if (!hit_mesh && !hit_floor) {
        Vec3 env = evaluate_scene_env(sc, r.dir);
        if (out_guide) {
            out_guide->depth = 500.0f;
            out_guide->normal = -r.dir;
            out_guide->albedo = clamp01(env);
        }
        return radiance + throughput * env;
    }

    if (hit_floor) {
        Vec3 p = r.origin + r.dir * floor_t;
        Vec3 n(0, 1, 0);
        Vec3 ext = sc.scene_bounds.extent();
        float grid_step = std::max(4.0f, std::round(std::max(ext.x, ext.z) / 8.0f));
        float gx = std::fabs(std::fmod(std::fabs(p.x) + grid_step * 0.5f, grid_step) - grid_step * 0.5f);
        float gz = std::fabs(std::fmod(std::fabs(p.z) + grid_step * 0.5f, grid_step) - grid_step * 0.5f);
        float dist_fade = std::exp(-length(Vec3(p.x, 0, p.z)) / std::max(25.0f, grid_step * 18.0f));
        bool on_line = sc.show_grid && (gx < grid_step * 0.02f || gz < grid_step * 0.02f);
        Vec3 floor_alb = on_line ? (sc.floor_color * 1.65f + Vec3(0.05f, 0.06f, 0.08f)) : sc.floor_color;
        floor_alb = lerp(sc.floor_color * 0.55f, floor_alb, dist_fade);

        if (out_guide) {
            out_guide->depth = floor_t;
            out_guide->normal = n;
            out_guide->albedo = floor_alb;
            out_guide->obj_idx = -2;
            out_guide->world_pos = p;
            out_guide->local_pos = p;
        }
        Vec3 direct = eval_direct_lights(sc, sl, p, n, -r.dir, floor_alb, 0.0f, 0.65f, 0.0f, 0.0f, {0, 0, 0}, true, rng);
        radiance += throughput * direct;
        if (max_bounces > 1) {
            Vec3 bounce_dir = sample_cosine_hemisphere(n, rng);
            SceneHit bh;
            bool bhm = trace_slice_ray(sc, sl, Ray(p + n * 2e-3f, bounce_dir), 1e20f, bh);
            if (!bhm) {
                radiance += throughput * floor_alb * 0.85f * evaluate_scene_env(sc, bounce_dir);
            } else {
                radiance += throughput * floor_alb * 0.85f *
                            shade_scene_surface_path(Ray(p + n * 2e-3f, bounce_dir), bh, sc, sl, std::max(1, max_bounces - 1), rng, true);
            }
        }
        return radiance;
    }

    if (out_guide) {
        const SceneObject& obj = sc.objects[hit.obj_idx];
        EvaluatedSurface surf = evaluate_material_texture(&sc.tex_cache, obj.mesh.mat, hit.local_point, hit.uv, hit.world_normal);
        out_guide->depth = hit.t;
        out_guide->normal = (dot(r.dir, surf.normal) < 0.0f) ? surf.normal : -surf.normal;
        out_guide->albedo = surf.albedo;
        out_guide->obj_idx = hit.obj_idx;
        out_guide->world_pos = hit.world_point;
        out_guide->local_pos = hit.local_point;
    }
    return radiance + throughput * shade_scene_surface_path(r, hit, sc, sl, max_bounces, rng, true);
}

// =====================================================================
// Hyper-Speed Visibility-Buffer Rasterizer + Hybrid Engine (+ Cache + SSAO + SSR)
// =====================================================================
namespace raster_detail {

struct DrawItem {
    int oid = 0;
    int inst_idx = -1; // -1 = master SceneObject
    int lod = 0;
    Mat4 world_mat;
    Mat4 inv_mat;
};

struct ClipVertex {
    Vec3 cam_p;
    Vec3 world_p;
    Vec3 local_p;
    Vec3 world_n;
    Vec2 uv;
};

struct ClippedTriAttrs {
    Vec3 wp[3], lp[3], wn[3];
    Vec2 uv[3];
    float inv_z[3];
};

struct FastTri {
    float sx[3], sy[3], inv_z[3], area;
    int min_x, max_x, min_y, max_y;
    int32_t draw_idx;
    int32_t tri_idx; // >= 0: mesh tri index; < 0: -(clipped_attr_idx + 1)
};

inline bool project_cam_pt(const Camera& cam, int w, int h, const Vec3& cp, float& out_sx, float& out_sy) {
    if (cp.z <= 0.05f) return false;
    float u = 0.5f + (cp.x / (cp.z * cam.tan_x)) * 0.5f;
    float v = 0.5f + (cp.y / (cp.z * cam.tan_y)) * 0.5f;
    out_sx = u * static_cast<float>(w);
    out_sy = (1.0f - v) * static_cast<float>(h);
    return true;
}

inline void emit_clipped_tris(const Camera& cam, int w, int h, int32_t draw_idx,
                              const ClipVertex& a, const ClipVertex& b, const ClipVertex& c,
                              std::vector<FastTri>& out_tris,
                              std::vector<ClippedTriAttrs>& out_clipped) {
    const float znear = 0.06f;
    const ClipVertex* in_v[3] = {&a, &b, &c};
    ClipVertex poly[4];
    int n_out = 0;

    for (int i = 0; i < 3; ++i) {
        const ClipVertex& p0 = *in_v[i];
        const ClipVertex& p1 = *in_v[(i + 1) % 3];
        bool in0 = (p0.cam_p.z >= znear);
        bool in1 = (p1.cam_p.z >= znear);
        auto interp = [&](float t) -> ClipVertex {
            return {
                lerp(p0.cam_p, p1.cam_p, t),
                lerp(p0.world_p, p1.world_p, t),
                lerp(p0.local_p, p1.local_p, t),
                normalize(lerp(p0.world_n, p1.world_n, t)),
                {p0.uv.x + (p1.uv.x - p0.uv.x) * t, p0.uv.y + (p1.uv.y - p0.uv.y) * t}
            };
        };
        if (in0 && in1) {
            poly[n_out++] = p1;
        } else if (in0 && !in1) {
            float t = (znear - p0.cam_p.z) / std::min(-1e-6f, p1.cam_p.z - p0.cam_p.z);
            poly[n_out++] = interp(std::clamp(t, 0.0f, 1.0f));
        } else if (!in0 && in1) {
            float t = (znear - p0.cam_p.z) / std::max(1e-6f, p1.cam_p.z - p0.cam_p.z);
            poly[n_out++] = interp(std::clamp(t, 0.0f, 1.0f));
            poly[n_out++] = p1;
        }
    }

    for (int ti = 1; ti + 1 < n_out; ++ti) {
        const ClipVertex* tv[3] = {&poly[0], &poly[ti], &poly[ti + 1]};
        FastTri st{};
        st.draw_idx = draw_idx;
        bool ok = true;
        float fx0 = 1e9f, fx1 = -1e9f, fy0 = 1e9f, fy1 = -1e9f;
        for (int k = 0; k < 3; ++k) {
            if (!project_cam_pt(cam, w, h, tv[k]->cam_p, st.sx[k], st.sy[k])) { ok = false; break; }
            st.inv_z[k] = 1.0f / std::max(0.05f, tv[k]->cam_p.z);
            fx0 = std::min(fx0, st.sx[k]); fx1 = std::max(fx1, st.sx[k]);
            fy0 = std::min(fy0, st.sy[k]); fy1 = std::max(fy1, st.sy[k]);
        }
        if (!ok) continue;
        st.area = (st.sx[1] - st.sx[0]) * (st.sy[2] - st.sy[0]) - (st.sy[1] - st.sy[0]) * (st.sx[2] - st.sx[0]);
        if (std::fabs(st.area) < 1e-4f) continue;
        if (fx1 < 0.0f || fy1 < 0.0f || fx0 >= w || fy0 >= h) continue;
        st.min_x = std::max(0, static_cast<int>(std::floor(fx0)));
        st.max_x = std::min(w - 1, static_cast<int>(std::ceil(fx1)));
        st.min_y = std::max(0, static_cast<int>(std::floor(fy0)));
        st.max_y = std::min(h - 1, static_cast<int>(std::ceil(fy1)));
        if (st.min_x <= st.max_x && st.min_y <= st.max_y) {
            ClippedTriAttrs ca;
            for (int k = 0; k < 3; ++k) {
                ca.wp[k] = tv[k]->world_p;
                ca.lp[k] = tv[k]->local_p;
                ca.wn[k] = tv[k]->world_n;
                ca.uv[k] = tv[k]->uv;
                ca.inv_z[k] = st.inv_z[k];
            }
            int cidx = static_cast<int>(out_clipped.size());
            out_clipped.push_back(ca);
            st.tri_idx = -(cidx + 1);
            out_tris.push_back(st);
        }
    }
}

struct GBuffer {
    int w = 0, h = 0;
    std::vector<float> z_cam;
    std::vector<int32_t> obj_idx;
    std::vector<int32_t> inst_idx;
    std::vector<Vec3> world_pos;
    std::vector<Vec3> local_pos;
    std::vector<Vec2> uv;

    void release() {
        std::vector<float>().swap(z_cam);
        std::vector<int32_t>().swap(obj_idx);
        std::vector<int32_t>().swap(inst_idx);
        std::vector<Vec3>().swap(world_pos);
        std::vector<Vec3>().swap(local_pos);
        std::vector<Vec2>().swap(uv);
    }
};

struct ShadowMap {
    int res = 512;
    Vec3 origin{0, 0, 0}, right{1, 0, 0}, up{0, 1, 0}, dir{0, -1, 0};
    float ortho_half = 50.0f;
    std::vector<float> depth;
    bool valid = false;
};

struct ShadowCache {
    bool valid = false;
    Vec3 cached_dir{0, -1, 0};
    float diag = 0.0f;
    size_t num_static = 0;
    ShadowMap static_sm;
};

inline void rasterize_shadow_items(const Scene& sc, const std::vector<DrawItem>& items, ShadowMap& sm,
                                   bool only_static, bool only_dynamic) {
    float inv_span = 1.0f / (2.0f * sm.ortho_half);
    size_t lim = std::min<size_t>(items.size(), 1200);
    for (size_t di = 0; di < lim; ++di) {
        const auto& it = items[di];
        const SceneObject& obj = sc.objects[it.oid];
        if (obj.mesh.mat.transmission > 0.7f) continue;
        bool is_dyn = (it.inst_idx < 0) && (obj.anim.has_any() || obj.deforming || obj.skinned);
        if (only_static && is_dyn) continue;
        if (only_dynamic && !is_dyn) continue;

        const Mesh& m = obj.get_lod_mesh(std::min(2, it.lod + 1));
        std::vector<Vec3> lsp(m.verts.size());
        for (size_t vi = 0; vi < m.verts.size(); ++vi) {
            Vec3 wp = it.world_mat.transform_point(m.verts[vi]);
            Vec3 rel = wp - sm.origin;
            float u = (dot(rel, sm.right) + sm.ortho_half) * inv_span;
            float v = (dot(rel, sm.up) + sm.ortho_half) * inv_span;
            float z = dot(rel, sm.dir);
            lsp[vi] = {u * (sm.res - 1), v * (sm.res - 1), z};
        }
        for (const auto& t : m.tris) {
            const Vec3& a = lsp[t[0]], & b = lsp[t[1]], & c = lsp[t[2]];
            int x0 = std::max(0, static_cast<int>(std::floor(std::min({a.x, b.x, c.x}))));
            int x1 = std::min(sm.res - 1, static_cast<int>(std::ceil(std::max({a.x, b.x, c.x}))));
            int y0 = std::max(0, static_cast<int>(std::floor(std::min({a.y, b.y, c.y}))));
            int y1 = std::min(sm.res - 1, static_cast<int>(std::ceil(std::max({a.y, b.y, c.y}))));
            if (x0 > x1 || y0 > y1) continue;
            float area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            if (std::fabs(area) < 1e-4f) continue;
            float inv_a = 1.0f / area;

            float dw0_dx = (b.y - c.y) * inv_a, dw0_dy = (c.x - b.x) * inv_a;
            float dw1_dx = (c.y - a.y) * inv_a, dw1_dy = (a.x - c.x) * inv_a;
            float dz_dx = dw0_dx * (a.z - c.z) + dw1_dx * (b.z - c.z);
            float dz_dy = dw0_dy * (a.z - c.z) + dw1_dy * (b.z - c.z);

            float cx0 = x0 + 0.5f, cy0 = y0 + 0.5f;
            float w0_row = ((b.x - cx0) * (c.y - cy0) - (b.y - cy0) * (c.x - cx0)) * inv_a;
            float w1_row = ((c.x - cx0) * (a.y - cy0) - (c.y - cy0) * (a.x - cx0)) * inv_a;
            float z_row = c.z + w0_row * (a.z - c.z) + w1_row * (b.z - c.z);

            for (int py = y0; py <= y1; ++py) {
                float w0 = w0_row, w1 = w1_row, z = z_row;
                size_t r_off = static_cast<size_t>(py) * sm.res;
                for (int px = x0; px <= x1; ++px) {
                    if (w0 >= -1e-4f && w1 >= -1e-4f && (w0 + w1) <= 1.0001f) {
                        if (z < sm.depth[r_off + px]) sm.depth[r_off + px] = z;
                    }
                    w0 += dw0_dx; w1 += dw1_dx; z += dz_dx;
                }
                w0_row += dw0_dy; w1_row += dw1_dy; z_row += dz_dy;
            }
        }
    }
}

inline void build_directional_shadow_map(const Scene& sc, const SceneSlice& sl,
                                         const std::vector<DrawItem>& items, ShadowMap& sm,
                                         ShadowCache* cache = nullptr) {
    (void)sl;
    Vec3 sdir = normalize(Vec3(-0.58f, -0.65f, -0.48f));
    for (const auto& l : sc.lights) {
        if (l.type == LightType::Sun) {
            sdir = normalize(l.direction);
            break;
        } else if (l.type == LightType::Spot || l.type == LightType::AreaRect) {
            sdir = normalize(sc.scene_bounds.center() - l.position);
            break;
        }
    }
    Vec3 ctr = sc.scene_bounds.center();
    float diag = std::max(10.0f, length(sc.scene_bounds.extent()));

    size_t static_cnt = 0;
    for (const auto& it : items) {
        const SceneObject& obj = sc.objects[it.oid];
        bool is_dyn = (it.inst_idx < 0) && (obj.anim.has_any() || obj.deforming || obj.skinned);
        if (!is_dyn) static_cnt++;
    }

    if (cache) {
        bool same = cache->valid &&
                    dot(cache->cached_dir, sdir) > 0.9999f &&
                    std::fabs(cache->diag - diag) < 0.05f &&
                    cache->num_static == static_cnt;
        if (!same) {
            cache->static_sm.res = 384;
            cache->static_sm.depth.assign(384u * 384u, 1e9f);
            cache->static_sm.dir = sdir;
            cache->static_sm.ortho_half = diag * 0.65f;
            cache->static_sm.origin = ctr - sdir * (diag * 1.25f);
            build_onb(cache->static_sm.dir, cache->static_sm.right, cache->static_sm.up);
            rasterize_shadow_items(sc, items, cache->static_sm, true, false);
            cache->static_sm.valid = true;
            cache->valid = true;
            cache->cached_dir = sdir;
            cache->diag = diag;
            cache->num_static = static_cnt;
        }
        sm = cache->static_sm;
        rasterize_shadow_items(sc, items, sm, false, true);
        sm.valid = true;
        return;
    }

    sm.res = 384;
    sm.depth.assign(static_cast<size_t>(sm.res) * sm.res, 1e9f);
    sm.dir = sdir;
    sm.ortho_half = diag * 0.65f;
    sm.origin = ctr - sm.dir * (diag * 1.25f);
    build_onb(sm.dir, sm.right, sm.up);
    rasterize_shadow_items(sc, items, sm, false, false);
    sm.valid = true;
}

inline float sample_shadow_pcf(const ShadowMap& sm, const Vec3& wp) {
    if (!sm.valid) return 1.0f;
    Vec3 rel = wp - sm.origin;
    float inv_span = 1.0f / (2.0f * sm.ortho_half);
    float u = (dot(rel, sm.right) + sm.ortho_half) * inv_span;
    float v = (dot(rel, sm.up) + sm.ortho_half) * inv_span;
    float z = dot(rel, sm.dir);
    if (u < 0.01f || u > 0.99f || v < 0.01f || v > 0.99f) return 1.0f;
    float fx = u * (sm.res - 1), fy = v * (sm.res - 1);
    int ix = std::clamp(static_cast<int>(fx), 0, sm.res - 2);
    int iy = std::clamp(static_cast<int>(fy), 0, sm.res - 2);
    float bias = std::max(0.15f, sm.ortho_half * 0.008f);
    float vis = 0.0f;
    for (int dy = 0; dy <= 1; ++dy) {
        for (int dx = 0; dx <= 1; ++dx) {
            float sd = sm.depth[static_cast<size_t>(iy + dy) * sm.res + (ix + dx)];
            vis += (z - bias <= sd) ? 1.0f : 0.0f;
        }
    }
    return vis * 0.25f;
}

} // namespace raster_detail

inline void render_scene_raster_or_hybrid(const Scene& sc, const SceneSlice& sl, const RenderSettings& cfg,
                                          int w, int h, std::vector<Vec3>& out_hdr,
                                          std::vector<Vec3>& out_gnorm, std::vector<float>& out_gdepth,
                                          std::vector<Vec3>& out_galb,
                                          std::vector<Vec2>* out_mv_px = nullptr,
                                          const TemporalHistory* prev_hist = nullptr,
                                          RenderStats* stats = nullptr,
                                          raster_detail::ShadowCache* shadow_cache = nullptr,
                                          std::vector<int32_t>* out_obj_id = nullptr) {
    size_t npix = static_cast<size_t>(w) * h;
    out_hdr.resize(npix);
    out_gnorm.resize(npix);
    out_gdepth.resize(npix);
    out_galb.resize(npix);
    if (out_mv_px) out_mv_px->assign(npix, {0.0f, 0.0f});
    if (out_obj_id) out_obj_id->assign(npix, -1);

    raster_detail::GBuffer gb;
    gb.w = w; gb.h = h;
    gb.z_cam.assign(npix, 1e9f);
    gb.obj_idx.assign(npix, -1);
    gb.inst_idx.assign(npix, -1);
    gb.world_pos.resize(npix);
    gb.local_pos.resize(npix);
    gb.uv.resize(npix);

    // Visibility-buffer storage (lean cache-friendly per-pixel arrays)
    std::vector<float> gb_inv_z(npix, 0.0f);
    std::vector<int32_t> gb_draw(npix, -1);
    std::vector<int32_t> gb_tri(npix, 0);
    std::vector<float> gb_w0(npix, 0.0f);
    std::vector<float> gb_w1(npix, 0.0f);
    bool wire_mode = cfg.wireframe || (cfg.pass == RenderPass::Wireframe);
    std::vector<float> gb_edge_px(wire_mode ? npix : 0, 1e9f);

    Frustum frustum = sl.cam.get_frustum(0.05f, 5000.0f);
    std::vector<raster_detail::DrawItem> items;
    std::vector<raster_detail::DrawItem> trans_items;
    items.reserve(sc.objects.size() + sl.instances.size());

    int culled = 0;
    int lod_cnt[3] = {0, 0, 0};

    auto push_draw_item = [&](int oid, int inst_i, int lod, const Mat4& wm, const Mat4& inv_m) {
        const Material& m = sc.objects[oid].mesh.mat;
        bool is_trans = (cfg.engine == RenderEngine::Raster) && !wire_mode &&
                        (m.transmission > 0.05f || m.opacity < 0.99f);
        if (is_trans) trans_items.push_back({oid, inst_i, lod, wm, inv_m});
        else items.push_back({oid, inst_i, lod, wm, inv_m});
    };

    for (size_t i = 0; i < sc.objects.size(); ++i) {
        if (!sl.cur_visible[i] || sc.objects[i].mesh.tris.empty()) continue;
        if (!frustum.intersects_aabb(sl.world_bounds[i])) { culled++; continue; }
        int lod = pick_distance_lod(sc.objects[i], sl.world_bounds[i], sl.cam.origin);
        lod_cnt[lod]++;
        push_draw_item(static_cast<int>(i), -1, lod, sl.world_mats[i], sl.inv_world_mats[i]);
    }
    for (size_t ii = 0; ii < sl.instances.size(); ++ii) {
        const auto& inst = sl.instances[ii];
        if (!inst.cur_visible || inst.master_obj_idx < 0 || inst.master_obj_idx >= static_cast<int>(sc.objects.size())) continue;
        const auto& mobj = sc.objects[inst.master_obj_idx];
        if (mobj.mesh.tris.empty()) continue;
        if (!frustum.intersects_aabb(inst.world_bounds)) { culled++; continue; }
        int lod = pick_distance_lod(mobj, inst.world_bounds, sl.cam.origin);
        lod_cnt[lod]++;
        push_draw_item(inst.master_obj_idx, static_cast<int>(ii), lod, inst.world_mat, inst.inv_world_mat);
    }

    if (stats) {
        stats->visible_draw_items = static_cast<int>(items.size());
        stats->culled_draw_items = culled;
        stats->lod0_used = lod_cnt[0];
        stats->lod1_used = lod_cnt[1];
        stats->lod2_used = lod_cnt[2];
    }

    // Batched Tiled Visibility-Buffer Rasterizer (incremental edge equations + backface culling + early-Z)
    constexpr int TILE = 32;
    int tx_count = (w + TILE - 1) / TILE;
    int ty_count = (h + TILE - 1) / TILE;
    int ntiles = tx_count * ty_count;
    constexpr size_t BATCH = 256;
    std::vector<raster_detail::ClippedTriAttrs> all_clipped;

    for (size_t b0 = 0; b0 < items.size(); b0 += BATCH) {
        size_t b1 = std::min(items.size(), b0 + BATCH);
        size_t bcnt = b1 - b0;
        std::vector<std::vector<raster_detail::FastTri>> per_item_tris(bcnt);
        std::vector<std::vector<raster_detail::ClippedTriAttrs>> per_item_clipped(bcnt);

        #pragma omp parallel for schedule(dynamic, 4)
        for (size_t bi = 0; bi < bcnt; ++bi) {
            int32_t draw_idx = static_cast<int32_t>(b0 + bi);
            const auto& it = items[draw_idx];
            const SceneObject& obj = sc.objects[it.oid];
            const Mesh& m = obj.get_lod_mesh(it.lod);
            const BVH& bl = obj.get_lod_blas(it.lod);
            bool has_uv = (m.uvs.size() == m.verts.size());
            bool has_sn = (bl.smooth_normals.size() == m.tris.size() * 3);
            bool cull_back = (obj.mesh.mat.transmission < 0.05f) && !obj.deforming && !obj.cloth.enabled;

            std::vector<Vec3> wps(m.verts.size()), cps(m.verts.size());
            std::vector<float> sx(m.verts.size()), sy(m.verts.size()), iz(m.verts.size());
            for (size_t vi = 0; vi < m.verts.size(); ++vi) {
                Vec3 wp = it.world_mat.transform_point(m.verts[vi]);
                wps[vi] = wp;
                Vec3 rel = wp - sl.cam.origin;
                Vec3 cp{dot(rel, sl.cam.right), dot(rel, sl.cam.cam_up), dot(rel, sl.cam.fwd)};
                cps[vi] = cp;
                if (cp.z > 0.06f) {
                    raster_detail::project_cam_pt(sl.cam, w, h, cp, sx[vi], sy[vi]);
                    iz[vi] = 1.0f / cp.z;
                }
            }

            per_item_tris[bi].reserve(m.tris.size());
            for (size_t ti = 0; ti < m.tris.size(); ++ti) {
                const auto& tr = m.tris[ti];
                const Vec3& c0 = cps[tr[0]], & c1 = cps[tr[1]], & c2 = cps[tr[2]];
                if (c0.z <= 0.06f && c1.z <= 0.06f && c2.z <= 0.06f) continue;

                Vec3 e1 = wps[tr[1]] - wps[tr[0]];
                Vec3 e2 = wps[tr[2]] - wps[tr[0]];
                Vec3 fn_raw = cross(e1, e2);
                if (cull_back && dot(fn_raw, wps[tr[0]] - sl.cam.origin) >= 0.0f) continue;

                if (c0.z > 0.06f && c1.z > 0.06f && c2.z > 0.06f) {
                    float fx0 = std::min({sx[tr[0]], sx[tr[1]], sx[tr[2]]});
                    float fx1 = std::max({sx[tr[0]], sx[tr[1]], sx[tr[2]]});
                    float fy0 = std::min({sy[tr[0]], sy[tr[1]], sy[tr[2]]});
                    float fy1 = std::max({sy[tr[0]], sy[tr[1]], sy[tr[2]]});
                    if (fx1 < 0.0f || fy1 < 0.0f || fx0 >= w || fy0 >= h) continue;
                    float area = (sx[tr[1]] - sx[tr[0]]) * (sy[tr[2]] - sy[tr[0]]) -
                                 (sy[tr[1]] - sy[tr[0]]) * (sx[tr[2]] - sx[tr[0]]);
                    if (std::fabs(area) < 1e-4f) continue;
                    int mx0 = std::max(0, static_cast<int>(std::floor(fx0)));
                    int mx1 = std::min(w - 1, static_cast<int>(std::ceil(fx1)));
                    int my0 = std::max(0, static_cast<int>(std::floor(fy0)));
                    int my1 = std::min(h - 1, static_cast<int>(std::ceil(fy1)));
                    if (mx0 <= mx1 && my0 <= my1) {
                        raster_detail::FastTri st{};
                        st.sx[0] = sx[tr[0]]; st.sx[1] = sx[tr[1]]; st.sx[2] = sx[tr[2]];
                        st.sy[0] = sy[tr[0]]; st.sy[1] = sy[tr[1]]; st.sy[2] = sy[tr[2]];
                        st.inv_z[0] = iz[tr[0]]; st.inv_z[1] = iz[tr[1]]; st.inv_z[2] = iz[tr[2]];
                        st.area = area;
                        st.min_x = mx0; st.max_x = mx1; st.min_y = my0; st.max_y = my1;
                        st.draw_idx = draw_idx;
                        st.tri_idx = static_cast<int32_t>(ti);
                        per_item_tris[bi].push_back(st);
                    }
                } else {
                    Vec3 fn = normalize(fn_raw);
                    Vec3 wn0 = has_sn ? it.inv_mat.transform_normal_from_inv(bl.smooth_normals[ti * 3 + 0]) : fn;
                    Vec3 wn1 = has_sn ? it.inv_mat.transform_normal_from_inv(bl.smooth_normals[ti * 3 + 1]) : fn;
                    Vec3 wn2 = has_sn ? it.inv_mat.transform_normal_from_inv(bl.smooth_normals[ti * 3 + 2]) : fn;
                    raster_detail::ClipVertex va{c0, wps[tr[0]], m.verts[tr[0]], wn0, has_uv ? m.uvs[tr[0]] : Vec2{0.5f, 0.5f}};
                    raster_detail::ClipVertex vb{c1, wps[tr[1]], m.verts[tr[1]], wn1, has_uv ? m.uvs[tr[1]] : Vec2{0.5f, 0.5f}};
                    raster_detail::ClipVertex vc{c2, wps[tr[2]], m.verts[tr[2]], wn2, has_uv ? m.uvs[tr[2]] : Vec2{0.5f, 0.5f}};
                    raster_detail::emit_clipped_tris(sl.cam, w, h, draw_idx, va, vb, vc,
                                                     per_item_tris[bi], per_item_clipped[bi]);
                }
            }
        }

        // Remap clipped attribute indices from per-item local to global all_clipped and flatten FastTris
        std::vector<raster_detail::FastTri> batch_tris;
        size_t total_bt = 0;
        for (const auto& v : per_item_tris) total_bt += v.size();
        batch_tris.reserve(total_bt);

        for (size_t bi = 0; bi < bcnt; ++bi) {
            int32_t clip_base = static_cast<int32_t>(all_clipped.size());
            if (!per_item_clipped[bi].empty()) {
                all_clipped.insert(all_clipped.end(), per_item_clipped[bi].begin(), per_item_clipped[bi].end());
            }
            for (auto st : per_item_tris[bi]) {
                if (st.tri_idx < 0) {
                    int32_t local_cidx = -(st.tri_idx + 1);
                    st.tri_idx = -(clip_base + local_cidx + 1);
                }
                batch_tris.push_back(st);
            }
        }

        std::vector<std::vector<int>> tile_bins(ntiles);
        for (size_t tidx = 0; tidx < batch_tris.size(); ++tidx) {
            const auto& st = batch_tris[tidx];
            int tx0 = st.min_x / TILE, tx1 = st.max_x / TILE;
            int ty0 = st.min_y / TILE, ty1 = st.max_y / TILE;
            for (int ty = ty0; ty <= ty1; ++ty) {
                for (int tx = tx0; tx <= tx1; ++tx) {
                    tile_bins[ty * tx_count + tx].push_back(static_cast<int>(tidx));
                }
            }
        }

        #pragma omp parallel for schedule(dynamic, 1)
        for (int tile_id = 0; tile_id < ntiles; ++tile_id) {
            const auto& bin = tile_bins[tile_id];
            if (bin.empty()) continue;
            int tx = tile_id % tx_count;
            int ty = tile_id / tx_count;
            int x0 = tx * TILE, y0 = ty * TILE;
            int x1 = std::min(w, x0 + TILE) - 1;
            int y1 = std::min(h, y0 + TILE) - 1;

            for (int bti : bin) {
                const auto& st = batch_tris[bti];
                int rx0 = std::max(x0, st.min_x), rx1 = std::min(x1, st.max_x);
                int ry0 = std::max(y0, st.min_y), ry1 = std::min(y1, st.max_y);
                float inv_a = 1.0f / st.area;

                float dw0_dx = (st.sy[1] - st.sy[2]) * inv_a;
                float dw0_dy = (st.sx[2] - st.sx[1]) * inv_a;
                float dw1_dx = (st.sy[2] - st.sy[0]) * inv_a;
                float dw1_dy = (st.sx[0] - st.sx[2]) * inv_a;
                float iz0 = st.inv_z[0], iz1 = st.inv_z[1], iz2 = st.inv_z[2];
                float diz_dx = dw0_dx * (iz0 - iz2) + dw1_dx * (iz1 - iz2);
                float diz_dy = dw0_dy * (iz0 - iz2) + dw1_dy * (iz1 - iz2);

                float cx0 = rx0 + 0.5f, cy0 = ry0 + 0.5f;
                float w0_row = ((st.sx[1] - cx0) * (st.sy[2] - cy0) - (st.sy[1] - cy0) * (st.sx[2] - cx0)) * inv_a;
                float w1_row = ((st.sx[2] - cx0) * (st.sy[0] - cy0) - (st.sy[2] - cy0) * (st.sx[0] - cx0)) * inv_a;
                float iz_row = iz2 + w0_row * (iz0 - iz2) + w1_row * (iz1 - iz2);

                for (int py = ry0; py <= ry1; ++py) {
                    float w0 = w0_row, w1 = w1_row, iz = iz_row;
                    size_t row_off = static_cast<size_t>(py) * w;
                    for (int px = rx0; px <= rx1; ++px) {
                        if (w0 >= -1e-4f && w1 >= -1e-4f && (w0 + w1) <= 1.0001f) {
                            size_t pidx = row_off + px;
                            if (iz > 1e-6f && iz > gb_inv_z[pidx]) {
                                gb_inv_z[pidx] = iz;
                                gb_draw[pidx] = st.draw_idx;
                                gb_tri[pidx] = st.tri_idx;
                                gb_w0[pidx] = w0;
                                gb_w1[pidx] = w1;
                                if (wire_mode) {
                                    float w2 = 1.0f - w0 - w1;
                                    // True pixel-space distance to each triangle edge
                                    float l01 = std::hypot(st.sx[1] - st.sx[0], st.sy[1] - st.sy[0]);
                                    float l12 = std::hypot(st.sx[2] - st.sx[1], st.sy[2] - st.sy[1]);
                                    float l20 = std::hypot(st.sx[0] - st.sx[2], st.sy[0] - st.sy[2]);
                                    float abs_a = std::fabs(st.area);
                                    float d01 = (l01 > 1e-3f) ? (std::fabs(w2) * abs_a / l01) : 1e9f;
                                    float d12 = (l12 > 1e-3f) ? (std::fabs(w0) * abs_a / l12) : 1e9f;
                                    float d20 = (l20 > 1e-3f) ? (std::fabs(w1) * abs_a / l20) : 1e9f;
                                    gb_edge_px[pidx] = std::min({d01, d12, d20});
                                }
                            }
                        }
                        w0 += dw0_dx;
                        w1 += dw1_dx;
                        iz += diz_dx;
                    }
                    w0_row += dw0_dy;
                    w1_row += dw1_dy;
                    iz_row += diz_dy;
                }
            }
        }
    }

    // Resolve winning visible Visibility-Buffer pixels -> Full G-Buffer Attributes (0 wasted overdraw math!)
    #pragma omp parallel for schedule(static)
    for (int py = 0; py < h; ++py) {
        size_t row_off = static_cast<size_t>(py) * w;
        for (int px = 0; px < w; ++px) {
            size_t pidx = row_off + px;
            int32_t did = gb_draw[pidx];
            if (did < 0) continue;

            float z_cam = 1.0f / std::max(1e-6f, gb_inv_z[pidx]);
            float w0 = gb_w0[pidx];
            float w1 = gb_w1[pidx];
            int32_t ti = gb_tri[pidx];
            const auto& it = items[did];
            gb.z_cam[pidx] = z_cam;
            gb.obj_idx[pidx] = it.oid;
            gb.inst_idx[pidx] = it.inst_idx;

            if (ti < 0) {
                const auto& ca = all_clipped[static_cast<size_t>(-(ti + 1))];
                float bw0 = (w0 * ca.inv_z[0]) * z_cam;
                float bw1 = (w1 * ca.inv_z[1]) * z_cam;
                float bw2 = 1.0f - bw0 - bw1;
                gb.world_pos[pidx] = ca.wp[0] * bw0 + ca.wp[1] * bw1 + ca.wp[2] * bw2;
                gb.local_pos[pidx] = ca.lp[0] * bw0 + ca.lp[1] * bw1 + ca.lp[2] * bw2;
                gb.uv[pidx] = {ca.uv[0].x * bw0 + ca.uv[1].x * bw1 + ca.uv[2].x * bw2,
                               ca.uv[0].y * bw0 + ca.uv[1].y * bw1 + ca.uv[2].y * bw2};
                out_gnorm[pidx] = normalize(ca.wn[0] * bw0 + ca.wn[1] * bw1 + ca.wn[2] * bw2);
            } else {
                const SceneObject& obj = sc.objects[it.oid];
                const Mesh& m = obj.get_lod_mesh(it.lod);
                const BVH& bl = obj.get_lod_blas(it.lod);
                const auto& tr = m.tris[ti];

                Vec3 wp0 = it.world_mat.transform_point(m.verts[tr[0]]);
                Vec3 wp1 = it.world_mat.transform_point(m.verts[tr[1]]);
                Vec3 wp2 = it.world_mat.transform_point(m.verts[tr[2]]);
                float iz0 = 1.0f / std::max(0.05f, dot(wp0 - sl.cam.origin, sl.cam.fwd));
                float iz1 = 1.0f / std::max(0.05f, dot(wp1 - sl.cam.origin, sl.cam.fwd));

                float bw0 = (w0 * iz0) * z_cam;
                float bw1 = (w1 * iz1) * z_cam;
                float bw2 = 1.0f - bw0 - bw1;

                gb.world_pos[pidx] = wp0 * bw0 + wp1 * bw1 + wp2 * bw2;
                gb.local_pos[pidx] = m.verts[tr[0]] * bw0 + m.verts[tr[1]] * bw1 + m.verts[tr[2]] * bw2;
                if (m.uvs.size() == m.verts.size()) {
                    gb.uv[pidx] = {m.uvs[tr[0]].x * bw0 + m.uvs[tr[1]].x * bw1 + m.uvs[tr[2]].x * bw2,
                                   m.uvs[tr[0]].y * bw0 + m.uvs[tr[1]].y * bw1 + m.uvs[tr[2]].y * bw2};
                }
                if (bl.smooth_normals.size() == m.tris.size() * 3) {
                    Vec3 ln = normalize(bl.smooth_normals[ti * 3 + 0] * bw0 +
                                        bl.smooth_normals[ti * 3 + 1] * bw1 +
                                        bl.smooth_normals[ti * 3 + 2] * bw2);
                    out_gnorm[pidx] = it.inv_mat.transform_normal_from_inv(ln);
                } else {
                    out_gnorm[pidx] = normalize(cross(wp1 - wp0, wp2 - wp0));
                }
            }
        }
    }
    std::vector<float>().swap(gb_inv_z);
    std::vector<int32_t>().swap(gb_draw);
    std::vector<int32_t>().swap(gb_tri);
    std::vector<float>().swap(gb_w0);
    std::vector<float>().swap(gb_w1);

    // Build shadow map (cached for static geometry across video frames) for pure Raster mode
    raster_detail::ShadowMap sm;
    if (cfg.engine == RenderEngine::Raster) {
        raster_detail::build_directional_shadow_map(sc, sl, items, sm, shadow_cache);
    }

    // Pass 1: Surface Shading + Floor + Sky + Motion Vectors + 6-tap SSAO
    bool is_hybrid = (cfg.engine == RenderEngine::Hybrid);
    bool want_mv = (out_mv_px != nullptr) && (prev_hist != nullptr) && prev_hist->valid;
    bool have_prev_mats = want_mv && (prev_hist->prev_world_mats.size() == sc.objects.size());
    static const int SSAO_OFF[6][2] = {{3, 1}, {-3, -1}, {1, -3}, {-1, 3}, {4, -2}, {-4, 2}};

    // Track roughness/metallic mask for optional Raster SSR Pass 2
    std::vector<uint8_t> ssr_mask(is_hybrid ? 0 : npix, 0);
    float inv_w_px = 1.0f / static_cast<float>(w);
    float inv_h_px = 1.0f / static_cast<float>(h);
    Vec3 dx_ray = sl.cam.horizontal * inv_w_px;

    // Precompute environment lookup flags once per frame
    bool env_has_hdri = false;
    Vec3 env_hdri_tint(1, 1, 1);
    float env_hdri_int = 1.0f;
    for (const auto& l : sc.lights) {
        if (l.type == LightType::StudioHDRI) {
            env_has_hdri = true;
            env_hdri_tint = l.color;
            env_hdri_int = l.intensity;
            break;
        }
    }
    const TextureImage* env_map = !sc.hdri_env_map.empty() ? sc.tex_cache.find(sc.hdri_env_map, false) : nullptr;
    auto eval_env_fast = [&](const Vec3& d) -> Vec3 {
        if (env_map) return env_map->sample_equirect(d) * env_hdri_tint * env_hdri_int;
        if (sc.sky_mode == SkyMode::Sun) return sample_physical_sky(d, sc.sun_dir, sc.turbidity, false) * env_hdri_tint * (env_has_hdri ? env_hdri_int : 0.85f);
        if (sc.sky_mode == SkyMode::Night) return sample_physical_sky(d, sc.sun_dir, sc.turbidity, true) * env_hdri_tint * (env_has_hdri ? env_hdri_int : 0.90f);
        if (sc.lights.empty() || env_has_hdri) return sample_studio_hdri(d) * env_hdri_tint * (env_has_hdri ? env_hdri_int : 0.78f);
        float t = std::clamp(d.y * 0.5f + 0.5f, 0.0f, 1.0f);
        return lerp(Vec3(0.03f, 0.035f, 0.05f), Vec3(0.11f, 0.13f, 0.18f), t);
    };

    Vec3 scene_ext = sc.scene_bounds.extent();
    float floor_grid_step = std::max(4.0f, std::round(std::max(scene_ext.x, scene_ext.z) * 0.125f));
    float floor_inv_gs = 1.0f / floor_grid_step;
    float floor_fade_d = std::max(25.0f, floor_grid_step * 18.0f);
    float floor_inv_fade_d2 = 1.0f / (floor_fade_d * floor_fade_d);

    #pragma omp parallel for schedule(static)
    for (int py = 0; py < h; ++py) {
        Rng rng(static_cast<uint64_t>(py * 977 + 13) * 2654435761ULL, static_cast<uint64_t>(std::max(1, cfg.samples)));
        float sv = 1.0f - (py + 0.5f) * inv_h_px;
        Vec3 row_vec = (sl.cam.lower_left + sl.cam.vertical * sv - sl.cam.origin) + dx_ray * 0.5f;
        size_t row_off = static_cast<size_t>(py) * w;

        for (int px = 0; px < w; ++px) {
            size_t pidx = row_off + px;
            Vec3 rdir = normalize(row_vec);
            row_vec += dx_ray;
            Ray r(sl.cam.origin, rdir);

            int oid = gb.obj_idx[pidx];
            float floor_t = 1e20f;
            bool hit_floor = false;
            if (oid < 0 && sc.show_floor && std::fabs(r.dir.y) > 1e-6f) {
                float t = (sc.floor_y - r.origin.y) / r.dir.y;
                if (t > 1e-3f && t < 600.0f) {
                    floor_t = t;
                    hit_floor = true;
                    oid = -2;
                }
            }

            float closest_t = (oid >= 0) ? length(gb.world_pos[pidx] - r.origin) : (hit_floor ? floor_t : 160.0f);

            if (want_mv && oid != -1) {
                Vec3 prev_wp = (oid >= 0) ? gb.world_pos[pidx] : (r.origin + r.dir * floor_t);
                if (oid >= 0 && gb.inst_idx[pidx] < 0 && have_prev_mats) {
                    prev_wp = prev_hist->prev_world_mats[oid].transform_point(gb.local_pos[pidx]);
                }
                float pu = 0.0f, pv = 0.0f, pd = 0.0f;
                if (prev_hist->prev_cam.project_world_to_uv(prev_wp, pu, pv, pd)) {
                    float prev_px = pu * w;
                    float prev_py = (1.0f - pv) * h;
                    (*out_mv_px)[pidx] = {(px + 0.5f) - prev_px, (py + 0.5f) - prev_py};
                }
            }

            Vec3 pixel_col(0, 0, 0);
            if (oid == -1) {
                Vec3 env = wire_mode ? Vec3(0.022f, 0.028f, 0.042f) : eval_env_fast(r.dir);
                pixel_col = env;
                out_gnorm[pidx] = -r.dir;
                out_gdepth[pidx] = 500.0f;
                out_galb[pidx] = clamp01(env);
                if (out_obj_id) (*out_obj_id)[pidx] = -1;
            } else if (oid == -2) {
                    Vec3 p = r.origin + r.dir * floor_t;
                    Vec3 n(0, 1, 0);
                    float fx = p.x * floor_inv_gs;
                    float fz = p.z * floor_inv_gs;
                    float gx = std::fabs(fx - std::round(fx));
                    float gz = std::fabs(fz - std::round(fz));
                    float dist_fade = 1.0f / (1.0f + (p.x * p.x + p.z * p.z) * floor_inv_fade_d2);
                    bool on_line = sc.show_grid && (gx < 0.02f || gz < 0.02f);
                    Vec3 floor_alb = on_line ? (sc.floor_color * 1.65f + Vec3(0.05f, 0.06f, 0.08f)) : sc.floor_color;
                    floor_alb = lerp(sc.floor_color * 0.55f, floor_alb, dist_fade);

                    if (wire_mode) {
                        Vec3 base_f(0.028f, 0.036f, 0.052f);
                        pixel_col = on_line ? lerp(base_f, Vec3(0.10f, 0.36f, 0.48f), dist_fade) : base_f;
                    } else if (sc.floor_shadow_catcher) {
                        float sh = raster_detail::sample_shadow_pcf(sm, p);
                        Vec3 bg = eval_env_fast(r.dir);
                        pixel_col = bg * lerp(0.18f, 1.0f, sh);
                    } else if (is_hybrid) {
                        pixel_col = eval_direct_lights(sc, sl, p, n, -r.dir, floor_alb, 0.0f, 0.65f, 0.0f, 0.0f, {0, 0, 0}, true, rng);
                        pixel_col += eval_env_fast(n) * floor_alb * 0.25f;
                    } else {
                        float sh = raster_detail::sample_shadow_pcf(sm, p);
                        Vec3 ldir = -sm.dir;
                        float ndl = std::max(0.0f, dot(n, ldir));
                        pixel_col = floor_alb * Vec3(1.0f, 0.94f, 0.85f) * (2.6f * ndl * sh / static_cast<float>(PI));
                        pixel_col += eval_env_fast(n) * floor_alb * 0.35f;
                    }
                    gb.z_cam[pidx] = dot(p - sl.cam.origin, sl.cam.fwd);
                    gb.world_pos[pidx] = p;
                    out_gnorm[pidx] = n;
                    out_gdepth[pidx] = closest_t;
                    out_galb[pidx] = floor_alb;
                    if (out_obj_id) (*out_obj_id)[pidx] = -2;
                } else {
                    const SceneObject& obj = sc.objects[oid];
                    const Material& mat = obj.mesh.mat;
                    Vec3 geom_n = out_gnorm[pidx];
                    EvaluatedSurface surf = evaluate_material_texture(&sc.tex_cache, mat, gb.local_pos[pidx], gb.uv[pidx], geom_n);
                    Vec3 p = gb.world_pos[pidx];
                    Vec3 n = surf.normal;
                    if (dot(r.dir, n) > 0.0f) n = -n;
                    Vec3 v = -r.dir;

                    out_gnorm[pidx] = n;
                    out_gdepth[pidx] = closest_t;
                    out_galb[pidx] = surf.albedo;
                    if (out_obj_id) (*out_obj_id)[pidx] = oid;

                    if (wire_mode) {
                        // High-contrast technical wireframe: dark charcoal hidden-line surface + crisp cyan/white edge lines
                        Vec3 key_l = normalize(Vec3(0.55f, 0.72f, 0.42f));
                        float ndl = std::max(0.0f, dot(n, key_l));
                        float fres = std::pow(1.0f - std::max(0.0f, dot(n, v)), 3.0f);
                        Vec3 base_col = Vec3(0.045f, 0.058f, 0.082f) * (0.45f + 0.85f * ndl) + Vec3(0.02f, 0.08f, 0.14f) * fres;
                        float epx = gb_edge_px[pidx];
                        float line_aa = std::clamp(1.0f - (epx - 0.55f) / 0.85f, 0.0f, 1.0f);
                        Vec3 edge_col = lerp(Vec3(0.10f, 0.88f, 1.0f), Vec3(0.94f, 0.99f, 1.0f), std::clamp(1.0f - epx, 0.0f, 1.0f));
                        pixel_col = lerp(base_col, edge_col, line_aa);
                    } else if (is_hybrid) {
                        SceneHit sh;
                        sh.hit = true;
                        sh.t = closest_t;
                        sh.obj_idx = oid;
                        sh.world_point = p;
                        sh.local_point = gb.local_pos[pidx];
                        sh.world_normal = geom_n;
                        sh.uv = gb.uv[pidx];
                        int hy_bounces = std::clamp(cfg.max_bounces, 2, 4);
                        pixel_col = shade_scene_surface_path(r, sh, sc, sl, hy_bounces, rng, false);
                    } else {
                        float cz = gb.z_cam[pidx];
                        float occ = 0.0f;
                        int taps = 0;
                        float dz_thresh = std::max(0.5f, cz * 0.08f);
                        for (int ti = 0; ti < 6; ++ti) {
                            int nx = std::clamp(px + SSAO_OFF[ti][0], 0, w - 1);
                            int ny = std::clamp(py + SSAO_OFF[ti][1], 0, h - 1);
                            float nz = gb.z_cam[static_cast<size_t>(ny) * w + nx];
                            float diff_z = cz - nz;
                            if (diff_z > 0.02f && diff_z < dz_thresh) occ += 1.0f;
                            taps++;
                        }
                        float ssao = std::clamp(1.0f - (occ / std::max(1, taps)) * 0.55f, 0.38f, 1.0f);

                        Vec3 surf_rad(0, 0, 0);
                        if (sl.cur_emission[oid] > 0.0f) {
                            surf_rad += mat.emission * sl.cur_emission[oid];
                        }
                        float rough = std::clamp(surf.roughness, 0.04f, 1.0f);
                        float alpha = rough * rough;
                        Vec3 f0 = lerp(Vec3(0.04f, 0.04f, 0.04f), surf.albedo, mat.metallic);
                        Vec3 F_view = fresnel_schlick(std::max(0.0f, dot(n, v)), f0);

                        float sh = raster_detail::sample_shadow_pcf(sm, p);
                        if (sc.lights.empty()) {
                            Vec3 ldir = -sm.dir;
                            float ndl = std::max(0.0f, dot(n, ldir));
                            if (ndl > 0.0f) {
                                Vec3 hvec = normalize(v + ldir);
                                float ndv = std::max(1e-4f, dot(n, v));
                                float ndh = std::max(0.0f, dot(n, hvec));
                                float hdv = std::max(0.0f, dot(hvec, v));
                                float D = ggx_d(ndh, alpha);
                                float k = ((rough + 1.0f) * (rough + 1.0f)) * 0.125f;
                                float G = smith_g1(ndv, k) * smith_g1(ndl, k);
                                Vec3 F = fresnel_schlick(hdv, f0);
                                Vec3 spec = F * (D * G / std::max(1e-4f, 4.0f * ndv * ndl));
                                Vec3 diff = (Vec3(1, 1, 1) - F) * (1.0f - mat.metallic) * (surf.albedo / static_cast<float>(PI));
                                surf_rad += (diff + spec) * Vec3(1.0f, 0.94f, 0.85f) * (3.0f * ndl * sh);
                            }
                        } else {
                            bool first_shadow = true;
                            for (const auto& l : sc.lights) {
                                if (l.type == LightType::StudioHDRI) continue;
                                Vec3 ldir{0, 1, 0};
                                Vec3 rad{0, 0, 0};
                                if (l.type == LightType::Sun) {
                                    ldir = normalize(-l.direction);
                                    rad = l.color * l.intensity;
                                } else {
                                    Vec3 to_l = l.position - p;
                                    float d = length(to_l);
                                    if (d < 1e-3f) continue;
                                    ldir = to_l / d;
                                    rad = l.color * (l.intensity / std::max(1.0f, d * d * 0.0022f));
                                }
                                float lvis = first_shadow ? sh : 1.0f;
                                first_shadow = false;
                                float ndl = std::max(0.0f, dot(n, ldir));
                                if (ndl > 0.0f) {
                                    Vec3 hvec = normalize(v + ldir);
                                    float ndv = std::max(1e-4f, dot(n, v));
                                    float ndh = std::max(0.0f, dot(n, hvec));
                                    float hdv = std::max(0.0f, dot(hvec, v));
                                    float D = ggx_d(ndh, alpha);
                                    float k = ((rough + 1.0f) * (rough + 1.0f)) * 0.125f;
                                    float G = smith_g1(ndv, k) * smith_g1(ndl, k);
                                    Vec3 F = fresnel_schlick(hdv, f0);
                                    Vec3 spec = F * (D * G / std::max(1e-4f, 4.0f * ndv * ndl));
                                    Vec3 diff = (Vec3(1, 1, 1) - F) * (1.0f - mat.metallic) * (surf.albedo / static_cast<float>(PI));
                                    surf_rad += (diff + spec) * rad * (ndl * lvis);
                                }
                            }
                        }

                        Vec3 refl_dir = reflect(-v, n);
                        Vec3 ibl_diff = eval_env_fast(n) * (1.0f - mat.metallic) * surf.albedo * 0.45f;
                        Vec3 ibl_spec = eval_env_fast(refl_dir) * F_view * (1.0f - rough * 0.7f);
                        // v9.0 Principled BSDF: Clearcoat (+ clearcoat_roughness), Sheen, Anisotropy
                        if (mat.clearcoat > 0.01f) {
                            float cc_r = std::clamp(mat.clearcoat_roughness, 0.02f, 1.0f);
                            float cc_f = 0.04f + 0.96f * std::pow(1.0f - std::max(0.0f, dot(n, v)), 5.0f);
                            surf_rad += eval_env_fast(refl_dir) * (mat.clearcoat * cc_f * (1.0f - cc_r * 0.75f));
                        }
                        if (mat.sheen > 0.01f) {
                            float sheen_f = std::pow(1.0f - std::max(0.0f, dot(n, v)), 3.0f);
                            surf_rad += surf.albedo * (mat.sheen * sheen_f * 0.65f);
                        }
                        if (mat.anisotropy > 0.01f) {
                            Vec3 tang = normalize(cross(std::fabs(n.y) < 0.9f ? Vec3(0, 1, 0) : Vec3(1, 0, 0), n));
                            float ndt = std::fabs(dot(tang, refl_dir));
                            float streak = std::pow(1.0f - ndt, 4.0f) * mat.anisotropy * (1.0f - rough * 0.6f);
                            surf_rad += eval_env_fast(refl_dir) * (streak * 0.45f);
                        }
                        if (mat.transmission > 0.05f) {
                            float eta = 1.0f / std::max(1.01f, mat.ior);
                            float cos_i = std::clamp(-dot(r.dir, n), 0.0f, 1.0f);
                            float k_ref = 1.0f - eta * eta * (1.0f - cos_i * cos_i);
                            Vec3 refr_dir = (k_ref > 0.0f)
                                ? normalize(r.dir * eta + n * (eta * cos_i - std::sqrt(k_ref)))
                                : refl_dir;
                            Vec3 env_refr = eval_env_fast(refr_dir);
                            surf_rad = lerp(surf_rad + (ibl_diff + ibl_spec) * ssao, env_refr * surf.albedo + ibl_spec, mat.transmission * 0.8f);
                        } else {
                            surf_rad += (ibl_diff + ibl_spec) * ssao;
                            if (rough < 0.42f && (mat.metallic > 0.35f || mat.clearcoat > 0.35f)) {
                                ssr_mask[pidx] = 1;
                            }
                        }
                        pixel_col = surf_rad;
                    }
                }

            if (!is_finite(pixel_col)) pixel_col = {0, 0, 0};
            out_hdr[pidx] = {std::min(pixel_col.x, 16.0f), std::min(pixel_col.y, 16.0f), std::min(pixel_col.z, 16.0f)};
        }
    }

    // Pass 2: Fast Screen-Space Reflections (Raster mode glossy surfaces) + Volumetric Fog + Particles
    std::vector<Vec3> hdr_pre_ssr;
    if (!is_hybrid) {
        bool any_ssr = false;
        for (uint8_t m : ssr_mask) if (m) { any_ssr = true; break; }
        if (any_ssr) hdr_pre_ssr = out_hdr;
    }

    bool has_fog_or_fluid = !wire_mode && (sc.fog.enabled || (sc.fluid.enabled && !sl.cur_fluid.density.empty()));
    bool has_particles = !wire_mode && !sl.particles.empty();
    if (!hdr_pre_ssr.empty() || has_fog_or_fluid || has_particles) {
        #pragma omp parallel for schedule(static)
        for (int py = 0; py < h; ++py) {
            Rng rng(static_cast<uint64_t>(py * 1301 + 71) * 2654435761ULL, 1ULL);
            float sv = 1.0f - (py + 0.5f) * inv_h_px;
            Vec3 row_vec = (sl.cam.lower_left + sl.cam.vertical * sv - sl.cam.origin) + dx_ray * 0.5f;
            size_t row_off = static_cast<size_t>(py) * w;

            for (int px = 0; px < w; ++px) {
                size_t pidx = row_off + px;
                bool do_ssr = (!hdr_pre_ssr.empty() && ssr_mask[pidx]);
                if (!do_ssr && !has_fog_or_fluid && !has_particles) {
                    row_vec += dx_ray;
                    continue;
                }
                Vec3 rdir = normalize(row_vec);
                row_vec += dx_ray;
                Ray r(sl.cam.origin, rdir);
                Vec3 col = out_hdr[pidx];

                if (do_ssr) {
                    Vec3 p = gb.world_pos[pidx];
                    Vec3 n = out_gnorm[pidx];
                    Vec3 v = -r.dir;
                    Vec3 refl_dir = reflect(-v, n);
                    int oid = gb.obj_idx[pidx];
                    const Material& mat = sc.objects[oid].mesh.mat;
                    Vec3 f0 = lerp(Vec3(0.04f, 0.04f, 0.04f), out_galb[pidx], mat.metallic);
                    Vec3 F = fresnel_schlick(std::max(0.0f, dot(n, v)), f0);

                    float step_len = std::max(0.8f, out_gdepth[pidx] * 0.055f);
                    float thick = step_len * 1.85f;
                    for (int s = 1; s <= 8; ++s) {
                        Vec3 rp = p + refl_dir * (step_len * static_cast<float>(s));
                        float ru = 0.0f, rv = 0.0f, rdepth = 0.0f;
                        if (!sl.cam.project_world_to_uv(rp, ru, rv, rdepth)) break;
                        int rx = static_cast<int>(ru * w);
                        int ry = static_cast<int>((1.0f - rv) * h);
                        if (rx < 0 || ry < 0 || rx >= w || ry >= h) break;
                        size_t ridx = static_cast<size_t>(ry) * w + rx;
                        float gz = gb.z_cam[ridx];
                        if (gz < 1e8f && rdepth > gz + 0.05f && (rdepth - gz) < thick) {
                            float blend_w = std::clamp((1.0f - s / 9.0f) * std::max({F.x, F.y, F.z}) * 0.65f, 0.0f, 0.65f);
                            col = lerp(col, hdr_pre_ssr[ridx] * F, blend_w);
                            break;
                        }
                    }
                }

                float closest_t = (gb.obj_idx[pidx] >= 0 || out_gdepth[pidx] < 490.0f) ? out_gdepth[pidx] : 160.0f;
                if (has_particles) {
                    col += trace_particles_glow(sl, r, closest_t);
                }
                if (has_fog_or_fluid) {
                    Vec3 vol_in{0, 0, 0};
                    float vol_tr = 1.0f;
                    accumulate_volumetric_fog(sc, sl, r, closest_t, rng, vol_in, vol_tr, is_hybrid);
                    col = vol_in + col * vol_tr;
                }

                if (!is_finite(col)) col = {0, 0, 0};
                out_hdr[pidx] = {std::min(col.x, 16.0f), std::min(col.y, 16.0f), std::min(col.z, 16.0f)};
            }
        }
    }

    // Pass 3: Two-Pass Transparent & Refractive Glass Rendering (Raster mode, sorted back-to-front)
    if (!trans_items.empty()) {
        std::sort(trans_items.begin(), trans_items.end(), [&](const raster_detail::DrawItem& a, const raster_detail::DrawItem& b) {
            Vec3 ca = a.world_mat.transform_point(sc.objects[a.oid].mesh.bounds.center());
            Vec3 cb = b.world_mat.transform_point(sc.objects[b.oid].mesh.bounds.center());
            return length_sq(ca - sl.cam.origin) > length_sq(cb - sl.cam.origin);
        });
        std::vector<Vec3> bg_hdr = out_hdr;
        for (const auto& it : trans_items) {
            const SceneObject& obj = sc.objects[it.oid];
            const Material& mat = obj.mesh.mat;
            const Mesh& m = obj.get_lod_mesh(it.lod);
            const BVH& bl = obj.get_lod_blas(it.lod);
            bool has_uv = (m.uvs.size() == m.verts.size());
            bool has_sn = (bl.smooth_normals.size() == m.tris.size() * 3);

            std::vector<Vec3> wps(m.verts.size()), cps(m.verts.size());
            std::vector<float> sx(m.verts.size()), sy(m.verts.size()), iz(m.verts.size());
            for (size_t vi = 0; vi < m.verts.size(); ++vi) {
                Vec3 wp = it.world_mat.transform_point(m.verts[vi]);
                wps[vi] = wp;
                Vec3 rel = wp - sl.cam.origin;
                Vec3 cp{dot(rel, sl.cam.right), dot(rel, sl.cam.cam_up), dot(rel, sl.cam.fwd)};
                cps[vi] = cp;
                if (cp.z > 0.06f) {
                    raster_detail::project_cam_pt(sl.cam, w, h, cp, sx[vi], sy[vi]);
                    iz[vi] = 1.0f / cp.z;
                }
            }

            float ior = std::max(1.01f, mat.ior);
            float trans_amt = std::clamp(std::max(mat.transmission, 1.0f - mat.opacity), 0.0f, 1.0f);
            float r0 = (1.0f - ior) / (1.0f + ior); r0 *= r0;
            float rough = std::clamp(mat.roughness, 0.04f, 1.0f);
            float alpha = rough * rough;
            std::vector<float> local_z(npix, 1e9f);

            for (size_t ti = 0; ti < m.tris.size(); ++ti) {
                const auto& tr = m.tris[ti];
                if (cps[tr[0]].z <= 0.06f || cps[tr[1]].z <= 0.06f || cps[tr[2]].z <= 0.06f) continue;
                Vec3 e1 = wps[tr[1]] - wps[tr[0]];
                Vec3 e2 = wps[tr[2]] - wps[tr[0]];
                Vec3 fn_raw = cross(e1, e2);
                if (dot(fn_raw, wps[tr[0]] - sl.cam.origin) >= 0.0f) continue; // front faces only for clean single-layer glass
                float area = (sx[tr[1]] - sx[tr[0]]) * (sy[tr[2]] - sy[tr[0]]) -
                             (sy[tr[1]] - sy[tr[0]]) * (sx[tr[2]] - sx[tr[0]]);
                if (std::fabs(area) < 1e-4f) continue;
                int mx0 = std::max(0, static_cast<int>(std::floor(std::min({sx[tr[0]], sx[tr[1]], sx[tr[2]]}))));
                int mx1 = std::min(w - 1, static_cast<int>(std::ceil(std::max({sx[tr[0]], sx[tr[1]], sx[tr[2]]}))));
                int my0 = std::max(0, static_cast<int>(std::floor(std::min({sy[tr[0]], sy[tr[1]], sy[tr[2]]}))));
                int my1 = std::min(h - 1, static_cast<int>(std::ceil(std::max({sy[tr[0]], sy[tr[1]], sy[tr[2]]}))));
                if (mx0 > mx1 || my0 > my1) continue;

                float inv_a = 1.0f / area;
                Vec3 fn = normalize(fn_raw);
                Vec3 wn0 = has_sn ? it.inv_mat.transform_normal_from_inv(bl.smooth_normals[ti * 3 + 0]) : fn;
                Vec3 wn1 = has_sn ? it.inv_mat.transform_normal_from_inv(bl.smooth_normals[ti * 3 + 1]) : fn;
                Vec3 wn2 = has_sn ? it.inv_mat.transform_normal_from_inv(bl.smooth_normals[ti * 3 + 2]) : fn;

                for (int py = my0; py <= my1; ++py) {
                    float cy = py + 0.5f;
                    size_t row = static_cast<size_t>(py) * w;
                    for (int px = mx0; px <= mx1; ++px) {
                        float cx = px + 0.5f;
                        float w0 = ((sx[tr[1]] - cx) * (sy[tr[2]] - cy) - (sy[tr[1]] - cy) * (sx[tr[2]] - cx)) * inv_a;
                        float w1 = ((sx[tr[2]] - cx) * (sy[tr[0]] - cy) - (sy[tr[2]] - cy) * (sx[tr[0]] - cx)) * inv_a;
                        if (w0 < -1e-4f || w1 < -1e-4f || (w0 + w1) > 1.0001f) continue;
                        float izp = iz[tr[2]] + w0 * (iz[tr[0]] - iz[tr[2]]) + w1 * (iz[tr[1]] - iz[tr[2]]);
                        if (izp <= 1e-6f) continue;
                        float z_cam = 1.0f / izp;
                        size_t pidx = row + px;
                        if (z_cam >= gb.z_cam[pidx] || z_cam >= local_z[pidx]) continue;
                        local_z[pidx] = z_cam;

                        float bw0 = w0 * iz[tr[0]] * z_cam;
                        float bw1 = w1 * iz[tr[1]] * z_cam;
                        float bw2 = 1.0f - bw0 - bw1;
                        Vec3 wp = wps[tr[0]] * bw0 + wps[tr[1]] * bw1 + wps[tr[2]] * bw2;
                        Vec3 n = normalize(wn0 * bw0 + wn1 * bw1 + wn2 * bw2);
                        Vec3 lp = m.verts[tr[0]] * bw0 + m.verts[tr[1]] * bw1 + m.verts[tr[2]] * bw2;
                        Vec2 uv = has_uv ? Vec2{m.uvs[tr[0]].x * bw0 + m.uvs[tr[1]].x * bw1 + m.uvs[tr[2]].x * bw2,
                                                m.uvs[tr[0]].y * bw0 + m.uvs[tr[1]].y * bw1 + m.uvs[tr[2]].y * bw2}
                                         : Vec2{0.5f, 0.5f};
                        EvaluatedSurface surf = evaluate_material_texture(&sc.tex_cache, mat, lp, uv, n);
                        n = surf.normal;
                        Vec3 v = normalize(sl.cam.origin - wp);
                        if (dot(n, v) < 0.0f) n = -n;
                        float ndv = std::clamp(dot(n, v), 0.001f, 1.0f);
                        float fres = r0 + (1.0f - r0) * std::pow(1.0f - ndv, 4.0f);

                        // Refract background sample with screen-space normal distortion
                        float refr_px = (ior - 1.0f) * 18.0f * (1.0f - ndv * 0.45f) * mat.transmission;
                        Vec3 n_cam{dot(n, sl.cam.right), dot(n, sl.cam.cam_up), dot(n, sl.cam.fwd)};
                        int rx = std::clamp(static_cast<int>(px - n_cam.x * refr_px), 0, w - 1);
                        int ry = std::clamp(static_cast<int>(py + n_cam.y * refr_px), 0, h - 1);
                        Vec3 bg_col = bg_hdr[static_cast<size_t>(ry) * w + rx];
                        Vec3 tint = lerp(Vec3(1.0f, 1.0f, 1.0f), surf.albedo, 0.55f);
                        Vec3 refr_col = bg_col * tint;

                        Vec3 refl_col = eval_env_fast(reflect(-v, n)) * (0.9f + 0.3f * mat.clearcoat);
                        Vec3 spec_col(0, 0, 0);
                        Vec3 ldir = normalize(Vec3(0.55f, 0.72f, 0.42f));
                        if (!sc.lights.empty()) {
                            for (const auto& l : sc.lights) {
                                if (l.type == LightType::StudioHDRI) continue;
                                Vec3 ld = (l.type == LightType::Sun) ? normalize(-l.direction) : normalize(l.position - wp);
                                Vec3 lrad = l.color * (l.type == LightType::Sun ? l.intensity : (l.intensity / std::max(1.0f, length_sq(l.position - wp) * 0.0022f)));
                                float ndl = std::max(0.0f, dot(n, ld));
                                if (ndl > 0.0f) {
                                    Vec3 hv = normalize(v + ld);
                                    float D = ggx_d(std::max(0.0f, dot(n, hv)), alpha);
                                    float k = ((rough + 1.0f) * (rough + 1.0f)) * 0.125f;
                                    float G = smith_g1(ndv, k) * smith_g1(ndl, k);
                                    float F = r0 + (1.0f - r0) * std::pow(1.0f - std::max(0.0f, dot(hv, v)), 5.0f);
                                    spec_col += lrad * (F * D * G / std::max(1e-4f, 4.0f * ndv * ndl) * ndl);
                                }
                            }
                        } else {
                            float ndl = std::max(0.0f, dot(n, ldir));
                            Vec3 hv = normalize(v + ldir);
                            float D = ggx_d(std::max(0.0f, dot(n, hv)), alpha);
                            spec_col += Vec3(1.0f, 0.96f, 0.90f) * (D * 0.18f * ndl);
                        }
                        Vec3 glass_col = lerp(refr_col, refl_col, std::clamp(fres * 1.15f + 0.08f, 0.08f, 0.92f)) + spec_col;
                        if (sl.cur_emission[it.oid] > 0.0f) glass_col += mat.emission * sl.cur_emission[it.oid];
                        float final_alpha = std::clamp(1.0f - trans_amt * (1.0f - fres * 0.85f), 0.18f, 1.0f);
                        Vec3 blended = lerp(out_hdr[pidx], glass_col, std::max(final_alpha, 0.85f * (mat.transmission > 0.05f ? 1.0f : final_alpha)));
                        if (is_finite(blended)) {
                            out_hdr[pidx] = {std::min(blended.x, 16.0f), std::min(blended.y, 16.0f), std::min(blended.z, 16.0f)};
                        }
                        out_gnorm[pidx] = n;
                        out_gdepth[pidx] = length(wp - sl.cam.origin);
                        if (out_obj_id) (*out_obj_id)[pidx] = it.oid;
                    }
                }
            }
            // Refresh background copy for next transparent layer
            bg_hdr = out_hdr;
        }
    }
}

// Fast 5-tap Post-Process Directional Motion Blur using Per-Pixel Motion Vectors
inline void apply_post_motion_blur_hdr(std::vector<Vec3>& hdr, const std::vector<Vec2>& mv_px,
                                       int w, int h, float shutter_scale) {
    if (shutter_scale <= 1e-3f || mv_px.size() != hdr.size()) return;
    std::vector<Vec3> out(hdr.size());
    float max_blur = 28.0f;

    #pragma omp parallel for schedule(static)
    for (int y = 0; y < h; ++y) {
        size_t row = static_cast<size_t>(y) * w;
        for (int x = 0; x < w; ++x) {
            size_t idx = row + x;
            Vec2 v = mv_px[idx] * shutter_scale;
            float sp = std::hypot(v.x, v.y);
            if (sp < 0.75f) {
                out[idx] = hdr[idx];
                continue;
            }
            if (sp > max_blur) v = v * (max_blur / sp);
            Vec3 acc(0, 0, 0);
            constexpr int TAPS = 5;
            for (int t = 0; t < TAPS; ++t) {
                float u = (static_cast<float>(t) / (TAPS - 1)) - 0.5f;
                int sx = std::clamp(static_cast<int>(std::round(x + v.x * u)), 0, w - 1);
                int sy = std::clamp(static_cast<int>(std::round(y + v.y * u)), 0, h - 1);
                acc += hdr[static_cast<size_t>(sy) * w + sx];
            }
            out[idx] = acc * (1.0f / TAPS);
        }
    }
    hdr.swap(out);
}

// Temporal SVGF Reprojection with 3x3 Mean+/-Sigma Variance Clipping & Dynamic Motion Vectors
inline void apply_temporal_reprojection(TemporalHistory& hist, const Scene& sc, const SceneSlice& sl,
                                        std::vector<Vec3>& hdr, const std::vector<float>& cur_depth,
                                        const std::vector<Vec3>& cur_norm,
                                        const std::vector<Vec2>& cur_mv_px,
                                        int w, int h) {
    size_t npix = static_cast<size_t>(w) * h;
    if (hdr.size() < npix || cur_depth.size() < npix) return;
    bool has_mv = (cur_mv_px.size() == npix);
    bool has_hnorm = (hist.prev_normal.size() == npix && cur_norm.size() == npix);

    if (hist.valid && hist.width == w && hist.height == h && hist.prev_hdr.size() == npix) {
        std::vector<Vec3> blended = hdr;
        #pragma omp parallel for schedule(static)
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                size_t idx = static_cast<size_t>(y) * w + x;
                float d = cur_depth[idx];
                if (d >= 490.0f) continue;

                float pxf = 0.0f, pyf = 0.0f;
                if (has_mv) {
                    pxf = (x + 0.5f) - cur_mv_px[idx].x - 0.5f;
                    pyf = (y + 0.5f) - cur_mv_px[idx].y - 0.5f;
                } else {
                    float u = (x + 0.5f) / static_cast<float>(w);
                    float v = 1.0f - (y + 0.5f) / static_cast<float>(h);
                    Ray r = sl.cam.get_ray(u, v);
                    Vec3 wp = r.origin + r.dir * d;
                    float pu = 0.0f, pv = 0.0f, pd = 0.0f;
                    if (!hist.prev_cam.project_world_to_uv(wp, pu, pv, pd)) continue;
                    pxf = pu * w - 0.5f;
                    pyf = (1.0f - pv) * h - 0.5f;
                }

                if (pxf < 0.0f || pyf < 0.0f || pxf >= w - 1 || pyf >= h - 1) continue;
                int x0 = static_cast<int>(pxf), y0 = static_cast<int>(pyf);
                size_t pi = static_cast<size_t>(y0) * w + x0;
                float hd = hist.prev_depth[pi];
                if (std::fabs(hd - d) / std::max(1.0f, d) > 0.16f) continue;
                if (has_hnorm && dot(cur_norm[idx], hist.prev_normal[pi]) < 0.85f) continue;

                float wx = pxf - x0, wy = pyf - y0;
                Vec3 hcol = lerp(
                    lerp(hist.prev_hdr[pi], hist.prev_hdr[pi + 1], wx),
                    lerp(hist.prev_hdr[pi + w], hist.prev_hdr[pi + w + 1], wx),
                    wy
                );

                // 3x3 Neighborhood Variance Clipping (mu +/- 1.25 * sigma)
                Vec3 m1(0, 0, 0), m2(0, 0, 0);
                for (int dy = -1; dy <= 1; ++dy) {
                    int ny = std::clamp(y + dy, 0, h - 1);
                    for (int dx = -1; dx <= 1; ++dx) {
                        int nx = std::clamp(x + dx, 0, w - 1);
                        const Vec3& nc = hdr[static_cast<size_t>(ny) * w + nx];
                        m1 += nc;
                        m2 += {nc.x * nc.x, nc.y * nc.y, nc.z * nc.z};
                    }
                }
                Vec3 mu = m1 * (1.0f / 9.0f);
                Vec3 var = vmax(Vec3(0, 0, 0), m2 * (1.0f / 9.0f) - Vec3(mu.x * mu.x, mu.y * mu.y, mu.z * mu.z));
                Vec3 sigma{std::sqrt(var.x), std::sqrt(var.y), std::sqrt(var.z)};
                Vec3 cmin = mu - sigma * 1.25f;
                Vec3 cmax = mu + sigma * 1.25f;
                Vec3 clamped_h{
                    std::clamp(hcol.x, cmin.x, cmax.x),
                    std::clamp(hcol.y, cmin.y, cmax.y),
                    std::clamp(hcol.z, cmin.z, cmax.z)
                };
                blended[idx] = lerp(hdr[idx], clamped_h, 0.42f);
            }
        }
        hdr.swap(blended);
    }

    hist.width = w;
    hist.height = h;
    hist.prev_cam = sl.cam;
    hist.prev_world_mats = sl.world_mats;
    hist.prev_hdr = hdr;
    hist.prev_depth = cur_depth;
    hist.prev_normal = cur_norm;
    hist.valid = true;
    (void)sc;
}

inline std::vector<uint8_t> render_scene_slices_rgb(const Scene& sc, const std::vector<SceneSlice>& slices,
                                                    const RenderSettings& cfg,
                                                    TemporalHistory* history = nullptr,
                                                    RenderStats* stats = nullptr,
                                                    std::vector<Vec2>* out_full_mv_px = nullptr,
                                                    raster_detail::ShadowCache* shadow_cache = nullptr) {
    int dw = cfg.width, dh = cfg.height;
    int rw = (cfg.upscale_2x && dw >= 32) ? std::max(16, dw / 2) : dw;
    int rh = (cfg.upscale_2x && dh >= 32) ? std::max(16, dh / 2) : dh;
    size_t npix = static_cast<size_t>(rw) * rh;
    std::vector<Vec3> hdr(npix, Vec3(0, 0, 0));
    std::vector<Vec3> g_norm(npix, Vec3(0, 1, 0));
    std::vector<float> g_depth(npix, 500.0f);
    std::vector<Vec3> g_alb(npix, Vec3(0, 0, 0));
    bool need_mv = (history != nullptr) || (out_full_mv_px != nullptr) || (cfg.shutter_angle > 1e-3f);
    std::vector<Vec2> mv_px;
    if (need_mv) mv_px.assign(npix, {0.0f, 0.0f});

    const SceneSlice& mid_sl = slices[slices.size() / 2];

    std::vector<int32_t> obj_ids(npix, -1);
    bool want_pass_exact = (cfg.pass == RenderPass::ObjectID || cfg.pass == RenderPass::Depth || cfg.pass == RenderPass::Normal);
    bool want_obj_id = (cfg.pass == RenderPass::ObjectID);

    if (cfg.engine == RenderEngine::Raster || cfg.engine == RenderEngine::Hybrid || want_pass_exact || cfg.pass == RenderPass::Wireframe) {
        RenderSettings pass_cfg = cfg;
        if (want_pass_exact && pass_cfg.engine == RenderEngine::PathTrace) pass_cfg.engine = RenderEngine::Raster;
        if (cfg.pass == RenderPass::Wireframe) {
            pass_cfg.engine = RenderEngine::Raster;
            pass_cfg.wireframe = true;
        }
        render_scene_raster_or_hybrid(sc, mid_sl, pass_cfg, rw, rh, hdr, g_norm, g_depth, g_alb,
                                      need_mv ? &mv_px : nullptr, history, stats, shadow_cache,
                                      want_obj_id ? &obj_ids : nullptr);
    } else {
        size_t nslices = std::max<size_t>(1, slices.size());
        bool has_prev_mats = history && history->valid && (history->prev_world_mats.size() == sc.objects.size());
        #pragma omp parallel for schedule(dynamic, 4)
        for (int y = 0; y < rh; ++y) {
            Rng rng(static_cast<uint64_t>(y + 1) * 7919ULL + 104729ULL, static_cast<uint64_t>(cfg.samples));
            for (int x = 0; x < rw; ++x) {
                Vec3 acc(0, 0, 0);
                PrimaryGuide g{};
                for (int s = 0; s < cfg.samples; ++s) {
                    const SceneSlice& sl = slices[(nslices == 1) ? 0 : (static_cast<size_t>(rng.next_u32()) % nslices)];
                    float u = (x + rng.next_f32()) / static_cast<float>(rw);
                    float v = 1.0f - (y + rng.next_f32()) / static_cast<float>(rh);
                    Ray r = sl.cam.get_ray(u, v, rng);
                    Vec3 sample = trace_scene_path(r, sc, sl, cfg.max_bounces, rng, s == 0 ? &g : nullptr);
                    if (is_finite(sample)) {
                        acc.x += std::min(sample.x, 16.0f);
                        acc.y += std::min(sample.y, 16.0f);
                        acc.z += std::min(sample.z, 16.0f);
                    }
                }
                size_t idx = static_cast<size_t>(y) * rw + x;
                hdr[idx] = acc / static_cast<float>(cfg.samples);
                g_norm[idx] = g.normal;
                g_depth[idx] = g.depth;
                g_alb[idx] = g.albedo;
                if (need_mv && history && history->valid && g.depth < 490.0f) {
                    Vec3 prev_wp = g.world_pos;
                    if (g.obj_idx >= 0 && has_prev_mats) {
                        prev_wp = history->prev_world_mats[g.obj_idx].transform_point(g.local_pos);
                    }
                    float pu = 0.0f, pv = 0.0f, pd = 0.0f;
                    if (history->prev_cam.project_world_to_uv(prev_wp, pu, pv, pd)) {
                        mv_px[idx] = {(x + 0.5f) - pu * rw, (y + 0.5f) - (1.0f - pv) * rh};
                    }
                }
            }
        }
    }

    // Exact pixel-accurate AI vision passes bypass ACES/bloom/FXAA so IDs/depths/normals stay uncorrupted
    if (want_pass_exact) {
        std::vector<uint8_t> out_rgb(static_cast<size_t>(dw) * dh * 3, 0);
        float dmin = 1e9f, dmax = 0.0f;
        if (cfg.pass == RenderPass::Depth) {
            for (size_t i = 0; i < npix; ++i) {
                float d = g_depth[i];
                if (d < 490.0f && d > 0.01f) {
                    dmin = std::min(dmin, d);
                    dmax = std::max(dmax, d);
                }
            }
            if (dmax <= dmin) { dmin = 1.0f; dmax = 100.0f; }
        }
        #pragma omp parallel for schedule(static)
        for (int y = 0; y < dh; ++y) {
            int sy = std::min(rh - 1, (y * rh) / dh);
            for (int x = 0; x < dw; ++x) {
                int sx = std::min(rw - 1, (x * rw) / dw);
                size_t si = static_cast<size_t>(sy) * rw + sx;
                size_t di = (static_cast<size_t>(y) * dw + x) * 3;
                if (cfg.pass == RenderPass::ObjectID) {
                    int oid = obj_ids[si];
                    if (oid == -2) { out_rgb[di] = 40; out_rgb[di + 1] = 48; out_rgb[di + 2] = 58; }
                    else if (oid < 0) { out_rgb[di] = 8; out_rgb[di + 1] = 10; out_rgb[di + 2] = 14; }
                    else {
                        uint32_t h = static_cast<uint32_t>(oid + 1) * 2654435761u;
                        uint8_t r = static_cast<uint8_t>(60 + ((h >> 0) & 0xBF));
                        uint8_t g = static_cast<uint8_t>(60 + ((h >> 8) & 0xBF));
                        uint8_t b = static_cast<uint8_t>(60 + ((h >> 16) & 0xBF));
                        if ((oid % 3) == 0) r = static_cast<uint8_t>(std::max<int>(r, 180));
                        else if ((oid % 3) == 1) g = static_cast<uint8_t>(std::max<int>(g, 180));
                        else b = static_cast<uint8_t>(std::max<int>(b, 180));
                        out_rgb[di] = r; out_rgb[di + 1] = g; out_rgb[di + 2] = b;
                    }
                } else if (cfg.pass == RenderPass::Depth) {
                    float d = g_depth[si];
                    uint8_t v = 0;
                    if (d < 490.0f && d > 0.01f) {
                        float t = 1.0f - std::clamp((d - dmin) / std::max(0.01f, dmax - dmin), 0.0f, 1.0f);
                        v = static_cast<uint8_t>(std::clamp(t * 255.0f, 0.0f, 255.0f));
                    }
                    out_rgb[di] = v; out_rgb[di + 1] = v; out_rgb[di + 2] = v;
                } else { // Normal
                    Vec3 n = normalize(g_norm[si]);
                    out_rgb[di] = static_cast<uint8_t>(std::clamp((n.x * 0.5f + 0.5f) * 255.0f, 0.0f, 255.0f));
                    out_rgb[di + 1] = static_cast<uint8_t>(std::clamp((n.y * 0.5f + 0.5f) * 255.0f, 0.0f, 255.0f));
                    out_rgb[di + 2] = static_cast<uint8_t>(std::clamp((n.z * 0.5f + 0.5f) * 255.0f, 0.0f, 255.0f));
                }
            }
        }
        return out_rgb;
    }

    if (cfg.denoise && cfg.engine != RenderEngine::Raster && cfg.pass != RenderPass::Wireframe) {
        atrous_denoise_hdr(hdr, g_norm, g_depth, g_alb, rw, rh, 3);
    }
    if (history && cfg.temporal_ema) {
        apply_temporal_reprojection(*history, sc, mid_sl, hdr, g_depth, g_norm, mv_px, rw, rh);
    }
    if (cfg.shutter_angle > 1e-3f && cfg.engine != RenderEngine::PathTrace && !mv_px.empty()) {
        apply_post_motion_blur_hdr(hdr, mv_px, rw, rh, std::clamp(cfg.shutter_angle, 0.0f, 1.0f));
    }

    if (out_full_mv_px) {
        if (rw == dw && rh == dh) {
            *out_full_mv_px = std::move(mv_px);
        } else {
            out_full_mv_px->resize(static_cast<size_t>(dw) * dh);
            float sx_mul = static_cast<float>(dw) / static_cast<float>(rw);
            float sy_mul = static_cast<float>(dh) / static_cast<float>(rh);
            #pragma omp parallel for schedule(static)
            for (int y = 0; y < dh; ++y) {
                int sy = std::min(rh - 1, (y * rh) / dh);
                for (int x = 0; x < dw; ++x) {
                    int sx = std::min(rw - 1, (x * rw) / dw);
                    Vec2 mv = mv_px[static_cast<size_t>(sy) * rw + sx];
                    (*out_full_mv_px)[static_cast<size_t>(y) * dw + x] = {mv.x * sx_mul, mv.y * sy_mul};
                }
            }
        }
    }

    std::vector<Vec3>().swap(g_norm);
    std::vector<float>().swap(g_depth);
    std::vector<Vec3>().swap(g_alb);

    CompositorSettings cs;
    cs.exposure = cfg.exposure;
    cs.bloom_strength = (cfg.pass == RenderPass::Wireframe || cfg.wireframe) ? 0.08f : cfg.bloom_strength;
    cs.vignette_strength = (cfg.pass == RenderPass::Wireframe || cfg.wireframe) ? 0.08f : cfg.vignette_strength;
    cs.fxaa = cfg.fxaa;
    cs.cinema_bars = cfg.cinema_bars;
    cs.chromatic_aberration = (cfg.pass == RenderPass::Wireframe || cfg.wireframe) ? 0.0f : cfg.chromatic_aberration;
    cs.temperature = cfg.temperature;
    cs.saturation = cfg.saturation;
    cs.contrast = cfg.contrast;
    if (rw != dw || rh != dh) {
        return apply_aces_and_compositor_upscaled(hdr, rw, rh, dw, dh, cs);
    }
    return apply_aces_and_compositor(hdr, dw, dh, cs);
}

inline std::vector<uint8_t> render_scene_rgb(const Scene& sc, const Camera& cam, const RenderSettings& cfg,
                                             TemporalHistory* history = nullptr, RenderStats* stats = nullptr,
                                             raster_detail::ShadowCache* shadow_cache = nullptr) {
    std::vector<SceneSlice> slices;
    slices.push_back(capture_scene_slice(sc, cam));
    return render_scene_slices_rgb(sc, slices, cfg, history, stats, nullptr, shadow_cache);
}

inline std::vector<uint8_t> render_scene_cinema_rgb(Scene& sc, float center_time, const RenderSettings& cfg,
                                                    float override_aperture = -1.0f, float override_focus = -1.0f,
                                                    float override_shutter_span = -1.0f,
                                                    TemporalHistory* history = nullptr, RenderStats* stats = nullptr,
                                                    std::vector<Vec2>* out_full_mv_px = nullptr,
                                                    raster_detail::ShadowCache* shadow_cache = nullptr) {
    float aspect = static_cast<float>(cfg.width) / static_cast<float>(cfg.height);
    float s_open = sc.camera.shutter_open;
    float s_close = sc.camera.shutter_close;
    if (override_shutter_span > 1e-4f) {
        s_open = -0.5f * override_shutter_span;
        s_close = 0.5f * override_shutter_span;
    }
    RenderSettings local_cfg = cfg;
    if (override_shutter_span > 1e-4f && local_cfg.shutter_angle <= 1e-3f) {
        local_cfg.shutter_angle = 0.5f;
    }

    float span = std::fabs(s_close - s_open);
    bool has_mb = (span > 1e-4f) && (local_cfg.samples >= 3) && (local_cfg.engine == RenderEngine::PathTrace);
    int num_slices = has_mb ? std::min(5, std::max(3, local_cfg.samples / 2)) : 1;

    std::vector<SceneSlice> slices;
    slices.reserve(num_slices);
    if (!has_mb) {
        sc.evaluate_at_time(center_time);
        Camera cam = make_scene_camera(sc, center_time, aspect, override_aperture, override_focus);
        slices.push_back(capture_scene_slice(sc, cam));
    } else {
        for (int i = 0; i < num_slices; ++i) {
            float u = (num_slices == 1) ? 0.5f : static_cast<float>(i) / static_cast<float>(num_slices - 1);
            float t_slice = std::max(0.0f, center_time + s_open + (s_close - s_open) * u);
            sc.evaluate_at_time(t_slice);
            Camera cam = make_scene_camera(sc, t_slice, aspect, override_aperture, override_focus);
            slices.push_back(capture_scene_slice(sc, cam));
        }
        sc.evaluate_at_time(center_time);
    }
    return render_scene_slices_rgb(sc, slices, local_cfg, history, stats, out_full_mv_px, shadow_cache);
}

inline std::vector<uint8_t> synthesize_interpolated_frame(const std::vector<uint8_t>& rgb_a,
                                                        const std::vector<uint8_t>& rgb_b,
                                                        const std::vector<Vec2>& mv_a_to_b,
                                                        int w, int h, float alpha,
                                                        const std::vector<float>* depth_a = nullptr,
                                                        const std::vector<float>* depth_b = nullptr) {
    std::vector<uint8_t> out(static_cast<size_t>(w) * h * 3);
    auto sample_rgb = [&](const std::vector<uint8_t>& buf, float fx, float fy, float& r, float& g, float& b) {
        fx = std::clamp(fx, 0.0f, static_cast<float>(w - 1));
        fy = std::clamp(fy, 0.0f, static_cast<float>(h - 1));
        int x0 = static_cast<int>(fx), y0 = static_cast<int>(fy);
        int x1 = std::min(w - 1, x0 + 1), y1 = std::min(h - 1, y0 + 1);
        float wx = fx - x0, wy = fy - y0;
        size_t i00 = (static_cast<size_t>(y0) * w + x0) * 3;
        size_t i10 = (static_cast<size_t>(y0) * w + x1) * 3;
        size_t i01 = (static_cast<size_t>(y1) * w + x0) * 3;
        size_t i11 = (static_cast<size_t>(y1) * w + x1) * 3;
        float w00 = (1.0f - wx) * (1.0f - wy);
        float w10 = wx * (1.0f - wy);
        float w01 = (1.0f - wx) * wy;
        float w11 = wx * wy;
        r = buf[i00] * w00 + buf[i10] * w10 + buf[i01] * w01 + buf[i11] * w11;
        g = buf[i00 + 1] * w00 + buf[i10 + 1] * w10 + buf[i01 + 1] * w01 + buf[i11 + 1] * w11;
        b = buf[i00 + 2] * w00 + buf[i10 + 2] * w10 + buf[i01 + 2] * w01 + buf[i11 + 2] * w11;
    };
    auto sample_depth = [&](const std::vector<float>* dbuf, int x, int y, int dw_ref) -> float {
        if (!dbuf || dbuf->empty()) return 0.0f;
        int dh_ref = static_cast<int>(dbuf->size()) / std::max(1, dw_ref);
        int sx = std::clamp((x * dw_ref) / w, 0, dw_ref - 1);
        int sy = std::clamp((y * dh_ref) / h, 0, dh_ref - 1);
        return (*dbuf)[static_cast<size_t>(sy) * dw_ref + sx];
    };
    int depth_w = (depth_b && !depth_b->empty()) ? w : 0;
    if (depth_b && !depth_b->empty() && static_cast<int>(depth_b->size()) != w * h) {
        depth_w = std::max(1, w / 2);
    }

    #pragma omp parallel for schedule(static)
    for (int y = 0; y < h; ++y) {
        size_t row = static_cast<size_t>(y) * w;
        for (int x = 0; x < w; ++x) {
            size_t pi = row + x;
            Vec2 m = mv_a_to_b[pi];
            // 1-step midpoint flow refinement to reduce foreground haloing
            int mx = std::clamp(static_cast<int>(x + m.x * (1.0f - alpha)), 0, w - 1);
            int my = std::clamp(static_cast<int>(y + m.y * (1.0f - alpha)), 0, h - 1);
            Vec2 m_ref = mv_a_to_b[static_cast<size_t>(my) * w + mx];

            // Motion-magnitude discontinuity clamping
            float mag = std::hypot(m_ref.x, m_ref.y);
            float mv_jump = std::hypot(m_ref.x - m.x, m_ref.y - m.y);
            float warp_conf = 1.0f;
            if (mag > 24.0f) {
                float scale = 24.0f / mag;
                m_ref.x *= scale;
                m_ref.y *= scale;
                warp_conf *= std::clamp(1.0f - (mag - 24.0f) / 36.0f, 0.25f, 1.0f);
            }
            if (mv_jump > 8.0f) {
                warp_conf *= std::clamp(1.0f - (mv_jump - 8.0f) / 18.0f, 0.15f, 1.0f);
            }

            // Depth discontinuity clamping (prevents ghosting/smearing across foreground edges)
            float ax_f = x - m_ref.x * alpha;
            float ay_f = y - m_ref.y * alpha;
            float bx_f = x + m_ref.x * (1.0f - alpha);
            float by_f = y + m_ref.y * (1.0f - alpha);
            if (depth_a && depth_b && !depth_a->empty() && !depth_b->empty() && depth_w > 0) {
                float da = sample_depth(depth_a, static_cast<int>(ax_f), static_cast<int>(ay_f), depth_w);
                float db = sample_depth(depth_b, static_cast<int>(bx_f), static_cast<int>(by_f), depth_w);
                float d_rel = std::fabs(da - db) / std::max(1.0f, std::min(da, db));
                if (d_rel > 0.15f) {
                    warp_conf *= std::clamp(1.0f - (d_rel - 0.15f) / 0.35f, 0.0f, 1.0f);
                }
            }

            // Blend smoothly toward nearest keyframe on low-confidence disocclusions
            Vec2 m_eff{m_ref.x * warp_conf, m_ref.y * warp_conf};
            float ar, ag, ab, br, bg, bb;
            sample_rgb(rgb_a, x - m_eff.x * alpha, y - m_eff.y * alpha, ar, ag, ab);
            sample_rgb(rgb_b, x + m_eff.x * (1.0f - alpha), y + m_eff.y * (1.0f - alpha), br, bg, bb);

            // Luma consistency guard against ghosting
            float la = 0.299f * ar + 0.587f * ag + 0.114f * ab;
            float lb = 0.299f * br + 0.587f * bg + 0.114f * bb;
            float w_b = alpha;
            if (std::fabs(la - lb) > 85.0f && warp_conf < 0.7f) {
                w_b = (alpha >= 0.5f) ? 1.0f : 0.0f;
            }
            float w_a = 1.0f - w_b;
            size_t oi = pi * 3;
            out[oi + 0] = static_cast<uint8_t>(std::clamp(ar * w_a + br * w_b, 0.0f, 255.0f));
            out[oi + 1] = static_cast<uint8_t>(std::clamp(ag * w_a + bg * w_b, 0.0f, 255.0f));
            out[oi + 2] = static_cast<uint8_t>(std::clamp(ab * w_a + bb * w_b, 0.0f, 255.0f));
        }
    }
    return out;
}

inline bool render_scene_preview_grid(const Scene& sc, const std::string& out_path,
                                      int tile_w = 320, int tile_h = 240, int samples = 8, int bounces = 4) {
    Vec3 ctr = sc.scene_bounds.center();
    float diag = std::max(5.0f, length(sc.scene_bounds.extent()));
    float dist = diag * 1.45f;
    float aspect = static_cast<float>(tile_w) / static_cast<float>(tile_h);
    struct View { const char* label; Vec3 eye; Vec3 up; };
    View views[4] = {
        {"FRONT",     ctr + Vec3(0, diag * 0.14f, dist),                   {0, 1, 0}},
        {"SIDE",      ctr + Vec3(dist, diag * 0.14f, 0),                   {0, 1, 0}},
        {"TOP",       ctr + Vec3(0, dist * 1.15f, diag * 0.06f),           {0, 0, -1}},
        {"ISOMETRIC", ctr + Vec3(dist * 0.72f, dist * 0.56f, dist * 0.72f), {0, 1, 0}}
    };
    RenderSettings cfg;
    cfg.width = tile_w;
    cfg.height = tile_h;
    cfg.samples = samples;
    cfg.max_bounces = bounces;
    cfg.denoise = true;
    int full_w = tile_w * 2, full_h = tile_h * 2;
    std::vector<uint8_t> canvas(static_cast<size_t>(full_w) * full_h * 3, 20);
    for (int v = 0; v < 4; ++v) {
        Camera cam;
        cam.look_at(views[v].eye, ctr, views[v].up, 38.0f, aspect);
        auto tile = render_scene_rgb(sc, cam, cfg);
        int ox = (v % 2) * tile_w, oy = (v / 2) * tile_h;
        for (int y = 0; y < tile_h; ++y) {
            std::memcpy(&canvas[(static_cast<size_t>(oy + y) * full_w + ox) * 3],
                        &tile[static_cast<size_t>(y) * tile_w * 3],
                        static_cast<size_t>(tile_w) * 3);
        }
        draw_rect_blend(canvas, full_w, full_h, ox + 10, oy + 10, 118, 24, 15, 17, 22, 0.78f);
        draw_text_rgb(canvas, full_w, full_h, ox + 18, oy + 16, views[v].label, 2, 245, 148, 38);
    }
    return write_png(out_path, full_w, full_h, 3, canvas.data());
}

// Render real keyframe/physics/fluid/LBS animated scene to H.264 MP4 (pipelined writer + motion-vector frame-gen)
inline bool render_scene_video_mp4(Scene& sc, const std::string& out_path,
                                   int width = 640, int height = 360, int frames = 48,
                                   int fps = 24, int samples = 4, int bounces = 4,
                                   const std::string& audio_path = "",
                                   float override_aperture = -1.0f, float override_focus = -1.0f,
                                   float override_shutter_span = -1.0f,
                                   const RenderSettings* opt_cfg = nullptr) {
    // Enforce even dimensions required by yuv420p H.264 and guard against SIGPIPE crashes
    width = std::max(2, width & ~1);
    height = std::max(2, height & ~1);
    std::signal(SIGPIPE, SIG_IGN);

    int pipe_fd[2];
    if (pipe(pipe_fd) != 0) return false;
    pid_t pid = fork();
    if (pid < 0) { close(pipe_fd[0]); close(pipe_fd[1]); return false; }

    if (pid == 0) {
        dup2(pipe_fd[0], STDIN_FILENO);
        close(pipe_fd[0]);
        close(pipe_fd[1]);
        int devnull = open("/dev/null", O_WRONLY);
        if (devnull >= 0) {
            dup2(devnull, STDOUT_FILENO);
            dup2(devnull, STDERR_FILENO);
            close(devnull);
        }
        std::string size_arg = std::to_string(width) + "x" + std::to_string(height);
        std::string fps_arg = std::to_string(fps);
        std::vector<char*> argv_vec = {
            const_cast<char*>("ffmpeg"),
            const_cast<char*>("-y"),
            const_cast<char*>("-f"), const_cast<char*>("rawvideo"),
            const_cast<char*>("-pix_fmt"), const_cast<char*>("rgb24"),
            const_cast<char*>("-s"), const_cast<char*>(size_arg.c_str()),
            const_cast<char*>("-r"), const_cast<char*>(fps_arg.c_str()),
            const_cast<char*>("-i"), const_cast<char*>("-")
        };
        if (!audio_path.empty()) {
            argv_vec.push_back(const_cast<char*>("-i"));
            argv_vec.push_back(const_cast<char*>(audio_path.c_str()));
        }
        argv_vec.push_back(const_cast<char*>("-c:v"));
        argv_vec.push_back(const_cast<char*>("libx264"));
        argv_vec.push_back(const_cast<char*>("-pix_fmt"));
        argv_vec.push_back(const_cast<char*>("yuv420p"));
        argv_vec.push_back(const_cast<char*>("-preset"));
        argv_vec.push_back(const_cast<char*>("fast"));
        argv_vec.push_back(const_cast<char*>("-crf"));
        argv_vec.push_back(const_cast<char*>("17"));
        if (!audio_path.empty()) {
            argv_vec.push_back(const_cast<char*>("-af"));
            argv_vec.push_back(const_cast<char*>("apad"));
            argv_vec.push_back(const_cast<char*>("-c:a"));
            argv_vec.push_back(const_cast<char*>("aac"));
            argv_vec.push_back(const_cast<char*>("-b:a"));
            argv_vec.push_back(const_cast<char*>("192k"));
            argv_vec.push_back(const_cast<char*>("-shortest"));
        }
        argv_vec.push_back(const_cast<char*>("-movflags"));
        argv_vec.push_back(const_cast<char*>("+faststart"));
        argv_vec.push_back(const_cast<char*>(out_path.c_str()));
        argv_vec.push_back(nullptr);

        execvp("ffmpeg", argv_vec.data());
        _exit(127);
    }

    close(pipe_fd[0]);
    RenderSettings cfg = opt_cfg ? *opt_cfg : RenderSettings{};
    cfg.width = width;
    cfg.height = height;
    cfg.samples = samples;
    cfg.max_bounces = bounces;
    int fg_step = std::clamp(cfg.frame_gen, 1, 3);
    if (frames < 3) fg_step = 1;

    // Async pipelined background FFmpeg writer thread (keeps CPU 100% busy rendering next keyframe)
    std::mutex q_mtx;
    std::condition_variable q_cv;
    std::deque<std::vector<uint8_t>> q_frames;
    bool q_done = false;
    bool write_ok = true;

    std::thread writer([&]() {
        while (true) {
            std::vector<uint8_t> frame;
            {
                std::unique_lock<std::mutex> lk(q_mtx);
                q_cv.wait(lk, [&]() { return !q_frames.empty() || q_done; });
                if (q_frames.empty() && q_done) break;
                frame = std::move(q_frames.front());
                q_frames.pop_front();
            }
            q_cv.notify_all();
            size_t total = frame.size();
            size_t sent = 0;
            while (sent < total) {
                ssize_t n = write(pipe_fd[1], frame.data() + sent, total - sent);
                if (n <= 0) {
                    std::lock_guard<std::mutex> lk(q_mtx);
                    write_ok = false;
                    break;
                }
                sent += static_cast<size_t>(n);
            }
        }
    });

    auto enqueue_frame = [&](std::vector<uint8_t>&& img) -> bool {
        std::unique_lock<std::mutex> lk(q_mtx);
        q_cv.wait(lk, [&]() { return q_frames.size() < 4 || !write_ok; });
        if (!write_ok) return false;
        q_frames.push_back(std::move(img));
        q_cv.notify_all();
        return true;
    };

    TemporalHistory hist;
    raster_detail::ShadowCache sm_cache;
    auto t_start = std::chrono::steady_clock::now();

    if (fg_step <= 1) {
        for (int f = 0; f < frames; ++f) {
            float t = (frames <= 1) ? 0.0f : (sc.duration_sec * static_cast<float>(f) / static_cast<float>(frames - 1));
            auto rgb = render_scene_cinema_rgb(sc, t, cfg, override_aperture, override_focus,
                                               override_shutter_span, &hist, nullptr, nullptr, &sm_cache);
            if (!enqueue_frame(std::move(rgb))) break;

            double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
            double avg_ms = (elapsed * 1000.0) / static_cast<double>(f + 1);
            double eta = (avg_ms * (frames - 1 - f)) / 1000.0;
            std::fprintf(stderr, "\rAXM [frame %d/%d] %d%% | %.0f ms/f | ETA %.1fs   ",
                         f + 1, frames, ((f + 1) * 100) / std::max(1, frames), avg_ms, eta);
            std::fflush(stderr);
        }
    } else {
        std::vector<int> key_indices;
        for (int f = 0; f < frames; f += fg_step) key_indices.push_back(f);
        if (key_indices.back() != frames - 1) key_indices.push_back(frames - 1);

        std::vector<uint8_t> prev_rgb;
        std::vector<float> prev_depth;
        int prev_f = 0;
        for (size_t ki = 0; ki < key_indices.size(); ++ki) {
            int f = key_indices[ki];
            float t = (frames <= 1) ? 0.0f : (sc.duration_sec * static_cast<float>(f) / static_cast<float>(frames - 1));
            std::vector<Vec2> mv_px;
            auto cur_rgb = render_scene_cinema_rgb(sc, t, cfg, override_aperture, override_focus,
                                                   override_shutter_span, &hist, nullptr, &mv_px, &sm_cache);
            std::vector<float> cur_depth = hist.prev_depth;
            if (ki == 0) {
                std::vector<uint8_t> copy_rgb = cur_rgb;
                if (!enqueue_frame(std::move(copy_rgb))) break;
            } else {
                int gap = f - prev_f;
                for (int m = 1; m < gap; ++m) {
                    float alpha = static_cast<float>(m) / static_cast<float>(gap);
                    auto interp = synthesize_interpolated_frame(prev_rgb, cur_rgb, mv_px, width, height, alpha,
                                                                prev_depth.empty() ? nullptr : &prev_depth,
                                                                cur_depth.empty() ? nullptr : &cur_depth);
                    if (!enqueue_frame(std::move(interp))) break;
                }
                std::vector<uint8_t> copy_rgb = cur_rgb;
                if (!enqueue_frame(std::move(copy_rgb))) break;
            }
            prev_rgb = std::move(cur_rgb);
            prev_depth = std::move(cur_depth);
            prev_f = f;

            double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
            double avg_kf_ms = (elapsed * 1000.0) / static_cast<double>(ki + 1);
            double eta = (avg_kf_ms * (key_indices.size() - 1 - ki)) / 1000.0;
            std::fprintf(stderr, "\rAXM [frame %d/%d] %d%% | %.0f ms/kf (x%d fg) | ETA %.1fs   ",
                         f + 1, frames, ((f + 1) * 100) / std::max(1, frames), avg_kf_ms, fg_step, eta);
            std::fflush(stderr);
        }
    }
    std::fprintf(stderr, "\n");

    {
        std::lock_guard<std::mutex> lk(q_mtx);
        q_done = true;
    }
    q_cv.notify_all();
    writer.join();

    close(pipe_fd[1]);
    int status = 0;
    waitpid(pid, &status, 0);
    return write_ok && WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

// =====================================================================
// v9.0 Multi-Channel AOV Exporter (diffuse, glossy, emission, depth, normal, object_id, motion)
// =====================================================================
inline std::vector<std::string> export_scene_aovs(Scene& sc, float t_sec, const RenderSettings& cfg,
                                                  const std::string& aov_csv, const std::string& out_prefix) {
    std::vector<std::string> written;
    if (aov_csv.empty()) return written;
    sc.evaluate_at_time(t_sec);
    int w = std::max(64, cfg.width);
    int h = std::max(64, cfg.height);
    float aspect = static_cast<float>(w) / static_cast<float>(h);
    Camera cam = make_scene_camera(sc, t_sec, aspect);
    SceneSlice sl = capture_scene_slice(sc, cam);

    // Build list of requested channels
    std::vector<std::string> channels;
    std::string cur;
    for (char c : aov_csv) {
        if (c == ',') {
            if (!cur.empty()) { channels.push_back(cur); cur.clear(); }
        } else if (!std::isspace(static_cast<unsigned char>(c))) {
            cur.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
        }
    }
    if (!cur.empty()) channels.push_back(cur);

    size_t np = static_cast<size_t>(w) * h;
    std::vector<Vec3> diffuse(np, {0, 0, 0}), glossy(np, {0, 0, 0}), emission(np, {0, 0, 0});
    std::vector<Vec3> norm_buf(np, {0, 1, 0});
    std::vector<float> depth_buf(np, 1e6f);
    std::vector<int> oid_buf(np, -1);
    std::vector<Vec2> motion_buf(np, {0, 0});

    Camera prev_cam = make_scene_camera(sc, std::max(0.0f, t_sec - (1.0f / std::max(1, sc.fps))), aspect);
    Vec3 sun_l = normalize(sc.sun_dir);
    float min_d = 1e6f, max_d = 0.0f;

    #pragma omp parallel for schedule(static)
    for (int py = 0; py < h; ++py) {
        float v = 1.0f - (py + 0.5f) / static_cast<float>(h);
        for (int px = 0; px < w; ++px) {
            float u = (px + 0.5f) / static_cast<float>(w);
            size_t idx = static_cast<size_t>(py) * w + px;
            Ray r = cam.get_ray(u, v);
            SceneHit sh;
            if (sc.trace_ray(r, 1e5f, sh) && sh.obj_idx >= 0) {
                const auto& obj = sc.objects[sh.obj_idx];
                const auto& mat = obj.mesh.mat;
                EvaluatedSurface surf = evaluate_material_texture(&sc.tex_cache, mat, sh.local_point, sh.uv, sh.world_normal);
                Vec3 n = surf.normal;
                if (dot(r.dir, n) > 0.0f) n = -n;
                Vec3 view = -r.dir;
                float ndl = std::max(0.0f, dot(n, sun_l));
                Vec3 hv = normalize(view + sun_l);
                float ndh = std::max(0.0f, dot(n, hv));
                float spec_pow = std::pow(ndh, std::max(4.0f, (1.0f - surf.roughness) * 96.0f));
                diffuse[idx] = clamp01(surf.albedo * (1.0f - mat.metallic) * (0.2f + 0.85f * ndl));
                Vec3 f0 = lerp(Vec3(0.04f, 0.04f, 0.04f), surf.albedo, mat.metallic);
                glossy[idx] = clamp01(f0 * spec_pow * (1.2f - surf.roughness * 0.7f));
                emission[idx] = clamp01(mat.emission * obj.cur_emission_strength);
                norm_buf[idx] = n;
                depth_buf[idx] = sh.t;
                oid_buf[idx] = sh.obj_idx;
                float pu = 0.0f, pv = 0.0f, pd = 0.0f;
                if (prev_cam.project_world_to_uv(sh.world_point, pu, pv, pd)) {
                    motion_buf[idx] = {(u - pu) * 8.0f, (v - pv) * 8.0f};
                }
            } else if (sc.show_floor && std::fabs(r.dir.y) > 1e-5f) {
                float tf = (sc.floor_y - r.origin.y) / r.dir.y;
                if (tf > 1e-3f && tf < 1e4f) {
                    Vec3 fp = r.origin + r.dir * tf;
                    diffuse[idx] = clamp01(sc.floor_color * (0.25f + 0.75f * std::max(0.0f, sun_l.y)));
                    norm_buf[idx] = {0, 1, 0};
                    depth_buf[idx] = tf;
                    oid_buf[idx] = -2;
                    float pu = 0.0f, pv = 0.0f, pd = 0.0f;
                    if (prev_cam.project_world_to_uv(fp, pu, pv, pd)) {
                        motion_buf[idx] = {(u - pu) * 8.0f, (v - pv) * 8.0f};
                    }
                }
            }
        }
    }
    for (float d : depth_buf) {
        if (d < 1e5f) { min_d = std::min(min_d, d); max_d = std::max(max_d, d); }
    }
    float d_span = std::max(1e-3f, max_d - min_d);

    auto write_buf = [&](const std::string& ch, const std::vector<uint8_t>& rgb) {
        std::string p = out_prefix + "_" + ch + ".png";
        if (write_png(p, w, h, 3, rgb.data())) written.push_back(p);
    };
    auto to_u8 = [](float x) -> uint8_t {
        return static_cast<uint8_t>(std::clamp(static_cast<int>(std::lround(std::clamp(x, 0.0f, 1.0f) * 255.0f)), 0, 255));
    };

    for (const auto& ch : channels) {
        std::vector<uint8_t> rgb(np * 3, 0);
        if (ch == "diffuse") {
            for (size_t i = 0; i < np; ++i) { rgb[i*3+0] = to_u8(diffuse[i].x); rgb[i*3+1] = to_u8(diffuse[i].y); rgb[i*3+2] = to_u8(diffuse[i].z); }
        } else if (ch == "glossy") {
            for (size_t i = 0; i < np; ++i) { rgb[i*3+0] = to_u8(glossy[i].x); rgb[i*3+1] = to_u8(glossy[i].y); rgb[i*3+2] = to_u8(glossy[i].z); }
        } else if (ch == "emission") {
            for (size_t i = 0; i < np; ++i) { rgb[i*3+0] = to_u8(emission[i].x); rgb[i*3+1] = to_u8(emission[i].y); rgb[i*3+2] = to_u8(emission[i].z); }
        } else if (ch == "depth") {
            for (size_t i = 0; i < np; ++i) {
                uint8_t dv = depth_buf[i] < 1e5f ? to_u8(1.0f - (depth_buf[i] - min_d) / d_span) : 0;
                rgb[i*3+0] = rgb[i*3+1] = rgb[i*3+2] = dv;
            }
        } else if (ch == "normal") {
            for (size_t i = 0; i < np; ++i) {
                rgb[i*3+0] = to_u8(norm_buf[i].x * 0.5f + 0.5f);
                rgb[i*3+1] = to_u8(norm_buf[i].y * 0.5f + 0.5f);
                rgb[i*3+2] = to_u8(norm_buf[i].z * 0.5f + 0.5f);
            }
        } else if (ch == "object_id") {
            for (size_t i = 0; i < np; ++i) {
                if (oid_buf[i] >= 0) {
                    uint32_t h_id = static_cast<uint32_t>(oid_buf[i] + 1) * 2654435761u;
                    rgb[i*3+0] = static_cast<uint8_t>(60 + ((h_id >> 0) & 0x7Fu) * 195u / 127u);
                    rgb[i*3+1] = static_cast<uint8_t>(60 + ((h_id >> 8) & 0x7Fu) * 195u / 127u);
                    rgb[i*3+2] = static_cast<uint8_t>(60 + ((h_id >> 16) & 0x7Fu) * 195u / 127u);
                } else if (oid_buf[i] == -2) {
                    rgb[i*3+0] = 40; rgb[i*3+1] = 48; rgb[i*3+2] = 58;
                }
            }
        } else if (ch == "motion") {
            for (size_t i = 0; i < np; ++i) {
                rgb[i*3+0] = to_u8(motion_buf[i].x * 0.5f + 0.5f);
                rgb[i*3+1] = to_u8(motion_buf[i].y * 0.5f + 0.5f);
                rgb[i*3+2] = 128;
            }
        } else {
            continue;
        }
        write_buf(ch, rgb);
    }
    return written;
}

} // namespace axm

#endif
