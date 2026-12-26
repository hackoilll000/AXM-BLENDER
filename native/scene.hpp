#ifndef AXM_SCENE_HPP
#define AXM_SCENE_HPP

#include "math3d.hpp"
#include "mesh.hpp"
#include "bvh.hpp"
#include "dsl.hpp"
#include "anim.hpp"
#include "scene_json.hpp"
#include <vector>
#include <string>
#include <unordered_map>
#include <cmath>
#include <algorithm>
#include <limits>

namespace axm {

// =====================================================================
// Procedural 3D Textures (object-space, zero external bitmap files)
// =====================================================================
namespace tex_detail {

inline float hash31(int x, int y, int z) {
    uint32_t h = static_cast<uint32_t>(x) * 374761393u +
                 static_cast<uint32_t>(y) * 668265263u +
                 static_cast<uint32_t>(z) * 2147483647u;
    h = (h ^ (h >> 13u)) * 1274126177u;
    h = h ^ (h >> 16u);
    return (h & 0xFFFFFFu) / static_cast<float>(0x1000000u);
}

inline float value_noise_3d(const Vec3& p) {
    int ix = static_cast<int>(std::floor(p.x));
    int iy = static_cast<int>(std::floor(p.y));
    int iz = static_cast<int>(std::floor(p.z));
    float fx = p.x - ix, fy = p.y - iy, fz = p.z - iz;
    float ux = fx * fx * (3.0f - 2.0f * fx);
    float uy = fy * fy * (3.0f - 2.0f * fy);
    float uz = fz * fz * (3.0f - 2.0f * fz);

    auto l = [](float a, float b, float t) { return a + (b - a) * t; };
    float c000 = hash31(ix, iy, iz),     c100 = hash31(ix + 1, iy, iz);
    float c010 = hash31(ix, iy + 1, iz), c110 = hash31(ix + 1, iy + 1, iz);
    float c001 = hash31(ix, iy, iz + 1), c101 = hash31(ix + 1, iy, iz + 1);
    float c011 = hash31(ix, iy + 1, iz + 1), c111 = hash31(ix + 1, iy + 1, iz + 1);
    return l(
        l(l(c000, c100, ux), l(c010, c110, ux), uy),
        l(l(c001, c101, ux), l(c011, c111, ux), uy),
        uz
    );
}

inline float fbm_3d(const Vec3& p, int octaves = 4) {
    float sum = 0.0f, amp = 0.5f, freq = 1.0f;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * value_noise_3d(p * freq);
        freq *= 2.05f;
        amp *= 0.5f;
    }
    return sum;
}

} // namespace tex_detail

struct EvaluatedSurface {
    Vec3 albedo;
    float roughness;
    Vec3 normal;
};

inline EvaluatedSurface evaluate_material_texture(const Material& mat, const Vec3& local_p, const Vec3& world_n) {
    EvaluatedSurface out{mat.albedo, mat.roughness, world_n};
    if (mat.texture == "none" || mat.texture.empty()) return out;

    Vec3 p = local_p * std::max(0.05f, mat.texture_scale);

    if (mat.texture == "wood") {
        float n = tex_detail::fbm_3d(p * 0.6f, 4);
        float rings = 0.5f + 0.5f * std::sin((std::hypot(p.x, p.z) * 3.5f + n * 5.0f));
        Vec3 dark = mat.albedo * 0.42f;
        Vec3 light = mat.albedo * 1.18f;
        out.albedo = clamp01(lerp(dark, light, rings));
        out.roughness = std::clamp(mat.roughness + (1.0f - rings) * 0.16f, 0.08f, 0.95f);
    } else if (mat.texture == "brushed_metal") {
        float streak = tex_detail::value_noise_3d(Vec3(p.x * 1.5f, p.y * 28.0f, p.z * 28.0f));
        float f = 0.86f + streak * 0.28f;
        out.albedo = clamp01(mat.albedo * f);
        out.roughness = std::clamp(mat.roughness + (streak - 0.5f) * 0.14f, 0.05f, 0.85f);
    } else if (mat.texture == "carbon_fiber") {
        float u = p.x * 4.0f, v = p.z * 4.0f + p.y * 2.0f;
        int iu = static_cast<int>(std::floor(u));
        int iv = static_cast<int>(std::floor(v));
        float fu = u - iu, fv = v - iv;
        bool weave = ((iu + iv) & 1) == 0;
        float shade = weave ? (0.45f + 0.55f * std::sin(fu * static_cast<float>(PI)))
                            : (0.45f + 0.55f * std::sin(fv * static_cast<float>(PI)));
        out.albedo = clamp01(mat.albedo * (0.5f + shade * 0.8f));
        out.roughness = std::clamp(weave ? mat.roughness : mat.roughness + 0.14f, 0.06f, 0.7f);
    } else if (mat.texture == "marble") {
        float n = tex_detail::fbm_3d(p * 0.5f, 5);
        float vein = std::pow(std::fabs(std::sin((p.x + p.y * 0.7f + p.z * 0.4f) * 0.8f + n * 4.5f)), 0.35f);
        out.albedo = clamp01(lerp(mat.albedo * 0.35f, mat.albedo, vein));
        out.roughness = std::clamp(mat.roughness + (1.0f - vein) * 0.08f, 0.04f, 0.6f);
    } else if (mat.texture == "concrete") {
        float n = tex_detail::fbm_3d(p * 1.4f, 5);
        float speck = tex_detail::value_noise_3d(p * 9.0f);
        out.albedo = clamp01(mat.albedo * (0.72f + n * 0.45f + (speck - 0.5f) * 0.12f));
        out.roughness = std::clamp(0.68f + n * 0.25f, 0.45f, 0.98f);
    } else if (mat.texture == "checker") {
        int ix = static_cast<int>(std::floor(p.x));
        int iy = static_cast<int>(std::floor(p.y));
        int iz = static_cast<int>(std::floor(p.z));
        bool light = ((ix + iy + iz) & 1) == 0;
        out.albedo = light ? mat.albedo : (mat.albedo * 0.25f);
    } else if (mat.texture == "noise_bump") {
        float n = tex_detail::fbm_3d(p * 2.0f, 4);
        out.albedo = clamp01(mat.albedo * (0.85f + n * 0.3f));
    }

    if (mat.bump_strength > 1e-4f || mat.texture == "noise_bump" || mat.texture == "concrete" || mat.texture == "brushed_metal") {
        float bs = mat.bump_strength > 0.0f ? mat.bump_strength : (mat.texture == "noise_bump" ? 0.18f : 0.06f);
        float eps = 0.08f;
        float n0 = tex_detail::fbm_3d(p * 2.2f, 3);
        float nx = tex_detail::fbm_3d((p + Vec3(eps, 0, 0)) * 2.2f, 3) - n0;
        float ny = tex_detail::fbm_3d((p + Vec3(0, eps, 0)) * 2.2f, 3) - n0;
        float nz = tex_detail::fbm_3d((p + Vec3(0, 0, eps)) * 2.2f, 3) - n0;
        out.normal = normalize(world_n - Vec3(nx, ny, nz) * (bs / eps * 0.08f));
    }
    return out;
}

// =====================================================================
// Lights, Fog, Camera, and Scene Graph Objects
// =====================================================================
enum class LightType { AreaRect, Point, Spot, Sun, StudioHDRI };

struct SceneLight {
    std::string name = "Light";
    LightType type = LightType::AreaRect;
    Vec3 position{40, 60, 40};
    Vec3 direction{-0.5f, -0.7f, -0.5f};
    Vec3 color{1.0f, 0.94f, 0.86f};
    float intensity = 3.5f;
    float radius = 12.0f;       // soft shadow radius for area/sun
    float spot_angle_deg = 35.0f;
    float width = 20.0f;        // area_rect size
    float height = 20.0f;
};

struct FogSettings {
    bool enabled = false;
    Vec3 color{0.08f, 0.10f, 0.14f};
    float density = 0.004f;
};

struct SceneCameraConfig {
    Vec3 eye{60, 42, 72};
    Vec3 target{0, 12, 0};
    Vec3 up{0, 1, 0};
    float fov_deg = 38.0f;
    CameraAnim anim;
};

struct SceneObject {
    std::string name = "Object";
    std::string parent; // empty = world root
    int parent_idx = -1;
    std::vector<int> children;

    std::string dsl;
    Mesh mesh;
    BVH blas;
    TopologyReport topo;

    Vec3 pos{0, 0, 0};
    Vec3 rot_deg{0, 0, 0};
    Vec3 scale{1, 1, 1};
    ObjectAnim anim;

    // Evaluated world transform for the current frame
    Vec3 cur_pos{0, 0, 0};
    Vec3 cur_rot{0, 0, 0};
    Vec3 cur_scale{1, 1, 1};
    float cur_emission_strength = 0.0f;
    Mat4 world_mat;
    Mat4 inv_world_mat;
    AABB world_bounds;
    bool visible = true;
};

struct TLASNode {
    AABB bounds;
    int left_or_first = 0;
    int count = 0;
};

struct SceneHit {
    bool hit = false;
    float t = std::numeric_limits<float>::infinity();
    float u = 0.0f, v = 0.0f;
    int obj_idx = -1;
    int tri_idx = -1;
    Vec3 world_point;
    Vec3 local_point;
    Vec3 world_normal;
};

struct Scene {
    std::string name = "AXM_Scene";
    int fps = 24;
    float duration_sec = 2.0f;
    float floor_y = 0.0f;
    bool show_floor = true;
    Vec3 floor_color{0.11f, 0.12f, 0.15f};
    FogSettings fog;
    SceneCameraConfig camera;
    std::vector<SceneLight> lights;
    std::vector<SceneObject> objects;
    std::unordered_map<std::string, int> name_to_idx;

    // TLAS acceleration structure over per-object BLAS instances
    std::vector<TLASNode> tlas_nodes;
    std::vector<int> tlas_order;
    AABB scene_bounds;

    void finalize_hierarchy_and_blas() {
        name_to_idx.clear();
        for (size_t i = 0; i < objects.size(); ++i) {
            name_to_idx[objects[i].name] = static_cast<int>(i);
            objects[i].children.clear();
            objects[i].parent_idx = -1;
        }
        for (size_t i = 0; i < objects.size(); ++i) {
            auto& o = objects[i];
            if (!o.parent.empty() && name_to_idx.count(o.parent) && name_to_idx[o.parent] != static_cast<int>(i)) {
                o.parent_idx = name_to_idx[o.parent];
                objects[o.parent_idx].children.push_back(static_cast<int>(i));
            }
            o.topo = check_topology(o.mesh);
            o.blas.build(o.mesh);
        }
        evaluate_at_time(0.0f);
    }

    void evaluate_at_time(float t_sec) {
        int n = static_cast<int>(objects.size());
        std::vector<uint8_t> done(n, 0);

        auto solve = [&](auto& self, int idx, int depth) -> void {
            if (done[idx] || depth > 32) return;
            auto& o = objects[idx];
            o.cur_pos = o.anim.pos.evaluate(t_sec, o.pos);
            o.cur_rot = o.anim.rot.evaluate(t_sec, o.rot_deg);
            o.cur_scale = o.anim.scale.evaluate(t_sec, o.scale);
            o.cur_emission_strength = o.anim.emission_strength.evaluate(t_sec, o.mesh.mat.emission_strength);

            Mat4 local = Mat4::from_trs(o.cur_pos, o.cur_rot, o.cur_scale);
            if (o.parent_idx >= 0) {
                self(self, o.parent_idx, depth + 1);
                o.world_mat = objects[o.parent_idx].world_mat * local;
            } else {
                o.world_mat = local;
            }
            o.inv_world_mat = o.world_mat.inverse_affine();
            o.world_bounds = o.world_mat.transform_aabb(o.mesh.bounds);
            done[idx] = 1;
        };

        for (int i = 0; i < n; ++i) solve(solve, i, 0);
        rebuild_tlas();
    }

    void rebuild_tlas() {
        tlas_nodes.clear();
        tlas_order.clear();
        scene_bounds = AABB{};
        for (int i = 0; i < static_cast<int>(objects.size()); ++i) {
            if (!objects[i].visible || objects[i].mesh.tris.empty()) continue;
            tlas_order.push_back(i);
            scene_bounds.expand(objects[i].world_bounds);
        }
        if (tlas_order.empty()) return;
        tlas_nodes.reserve(tlas_order.size() * 2 + 1);
        tlas_nodes.emplace_back();
        build_tlas_node(0, 0, static_cast<int>(tlas_order.size()));
    }

    bool trace_ray(const Ray& wr, float tmax, SceneHit& best) const {
        best.hit = false;
        best.t = tmax;
        if (tlas_nodes.empty()) return false;

        int stack[64];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0) {
            const TLASNode& node = tlas_nodes[stack[--sp]];
            float bt = 0.0f;
            if (!node.bounds.hit_dist(wr, 1e-4f, best.t, bt)) continue;
            if (node.count > 0) {
                for (int i = 0; i < node.count; ++i) {
                    int oid = tlas_order[node.left_or_first + i];
                    const SceneObject& obj = objects[oid];
                    // Transform world ray into object local space (preserve ray dir scale so t is true world distance!)
                    Vec3 lo = obj.inv_world_mat.transform_point(wr.origin);
                    Vec3 ld_raw = obj.inv_world_mat.transform_vector(wr.dir);
                    float ld_len = length(ld_raw);
                    if (ld_len < 1e-8f) continue;
                    Ray lr(lo, ld_raw / ld_len);
                    float local_tmax = best.t * ld_len;

                    HitRecord hr;
                    if (obj.blas.trace_ray(lr, local_tmax, hr)) {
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
                            best.world_normal = obj.inv_world_mat.transform_normal_from_inv(hr.normal);
                        }
                    }
                }
            } else {
                int left = node.left_or_first;
                stack[sp++] = left + 1;
                stack[sp++] = left;
            }
        }
        return best.hit;
    }

    bool trace_shadow(const Ray& wr, float tmax) const {
        if (tlas_nodes.empty()) return false;
        int stack[64];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0) {
            const TLASNode& node = tlas_nodes[stack[--sp]];
            if (!node.bounds.hit(wr, 1e-4f, tmax)) continue;
            if (node.count > 0) {
                for (int i = 0; i < node.count; ++i) {
                    const SceneObject& obj = objects[tlas_order[node.left_or_first + i]];
                    // Glass/transmissive objects cast minimal hard shadows
                    if (obj.mesh.mat.transmission > 0.7f) continue;
                    Vec3 lo = obj.inv_world_mat.transform_point(wr.origin);
                    Vec3 ld_raw = obj.inv_world_mat.transform_vector(wr.dir);
                    float ld_len = length(ld_raw);
                    if (ld_len < 1e-8f) continue;
                    Ray lr(lo, ld_raw / ld_len);
                    if (obj.blas.trace_shadow(lr, tmax * ld_len)) return true;
                }
            } else {
                int left = node.left_or_first;
                stack[sp++] = left + 1;
                stack[sp++] = left;
            }
        }
        return false;
    }

private:
    void build_tlas_node(int nid, int first, int count) {
        AABB total, cb;
        for (int i = 0; i < count; ++i) {
            const AABB& b = objects[tlas_order[first + i]].world_bounds;
            total.expand(b);
            cb.expand(b.center());
        }
        tlas_nodes[nid].bounds = total;
        if (count <= 2) {
            tlas_nodes[nid].left_or_first = first;
            tlas_nodes[nid].count = count;
            return;
        }
        int axis = cb.longest_axis();
        int mid = first + count / 2;
        std::nth_element(tlas_order.begin() + first, tlas_order.begin() + mid, tlas_order.begin() + first + count,
            [&](int a, int b) {
                return objects[a].world_bounds.center()[axis] < objects[b].world_bounds.center()[axis];
            });
        int left = static_cast<int>(tlas_nodes.size());
        tlas_nodes.emplace_back();
        tlas_nodes.emplace_back();
        tlas_nodes[nid].left_or_first = left;
        tlas_nodes[nid].count = 0;
        build_tlas_node(left, first, mid - first);
        build_tlas_node(left + 1, mid, first + count - mid);
    }
};

// =====================================================================
// Automated Interpenetration / Collision Check across Animation Frames
// =====================================================================
struct CollisionEvent {
    int frame = 0;
    float time_sec = 0.0f;
    std::string obj_a;
    std::string obj_b;
    Vec3 overlap_size;
};

inline bool aabb_overlaps_strict(const AABB& a, const AABB& b, float tol = 0.02f) {
    return (a.bmax.x - tol > b.bmin.x && a.bmin.x + tol < b.bmax.x) &&
           (a.bmax.y - tol > b.bmin.y && a.bmin.y + tol < b.bmax.y) &&
           (a.bmax.z - tol > b.bmin.z && a.bmin.z + tol < b.bmax.z);
}

inline std::vector<CollisionEvent> check_scene_collisions(Scene& scene, int sample_frames = 24, bool skip_parent_child = true) {
    std::vector<CollisionEvent> events;
    int n = static_cast<int>(scene.objects.size());
    int frames = std::max(1, sample_frames);

    for (int f = 0; f < frames; ++f) {
        float t = (frames == 1) ? 0.0f : (scene.duration_sec * static_cast<float>(f) / static_cast<float>(frames - 1));
        scene.evaluate_at_time(t);
        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                const auto& a = scene.objects[i];
                const auto& b = scene.objects[j];
                if (!a.visible || !b.visible) continue;
                if (skip_parent_child && (a.parent_idx == j || b.parent_idx == i)) continue;
                if (!aabb_overlaps_strict(a.world_bounds, b.world_bounds, 0.05f)) continue;

                // Narrow-phase check: sample world triangle overlap (stride if very high poly)
                bool hit = false;
                size_t step_a = std::max<size_t>(1, a.mesh.tris.size() / 96);
                size_t step_b = std::max<size_t>(1, b.mesh.tris.size() / 96);
                for (size_t ta = 0; ta < a.mesh.tris.size() && !hit; ta += step_a) {
                    const auto& tr_a = a.mesh.tris[ta];
                    Vec3d a0(a.world_mat.transform_point(a.mesh.verts[tr_a[0]]));
                    Vec3d a1(a.world_mat.transform_point(a.mesh.verts[tr_a[1]]));
                    Vec3d a2(a.world_mat.transform_point(a.mesh.verts[tr_a[2]]));
                    for (size_t tb = 0; tb < b.mesh.tris.size(); tb += step_b) {
                        const auto& tr_b = b.mesh.tris[tb];
                        Vec3d b0(b.world_mat.transform_point(b.mesh.verts[tr_b[0]]));
                        Vec3d b1(b.world_mat.transform_point(b.mesh.verts[tr_b[1]]));
                        Vec3d b2(b.world_mat.transform_point(b.mesh.verts[tr_b[2]]));
                        if (csg_detail::tri_tri_intersect_d(a0, a1, a2, b0, b1, b2)) {
                            hit = true;
                            break;
                        }
                    }
                }
                if (hit) {
                    Vec3 ov = vmin(a.world_bounds.bmax, b.world_bounds.bmax) - vmax(a.world_bounds.bmin, b.world_bounds.bmin);
                    events.push_back({f, t, a.name, b.name, ov});
                }
            }
        }
    }
    scene.evaluate_at_time(0.0f);
    return events;
}

// =====================================================================
// Scene File Loader (.axmscene / .json)
// =====================================================================
namespace scene_io_detail {

inline Vec3 read_vec3(const JsonValue& j, Vec3 def) {
    if (!j.is_arr() || j.arr.size() < 3) return def;
    return {j.arr[0].as_f(def.x), j.arr[1].as_f(def.y), j.arr[2].as_f(def.z)};
}

inline AnimTrack<Vec3> read_vec3_track(const JsonValue& j) {
    AnimTrack<Vec3> tr;
    if (!j.is_arr()) return tr;
    for (const auto& k : j.arr) {
        if (!k.is_obj()) continue;
        Keyframe<Vec3> kf;
        kf.time = k.get("t").as_f(k.get("time").as_f(0.0f));
        kf.value = read_vec3(k.get("v").is_arr() ? k.get("v") : k.get("value"), {0, 0, 0});
        kf.easing = parse_easing(k.get("ease").as_s(k.get("easing").as_s("ease_in_out")));
        tr.keys.push_back(kf);
    }
    tr.sort_keys();
    return tr;
}

inline AnimTrack<float> read_float_track(const JsonValue& j) {
    AnimTrack<float> tr;
    if (!j.is_arr()) return tr;
    for (const auto& k : j.arr) {
        if (!k.is_obj()) continue;
        Keyframe<float> kf;
        kf.time = k.get("t").as_f(k.get("time").as_f(0.0f));
        kf.value = k.get("v").is_num() ? k.get("v").as_f(0.0f) : k.get("value").as_f(0.0f);
        kf.easing = parse_easing(k.get("ease").as_s(k.get("easing").as_s("ease_in_out")));
        tr.keys.push_back(kf);
    }
    tr.sort_keys();
    return tr;
}

inline Material read_material(const JsonValue& jm, const std::string& obj_name) {
    Material m;
    m.name = obj_name + "_Mat";
    if (!jm.is_obj()) return m;
    if (jm.has("name")) m.name = jm.get("name").as_s(m.name);
    if (jm.has("albedo")) m.albedo = read_vec3(jm.get("albedo"), m.albedo);
    if (jm.has("metallic")) m.metallic = jm.get("metallic").as_f(m.metallic);
    if (jm.has("roughness")) m.roughness = jm.get("roughness").as_f(m.roughness);
    if (jm.has("clearcoat")) m.clearcoat = jm.get("clearcoat").as_f(m.clearcoat);
    if (jm.has("ior")) m.ior = jm.get("ior").as_f(m.ior);
    if (jm.has("transmission")) m.transmission = jm.get("transmission").as_f(m.transmission);
    if (jm.has("emission")) m.emission = read_vec3(jm.get("emission"), m.emission);
    if (jm.has("emission_strength")) m.emission_strength = jm.get("emission_strength").as_f(m.emission_strength);
    if (jm.has("texture")) m.texture = jm.get("texture").as_s("none");
    if (jm.has("texture_scale")) m.texture_scale = jm.get("texture_scale").as_f(1.0f);
    if (jm.has("bump_strength")) m.bump_strength = jm.get("bump_strength").as_f(0.0f);
    return m;
}

} // namespace scene_io_detail

inline Scene load_scene_from_file(const std::string& path) {
    JsonValue root = load_json_file(path);
    if (!root.is_obj()) throw std::runtime_error("Scene root must be a JSON object");

    Scene sc;
    sc.name = root.get("name").as_s("AXM_Scene");
    sc.fps = std::clamp(root.get("fps").as_i(24), 1, 120);
    sc.duration_sec = std::max(0.1f, root.get("duration").as_f(root.get("duration_sec").as_f(2.0f)));
    sc.floor_y = root.get("floor_y").as_f(0.0f);
    sc.show_floor = root.has("show_floor") ? root.get("show_floor").as_b(true) : true;
    if (root.has("floor_color")) sc.floor_color = scene_io_detail::read_vec3(root.get("floor_color"), sc.floor_color);

    if (root.has("fog") && root.get("fog").is_obj()) {
        const auto& jf = root.get("fog");
        sc.fog.enabled = jf.get("enabled").as_b(true);
        sc.fog.density = jf.get("density").as_f(0.004f);
        sc.fog.color = scene_io_detail::read_vec3(jf.get("color"), sc.fog.color);
    }

    if (root.has("camera") && root.get("camera").is_obj()) {
        const auto& jc = root.get("camera");
        sc.camera.eye = scene_io_detail::read_vec3(jc.get("eye"), sc.camera.eye);
        sc.camera.target = scene_io_detail::read_vec3(jc.get("target"), sc.camera.target);
        sc.camera.up = scene_io_detail::read_vec3(jc.get("up"), sc.camera.up);
        sc.camera.fov_deg = jc.get("fov").as_f(jc.get("fov_deg").as_f(38.0f));
        if (jc.has("anim") && jc.get("anim").is_obj()) {
            const auto& ja = jc.get("anim");
            sc.camera.anim.eye = scene_io_detail::read_vec3_track(ja.get("eye"));
            sc.camera.anim.target = scene_io_detail::read_vec3_track(ja.get("target"));
            sc.camera.anim.fov = scene_io_detail::read_float_track(ja.get("fov"));
        }
    }

    if (root.has("lights") && root.get("lights").is_arr()) {
        for (const auto& jl : root.get("lights").arr) {
            if (!jl.is_obj()) continue;
            SceneLight l;
            l.name = jl.get("name").as_s("Light");
            std::string lt = jl.get("type").as_s("area_rect");
            if (lt == "point") l.type = LightType::Point;
            else if (lt == "spot") l.type = LightType::Spot;
            else if (lt == "sun") l.type = LightType::Sun;
            else if (lt == "studio_hdri" || lt == "hdri") l.type = LightType::StudioHDRI;
            else l.type = LightType::AreaRect;

            l.position = scene_io_detail::read_vec3(jl.get("pos").is_arr() ? jl.get("pos") : jl.get("position"), l.position);
            l.direction = normalize(scene_io_detail::read_vec3(jl.get("dir").is_arr() ? jl.get("dir") : jl.get("direction"), l.direction));
            l.color = scene_io_detail::read_vec3(jl.get("color"), l.color);
            l.intensity = jl.get("intensity").as_f(l.intensity);
            l.radius = jl.get("radius").as_f(l.radius);
            l.spot_angle_deg = jl.get("spot_angle").as_f(jl.get("angle").as_f(l.spot_angle_deg));
            l.width = jl.get("width").as_f(l.width);
            l.height = jl.get("height").as_f(l.height);
            sc.lights.push_back(l);
        }
    }

    if (!root.has("objects") || !root.get("objects").is_arr() || root.get("objects").arr.empty()) {
        throw std::runtime_error("Scene must contain a non-empty 'objects' array");
    }
    for (const auto& jo : root.get("objects").arr) {
        if (!jo.is_obj()) continue;
        SceneObject o;
        o.name = jo.get("name").as_s("Object_" + std::to_string(sc.objects.size()));
        o.parent = jo.get("parent").as_s("");
        o.dsl = jo.get("dsl").as_s(jo.get("pipe").as_s(""));
        if (o.dsl.empty()) {
            std::string prim = jo.get("primitive").as_s("box");
            float sz = jo.get("size").as_f(10.0f);
            o.dsl = prim + "(" + std::to_string(sz) + ")";
        }
        o.mesh = eval_pipe_dsl(o.dsl);
        o.mesh.name = o.name;
        if (jo.has("ground") && jo.get("ground").as_b(false)) o.mesh.ground();

        o.pos = scene_io_detail::read_vec3(jo.get("pos").is_arr() ? jo.get("pos") : jo.get("position"), {0, 0, 0});
        o.rot_deg = scene_io_detail::read_vec3(jo.get("rot").is_arr() ? jo.get("rot") : jo.get("rotation"), {0, 0, 0});
        o.scale = scene_io_detail::read_vec3(jo.get("scale"), {1, 1, 1});
        o.visible = jo.has("visible") ? jo.get("visible").as_b(true) : true;

        if (jo.has("material")) {
            o.mesh.mat = scene_io_detail::read_material(jo.get("material"), o.name);
        }
        if (jo.has("anim") && jo.get("anim").is_obj()) {
            const auto& ja = jo.get("anim");
            o.anim.pos = scene_io_detail::read_vec3_track(ja.get("pos"));
            o.anim.rot = scene_io_detail::read_vec3_track(ja.get("rot"));
            o.anim.scale = scene_io_detail::read_vec3_track(ja.get("scale"));
            o.anim.emission_strength = scene_io_detail::read_float_track(ja.get("emission"));
        }
        sc.objects.push_back(std::move(o));
    }

    sc.finalize_hierarchy_and_blas();
    return sc;
}

} // namespace axm

#endif
