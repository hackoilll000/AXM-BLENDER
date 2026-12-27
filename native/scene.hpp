#ifndef AXM_SCENE_HPP
#define AXM_SCENE_HPP

#include "math3d.hpp"
#include "mesh.hpp"
#include "bvh.hpp"
#include "dsl.hpp"
#include "anim.hpp"
#include "scene_json.hpp"
#include "textures.hpp"
#include "importers.hpp"
#include "physics.hpp"
#include "lod.hpp"
#include <vector>
#include <string>
#include <unordered_map>
#include <cmath>
#include <algorithm>
#include <limits>

namespace axm {

// =====================================================================
// Procedural 3D Textures (object-space) & Image Map Evaluation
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

inline EvaluatedSurface evaluate_material_texture(const TextureCache* cache, const Material& mat,
                                                  const Vec3& local_p, const Vec2& uv, const Vec3& world_n) {
    EvaluatedSurface out{mat.albedo, mat.roughness, world_n};
    float scale = std::max(0.05f, mat.texture_scale);
    Vec3 p = local_p * scale;

    if (mat.texture == "wood") {
        float n = tex_detail::fbm_3d(p * 0.6f, 4);
        float rings = 0.5f + 0.5f * std::sin((std::hypot(p.x, p.z) * 3.5f + n * 5.0f));
        out.albedo = clamp01(lerp(mat.albedo * 0.42f, mat.albedo * 1.18f, rings));
        out.roughness = std::clamp(mat.roughness + (1.0f - rings) * 0.16f, 0.08f, 0.95f);
    } else if (mat.texture == "brushed_metal") {
        float streak = tex_detail::value_noise_3d(Vec3(p.x * 1.5f, p.y * 28.0f, p.z * 28.0f));
        out.albedo = clamp01(mat.albedo * (0.86f + streak * 0.28f));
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
    } else if (mat.texture == "city_windows") {
        float wx = std::fmod(std::fabs(p.x * 2.5f), 1.0f);
        float wy = std::fmod(std::fabs(p.y * 2.5f), 1.0f);
        bool is_win = (wx > 0.2f && wx < 0.8f && wy > 0.15f && wy < 0.85f);
        float lit = tex_detail::hash31(static_cast<int>(std::floor(p.x * 2.5f)), static_cast<int>(std::floor(p.y * 2.5f)), 7);
        out.albedo = is_win ? (lit > 0.4f ? Vec3(0.95f, 0.92f, 0.75f) : Vec3(0.12f, 0.16f, 0.22f)) : (mat.albedo * 0.3f);
        out.roughness = is_win ? (lit > 0.4f ? 0.1f : 0.85f) : 0.7f;
    } else if (mat.texture == "asphalt") {
        float n = tex_detail::fbm_3d(p * 12.0f, 3);
        float speck = tex_detail::value_noise_3d(p * 35.0f);
        out.albedo = clamp01(Vec3(0.15f, 0.16f, 0.18f) * (0.75f + n * 0.35f + (speck - 0.5f) * 0.2f));
        out.roughness = 0.88f;
    } else if (mat.texture == "car_paint") {
        float flake = tex_detail::value_noise_3d(p * 40.0f);
        out.albedo = clamp01(mat.albedo * (0.9f + flake * 0.2f));
        out.roughness = 0.12f;
    } else if (mat.texture == "tech_panel") {
        float gx = std::fmod(std::fabs(p.x * 3.0f), 1.0f);
        float gz = std::fmod(std::fabs(p.z * 3.0f), 1.0f);
        bool groove = (gx < 0.04f || gz < 0.04f);
        out.albedo = groove ? (mat.albedo * 0.35f) : mat.albedo;
        out.roughness = groove ? 0.8f : 0.35f;
    } else if (mat.texture == "brick") {
        float bx = std::fmod(std::fabs(p.x * 2.0f), 1.0f);
        float by = std::fmod(std::fabs(p.y * 4.0f), 1.0f);
        if (static_cast<int>(std::floor(p.y * 4.0f)) & 1) bx = std::fmod(bx + 0.5f, 1.0f);
        bool mortar = (bx < 0.08f || by < 0.12f);
        out.albedo = mortar ? Vec3(0.7f, 0.7f, 0.68f) : mat.albedo;
        out.roughness = mortar ? 0.9f : 0.75f;
    } else if (mat.texture == "water_ripples") {
        float wave = std::sin(p.x * 6.0f + p.z * 6.0f + tex_detail::fbm_3d(p, 2) * 3.0f);
        out.albedo = clamp01(mat.albedo * (0.85f + wave * 0.15f));
        out.roughness = 0.08f;
    } else if (mat.texture == "fabric") {
        float fx = std::sin(p.x * 35.0f);
        float fz = std::sin(p.z * 35.0f);
        out.albedo = clamp01(mat.albedo * (0.88f + (fx * fz) * 0.12f));
        out.roughness = 0.92f;
    }

    // v9.0 Visual Shader Node Graph JSON evaluation
    if (!mat.shader_graph_json.empty()) {
        ShaderGraphOut sg = evaluate_shader_graph_json(mat.shader_graph_json, local_p, uv, out.albedo, out.roughness, mat.metallic);
        if (sg.active) {
            out.albedo = sg.albedo;
            out.roughness = sg.roughness;
        }
    }

    // Real PNG/JPG/HDR texture map sampling via stb_image cache (UV or seamless triplanar blending)
    if (cache) {
        auto sample_triplanar = [&](const TextureImage* ti, const Vec3& wn) -> Vec4 {
            float wx = std::pow(std::fabs(wn.x), 4.0f);
            float wy = std::pow(std::fabs(wn.y), 4.0f);
            float wz = std::pow(std::fabs(wn.z), 4.0f);
            float inv_w = 1.0f / std::max(1e-5f, wx + wy + wz);
            wx *= inv_w; wy *= inv_w; wz *= inv_w;
            Vec3 tp = local_p * (0.05f * scale);
            Vec4 cx = ti->sample_bilinear(tp.z, tp.y);
            Vec4 cy = ti->sample_bilinear(tp.x, tp.z);
            Vec4 cz = ti->sample_bilinear(tp.x, tp.y);
            return cx * wx + cy * wy + cz * wz;
        };

        Vec2 tuv = {uv.x * scale, uv.y * scale};
        if (!mat.albedo_map.empty()) {
            if (const TextureImage* ti = cache->find(mat.albedo_map, true)) {
                Vec4 c = mat.triplanar ? sample_triplanar(ti, world_n) : ti->sample_bilinear(tuv.x, tuv.y);
                out.albedo = clamp01(Vec3(c.x, c.y, c.z) * mat.albedo);
            }
        }
        if (!mat.roughness_map.empty()) {
            if (const TextureImage* rt = cache->find(mat.roughness_map, false)) {
                Vec4 c = mat.triplanar ? sample_triplanar(rt, world_n) : rt->sample_bilinear(tuv.x, tuv.y);
                out.roughness = std::clamp(c.y * mat.roughness, 0.04f, 1.0f);
            }
        }
        if (!mat.normal_map.empty()) {
            if (const TextureImage* nt = cache->find(mat.normal_map, false)) {
                Vec4 c = mat.triplanar ? sample_triplanar(nt, world_n) : nt->sample_bilinear(tuv.x, tuv.y);
                Vec3 tn = normalize(Vec3(c.x * 2.0f - 1.0f, c.y * 2.0f - 1.0f, std::max(0.05f, c.z * 2.0f - 1.0f)));
                Vec3 b1, b2;
                build_onb(world_n, b1, b2);
                float ns = (mat.bump_strength > 0.0f) ? mat.bump_strength : 0.85f;
                Vec3 perturbed = normalize(b1 * (tn.x * ns) + b2 * (tn.y * ns) + world_n * tn.z);
                out.normal = perturbed;
            }
        }
    }

    if (mat.normal_map.empty() &&
        (mat.bump_strength > 1e-4f || mat.texture == "noise_bump" || mat.texture == "concrete" || mat.texture == "brushed_metal")) {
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

inline EvaluatedSurface evaluate_material_texture(const Material& mat, const Vec3& local_p, const Vec3& world_n) {
    return evaluate_material_texture(nullptr, mat, local_p, {0.5f, 0.5f}, world_n);
}

// =====================================================================
// Lights, Volumetric Fog, Camera, and Scene Graph Objects
// =====================================================================
enum class LightType { AreaRect, Point, Spot, Sun, StudioHDRI };

struct SceneLight {
    std::string name = "Light";
    LightType type = LightType::AreaRect;
    Vec3 position{40, 60, 40};
    Vec3 direction{-0.5f, -0.7f, -0.5f};
    Vec3 color{1.0f, 0.94f, 0.86f};
    float intensity = 3.5f;
    float radius = 12.0f;
    float spot_angle_deg = 35.0f;
    float width = 20.0f;
    float height = 20.0f;
};

struct FogSettings {
    bool enabled = false;
    Vec3 color{0.08f, 0.10f, 0.14f};
    float density = 0.004f;
    float anisotropy = 0.62f;           // Henyey-Greenstein g in [-0.9..0.9]
    float height_falloff = 0.015f;      // exponential decay above floor
    Vec3 scatter_albedo{0.92f, 0.94f, 1.0f};
    int volumetric_steps = 10;          // 0 = analytic Beer-Lambert only; >0 = ray-marched god-rays
};

struct CameraCut {
    float t_sec = 0.0f;
    Vec3 eye{60, 42, 72};
    Vec3 target{0, 12, 0};
    float fov_deg = 38.0f;
    float focal_length_mm = 0.0f;
    std::string track_to;
};

struct SceneCameraConfig {
    Vec3 eye{60, 42, 72};
    Vec3 target{0, 12, 0};
    Vec3 up{0, 1, 0};
    float fov_deg = 38.0f;
    float focal_length_mm = 0.0f;       // >0 converts 24mm vertical sensor height -> exact FOV
    std::string track_to;               // optional object name to aim at dynamically
    std::vector<CameraCut> cuts;        // optional multi-camera timeline switcher
    float aperture = 0.0f;              // lens diameter in scene units (0 = pinhole)
    float focus_distance = -1.0f;       // <=0 means distance from eye to target
    float shutter_open = 0.0f;          // relative shutter offset in seconds (e.g. -0.015)
    float shutter_close = 0.0f;         // relative shutter offset in seconds (e.g. +0.015)
    CameraAnim anim;
};

struct SceneObject {
    std::string name = "Object";
    std::string parent;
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

    // v4.0 Physics, Fracture & Cloth Simulation Metadata
    RigidBodyConfig rb;
    int fracture_pieces = 0;
    uint32_t fracture_seed = 42u;
    ClothSimConfig cloth;
    bool deforming = false;
    std::vector<std::vector<Vec3>> cloth_frames;

    // v5.0 Skeletal Rigging & Linear Blend Skinning
    SkeletonConfig skeleton;
    std::vector<SkinInfluence> skin_weights;
    std::vector<Vec3> rest_verts;
    bool skinned = false;

    // v6.0 3-Level Auto-LOD (LOD0 = mesh/blas, LOD1 = lod_meshes[0], LOD2 = lod_meshes[1])
    Mesh lod_meshes[2];
    BVH lod_blas[2];
    bool has_lods = false;

    const Mesh& get_lod_mesh(int lod) const {
        if (has_lods && lod == 1 && !lod_meshes[0].tris.empty()) return lod_meshes[0];
        if (has_lods && lod >= 2 && !lod_meshes[1].tris.empty()) return lod_meshes[1];
        return mesh;
    }
    const BVH& get_lod_blas(int lod) const {
        if (has_lods && lod == 1 && !lod_blas[0].nodes.empty()) return lod_blas[0];
        if (has_lods && lod >= 2 && !lod_blas[1].nodes.empty()) return lod_blas[1];
        return blas;
    }

    bool visible = true;
    float visible_start = -1.0f;
    float visible_end = 1e9f;

    // Evaluated world state at current time
    bool cur_visible = true;
    Vec3 cur_pos{0, 0, 0};
    Vec3 cur_rot{0, 0, 0};
    Vec3 cur_scale{1, 1, 1};
    float cur_emission_strength = 0.0f;
    Mat4 world_mat;
    Mat4 inv_world_mat;
    AABB world_bounds;
};

// Lightweight Instance sharing a single master Mesh + BLAS + Auto-LODs
struct SceneInstance {
    std::string name = "Instance";
    int master_obj_idx = -1;
    Vec3 pos{0, 0, 0};
    Vec3 rot_deg{0, 0, 0};
    Vec3 scale{1, 1, 1};
    bool visible = true;
    bool cur_visible = true;
    Mat4 world_mat;
    Mat4 inv_world_mat;
    AABB world_bounds;
};

struct TLASRef {
    int is_inst = 0; // 0 = SceneObject, 1 = SceneInstance
    int index = 0;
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
    Vec2 uv{0.5f, 0.5f};
};

struct Scene {
    std::string name = "AXM_Scene";
    int fps = 24;
    float duration_sec = 2.0f;
    float floor_y = 0.0f;
    bool show_floor = true;
    bool show_grid = true;
    bool floor_shadow_catcher = false;
    Vec3 floor_color{0.11f, 0.12f, 0.15f};
    std::string hdri_env_map;
    SkyMode sky_mode = SkyMode::Studio;
    Vec3 sun_dir{0.55f, 0.45f, 0.42f};
    float turbidity = 2.5f;
    TextureCache tex_cache;
    FogSettings fog;
    SceneCameraConfig camera;
    std::vector<SceneLight> lights;
    std::vector<SceneObject> objects;
    std::vector<SceneInstance> instances;
    std::unordered_map<std::string, int> name_to_idx;

    // v4.0-v5.0 Physics, Particles, Fluid & IK
    PhysicsWorldSettings physics;
    std::vector<ParticleEmitterConfig> emitters;
    std::vector<IKChainConfig> ik_chains;
    std::vector<PhysicsImpactEvent> impact_events;
    std::vector<std::vector<SimulatedParticle>> particle_frames;
    std::vector<SimulatedParticle> cur_particles;
    FluidEmitterConfig fluid;
    std::vector<FluidFrame> fluid_frames;
    FluidFrame cur_fluid;
    int simulated_frames = 0;

    std::vector<TLASNode> tlas_nodes;
    std::vector<TLASRef> tlas_order;
    AABB scene_bounds;

    bool has_simulation_work() const {
        if (physics.enabled || !emitters.empty() || fluid.enabled) return true;
        for (const auto& o : objects) {
            if (o.rb.enabled || o.cloth.enabled || o.fracture_pieces > 1) return true;
        }
        return false;
    }

    void preload_textures() {
        if (!hdri_env_map.empty()) tex_cache.load(hdri_env_map, false);
        for (const auto& o : objects) {
            if (!o.mesh.mat.albedo_map.empty()) tex_cache.load(o.mesh.mat.albedo_map, true);
            if (!o.mesh.mat.normal_map.empty()) tex_cache.load(o.mesh.mat.normal_map, false);
            if (!o.mesh.mat.roughness_map.empty()) tex_cache.load(o.mesh.mat.roughness_map, false);
        }
    }

    void finalize_hierarchy_and_blas() {
        preload_textures();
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
            if (o.skeleton.enabled && !o.skeleton.bones.empty()) {
                finalize_skeleton_hierarchy(o.skeleton);
                o.rest_verts = o.mesh.verts;
                if (o.skin_weights.size() != o.mesh.verts.size()) {
                    o.skin_weights = compute_auto_skin_weights(o.skeleton, o.rest_verts);
                }
                o.skinned = true;
            }
            o.topo = check_topology(o.mesh);
            o.blas.build(o.mesh);

            // Build 3-level Auto-LOD when mesh has enough triangles to benefit
            if (o.mesh.tris.size() >= 96 && !o.deforming && !o.skinned) {
                int vcnt = std::max(8, static_cast<int>(o.mesh.verts.size()));
                int g1 = std::clamp(static_cast<int>(std::cbrt(vcnt * 0.45)), 8, 28);
                int g2 = std::clamp(static_cast<int>(std::cbrt(vcnt * 0.16)), 5, 16);
                o.lod_meshes[0] = decimate_mesh_cluster(o.mesh, g1);
                o.lod_meshes[1] = decimate_mesh_cluster(o.mesh, g2);
                o.lod_blas[0].build(o.lod_meshes[0]);
                o.lod_blas[1].build(o.lod_meshes[1]);
                o.has_lods = true;
            } else {
                o.has_lods = false;
            }
        }
        evaluate_at_time(0.0f);
    }

    void evaluate_at_time(float t_sec) {
        int n = static_cast<int>(objects.size());

        // 1. Update any deforming cloth meshes for timestamp t_sec
        for (auto& o : objects) {
            if (o.deforming && !o.cloth_frames.empty()) {
                float u = duration_sec > 1e-5f ? std::clamp(t_sec / duration_sec, 0.0f, 1.0f) : 0.0f;
                float fpos = u * static_cast<float>(o.cloth_frames.size() - 1);
                size_t f0 = static_cast<size_t>(std::floor(fpos));
                size_t f1 = std::min(f0 + 1, o.cloth_frames.size() - 1);
                float alpha = fpos - static_cast<float>(f0);
                const auto& v0 = o.cloth_frames[f0];
                const auto& v1 = o.cloth_frames[f1];
                if (o.mesh.verts.size() == v0.size() && v1.size() == v0.size()) {
                    for (size_t k = 0; k < v0.size(); ++k) {
                        o.mesh.verts[k] = lerp(v0[k], v1[k], alpha);
                    }
                    o.mesh.recompute_bounds_and_normals();
                    o.blas.build(o.mesh);
                }
            }
        }

        // 1b. Update skeletal LBS deformation for rigged meshes
        for (auto& o : objects) {
            if (o.skinned && !o.rest_verts.empty()) {
                deform_skinned_mesh_lbs(o.skeleton, t_sec, o.rest_verts, o.skin_weights, o.mesh.verts);
                o.mesh.recompute_bounds_and_normals();
                o.blas.build(o.mesh);
            }
        }

        // 2. Evaluate base keyframes + 2-Bone IK chains
        for (int i = 0; i < n; ++i) {
            auto& o = objects[i];
            o.cur_pos = o.anim.pos.evaluate(t_sec, o.pos);
            o.cur_rot = o.anim.rot.evaluate(t_sec, o.rot_deg);
            o.cur_scale = o.anim.scale.evaluate(t_sec, o.scale);
            o.cur_emission_strength = o.anim.emission_strength.evaluate(t_sec, o.mesh.mat.emission_strength);
            o.cur_visible = o.visible && (t_sec >= o.visible_start) && (t_sec < o.visible_end);
        }

        for (const auto& ik : ik_chains) {
            Vec3 tgt = ik.target_anim.evaluate(t_sec, ik.target_pos);
            Vec3 pole = ik.pole_anim.evaluate(t_sec, ik.pole_pos);
            IKSolveResult res = solve_two_bone_ik(ik.root_pos, ik.len1, ik.len2, tgt, pole, ik.bone_forward_axis);
            if (name_to_idx.count(ik.root_obj)) {
                auto& ro = objects[name_to_idx[ik.root_obj]];
                ro.cur_pos = res.root_pos;
                ro.cur_rot = res.root_rot_deg;
            }
            if (name_to_idx.count(ik.mid_obj)) {
                auto& mo = objects[name_to_idx[ik.mid_obj]];
                mo.cur_pos = res.mid_pos;
                mo.cur_rot = res.mid_rot_deg;
            }
        }

        // 3. Solve hierarchical world matrices
        std::vector<uint8_t> done(n, 0);
        auto solve = [&](auto& self, int idx, int depth) -> void {
            if (done[idx] || depth > 32) return;
            auto& o = objects[idx];
            Mat4 local = Mat4::from_trs(o.cur_pos, o.cur_rot, o.cur_scale);
            if (o.parent_idx >= 0) {
                self(self, o.parent_idx, depth + 1);
                o.world_mat = objects[o.parent_idx].world_mat * local;
                o.cur_visible = o.cur_visible && objects[o.parent_idx].cur_visible;
            } else {
                o.world_mat = local;
            }
            o.inv_world_mat = o.world_mat.inverse_affine();
            o.world_bounds = o.world_mat.transform_aabb(o.mesh.bounds);
            done[idx] = 1;
        };
        for (int i = 0; i < n; ++i) solve(solve, i, 0);

        // 3b. Evaluate shared-mesh SceneInstances
        #pragma omp parallel for schedule(static) if(instances.size() > 256)
        for (size_t ii = 0; ii < instances.size(); ++ii) {
            auto& inst = instances[ii];
            if (inst.master_obj_idx < 0 || inst.master_obj_idx >= n) {
                inst.cur_visible = false;
                continue;
            }
            inst.cur_visible = inst.visible;
            inst.world_mat = Mat4::from_trs(inst.pos, inst.rot_deg, inst.scale);
            inst.inv_world_mat = inst.world_mat.inverse_affine();
            inst.world_bounds = inst.world_mat.transform_aabb(objects[inst.master_obj_idx].mesh.bounds);
        }

        // 4. Interpolate simulated particles & fluid grid at t_sec
        cur_particles.clear();
        if (!particle_frames.empty()) {
            float u = duration_sec > 1e-5f ? std::clamp(t_sec / duration_sec, 0.0f, 1.0f) : 0.0f;
            float fpos = u * static_cast<float>(particle_frames.size() - 1);
            size_t f0 = static_cast<size_t>(std::round(fpos));
            if (f0 < particle_frames.size()) cur_particles = particle_frames[f0];
        }
        cur_fluid = FluidFrame{};
        if (fluid.enabled && !fluid_frames.empty()) {
            float u = duration_sec > 1e-5f ? std::clamp(t_sec / duration_sec, 0.0f, 1.0f) : 0.0f;
            float fpos = u * static_cast<float>(fluid_frames.size() - 1);
            size_t f0 = static_cast<size_t>(std::round(fpos));
            if (f0 < fluid_frames.size()) cur_fluid = fluid_frames[f0];
        }

        rebuild_tlas();
    }

    const AABB& ref_bounds(TLASRef ref) const {
        return ref.is_inst ? instances[ref.index].world_bounds : objects[ref.index].world_bounds;
    }

    void rebuild_tlas() {
        tlas_nodes.clear();
        tlas_order.clear();
        scene_bounds = AABB{};
        tlas_order.reserve(objects.size() + instances.size());
        for (int i = 0; i < static_cast<int>(objects.size()); ++i) {
            if (!objects[i].cur_visible || objects[i].mesh.tris.empty()) continue;
            tlas_order.push_back({0, i});
            scene_bounds.expand(objects[i].world_bounds);
        }
        for (int i = 0; i < static_cast<int>(instances.size()); ++i) {
            const auto& inst = instances[i];
            if (!inst.cur_visible || inst.master_obj_idx < 0 || inst.master_obj_idx >= static_cast<int>(objects.size())) continue;
            if (objects[inst.master_obj_idx].mesh.tris.empty()) continue;
            tlas_order.push_back({1, i});
            scene_bounds.expand(inst.world_bounds);
        }
        if (tlas_order.empty()) return;
        tlas_nodes.reserve(tlas_order.size() * 2 + 1);
        tlas_nodes.emplace_back();
        build_tlas_node(0, 0, static_cast<int>(tlas_order.size()));
    }

    void auto_frame_camera(float aspect, bool cinema_bars) {
        if (objects.empty()) return;
        AABB hero;
        int hero_cnt = 0;
        for (const auto& o : objects) {
            if (!o.cur_visible || o.mesh.tris.empty()) continue;
            Vec3 ext = o.world_bounds.extent();
            if (ext.x < 160.0f && ext.z < 160.0f) {
                hero.expand(o.world_bounds);
                hero_cnt++;
            }
        }
        if (hero_cnt == 0) {
            for (const auto& o : objects) {
                if (o.cur_visible && !o.mesh.tris.empty()) {
                    hero.expand(o.world_bounds);
                    hero_cnt++;
                }
            }
        }
        if (hero_cnt == 0 || !std::isfinite(hero.bmin.x)) return;

        Vec3 ctr = hero.center();
        Vec3 ext = hero.extent();
        float radius = std::max(2.0f, 0.5f * length(ext));
        float half_vfov = 0.5f * camera.fov_deg * static_cast<float>(PI) / 180.0f;
        float bar_safe = cinema_bars ? 0.74f : 0.88f;
        float safe_vh = std::tan(half_vfov) * bar_safe;
        float safe_hh = std::tan(half_vfov) * std::max(0.25f, aspect) * 0.86f;
        float req_dist = std::max(radius / std::max(0.12f, safe_vh), radius / std::max(0.12f, safe_hh)) * 1.15f;

        Vec3 view_dir = camera.eye - camera.target;
        float cur_dist = length(view_dir);
        if (cur_dist < 1e-4f) view_dir = normalize(Vec3(0.6f, 0.35f, 0.75f));
        else view_dir = view_dir / cur_dist;

        camera.target = ctr;
        camera.eye = ctr + view_dir * std::max(cur_dist, req_dist);
    }

    bool trace_ray(const Ray& wr, float tmax, SceneHit& best) const {
        best.hit = false;
        best.t = tmax;
        if (tlas_nodes.empty()) return false;

        float root_t = 0.0f;
        if (!tlas_nodes[0].bounds.hit_dist(wr, 1e-4f, best.t, root_t)) return false;

        struct StackItem { int idx; float t_enter; };
        StackItem stack[64];
        int sp = 0;
        stack[sp++] = {0, root_t};

        while (sp > 0) {
            const StackItem entry = stack[--sp];
            if (entry.t_enter >= best.t) continue;
            const TLASNode& node = tlas_nodes[entry.idx];
            if (node.count > 0) {
                for (int i = 0; i < node.count; ++i) {
                    TLASRef ref = tlas_order[node.left_or_first + i];
                    if (!ref_bounds(ref).hit(wr, 1e-4f, best.t)) continue;
                    int oid = ref.is_inst ? instances[ref.index].master_obj_idx : ref.index;
                    const Mat4& inv_w = ref.is_inst ? instances[ref.index].inv_world_mat : objects[oid].inv_world_mat;
                    const SceneObject& obj = objects[oid];
                    Vec3 lo = inv_w.transform_point(wr.origin);
                    Vec3 ld_raw = inv_w.transform_vector(wr.dir);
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
                            best.world_normal = inv_w.transform_normal_from_inv(hr.normal);

                            if (obj.mesh.uvs.size() == obj.mesh.verts.size() && hr.tri_idx >= 0) {
                                const auto& tr = obj.mesh.tris[hr.tri_idx];
                                float w = 1.0f - hr.u - hr.v;
                                Vec2 u0 = obj.mesh.uvs[tr[0]];
                                Vec2 u1 = obj.mesh.uvs[tr[1]];
                                Vec2 u2 = obj.mesh.uvs[tr[2]];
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
                bool hl = tlas_nodes[left].bounds.hit_dist(wr, 1e-4f, best.t, tl);
                bool hr_box = tlas_nodes[right].bounds.hit_dist(wr, 1e-4f, best.t, tr_d);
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

    bool trace_shadow(const Ray& wr, float tmax) const {
        if (tlas_nodes.empty()) return false;
        if (!tlas_nodes[0].bounds.hit(wr, 1e-4f, tmax)) return false;
        int stack[64];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0) {
            const TLASNode& node = tlas_nodes[stack[--sp]];
            if (node.count > 0) {
                for (int i = 0; i < node.count; ++i) {
                    TLASRef ref = tlas_order[node.left_or_first + i];
                    if (!ref_bounds(ref).hit(wr, 1e-4f, tmax)) continue;
                    int oid = ref.is_inst ? instances[ref.index].master_obj_idx : ref.index;
                    const Mat4& inv_w = ref.is_inst ? instances[ref.index].inv_world_mat : objects[oid].inv_world_mat;
                    const SceneObject& obj = objects[oid];
                    if (obj.mesh.mat.transmission > 0.7f) continue;
                    Vec3 lo = inv_w.transform_point(wr.origin);
                    Vec3 ld_raw = inv_w.transform_vector(wr.dir);
                    float ld_len = length(ld_raw);
                    if (ld_len < 1e-8f) continue;
                    Ray lr(lo, ld_raw / ld_len);
                    if (obj.blas.trace_shadow(lr, tmax * ld_len)) return true;
                }
            } else {
                int left = node.left_or_first;
                int right = left + 1;
                if (tlas_nodes[right].bounds.hit(wr, 1e-4f, tmax)) stack[sp++] = right;
                if (tlas_nodes[left].bounds.hit(wr, 1e-4f, tmax)) stack[sp++] = left;
            }
        }
        return false;
    }

private:
    void build_tlas_node(int nid, int first, int count) {
        AABB total, cb;
        for (int i = 0; i < count; ++i) {
            const AABB& b = ref_bounds(tlas_order[first + i]);
            total.expand(b);
            cb.expand(b.center());
        }
        tlas_nodes[nid].bounds = total;
        if (count <= 4) {
            tlas_nodes[nid].left_or_first = first;
            tlas_nodes[nid].count = count;
            return;
        }

        // Binned SAH across 8 bins on all 3 axes
        constexpr int BINS = 8;
        int best_axis = cb.longest_axis();
        int best_split = -1;
        float best_cost = std::numeric_limits<float>::infinity();

        for (int axis = 0; axis < 3; ++axis) {
            float cmin = cb.bmin[axis], cmax = cb.bmax[axis];
            if (cmax - cmin < 1e-5f) continue;

            struct Bin { AABB b; int cnt = 0; };
            Bin bins[BINS];
            float inv_span = static_cast<float>(BINS) / (cmax - cmin);
            for (int i = 0; i < count; ++i) {
                const AABB& rb = ref_bounds(tlas_order[first + i]);
                int bidx = std::clamp(static_cast<int>((rb.center()[axis] - cmin) * inv_span), 0, BINS - 1);
                bins[bidx].cnt++;
                bins[bidx].b.expand(rb);
            }

            AABB lbox[BINS - 1], rbox[BINS - 1];
            int lcnt[BINS - 1], rcnt[BINS - 1];
            AABB la, ra;
            int lc = 0, rc = 0;
            for (int i = 0; i < BINS - 1; ++i) {
                la.expand(bins[i].b);
                lc += bins[i].cnt;
                lbox[i] = la;
                lcnt[i] = lc;
                int ri = BINS - 1 - i;
                ra.expand(bins[ri].b);
                rc += bins[ri].cnt;
                rbox[BINS - 2 - i] = ra;
                rcnt[BINS - 2 - i] = rc;
            }
            for (int i = 0; i < BINS - 1; ++i) {
                if (lcnt[i] == 0 || rcnt[i] == 0) continue;
                float cost = lcnt[i] * lbox[i].half_area() + rcnt[i] * rbox[i].half_area();
                if (cost < best_cost) {
                    best_cost = cost;
                    best_axis = axis;
                    best_split = i;
                }
            }
        }

        int mid = first + count / 2;
        if (best_split >= 0) {
            float cmin = cb.bmin[best_axis], cmax = cb.bmax[best_axis];
            float inv_span = static_cast<float>(BINS) / (cmax - cmin);
            auto it = std::partition(tlas_order.begin() + first, tlas_order.begin() + first + count,
                [&](TLASRef r) {
                    int bidx = std::clamp(static_cast<int>((ref_bounds(r).center()[best_axis] - cmin) * inv_span), 0, BINS - 1);
                    return bidx <= best_split;
                });
            mid = static_cast<int>(it - tlas_order.begin());
        }
        if (mid <= first || mid >= first + count) {
            mid = first + count / 2;
            std::nth_element(tlas_order.begin() + first, tlas_order.begin() + mid, tlas_order.begin() + first + count,
                [&](TLASRef a, TLASRef b) {
                    return ref_bounds(a).center()[best_axis] < ref_bounds(b).center()[best_axis];
                });
        }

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
                if (!a.cur_visible || !b.cur_visible) continue;
                if (skip_parent_child && (a.parent_idx == j || b.parent_idx == i)) continue;
                if (!aabb_overlaps_strict(a.world_bounds, b.world_bounds, 0.05f)) continue;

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
    if (jm.has("clearcoat_roughness")) m.clearcoat_roughness = std::clamp(jm.get("clearcoat_roughness").as_f(m.clearcoat_roughness), 0.02f, 1.0f);
    if (jm.has("sheen")) m.sheen = std::clamp(jm.get("sheen").as_f(m.sheen), 0.0f, 1.0f);
    if (jm.has("anisotropy")) m.anisotropy = std::clamp(jm.get("anisotropy").as_f(m.anisotropy), 0.0f, 1.0f);
    if (jm.has("opacity")) m.opacity = std::clamp(jm.get("opacity").as_f(m.opacity), 0.0f, 1.0f);
    if (jm.has("ior")) m.ior = jm.get("ior").as_f(m.ior);
    if (jm.has("transmission")) m.transmission = jm.get("transmission").as_f(m.transmission);
    if (jm.has("subsurface")) m.subsurface = std::clamp(jm.get("subsurface").as_f(m.subsurface), 0.0f, 1.0f);
    if (jm.has("subsurface_color")) m.subsurface_color = read_vec3(jm.get("subsurface_color"), m.subsurface_color);
    if (jm.has("subsurface_radius")) m.subsurface_radius = read_vec3(jm.get("subsurface_radius"), m.subsurface_radius);
    if (jm.has("volume_density")) m.volume_density = std::max(0.0f, jm.get("volume_density").as_f(m.volume_density));
    if (jm.has("volume_emission")) m.volume_emission = std::max(0.0f, jm.get("volume_emission").as_f(m.volume_emission));
    if (jm.has("shadow_catcher")) m.shadow_catcher = jm.get("shadow_catcher").as_b(false);
    if (jm.has("shader_graph") && jm.get("shader_graph").is_str()) m.shader_graph_json = jm.get("shader_graph").as_s("");
    if (jm.has("emission")) m.emission = read_vec3(jm.get("emission"), m.emission);
    if (jm.has("emission_strength")) m.emission_strength = jm.get("emission_strength").as_f(m.emission_strength);
    if (jm.has("texture")) m.texture = jm.get("texture").as_s("none");
    if (jm.has("texture_scale")) m.texture_scale = jm.get("texture_scale").as_f(1.0f);
    if (jm.has("bump_strength")) m.bump_strength = jm.get("bump_strength").as_f(0.0f);
    if (jm.has("triplanar")) m.triplanar = jm.get("triplanar").as_b(false);
    if (jm.has("albedo_map")) m.albedo_map = jm.get("albedo_map").as_s("");
    if (jm.has("normal_map")) m.normal_map = jm.get("normal_map").as_s("");
    if (jm.has("roughness_map")) m.roughness_map = jm.get("roughness_map").as_s("");
    return m;
}

} // namespace scene_io_detail

inline Scene load_scene_from_json(const JsonValue& root, bool run_physics_if_present = true);

inline Scene load_scene_from_file(const std::string& path, bool run_physics_if_present = true) {
    JsonValue root = load_json_file(path);
    return load_scene_from_json(root, run_physics_if_present);
}

inline Scene load_scene_from_json_str(const std::string& json_text, bool run_physics_if_present = true) {
    JsonParser p(json_text);
    JsonValue root = p.parse();
    return load_scene_from_json(root, run_physics_if_present);
}

inline Scene load_scene_from_json(const JsonValue& root, bool run_physics_if_present) {
    if (!root.is_obj()) throw std::runtime_error("Scene root must be a JSON object");

    Scene sc;
    sc.name = root.get("name").as_s("AXM_Scene");
    sc.fps = std::clamp(root.get("fps").as_i(24), 1, 120);
    sc.duration_sec = std::max(0.1f, root.get("duration").as_f(root.get("duration_sec").as_f(2.0f)));
    sc.floor_y = root.get("floor_y").as_f(0.0f);
    sc.show_floor = root.has("show_floor") ? root.get("show_floor").as_b(true) : true;
    sc.show_grid = root.has("show_grid") ? root.get("show_grid").as_b(true) : true;
    sc.floor_shadow_catcher = root.has("shadow_catcher") ? root.get("shadow_catcher").as_b(false) : false;
    if (root.has("floor_color")) sc.floor_color = scene_io_detail::read_vec3(root.get("floor_color"), sc.floor_color);
    if (root.has("hdri_env_map")) sc.hdri_env_map = root.get("hdri_env_map").as_s("");
    if (root.has("sky")) sc.sky_mode = parse_sky_mode(root.get("sky").as_s("studio"));
    if (root.has("sun_dir")) sc.sun_dir = normalize(scene_io_detail::read_vec3(root.get("sun_dir"), sc.sun_dir));
    if (root.has("turbidity")) sc.turbidity = std::clamp(root.get("turbidity").as_f(2.5f), 1.0f, 10.0f);

    if (root.has("physics") && root.get("physics").is_obj()) {
        const auto& jp = root.get("physics");
        sc.physics.enabled = jp.get("enabled").as_b(true);
        sc.physics.gravity = scene_io_detail::read_vec3(jp.get("gravity"), sc.physics.gravity);
        sc.physics.substeps = std::clamp(jp.get("substeps").as_i(8), 1, 24);
    }

    if (root.has("fog") && root.get("fog").is_obj()) {
        const auto& jf = root.get("fog");
        sc.fog.enabled = jf.get("enabled").as_b(true);
        sc.fog.density = jf.get("density").as_f(0.004f);
        sc.fog.color = scene_io_detail::read_vec3(jf.get("color"), sc.fog.color);
        sc.fog.anisotropy = std::clamp(jf.get("anisotropy").as_f(sc.fog.anisotropy), -0.9f, 0.9f);
        sc.fog.height_falloff = std::max(0.0f, jf.get("height_falloff").as_f(sc.fog.height_falloff));
        sc.fog.scatter_albedo = scene_io_detail::read_vec3(jf.get("scatter_albedo"), sc.fog.scatter_albedo);
        sc.fog.volumetric_steps = std::clamp(jf.get("volumetric_steps").as_i(sc.fog.volumetric_steps), 0, 32);
    }

    const JsonValue& jfl = root.has("fluid_emitter") ? root.get("fluid_emitter") : root.get("fluid");
    if (jfl.is_obj()) {
        sc.fluid.enabled = jfl.has("enabled") ? jfl.get("enabled").as_b(true) : true;
        sc.fluid.name = jfl.get("name").as_s("SmokeFire");
        sc.fluid.bounds_min = scene_io_detail::read_vec3(jfl.get("bounds_min"), sc.fluid.bounds_min);
        sc.fluid.bounds_max = scene_io_detail::read_vec3(jfl.get("bounds_max"), sc.fluid.bounds_max);
        sc.fluid.source_pos = scene_io_detail::read_vec3(jfl.get("source_pos"), sc.fluid.source_pos);
        sc.fluid.source_radius = jfl.get("source_radius").as_f(sc.fluid.source_radius);
        sc.fluid.buoyancy = jfl.get("buoyancy").as_f(sc.fluid.buoyancy);
        sc.fluid.dissipation = jfl.get("dissipation").as_f(sc.fluid.dissipation);
        sc.fluid.temp_decay = jfl.get("temp_decay").as_f(sc.fluid.temp_decay);
        sc.fluid.turbulence = jfl.get("turbulence").as_f(sc.fluid.turbulence);
        sc.fluid.smoke_color = scene_io_detail::read_vec3(jfl.get("smoke_color"), sc.fluid.smoke_color);
        sc.fluid.fire_color = scene_io_detail::read_vec3(jfl.get("fire_color"), sc.fluid.fire_color);
        sc.fluid.fire_intensity = jfl.get("fire_intensity").as_f(sc.fluid.fire_intensity);
        sc.fluid.density_scale = jfl.get("density_scale").as_f(sc.fluid.density_scale);
        sc.fluid.nx = std::clamp(jfl.get("nx").as_i(sc.fluid.nx), 10, 36);
        sc.fluid.ny = std::clamp(jfl.get("ny").as_i(sc.fluid.ny), 12, 48);
        sc.fluid.nz = std::clamp(jfl.get("nz").as_i(sc.fluid.nz), 10, 36);
    }

    if (root.has("camera") && root.get("camera").is_obj()) {
        const auto& jc = root.get("camera");
        sc.camera.eye = scene_io_detail::read_vec3(jc.get("eye"), sc.camera.eye);
        sc.camera.target = scene_io_detail::read_vec3(jc.get("target"), sc.camera.target);
        sc.camera.up = scene_io_detail::read_vec3(jc.get("up"), sc.camera.up);
        sc.camera.fov_deg = jc.get("fov").as_f(jc.get("fov_deg").as_f(38.0f));
        sc.camera.focal_length_mm = jc.get("focal_length_mm").as_f(0.0f);
        if (sc.camera.focal_length_mm > 1.0f) {
            float fl = std::clamp(sc.camera.focal_length_mm, 12.0f, 300.0f);
            sc.camera.fov_deg = 2.0f * std::atan(12.0f / fl) * 180.0f / static_cast<float>(PI);
        }
        sc.camera.track_to = jc.get("track_to").as_s("");
        if (jc.has("cuts") && jc.get("cuts").is_arr()) {
            for (const auto& jcut : jc.get("cuts").arr) {
                if (!jcut.is_obj()) continue;
                CameraCut cut;
                cut.t_sec = jcut.get("t").as_f(0.0f);
                cut.eye = scene_io_detail::read_vec3(jcut.get("eye"), sc.camera.eye);
                cut.target = scene_io_detail::read_vec3(jcut.get("target"), sc.camera.target);
                cut.fov_deg = jcut.get("fov").as_f(sc.camera.fov_deg);
                cut.focal_length_mm = jcut.get("focal_length_mm").as_f(0.0f);
                if (cut.focal_length_mm > 1.0f) {
                    float fl = std::clamp(cut.focal_length_mm, 12.0f, 300.0f);
                    cut.fov_deg = 2.0f * std::atan(12.0f / fl) * 180.0f / static_cast<float>(PI);
                }
                cut.track_to = jcut.get("track_to").as_s("");
                sc.camera.cuts.push_back(cut);
            }
            std::sort(sc.camera.cuts.begin(), sc.camera.cuts.end(), [](const CameraCut& a, const CameraCut& b) {
                return a.t_sec < b.t_sec;
            });
        }
        sc.camera.aperture = std::max(0.0f, jc.get("aperture").as_f(0.0f));
        sc.camera.focus_distance = jc.get("focus_distance").as_f(jc.get("focus").as_f(-1.0f));
        sc.camera.shutter_open = jc.get("shutter_open").as_f(0.0f);
        sc.camera.shutter_close = jc.get("shutter_close").as_f(0.0f);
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

    struct PendingInstEntry {
        std::string master_name;
        const JsonValue* node = nullptr;
    };
    std::vector<PendingInstEntry> pending_instances;

    for (const auto& jo : root.get("objects").arr) {
        if (!jo.is_obj()) continue;
        if (jo.has("instance_of") && !jo.get("instance_of").as_s("").empty()) {
            pending_instances.push_back({jo.get("instance_of").as_s(""), &jo});
            continue;
        }

        SceneObject o;
        o.name = jo.get("name").as_s("Object_" + std::to_string(sc.objects.size()));
        o.parent = jo.get("parent").as_s("");
        o.dsl = jo.get("dsl").as_s(jo.get("pipe").as_s(""));
        std::string import_path = jo.get("import").as_s("");

        if (!import_path.empty()) {
            o.mesh = import_model_file(import_path, true);
        } else if (!o.dsl.empty()) {
            o.mesh = eval_pipe_dsl(o.dsl);
        } else {
            std::string prim = jo.get("primitive").as_s("box");
            float sz = jo.get("size").as_f(10.0f);
            o.dsl = prim + "(" + std::to_string(sz) + ")";
            o.mesh = eval_pipe_dsl(o.dsl);
        }
        o.mesh.name = o.name;
        if (jo.has("ground") && jo.get("ground").as_b(false)) o.mesh.ground();
        if (jo.has("auto_uv")) o.mesh.compute_auto_uv(jo.get("auto_uv").as_s("box"));
        else if (o.mesh.uvs.size() != o.mesh.verts.size()) o.mesh.compute_auto_uv("box");

        o.pos = scene_io_detail::read_vec3(jo.get("pos").is_arr() ? jo.get("pos") : jo.get("position"), {0, 0, 0});
        o.rot_deg = scene_io_detail::read_vec3(jo.get("rot").is_arr() ? jo.get("rot") : jo.get("rotation"), {0, 0, 0});
        o.scale = scene_io_detail::read_vec3(jo.get("scale"), {1, 1, 1});
        o.visible = jo.has("visible") ? jo.get("visible").as_b(true) : true;
        if (jo.has("visible_start")) o.visible_start = jo.get("visible_start").as_f(-1.0f);
        if (jo.has("visible_end")) o.visible_end = jo.get("visible_end").as_f(1e9f);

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
        if (jo.has("skeleton") && jo.get("skeleton").is_obj()) {
            const auto& jsk = jo.get("skeleton");
            o.skeleton.enabled = jsk.has("enabled") ? jsk.get("enabled").as_b(true) : true;
            o.skeleton.influence_radius = jsk.get("influence_radius").as_f(8.0f);
            if (jsk.has("bones") && jsk.get("bones").is_arr()) {
                for (const auto& jb : jsk.get("bones").arr) {
                    if (!jb.is_obj()) continue;
                    Bone b;
                    b.name = jb.get("name").as_s("Bone_" + std::to_string(o.skeleton.bones.size()));
                    b.parent = jb.get("parent").as_s("");
                    b.head = scene_io_detail::read_vec3(jb.get("head"), {0, 0, 0});
                    b.tail = scene_io_detail::read_vec3(jb.get("tail"), {0, 10, 0});
                    b.bind_rot_deg = scene_io_detail::read_vec3(jb.get("rot").is_arr() ? jb.get("rot") : jb.get("bind_rot"), {0, 0, 0});
                    if (jb.has("anim") && jb.get("anim").is_obj()) {
                        b.rot_anim = scene_io_detail::read_vec3_track(jb.get("anim").get("rot"));
                        b.pos_anim = scene_io_detail::read_vec3_track(jb.get("anim").get("pos"));
                    }
                    o.skeleton.bones.push_back(std::move(b));
                }
            }
        }
        if (jo.has("fracture")) {
            const auto& jfr = jo.get("fracture");
            if (jfr.is_num()) o.fracture_pieces = jfr.as_i(0);
            else if (jfr.is_obj()) {
                o.fracture_pieces = jfr.get("pieces").as_i(6);
                o.fracture_seed = static_cast<uint32_t>(jfr.get("seed").as_i(42));
            }
        }
        if (jo.has("rigid_body") && jo.get("rigid_body").is_obj()) {
            const auto& jrb = jo.get("rigid_body");
            o.rb.enabled = jrb.get("enabled").as_b(true);
            o.rb.mass = std::max(0.0f, jrb.get("mass").as_f(1.0f));
            o.rb.restitution = jrb.get("restitution").as_f(0.45f);
            o.rb.friction = jrb.get("friction").as_f(0.50f);
            o.rb.linear_damping = jrb.get("linear_damping").as_f(0.02f);
            o.rb.angular_damping = jrb.get("angular_damping").as_f(0.05f);
            o.rb.velocity = scene_io_detail::read_vec3(jrb.get("velocity"), {0, 0, 0});
            o.rb.angular_velocity = scene_io_detail::read_vec3(jrb.get("angular_velocity"), {0, 0, 0});
            o.rb.collider = jrb.get("collider").as_s("auto");
            o.rb.shatter_on_impact = jrb.get("shatter_on_impact").as_b(false);
            o.rb.impact_shatter_speed = jrb.get("impact_shatter_speed").as_f(4.0f);
        }
        if (jo.has("cloth_sim") && jo.get("cloth_sim").is_obj()) {
            const auto& jcl = jo.get("cloth_sim");
            o.cloth.enabled = jcl.get("enabled").as_b(true);
            o.cloth.cols = jcl.get("cols").as_i(16);
            o.cloth.rows = jcl.get("rows").as_i(10);
            o.cloth.width = jcl.get("width").as_f(20.0f);
            o.cloth.height = jcl.get("height").as_f(14.0f);
            o.cloth.pin_mode = jcl.get("pin_mode").as_s("left");
            o.cloth.wind = scene_io_detail::read_vec3(jcl.get("wind"), o.cloth.wind);
            o.cloth.wind_turbulence = jcl.get("wind_turbulence").as_f(6.5f);
            o.cloth.stiffness = jcl.get("stiffness").as_f(0.92f);
            o.cloth.damping = jcl.get("damping").as_f(0.025f);
        }
        sc.objects.push_back(std::move(o));
    }

    if (root.has("instances") && root.get("instances").is_arr()) {
        for (const auto& ji : root.get("instances").arr) {
            if (!ji.is_obj()) continue;
            std::string mname = ji.get("instance_of").as_s(ji.get("master").as_s(""));
            if (!mname.empty()) pending_instances.push_back({mname, &ji});
        }
    }

    if (sc.objects.empty()) {
        throw std::runtime_error("Scene must define at least one master object");
    }

    auto find_master_idx = [&](const std::string& name) -> int {
        for (size_t i = 0; i < sc.objects.size(); ++i) {
            if (sc.objects[i].name == name) return static_cast<int>(i);
        }
        return -1;
    };

    for (const auto& pe : pending_instances) {
        int mid = find_master_idx(pe.master_name);
        if (mid < 0 || !pe.node) continue;
        const JsonValue& jn = *pe.node;
        std::string bname = jn.get("name").as_s(pe.master_name + "_Inst");
        bool vis = jn.has("visible") ? jn.get("visible").as_b(true) : true;

        if (jn.has("transforms") && jn.get("transforms").is_arr()) {
            const auto& arr = jn.get("transforms").arr;
            sc.instances.reserve(sc.instances.size() + arr.size());
            for (size_t k = 0; k < arr.size(); ++k) {
                const auto& jt = arr[k];
                if (!jt.is_obj()) continue;
                SceneInstance si;
                si.name = bname + "_" + std::to_string(k);
                si.master_obj_idx = mid;
                si.pos = scene_io_detail::read_vec3(jt.get("pos").is_arr() ? jt.get("pos") : jt.get("position"), {0, 0, 0});
                si.rot_deg = scene_io_detail::read_vec3(jt.get("rot").is_arr() ? jt.get("rot") : jt.get("rotation"), {0, 0, 0});
                si.scale = scene_io_detail::read_vec3(jt.get("scale"), {1, 1, 1});
                si.visible = jt.has("visible") ? jt.get("visible").as_b(vis) : vis;
                sc.instances.push_back(std::move(si));
            }
        } else if (jn.has("grid") && jn.get("grid").is_obj()) {
            const auto& jg = jn.get("grid");
            int gnx = std::clamp(jg.get("nx").as_i(10), 1, 250);
            int gny = std::clamp(jg.get("ny").as_i(1), 1, 100);
            int gnz = std::clamp(jg.get("nz").as_i(10), 1, 250);
            Vec3 spacing = scene_io_detail::read_vec3(jg.get("spacing"), {12, 12, 12});
            Vec3 origin = scene_io_detail::read_vec3(jg.get("origin"), {0, 0, 0});
            Vec3 gscale = scene_io_detail::read_vec3(jg.get("scale"), {1, 1, 1});
            Vec3 grot = scene_io_detail::read_vec3(jg.get("rot"), {0, 0, 0});
            float jitter = jg.get("jitter").as_f(0.0f);
            uint32_t seed = static_cast<uint32_t>(jg.get("seed").as_i(77));
            Rng rng(seed, 1ULL);
            size_t total_g = static_cast<size_t>(gnx) * gny * gnz;
            sc.instances.reserve(sc.instances.size() + total_g);
            float ox = -0.5f * static_cast<float>(gnx - 1) * spacing.x;
            float oz = -0.5f * static_cast<float>(gnz - 1) * spacing.z;
            for (int iy = 0; iy < gny; ++iy) {
                for (int iz = 0; iz < gnz; ++iz) {
                    for (int ix = 0; ix < gnx; ++ix) {
                        SceneInstance si;
                        si.master_obj_idx = mid;
                        si.visible = vis;
                        Vec3 jvec{0, 0, 0};
                        float ry = 0.0f;
                        if (jitter > 1e-5f) {
                            jvec = {(rng.next_f32() - 0.5f) * jitter * spacing.x,
                                    0.0f,
                                    (rng.next_f32() - 0.5f) * jitter * spacing.z};
                            ry = (rng.next_f32() - 0.5f) * 35.0f;
                        }
                        si.pos = origin + Vec3(ox + ix * spacing.x, iy * spacing.y, oz + iz * spacing.z) + jvec;
                        si.rot_deg = grot + Vec3(0, ry, 0);
                        si.scale = gscale;
                        sc.instances.push_back(std::move(si));
                    }
                }
            }
        } else {
            SceneInstance si;
            si.name = bname;
            si.master_obj_idx = mid;
            si.pos = scene_io_detail::read_vec3(jn.get("pos").is_arr() ? jn.get("pos") : jn.get("position"), {0, 0, 0});
            si.rot_deg = scene_io_detail::read_vec3(jn.get("rot").is_arr() ? jn.get("rot") : jn.get("rotation"), {0, 0, 0});
            si.scale = scene_io_detail::read_vec3(jn.get("scale"), {1, 1, 1});
            si.visible = vis;
            sc.instances.push_back(std::move(si));
        }
    }

    const JsonValue& em_arr = root.has("particle_emitters") ? root.get("particle_emitters") : root.get("emitters");
    if (em_arr.is_arr()) {
        for (const auto& je : em_arr.arr) {
            if (!je.is_obj()) continue;
            ParticleEmitterConfig pe;
            pe.enabled = je.get("enabled").as_b(true);
            pe.name = je.get("name").as_s("Particles");
            pe.parent = je.get("parent").as_s("");
            pe.origin = scene_io_detail::read_vec3(je.get("origin").is_arr() ? je.get("origin") : je.get("pos"), {0, 0, 0});
            pe.emit_dir = scene_io_detail::read_vec3(je.get("dir").is_arr() ? je.get("dir") : je.get("emit_dir"), {0, -1, 0});
            pe.spread_deg = je.get("spread_deg").as_f(22.0f);
            pe.speed_min = je.get("speed_min").as_f(12.0f);
            pe.speed_max = je.get("speed_max").as_f(26.0f);
            pe.rate = je.get("rate").as_f(120.0f);
            pe.lifetime = je.get("lifetime").as_f(0.75f);
            pe.gravity = scene_io_detail::read_vec3(je.get("gravity"), {0, -4.0f, 0});
            pe.drag = je.get("drag").as_f(0.8f);
            pe.size_start = je.get("size_start").as_f(1.4f);
            pe.size_end = je.get("size_end").as_f(0.2f);
            pe.color_start = scene_io_detail::read_vec3(je.get("color_start"), {1.0f, 0.82f, 0.35f});
            pe.color_end = scene_io_detail::read_vec3(je.get("color_end"), {1.0f, 0.22f, 0.05f});
            pe.emission_start = je.get("emission_start").as_f(9.0f);
            pe.emission_end = je.get("emission_end").as_f(0.5f);
            pe.seed = static_cast<uint32_t>(je.get("seed").as_i(1337));
            sc.emitters.push_back(std::move(pe));
        }
    }

    if (root.has("ik_chains") && root.get("ik_chains").is_arr()) {
        for (const auto& jik : root.get("ik_chains").arr) {
            if (!jik.is_obj()) continue;
            IKChainConfig ik;
            ik.name = jik.get("name").as_s("IKArm");
            ik.root_obj = jik.get("root_obj").as_s("");
            ik.mid_obj = jik.get("mid_obj").as_s("");
            ik.root_pos = scene_io_detail::read_vec3(jik.get("root_pos"), {0, 0, 0});
            ik.len1 = jik.get("len1").as_f(10.0f);
            ik.len2 = jik.get("len2").as_f(10.0f);
            ik.target_pos = scene_io_detail::read_vec3(jik.get("target_pos"), {10, 5, 0});
            ik.pole_pos = scene_io_detail::read_vec3(jik.get("pole_pos"), {0, 10, 10});
            ik.bone_forward_axis = scene_io_detail::read_vec3(jik.get("bone_axis"), {0, 1, 0});
            if (jik.has("anim") && jik.get("anim").is_obj()) {
                ik.target_anim = scene_io_detail::read_vec3_track(jik.get("anim").get("target"));
                ik.pole_anim = scene_io_detail::read_vec3_track(jik.get("anim").get("pole"));
            }
            sc.ik_chains.push_back(std::move(ik));
        }
    }

    sc.finalize_hierarchy_and_blas();
    if (run_physics_if_present && sc.has_simulation_work()) {
        simulate_scene_physics_and_vfx(sc);
    }
    return sc;
}

} // namespace axm

#endif
