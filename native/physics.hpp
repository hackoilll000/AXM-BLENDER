#ifndef AXM_PHYSICS_HPP
#define AXM_PHYSICS_HPP

#include "math3d.hpp"
#include "mesh.hpp"
#include "anim.hpp"
#include "cad_ops.hpp"
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <unordered_map>

namespace axm {

struct RigidBodyConfig {
    bool enabled = false;
    float mass = 1.0f;           // 0 = static collider, >0 = dynamic rigid body
    float restitution = 0.45f;   // bounce factor [0..1]
    float friction = 0.50f;      // Coulomb surface friction
    float linear_damping = 0.02f;
    float angular_damping = 0.05f;
    Vec3 velocity{0, 0, 0};
    Vec3 angular_velocity{0, 0, 0}; // rad/s
    std::string collider = "auto";  // auto | sphere | box
    bool shatter_on_impact = false;
    float impact_shatter_speed = 4.0f;
};

struct ClothSimConfig {
    bool enabled = false;
    int cols = 16;
    int rows = 10;
    float width = 20.0f;
    float height = 14.0f;
    std::string pin_mode = "left"; // left | top | top_corners | corners
    Vec3 wind{14.0f, 1.5f, 4.0f};
    float wind_turbulence = 6.5f;
    float stiffness = 0.92f;
    float damping = 0.025f;
    int solver_iters = 8;
};

struct ParticleEmitterConfig {
    bool enabled = false;
    std::string name = "Particles";
    std::string parent;
    Vec3 origin{0, 0, 0};
    Vec3 emit_dir{0, -1, 0};
    float spread_deg = 22.0f;
    float speed_min = 12.0f;
    float speed_max = 26.0f;
    float rate = 120.0f;          // particles/sec
    float lifetime = 0.75f;       // seconds
    Vec3 gravity{0, -4.0f, 0};
    float drag = 0.8f;
    float size_start = 1.4f;
    float size_end = 0.2f;
    Vec3 color_start{1.0f, 0.82f, 0.35f};
    Vec3 color_end{1.0f, 0.22f, 0.05f};
    float emission_start = 9.0f;
    float emission_end = 0.5f;
    uint32_t seed = 1337u;
};

struct SimulatedParticle {
    Vec3 pos{0, 0, 0};
    Vec3 vel{0, 0, 0};
    float radius = 1.0f;
    Vec3 color{1, 0.6f, 0.2f};
    float emission = 5.0f;
    float alpha = 1.0f;
    float age = 0.0f;
    float max_life = 1.0f;
};

struct PhysicsImpactEvent {
    int frame = 0;
    float time_sec = 0.0f;
    std::string body_a;
    std::string body_b;
    float impact_speed = 0.0f;
    Vec3 contact_point{0, 0, 0};
    bool triggered_shatter = false;
};

struct PhysicsWorldSettings {
    bool enabled = false;
    Vec3 gravity{0.0f, -28.0f, 0.0f}; // studio units (dm/s^2 scaled for dramatic 10-40 unit scenes)
    int substeps = 8;
};

// Lightweight 3D Voxel Smoke/Fire Grid (buoyancy + advection + turbulence)
struct FluidEmitterConfig {
    bool enabled = false;
    std::string name = "SmokeFire";
    Vec3 bounds_min{-14.0f, 0.0f, -14.0f};
    Vec3 bounds_max{14.0f, 34.0f, 14.0f};
    Vec3 source_pos{0.0f, 2.5f, 0.0f};
    float source_radius = 4.2f;
    float buoyancy = 16.0f;
    float dissipation = 0.85f;
    float temp_decay = 1.45f;
    float turbulence = 4.5f;
    Vec3 smoke_color{0.22f, 0.24f, 0.28f};
    Vec3 fire_color{1.0f, 0.42f, 0.08f};
    float fire_intensity = 4.5f;
    float density_scale = 0.22f;
    int nx = 20, ny = 28, nz = 20;
};

struct FluidFrame {
    std::vector<uint8_t> density; // [0..255] quantized smoke density
    std::vector<uint8_t> temp;    // [0..255] quantized heat / fire emission
};

inline std::vector<FluidFrame> simulate_fluid_grid(const FluidEmitterConfig& cfg, int frames, float duration_sec) {
    int nx = std::clamp(cfg.nx, 10, 36);
    int ny = std::clamp(cfg.ny, 12, 48);
    int nz = std::clamp(cfg.nz, 10, 36);
    size_t N = static_cast<size_t>(nx) * ny * nz;
    std::vector<FluidFrame> out(std::max(1, frames));
    if (!cfg.enabled) return out;

    Vec3 ext = cfg.bounds_max - cfg.bounds_min;
    Vec3 voxel{ext.x / nx, ext.y / ny, ext.z / nz};
    float frame_dt = (frames <= 1) ? 0.04f : (duration_sec / static_cast<float>(frames - 1));
    float dt = std::min(0.06f, std::max(0.01f, frame_dt));

    std::vector<float> dens(N, 0.0f), temp(N, 0.0f);
    std::vector<float> next_dens(N, 0.0f), next_temp(N, 0.0f);
    auto idx = [&](int x, int y, int z) -> size_t {
        x = std::clamp(x, 0, nx - 1);
        y = std::clamp(y, 0, ny - 1);
        z = std::clamp(z, 0, nz - 1);
        return (static_cast<size_t>(z) * ny + y) * nx + x;
    };
    auto trilerp = [&](const std::vector<float>& f, float gx, float gy, float gz) -> float {
        gx = std::clamp(gx, 0.0f, static_cast<float>(nx - 1));
        gy = std::clamp(gy, 0.0f, static_cast<float>(ny - 1));
        gz = std::clamp(gz, 0.0f, static_cast<float>(nz - 1));
        int x0 = static_cast<int>(gx), y0 = static_cast<int>(gy), z0 = static_cast<int>(gz);
        int x1 = std::min(nx - 1, x0 + 1), y1 = std::min(ny - 1, y0 + 1), z1 = std::min(nz - 1, z0 + 1);
        float tx = gx - x0, ty = gy - y0, tz = gz - z0;
        auto l = [](float a, float b, float t) { return a + (b - a) * t; };
        float c00 = l(f[idx(x0,y0,z0)], f[idx(x1,y0,z0)], tx);
        float c10 = l(f[idx(x0,y1,z0)], f[idx(x1,y1,z0)], tx);
        float c01 = l(f[idx(x0,y0,z1)], f[idx(x1,y0,z1)], tx);
        float c11 = l(f[idx(x0,y1,z1)], f[idx(x1,y1,z1)], tx);
        return l(l(c00, c10, ty), l(c01, c11, ty), tz);
    };

    for (int f = 0; f < frames; ++f) {
        float t = f * dt;
        // Inject fuel/smoke at burner source_pos
        for (int z = 0; z < nz; ++z) {
            for (int y = 0; y < ny; ++y) {
                for (int x = 0; x < nx; ++x) {
                    Vec3 wp{
                        cfg.bounds_min.x + (x + 0.5f) * voxel.x,
                        cfg.bounds_min.y + (y + 0.5f) * voxel.y,
                        cfg.bounds_min.z + (z + 0.5f) * voxel.z
                    };
                    float d = length(wp - cfg.source_pos);
                    if (d < cfg.source_radius) {
                        float k = 1.0f - d / cfg.source_radius;
                        float pulse = 0.85f + 0.15f * std::sin(t * 14.0f + wp.x * 0.7f);
                        size_t id = idx(x, y, z);
                        dens[id] = std::min(1.0f, dens[id] + k * 0.9f * pulse);
                        temp[id] = std::min(1.0f, temp[id] + k * 1.15f * pulse);
                    }
                }
            }
        }

        // Quantize snapshot for fast lock-free rendering
        out[f].density.resize(N);
        out[f].temp.resize(N);
        for (size_t i = 0; i < N; ++i) {
            out[f].density[i] = static_cast<uint8_t>(std::clamp(dens[i] * 255.0f, 0.0f, 255.0f));
            out[f].temp[i]    = static_cast<uint8_t>(std::clamp(temp[i] * 255.0f, 0.0f, 255.0f));
        }

        // Semi-Lagrangian buoyant advection + curl swirl
        float damp_d = std::max(0.0f, 1.0f - cfg.dissipation * dt * 0.35f);
        float damp_t = std::max(0.0f, 1.0f - cfg.temp_decay * dt * 0.55f);
        #pragma omp parallel for schedule(static)
        for (int z = 0; z < nz; ++z) {
            for (int y = 0; y < ny; ++y) {
                for (int x = 0; x < nx; ++x) {
                    size_t id = idx(x, y, z);
                    float local_t = temp[id];
                    float vy = cfg.buoyancy * (0.25f + local_t * 1.35f);
                    float vx = std::sin(y * 0.45f + t * 5.2f + z * 0.35f) * cfg.turbulence;
                    float vz = std::cos(y * 0.42f + t * 4.7f + x * 0.35f) * cfg.turbulence;

                    float gx = static_cast<float>(x) - (vx * dt) / std::max(0.05f, voxel.x);
                    float gy = static_cast<float>(y) - (vy * dt) / std::max(0.05f, voxel.y);
                    float gz = static_cast<float>(z) - (vz * dt) / std::max(0.05f, voxel.z);

                    next_dens[id] = trilerp(dens, gx, gy, gz) * damp_d;
                    next_temp[id] = trilerp(temp, gx, gy, gz) * damp_t;
                }
            }
        }
        dens.swap(next_dens);
        temp.swap(next_temp);
    }
    return out;
}

namespace phys_detail {

inline void compute_rb_shape(const Mesh& m, const Vec3& scl, const std::string& collider_pref,
                             bool& is_sphere, float& radius, Vec3& half_ext, Vec3& local_offset) {
    Vec3 ext = m.bounds.extent();
    half_ext = {
        std::max(0.15f, ext.x * std::fabs(scl.x) * 0.5f),
        std::max(0.15f, ext.y * std::fabs(scl.y) * 0.5f),
        std::max(0.15f, ext.z * std::fabs(scl.z) * 0.5f)
    };
    local_offset = m.bounds.center() * scl;

    if (collider_pref == "sphere") {
        is_sphere = true;
    } else if (collider_pref == "box") {
        is_sphere = false;
    } else {
        // Heuristic: spherical if aspect ratio ~1 and > 100 tris with non-box hints
        float max_e = std::max({half_ext.x, half_ext.y, half_ext.z});
        float min_e = std::min({half_ext.x, half_ext.y, half_ext.z});
        std::string nm = m.name;
        for (char& c : nm) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        is_sphere = (!m.is_box && !m.is_rounded_box && (nm.find("sphere") != std::string::npos || nm.find("ball") != std::string::npos || (min_e / std::max(1e-4f, max_e) > 0.85f && m.tris.size() > 80)));
    }
    radius = is_sphere ? std::max({half_ext.x, half_ext.y, half_ext.z}) : length(half_ext);
}

struct RBState {
    int obj_idx = -1;
    std::string name;
    bool dynamic = false;
    bool active = true;
    bool is_sphere = false;
    float mass = 1.0f;
    float inv_mass = 1.0f;
    float restitution = 0.45f;
    float friction = 0.5f;
    float lin_damp = 0.02f;
    float ang_damp = 0.05f;
    float radius = 5.0f;
    Vec3 half_ext{5, 5, 5};
    Vec3 inv_inertia{1, 1, 1};
    Vec3 local_offset{0, 0, 0};

    Vec3 pos{0, 0, 0};       // center-of-mass world position
    Quat rot{0, 0, 0, 1};
    Vec3 vel{0, 0, 0};
    Vec3 ang_vel{0, 0, 0};

    bool shatter_on_impact = false;
    bool shattered = false;
    float shatter_speed = 4.0f;
    float shatter_time = -1.0f;
    bool ground_contact = false;
};

inline Vec3 world_inv_inertia_mul(const RBState& b, const Vec3& torque) {
    // Rotate torque to body-local space (q^-1), scale by inv_inertia, rotate back
    Quat qinv{-b.rot.x, -b.rot.y, -b.rot.z, b.rot.w};
    Vec3 loc = qinv.rotate_vec(torque);
    Vec3 res = {loc.x * b.inv_inertia.x, loc.y * b.inv_inertia.y, loc.z * b.inv_inertia.z};
    return b.rot.rotate_vec(res);
}

inline void resolve_contact_impulse(RBState& A, RBState* B,
                                    const Vec3& contact_pt, const Vec3& normal_b_to_a,
                                    float penetration, float restitution_override = -1.0f) {
    // normal points from B toward A (or +Y for ground -> pushes A along +normal)
    float inv_m_a = A.dynamic ? A.inv_mass : 0.0f;
    float inv_m_b = (B && B->dynamic) ? B->inv_mass : 0.0f;
    float total_inv_m = inv_m_a + inv_m_b;
    if (total_inv_m < 1e-8f) return;

    // 1. Strict positional separation (zero sinking & zero overlap)
    if (penetration > 0.0f) {
        Vec3 corr = normal_b_to_a * (penetration / total_inv_m);
        if (A.dynamic) A.pos += corr * inv_m_a;
        if (B && B->dynamic) B->pos -= corr * inv_m_b;
    }

    Vec3 ra = contact_pt - A.pos;
    Vec3 rb = B ? (contact_pt - B->pos) : Vec3(0, 0, 0);
    Vec3 va = A.vel + cross(A.ang_vel, ra);
    Vec3 vb = B ? (B->vel + cross(B->ang_vel, rb)) : Vec3(0, 0, 0);
    Vec3 v_rel = va - vb;

    float vn = dot(v_rel, normal_b_to_a);
    if (vn >= 0.0f) return; // Separating

    float e = (restitution_override >= 0.0f)
              ? restitution_override
              : (B ? std::min(A.restitution, B->restitution) : A.restitution);
    // Kill resting micro-bounce jitter
    if (-vn < 0.85f) e = 0.0f;

    Vec3 ang_a = A.dynamic ? cross(world_inv_inertia_mul(A, cross(ra, normal_b_to_a)), ra) : Vec3(0, 0, 0);
    Vec3 ang_b = (B && B->dynamic) ? cross(world_inv_inertia_mul(*B, cross(rb, normal_b_to_a)), rb) : Vec3(0, 0, 0);
    float denom = total_inv_m + dot(ang_a + ang_b, normal_b_to_a);
    if (denom < 1e-8f) return;

    float jn = -(1.0f + e) * vn / denom;
    Vec3 impulse = normal_b_to_a * jn;

    if (A.dynamic) {
        A.vel += impulse * inv_m_a;
        A.ang_vel += world_inv_inertia_mul(A, cross(ra, impulse));
    }
    if (B && B->dynamic) {
        B->vel -= impulse * inv_m_b;
        B->ang_vel -= world_inv_inertia_mul(*B, cross(rb, impulse));
    }

    // Recompute tangential velocity for Coulomb friction
    va = A.vel + cross(A.ang_vel, ra);
    vb = B ? (B->vel + cross(B->ang_vel, rb)) : Vec3(0, 0, 0);
    v_rel = va - vb;
    Vec3 tangent = v_rel - normal_b_to_a * dot(v_rel, normal_b_to_a);
    float tlen = length(tangent);
    if (tlen > 1e-5f) {
        tangent = tangent / tlen;
        Vec3 ta = A.dynamic ? cross(world_inv_inertia_mul(A, cross(ra, tangent)), ra) : Vec3(0, 0, 0);
        Vec3 tb = (B && B->dynamic) ? cross(world_inv_inertia_mul(*B, cross(rb, tangent)), rb) : Vec3(0, 0, 0);
        float tdenom = total_inv_m + dot(ta + tb, tangent);
        if (tdenom > 1e-8f) {
            float mu = B ? std::sqrt(A.friction * B->friction) : A.friction;
            float jt = -dot(v_rel, tangent) / tdenom;
            float max_jt = mu * std::fabs(jn);
            jt = std::clamp(jt, -max_jt, max_jt);
            Vec3 fimp = tangent * jt;
            if (A.dynamic) {
                A.vel += fimp * inv_m_a;
                A.ang_vel += world_inv_inertia_mul(A, cross(ra, fimp));
            }
            if (B && B->dynamic) {
                B->vel -= fimp * inv_m_b;
                B->ang_vel -= world_inv_inertia_mul(*B, cross(rb, fimp));
            }
        }
    }
}

// Compute world-space OBB half-extents projected onto a test axis or closest point on OBB to sphere center
inline Vec3 closest_point_on_obb(const RBState& box, const Vec3& pt) {
    Quat qinv{-box.rot.x, -box.rot.y, -box.rot.z, box.rot.w};
    Vec3 loc = qinv.rotate_vec(pt - box.pos);
    Vec3 clamped{
        std::clamp(loc.x, -box.half_ext.x, box.half_ext.x),
        std::clamp(loc.y, -box.half_ext.y, box.half_ext.y),
        std::clamp(loc.z, -box.half_ext.z, box.half_ext.z)
    };
    return box.pos + box.rot.rotate_vec(clamped);
}

inline AABB rb_world_aabb(const RBState& b) {
    if (b.is_sphere) {
        return {b.pos - Vec3(b.radius, b.radius, b.radius), b.pos + Vec3(b.radius, b.radius, b.radius)};
    }
    AABB a;
    for (int ix = -1; ix <= 1; ix += 2)
        for (int iy = -1; iy <= 1; iy += 2)
            for (int iz = -1; iz <= 1; iz += 2)
                a.expand(b.pos + b.rot.rotate_vec({b.half_ext.x * ix, b.half_ext.y * iy, b.half_ext.z * iz}));
    return a;
}

} // namespace phys_detail

// Generate an indexed grid Cloth Mesh cleanly
inline Mesh build_cloth_grid_mesh(const ClothSimConfig& cc, const std::vector<Vec3>& verts_in) {
    int cols = std::max(2, cc.cols);
    int rows = std::max(2, cc.rows);
    Mesh m;
    m.name = "ClothSim";
    m.verts = verts_in;
    m.uvs.resize(static_cast<size_t>(cols) * rows);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            m.uvs[static_cast<size_t>(r) * cols + c] = {
                static_cast<float>(c) / static_cast<float>(cols - 1),
                1.0f - static_cast<float>(r) / static_cast<float>(rows - 1)
            };
        }
    }
    m.tris.reserve(static_cast<size_t>(cols - 1) * (rows - 1) * 2);
    for (int r = 0; r < rows - 1; ++r) {
        for (int c = 0; c < cols - 1; ++c) {
            int i00 = r * cols + c;
            int i10 = i00 + 1;
            int i01 = (r + 1) * cols + c;
            int i11 = i01 + 1;
            m.tris.push_back({i00, i01, i11});
            m.tris.push_back({i00, i11, i10});
        }
    }
    m.recompute_bounds_and_normals();
    return m;
}

// Run PBD Spring-Grid Cloth simulation across [0..duration_sec] and return per-frame local-space vertex buffers
inline std::vector<std::vector<Vec3>> simulate_cloth_pbd(const ClothSimConfig& cc, int frames, float duration_sec,
                                                         const Vec3& gravity) {
    int cols = std::clamp(cc.cols, 3, 48);
    int rows = std::clamp(cc.rows, 3, 48);
    size_t N = static_cast<size_t>(cols) * rows;
    float dx = cc.width / static_cast<float>(cols - 1);
    float dy = cc.height / static_cast<float>(rows - 1);

    std::vector<Vec3> pos(N), prev_pos(N);
    std::vector<uint8_t> pinned(N, 0);

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            size_t idx = static_cast<size_t>(r) * cols + c;
            float x = c * dx - cc.width * 0.5f;
            float y = (rows - 1 - r) * dy - cc.height * 0.5f;
            pos[idx] = {x, y, 0.0f};
            prev_pos[idx] = pos[idx];

            if (cc.pin_mode == "top") {
                if (r == 0) pinned[idx] = 1;
            } else if (cc.pin_mode == "top_corners") {
                if (r == 0 && (c == 0 || c == cols - 1)) pinned[idx] = 1;
            } else if (cc.pin_mode == "corners") {
                if ((r == 0 || r == rows - 1) && (c == 0 || c == cols - 1)) pinned[idx] = 1;
            } else { // "left" flag pole default
                if (c == 0) pinned[idx] = 1;
            }
        }
    }

    struct Spring { int a, b; float rest; float comp; };
    std::vector<Spring> springs;
    auto add_sp = [&](int r0, int c0, int r1, int c1, float comp) {
        if (r0 < 0 || r0 >= rows || c0 < 0 || c0 >= cols ||
            r1 < 0 || r1 >= rows || c1 < 0 || c1 >= cols) return;
        int a = r0 * cols + c0;
        int b = r1 * cols + c1;
        springs.push_back({a, b, length(pos[b] - pos[a]), comp});
    };
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            add_sp(r, c, r, c + 1, cc.stiffness);       // structural H
            add_sp(r, c, r + 1, c, cc.stiffness);       // structural V
            add_sp(r, c, r + 1, c + 1, cc.stiffness * 0.7f); // shear
            add_sp(r + 1, c, r, c + 1, cc.stiffness * 0.7f); // shear
            add_sp(r, c, r, c + 2, cc.stiffness * 0.35f);    // bend H
            add_sp(r, c, r + 2, c, cc.stiffness * 0.35f);    // bend V
        }
    }

    std::vector<std::vector<Vec3>> out_frames(std::max(1, frames));
    int substeps = 4;
    float frame_dt = (frames <= 1) ? 0.0f : (duration_sec / static_cast<float>(frames - 1));
    float dt = (frame_dt > 1e-6f ? frame_dt : (1.0f / 24.0f)) / static_cast<float>(substeps);

    out_frames[0] = pos;
    for (int f = 1; f < frames; ++f) {
        float t_base = static_cast<float>(f - 1) * frame_dt;
        for (int step = 0; step < substeps; ++step) {
            float t = t_base + step * dt;
            // Verlet step with spatial aerodynamic wave wind + gravity
            for (size_t i = 0; i < N; ++i) {
                if (pinned[i]) continue;
                Vec3 vel = (pos[i] - prev_pos[i]) * (1.0f - cc.damping);
                prev_pos[i] = pos[i];
                float phase = t * 7.5f + pos[i].x * 0.45f + pos[i].y * 0.32f;
                Vec3 gust{
                    cc.wind.x + std::sin(phase * 1.1f) * cc.wind_turbulence * 0.5f,
                    cc.wind.y + std::cos(phase * 1.4f) * cc.wind_turbulence * 0.25f,
                    cc.wind.z + std::sin(phase * 1.7f) * cc.wind_turbulence
                };
                Vec3 acc = gravity * 0.35f + gust;
                pos[i] += vel + acc * (dt * dt);
            }

            // Distance constraints
            for (int it = 0; it < std::max(2, cc.solver_iters); ++it) {
                for (const auto& sp : springs) {
                    Vec3 d = pos[sp.b] - pos[sp.a];
                    float len = length(d);
                    if (len < 1e-6f) continue;
                    float diff = (len - sp.rest) / len;
                    bool pa = pinned[sp.a] != 0;
                    bool pb = pinned[sp.b] != 0;
                    if (pa && pb) continue;
                    Vec3 corr = d * (diff * sp.comp);
                    if (pa) pos[sp.b] = pos[sp.b] - corr;
                    else if (pb) pos[sp.a] = pos[sp.a] + corr;
                    else {
                        pos[sp.a] = pos[sp.a] + corr * 0.5f;
                        pos[sp.b] = pos[sp.b] - corr * 0.5f;
                    }
                }
            }
        }
        out_frames[f] = pos;
    }
    return out_frames;
}

// Simulate entire scene's rigid bodies, impact fracture shards, PBD cloth, and particle emitters!
template <typename SceneT>
inline void simulate_scene_physics_and_vfx(SceneT& sc, int override_frames = 0) {
    int fps = std::max(1, sc.fps);
    int total_frames = (override_frames > 0)
        ? override_frames
        : std::max(2, static_cast<int>(std::ceil(sc.duration_sec * fps)) + 1);
    float duration = sc.duration_sec;
    float frame_dt = (total_frames <= 1) ? (1.0f / fps) : (duration / static_cast<float>(total_frames - 1));
    int substeps = std::clamp(std::max(sc.physics.substeps, 10), 10, 32);
    float sub_dt = frame_dt / static_cast<float>(substeps);

    sc.impact_events.clear();
    sc.simulated_frames = total_frames;

    // 1. Initialize PBD cloth objects
    for (auto& o : sc.objects) {
        if (!o.cloth.enabled) continue;
        std::vector<Vec3> rest;
        rest.resize(static_cast<size_t>(std::clamp(o.cloth.cols, 3, 48)) * std::clamp(o.cloth.rows, 3, 48));
        o.cloth_frames = simulate_cloth_pbd(o.cloth, total_frames, duration, sc.physics.gravity);
        if (!o.cloth_frames.empty()) {
            Material saved_mat = o.mesh.mat;
            std::string saved_name = o.mesh.name;
            o.mesh = build_cloth_grid_mesh(o.cloth, o.cloth_frames[0]);
            o.mesh.mat = saved_mat;
            o.mesh.name = saved_name;
            o.deforming = true;
        }
    }

    // 2. Initialize Rigid-Body Simulation + Pre-built Shatter Shards
    bool any_rb = false;
    for (const auto& o : sc.objects) {
        if (o.rb.enabled) { any_rb = true; break; }
    }

    if (any_rb || sc.physics.enabled) {
        std::vector<phys_detail::RBState> bodies;
        bodies.reserve(sc.objects.size() + 32);

        // Pre-prepare shatter shards if any body has shatter_on_impact + fracture_pieces > 1
        struct PendingShatter {
            int parent_body_idx;
            int obj_idx;
            int pieces;
            uint32_t seed;
            std::vector<int> shard_body_indices;
        };
        std::vector<PendingShatter> shatter_groups;

        using ObjT = std::decay_t<decltype(sc.objects[0])>;
        // First handle immediate fractures (fracture_pieces > 1 && !shatter_on_impact) by replacing/spawning shards
        size_t orig_count = sc.objects.size();
        std::vector<ObjT> immediate_shards;
        for (size_t oi = 0; oi < orig_count; ++oi) {
            auto& o = sc.objects[oi];
            if (o.fracture_pieces > 1 && !o.rb.shatter_on_impact && o.rb.enabled && o.rb.mass > 0.0f) {
                auto shards = fracture_mesh(o.mesh, o.fracture_pieces, o.fracture_seed);
                if (shards.size() > 1) {
                    o.visible = false;
                    o.rb.enabled = false;
                    auto o_copy = o;
                    Vec3 base_ctr = o_copy.mesh.bounds.center();
                    float shard_mass = std::max(0.05f, o_copy.rb.mass / static_cast<float>(shards.size()));
                    for (size_t si = 0; si < shards.size(); ++si) {
                        Mesh sm = shards[si];
                        Vec3 sctr = sm.bounds.center();
                        for (auto& v : sm.verts) v = v - sctr;
                        sm.recompute_bounds_and_normals();
                        auto sobj = o_copy;
                        sobj.name = o_copy.name + "_Shard_" + std::to_string(si);
                        sobj.mesh = std::move(sm);
                        sobj.visible = true;
                        sobj.fracture_pieces = 0;
                        sobj.pos = o_copy.pos + rotate_euler_deg(sctr * o_copy.scale, o_copy.rot_deg);
                        sobj.rb = o_copy.rb;
                        sobj.rb.enabled = true;
                        sobj.rb.mass = shard_mass;
                        Vec3 outward = length_sq(sctr - base_ctr) > 1e-6f ? normalize(sctr - base_ctr) : Vec3(0, 1, 0);
                        sobj.rb.velocity = o_copy.rb.velocity + outward * 4.5f;
                        sobj.rb.angular_velocity = o_copy.rb.angular_velocity + cross(outward, Vec3(0, 1, 0)) * 3.5f;
                        sobj.anim = ObjectAnim{};
                        immediate_shards.push_back(std::move(sobj));
                    }
                }
            }
        }
        for (auto& ns : immediate_shards) sc.objects.push_back(std::move(ns));

        // Rebuild body states for all RB-enabled objects (collect dormant impact shards into temp list first)
        size_t rb_scan_count = sc.objects.size();
        struct DormantShardSpawn {
            ObjT obj;
            phys_detail::RBState rb_st;
            size_t group_idx;
        };
        std::vector<DormantShardSpawn> dormant_spawns;

        for (size_t oi = 0; oi < rb_scan_count; ++oi) {
            const auto o_copy = sc.objects[oi];
            if (!o_copy.rb.enabled) continue;
            phys_detail::RBState st;
            st.obj_idx = static_cast<int>(oi);
            st.name = o_copy.name;
            st.dynamic = (o_copy.rb.mass > 0.0f);
            st.mass = std::max(0.01f, o_copy.rb.mass);
            st.inv_mass = st.dynamic ? (1.0f / st.mass) : 0.0f;
            st.restitution = std::clamp(o_copy.rb.restitution, 0.0f, 0.98f);
            st.friction = std::clamp(o_copy.rb.friction, 0.0f, 1.5f);
            st.lin_damp = std::clamp(o_copy.rb.linear_damping, 0.0f, 0.5f);
            st.ang_damp = std::clamp(o_copy.rb.angular_damping, 0.0f, 0.5f);
            st.vel = o_copy.rb.velocity;
            st.ang_vel = o_copy.rb.angular_velocity;
            st.shatter_on_impact = o_copy.rb.shatter_on_impact && (o_copy.fracture_pieces > 1);
            st.shatter_speed = o_copy.rb.impact_shatter_speed;

            phys_detail::compute_rb_shape(o_copy.mesh, o_copy.scale, o_copy.rb.collider, st.is_sphere, st.radius, st.half_ext, st.local_offset);

            if (st.is_sphere) {
                float I = 0.4f * st.mass * st.radius * st.radius;
                float invI = 1.0f / std::max(1e-4f, I);
                st.inv_inertia = {invI, invI, invI};
            } else {
                Vec3 d = st.half_ext * 2.0f;
                float Ix = (1.0f / 12.0f) * st.mass * (d.y * d.y + d.z * d.z);
                float Iy = (1.0f / 12.0f) * st.mass * (d.x * d.x + d.z * d.z);
                float Iz = (1.0f / 12.0f) * st.mass * (d.x * d.x + d.y * d.y);
                st.inv_inertia = {1.0f / std::max(1e-4f, Ix), 1.0f / std::max(1e-4f, Iy), 1.0f / std::max(1e-4f, Iz)};
            }

            st.rot = Quat::from_euler_deg(o_copy.rot_deg);
            st.pos = o_copy.pos + st.rot.rotate_vec(st.local_offset);
            int bidx = static_cast<int>(bodies.size());
            bodies.push_back(st);

            if (st.shatter_on_impact) {
                auto shards = fracture_mesh(o_copy.mesh, o_copy.fracture_pieces, o_copy.fracture_seed);
                if (shards.size() > 1) {
                    size_t gidx = shatter_groups.size();
                    shatter_groups.push_back({bidx, static_cast<int>(oi), o_copy.fracture_pieces, o_copy.fracture_seed, {}});
                    float shard_mass = std::max(0.05f, o_copy.rb.mass / static_cast<float>(shards.size()));
                    for (size_t si = 0; si < shards.size(); ++si) {
                        Mesh sm = shards[si];
                        Vec3 sctr = sm.bounds.center();
                        for (auto& v : sm.verts) v = v - sctr;
                        sm.recompute_bounds_and_normals();
                        auto sobj = o_copy;
                        sobj.name = o_copy.name + "_Shard_" + std::to_string(si);
                        sobj.mesh = std::move(sm);
                        sobj.fracture_pieces = 0;
                        sobj.rb.shatter_on_impact = false;
                        sobj.rb.mass = shard_mass;
                        sobj.visible = true;
                        sobj.visible_start = 1e9f;
                        sobj.visible_end = 1e9f;
                        sobj.anim = ObjectAnim{};

                        phys_detail::RBState sst;
                        sst.name = sobj.name;
                        sst.dynamic = true;
                        sst.active = false;
                        sst.mass = shard_mass;
                        sst.inv_mass = 1.0f / shard_mass;
                        sst.restitution = st.restitution;
                        sst.friction = st.friction;
                        sst.lin_damp = st.lin_damp;
                        sst.ang_damp = st.ang_damp;
                        phys_detail::compute_rb_shape(sobj.mesh, sobj.scale, "box",
                                                      sst.is_sphere, sst.radius, sst.half_ext, sst.local_offset);
                        Vec3 d = sst.half_ext * 2.0f;
                        sst.inv_inertia = {
                            12.0f / std::max(1e-4f, shard_mass * (d.y * d.y + d.z * d.z)),
                            12.0f / std::max(1e-4f, shard_mass * (d.x * d.x + d.z * d.z)),
                            12.0f / std::max(1e-4f, shard_mass * (d.x * d.x + d.y * d.y))
                        };
                        sst.pos = sctr;
                        dormant_spawns.push_back({std::move(sobj), sst, gidx});
                    }
                }
            }
        }

        for (auto& ds : dormant_spawns) {
            int new_oi = static_cast<int>(sc.objects.size());
            ds.rb_st.obj_idx = new_oi;
            sc.objects.push_back(std::move(ds.obj));
            int sbidx = static_cast<int>(bodies.size());
            bodies.push_back(ds.rb_st);
            shatter_groups[ds.group_idx].shard_body_indices.push_back(sbidx);
        }

        // Clear existing pos/rot anim tracks on dynamic bodies so baked physics drives them
        for (const auto& b : bodies) {
            if (b.dynamic) {
                sc.objects[b.obj_idx].anim.pos.keys.clear();
                sc.objects[b.obj_idx].anim.rot.keys.clear();
            }
        }

        auto record_frame_keys = [&](float t_sec) {
            for (const auto& b : bodies) {
                if (!b.dynamic || !b.active) continue;
                auto& obj = sc.objects[b.obj_idx];
                Vec3 obj_origin = b.pos - b.rot.rotate_vec(b.local_offset);
                obj.anim.pos.keys.push_back({t_sec, obj_origin, Easing::Linear});
                obj.anim.rot.keys.push_back({t_sec, b.rot.to_euler_deg(), Easing::Linear});
            }
        };

        auto trigger_shatter = [&](phys_detail::RBState& parent, float t_sec, const Vec3& impact_normal) {
            if (parent.shattered || !parent.shatter_on_impact) return;
            parent.shattered = true;
            parent.active = false;
            parent.shatter_time = t_sec;
            sc.objects[parent.obj_idx].visible_end = t_sec;

            for (const auto& pg : shatter_groups) {
                if (bodies[pg.parent_body_idx].obj_idx != parent.obj_idx) continue;
                Vec3 parent_mesh_ctr = sc.objects[parent.obj_idx].mesh.bounds.center();
                Rng rng(static_cast<uint64_t>(pg.seed) * 2654435761ULL + 17ULL, 5ULL);
                for (int sbidx : pg.shard_body_indices) {
                    auto& sb = bodies[sbidx];
                    Vec3 orig_sctr = sb.pos;
                    sb.local_offset = {0, 0, 0};
                    Vec3 rel = (orig_sctr - parent_mesh_ctr) * sc.objects[parent.obj_idx].scale;
                    sb.rot = parent.rot;
                    sb.pos = parent.pos + parent.rot.rotate_vec(rel - parent.local_offset);
                    sb.active = true;
                    Vec3 radial = length_sq(rel) > 1e-5f ? normalize(parent.rot.rotate_vec(rel)) : impact_normal;
                    float blast = 5.5f + rng.next_f32() * 6.5f;
                    sb.vel = parent.vel * 0.65f + radial * blast + impact_normal * (3.0f + rng.next_f32() * 3.0f);
                    sb.ang_vel = Vec3((rng.next_f32() - 0.5f) * 9.0f, (rng.next_f32() - 0.5f) * 9.0f, (rng.next_f32() - 0.5f) * 9.0f);
                    sc.objects[sb.obj_idx].visible_start = t_sec;
                    Vec3 shard_origin = sb.pos;
                    sc.objects[sb.obj_idx].anim.pos.keys.push_back({t_sec, shard_origin, Easing::Linear});
                    sc.objects[sb.obj_idx].anim.rot.keys.push_back({t_sec, sb.rot.to_euler_deg(), Easing::Linear});
                }
            }
        };

        std::unordered_map<std::string, float> last_impact_time;

        record_frame_keys(0.0f);
        for (int f = 1; f < total_frames; ++f) {
            float t_frame_start = static_cast<float>(f - 1) * frame_dt;
            for (int step = 0; step < substeps; ++step) {
                float t_cur = t_frame_start + static_cast<float>(step + 1) * sub_dt;

                // Integrate forces & positions
                for (auto& b : bodies) {
                    if (!b.active) continue;
                    if (!b.dynamic) {
                        // Sync static collider with its animated transform if any
                        const auto& o = sc.objects[b.obj_idx];
                        Vec3 cur_p = o.anim.pos.evaluate(t_cur, o.pos);
                        Vec3 cur_r = o.anim.rot.evaluate(t_cur, o.rot_deg);
                        b.rot = Quat::from_euler_deg(cur_r);
                        b.pos = cur_p + b.rot.rotate_vec(b.local_offset);
                        continue;
                    }
                    b.vel += sc.physics.gravity * sub_dt;
                    b.vel *= std::max(0.0f, 1.0f - b.lin_damp * sub_dt);
                    b.ang_vel *= std::max(0.0f, 1.0f - b.ang_damp * sub_dt);
                    b.pos += b.vel * sub_dt;

                    // Quaternion exponential angular update
                    float w_mag = length(b.ang_vel);
                    if (w_mag > 1e-6f) {
                        Quat dq = Quat::from_axis_angle(b.ang_vel / w_mag, w_mag * sub_dt);
                        b.rot = (dq * b.rot).normalized();
                    }
                }

                // Ground plane collisions (y = sc.floor_y)
                for (auto& b : bodies) {
                    if (!b.active || !b.dynamic) continue;
                    b.ground_contact = false;
                    if (b.is_sphere) {
                        float min_y = b.pos.y - b.radius;
                        if (min_y < sc.floor_y) {
                            b.ground_contact = true;
                            float pen = sc.floor_y - min_y;
                            Vec3 contact = {b.pos.x, sc.floor_y, b.pos.z};
                            float impact_spd = -b.vel.y;
                            bool will_shatter = (b.shatter_on_impact && !b.shattered && impact_spd >= b.shatter_speed);
                            if (impact_spd > 1.2f) {
                                std::string k = b.name + "|ground";
                                if (!last_impact_time.count(k) || (t_cur - last_impact_time[k] > 0.08f)) {
                                    last_impact_time[k] = t_cur;
                                    sc.impact_events.push_back({f, t_cur, b.name, "Ground", impact_spd, contact, will_shatter});
                                }
                            }
                            phys_detail::resolve_contact_impulse(b, nullptr, contact, {0, 1, 0}, pen);
                            if (will_shatter) trigger_shatter(b, t_cur, {0, 1, 0});
                        }
                    } else {
                        // OBB corners vs floor_y
                        Vec3 deepest_sum{0, 0, 0};
                        float min_corner_y = 1e20f;
                        int below_cnt = 0;
                        for (int ix = -1; ix <= 1; ix += 2) {
                            for (int iy = -1; iy <= 1; iy += 2) {
                                for (int iz = -1; iz <= 1; iz += 2) {
                                    Vec3 c = b.pos + b.rot.rotate_vec({b.half_ext.x * ix, b.half_ext.y * iy, b.half_ext.z * iz});
                                    if (c.y < sc.floor_y) {
                                        if (c.y < min_corner_y) min_corner_y = c.y;
                                        deepest_sum += c;
                                        below_cnt++;
                                    }
                                }
                            }
                        }
                        if (below_cnt > 0) {
                            b.ground_contact = true;
                            Vec3 contact = deepest_sum / static_cast<float>(below_cnt);
                            float pen = sc.floor_y - min_corner_y;
                            Vec3 vc = b.vel + cross(b.ang_vel, contact - b.pos);
                            float impact_spd = -vc.y;
                            bool will_shatter = (b.shatter_on_impact && !b.shattered && impact_spd >= b.shatter_speed);
                            if (impact_spd > 1.2f) {
                                std::string k = b.name + "|ground";
                                if (!last_impact_time.count(k) || (t_cur - last_impact_time[k] > 0.08f)) {
                                    last_impact_time[k] = t_cur;
                                    sc.impact_events.push_back({f, t_cur, b.name, "Ground", impact_spd, contact, will_shatter});
                                }
                            }
                            phys_detail::resolve_contact_impulse(b, nullptr, contact, {0, 1, 0}, pen);
                            if (will_shatter) trigger_shatter(b, t_cur, {0, 1, 0});
                        }
                    }
                    // Sleep-damping threshold when resting flat against floor
                    if (b.ground_contact && !b.shattered &&
                        length(b.vel) < 0.16f && length(b.ang_vel) < 0.14f) {
                        b.vel *= 0.2f;
                        b.ang_vel *= 0.15f;
                        if (length(b.vel) < 0.03f) b.vel = {0, 0, 0};
                        if (length(b.ang_vel) < 0.03f) b.ang_vel = {0, 0, 0};
                    }
                }

                // Pairwise Body-Body collisions
                for (size_t i = 0; i < bodies.size(); ++i) {
                    auto& A = bodies[i];
                    if (!A.active) continue;
                    AABB ab = phys_detail::rb_world_aabb(A);
                    for (size_t j = i + 1; j < bodies.size(); ++j) {
                        auto& B = bodies[j];
                        if (!B.active) continue;
                        if (!A.dynamic && !B.dynamic) continue;
                        AABB bb = phys_detail::rb_world_aabb(B);
                        if (ab.bmax.x < bb.bmin.x || ab.bmin.x > bb.bmax.x ||
                            ab.bmax.y < bb.bmin.y || ab.bmin.y > bb.bmax.y ||
                            ab.bmax.z < bb.bmin.z || ab.bmin.z > bb.bmax.z) continue;

                        Vec3 normal_b_to_a{0, 1, 0};
                        Vec3 contact_pt{0, 0, 0};
                        float pen = 0.0f;
                        bool hit = false;

                        if (A.is_sphere && B.is_sphere) {
                            Vec3 d = A.pos - B.pos;
                            float dist = length(d);
                            float rsum = A.radius + B.radius;
                            if (dist < rsum) {
                                normal_b_to_a = dist > 1e-5f ? (d / dist) : Vec3(0, 1, 0);
                                pen = rsum - dist;
                                contact_pt = B.pos + normal_b_to_a * B.radius;
                                hit = true;
                            }
                        } else if (A.is_sphere && !B.is_sphere) {
                            Vec3 cp = phys_detail::closest_point_on_obb(B, A.pos);
                            Vec3 d = A.pos - cp;
                            float dist = length(d);
                            if (dist < A.radius) {
                                normal_b_to_a = dist > 1e-5f ? (d / dist) : normalize(A.pos - B.pos);
                                pen = A.radius - dist;
                                contact_pt = cp;
                                hit = true;
                            }
                        } else if (!A.is_sphere && B.is_sphere) {
                            Vec3 cp = phys_detail::closest_point_on_obb(A, B.pos);
                            Vec3 d = cp - B.pos;
                            float dist = length(d);
                            if (dist < B.radius) {
                                normal_b_to_a = dist > 1e-5f ? (d / dist) : normalize(A.pos - B.pos);
                                pen = B.radius - dist;
                                contact_pt = cp;
                                hit = true;
                            }
                        } else {
                            // OBB/AABB overlap depth minimum-translation-axis (fast & robust for crates/shards)
                            Vec3 ov = vmin(ab.bmax, bb.bmax) - vmax(ab.bmin, bb.bmin);
                            if (ov.x > 0 && ov.y > 0 && ov.z > 0) {
                                int ax = 0;
                                float min_ov = ov.x;
                                if (ov.y < min_ov) { min_ov = ov.y; ax = 1; }
                                if (ov.z < min_ov) { min_ov = ov.z; ax = 2; }
                                normal_b_to_a = Vec3(0, 0, 0);
                                normal_b_to_a[ax] = (A.pos[ax] >= B.pos[ax]) ? 1.0f : -1.0f;
                                pen = min_ov;
                                contact_pt = (vmax(ab.bmin, bb.bmin) + vmin(ab.bmax, bb.bmax)) * 0.5f;
                                hit = true;
                            }
                        }

                        if (hit) {
                            float rel_spd = -dot(A.vel - B.vel, normal_b_to_a);
                            bool shatter_a = A.shatter_on_impact && !A.shattered && rel_spd >= A.shatter_speed;
                            bool shatter_b = B.shatter_on_impact && !B.shattered && rel_spd >= B.shatter_speed;
                            if (rel_spd > 1.2f) {
                                std::string k = A.name + "|" + B.name;
                                if (!last_impact_time.count(k) || (t_cur - last_impact_time[k] > 0.08f)) {
                                    last_impact_time[k] = t_cur;
                                    sc.impact_events.push_back({f, t_cur, A.name, B.name, rel_spd, contact_pt, shatter_a || shatter_b});
                                }
                            }
                            phys_detail::resolve_contact_impulse(A, &B, contact_pt, normal_b_to_a, pen);
                            if (shatter_a) trigger_shatter(A, t_cur, normal_b_to_a);
                            if (shatter_b) trigger_shatter(B, t_cur, -normal_b_to_a);
                        }
                    }
                }
            }
            record_frame_keys(static_cast<float>(f) * frame_dt);
        }
    }

    // 3. Simulate Particle Emitters deterministically across frames
    sc.particle_frames.assign(total_frames, {});
    if (!sc.emitters.empty()) {
        for (const auto& em : sc.emitters) {
            if (!em.enabled || em.rate <= 0.0f) continue;
            Rng rng(static_cast<uint64_t>(em.seed) * 0x9E3779B97F4A7C15ULL + 99ULL, 3ULL);
            Vec3 base_dir = normalize(em.emit_dir);
            Vec3 b1, b2;
            build_onb(base_dir, b1, b2);
            float spread_rad = em.spread_deg * static_cast<float>(PI / 180.0);

            std::vector<SimulatedParticle> active;
            float spawn_acc = 0.0f;

            // Find optional parent object index to attach emitter origin
            int pidx = -1;
            if (!em.parent.empty() && sc.name_to_idx.count(em.parent)) pidx = sc.name_to_idx[em.parent];

            for (int f = 0; f < total_frames; ++f) {
                float t = (total_frames <= 1) ? 0.0f : (duration * static_cast<float>(f) / static_cast<float>(total_frames - 1));
                float dt = (f == 0) ? 0.0f : frame_dt;

                Vec3 world_origin = em.origin;
                if (pidx >= 0) {
                    const auto& po = sc.objects[pidx];
                    Vec3 pp = po.anim.pos.evaluate(t, po.pos);
                    Vec3 pr = po.anim.rot.evaluate(t, po.rot_deg);
                    Vec3 ps = po.anim.scale.evaluate(t, po.scale);
                    Mat4 pm = Mat4::from_trs(pp, pr, ps);
                    world_origin = pm.transform_point(em.origin);
                }

                // Advance active particles
                std::vector<SimulatedParticle> next_active;
                next_active.reserve(active.size() + 16);
                for (auto p : active) {
                    p.age += dt;
                    if (p.age >= p.max_life) continue;
                    p.vel += em.gravity * dt;
                    p.vel *= std::max(0.0f, 1.0f - em.drag * dt);
                    p.pos += p.vel * dt;
                    float u = std::clamp(p.age / std::max(1e-4f, p.max_life), 0.0f, 1.0f);
                    p.radius = em.size_start + (em.size_end - em.size_start) * u;
                    p.color = lerp(em.color_start, em.color_end, u);
                    p.emission = em.emission_start + (em.emission_end - em.emission_start) * u;
                    p.alpha = 1.0f - u * u;
                    next_active.push_back(p);
                }

                // Spawn new particles for this step (and initial burst at f==0)
                spawn_acc += (f == 0 ? 1.0f / std::max(1.0f, static_cast<float>(fps)) : dt) * em.rate;
                while (spawn_acc >= 1.0f) {
                    spawn_acc -= 1.0f;
                    float cos_theta = 1.0f - rng.next_f32() * (1.0f - std::cos(spread_rad));
                    float sin_theta = std::sqrt(std::max(0.0f, 1.0f - cos_theta * cos_theta));
                    float phi = static_cast<float>(2.0 * PI) * rng.next_f32();
                    Vec3 dir = normalize(base_dir * cos_theta + (b1 * std::cos(phi) + b2 * std::sin(phi)) * sin_theta);
                    float spd = em.speed_min + (em.speed_max - em.speed_min) * rng.next_f32();

                    SimulatedParticle np;
                    np.pos = world_origin + dir * (rng.next_f32() * 0.4f);
                    np.vel = dir * spd;
                    np.age = 0.0f;
                    np.max_life = em.lifetime * (0.75f + rng.next_f32() * 0.5f);
                    np.radius = em.size_start;
                    np.color = em.color_start;
                    np.emission = em.emission_start;
                    np.alpha = 1.0f;
                    next_active.push_back(np);
                }
                active = std::move(next_active);
                sc.particle_frames[f].insert(sc.particle_frames[f].end(), active.begin(), active.end());
            }
        }
    }

    // 4. Simulate Lightweight 3D Voxel Smoke/Fire Grid deterministically
    sc.fluid_frames.clear();
    if (sc.fluid.enabled) {
        sc.fluid_frames = simulate_fluid_grid(sc.fluid, total_frames, duration);
    }

    sc.finalize_hierarchy_and_blas();
}

} // namespace axm

#endif
