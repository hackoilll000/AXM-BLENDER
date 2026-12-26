#ifndef AXM_ANIM_HPP
#define AXM_ANIM_HPP

#include "math3d.hpp"
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>

namespace axm {

enum class Easing { Linear, EaseInOut, CubicBezier, Spring, CatmullRom };

inline Easing parse_easing(const std::string& s) {
    if (s == "linear") return Easing::Linear;
    if (s == "cubic_bezier" || s == "bezier") return Easing::CubicBezier;
    if (s == "spring") return Easing::Spring;
    if (s == "catmull_rom" || s == "catmull" || s == "spline" || s == "smooth_spline") return Easing::CatmullRom;
    return Easing::EaseInOut;
}

inline float eval_easing(Easing e, float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    switch (e) {
        case Easing::Linear:
            return t;
        case Easing::EaseInOut:
        case Easing::CatmullRom:
            return t * t * (3.0f - 2.0f * t);
        case Easing::CubicBezier: {
            // Smooth S-curve cubic bezier approximation (0.42, 0.0, 0.58, 1.0)
            float u = 1.0f - t;
            return 3.0f * u * u * t * 0.0f + 3.0f * u * t * t * 1.0f + t * t * t;
        }
        case Easing::Spring: {
            if (t == 0.0f || t == 1.0f) return t;
            return 1.0f - std::exp(-6.0f * t) * std::cos(t * static_cast<float>(PI) * 2.5f);
        }
    }
    return t;
}

inline Vec3 smooth_damp_vec3(const Vec3& current, const Vec3& target, float smooth_time, float dt) {
    if (smooth_time <= 1e-5f || dt <= 0.0f) return target;
    float alpha = 1.0f - std::exp(-dt / smooth_time);
    return current + (target - current) * std::clamp(alpha, 0.0f, 1.0f);
}

template <typename T>
struct Keyframe {
    float time = 0.0f; // seconds
    T value{};
    Easing easing = Easing::EaseInOut;
};

template <typename T>
struct AnimTrack {
    std::vector<Keyframe<T>> keys;

    bool empty() const { return keys.empty(); }

    void sort_keys() {
        std::sort(keys.begin(), keys.end(), [](const Keyframe<T>& a, const Keyframe<T>& b) {
            return a.time < b.time;
        });
    }

    T evaluate(float t, const T& fallback) const {
        if (keys.empty()) return fallback;
        if (keys.size() == 1 || t <= keys.front().time) return keys.front().value;
        if (t >= keys.back().time) return keys.back().value;
        for (size_t i = 0; i + 1 < keys.size(); ++i) {
            const auto& k0 = keys[i];
            const auto& k1 = keys[i + 1];
            if (t >= k0.time && t <= k1.time) {
                float span = std::max(1e-6f, k1.time - k0.time);
                float raw_u = std::clamp((t - k0.time) / span, 0.0f, 1.0f);
                if (k1.easing == Easing::CatmullRom && keys.size() >= 3) {
                    const T& p0 = (i > 0) ? keys[i - 1].value : (k0.value - (k1.value - k0.value));
                    const T& p1 = k0.value;
                    const T& p2 = k1.value;
                    const T& p3 = (i + 2 < keys.size()) ? keys[i + 2].value : (k1.value + (k1.value - k0.value));
                    float u2 = raw_u * raw_u;
                    float u3 = u2 * raw_u;
                    return ((p1 * 2.0f) +
                            (p2 - p0) * raw_u +
                            (p0 * 2.0f - p1 * 5.0f + p2 * 4.0f - p3) * u2 +
                            (p1 * 3.0f - p0 - p2 * 3.0f + p3) * u3) * 0.5f;
                }
                float u = eval_easing(k1.easing, raw_u);
                return k0.value + (k1.value - k0.value) * u;
            }
        }
        return keys.back().value;
    }
};

struct ObjectAnim {
    AnimTrack<Vec3> pos;
    AnimTrack<Vec3> rot;
    AnimTrack<Vec3> scale;
    AnimTrack<float> emission_strength;

    bool has_any() const {
        return !pos.empty() || !rot.empty() || !scale.empty() || !emission_strength.empty();
    }
};

struct CameraAnim {
    AnimTrack<Vec3> eye;
    AnimTrack<Vec3> target;
    AnimTrack<float> fov;
};

// Analytical 2-Bone Inverse Kinematics Solver with Pole Vector (Law of Cosines)
struct IKChainConfig {
    std::string name = "IKArm";
    std::string root_obj;
    std::string mid_obj;
    Vec3 root_pos{0, 0, 0};
    float len1 = 10.0f;
    float len2 = 10.0f;
    Vec3 target_pos{10, 5, 0};
    Vec3 pole_pos{0, 10, 10};
    Vec3 bone_forward_axis{0, 1, 0}; // local axis pointing along bone (+Y for standard cylinder/box)
    AnimTrack<Vec3> target_anim;
    AnimTrack<Vec3> pole_anim;
};

struct IKSolveResult {
    Vec3 root_pos;
    Vec3 mid_pos;
    Vec3 end_pos;
    Vec3 root_rot_deg;
    Vec3 mid_rot_deg;
};

inline IKSolveResult solve_two_bone_ik(const Vec3& root_pos, float L1, float L2,
                                       const Vec3& target_pos, const Vec3& pole_pos,
                                       const Vec3& bone_axis = Vec3(0, 1, 0)) {
    L1 = std::max(0.05f, L1);
    L2 = std::max(0.05f, L2);
    Vec3 to_tgt = target_pos - root_pos;
    float dist = length(to_tgt);
    float max_reach = (L1 + L2) * 0.999f;
    float min_reach = std::fabs(L1 - L2) + 0.01f;
    float clamped_dist = std::clamp(dist, min_reach, max_reach);

    Vec3 dir_t = (dist > 1e-6f) ? (to_tgt / dist) : Vec3(0, 1, 0);

    // Pole plane normal & orthogonal bend direction
    Vec3 to_pole = pole_pos - root_pos;
    Vec3 bend_perp = to_pole - dir_t * dot(to_pole, dir_t);
    if (length_sq(bend_perp) < 1e-6f) {
        Vec3 fallback = std::fabs(dir_t.x) < 0.8f ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
        bend_perp = cross(dir_t, fallback);
    }
    bend_perp = normalize(bend_perp);

    // Law of cosines for upper-bone angle relative to target vector
    float cos_a = std::clamp((L1 * L1 + clamped_dist * clamped_dist - L2 * L2) / (2.0f * L1 * clamped_dist), -1.0f, 1.0f);
    float sin_a = std::sqrt(std::max(0.0f, 1.0f - cos_a * cos_a));

    Vec3 dir_upper = normalize(dir_t * cos_a + bend_perp * sin_a);
    Vec3 mid_pos = root_pos + dir_upper * L1;
    Vec3 end_pos = root_pos + dir_t * clamped_dist;
    Vec3 dir_lower = normalize(end_pos - mid_pos);

    Vec3 fwd = normalize(bone_axis);
    Quat q_upper = Quat::from_to_rotation(fwd, dir_upper);
    Quat q_lower = Quat::from_to_rotation(fwd, dir_lower);

    return {
        root_pos,
        mid_pos,
        end_pos,
        q_upper.to_euler_deg(),
        q_lower.to_euler_deg()
    };
}

// =====================================================================
// Skeletal Rigging & Linear Blend Skinning (LBS)
// =====================================================================
struct Bone {
    std::string name = "Bone";
    std::string parent;
    int parent_idx = -1;
    Vec3 head{0, 0, 0};
    Vec3 tail{0, 10, 0};
    Vec3 bind_rot_deg{0, 0, 0};
    AnimTrack<Vec3> rot_anim;
    AnimTrack<Vec3> pos_anim;
};

struct SkinInfluence {
    int bone_idx[4] = {-1, -1, -1, -1};
    float weight[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

struct SkeletonConfig {
    bool enabled = false;
    float influence_radius = 8.0f;
    std::vector<Bone> bones;
};

inline float dist_point_to_segment(const Vec3& p, const Vec3& a, const Vec3& b) {
    Vec3 ab = b - a;
    float ab2 = dot(ab, ab);
    if (ab2 < 1e-8f) return length(p - a);
    float t = std::clamp(dot(p - a, ab) / ab2, 0.0f, 1.0f);
    return length(p - (a + ab * t));
}

inline void finalize_skeleton_hierarchy(SkeletonConfig& skel) {
    for (size_t i = 0; i < skel.bones.size(); ++i) {
        skel.bones[i].parent_idx = -1;
        if (!skel.bones[i].parent.empty()) {
            for (size_t j = 0; j < skel.bones.size(); ++j) {
                if (i != j && skel.bones[j].name == skel.bones[i].parent) {
                    skel.bones[i].parent_idx = static_cast<int>(j);
                    break;
                }
            }
        }
    }
}

inline std::vector<SkinInfluence> compute_auto_skin_weights(const SkeletonConfig& skel,
                                                            const std::vector<Vec3>& verts) {
    std::vector<SkinInfluence> infl(verts.size());
    if (skel.bones.empty()) return infl;
    float falloff = std::max(0.5f, skel.influence_radius);

    for (size_t vi = 0; vi < verts.size(); ++vi) {
        const Vec3& p = verts[vi];
        struct BW { int idx; float w; };
        std::vector<BW> cands;
        cands.reserve(skel.bones.size());
        for (size_t bi = 0; bi < skel.bones.size(); ++bi) {
            float d = dist_point_to_segment(p, skel.bones[bi].head, skel.bones[bi].tail);
            float w = 1.0f / std::pow(d + 0.25f * falloff, 2.2f);
            cands.push_back({static_cast<int>(bi), w});
        }
        std::sort(cands.begin(), cands.end(), [](const BW& a, const BW& b) { return a.w > b.w; });
        float sum = 0.0f;
        int keep = std::min<int>(4, static_cast<int>(cands.size()));
        for (int k = 0; k < keep; ++k) sum += cands[k].w;
        for (int k = 0; k < keep; ++k) {
            infl[vi].bone_idx[k] = cands[k].idx;
            infl[vi].weight[k] = (sum > 1e-8f) ? (cands[k].w / sum) : (k == 0 ? 1.0f : 0.0f);
        }
    }
    return infl;
}

inline void deform_skinned_mesh_lbs(const SkeletonConfig& skel, float t_sec,
                                    const std::vector<Vec3>& rest_verts,
                                    const std::vector<SkinInfluence>& influences,
                                    std::vector<Vec3>& out_verts) {
    size_t nb = skel.bones.size();
    if (nb == 0 || rest_verts.empty() || influences.size() != rest_verts.size()) return;

    // Solve bone local->world delta matrices (pivot at parent tail / bone head)
    std::vector<Mat4> world_mats(nb);
    std::vector<Mat4> delta_mats(nb);
    std::vector<uint8_t> solved(nb, 0);

    auto solve_bone = [&](auto& self, size_t bi, int depth) -> void {
        if (solved[bi] || depth > 32) return;
        const Bone& b = skel.bones[bi];
        Vec3 cur_rot = b.rot_anim.evaluate(t_sec, b.bind_rot_deg);
        Vec3 cur_off = b.pos_anim.evaluate(t_sec, Vec3(0, 0, 0));
        Vec3 local_pivot = b.head;
        if (b.parent_idx >= 0) {
            self(self, static_cast<size_t>(b.parent_idx), depth + 1);
            local_pivot = b.head - skel.bones[b.parent_idx].head;
        }
        Mat4 local_m = Mat4::from_trs(local_pivot + cur_off, cur_rot, {1, 1, 1});
        if (b.parent_idx >= 0) {
            world_mats[bi] = world_mats[b.parent_idx] * local_m;
        } else {
            world_mats[bi] = local_m;
        }
        Mat4 inv_bind = Mat4::from_trs(-b.head, {0, 0, 0}, {1, 1, 1});
        delta_mats[bi] = world_mats[bi] * inv_bind;
        solved[bi] = 1;
    };

    for (size_t bi = 0; bi < nb; ++bi) solve_bone(solve_bone, bi, 0);

    out_verts.resize(rest_verts.size());
    for (size_t vi = 0; vi < rest_verts.size(); ++vi) {
        const Vec3& rp = rest_verts[vi];
        const SkinInfluence& inf = influences[vi];
        Vec3 acc(0, 0, 0);
        float wsum = 0.0f;
        for (int k = 0; k < 4; ++k) {
            if (inf.bone_idx[k] >= 0 && inf.weight[k] > 1e-5f) {
                acc += delta_mats[inf.bone_idx[k]].transform_point(rp) * inf.weight[k];
                wsum += inf.weight[k];
            }
        }
        out_verts[vi] = (wsum > 1e-4f) ? (acc / wsum) : rp;
    }
}

} // namespace axm

#endif
