#ifndef AXM_ANIM_HPP
#define AXM_ANIM_HPP

#include "math3d.hpp"
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>

namespace axm {

enum class Easing { Linear, EaseInOut, CubicBezier, Spring };

inline Easing parse_easing(const std::string& s) {
    if (s == "linear") return Easing::Linear;
    if (s == "cubic_bezier" || s == "bezier") return Easing::CubicBezier;
    if (s == "spring") return Easing::Spring;
    return Easing::EaseInOut;
}

inline float eval_easing(Easing e, float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    switch (e) {
        case Easing::Linear:
            return t;
        case Easing::EaseInOut:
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
                float u = eval_easing(k1.easing, (t - k0.time) / span);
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

} // namespace axm

#endif
