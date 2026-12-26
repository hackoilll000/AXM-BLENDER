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

} // namespace axm

#endif
