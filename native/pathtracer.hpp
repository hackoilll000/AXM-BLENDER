#ifndef AXM_PATHTRACER_HPP
#define AXM_PATHTRACER_HPP

#include "bvh.hpp"
#include "png_writer.hpp"
#include "compositor.hpp"
#include "textures.hpp"
#include <vector>
#include <string>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <cctype>
#include <unistd.h>
#include <sys/wait.h>
#include <fcntl.h>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace axm {

struct Camera {
    Vec3 origin{0, 2, 5};
    Vec3 fwd{0, 0, -1};
    Vec3 right{1, 0, 0};
    Vec3 cam_up{0, 1, 0};
    float fov_deg = 38.0f;
    float aspect = 1.333333f;
    float tan_x = 0.45f;
    float tan_y = 0.34f;
    Vec3 lower_left;
    Vec3 horizontal;
    Vec3 vertical;
    Vec3 lens_u{1, 0, 0};
    Vec3 lens_v{0, 1, 0};
    float lens_radius = 0.0f;

    void look_at(const Vec3& eye, const Vec3& target, const Vec3& up, float fov_deg_in, float aspect_in,
                 float aperture = 0.0f, float focus_dist = -1.0f) {
        origin = eye;
        fov_deg = fov_deg_in;
        aspect = std::max(0.1f, aspect_in);
        float dist = (focus_dist > 0.05f) ? focus_dist : std::max(0.1f, length(eye - target));
        lens_radius = std::max(0.0f, aperture) * 0.5f;

        float theta = fov_deg * static_cast<float>(PI / 180.0);
        float h = std::tan(theta * 0.5f);
        tan_y = h;
        tan_x = aspect * h;
        float vh = 2.0f * h * dist;
        float vw = aspect * vh;
        Vec3 w = normalize(eye - target);
        Vec3 u = normalize(cross(up, w));
        Vec3 v = cross(w, u);
        fwd = -w;
        right = u;
        cam_up = v;
        lens_u = u;
        lens_v = v;
        horizontal = u * vw;
        vertical = v * vh;
        lower_left = origin - horizontal * 0.5f - vertical * 0.5f - w * dist;
    }

    Frustum get_frustum(float znear = 0.05f, float zfar = 5000.0f) const {
        return Frustum::build(origin, fwd, right, cam_up, fov_deg, aspect, znear, zfar);
    }

    // Project a 3D world point onto normalized UV [0..1] in camera image plane (returns false if behind camera)
    bool project_world_to_uv(const Vec3& p, float& out_u, float& out_v, float& out_depth) const {
        Vec3 rel = p - origin;
        float z = dot(rel, fwd);
        if (z <= 1e-4f) return false;
        float x = dot(rel, right);
        float y = dot(rel, cam_up);
        out_u = 0.5f + (x / (z * tan_x)) * 0.5f;
        out_v = 0.5f + (y / (z * tan_y)) * 0.5f;
        out_depth = z;
        return true;
    }

    Ray get_ray(float s, float t) const {
        Vec3 dir = normalize(lower_left + horizontal * s + vertical * t - origin);
        return Ray(origin, dir);
    }

    Ray get_ray(float s, float t, Rng& rng) const {
        if (lens_radius <= 1e-5f) return get_ray(s, t);
        // Concentric disk sampling for physical bokeh Depth of Field
        float u1 = 2.0f * rng.next_f32() - 1.0f;
        float u2 = 2.0f * rng.next_f32() - 1.0f;
        float r = 0.0f, theta = 0.0f;
        if (u1 != 0.0f || u2 != 0.0f) {
            if (std::fabs(u1) > std::fabs(u2)) {
                r = u1;
                theta = static_cast<float>(PI * 0.25) * (u2 / u1);
            } else {
                r = u2;
                theta = static_cast<float>(PI * 0.5) - static_cast<float>(PI * 0.25) * (u1 / u2);
            }
        }
        Vec3 disk = lens_u * (r * std::cos(theta) * lens_radius) +
                    lens_v * (r * std::sin(theta) * lens_radius);
        Vec3 ro = origin + disk;
        Vec3 focal_pt = lower_left + horizontal * s + vertical * t;
        return Ray(ro, normalize(focal_pt - ro));
    }
};

// Henyey-Greenstein phase function for anisotropic volumetric fog & god-rays
inline float hg_phase(float cos_theta, float g) {
    float g2 = g * g;
    float denom = std::max(1e-4f, 1.0f + g2 - 2.0f * g * cos_theta);
    return (1.0f - g2) / (4.0f * static_cast<float>(PI) * std::pow(denom, 1.5f));
}

enum class RenderEngine { PathTrace, Hybrid, Raster };
enum class RenderPass { Beauty, Annotated, ObjectID, Depth, Normal, Wireframe };

struct RenderSettings {
    int width = 512;
    int height = 384;
    int samples = 16;
    int max_bounces = 4;
    bool wireframe = false;
    bool denoise = true;
    float exposure = 1.0f;
    RenderEngine engine = RenderEngine::PathTrace;
    RenderPass pass = RenderPass::Beauty;
    bool upscale_2x = false;
    float bloom_strength = 0.25f;
    float vignette_strength = 0.20f;
    bool fxaa = true;
    bool cinema_bars = false;
    bool temporal_ema = true;
    SkyMode sky_mode = SkyMode::Studio;
    Vec3 sun_dir{0.55f, 0.45f, 0.42f};
    float turbidity = 2.5f;
    float chromatic_aberration = 0.0f;
    float temperature = 0.0f;
    float saturation = 1.04f;
    float contrast = 1.0f;
    float shutter_angle = 0.0f;
    int frame_gen = 1;
    bool auto_frame = false;
};

// ACES Filmic Tone Mapping (Krzysztof Narkowicz fit)
inline Vec3 aces_filmic(const Vec3& x) {
    const float a = 2.51f, b = 0.03f, c = 2.43f, d = 0.59f, e = 0.14f;
    auto map_c = [&](float v) -> float {
        v = std::max(0.0f, v);
        return std::clamp((v * (a * v + b)) / (v * (c * v + d) + e), 0.0f, 1.0f);
    };
    return {map_c(x.x), map_c(x.y), map_c(x.z)};
}

inline float linear_to_srgb(float c) {
    c = std::clamp(c, 0.0f, 1.0f);
    return c <= 0.0031308f ? 12.92f * c : 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

// 3-Point Softbox Studio HDRI Environment (zero transcendental pow/sqrt in hot loop)
inline Vec3 sample_studio_hdri(const Vec3& d) {
    float t = std::clamp(d.y * 0.5f + 0.5f, 0.0f, 1.0f);
    Vec3 base = lerp(Vec3(0.06f, 0.065f, 0.08f), Vec3(0.18f, 0.21f, 0.28f), t);

    static const Vec3 key_dir = normalize(Vec3(0.65f, 0.62f, 0.44f));
    static const Vec3 fill_dir = normalize(Vec3(-0.78f, 0.35f, 0.52f));
    static const Vec3 rim_dir = normalize(Vec3(-0.15f, 0.48f, -0.86f));

    float key_d = std::max(0.0f, dot(d, key_dir));
    float k2 = key_d * key_d;
    float k3 = k2 * key_d;
    float k6 = k3 * k3;
    float k18 = k6 * k6 * k6;
    Vec3 key = Vec3(1.0f, 0.94f, 0.85f) * (k18 * 6.5f + k3 * 0.45f);

    float fill_d = std::max(0.0f, dot(d, fill_dir));
    float f2 = fill_d * fill_d;
    float f6 = f2 * f2 * f2;
    float f12 = f6 * f6;
    Vec3 fill = Vec3(0.65f, 0.80f, 1.0f) * (f12 * 2.8f + f2 * 0.25f);

    float rim_d = std::max(0.0f, dot(d, rim_dir));
    float r2 = rim_d * rim_d;
    float r6 = r2 * r2 * r2;
    float r12 = r6 * r6;
    float r24 = r12 * r12;
    Vec3 rim = Vec3(1.0f, 0.68f, 0.36f) * (r24 * 5.0f);

    return base + key + fill + rim;
}

// GGX Microfacet PBR helpers
inline float ggx_d(float ndh, float alpha) {
    float a2 = alpha * alpha;
    float denom = ndh * ndh * (a2 - 1.0f) + 1.0f;
    return a2 / std::max(1e-6f, static_cast<float>(PI) * denom * denom);
}

inline float smith_g1(float ndv, float k) {
    return ndv / std::max(1e-6f, ndv * (1.0f - k) + k);
}

inline Vec3 fresnel_schlick(float cos_t, const Vec3& f0) {
    float u = std::clamp(1.0f - cos_t, 0.0f, 1.0f);
    float u2 = u * u;
    float f = u2 * u2 * u;
    return f0 + (Vec3(1.0f, 1.0f, 1.0f) - f0) * f;
}

inline Vec3 sample_cosine_hemisphere(const Vec3& n, Rng& rng) {
    float u1 = rng.next_f32();
    float u2 = rng.next_f32();
    float r = std::sqrt(u1);
    float phi = static_cast<float>(2.0 * PI) * u2;
    Vec3 b1, b2;
    build_onb(n, b1, b2);
    return normalize(b1 * (r * std::cos(phi)) + b2 * (r * std::sin(phi)) + n * std::sqrt(std::max(0.0f, 1.0f - u1)));
}

inline Vec3 sample_ggx_half(const Vec3& n, float alpha, Rng& rng) {
    float u1 = rng.next_f32();
    float u2 = rng.next_f32();
    float phi = static_cast<float>(2.0 * PI) * u1;
    float cos_theta = std::sqrt((1.0f - u2) / std::max(1e-6f, 1.0f + (alpha * alpha - 1.0f) * u2));
    float sin_theta = std::sqrt(std::max(0.0f, 1.0f - cos_theta * cos_theta));
    Vec3 b1, b2;
    build_onb(n, b1, b2);
    return normalize(b1 * (sin_theta * std::cos(phi)) + b2 * (sin_theta * std::sin(phi)) + n * cos_theta);
}

// Eric Heitz GGX Visible Normal Distribution Function (VNDF) Importance Sampling
inline Vec3 sample_ggx_vndf(const Vec3& n, const Vec3& v, float alpha, Rng& rng) {
    Vec3 b1, b2;
    build_onb(n, b1, b2);
    Vec3 v_loc(dot(v, b1), dot(v, b2), std::max(1e-4f, dot(v, n)));
    Vec3 vh = normalize(Vec3(alpha * v_loc.x, alpha * v_loc.y, v_loc.z));
    float lensq = vh.x * vh.x + vh.y * vh.y;
    Vec3 t1 = lensq > 1e-8f ? Vec3(-vh.y, vh.x, 0.0f) / std::sqrt(lensq) : Vec3(1.0f, 0.0f, 0.0f);
    Vec3 t2 = cross(vh, t1);
    float r = std::sqrt(rng.next_f32());
    float phi = static_cast<float>(2.0 * PI) * rng.next_f32();
    float p1 = r * std::cos(phi);
    float p2 = r * std::sin(phi);
    float s = 0.5f * (1.0f + vh.z);
    p2 = (1.0f - s) * std::sqrt(std::max(0.0f, 1.0f - p1 * p1)) + s * p2;
    Vec3 nh = t1 * p1 + t2 * p2 + vh * std::sqrt(std::max(0.0f, 1.0f - p1 * p1 - p2 * p2));
    Vec3 h_loc = normalize(Vec3(alpha * nh.x, alpha * nh.y, std::max(0.0f, nh.z)));
    return normalize(b1 * h_loc.x + b2 * h_loc.y + n * h_loc.z);
}

inline float ggx_vndf_pdf(float ndv, float ndh, float alpha) {
    float a2 = alpha * alpha;
    float lambda = 0.5f * (-1.0f + std::sqrt(1.0f + a2 * (1.0f - ndv * ndv) / std::max(1e-5f, ndv * ndv)));
    float g1 = 1.0f / (1.0f + lambda);
    return ggx_d(ndh, alpha) * g1 / std::max(1e-4f, 4.0f * ndv);
}

inline float mis_power2(float pdf_a, float pdf_b) {
    float a2 = pdf_a * pdf_a;
    return a2 / std::max(1e-8f, a2 + pdf_b * pdf_b);
}

// Trace a single Monte Carlo PBR path against BVH + infinite studio cyclorama floor
inline Vec3 trace_path(Ray r, const BVH& bvh, const Material& mat, float floor_y,
                       int max_bounces, bool wireframe, Rng& rng) {
    Vec3 throughput(1.0f, 1.0f, 1.0f);
    Vec3 radiance(0.0f, 0.0f, 0.0f);
    const Vec3 key_light_dir = normalize(Vec3(0.58f, 0.65f, 0.48f));
    const Vec3 key_light_col = Vec3(1.0f, 0.94f, 0.85f) * 3.2f;

    for (int bounce = 0; bounce < max_bounces; ++bounce) {
        HitRecord mesh_hit;
        bool hit_mesh = bvh.trace_ray(r, 1e20f, mesh_hit);

        // Intersect studio floor plane at y = floor_y
        float floor_t = 1e20f;
        bool hit_floor = false;
        if (std::fabs(r.dir.y) > 1e-6f) {
            float t = (floor_y - r.origin.y) / r.dir.y;
            if (t > 1e-3f && t < 500.0f && t < (hit_mesh ? mesh_hit.t : 1e20f)) {
                floor_t = t;
                hit_floor = true;
            }
        }

        if (!hit_mesh && !hit_floor) {
            radiance += throughput * sample_studio_hdri(r.dir);
            break;
        }

        if (hit_floor) {
            Vec3 p = r.origin + r.dir * floor_t;
            Vec3 n(0.0f, 1.0f, 0.0f);
            // Subtle architectural grid on cyclorama floor
            Vec3 ext = bvh.mesh->bounds.extent();
            float grid_step = std::max(1.0f, std::round(std::max(ext.x, ext.z) / 6.0f));
            float gx = std::fabs(std::fmod(std::fabs(p.x) + grid_step * 0.5f, grid_step) - grid_step * 0.5f);
            float gz = std::fabs(std::fmod(std::fabs(p.z) + grid_step * 0.5f, grid_step) - grid_step * 0.5f);
            float dist_fade = std::exp(-length(Vec3(p.x, 0, p.z)) / std::max(10.0f, grid_step * 18.0f));
            bool on_line = (gx < grid_step * 0.025f || gz < grid_step * 0.025f);
            Vec3 floor_albedo = on_line ? Vec3(0.24f, 0.26f, 0.31f) : Vec3(0.14f, 0.15f, 0.18f);
            floor_albedo = lerp(Vec3(0.09f, 0.10f, 0.12f), floor_albedo, dist_fade);

            // Direct soft shadow from key light
            Vec3 ldir = normalize(key_light_dir + Vec3(rng.next_f32() - 0.5f, rng.next_f32() - 0.5f, rng.next_f32() - 0.5f) * 0.18f);
            bool occ = bvh.trace_shadow(Ray(p + n * 1e-3f, ldir), 1e20f);
            float ndl = std::max(0.0f, dot(n, ldir));
            if (!occ) radiance += throughput * floor_albedo * key_light_col * (ndl / static_cast<float>(PI));

            throughput *= floor_albedo;
            r = Ray(p + n * 1e-3f, sample_cosine_hemisphere(n, rng));
        } else {
            Vec3 p = mesh_hit.point;
            Vec3 n = mesh_hit.normal;
            bool front_face = dot(r.dir, n) < 0.0f;
            if (!front_face) n = -n;
            Vec3 v = -r.dir;

            if (wireframe) {
                float w = 1.0f - mesh_hit.u - mesh_hit.v;
                float edge = std::min({w, mesh_hit.u, mesh_hit.v});
                if (edge < 0.045f) {
                    radiance += throughput * Vec3(1.0f, 0.58f, 0.12f) * 2.2f;
                    break;
                }
            }

            if (mat.emission_strength > 0.0f) {
                radiance += throughput * mat.emission * mat.emission_strength;
            }

            // Glass / dielectric refraction
            if (mat.transmission > 0.1f && rng.next_f32() < mat.transmission) {
                float eta = front_face ? (1.0f / mat.ior) : mat.ior;
                float cos_i = std::min(1.0f, dot(v, n));
                float sin_t2 = eta * eta * (1.0f - cos_i * cos_i);
                float r0 = (1.0f - mat.ior) / (1.0f + mat.ior); r0 *= r0;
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
                throughput *= mat.albedo;
                r = Ray(p + offset_n * 2e-3f, next_dir);
                continue;
            }

            float rough = std::clamp(mat.roughness, 0.04f, 1.0f);
            float alpha = rough * rough;
            Vec3 f0 = lerp(Vec3(0.04f, 0.04f, 0.04f), mat.albedo, mat.metallic);
            Vec3 F_view = fresnel_schlick(std::max(0.0f, dot(n, v)), f0);

            // Direct key light (GGX + Lambertian) with soft shadow ray + MIS
            Vec3 ldir = normalize(key_light_dir + Vec3(rng.next_f32() - 0.5f, rng.next_f32() - 0.5f, rng.next_f32() - 0.5f) * 0.14f);
            float ndl = std::max(0.0f, dot(n, ldir));
            float ndv = std::max(1e-4f, dot(n, v));
            if (ndl > 0.0f && !bvh.trace_shadow(Ray(p + n * 2e-3f, ldir), 1e20f)) {
                Vec3 h = normalize(v + ldir);
                float ndh = std::max(0.0f, dot(n, h));
                float hdv = std::max(0.0f, dot(h, v));
                float D = ggx_d(ndh, alpha);
                float k = ((rough + 1.0f) * (rough + 1.0f)) * 0.125f;
                float G = smith_g1(ndv, k) * smith_g1(ndl, k);
                Vec3 F = fresnel_schlick(hdv, f0);
                Vec3 spec = F * (D * G / std::max(1e-4f, 4.0f * ndv * ndl));
                Vec3 diff = (Vec3(1, 1, 1) - F) * (1.0f - mat.metallic) * (mat.albedo / static_cast<float>(PI));
                float spec_pdf = ggx_vndf_pdf(ndv, ndh, alpha);
                float diff_pdf = ndl / static_cast<float>(PI);
                float mis_w = mis_power2(3.5f, 0.5f * spec_pdf + 0.5f * diff_pdf);
                radiance += throughput * (diff + spec) * key_light_col * (ndl * mis_w);
            }

            // Indirect bounce selection via Heitz GGX VNDF vs Cosine Hemisphere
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
                r = Ray(p + n * 2e-3f, next_dir);
            } else {
                Vec3 diff_w = (Vec3(1, 1, 1) - F_view) * (1.0f - mat.metallic) * mat.albedo;
                throughput *= diff_w / std::max(0.08f, 1.0f - spec_prob);
                r = Ray(p + n * 2e-3f, sample_cosine_hemisphere(n, rng));
            }
        }

        // Russian Roulette termination after 2 bounces
        if (bounce >= 2) {
            float p_surv = std::clamp(std::max({throughput.x, throughput.y, throughput.z}), 0.05f, 0.95f);
            if (rng.next_f32() > p_surv) break;
            throughput *= (1.0f / p_surv);
        }
    }
    return radiance;
}

// Edge-preserving 3x3 bilateral denoiser on linear HDR buffer
inline void denoise_hdr(std::vector<Vec3>& img, int w, int h) {
    std::vector<Vec3> out(img.size());
    #pragma omp parallel for schedule(static)
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            Vec3 center = img[static_cast<size_t>(y) * w + x];
            Vec3 sum(0, 0, 0);
            float wsum = 0.0f;
            for (int dy = -1; dy <= 1; ++dy) {
                int ny = std::clamp(y + dy, 0, h - 1);
                for (int dx = -1; dx <= 1; ++dx) {
                    int nx = std::clamp(x + dx, 0, w - 1);
                    Vec3 nb = img[static_cast<size_t>(ny) * w + nx];
                    float d2 = length_sq(nb - center);
                    float spatial = (dx == 0 && dy == 0) ? 1.0f : ((dx == 0 || dy == 0) ? 0.65f : 0.4f);
                    float wt = spatial * std::exp(-d2 * 4.5f);
                    sum += nb * wt;
                    wsum += wt;
                }
            }
            out[static_cast<size_t>(y) * w + x] = sum / std::max(1e-6f, wsum);
        }
    }
    img = std::move(out);
}

// Fast Edge-Preserving A-Trous Wavelet Denoiser (steps 1, 2, 4) with Normal/Depth/Albedo guides
inline void atrous_denoise_hdr(std::vector<Vec3>& img,
                               const std::vector<Vec3>& normals,
                               const std::vector<float>& depths,
                               const std::vector<Vec3>& albedos,
                               int w, int h, int passes = 3) {
    static const float K[3] = {1.0f, 0.6667f, 0.25f}; // 5x5 B3-spline wavelet weights (approx)
    std::vector<Vec3> temp(img.size());
    bool has_guides = (normals.size() == img.size() && depths.size() == img.size() && albedos.size() == img.size());

    for (int p = 0; p < passes; ++p) {
        int step = 1 << p;
        float sigma_c = 0.45f * static_cast<float>(step) + 0.15f;
        float inv_c2 = 1.0f / (sigma_c * sigma_c);
        float inv_n = 1.0f / (0.12f * 0.12f);
        float inv_a = 1.0f / (0.15f * 0.15f);

        #pragma omp parallel for schedule(static)
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                size_t ci = static_cast<size_t>(y) * w + x;
                Vec3 cc = img[ci];
                float c_luma = 0.299f * cc.x + 0.587f * cc.y + 0.114f * cc.z;
                Vec3 cn = has_guides ? normals[ci] : Vec3(0, 1, 0);
                float cd = has_guides ? depths[ci] : 0.0f;
                Vec3 ca = has_guides ? albedos[ci] : Vec3(1, 1, 1);
                float d_scale = std::max(0.5f, cd * 0.06f);
                float inv_d2 = 1.0f / (d_scale * d_scale);

                Vec3 sum(0, 0, 0);
                float wsum = 0.0f;
                for (int dy = -2; dy <= 2; ++dy) {
                    int ny = std::clamp(y + dy * step, 0, h - 1);
                    float ky = K[std::abs(dy)];
                    for (int dx = -2; dx <= 2; ++dx) {
                        int nx = std::clamp(x + dx * step, 0, w - 1);
                        size_t ni = static_cast<size_t>(ny) * w + nx;
                        float wt = ky * K[std::abs(dx)];
                        Vec3 nc = img[ni];
                        float n_luma = 0.299f * nc.x + 0.587f * nc.y + 0.114f * nc.z;
                        float dl = (n_luma - c_luma) / std::max(0.25f, c_luma + 0.15f);
                        wt *= std::exp(-dl * dl * inv_c2 * 1.4f);

                        if (has_guides) {
                            Vec3 dn = cn - normals[ni];
                            float n_err = dot(dn, dn);
                            float dd = cd - depths[ni];
                            Vec3 da = ca - albedos[ni];
                            wt *= std::exp(-n_err * inv_n - dd * dd * inv_d2 - dot(da, da) * inv_a);
                        }
                        sum += nc * wt;
                        wsum += wt;
                    }
                }
                temp[ci] = sum / std::max(1e-6f, wsum);
            }
        }
        img.swap(temp);
    }
}

// Render a single view into RGB8 vector
inline std::vector<uint8_t> render_view_rgb(const BVH& bvh, const Material& mat, const Camera& cam,
                                            const RenderSettings& cfg) {
    int dw = cfg.width, dh = cfg.height;
    int rw = (cfg.upscale_2x && dw >= 32) ? std::max(16, dw / 2) : dw;
    int rh = (cfg.upscale_2x && dh >= 32) ? std::max(16, dh / 2) : dh;
    std::vector<Vec3> hdr(static_cast<size_t>(rw) * rh, Vec3(0, 0, 0));
    float floor_y = bvh.mesh->bounds.bmin.y;

    #pragma omp parallel for schedule(dynamic, 4)
    for (int y = 0; y < rh; ++y) {
        Rng rng(static_cast<uint64_t>(y + 1) * 7919ULL + 104729ULL, static_cast<uint64_t>(cfg.samples));
        for (int x = 0; x < rw; ++x) {
            Vec3 acc(0, 0, 0);
            for (int s = 0; s < cfg.samples; ++s) {
                float u = (x + rng.next_f32()) / static_cast<float>(rw);
                float v = 1.0f - (y + rng.next_f32()) / static_cast<float>(rh);
                Ray r = cam.get_ray(u, v, rng);
                Vec3 sample = trace_path(r, bvh, mat, floor_y, cfg.max_bounces, cfg.wireframe, rng);
                if (is_finite(sample)) {
                    // Clamp extreme fireflies
                    acc.x += std::min(sample.x, 12.0f);
                    acc.y += std::min(sample.y, 12.0f);
                    acc.z += std::min(sample.z, 12.0f);
                }
            }
            hdr[static_cast<size_t>(y) * rw + x] = acc / static_cast<float>(cfg.samples);
        }
    }

    if (cfg.denoise) denoise_hdr(hdr, rw, rh);
    if (rw != dw || rh != dh) {
        hdr = upscale_hdr_2x(hdr, rw, rh, dw, dh);
    }

    CompositorSettings cs;
    cs.exposure = cfg.exposure;
    cs.bloom_strength = cfg.bloom_strength;
    cs.vignette_strength = cfg.vignette_strength;
    cs.fxaa = cfg.fxaa;
    cs.cinema_bars = cfg.cinema_bars;
    cs.chromatic_aberration = cfg.chromatic_aberration;
    cs.temperature = cfg.temperature;
    cs.saturation = cfg.saturation;
    cs.contrast = cfg.contrast;
    return apply_aces_and_compositor(hdr, dw, dh, cs);
}

// =====================================================================
// Crisp Built-in 5x7 Bitmap Font (for preview labels & thumbnail text)
// =====================================================================
inline const uint8_t* glyph_5x7(char c) {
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
        {' ',{0,0,0,0,0,0,0}},
    };
    for (const auto& f : FONT) if (f.ch == c) return f.rows;
    return EMPTY;
}

inline void draw_text_rgb(std::vector<uint8_t>& rgb, int img_w, int img_h,
                          int x0, int y0, const std::string& text, int scale,
                          uint8_t cr, uint8_t cg, uint8_t cb, bool shadow = true) {
    auto plot = [&](int px, int py, uint8_t r, uint8_t g, uint8_t b, float a) {
        if (px < 0 || py < 0 || px >= img_w || py >= img_h) return;
        size_t i = (static_cast<size_t>(py) * img_w + px) * 3;
        rgb[i]     = static_cast<uint8_t>(rgb[i] * (1.0f - a) + r * a);
        rgb[i + 1] = static_cast<uint8_t>(rgb[i + 1] * (1.0f - a) + g * a);
        rgb[i + 2] = static_cast<uint8_t>(rgb[i + 2] * (1.0f - a) + b * a);
    };

    int cursor = x0;
    for (char c : text) {
        const uint8_t* rows = glyph_5x7(c);
        for (int ry = 0; ry < 7; ++ry) {
            for (int rx = 0; rx < 5; ++rx) {
                if ((rows[ry] >> (4 - rx)) & 1) {
                    if (shadow) {
                        for (int sy = 0; sy < scale; ++sy)
                            for (int sx = 0; sx < scale; ++sx)
                                plot(cursor + rx * scale + sx + std::max(1, scale / 2),
                                     y0 + ry * scale + sy + std::max(1, scale / 2),
                                     0, 0, 0, 0.72f);
                    }
                    for (int sy = 0; sy < scale; ++sy)
                        for (int sx = 0; sx < scale; ++sx)
                            plot(cursor + rx * scale + sx, y0 + ry * scale + sy, cr, cg, cb, 1.0f);
                }
            }
        }
        cursor += 6 * scale;
    }
}

inline void draw_rect_blend(std::vector<uint8_t>& rgb, int img_w, int img_h,
                            int x0, int y0, int rw, int rh, uint8_t r, uint8_t g, uint8_t b, float a) {
    for (int y = std::max(0, y0); y < std::min(img_h, y0 + rh); ++y) {
        for (int x = std::max(0, x0); x < std::min(img_w, x0 + rw); ++x) {
            size_t i = (static_cast<size_t>(y) * img_w + x) * 3;
            rgb[i]     = static_cast<uint8_t>(rgb[i] * (1.0f - a) + r * a);
            rgb[i + 1] = static_cast<uint8_t>(rgb[i + 1] * (1.0f - a) + g * a);
            rgb[i + 2] = static_cast<uint8_t>(rgb[i + 2] * (1.0f - a) + b * a);
        }
    }
}

// Render real 2x2 4-Angle Studio Preview Grid PNG (Front, Side, Top, Isometric)
inline bool render_preview_grid(const Mesh& m, const std::string& out_path,
                                int tile_w = 320, int tile_h = 240, int samples = 8,
                                int bounces = 4, bool wireframe = false) {
    BVH bvh;
    bvh.build(m);

    Vec3 ctr = m.bounds.center();
    Vec3 ext = m.bounds.extent();
    float diag = std::max(1.0f, length(ext));
    float dist = diag * 1.65f;
    float aspect = static_cast<float>(tile_w) / static_cast<float>(tile_h);

    struct View { const char* label; Vec3 eye; Vec3 up; };
    View views[4] = {
        {"FRONT",     ctr + Vec3(0, diag * 0.08f, dist),            {0, 1, 0}},
        {"SIDE",      ctr + Vec3(dist, diag * 0.08f, 0),            {0, 1, 0}},
        {"TOP",       ctr + Vec3(0, dist * 1.15f, diag * 0.05f),    {0, 0, -1}},
        {"ISOMETRIC", ctr + Vec3(dist * 0.72f, dist * 0.56f, dist * 0.72f), {0, 1, 0}}
    };

    RenderSettings cfg;
    cfg.width = tile_w;
    cfg.height = tile_h;
    cfg.samples = samples;
    cfg.max_bounces = bounces;
    cfg.wireframe = wireframe;
    cfg.denoise = true;

    int full_w = tile_w * 2;
    int full_h = tile_h * 2;
    std::vector<uint8_t> canvas(static_cast<size_t>(full_w) * full_h * 3, 24);

    for (int v = 0; v < 4; ++v) {
        Camera cam;
        cam.look_at(views[v].eye, ctr, views[v].up, 38.0f, aspect);
        std::vector<uint8_t> tile = render_view_rgb(bvh, m.mat, cam, cfg);

        int ox = (v % 2) * tile_w;
        int oy = (v / 2) * tile_h;
        for (int y = 0; y < tile_h; ++y) {
            std::memcpy(&canvas[(static_cast<size_t>(oy + y) * full_w + ox) * 3],
                        &tile[static_cast<size_t>(y) * tile_w * 3],
                        static_cast<size_t>(tile_w) * 3);
        }
        draw_rect_blend(canvas, full_w, full_h, ox + 10, oy + 10, 118, 24, 15, 17, 22, 0.78f);
        draw_text_rgb(canvas, full_w, full_h, ox + 18, oy + 16, views[v].label, 2, 245, 148, 38);
    }

    // Crisp panel divider lines
    draw_rect_blend(canvas, full_w, full_h, tile_w - 1, 0, 2, full_h, 60, 65, 76, 1.0f);
    draw_rect_blend(canvas, full_w, full_h, 0, tile_h - 1, full_w, 2, 60, 65, 76, 1.0f);

    return write_png(out_path, full_w, full_h, 3, canvas.data());
}

// Render real 2D + 3D YouTube / Shorts / Square Hybrid Thumbnail PNG
inline bool render_thumbnail_png(const Mesh& m, const std::string& out_path,
                                 const std::string& preset = "youtube",
                                 const std::string& title = "AXM-BLENDER 3D",
                                 const std::string& subtitle = "ZERO-GPU STUDIO ENGINE",
                                 const std::string& badge = "NATIVE",
                                 int samples = 6) {
    int w = 1280, h = 720;
    if (preset == "shorts") { w = 1080; h = 1920; }
    else if (preset == "square") { w = 1080; h = 1080; }
    else if (preset == "hd") { w = 1920; h = 1080; }

    BVH bvh;
    bvh.build(m);

    Vec3 ctr = m.bounds.center();
    Vec3 ext = m.bounds.extent();
    float diag = std::max(1.0f, length(ext));
    float dist = diag * 1.45f;
    Camera cam;
    // Offset target slightly left so hero object sits boldly on the right side for YouTube layout
    Vec3 target = ctr + Vec3(-diag * 0.18f, -diag * 0.04f, 0.0f);
    if (preset == "shorts") target = ctr + Vec3(0, diag * 0.12f, 0);
    cam.look_at(ctr + Vec3(dist * 0.65f, dist * 0.45f, dist * 0.85f), target, {0, 1, 0}, 36.0f,
                static_cast<float>(w) / static_cast<float>(h));

    RenderSettings cfg;
    cfg.width = w;
    cfg.height = h;
    cfg.samples = samples;
    cfg.max_bounces = 3;
    cfg.denoise = true;
    cfg.exposure = 1.15f;

    std::vector<uint8_t> rgb = render_view_rgb(bvh, m.mat, cam, cfg);

    // Apply radial orange/blue studio spotlight + vignette + contrast grading
    #pragma omp parallel for schedule(static)
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            float fx = static_cast<float>(x) / w;
            float fy = static_cast<float>(y) / h;
            float dx = fx - 0.68f, dy = fy - 0.50f;
            float glow = std::exp(-(dx * dx + dy * dy) * 7.5f) * 0.22f;
            float vx = fx - 0.5f, vy = fy - 0.5f;
            float vig = std::clamp(1.0f - (vx * vx + vy * vy) * 1.15f, 0.48f, 1.0f);

            size_t i = (static_cast<size_t>(y) * w + x) * 3;
            for (int c = 0; c < 3; ++c) {
                float val = rgb[i + c] / 255.0f;
                val = (val - 0.5f) * 1.12f + 0.5f; // contrast pop
                if (c == 0) val += glow * 1.1f;
                else if (c == 1) val += glow * 0.55f;
                else val += glow * 0.15f;
                val *= vig;
                rgb[i + c] = static_cast<uint8_t>(std::clamp(val * 255.0f, 0.0f, 255.0f));
            }
        }
    }

    // Add 2D graphic badge + bold stroked headline + subtitle overlay
    int margin_x = std::max(36, w / 20);
    int top_y = preset == "shorts" ? h / 8 : h / 4;
    int tscale = std::max(4, w / 160);

    draw_rect_blend(rgb, w, h, margin_x, top_y - 68, static_cast<int>(badge.size()) * 24 + 40, 46, 232, 125, 13, 0.95f);
    draw_text_rgb(rgb, w, h, margin_x + 20, top_y - 56, badge, 3, 255, 255, 255, false);

    // Subtle dark gradient backdrop bar behind title
    draw_rect_blend(rgb, w, h, 0, top_y - 10, w * 3 / 5, tscale * 14 + 54, 10, 12, 18, 0.48f);
    draw_text_rgb(rgb, w, h, margin_x, top_y, title, tscale, 255, 255, 255, true);
    draw_text_rgb(rgb, w, h, margin_x, top_y + tscale * 9 + 12, subtitle, std::max(2, tscale / 2), 255, 178, 72, true);

    return write_png(out_path, w, h, 3, rgb.data());
}

// Render real orbiting animation video via ffmpeg rawvideo pipe (no shell invocation!)
inline bool render_video_mp4(const Mesh& m, const std::string& out_path,
                             int width = 640, int height = 360, int frames = 60,
                             int fps = 30, int samples = 4, const RenderSettings* opt_cfg = nullptr) {
    BVH bvh;
    bvh.build(m);

    int pipe_fd[2];
    if (pipe(pipe_fd) != 0) return false;

    pid_t pid = fork();
    if (pid < 0) {
        close(pipe_fd[0]);
        close(pipe_fd[1]);
        return false;
    }

    if (pid == 0) {
        // Child process: exec ffmpeg directly without shell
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
        char* const argv[] = {
            const_cast<char*>("ffmpeg"),
            const_cast<char*>("-y"),
            const_cast<char*>("-f"), const_cast<char*>("rawvideo"),
            const_cast<char*>("-pix_fmt"), const_cast<char*>("rgb24"),
            const_cast<char*>("-s"), const_cast<char*>(size_arg.c_str()),
            const_cast<char*>("-r"), const_cast<char*>(fps_arg.c_str()),
            const_cast<char*>("-i"), const_cast<char*>("-"),
            const_cast<char*>("-c:v"), const_cast<char*>("libx264"),
            const_cast<char*>("-pix_fmt"), const_cast<char*>("yuv420p"),
            const_cast<char*>("-preset"), const_cast<char*>("fast"),
            const_cast<char*>("-crf"), const_cast<char*>("18"),
            const_cast<char*>("-movflags"), const_cast<char*>("+faststart"),
            const_cast<char*>(out_path.c_str()),
            nullptr
        };
        execvp("ffmpeg", argv);
        _exit(127);
    }

    close(pipe_fd[0]);

    Vec3 ctr = m.bounds.center();
    float diag = std::max(1.0f, length(m.bounds.extent()));
    float dist = diag * 1.65f;
    float aspect = static_cast<float>(width) / static_cast<float>(height);

    RenderSettings cfg = opt_cfg ? *opt_cfg : RenderSettings{};
    cfg.width = width;
    cfg.height = height;
    cfg.samples = samples;
    if (cfg.max_bounces <= 0) cfg.max_bounces = 3;
    cfg.denoise = opt_cfg ? opt_cfg->denoise : true;

    bool write_ok = true;
    for (int f = 0; f < frames; ++f) {
        float ang = static_cast<float>(2.0 * PI * f / std::max(1, frames));
        Vec3 eye = ctr + Vec3(std::sin(ang) * dist, diag * 0.62f, std::cos(ang) * dist);
        Camera cam;
        cam.look_at(eye, ctr, {0, 1, 0}, 38.0f, aspect);
        std::vector<uint8_t> rgb = render_view_rgb(bvh, m.mat, cam, cfg);
        size_t total = rgb.size();
        size_t sent = 0;
        while (sent < total) {
            ssize_t n = write(pipe_fd[1], rgb.data() + sent, total - sent);
            if (n <= 0) { write_ok = false; break; }
            sent += static_cast<size_t>(n);
        }
        if (!write_ok) break;
    }

    close(pipe_fd[1]);
    int status = 0;
    waitpid(pid, &status, 0);
    return write_ok && WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

} // namespace axm

#endif
