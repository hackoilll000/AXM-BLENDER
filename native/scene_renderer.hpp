#ifndef AXM_SCENE_RENDERER_HPP
#define AXM_SCENE_RENDERER_HPP

#include "scene.hpp"
#include "pathtracer.hpp"
#include <vector>
#include <string>
#include <cmath>
#include <cstring>
#include <algorithm>

namespace axm {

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
    if (sc.lights.empty() || has_hdri) {
        return sample_studio_hdri(dir) * hdri_tint * (has_hdri ? hdri_int : 0.78f);
    }
    float t = std::clamp(dir.y * 0.5f + 0.5f, 0.0f, 1.0f);
    return lerp(Vec3(0.03f, 0.035f, 0.05f), Vec3(0.11f, 0.13f, 0.18f), t);
}

inline Vec3 eval_direct_lights(const Scene& sc, const Vec3& p, const Vec3& n, const Vec3& v,
                               const Vec3& albedo, float metallic, float rough, float clearcoat,
                               bool is_floor, Rng& rng) {
    Vec3 total(0, 0, 0);
    float alpha = rough * rough;
    Vec3 f0 = lerp(Vec3(0.04f, 0.04f, 0.04f), albedo, metallic);

    auto shade_light = [&](const Vec3& ldir, float max_dist, const Vec3& rad) {
        float ndl = std::max(0.0f, dot(n, ldir));
        if (ndl <= 0.0f) return;
        if (sc.trace_shadow(Ray(p + n * 4e-3f, ldir), max_dist)) return;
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
            Vec3 diff = (Vec3(1, 1, 1) - F) * (1.0f - metallic) * (albedo / static_cast<float>(PI));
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
            // Sample random point on rectangular area light facing l.direction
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

struct PrimaryGuide {
    Vec3 normal{0, 1, 0};
    float depth = 500.0f;
    Vec3 albedo{0.1f, 0.1f, 0.1f};
};

inline Vec3 trace_scene_path(Ray r, const Scene& sc, int max_bounces, Rng& rng, PrimaryGuide* out_guide) {
    Vec3 throughput(1, 1, 1);
    Vec3 radiance(0, 0, 0);

    for (int bounce = 0; bounce < max_bounces; ++bounce) {
        SceneHit hit;
        bool hit_mesh = sc.trace_ray(r, 1e20f, hit);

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
            Vec3 env = evaluate_scene_env(sc, r.dir);
            radiance += throughput * env;
            if (bounce == 0 && out_guide) {
                out_guide->depth = 500.0f;
                out_guide->normal = -r.dir;
                out_guide->albedo = clamp01(env);
            }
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
            bool on_line = (gx < grid_step * 0.02f || gz < grid_step * 0.02f);
            Vec3 floor_alb = on_line ? (sc.floor_color * 1.65f + Vec3(0.05f, 0.06f, 0.08f)) : sc.floor_color;
            floor_alb = lerp(sc.floor_color * 0.55f, floor_alb, dist_fade);

            if (bounce == 0 && out_guide) {
                out_guide->depth = floor_t;
                out_guide->normal = n;
                out_guide->albedo = floor_alb;
            }

            Vec3 direct = eval_direct_lights(sc, p, n, -r.dir, floor_alb, 0.0f, 0.65f, 0.0f, true, rng);
            if (sc.fog.enabled) {
                float trans = std::exp(-floor_t * sc.fog.density);
                radiance += throughput * lerp(sc.fog.color, direct, trans);
                if (bounce == 0) throughput *= trans;
            } else {
                radiance += throughput * direct;
            }
            throughput *= floor_alb * 0.85f;
            r = Ray(p + n * 2e-3f, sample_cosine_hemisphere(n, rng));
        } else {
            const SceneObject& obj = sc.objects[hit.obj_idx];
            const Material& mat = obj.mesh.mat;
            EvaluatedSurface surf = evaluate_material_texture(mat, hit.local_point, hit.world_normal);

            Vec3 p = hit.world_point;
            Vec3 n = surf.normal;
            bool front_face = dot(r.dir, n) < 0.0f;
            if (!front_face) n = -n;
            Vec3 v = -r.dir;

            if (bounce == 0 && out_guide) {
                out_guide->depth = hit.t;
                out_guide->normal = n;
                out_guide->albedo = surf.albedo;
            }

            // Animated / static emissive surface
            if (obj.cur_emission_strength > 0.0f) {
                radiance += throughput * mat.emission * obj.cur_emission_strength;
            }

            // Dielectric glass refraction with Fresnel Schlick & Snell's law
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

            Vec3 direct = eval_direct_lights(sc, p, n, v, surf.albedo, mat.metallic, rough, mat.clearcoat, false, rng);
            if (sc.fog.enabled) {
                float trans = std::exp(-hit.t * sc.fog.density);
                radiance += throughput * lerp(sc.fog.color, direct, trans);
                if (bounce == 0) throughput *= trans;
            } else {
                radiance += throughput * direct;
            }

            // Indirect bounce (GGX specular vs cosine diffuse)
            float spec_prob = std::clamp(0.5f * mat.metallic + 0.35f * (1.0f - rough) + 0.15f * F_view.x, 0.1f, 0.92f);
            if (rng.next_f32() < spec_prob) {
                Vec3 h = sample_ggx_half(n, alpha, rng);
                Vec3 next_dir = reflect(-v, h);
                if (dot(next_dir, n) <= 0.0f) break;
                Vec3 F = fresnel_schlick(std::max(0.0f, dot(h, v)), f0);
                throughput *= F / spec_prob;
                r = Ray(p + n * 4e-3f, next_dir);
            } else {
                Vec3 diff_w = (Vec3(1, 1, 1) - F_view) * (1.0f - mat.metallic) * surf.albedo;
                throughput *= diff_w / std::max(0.08f, 1.0f - spec_prob);
                r = Ray(p + n * 4e-3f, sample_cosine_hemisphere(n, rng));
            }
        }

        if (bounce >= 2) {
            float p_surv = std::clamp(std::max({throughput.x, throughput.y, throughput.z}), 0.05f, 0.95f);
            if (rng.next_f32() > p_surv) break;
            throughput *= (1.0f / p_surv);
        }
    }
    return radiance;
}

inline std::vector<uint8_t> render_scene_rgb(const Scene& sc, const Camera& cam, const RenderSettings& cfg) {
    int w = cfg.width, h = cfg.height;
    size_t npix = static_cast<size_t>(w) * h;
    std::vector<Vec3> hdr(npix, Vec3(0, 0, 0));
    std::vector<Vec3> g_norm(npix, Vec3(0, 1, 0));
    std::vector<float> g_depth(npix, 500.0f);
    std::vector<Vec3> g_alb(npix, Vec3(0, 0, 0));

    #pragma omp parallel for schedule(dynamic, 4)
    for (int y = 0; y < h; ++y) {
        Rng rng(static_cast<uint64_t>(y + 1) * 7919ULL + 104729ULL, static_cast<uint64_t>(cfg.samples));
        for (int x = 0; x < w; ++x) {
            Vec3 acc(0, 0, 0);
            PrimaryGuide g{};
            for (int s = 0; s < cfg.samples; ++s) {
                float u = (x + rng.next_f32()) / static_cast<float>(w);
                float v = 1.0f - (y + rng.next_f32()) / static_cast<float>(h);
                Ray r = cam.get_ray(u, v);
                Vec3 sample = trace_scene_path(r, sc, cfg.max_bounces, rng, s == 0 ? &g : nullptr);
                if (is_finite(sample)) {
                    acc.x += std::min(sample.x, 14.0f);
                    acc.y += std::min(sample.y, 14.0f);
                    acc.z += std::min(sample.z, 14.0f);
                }
            }
            size_t idx = static_cast<size_t>(y) * w + x;
            hdr[idx] = acc / static_cast<float>(cfg.samples);
            g_norm[idx] = g.normal;
            g_depth[idx] = g.depth;
            g_alb[idx] = g.albedo;
        }
    }

    if (cfg.denoise) {
        atrous_denoise_hdr(hdr, g_norm, g_depth, g_alb, w, h, 3);
    }

    std::vector<uint8_t> rgb(npix * 3);
    for (size_t i = 0; i < npix; ++i) {
        Vec3 mapped = aces_filmic(hdr[i] * cfg.exposure);
        rgb[i * 3 + 0] = static_cast<uint8_t>(std::round(linear_to_srgb(mapped.x) * 255.0f));
        rgb[i * 3 + 1] = static_cast<uint8_t>(std::round(linear_to_srgb(mapped.y) * 255.0f));
        rgb[i * 3 + 2] = static_cast<uint8_t>(std::round(linear_to_srgb(mapped.z) * 255.0f));
    }
    return rgb;
}

inline Camera make_scene_camera(const Scene& sc, float t_sec, float aspect) {
    Vec3 eye = sc.camera.anim.eye.evaluate(t_sec, sc.camera.eye);
    Vec3 tgt = sc.camera.anim.target.evaluate(t_sec, sc.camera.target);
    float fov = sc.camera.anim.fov.evaluate(t_sec, sc.camera.fov_deg);
    Camera cam;
    cam.look_at(eye, tgt, sc.camera.up, fov, aspect);
    return cam;
}

inline bool render_scene_preview_grid(const Scene& sc, const std::string& out_path,
                                      int tile_w = 320, int tile_h = 240, int samples = 8, int bounces = 4) {
    Vec3 ctr = sc.scene_bounds.center();
    float diag = std::max(5.0f, length(sc.scene_bounds.extent()));
    float dist = diag * 1.45f;
    float aspect = static_cast<float>(tile_w) / static_cast<float>(tile_h);
    struct View { const char* label; Vec3 eye; Vec3 up; };
    View views[4] = {
        {"FRONT",     ctr + Vec3(0, diag * 0.14f, dist),                  {0, 1, 0}},
        {"SIDE",      ctr + Vec3(dist, diag * 0.14f, 0),                  {0, 1, 0}},
        {"TOP",       ctr + Vec3(0, dist * 1.15f, diag * 0.06f),          {0, 0, -1}},
        {"ISOMETRIC", ctr + Vec3(dist * 0.72f, dist * 0.56f, dist * 0.72f), {0, 1, 0}}
    };
    RenderSettings cfg{tile_w, tile_h, samples, bounces, false, true, 1.0f};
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

// Render real keyframe-animated multi-object scene to H.264 MP4 via direct ffmpeg pipe (no shell)
inline bool render_scene_video_mp4(Scene& sc, const std::string& out_path,
                                   int width = 640, int height = 360, int frames = 48,
                                   int fps = 24, int samples = 4, int bounces = 4) {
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
            const_cast<char*>("-crf"), const_cast<char*>("19"),
            const_cast<char*>("-movflags"), const_cast<char*>("+faststart"),
            const_cast<char*>(out_path.c_str()),
            nullptr
        };
        execvp("ffmpeg", argv);
        _exit(127);
    }

    close(pipe_fd[0]);
    float aspect = static_cast<float>(width) / static_cast<float>(height);
    RenderSettings cfg{width, height, samples, bounces, false, true, 1.0f};
    bool write_ok = true;

    for (int f = 0; f < frames; ++f) {
        float t = (frames <= 1) ? 0.0f : (sc.duration_sec * static_cast<float>(f) / static_cast<float>(frames - 1));
        sc.evaluate_at_time(t);
        Camera cam = make_scene_camera(sc, t, aspect);
        auto rgb = render_scene_rgb(sc, cam, cfg);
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
