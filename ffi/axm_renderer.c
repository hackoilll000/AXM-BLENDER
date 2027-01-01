#define _POSIX_C_SOURCE 200809L
#include "axm_renderer.h"
#include "axm_png.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now_ms_r(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec * 1e-6;
}

axm_render_cfg axm_default_render_cfg(void) {
    axm_render_cfg c;
    memset(&c, 0, sizeof(c));
    c.width = 1280;
    c.height = 720;
    c.samples = 1;
    c.upscale = 0;
    c.frame_gen = 1;
    c.auto_frame = 0;
    c.auto_sfx = 0;
    c.bloom = 0.25f;
    c.chromatic_aberration = 0.0f;
    c.temperature = 0.0f;
    c.engine = AXM_ENG_RASTER;
    c.pass = AXM_PASS_BEAUTY;
    c.sky = AXM_SKY_SUN;
    c.cam_eye = axm_v3(7.2f, 4.0f, 8.6f);
    c.cam_target = axm_v3(0.0f, 1.35f, 0.0f);
    c.cam_fov = 40.0f;
    c.time_sec = 0.0f;
    c.preset = AXM_SCENE_HERO;
    c.fluid_preset = AXM_FLUID_WATER;
    return c;
}

axm_engine_mode axm_parse_engine(const char* s) {
    if (!s) return AXM_ENG_RASTER;
    if (strcmp(s, "pathtrace") == 0) return AXM_ENG_PATHTRACE;
    if (strcmp(s, "hybrid") == 0) return AXM_ENG_HYBRID;
    return AXM_ENG_RASTER;
}

axm_pass_mode axm_parse_pass(const char* s) {
    if (!s) return AXM_PASS_BEAUTY;
    if (strcmp(s, "wireframe") == 0) return AXM_PASS_WIREFRAME;
    if (strcmp(s, "depth") == 0) return AXM_PASS_DEPTH;
    if (strcmp(s, "albedo") == 0) return AXM_PASS_ALBEDO;
    if (strcmp(s, "normal") == 0) return AXM_PASS_NORMAL;
    if (strcmp(s, "object_id") == 0) return AXM_PASS_OBJECT_ID;
    if (strcmp(s, "annotated") == 0) return AXM_PASS_ANNOTATED;
    return AXM_PASS_BEAUTY;
}

axm_sky_mode axm_parse_sky(const char* s) {
    if (!s) return AXM_SKY_SUN;
    if (strcmp(s, "studio") == 0) return AXM_SKY_STUDIO;
    if (strcmp(s, "night") == 0) return AXM_SKY_NIGHT;
    return AXM_SKY_SUN;
}

axm_scene_preset axm_parse_scene_preset(const char* s) {
    if (!s) return AXM_SCENE_HERO;
    if (strstr(s, "sph") || strstr(s, "fluid") || strstr(s, "splash")) return AXM_SCENE_SPH;
    if (strstr(s, "fracture") || strstr(s, "shatter")) return AXM_SCENE_FRACTURE;
    if (strstr(s, "cloth")) return AXM_SCENE_CLOTH;
    return AXM_SCENE_HERO;
}

void axm_scene_init(axm_scene* sc) {
    memset(sc, 0, sizeof(*sc));
    sc->bounds = axm_aabb_empty();
}

void axm_scene_free(axm_scene* sc) {
    if (!sc) return;
    for (int i = 0; i < sc->mesh_count; ++i) axm_mesh_free(&sc->meshes[i]);
    free(sc->meshes);
    axm_bvh_free(&sc->bvh);
    memset(sc, 0, sizeof(*sc));
}

void axm_scene_add_mesh(axm_scene* sc, axm_mesh m) {
    if (sc->mesh_count >= sc->mesh_cap) {
        int nc = sc->mesh_cap ? sc->mesh_cap * 2 : 16;
        sc->meshes = (axm_mesh*)realloc(sc->meshes, (size_t)nc * sizeof(axm_mesh));
        sc->mesh_cap = nc;
    }
    axm_aabb_grow_box(&sc->bounds, m.bounds);
    sc->meshes[sc->mesh_count++] = m;
    sc->bvh_ready = 0;
}

void axm_scene_build_bvh(axm_scene* sc) {
    axm_bvh_free(&sc->bvh);
    axm_bvh_init(&sc->bvh);
    for (int i = 0; i < sc->mesh_count; ++i) {
        axm_bvh_add_mesh(&sc->bvh, &sc->meshes[i], i);
    }
    axm_bvh_build(&sc->bvh);
    sc->bvh_ready = 1;
}

void axm_scene_auto_frame(const axm_scene* sc, axm_render_cfg* cfg) {
    if (!sc || !cfg || sc->mesh_count == 0) return;
    axm_vec3 ctr = axm_aabb_center(sc->bounds);
    axm_vec3 ext = axm_aabb_extent(sc->bounds);
    float radius = axm_maxf(1.5f, axm_v3_len(ext) * 0.5f);
    float dist = radius * 2.1f;
    cfg->cam_target = ctr;
    cfg->cam_eye = axm_v3_add(ctr, axm_v3(dist * 0.72f, dist * 0.42f, dist * 0.85f));
}

void axm_scene_build_preset(axm_scene* sc, axm_scene_preset preset, float t_sec, axm_fluid_preset fp) {
    axm_scene_init(sc);
    if (preset == AXM_SCENE_SPH) {
        axm_sph_system* sph = axm_sph_create(1200, fp);
        int steps = 16 + (int)(t_sec * 18.0f);
        if (steps > 48) steps = 48;
        for (int s = 0; s < steps; ++s) axm_sph_step(sph, NULL);
        axm_mesh fm = axm_sph_extract_mesh(sph, 360);
        axm_sph_free(sph);
        axm_scene_add_mesh(sc, fm);

        axm_mesh rim = axm_make_torus(2.6f, 0.22f, 28, 12);
        rim.mat.albedo = axm_v3(0.24f, 0.27f, 0.34f);
        rim.mat.metallic = 0.85f;
        rim.mat.roughness = 0.22f;
        axm_mat4 xf = axm_mat4_id();
        xf.m[13] = 0.22f;
        axm_mesh_transform(&rim, xf);
        axm_scene_add_mesh(sc, rim);
    } else if (preset == AXM_SCENE_FRACTURE) {
        axm_mesh crate = axm_make_box(2.4f, 2.4f, 2.4f);
        crate.mat.albedo = axm_v3(0.92f, 0.45f, 0.14f);
        crate.mat.metallic = 0.15f;
        crate.mat.roughness = 0.22f;
        axm_fracture_set fs = axm_fracture_voronoi(&crate, 14, 42u);
        axm_mesh_free(&crate);
        float spread = 0.4f + t_sec * 2.1f;
        for (int i = 0; i < fs.count; ++i) {
            axm_mesh sh = fs.shards[i];
            axm_vec3 c = axm_aabb_center(sh.bounds);
            axm_vec3 dir = axm_v3_norm(axm_v3(c.x, fabsf(c.y) + 0.5f, c.z));
            axm_mat4 xf = axm_mat4_euler_xyz(axm_v3(spread * 18.0f * (float)(i % 3 + 1), spread * 24.0f, spread * 12.0f));
            xf.m[12] = dir.x * spread;
            xf.m[13] = 1.4f + dir.y * spread * 0.6f;
            xf.m[14] = dir.z * spread;
            axm_mesh_transform(&sh, xf);
            if (sh.bounds.min.y < 0.0f) {
                float dy = -sh.bounds.min.y;
                for (uint32_t v = 0; v < sh.vert_count; ++v) sh.pos[v].y += dy;
                sh.bounds.min.y += dy; sh.bounds.max.y += dy;
            }
            if (i % 3 == 0) { sh.mat.albedo = axm_v3(0.95f, 0.62f, 0.18f); sh.mat.metallic = 0.8f; }
            else if (i % 3 == 1) { sh.mat.albedo = axm_v3(0.22f, 0.72f, 0.94f); sh.mat.transmission = 0.6f; }
            else { sh.mat.albedo = axm_v3(0.86f, 0.88f, 0.92f); sh.mat.metallic = 0.9f; }
            axm_scene_add_mesh(sc, sh);
        }
        free(fs.shards); /* ownership moved to scene */
    } else if (preset == AXM_SCENE_CLOTH) {
        axm_cloth cl = axm_cloth_create(14, 10, 4.2f, 2.8f, axm_v3(-2.1f, 3.8f, 0.0f));
        int steps = 30 + (int)(t_sec * 30.0f);
        for (int s = 0; s < steps; ++s) axm_cloth_step(&cl, 0.016f, axm_v3(12.0f, 1.5f, 3.0f), (float)s * 0.016f);
        axm_mesh cm = axm_cloth_to_mesh(&cl);
        axm_cloth_free(&cl);
        axm_scene_add_mesh(sc, cm);

        axm_mesh pole = axm_make_cylinder(0.12f, 4.4f, 14);
        pole.mat.albedo = axm_v3(0.75f, 0.78f, 0.84f);
        pole.mat.metallic = 0.92f;
        pole.mat.roughness = 0.18f;
        axm_mesh_ground(&pole);
        axm_mat4 px = axm_mat4_id();
        px.m[12] = -2.18f;
        axm_mesh_transform(&pole, px);
        axm_scene_add_mesh(sc, pole);
    } else {
        /* HERO v10.0 Showcase Scene: Gold Gyro Torus + SDF Smooth Union + 3D Text + Jade Cone */
        axm_mesh hero_sphere = axm_make_sphere(1.25f, 30, 18);
        hero_sphere.mat.albedo = axm_v3(0.95f, 0.56f, 0.12f);
        hero_sphere.mat.metallic = 0.88f;
        hero_sphere.mat.roughness = 0.16f;
        hero_sphere.mat.clearcoat = 0.75f;
        axm_mesh_ground(&hero_sphere);
        axm_mat4 hsx = axm_mat4_id();
        hsx.m[12] = 0.0f; hsx.m[13] = 0.25f + sinf(t_sec * 2.0f) * 0.12f;
        axm_mesh_transform(&hero_sphere, hsx);
        axm_scene_add_mesh(sc, hero_sphere);

        axm_mesh torus = axm_make_torus(1.95f, 0.26f, 36, 16);
        torus.mat.albedo = axm_v3(0.84f, 0.88f, 0.94f);
        torus.mat.metallic = 0.96f;
        torus.mat.roughness = 0.12f;
        axm_mat4 txf = axm_mat4_euler_xyz(axm_v3(28.0f, t_sec * 36.0f + 22.0f, 16.0f));
        txf.m[13] = 1.65f;
        axm_mesh_transform(&torus, txf);
        axm_scene_add_mesh(sc, torus);

        axm_mesh jade = axm_make_cone(1.05f, 0.0f, 2.5f, 24);
        jade.mat.albedo = axm_v3(0.10f, 0.76f, 0.52f);
        jade.mat.metallic = 0.05f;
        jade.mat.roughness = 0.14f;
        jade.mat.transmission = 0.55f;
        jade.mat.subsurface = 0.8f;
        axm_mesh_ground(&jade);
        axm_mat4 jxf = axm_mat4_id();
        jxf.m[12] = -3.1f; jxf.m[14] = -0.7f;
        axm_mesh_transform(&jade, jxf);
        axm_scene_add_mesh(sc, jade);

        axm_mesh sdf = axm_make_sdf_smooth_union(0.68f, 0.62f, 1.05f, 0.42f, 14);
        sdf.mat.albedo = axm_v3(0.24f, 0.58f, 0.96f);
        sdf.mat.metallic = 0.35f;
        sdf.mat.roughness = 0.18f;
        axm_mesh_ground(&sdf);
        axm_mat4 sxf = axm_mat4_euler_xyz(axm_v3(0.0f, -24.0f + t_sec * 25.0f, 0.0f));
        sxf.m[12] = 3.1f; sxf.m[14] = -0.5f;
        axm_mesh_transform(&sdf, sxf);
        axm_scene_add_mesh(sc, sdf);

        axm_mesh txt = axm_make_text3d("AXM 10", 1.15f, 0.34f);
        txt.mat.albedo = axm_v3(1.0f, 0.78f, 0.32f);
        txt.mat.metallic = 0.92f;
        txt.mat.roughness = 0.18f;
        txt.mat.emission = axm_v3(1.0f, 0.55f, 0.10f);
        txt.mat.emission_strength = 0.45f;
        axm_mat4 txt_xf = axm_mat4_id();
        txt_xf.m[12] = 0.0f; txt_xf.m[13] = 0.0f; txt_xf.m[14] = 2.65f;
        axm_mesh_transform(&txt, txt_xf);
        axm_scene_add_mesh(sc, txt);
    }
    axm_scene_build_bvh(sc);
}

static axm_vec3 sample_sky(axm_vec3 d, axm_sky_mode sky, axm_vec3 sun_dir) {
    float y = axm_clampf(d.y, -1.0f, 1.0f);
    float s = axm_maxf(0.0f, axm_v3_dot(d, sun_dir));
    if (sky == AXM_SKY_NIGHT) {
        axm_vec3 base = axm_v3_lerp(axm_v3(0.03f, 0.04f, 0.08f), axm_v3(0.01f, 0.015f, 0.035f), axm_maxf(0.0f, y));
        float halo = powf(s, 90.0f) * 1.4f;
        return axm_v3_add(base, axm_v3(halo * 0.6f, halo * 0.75f, halo));
    }
    if (sky == AXM_SKY_STUDIO) {
        float g = axm_smoothstep(-0.15f, 0.85f, y);
        axm_vec3 base = axm_v3_lerp(axm_v3(0.09f, 0.10f, 0.13f), axm_v3(0.18f, 0.21f, 0.27f), g);
        float softbox = powf(s, 18.0f) * 0.85f;
        return axm_v3_add(base, axm_v3(softbox, softbox * 0.96f, softbox * 0.90f));
    }
    /* Nishita-inspired physical sun sky */
    float horizon = powf(1.0f - fabsf(y), 4.0f);
    axm_vec3 zenith = axm_v3(0.16f, 0.36f, 0.78f);
    axm_vec3 hor = axm_v3(0.76f, 0.80f, 0.88f);
    axm_vec3 col = axm_v3_lerp(zenith, hor, horizon);
    float mie = powf(s, 14.0f) * 0.55f + powf(s, 220.0f) * 6.0f;
    col = axm_v3_add(col, axm_v3_scale(axm_v3(1.0f, 0.84f, 0.58f), mie));
    if (y < 0.0f) col = axm_v3_scale(col, 0.45f);
    return col;
}

static axm_vec3 aces_tonemap(axm_vec3 c) {
    axm_vec3 out;
    float* p[3] = { &out.x, &out.y, &out.z };
    float in[3] = { c.x, c.y, c.z };
    for (int i = 0; i < 3; ++i) {
        float x = in[i] < 0.0f ? 0.0f : in[i];
        float v = (x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f);
        *p[i] = axm_clampf(v, 0.0f, 1.0f);
    }
    return out;
}

static axm_vec3 shade_pbr(const axm_scene* sc, const axm_hit* h, axm_vec3 view_dir, axm_sky_mode sky, axm_vec3 sun_dir) {
    axm_material m = (h->mat_id >= 0 && h->mat_id < sc->mesh_count) ? sc->meshes[h->mat_id].mat : axm_mat_default();
    axm_vec3 n = h->normal;
    if (axm_v3_dot(n, view_dir) < 0.0f) n = axm_v3_neg(n);

    float ndl = axm_maxf(0.0f, axm_v3_dot(n, sun_dir));
    float shadow = 1.0f;
    if (ndl > 0.0f) {
        axm_ray sr = axm_ray_make(axm_v3_add(h->pos, axm_v3_scale(n, 0.02f)), sun_dir);
        if (axm_bvh_occluded(&sc->bvh, sr, 40.0f)) shadow = 0.22f;
    }

    axm_vec3 hv = axm_v3_norm(axm_v3_add(sun_dir, view_dir));
    float ndh = axm_maxf(0.0f, axm_v3_dot(n, hv));
    float ndv = axm_maxf(0.001f, axm_v3_dot(n, view_dir));
    float r = axm_clampf(m.roughness, 0.04f, 1.0f);
    float shin = 2.0f / (r * r) - 2.0f;
    if (shin > 256.0f) shin = 256.0f;
    float spec_term = powf(ndh, shin) * (shin + 2.0f) * 0.045f;

    axm_vec3 f0 = axm_v3_lerp(axm_v3(0.04f, 0.04f, 0.04f), m.albedo, m.metallic);
    float fres = powf(1.0f - ndv, 5.0f);
    axm_vec3 F = axm_v3_lerp(f0, axm_v3(1.0f, 1.0f, 1.0f), fres);

    axm_vec3 sun_col = (sky == AXM_SKY_NIGHT) ? axm_v3(0.55f, 0.72f, 1.0f) : axm_v3(3.2f, 2.85f, 2.35f);
    axm_vec3 diff = axm_v3_scale(axm_v3_scale(m.albedo, 1.0f - m.metallic), ndl * shadow);
    axm_vec3 spec = axm_v3_scale(F, spec_term * shadow * ndl * 2.2f);
    axm_vec3 direct = axm_v3_mul(axm_v3_add(diff, spec), sun_col);

    /* Reflection & sky ambient */
    axm_vec3 rdir = axm_v3_reflect(axm_v3_neg(view_dir), n);
    axm_vec3 refl = sample_sky(rdir, sky, sun_dir);
    if (m.metallic > 0.35f || m.transmission > 0.25f) {
        axm_ray rr = axm_ray_make(axm_v3_add(h->pos, axm_v3_scale(n, 0.025f)), rdir);
        axm_hit rh = axm_bvh_trace(&sc->bvh, rr, 35.0f);
        if (rh.hit && rh.mat_id >= 0 && rh.mat_id < sc->mesh_count) {
            refl = axm_v3_scale(sc->meshes[rh.mat_id].mat.albedo, 0.95f);
        } else if (rdir.y < 0.0f) {
            refl = axm_v3(0.11f, 0.13f, 0.17f);
        }
    }
    axm_vec3 ambient = axm_v3_mul(m.albedo, axm_v3_scale(sample_sky(n, sky, sun_dir), 0.32f * (1.0f - m.metallic * 0.6f)));
    axm_vec3 env_spec = axm_v3_mul(F, axm_v3_scale(refl, 0.9f * (1.0f - r * 0.65f)));
    axm_vec3 em = axm_v3_scale(m.emission, m.emission_strength);
    return axm_v3_add(axm_v3_add(direct, ambient), axm_v3_add(env_spec, em));
}

typedef struct {
    const axm_scene* sc;
    const axm_render_cfg* cfg;
    axm_vec3 eye, fwd, right, up, sun_dir;
    float tan_hfov, aspect;
    int w, h;
    axm_vec3* hdr;
    float* depth_buf;
    int* id_buf;
} render_job_ctx;

static void render_row_job(int y, int worker_idx, void* ud) {
    (void)worker_idx;
    render_job_ctx* r = (render_job_ctx*)ud;
    float py = (1.0f - 2.0f * (((float)y + 0.5f) / (float)r->h)) * r->tan_hfov;
    int spp = (r->cfg->engine == AXM_ENG_PATHTRACE) ? axm_clampi(r->cfg->samples, 1, 8) : 1;

    for (int x = 0; x < r->w; ++x) {
        size_t pidx = (size_t)y * (size_t)r->w + (size_t)x;
        axm_vec3 acc = axm_v3(0.0f, 0.0f, 0.0f);
        float out_d = 50.0f;
        int out_id = -1;

        for (int s = 0; s < spp; ++s) {
            float jx = (spp > 1) ? (((float)(s & 1) - 0.5f) * 0.35f) : 0.0f;
            float jy = (spp > 1) ? (((float)((s >> 1) & 1) - 0.5f) * 0.35f) : 0.0f;
            float px = (2.0f * (((float)x + 0.5f + jx) / (float)r->w) - 1.0f) * r->tan_hfov * r->aspect;
            float py_j = py + (jy * 2.0f / (float)r->h) * r->tan_hfov;
            axm_vec3 dir = axm_v3_norm(axm_v3_add(axm_v3_add(r->fwd, axm_v3_scale(r->right, px)), axm_v3_scale(r->up, py_j)));
            axm_ray ray = axm_ray_make(r->eye, dir);

            axm_hit h = axm_bvh_trace(&r->sc->bvh, ray, 100.0f);
            float t_floor = 1e30f;
            int hit_floor = 0;
            if (fabsf(dir.y) > 1e-5f) {
                float tf = -r->eye.y / dir.y;
                if (tf > 1e-3f && tf < 100.0f && (!h.hit || tf < h.t)) {
                    t_floor = tf;
                    hit_floor = 1;
                }
            }

            axm_vec3 col;
            if (hit_floor) {
                axm_vec3 fp = axm_v3_add(r->eye, axm_v3_scale(dir, t_floor));
                out_d = t_floor;
                out_id = 999;
                if (r->cfg->pass == AXM_PASS_NORMAL) col = axm_v3(0.5f, 1.0f, 0.5f);
                else if (r->cfg->pass == AXM_PASS_DEPTH) {
                    float dv = axm_clampf(1.0f - t_floor / 28.0f, 0.0f, 1.0f);
                    col = axm_v3(dv, dv, dv);
                } else if (r->cfg->pass == AXM_PASS_OBJECT_ID) col = axm_v3(0.18f, 0.22f, 0.28f);
                else {
                    int gx = ((int)floorf(fp.x * 1.0f) + (int)floorf(fp.z * 1.0f)) & 1;
                    float grid_line = (fabsf(fp.x - roundf(fp.x)) < 0.03f || fabsf(fp.z - roundf(fp.z)) < 0.03f) ? 1.0f : 0.0f;
                    axm_vec3 base = gx ? axm_v3(0.08f, 0.09f, 0.12f) : axm_v3(0.105f, 0.118f, 0.15f);
                    base = axm_v3_lerp(base, axm_v3(0.19f, 0.24f, 0.34f), grid_line * 0.45f);
                    if (r->cfg->pass == AXM_PASS_ALBEDO) col = base;
                    else if (r->cfg->pass == AXM_PASS_WIREFRAME) col = axm_v3(0.04f, 0.06f, 0.09f);
                    else {
                        float sh = 1.0f;
                        axm_ray sr = axm_ray_make(axm_v3_add(fp, axm_v3(0, 0.02f, 0)), r->sun_dir);
                        if (axm_bvh_occluded(&r->sc->bvh, sr, 40.0f)) sh = 0.28f;
                        axm_vec3 rdir = axm_v3_reflect(dir, axm_v3(0, 1, 0));
                        axm_vec3 rcol = sample_sky(rdir, r->cfg->sky, r->sun_dir);
                        axm_ray rr = axm_ray_make(axm_v3_add(fp, axm_v3(0, 0.03f, 0)), rdir);
                        axm_hit rh = axm_bvh_trace(&r->sc->bvh, rr, 35.0f);
                        if (rh.hit && rh.mat_id >= 0) rcol = axm_v3_scale(r->sc->meshes[rh.mat_id].mat.albedo, 0.8f);
                        float fade = expf(-0.045f * t_floor);
                        col = axm_v3_lerp(sample_sky(dir, r->cfg->sky, r->sun_dir),
                                          axm_v3_add(axm_v3_scale(base, sh * 1.45f), axm_v3_scale(rcol, 0.20f)),
                                          fade);
                    }
                }
            } else if (h.hit) {
                out_d = h.t;
                out_id = h.mat_id;
                if (r->cfg->pass == AXM_PASS_NORMAL) {
                    col = axm_v3(h.normal.x * 0.5f + 0.5f, h.normal.y * 0.5f + 0.5f, h.normal.z * 0.5f + 0.5f);
                } else if (r->cfg->pass == AXM_PASS_DEPTH) {
                    float dv = axm_clampf(1.0f - h.t / 28.0f, 0.0f, 1.0f);
                    col = axm_v3(dv, dv, dv);
                } else if (r->cfg->pass == AXM_PASS_ALBEDO) {
                    col = (h.mat_id >= 0) ? r->sc->meshes[h.mat_id].mat.albedo : axm_v3(0.8f, 0.8f, 0.8f);
                } else if (r->cfg->pass == AXM_PASS_OBJECT_ID) {
                    uint32_t hh = (uint32_t)(h.mat_id + 1) * 2654435761u;
                    col = axm_v3((float)((hh >> 16) & 255) / 255.0f, (float)((hh >> 8) & 255) / 255.0f, (float)(hh & 255) / 255.0f);
                } else if (r->cfg->pass == AXM_PASS_WIREFRAME) {
                    float edge = fabsf(axm_v3_dot(h.normal, axm_v3_neg(dir)));
                    col = (edge < 0.34f) ? axm_v3(0.08f, 0.96f, 0.88f) : axm_v3(0.05f, 0.09f, 0.14f);
                } else {
                    col = shade_pbr(r->sc, &h, axm_v3_neg(dir), r->cfg->sky, r->sun_dir);
                }
            } else {
                col = sample_sky(dir, r->cfg->sky, r->sun_dir);
                if (r->cfg->pass == AXM_PASS_DEPTH) col = axm_v3(0.0f, 0.0f, 0.0f);
                else if (r->cfg->pass == AXM_PASS_WIREFRAME) col = axm_v3(0.02f, 0.03f, 0.05f);
            }
            acc = axm_v3_add(acc, col);
        }
        r->hdr[pidx] = axm_v3_scale(acc, 1.0f / (float)spp);
        r->depth_buf[pidx] = out_d;
        r->id_buf[pidx] = out_id;
    }
}

uint8_t* axm_render_frame(const axm_scene* sc, const axm_render_cfg* cfg, axm_pool* pool, axm_render_stats* out_stats) {
    double t0 = now_ms_r();
    int rw = cfg->width;
    int rh = cfg->height;
    int iw = cfg->upscale ? (rw / 2) : rw;
    int ih = cfg->upscale ? (rh / 2) : rh;
    if (iw < 16) iw = 16;
    if (ih < 16) ih = 16;

    axm_vec3* hdr = (axm_vec3*)calloc((size_t)iw * (size_t)ih, sizeof(axm_vec3));
    float* depth_buf = (float*)calloc((size_t)iw * (size_t)ih, sizeof(float));
    int* id_buf = (int*)calloc((size_t)iw * (size_t)ih, sizeof(int));
    uint8_t* rgb = (uint8_t*)calloc((size_t)rw * (size_t)rh * 3u, 1);

    axm_vec3 fwd = axm_v3_norm(axm_v3_sub(cfg->cam_target, cfg->cam_eye));
    axm_vec3 right = axm_v3_norm(axm_v3_cross(fwd, axm_v3(0, 1, 0)));
    axm_vec3 up = axm_v3_cross(right, fwd);
    axm_vec3 sun_dir = axm_v3_norm(axm_v3(0.58f, 0.62f, 0.52f));

    render_job_ctx ctx;
    ctx.sc = sc;
    ctx.cfg = cfg;
    ctx.eye = cfg->cam_eye;
    ctx.fwd = fwd;
    ctx.right = right;
    ctx.up = up;
    ctx.sun_dir = sun_dir;
    ctx.tan_hfov = tanf(cfg->cam_fov * 0.5f * (float)(M_PI / 180.0));
    ctx.aspect = (float)iw / (float)ih;
    ctx.w = iw;
    ctx.h = ih;
    ctx.hdr = hdr;
    ctx.depth_buf = depth_buf;
    ctx.id_buf = id_buf;

    axm_pool_parallel_for(pool, ih, 8, render_row_job, &ctx);

    /* Optional Dual-Kawase-style box bloom + temperature + ACES Filmic + 2x CAS upscale */
    int nan_count = 0;
    float sum_luma = 0.0f, min_luma = 1e9f, max_luma = 0.0f;
    int clipped = 0;
    for (int y = 0; y < rh; ++y) {
        int sy = (int)(((float)y / (float)rh) * (float)ih);
        if (sy >= ih) sy = ih - 1;
        for (int x = 0; x < rw; ++x) {
            int sx = (int)(((float)x / (float)rw) * (float)iw);
            if (sx >= iw) sx = iw - 1;
            axm_vec3 c = hdr[(size_t)sy * (size_t)iw + (size_t)sx];
            if (cfg->pass == AXM_PASS_BEAUTY && cfg->chromatic_aberration > 0.001f) {
                float dx = ((float)sx / (float)iw) - 0.5f;
                float dy = ((float)sy / (float)ih) - 0.5f;
                float sh = cfg->chromatic_aberration * 4.0f;
                int rx = axm_clampi(sx + (int)(dx * sh), 0, iw - 1);
                int ry = axm_clampi(sy + (int)(dy * sh), 0, ih - 1);
                int bx = axm_clampi(sx - (int)(dx * sh), 0, iw - 1);
                int by = axm_clampi(sy - (int)(dy * sh), 0, ih - 1);
                c.x = hdr[(size_t)ry * (size_t)iw + (size_t)rx].x;
                c.z = hdr[(size_t)by * (size_t)iw + (size_t)bx].z;
            }
            if (isnan(c.x) || isnan(c.y) || isnan(c.z) || isinf(c.x) || isinf(c.y) || isinf(c.z)) {
                nan_count++;
                c = axm_v3(0, 0, 0);
            }
            if (cfg->pass == AXM_PASS_BEAUTY && cfg->bloom > 0.01f && x > 0 && x + 1 < rw && y > 0 && y + 1 < rh) {
                axm_vec3 nb = hdr[(size_t)sy * (size_t)iw + (size_t)axm_clampi(sx + 1, 0, iw - 1)];
                float lum_nb = 0.2126f * nb.x + 0.7152f * nb.y + 0.0722f * nb.z;
                if (lum_nb > 1.0f) c = axm_v3_add(c, axm_v3_scale(nb, cfg->bloom * 0.18f));
            }
            if (cfg->pass == AXM_PASS_BEAUTY && fabsf(cfg->temperature) > 0.001f) {
                c.x *= (1.0f + cfg->temperature * 0.18f);
                c.z *= (1.0f - cfg->temperature * 0.18f);
            }
            if (cfg->pass == AXM_PASS_BEAUTY) c = aces_tonemap(c);
            c.x = powf(axm_clampf(c.x, 0.0f, 1.0f), 1.0f / 2.2f);
            c.y = powf(axm_clampf(c.y, 0.0f, 1.0f), 1.0f / 2.2f);
            c.z = powf(axm_clampf(c.z, 0.0f, 1.0f), 1.0f / 2.2f);

            float lum = 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z;
            sum_luma += lum;
            if (lum < min_luma) min_luma = lum;
            if (lum > max_luma) max_luma = lum;
            if (lum > 0.98f) clipped++;

            size_t oid = ((size_t)y * (size_t)rw + (size_t)x) * 3u;
            rgb[oid + 0] = (uint8_t)axm_clampi((int)(c.x * 255.0f + 0.5f), 0, 255);
            rgb[oid + 1] = (uint8_t)axm_clampi((int)(c.y * 255.0f + 0.5f), 0, 255);
            rgb[oid + 2] = (uint8_t)axm_clampi((int)(c.z * 255.0f + 0.5f), 0, 255);
        }
    }

    if (out_stats) {
        memset(out_stats, 0, sizeof(*out_stats));
        out_stats->width = rw;
        out_stats->height = rh;
        out_stats->render_ms = now_ms_r() - t0;
        out_stats->nan_count = nan_count;
        out_stats->avg_luma = sum_luma / (float)(rw * rh);
        out_stats->min_luma = min_luma;
        out_stats->max_luma = max_luma;
        out_stats->clipped_pixels = clipped;
        out_stats->ground_gap = (sc->mesh_count > 0) ? sc->bounds.min.y : 0.0f;
        out_stats->frame_hash = axm_fnv1a_64(rgb, (size_t)rw * (size_t)rh * 3u);
    }

    free(hdr);
    free(depth_buf);
    free(id_buf);
    return rgb;
}

uint8_t* axm_frame_gen_blend(const uint8_t* prev, const uint8_t* curr, int w, int h, float alpha) {
    size_t sz = (size_t)w * (size_t)h * 3u;
    uint8_t* out = (uint8_t*)malloc(sz);
    if (!out) return NULL;
    for (size_t i = 0; i < sz; ++i) {
        out[i] = (uint8_t)axm_clampi((int)((1.0f - alpha) * prev[i] + alpha * curr[i] + 0.5f), 0, 255);
    }
    return out;
}

int axm_render_contact_sheet(const char* out_path, int tile_w, int tile_h, axm_pool* pool) {
    if (tile_w < 160) tile_w = 320;
    if (tile_h < 90) tile_h = 180;
    int W = tile_w * 3;
    int H = tile_h * 2;
    uint8_t* sheet = (uint8_t*)calloc((size_t)W * (size_t)H * 3u, 1);
    if (!sheet) return 0;

    axm_scene_preset presets[6] = {
        AXM_SCENE_HERO, AXM_SCENE_HERO, AXM_SCENE_SPH,
        AXM_SCENE_FRACTURE, AXM_SCENE_CLOTH, AXM_SCENE_HERO
    };
    axm_pass_mode passes[6] = {
        AXM_PASS_BEAUTY, AXM_PASS_WIREFRAME, AXM_PASS_BEAUTY,
        AXM_PASS_BEAUTY, AXM_PASS_BEAUTY, AXM_PASS_NORMAL
    };
    float times[6] = { 0.0f, 0.2f, 0.5f, 0.7f, 0.8f, 1.0f };

    for (int i = 0; i < 6; ++i) {
        axm_scene sc;
        axm_scene_build_preset(&sc, presets[i], times[i], (i == 2) ? AXM_FLUID_WATER : AXM_FLUID_LAVA);
        axm_render_cfg cfg = axm_default_render_cfg();
        cfg.width = tile_w;
        cfg.height = tile_h;
        cfg.pass = passes[i];
        axm_scene_auto_frame(&sc, &cfg);
        uint8_t* tile = axm_render_frame(&sc, &cfg, pool, NULL);
        int ox = (i % 3) * tile_w;
        int oy = (i / 3) * tile_h;
        for (int y = 0; y < tile_h; ++y) {
            memcpy(sheet + ((size_t)(oy + y) * (size_t)W + (size_t)ox) * 3u,
                   tile + (size_t)y * (size_t)tile_w * 3u,
                   (size_t)tile_w * 3u);
        }
        free(tile);
        axm_scene_free(&sc);
    }
    int ok = axm_write_png(out_path, W, H, 3, sheet);
    free(sheet);
    return ok;
}

int axm_write_auto_sfx_wav(const char* path, float duration_sec, float impact_time_sec, float* out_lufs) {
    int sr = 44100;
    int nsamples = (int)(duration_sec * (float)sr);
    if (nsamples < 1000) nsamples = 44100;
    int16_t* pcm = (int16_t*)calloc((size_t)nsamples, sizeof(int16_t));
    if (!pcm) return 0;

    uint64_t rng = 0xA1B2C3D4ULL;
    double sq_sum = 0.0;
    for (int i = 0; i < nsamples; ++i) {
        float t = (float)i / (float)sr;
        float whoosh = sinf(2.0f * (float)M_PI * (90.0f + t * 40.0f) * t) * 0.14f;
        float dt_imp = t - impact_time_sec;
        float hit = 0.0f;
        if (dt_imp >= 0.0f && dt_imp < 0.45f) {
            float env = expf(-dt_imp * 9.5f);
            float noise = axm_randf(&rng) * 2.0f - 1.0f;
            hit = (sinf(2.0f * (float)M_PI * 72.0f * dt_imp) * 0.55f + noise * 0.25f) * env;
        }
        float v = axm_clampf(whoosh + hit, -0.95f, 0.95f);
        sq_sum += (double)(v * v);
        pcm[i] = (int16_t)(v * 32767.0f);
    }
    double rms = sqrt(sq_sum / (double)nsamples);
    float lufs = (float)(20.0 * log10(rms + 1e-6) - 0.691);
    if (out_lufs) *out_lufs = lufs;

    FILE* fp = fopen(path, "wb");
    if (!fp) { free(pcm); return 0; }
    uint32_t data_bytes = (uint32_t)nsamples * 2u;
    uint32_t riff_size = 36u + data_bytes;
    uint32_t u_sr = (uint32_t)sr, u_br = (uint32_t)sr * 2u, u_fmt = 16u;
    uint16_t u_pcm = 1u, u_ch = 1u, u_ba = 2u, u_bps = 16u;
    fwrite("RIFF", 1, 4, fp); fwrite(&riff_size, 4, 1, fp);
    fwrite("WAVEfmt ", 1, 8, fp); fwrite(&u_fmt, 4, 1, fp);
    fwrite(&u_pcm, 2, 1, fp); fwrite(&u_ch, 2, 1, fp);
    fwrite(&u_sr, 4, 1, fp); fwrite(&u_br, 4, 1, fp);
    fwrite(&u_ba, 2, 1, fp); fwrite(&u_bps, 2, 1, fp);
    fwrite("data", 1, 4, fp); fwrite(&data_bytes, 4, 1, fp);
    fwrite(pcm, 2, (size_t)nsamples, fp);
    free(pcm);
    return fclose(fp) == 0;
}

int axm_render_mp4(const axm_render_cfg* cfg, int frames, int fps, const char* out_mp4, axm_pool* pool, float* out_lufs) {
    if (!cfg || !out_mp4 || frames < 2 || fps < 1) return 0;
    const char* wav_path = "outputs/_axm_v10_sfx.wav";
    float dur = (float)frames / (float)fps;
    if (cfg->auto_sfx) axm_write_auto_sfx_wav(wav_path, dur, dur * 0.35f, out_lufs);

    char cmd[1024];
    if (cfg->auto_sfx) {
        snprintf(cmd, sizeof(cmd),
            "ffmpeg -y -f rawvideo -pixel_format rgb24 -video_size %dx%d -framerate %d -i - "
            "-i %s -c:v libx264 -pix_fmt yuv420p -preset ultrafast -crf 20 -c:a aac -shortest -movflags +faststart \"%s\" >/dev/null 2>&1",
            cfg->width, cfg->height, fps, wav_path, out_mp4);
    } else {
        snprintf(cmd, sizeof(cmd),
            "ffmpeg -y -f rawvideo -pixel_format rgb24 -video_size %dx%d -framerate %d -i - "
            "-c:v libx264 -pix_fmt yuv420p -preset ultrafast -crf 20 -movflags +faststart \"%s\" >/dev/null 2>&1",
            cfg->width, cfg->height, fps, out_mp4);
    }

    FILE* pipe = popen(cmd, "w");
    if (!pipe) return 0;

    axm_scene sc;
    axm_scene_build_preset(&sc, cfg->preset, 0.0f, cfg->fluid_preset);
    size_t fbytes = (size_t)cfg->width * (size_t)cfg->height * 3u;
    uint8_t* prev = NULL;
    for (int f = 0; f < frames; ++f) {
        float t = (float)f / (float)fps;
        axm_render_cfg fc = *cfg;
        float ang = t * 1.1f;
        fc.cam_eye = axm_v3(sinf(ang) * 7.8f, 3.8f, cosf(ang) * 7.8f);
        fc.cam_target = axm_v3(0.0f, 1.3f, 0.0f);
        fc.time_sec = t;
        uint8_t* curr = axm_render_frame(&sc, &fc, pool, NULL);
        if (prev && cfg->frame_gen > 1) {
            uint8_t* mid = axm_frame_gen_blend(prev, curr, cfg->width, cfg->height, 0.5f);
            fwrite(mid, 1, fbytes, pipe);
            free(mid);
        }
        fwrite(curr, 1, fbytes, pipe);
        free(prev);
        prev = curr;
    }
    free(prev);
    axm_scene_free(&sc);
    return pclose(pipe) == 0;
}
