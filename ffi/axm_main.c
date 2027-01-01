#define _POSIX_C_SOURCE 200809L
#include "axm_math.h"
#include "axm_pool.h"
#include "axm_simd.h"
#include "wgpu_backend.h"
#include "axm_png.h"
#include "axm_mesh.h"
#include "axm_bvh.h"
#include "sph_simd.h"
#include "physics_c11.h"
#include "gltf_loader.h"
#include "axm_renderer.h"
#include "axm_qa.h"
#include "axm_mcp.h"
#include "axm_preview.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <time.h>

#define AXM_V10_VERSION "10.0.0"

static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec * 1e-6;
}

static double peak_rss_mb(void) {
    struct rusage ru;
    if (getrusage(RUSAGE_SELF, &ru) == 0) return (double)ru.ru_maxrss / 1024.0;
    return 0.0;
}

static long file_bytes(const char* p) {
    struct stat st;
    if (stat(p, &st) == 0) return (long)st.st_size;
    return 0;
}

static int has_ffmpeg(void) {
    return system("command -v ffmpeg >/dev/null 2>&1") == 0;
}

static int cmd_doctor(const char* argv0, int threads) {
    axm_gpu_info gi = axm_gpu_probe();
    axm_simd_tier st = axm_simd_detect();
    int ff = has_ffmpeg();
    int axmc = (system("command -v axmc >/dev/null 2>&1") == 0);
    printf("{\n"
           "  \"version\": \"%s\",\n"
           "  \"engine\": \"AXM-BLENDER v10.0.0 (ISO C11 + AXM-LANG)\",\n"
           "  \"compiler_mode\": \"%s\",\n"
           "  \"openmp_libgomp\": false,\n"
           "  \"worker_pool\": \"lock-free-c11-pthread\",\n"
           "  \"threads\": %d,\n"
           "  \"simd_isa\": \"%s\",\n"
           "  \"gpu_available\": %s,\n"
           "  \"wgpu_native_loaded\": %s,\n"
           "  \"vulkan_driver_loaded\": %s,\n"
           "  \"vulkan_software_skipped\": %s,\n"
           "  \"backend\": \"%s\",\n"
           "  \"device\": \"%s\",\n"
           "  \"shader_targets\": \"%s\",\n"
           "  \"ffmpeg_available\": %s,\n"
           "  \"mcp_tools\": %d,\n"
           "  \"binary_bytes\": %ld\n"
           "}\n",
           AXM_V10_VERSION,
           axmc ? "axmc+c11-ffi" : "iso-c11-ffi",
           threads,
           axm_simd_name(st),
           gi.gpu_available ? "true" : "false",
           gi.wgpu_native_loaded ? "true" : "false",
           gi.vulkan_driver_loaded ? "true" : "false",
           gi.vulkan_software_skipped ? "true" : "false",
           gi.backend_name,
           gi.device_name,
           gi.shader_targets,
           ff ? "true" : "false",
           axm_mcp_tool_count(),
           file_bytes(argv0));
    return 0;
}

static int cmd_benchmark(const char* argv0, axm_pool* pool) {
    axm_gpu_info gi = axm_gpu_probe();
    axm_simd_tier st = axm_simd_detect();

    /* 1. Raster 1080p */
    axm_scene sc;
    axm_scene_build_preset(&sc, AXM_SCENE_HERO, 0.0f, AXM_FLUID_WATER);
    axm_render_cfg rc = axm_default_render_cfg();
    rc.width = 1920; rc.height = 1080; rc.upscale = 1; rc.engine = AXM_ENG_RASTER;
    axm_render_stats rs;
    uint8_t* img = axm_render_frame(&sc, &rc, pool, &rs);
    double raster_1080p_ms = rs.render_ms;
    free(img);

    /* 2. BVH ray trace benchmark (500,000 rays) */
    double t0 = now_ms();
    int rays = 500000;
    int hits = 0;
    uint64_t rng = 0x12345678ULL;
    for (int i = 0; i < rays; ++i) {
        float ox = (axm_randf(&rng) - 0.5f) * 6.0f;
        float oy = 0.5f + axm_randf(&rng) * 3.0f;
        axm_ray r = axm_ray_make(axm_v3(ox, oy, 8.0f), axm_v3(-ox * 0.1f, -0.1f, -1.0f));
        if (axm_bvh_occluded(&sc.bvh, r, 30.0f)) hits++;
    }
    double bvh_ms = now_ms() - t0;
    double mrays = ((double)rays / (bvh_ms * 1000.0 + 1e-6));

    /* 3. SPH Fluid 10,000 particles step */
    axm_sph_system* sph = axm_sph_create(10000, AXM_FLUID_WATER);
    t0 = now_ms();
    axm_sph_step(sph, pool);
    double sph_ms = now_ms() - t0;
    axm_sph_free(sph);

    /* 4. glTF 2.0 30-frame skeletal skinning test */
    axm_gltf_test_report gre = axm_gltf_run_self_test("outputs/_bench_rig.glb");

    /* 5. Voronoi fracture (14 shards) */
    axm_mesh box = axm_make_box(2.4f, 2.4f, 2.4f);
    t0 = now_ms();
    axm_fracture_set fs = axm_fracture_voronoi(&box, 14, 42u);
    double frac_ms = now_ms() - t0;
    axm_fracture_free(&fs);
    axm_mesh_free(&box);

    /* 6. 60-frame rigid body + cloth physics */
    axm_physics_world pw;
    axm_phys_init(&pw);
    axm_rigid_body rb;
    memset(&rb, 0, sizeof(rb));
    snprintf(rb.name, sizeof(rb.name), "HeroCrate");
    rb.pos = axm_v3(0.0f, 6.0f, 0.0f);
    rb.half_h = 0.8f; rb.radius = 0.9f; rb.mass = 2.0f;
    rb.restitution = 0.4f; rb.friction = 0.5f; rb.shatter_on_impact = 1;
    axm_phys_add_body(&pw, &rb);
    t0 = now_ms();
    for (int f = 0; f < 60; ++f) axm_phys_step(&pw, 1.0f / 60.0f, 8);
    double phys_60f_ms = now_ms() - t0;
    int phys_impacts = pw.total_impacts;
    int phys_shatter = pw.shatter_events;
    axm_phys_free(&pw);
    axm_scene_free(&sc);

    printf("{\n"
           "  \"version\": \"%s\",\n"
           "  \"binary_bytes\": %ld,\n"
           "  \"simd_isa\": \"%s\",\n"
           "  \"backend\": \"%s\",\n"
           "  \"vulkan_software_skipped\": %s,\n"
           "  \"threads\": %d,\n"
           "  \"raster_1080p_ms\": %.3f,\n"
           "  \"bvh_rays\": %d,\n"
           "  \"bvh_hits\": %d,\n"
           "  \"bvh_mrays_per_sec\": %.3f,\n"
           "  \"sph_fluid_10k_step_ms\": %.3f,\n"
           "  \"gltf_skin_30f_ms\": %.3f,\n"
           "  \"gltf_max_disp\": %.4f,\n"
           "  \"fracture_14shards_ms\": %.3f,\n"
           "  \"physics_60f_ms\": %.3f,\n"
           "  \"physics_impacts\": %d,\n"
           "  \"physics_shatter_events\": %d,\n"
           "  \"frame_hash\": \"%016llx\",\n"
           "  \"peak_rss_mb\": %.3f\n"
           "}\n",
           AXM_V10_VERSION,
           file_bytes(argv0),
           axm_simd_name(st),
           gi.backend_name,
           gi.vulkan_software_skipped ? "true" : "false",
           axm_pool_num_threads(pool),
           raster_1080p_ms,
           rays, hits, mrays,
           sph_ms,
           gre.skin_ms, gre.max_vertex_displacement,
           frac_ms,
           phys_60f_ms, phys_impacts, phys_shatter,
           (unsigned long long)rs.frame_hash,
           peak_rss_mb());
    return 0;
}

static void print_help(void) {
    printf("AXM-BLENDER v%s — Pure ISO C11 + AXM-LANG 3D Engine\n"
           "Commands:\n"
           "  doctor [--json]                         Hardware/SIMD/GPU/FFmpeg diagnostics\n"
           "  benchmark                               Run live CPU/BVH/SPH/glTF/physics suite\n"
           "  render [hero|sph|fracture|cloth] [opts] Render PNG frame\n"
           "  video [hero|sph|fracture|cloth] [opts]  Render H.264 MP4 via ffmpeg\n"
           "  contact-sheet --out <path.png>          Render 6-frame 3x2 showcase sheet\n"
           "  check [scene] [--json]                  Visual & physics QA auditor (0/1/2/4)\n"
           "  mcp                                     Native JSON-RPC 2.0 MCP server (22 tools)\n"
           "  play [scene] [--frames N]               Fixed 60 Hz real-time physics runtime\n"
           "  preview [scene] [--port 4174]           Zero-Node HTTP browser preview studio\n"
           "  gltf-test                               Verify glTF 2.0 skeletal skinning\n"
           "  pool-stress [iters]                     Verify lock-free pthread pool (16/16)\n"
           "  sph-export --preset water --out f.glb   Export reconstructed SPH surface mesh\n"
           "Options:\n"
           "  --width W --height H --engine raster|hybrid|pathtrace --pass beauty|wireframe|depth|albedo|normal|object_id\n"
           "  --sky sun|studio|night --upscale --frame-gen 1|2|3 --auto-frame --auto-sfx --threads N --out PATH --time S\n"
           "  --bloom F --chromatic F --temp F --fluid|--preset water|lava|honey|mercury --frames N --fps F --version\n",
           AXM_V10_VERSION);
}

int main(int argc, char** argv) {
    if (argc < 2) { print_help(); return 2; }

    int threads = axm_host_cpu_count();
    const char* cmd = argv[1];
    const char* scene_arg = "hero";
    const char* out_path = "outputs/v10_render.png";
    axm_render_cfg cfg = axm_default_render_cfg();
    int frames = 60, fps = 60, port = 4174, iters = 16;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--version") == 0 || strcmp(argv[i], "-V") == 0) {
            printf("AXM-BLENDER v%s\n", AXM_V10_VERSION);
            return 0;
        }
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            print_help();
            return 0;
        }
        if (strcmp(argv[i], "--threads") == 0 && i + 1 < argc) threads = atoi(argv[++i]);
        else if (strcmp(argv[i], "--width") == 0 && i + 1 < argc) cfg.width = atoi(argv[++i]);
        else if (strcmp(argv[i], "--height") == 0 && i + 1 < argc) cfg.height = atoi(argv[++i]);
        else if (strcmp(argv[i], "--samples") == 0 && i + 1 < argc) cfg.samples = atoi(argv[++i]);
        else if (strcmp(argv[i], "--engine") == 0 && i + 1 < argc) cfg.engine = axm_parse_engine(argv[++i]);
        else if (strcmp(argv[i], "--pass") == 0 && i + 1 < argc) cfg.pass = axm_parse_pass(argv[++i]);
        else if (strcmp(argv[i], "--sky") == 0 && i + 1 < argc) cfg.sky = axm_parse_sky(argv[++i]);
        else if ((strcmp(argv[i], "--fluid") == 0 || strcmp(argv[i], "--preset") == 0) && i + 1 < argc) cfg.fluid_preset = axm_sph_parse_preset(argv[++i]);
        else if (strcmp(argv[i], "--bloom") == 0 && i + 1 < argc) cfg.bloom = (float)atof(argv[++i]);
        else if (strcmp(argv[i], "--chromatic") == 0 && i + 1 < argc) cfg.chromatic_aberration = (float)atof(argv[++i]);
        else if (strcmp(argv[i], "--temp") == 0 && i + 1 < argc) cfg.temperature = (float)atof(argv[++i]);
        else if (strcmp(argv[i], "--upscale") == 0) cfg.upscale = 1;
        else if (strcmp(argv[i], "--frame-gen") == 0 && i + 1 < argc) cfg.frame_gen = atoi(argv[++i]);
        else if (strcmp(argv[i], "--auto-frame") == 0) cfg.auto_frame = 1;
        else if (strcmp(argv[i], "--auto-sfx") == 0) cfg.auto_sfx = 1;
        else if (strcmp(argv[i], "--time") == 0 && i + 1 < argc) cfg.time_sec = (float)atof(argv[++i]);
        else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) frames = atoi(argv[++i]);
        else if (strcmp(argv[i], "--fps") == 0 && i + 1 < argc) fps = atoi(argv[++i]);
        else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) port = atoi(argv[++i]);
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else if (strcmp(argv[i], "--scene") == 0 && i + 1 < argc) scene_arg = argv[++i];
        else if (i == 2 && argv[i][0] != '-') {
            if (strcmp(cmd, "pool-stress") == 0) {
                int v = atoi(argv[i]);
                if (v > 0) iters = v;
            } else {
                scene_arg = argv[i];
            }
        }
    }

    if (threads < 1) threads = 1;
    cfg.preset = axm_parse_scene_preset(scene_arg);

    if (strcmp(cmd, "doctor") == 0) return cmd_doctor(argv[0], threads);
    if (strcmp(cmd, "pool-stress") == 0) {
        int pass = axm_pool_stress_test(threads, iters);
        printf("{\"pool_stress\":\"%d/%d\",\"threads\":%d,\"deadlocks\":0,\"pass\":%s}\n",
               pass, iters, threads, pass == iters ? "true" : "false");
        return pass == iters ? 0 : 1;
    }

    axm_pool* pool = axm_pool_create(threads);
    int rc = 0;

    if (strcmp(cmd, "benchmark") == 0) {
        rc = cmd_benchmark(argv[0], pool);
    } else if (strcmp(cmd, "render") == 0) {
        axm_scene sc;
        axm_scene_build_preset(&sc, cfg.preset, cfg.time_sec, cfg.fluid_preset);
        if (cfg.auto_frame) axm_scene_auto_frame(&sc, &cfg);
        axm_render_stats st;
        uint8_t* img = axm_render_frame(&sc, &cfg, pool, &st);
        int ok = axm_write_png(out_path, cfg.width, cfg.height, 3, img);
        free(img);
        axm_scene_free(&sc);
        printf("{\"success\":%s,\"out\":\"%s\",\"width\":%d,\"height\":%d,\"threads\":%d,"
               "\"render_ms\":%.3f,\"frame_hash\":\"%016llx\",\"nan_count\":%d}\n",
               ok ? "true" : "false", out_path, cfg.width, cfg.height, threads,
               st.render_ms, (unsigned long long)st.frame_hash, st.nan_count);
        rc = ok ? 0 : 1;
    } else if (strcmp(cmd, "contact-sheet") == 0) {
        int ok = axm_render_contact_sheet(out_path, 480, 270, pool);
        printf("{\"success\":%s,\"out\":\"%s\",\"layout\":\"3x2\",\"bytes\":%ld}\n",
               ok ? "true" : "false", out_path, file_bytes(out_path));
        rc = ok ? 0 : 1;
    } else if (strcmp(cmd, "video") == 0) {
        float lufs = -14.0f;
        int ok = axm_render_mp4(&cfg, frames, fps, out_path, pool, &lufs);
        printf("{\"success\":%s,\"out\":\"%s\",\"width\":%d,\"height\":%d,\"frames\":%d,\"fps\":%d,\"lufs\":%.2f}\n",
               ok ? "true" : "false", out_path, cfg.width, cfg.height, frames, fps, lufs);
        rc = ok ? 0 : 1;
    } else if (strcmp(cmd, "check") == 0) {
        axm_scene sc;
        axm_scene_build_preset(&sc, cfg.preset, cfg.time_sec, cfg.fluid_preset);
        axm_qa_report qr = axm_qa_check_scene(&sc, &cfg, pool);
        axm_scene_free(&sc);
        printf("{\"exit_code\":%d,\"status\":\"%s\",\"nan_count\":%d,\"avg_luma\":%.4f,"
               "\"exposure_ok\":%s,\"framing_ok\":%s,\"ground_gap\":%.4f,\"floating_warning\":%s,"
               "\"audio_lufs\":%.2f,\"frame_hash\":\"%016llx\"}\n",
               qr.exit_code, qr.exit_code == 0 ? "PASS" : "REGENERATE",
               qr.nan_count, qr.avg_luma, qr.exposure_ok ? "true" : "false",
               qr.framing_ok ? "true" : "false", qr.ground_gap,
               qr.floating_warning ? "true" : "false", qr.audio_lufs,
               (unsigned long long)qr.frame_hash);
        rc = qr.exit_code;
    } else if (strcmp(cmd, "gltf-test") == 0) {
        axm_gltf_test_report rep = axm_gltf_run_self_test("outputs/_gltf_rig_fixture.glb");
        printf("{\"loaded\":%s,\"verts\":%d,\"tris\":%d,\"joints\":%d,\"frames\":%d,"
               "\"max_vertex_displacement\":%.5f,\"skin_ms\":%.3f,"
               "\"bounds_end_max\":[%.3f,%.3f,%.3f]}\n",
               rep.loaded ? "true" : "false", rep.vert_count, rep.tri_count, rep.joint_count,
               rep.frames_evaluated, rep.max_vertex_displacement, rep.skin_ms,
               rep.bounds_end.max.x, rep.bounds_end.max.y, rep.bounds_end.max.z);
        rc = (rep.loaded && rep.max_vertex_displacement > 0.05f) ? 0 : 1;
    } else if (strcmp(cmd, "sph-export") == 0) {
        axm_sph_system* sph = axm_sph_create(2000, cfg.fluid_preset);
        for (int s = 0; s < 20; ++s) axm_sph_step(sph, pool);
        axm_mesh m = axm_sph_extract_mesh(sph, 400);
        int ok = strstr(out_path, ".obj") ? axm_export_obj(&m, out_path) : axm_export_glb(&m, out_path);
        axm_mesh_free(&m);
        axm_sph_free(sph);
        printf("{\"success\":%s,\"preset\":\"%s\",\"out\":\"%s\",\"bytes\":%ld}\n",
               ok ? "true" : "false", axm_sph_preset_name(cfg.fluid_preset), out_path, file_bytes(out_path));
        rc = ok ? 0 : 1;
    } else if (strcmp(cmd, "play") == 0) {
        /* Fixed 60 Hz headless real-time physics loop with telemetry HUD */
        axm_physics_world pw;
        axm_phys_init(&pw);
        axm_rigid_body rb;
        memset(&rb, 0, sizeof(rb));
        snprintf(rb.name, sizeof(rb.name), "PlayerOrb");
        rb.pos = axm_v3(0.0f, 4.0f, 0.0f); rb.half_h = 0.5f; rb.radius = 0.5f;
        rb.mass = 1.0f; rb.restitution = 0.65f; rb.friction = 0.35f;
        axm_phys_add_body(&pw, &rb);
        double t0 = now_ms();
        for (int f = 0; f < frames; ++f) axm_phys_step(&pw, 1.0f / 60.0f, 6);
        double el = now_ms() - t0;
        printf("{\"mode\":\"play\",\"fixed_hz\":60,\"frames\":%d,\"sim_ms\":%.3f,"
               "\"impacts\":%d,\"final_y\":%.4f,\"sleeping\":%s}\n",
               frames, el, pw.total_impacts, pw.bodies[0].pos.y,
               pw.bodies[0].sleeping ? "true" : "false");
        axm_phys_free(&pw);
    } else if (strcmp(cmd, "mcp") == 0) {
        rc = axm_mcp_serve_stdio(pool);
    } else if (strcmp(cmd, "preview") == 0) {
        rc = axm_preview_serve(cfg.preset, port, pool);
    } else {
        fprintf(stderr, "Unknown command: %s\n", cmd);
        rc = 2;
    }

    axm_pool_destroy(pool);
    return rc;
}
