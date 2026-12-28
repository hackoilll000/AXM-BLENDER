#include "dsl.hpp"
#include "exporters.hpp"
#include "pathtracer.hpp"
#include "scene_renderer.hpp"
#include "axm_script.hpp"
#include "sfx.hpp"
#include "ai_vision.hpp"

#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
#include <chrono>
#include <cstring>
#include <cstdio>
#include <sys/stat.h>
#include <sys/resource.h>

using namespace axm;

static double now_ms() {
    using clk = std::chrono::steady_clock;
    return std::chrono::duration<double, std::milli>(clk::now().time_since_epoch()).count();
}

static long get_peak_rss_kb() {
    struct rusage ru{};
    if (getrusage(RUSAGE_SELF, &ru) == 0) return ru.ru_maxrss;
    return 0;
}

static long file_size(const std::string& p) {
    struct stat st{};
    if (stat(p.c_str(), &st) == 0) return static_cast<long>(st.st_size);
    return 0;
}

static void verify_written_file(const std::string& p, const char* label) {
    if (file_size(p) <= 0) {
        throw std::runtime_error(std::string(label) + " produced empty or missing output file: " + p);
    }
}

static std::string json_escape(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') {}
        else out += c;
    }
    return out;
}

static std::string engine_name(RenderEngine e) {
    if (e == RenderEngine::Hybrid) return "hybrid";
    if (e == RenderEngine::Raster) return "raster";
    return "pathtrace";
}

static RenderEngine parse_engine(const std::string& s) {
    if (s == "hybrid") return RenderEngine::Hybrid;
    if (s == "raster" || s == "eevee") return RenderEngine::Raster;
    if (s == "pathtrace" || s == "cycles" || s == "pt") return RenderEngine::PathTrace;
    throw std::runtime_error("Invalid --engine '" + s + "'. Use raster, hybrid, or pathtrace");
}

static std::string pass_mode_name(RenderPass p) {
    switch (p) {
        case RenderPass::Annotated: return "annotated";
        case RenderPass::ObjectID:  return "object_id";
        case RenderPass::Depth:     return "depth";
        case RenderPass::Normal:    return "normal";
        case RenderPass::Wireframe: return "wireframe";
        default:                    return "beauty";
    }
}

static RenderPass parse_pass_mode(const std::string& s) {
    if (s.empty() || s == "beauty") return RenderPass::Beauty;
    if (s == "annotated") return RenderPass::Annotated;
    if (s == "object_id" || s == "id" || s == "cryptomatte") return RenderPass::ObjectID;
    if (s == "depth") return RenderPass::Depth;
    if (s == "normal" || s == "normals") return RenderPass::Normal;
    if (s == "wireframe" || s == "wire") return RenderPass::Wireframe;
    throw std::runtime_error("Invalid --pass '" + s + "'. Use beauty, annotated, object_id, depth, normal, or wireframe");
}

static Vec3 parse_vec3_csv(const std::string& s, const char* flag) {
    std::stringstream ss(s);
    std::string tok;
    float vals[3] = {0.0f, 0.0f, 0.0f};
    int idx = 0;
    while (std::getline(ss, tok, ',') && idx < 3) {
        vals[idx++] = std::stof(tok);
    }
    if (idx != 3) {
        throw std::runtime_error(std::string("Invalid vector for ") + flag + " (expected X,Y,Z)");
    }
    return {vals[0], vals[1], vals[2]};
}

[[maybe_unused]] static Vec2 parse_vec2_csv(const std::string& s, const char* flag) {
    std::stringstream ss(s);
    std::string tok;
    float vals[2] = {0.0f, 0.0f};
    int idx = 0;
    while (std::getline(ss, tok, ',') && idx < 2) {
        vals[idx++] = std::stof(tok);
    }
    if (idx != 2) {
        throw std::runtime_error(std::string("Invalid 2D vector for ") + flag + " (expected X,Y)");
    }
    return {vals[0], vals[1]};
}

static constexpr const char* AXM_BLENDER_VERSION = "9.0.0";

static void print_usage() {
    std::cerr
        << "AXM-BLENDER v" << AXM_BLENDER_VERSION << " Full Studio + Agentic Vision Engine CLI\n"
        << "Usage:\n"
        << "  axm-blender-cli --scene <file.axmscene|json> [options]\n"
        << "  axm-blender-cli --axm-script <file.axm> [options]\n"
        << "  axm-blender-cli --pipe \"<dsl>\" [options]\n"
        << "  axm-blender-cli --build <box|cylinder|sphere|cone|torus> [--size S] [--segs N] [options]\n"
        << "  axm-blender-cli --benchmark\n"
        << "\nOptions:\n"
        << "  --engine <hybrid|raster|pathtrace>  Select renderer backend (default: pathtrace; hybrid on --preset movie)\n"
        << "  --pass <beauty|annotated|object_id|depth|normal|wireframe>  Render AI vision / technical pass\n"
        << "  --aov <csv>                Export AOV PNGs: diffuse,glossy,emission,depth,normal,object_id,motion\n"
        << "  --inspect-scene            Output JSON spatial report (bounds, screen rect, framing, gap, overlaps)\n"
        << "  --raycast X,Y              Cast normalized screen ray [0..1] and return hit object/material/point/normal\n"
        << "  --look-at <object_name>    Render 2x2 annotated contact sheet (Front/Side/Top/Perspective) centered on object\n"
        << "  --orbit-angles <csv>       Optional 4 azimuth angles (deg) for --look-at contact sheet (e.g. 0,90,180,270)\n"
        << "  --no-grid                  Disable studio floor grid lines while preserving floor reflections/shadows\n"
        << "  --upscale                  Render internal 50% HDR + A-Trous + 2x CAS edge-aware upscaler\n"
        << "  --frame-gen <1|2|3>        Depth/motion-clamped optical-flow frame interpolation step\n"
        << "  --auto-frame               Auto-frame camera around hero geometry (respects 2.39:1 cinema bars)\n"
        << "  --auto-sfx                 Synthesize deterministic 44.1kHz WAV impact/shatter SFX & mux into MP4\n"
        << "  --sky <studio|sun|night>   Select environment (Studio softbox, Nishita physical sky, or Night stars)\n"
        << "  --sun-dir X,Y,Z            Set physical sky sun direction vector\n"
        << "  --cinema-bars              Apply 2.39:1 widescreen cinematic letterbox framing\n"
        << "  --bloom <f>                Dual-Kawase Bloom/Glare strength (default 0.25)\n"
        << "  --chromatic <f>            Radial chromatic aberration strength (default 0)\n"
        << "  --temp <f>                 Color temperature shift (-1..1, warm/cool)\n"
        << "  --saturation <f>           Post-grade saturation (default 1.04)\n"
        << "  --contrast <f>             Post-grade contrast (default 1.0)\n"
        << "  --no-fxaa                  Disable post-process FXAA anti-aliasing\n"
        << "  --ground                   Shift single mesh so min.y == 0\n"
        << "  --topology                 Compute half-edge/edge-hash manifold & watertight report\n"
        << "  --simulate-physics         Run rigid-body (swept >=10 substeps), shatter, PBD cloth, particles & fluid\n"
        << "  --events-json <path>       Export physics impact timestamps JSON\n"
        << "  --check-collisions         Check AABB + triangle overlaps across animated scene frames\n"
        << "  --time <sec>               Evaluate scene animation / physics / skeleton at timestamp <sec>\n"
        << "  --export-glb <path>        Export binary glTF 2.0 (.glb) with POSITION, NORMAL, TEXCOORD_0\n"
        << "  --export-stl <path>        Export binary STL (.stl)\n"
        << "  --export-obj <path>        Export Wavefront OBJ + MTL (.obj)\n"
        << "  --export-kineta <path>     Export KINETA v1.0 scene JSON (.kineta.json)\n"
        << "  --preview-grid <path>      Render 2x2 4-angle studio PNG (Front/Side/Top/Isometric)\n"
        << "  --render <path> | --out <path>  Render cinema HDR or vision pass PNG\n"
        << "  --thumbnail <path>         Render 2D+3D hybrid thumbnail PNG\n"
        << "  --render-video <path>      Render animated H.264 yuv420p MP4 via pipelined ffmpeg\n"
        << "  --audio <path>             Mux WAV/MP3 audio track into rendered MP4 (-c:a aac)\n"
        << "  --aperture <f>             Thin-lens Depth of Field aperture diameter\n"
        << "  --focus-dist <d>           Focal plane distance from camera\n"
        << "  --shutter <sec>            Motion-blur shutter duration / strength\n"
        << "  --preset <youtube|shorts|square|hd|movie>\n"
        << "  --title <text> --subtitle <text> --badge <text>\n"
        << "  --width W --height H --samples S --bounces B --frames N --fps F --wireframe --no-denoise\n";
}

static bool write_physics_events_json(const Scene& sc, const std::string& path) {
    std::ostringstream js;
    js << std::fixed << std::setprecision(4);
    js << "{\n"
       << "  \"scene\": \"" << json_escape(sc.name) << "\",\n"
       << "  \"fps\": " << sc.fps << ",\n"
       << "  \"duration_sec\": " << sc.duration_sec << ",\n"
       << "  \"simulated_frames\": " << sc.simulated_frames << ",\n"
       << "  \"impact_count\": " << sc.impact_events.size() << ",\n"
       << "  \"impacts\": [\n";
    for (size_t i = 0; i < sc.impact_events.size(); ++i) {
        const auto& ev = sc.impact_events[i];
        js << "    {\"frame\": " << ev.frame
           << ", \"time_sec\": " << ev.time_sec
           << ", \"body_a\": \"" << json_escape(ev.body_a) << "\""
           << ", \"body_b\": \"" << json_escape(ev.body_b) << "\""
           << ", \"impact_speed\": " << ev.impact_speed
           << ", \"contact\": [" << ev.contact_point.x << ", " << ev.contact_point.y << ", " << ev.contact_point.z << "]"
           << ", \"triggered_shatter\": " << (ev.triggered_shatter ? "true" : "false") << "}"
           << (i + 1 < sc.impact_events.size() ? "," : "") << "\n";
    }
    js << "  ]\n}\n";
    std::string data = js.str();
    FILE* fp = std::fopen(path.c_str(), "w");
    if (!fp) return false;
    size_t w = std::fwrite(data.data(), 1, data.size(), fp);
    std::fclose(fp);
    return w == data.size();
}

static int run_benchmark(const char* argv0) {
    double t_start = now_ms();
    ComputeBackend gpu;
    long bin_bytes = (argv0 && argv0[0] != '\0') ? file_size(argv0) : 0;

    // 1. Primitive Generation (1,000 UV spheres 16x16)
    double t0 = now_ms();
    size_t total_tris = 0;
    for (int i = 0; i < 1000; ++i) {
        Mesh sp = make_sphere(1.0f, 16, 16);
        total_tris += sp.tris.size();
    }
    double ms_spheres = now_ms() - t0;

    // 2. Forma Pipe DSL CAD Pipeline (bevel + shell + CSG cut)
    const std::string dsl = "box(40,20,30) |> bevel(2,3,edges(all)) |> shell(2,faces(top)) |> cut(cylinder(5,25,32) |> move(0,10,0))";
    t0 = now_ms();
    Mesh cad = eval_pipe_dsl(dsl);
    double ms_cad = now_ms() - t0;

    // 3. CAD ops + v7.0 TrueType 3D Text + SDF Smooth Union + Watertight Fracture(6)
    t0 = now_ms();
    Mesh ext_m = eval_pipe_dsl("extrude([[0,0],[12,0],[12,4],[4,4],[4,12],[0,12]], 6)");
    Mesh rev_m = eval_pipe_dsl("revolve([[0,0],[6,0],[5,4],[2.5,8],[4,12],[0,12]], 32, 360)");
    Mesh swp_m = eval_pipe_dsl("sweep(1.2, [[0,0,0],[6,4,0],[12,4,6],[18,0,6]], 16)");
    Mesh sub_m = eval_pipe_dsl("box(10,10,10) |> subdivide(2)");
    double ms_cad_v3 = now_ms() - t0;

    t0 = now_ms();
    Mesh txt_m = make_text_3d("AXM", 2.5f, 0.25f);
    double ms_text3d = now_ms() - t0;
    TopologyReport txt_topo = check_topology(txt_m);
    bool text_wt = txt_topo.is_watertight && !txt_m.tris.empty();

    t0 = now_ms();
    Mesh sdf_m = sdf_smooth_union(make_box(12, 12, 12), make_sphere(7, 16, 12), 2.0f, 28);
    double ms_sdf = now_ms() - t0;

    t0 = now_ms();
    auto shards = fracture_mesh(make_box(16, 16, 16), 6, 42u);
    double ms_fracture = now_ms() - t0;
    bool fracture_wt = !shards.empty();
    for (const auto& s : shards) {
        TopologyReport tr = check_topology(s);
        if (!tr.is_watertight || tr.open_edges != 0) fracture_wt = false;
    }

    bool v3_all_wt = check_topology(ext_m).is_watertight &&
                     check_topology(rev_m).is_watertight &&
                     check_topology(swp_m).is_watertight &&
                     check_topology(sub_m).is_watertight &&
                     !txt_m.tris.empty() && !sdf_m.tris.empty() && fracture_wt;

    // 4. Physics + Cloth + Particle Simulation Benchmark (60 frames, 8 substeps)
    t0 = now_ms();
    Scene pscene;
    pscene.fps = 30;
    pscene.duration_sec = 2.0f;
    pscene.physics.enabled = true;
    {
        SceneObject ball;
        ball.name = "BenchBall";
        ball.mesh = make_sphere(3.0f, 16, 12);
        ball.pos = {0, 20, 0};
        ball.rb.enabled = true;
        ball.rb.mass = 2.0f;
        ball.rb.restitution = 0.65f;
        pscene.objects.push_back(std::move(ball));

        SceneObject cloth_obj;
        cloth_obj.name = "BenchCloth";
        cloth_obj.cloth.enabled = true;
        cloth_obj.cloth.cols = 14;
        cloth_obj.cloth.rows = 10;
        pscene.objects.push_back(std::move(cloth_obj));

        ParticleEmitterConfig pe;
        pe.enabled = true;
        pe.rate = 120.0f;
        pscene.emitters.push_back(pe);
    }
    pscene.finalize_hierarchy_and_blas();
    simulate_scene_physics_and_vfx(pscene, 60);
    double ms_physics = now_ms() - t0;

    // 5. Topology validation on CAD mesh
    t0 = now_ms();
    TopologyReport topo = check_topology(cad);
    double ms_topo = now_ms() - t0;

    // 6. SAH BVH Build + 500k Ray Traversal Throughput
    t0 = now_ms();
    BVH bvh;
    bvh.build(cad);
    double ms_bvh_build = now_ms() - t0;

    const int N_RAYS = 500000;
    int hits = 0;
    Vec3 ctr = cad.bounds.center();
    t0 = now_ms();
    #pragma omp parallel for reduction(+:hits) schedule(static)
    for (int i = 0; i < N_RAYS; ++i) {
        float ang = static_cast<float>(i % 1000) * 0.006283185f;
        float elev = (static_cast<float>(i / 1000) / 500.0f - 0.5f) * 2.0f;
        Vec3 dir = normalize(Vec3(std::cos(ang), elev * 0.4f, std::sin(ang)));
        Ray r(ctr - dir * 80.0f, dir);
        HitRecord rec;
        if (bvh.trace_ray(r, 1e20f, rec)) hits++;
    }
    double ms_rays = now_ms() - t0;
    double mrays_per_sec = (N_RAYS / 1e6) / std::max(1e-6, ms_rays / 1000.0);

    // 7. Real CPU Path Trace (640x480, 8 SPP, 4 bounces + thin-lens DoF)
    Camera cam;
    float diag = length(cad.bounds.extent());
    cam.look_at(ctr + Vec3(diag * 1.1f, diag * 0.85f, diag * 1.1f), ctr, {0, 1, 0}, 38.0f, 640.0f / 480.0f, 0.35f, diag * 1.75f);
    RenderSettings rs;
    rs.width = 640; rs.height = 480; rs.samples = 8; rs.max_bounces = 4; rs.denoise = true;
    t0 = now_ms();
    auto img = render_view_rgb(bvh, cad.mat, cam, rs);
    double ms_pathtrace = now_ms() - t0;

    // 8. v7.0 Raster 1080p (--upscale) & Hybrid 1080p (--upscale) Frame Render Benchmarks
    Scene hscene;
    {
        SceneObject ho;
        ho.name = "HeroCAD";
        ho.mesh = cad;
        ho.mesh.mat.metallic = 0.72f;
        ho.mesh.mat.roughness = 0.28f;
        hscene.objects.push_back(std::move(ho));
        SceneLight kl;
        kl.type = LightType::Sun;
        kl.direction = normalize(Vec3(-0.55f, -0.7f, -0.45f));
        kl.intensity = 3.2f;
        hscene.lights.push_back(kl);
    }
    hscene.finalize_hierarchy_and_blas();
    Camera hcam;
    hcam.look_at(ctr + Vec3(diag * 1.05f, diag * 0.75f, diag * 1.05f), ctr, {0, 1, 0}, 38.0f, 1920.0f / 1080.0f);
    RenderSettings rrs;
    rrs.width = 1920; rrs.height = 1080; rrs.samples = 1; rrs.max_bounces = 2;
    rrs.engine = RenderEngine::Raster;
    rrs.upscale_2x = true;
    rrs.bloom_strength = 0.28f;
    rrs.fxaa = true;
    t0 = now_ms();
    auto img_raster1080 = render_scene_rgb(hscene, hcam, rrs);
    double ms_raster_1080p = now_ms() - t0;
    (void)img_raster1080;

    RenderSettings hrs = rrs;
    hrs.samples = 4; hrs.max_bounces = 3;
    hrs.engine = RenderEngine::Hybrid;
    t0 = now_ms();
    auto img1080 = render_scene_rgb(hscene, hcam, hrs);
    double ms_hybrid_1080p = now_ms() - t0;
    (void)img1080;

    // 9. v6.0 10,000-Instance Stress Test (Frustum Culling + Auto-LOD + Raster 720p)
    Scene iscene;
    {
        SceneObject master;
        master.name = "InstMaster";
        master.mesh = make_sphere(1.8f, 16, 12);
        master.mesh.mat.albedo = {0.25f, 0.72f, 0.92f};
        master.mesh.mat.metallic = 0.55f;
        master.mesh.mat.roughness = 0.35f;
        iscene.objects.push_back(std::move(master));
        iscene.instances.reserve(10000);
        for (int z = 0; z < 100; ++z) {
            for (int x = 0; x < 100; ++x) {
                SceneInstance si;
                si.master_obj_idx = 0;
                si.pos = {(x - 50) * 6.0f, 2.0f, (z - 50) * 6.0f};
                iscene.instances.push_back(si);
            }
        }
    }
    t0 = now_ms();
    iscene.finalize_hierarchy_and_blas();
    Camera icam;
    icam.look_at({0, 22, 65}, {0, 2, -20}, {0, 1, 0}, 45.0f, 1280.0f / 720.0f);
    RenderSettings irs;
    irs.width = 1280; irs.height = 720; irs.samples = 1; irs.max_bounces = 2;
    irs.engine = RenderEngine::Raster;
    irs.upscale_2x = false;
    RenderStats istats{};
    auto iimg = render_scene_rgb(iscene, icam, irs, nullptr, &istats);
    double ms_inst10k = now_ms() - t0;
    (void)iimg;

    std::cout << std::fixed << std::setprecision(3)
              << "{\n"
              << "  \"success\": true,\n"
              << "  \"version\": \"" << AXM_BLENDER_VERSION << "\",\n"
              << "  \"engine_version\": \"" << AXM_BLENDER_VERSION << "\",\n"
              << "  \"binary_bytes\": " << bin_bytes << ",\n"
              << "  \"compute_backend\": \"" << json_escape(gpu.info.backend_name) << "\",\n"
              << "  \"compute_device\": \"" << json_escape(gpu.info.device_name) << "\",\n"
              << "  \"gpu_available\": " << (gpu.info.gpu_available ? "true" : "false") << ",\n"
              << "  \"vulkan_software_skipped\": " << (gpu.info.vulkan_software_skipped ? "true" : "false") << ",\n"
              << "  \"threads\": " << gpu.info.threads << ",\n"
              << "  \"peak_rss_mb\": " << (get_peak_rss_kb() / 1024.0) << ",\n"
              << "  \"spheres_1000_ms\": " << ms_spheres << ",\n"
              << "  \"spheres_total_tris\": " << total_tris << ",\n"
              << "  \"cad_pipe_ms\": " << ms_cad << ",\n"
              << "  \"cad_v3_ops_ms\": " << ms_cad_v3 << ",\n"
              << "  \"text_3d_ms\": " << ms_text3d << ",\n"
              << "  \"text_watertight\": " << (text_wt ? "true" : "false") << ",\n"
              << "  \"sdf_smooth_union_ms\": " << ms_sdf << ",\n"
              << "  \"fracture_6shards_ms\": " << ms_fracture << ",\n"
              << "  \"fracture_all_watertight\": " << (fracture_wt ? "true" : "false") << ",\n"
              << "  \"cad_v3_all_watertight\": " << (v3_all_wt ? "true" : "false") << ",\n"
              << "  \"physics_60f_ms\": " << ms_physics << ",\n"
              << "  \"physics_impacts_detected\": " << pscene.impact_events.size() << ",\n"
              << "  \"cad_vert_count\": " << topo.vert_count << ",\n"
              << "  \"cad_tri_count\": " << topo.tri_count << ",\n"
              << "  \"cad_is_watertight\": " << (topo.is_watertight ? "true" : "false") << ",\n"
              << "  \"cad_is_manifold\": " << (topo.is_manifold ? "true" : "false") << ",\n"
              << "  \"topology_check_ms\": " << ms_topo << ",\n"
              << "  \"bvh_build_ms\": " << ms_bvh_build << ",\n"
              << "  \"bvh_nodes\": " << bvh.nodes.size() << ",\n"
              << "  \"rays_tested\": " << N_RAYS << ",\n"
              << "  \"ray_hits\": " << hits << ",\n"
              << "  \"bvh_trace_ms\": " << ms_rays << ",\n"
              << "  \"bvh_mrays_per_sec\": " << mrays_per_sec << ",\n"
              << "  \"pathtrace_640x480_8spp_ms\": " << ms_pathtrace << ",\n"
              << "  \"raster_1080p_ms\": " << ms_raster_1080p << ",\n"
              << "  \"hybrid_1080p_ms\": " << ms_hybrid_1080p << ",\n"
              << "  \"instancing_10k_ms\": " << ms_inst10k << ",\n"
              << "  \"instancing_10k_visible\": " << istats.visible_draw_items << ",\n"
              << "  \"instancing_10k_culled\": " << istats.culled_draw_items << ",\n"
              << "  \"rendered_bytes\": " << img.size() << ",\n"
              << "  \"total_elapsed_ms\": " << (now_ms() - t_start) << "\n"
              << "}\n";
    return 0;
}

static int run_scene_mode(Scene& sc, double load_ms,
                          bool do_collisions, bool do_physics, float eval_time,
                          const std::string& out_glb,
                          const std::string& out_stl,
                          const std::string& out_obj,
                          const std::string& out_kineta,
                          const std::string& out_preview,
                          const std::string& out_render,
                          const std::string& out_video,
                          const std::string& events_json,
                          const std::string& audio_path,
                          int width, int height, bool custom_size,
                          int samples, int bounces, int frames, int fps,
                          bool custom_fps, bool custom_frames,
                          const RenderSettings& cfg_tmpl, bool movie_preset,
                          bool sky_set, bool sun_dir_set, bool auto_sfx,
                          float aperture_ovr, float focus_ovr, float shutter_ovr,
                          const ComputeDeviceInfo& dev_info,
                          double t_total,
                          const std::string& pass_mode,
                          bool inspect_scene_flag,
                          const std::string& raycast_coord,
                          const std::string& look_at_target,
                          const std::string& orbit_angles_csv,
                          bool no_grid,
                          const std::string& aov_csv) {
    if (no_grid) sc.show_grid = false;
    if (eval_time > 0.0f) sc.evaluate_at_time(eval_time);

    RenderPass active_pass = parse_pass_mode(pass_mode);
    int rw = custom_size ? width : (movie_preset ? 1920 : 1280);
    int rh = custom_size ? height : (movie_preset ? 1080 : 720);
    float aspect = static_cast<float>(rw) / static_cast<float>(std::max(1, rh));
    Camera cam = make_scene_camera(sc, eval_time, aspect, aperture_ovr, focus_ovr);

    if (inspect_scene_flag) {
        std::cout << inspect_scene_spatial_json(sc, cam, rw, rh) << "\n";
        return 0;
    }

    if (!raycast_coord.empty()) {
        float nx = 0.5f, ny = 0.5f;
        std::stringstream ss(raycast_coord);
        std::string tok;
        if (std::getline(ss, tok, ',')) nx = std::stof(tok);
        if (std::getline(ss, tok, ',')) ny = std::stof(tok);
        std::cout << raycast_screen_json(sc, cam, rw, rh, nx, ny) << "\n";
        return 0;
    }

    if (!look_at_target.empty()) {
        double t_r = now_ms();
        Vec3 target_pos = sc.scene_bounds.center();
        Vec3 target_ext = sc.scene_bounds.extent();
        bool found = false;
        std::string resolved_name = look_at_target;
        for (const auto& obj : sc.objects) {
            if (obj.name == look_at_target) {
                target_pos = obj.world_bounds.center();
                target_ext = obj.world_bounds.extent();
                found = true;
                break;
            }
        }
        if (!found && !sc.objects.empty()) {
            target_pos = sc.objects[0].world_bounds.center();
            target_ext = sc.objects[0].world_bounds.extent();
            resolved_name = sc.objects[0].name;
        }
        float diag = std::max(4.0f, length(target_ext));
        float dist = diag * 2.15f;

        // Build 2x2 annotated contact sheet (Front, Side, Top, Perspective) WITHOUT mutating sc.camera
        int tw = std::max(160, rw / 2);
        int th = std::max(120, rh / 2);
        float taspect = static_cast<float>(tw) / static_cast<float>(th);
        struct ViewSpec { std::string label; Vec3 eye; Vec3 up; };
        ViewSpec views[4] = {
            {"FRONT",       target_pos + Vec3(0.0f, diag * 0.18f, dist),              {0, 1, 0}},
            {"SIDE",        target_pos + Vec3(dist, diag * 0.18f, 0.0f),              {0, 1, 0}},
            {"TOP",         target_pos + Vec3(0.0f, dist * 1.18f, diag * 0.08f),      {0, 0, -1}},
            {"PERSPECTIVE", target_pos + Vec3(dist * 0.72f, dist * 0.56f, dist * 0.72f), {0, 1, 0}}
        };
        if (!orbit_angles_csv.empty()) {
            std::stringstream oss(orbit_angles_csv);
            std::string tok;
            int idx = 0;
            while (std::getline(oss, tok, ',') && idx < 4) {
                float deg = std::stof(tok);
                float rad = deg * (static_cast<float>(PI) / 180.0f);
                views[idx].label = "ORBIT " + std::to_string(static_cast<int>(deg)) + "DEG";
                views[idx].eye = target_pos + Vec3(std::sin(rad) * dist, diag * 0.42f, std::cos(rad) * dist);
                views[idx].up = {0, 1, 0};
                idx++;
            }
        }

        RenderSettings lrs = cfg_tmpl;
        lrs.width = tw; lrs.height = th;
        lrs.samples = std::max(1, samples); lrs.max_bounces = bounces;
        lrs.engine = RenderEngine::Raster;
        lrs.pass = (active_pass == RenderPass::Annotated || active_pass == RenderPass::Beauty) ? RenderPass::Beauty : active_pass;
        lrs.upscale_2x = false;

        int full_w = tw * 2, full_h = th * 2;
        std::vector<uint8_t> canvas(static_cast<size_t>(full_w) * full_h * 3, 18);
        for (int vi = 0; vi < 4; ++vi) {
            Camera lcam;
            lcam.look_at(views[vi].eye, target_pos, views[vi].up, 38.0f, taspect);
            auto tile = render_scene_rgb(sc, lcam, lrs);
            if (active_pass == RenderPass::Beauty || active_pass == RenderPass::Annotated) {
                render_annotated_overlay(tile, tw, th, sc, lcam, found ? resolved_name : "");
            }
            int ox = (vi % 2) * tw, oy = (vi / 2) * th;
            for (int y = 0; y < th; ++y) {
                std::memcpy(&canvas[(static_cast<size_t>(oy + y) * full_w + ox) * 3],
                            &tile[static_cast<size_t>(y) * tw * 3],
                            static_cast<size_t>(tw) * 3);
            }
            draw_rect_blend(canvas, full_w, full_h, ox + 8, oy + 8, static_cast<int>(views[vi].label.size()) * 6 + 14, 18, 12, 16, 24, 0.82f);
            draw_text_rgb(canvas, full_w, full_h, ox + 14, oy + 13, views[vi].label.c_str(), 1, 0, 235, 255);
        }

        if (!out_render.empty()) {
            if (!write_png(out_render, full_w, full_h, 3, canvas.data()))
                throw std::runtime_error("Failed to write look-at contact sheet: " + out_render);
            verify_written_file(out_render, "Look-at contact sheet");
        }
        std::cout << std::fixed << std::setprecision(4)
                  << "{\"success\":true,\"version\":\"" << AXM_BLENDER_VERSION << "\",\"look_at\":\"" << json_escape(resolved_name)
                  << "\",\"found\":" << (found ? "true" : "false")
                  << ",\"target_pos\":[" << target_pos.x << "," << target_pos.y << "," << target_pos.z << "]"
                  << ",\"width\":" << full_w << ",\"height\":" << full_h
                  << ",\"render_ms\":" << (now_ms() - t_r);
        if (!out_render.empty()) {
            std::cout << ",\"path\":\"" << json_escape(out_render) << "\",\"bytes\":" << file_size(out_render);
        }
        std::cout << "}\n";
        return 0;
    }

    if (custom_fps && fps > 0) sc.fps = fps;
    if (sky_set) sc.sky_mode = cfg_tmpl.sky_mode;
    if (sun_dir_set) sc.sun_dir = normalize(cfg_tmpl.sun_dir);

    double phys_ms = 0.0;
    if (do_physics || sc.has_simulation_work()) {
        double tp = now_ms();
        if (do_physics) sc.physics.enabled = true;
        int sim_frames = custom_frames ? std::max(2, frames) : 0;
        simulate_scene_physics_and_vfx(sc, sim_frames);
        phys_ms = now_ms() - tp;
    }

    if (eval_time > 0.0f) sc.evaluate_at_time(eval_time);

    if (cfg_tmpl.auto_frame) {
        int fw = custom_size ? width : (movie_preset ? 1920 : 1280);
        int fh = custom_size ? height : (movie_preset ? 1080 : 720);
        sc.auto_frame_camera(static_cast<float>(fw) / static_cast<float>(std::max(1, fh)), cfg_tmpl.cinema_bars);
    }

    int total_verts = 0, total_tris = 0;
    bool all_manifold = true, all_watertight = true;
    std::ostringstream objs_js;
    objs_js << "[";
    for (size_t i = 0; i < sc.objects.size(); ++i) {
        const auto& o = sc.objects[i];
        total_verts += o.topo.vert_count;
        total_tris += o.topo.tri_count;
        all_manifold = all_manifold && o.topo.is_manifold;
        all_watertight = all_watertight && o.topo.is_watertight;
        if (i) objs_js << ",";
        objs_js << "{\"name\":\"" << json_escape(o.name) << "\""
                << ",\"parent\":\"" << json_escape(o.parent) << "\""
                << ",\"vert_count\":" << o.topo.vert_count
                << ",\"tri_count\":" << o.topo.tri_count
                << ",\"open_edges\":" << o.topo.open_edges
                << ",\"non_manifold_edges\":" << o.topo.non_manifold_edges
                << ",\"is_manifold\":" << (o.topo.is_manifold ? "true" : "false")
                << ",\"is_watertight\":" << (o.topo.is_watertight ? "true" : "false")
                << ",\"texture\":\"" << json_escape(o.mesh.mat.texture) << "\""
                << ",\"pos\":[" << o.cur_pos.x << "," << o.cur_pos.y << "," << o.cur_pos.z << "]"
                << ",\"rot\":[" << o.cur_rot.x << "," << o.cur_rot.y << "," << o.cur_rot.z << "]"
                << "}";
    }
    objs_js << "]";

    std::ostringstream out;
    out << std::fixed << std::setprecision(4);
    out << "{\n"
        << "  \"success\": true,\n"
        << "  \"version\": \"" << AXM_BLENDER_VERSION << "\",\n"
        << "  \"engine_version\": \"" << AXM_BLENDER_VERSION << "\",\n"
        << "  \"mode\": \"scene\",\n"
        << "  \"scene_name\": \"" << json_escape(sc.name) << "\",\n"
        << "  \"engine\": \"" << engine_name(cfg_tmpl.engine) << "\",\n"
        << "  \"pass\": \"" << pass_mode_name(active_pass) << "\",\n"
        << "  \"sky\": \"" << sky_mode_name(sc.sky_mode) << "\",\n"
        << "  \"upscale_2x\": " << (cfg_tmpl.upscale_2x ? "true" : "false") << ",\n"
        << "  \"frame_gen\": " << cfg_tmpl.frame_gen << ",\n"
        << "  \"auto_frame\": " << (cfg_tmpl.auto_frame ? "true" : "false") << ",\n"
        << "  \"cinema_bars\": " << (cfg_tmpl.cinema_bars ? "true" : "false") << ",\n"
        << "  \"backend\": \"" << json_escape(dev_info.backend_name) << "\",\n"
        << "  \"device\": \"" << json_escape(dev_info.device_name) << "\",\n"
        << "  \"gpu_available\": " << (dev_info.gpu_available ? "true" : "false") << ",\n"
        << "  \"vulkan_software_skipped\": " << (dev_info.vulkan_software_skipped ? "true" : "false") << ",\n"
        << "  \"object_count\": " << sc.objects.size() << ",\n"
        << "  \"instance_count\": " << sc.instances.size() << ",\n"
        << "  \"total_vert_count\": " << total_verts << ",\n"
        << "  \"total_tri_count\": " << total_tris << ",\n"
        << "  \"all_manifold\": " << (all_manifold ? "true" : "false") << ",\n"
        << "  \"all_watertight\": " << (all_watertight ? "true" : "false") << ",\n"
        << "  \"light_count\": " << sc.lights.size() << ",\n"
        << "  \"fluid_enabled\": " << (sc.fluid.enabled ? "true" : "false") << ",\n"
        << "  \"build_ms\": " << load_ms << ",\n"
        << "  \"physics_sim_ms\": " << phys_ms << ",\n"
        << "  \"physics_impact_count\": " << sc.impact_events.size() << ",\n"
        << "  \"objects\": " << objs_js.str();

    if (!sc.impact_events.empty() || do_physics) {
        out << ",\n  \"physics_impacts\": [";
        size_t lim = std::min<size_t>(sc.impact_events.size(), 64);
        for (size_t i = 0; i < lim; ++i) {
            const auto& ev = sc.impact_events[i];
            if (i) out << ",";
            out << "{\"frame\":" << ev.frame
                << ",\"time_sec\":" << ev.time_sec
                << ",\"body_a\":\"" << json_escape(ev.body_a) << "\""
                << ",\"body_b\":\"" << json_escape(ev.body_b) << "\""
                << ",\"impact_speed\":" << ev.impact_speed
                << ",\"shatter\":" << (ev.triggered_shatter ? "true" : "false") << "}";
        }
        out << "]";
    }

    if (!events_json.empty()) {
        if (!write_physics_events_json(sc, events_json)) {
            throw std::runtime_error("Failed to write events JSON: " + events_json);
        }
        verify_written_file(events_json, "Events JSON export");
        out << ",\n  \"events_json\": {\"path\": \"" << json_escape(events_json) << "\", \"bytes\": " << file_size(events_json) << "}";
    }

    if (do_collisions) {
        int col_frames = std::max(8, frames);
        double t_c = now_ms();
        auto evs = check_scene_collisions(sc, col_frames, true);
        out << ",\n  \"collisions\": {\n"
            << "    \"checked_frames\": " << col_frames << ",\n"
            << "    \"count\": " << evs.size() << ",\n"
            << "    \"check_ms\": " << (now_ms() - t_c) << ",\n"
            << "    \"events\": [";
        size_t lim = std::min<size_t>(evs.size(), 64);
        for (size_t i = 0; i < lim; ++i) {
            if (i) out << ",";
            out << "{\"frame\":" << evs[i].frame
                << ",\"time\":" << evs[i].time_sec
                << ",\"a\":\"" << json_escape(evs[i].obj_a) << "\""
                << ",\"b\":\"" << json_escape(evs[i].obj_b) << "\""
                << ",\"overlap\":[" << evs[i].overlap_size.x << "," << evs[i].overlap_size.y << "," << evs[i].overlap_size.z << "]}";
        }
        out << "]\n  }";
        if (eval_time > 0.0f) sc.evaluate_at_time(eval_time);
    }

    if (!out_glb.empty()) {
        if (!export_scene_glb_binary(sc, out_glb)) throw std::runtime_error("Failed to write scene GLB: " + out_glb);
        verify_written_file(out_glb, "Scene GLB export");
        out << ",\n  \"glb\": {\"path\": \"" << json_escape(out_glb) << "\", \"bytes\": " << file_size(out_glb) << "}";
    }
    if (!out_stl.empty()) {
        if (!export_scene_stl_binary(sc, out_stl)) throw std::runtime_error("Failed to write scene STL: " + out_stl);
        verify_written_file(out_stl, "Scene STL export");
        out << ",\n  \"stl\": {\"path\": \"" << json_escape(out_stl) << "\", \"bytes\": " << file_size(out_stl) << "}";
    }
    if (!out_obj.empty()) {
        if (!export_scene_obj_with_mtl(sc, out_obj)) throw std::runtime_error("Failed to write scene OBJ: " + out_obj);
        verify_written_file(out_obj, "Scene OBJ export");
        out << ",\n  \"obj\": {\"path\": \"" << json_escape(out_obj) << "\", \"bytes\": " << file_size(out_obj) << "}";
    }
    if (!out_kineta.empty()) {
        if (!export_scene_kineta_json(sc, out_kineta)) throw std::runtime_error("Failed to write scene KINETA JSON: " + out_kineta);
        verify_written_file(out_kineta, "Scene KINETA export");
        out << ",\n  \"kineta\": {\"path\": \"" << json_escape(out_kineta) << "\", \"bytes\": " << file_size(out_kineta) << "}";
    }
    if (!out_preview.empty()) {
        double t_r = now_ms();
        if (!render_scene_preview_grid(sc, out_preview, width, height, samples, bounces))
            throw std::runtime_error("Failed to render scene preview grid: " + out_preview);
        verify_written_file(out_preview, "Scene preview grid");
        out << ",\n  \"preview_grid\": {\"path\": \"" << json_escape(out_preview) << "\", \"width\": " << (width * 2)
            << ", \"height\": " << (height * 2) << ", \"bytes\": " << file_size(out_preview)
            << ", \"render_ms\": " << (now_ms() - t_r) << "}";
    }
    if (!out_render.empty()) {
        double t_r = now_ms();
        RenderSettings rs = cfg_tmpl;
        rs.width = rw;
        rs.height = rh;
        rs.samples = samples;
        rs.max_bounces = bounces;
        rs.pass = active_pass;
        if (active_pass == RenderPass::Annotated || active_pass == RenderPass::ObjectID ||
            active_pass == RenderPass::Depth || active_pass == RenderPass::Normal ||
            active_pass == RenderPass::Wireframe) {
            if (rs.engine == RenderEngine::PathTrace) rs.engine = RenderEngine::Raster;
        }
        RenderStats rstats{};
        auto rgb = render_scene_cinema_rgb(sc, eval_time, rs, aperture_ovr, focus_ovr, shutter_ovr, nullptr, &rstats);
        if (active_pass == RenderPass::Annotated) {
            Camera acam = make_scene_camera(sc, eval_time, static_cast<float>(rw) / static_cast<float>(std::max(1, rh)), aperture_ovr, focus_ovr);
            render_annotated_overlay(rgb, rw, rh, sc, acam);
        }
        if (!write_png(out_render, rw, rh, 3, rgb.data()))
            throw std::runtime_error("Failed to write scene render PNG: " + out_render);
        verify_written_file(out_render, "Scene render PNG");
        out << ",\n  \"render\": {\"path\": \"" << json_escape(out_render) << "\", \"width\": " << rw
            << ", \"height\": " << rh << ", \"bytes\": " << file_size(out_render)
            << ", \"pass\": \"" << pass_mode_name(active_pass) << "\""
            << ", \"show_grid\": " << (sc.show_grid ? "true" : "false")
            << ", \"samples\": " << samples << ", \"denoised\": " << (rs.denoise ? "true" : "false")
            << ", \"visible_draw_items\": " << rstats.visible_draw_items
            << ", \"culled_draw_items\": " << rstats.culled_draw_items
            << ", \"render_ms\": " << (now_ms() - t_r) << "}";
        if (active_pass == RenderPass::ObjectID) {
            out << ",\n  \"legend\": " << object_id_legend_json(sc);
        }
    }
    if (!aov_csv.empty()) {
        RenderSettings ars = cfg_tmpl;
        ars.width = rw;
        ars.height = rh;
        std::string prefix = "outputs/aov";
        if (!out_render.empty()) {
            size_t dot = out_render.find_last_of('.');
            prefix = (dot != std::string::npos) ? out_render.substr(0, dot) : out_render;
        }
        auto aov_files = export_scene_aovs(sc, eval_time, ars, aov_csv, prefix);
        out << ",\n  \"aovs\": [";
        for (size_t ai = 0; ai < aov_files.size(); ++ai) {
            if (ai) out << ", ";
            out << "\"" << json_escape(aov_files[ai]) << "\"";
        }
        out << "]";
    }
    if (!out_video.empty()) {
        double t_r = now_ms();
        int vw = custom_size ? width : (movie_preset ? 1920 : 640);
        int vh = custom_size ? height : (movie_preset ? 1080 : 360);
        int vfps = custom_fps ? fps : (movie_preset ? 60 : (sc.fps > 0 ? sc.fps : 24));
        RenderSettings vrs = cfg_tmpl;
        vrs.width = vw;
        vrs.height = vh;
        vrs.samples = samples;
        vrs.max_bounces = bounces;

        std::string effective_audio = audio_path;
        std::string tmp_sfx_wav;
        bool synthesized_sfx = false;
        if (auto_sfx && effective_audio.empty()) {
            tmp_sfx_wav = "/tmp/axm_auto_sfx_" + std::to_string(static_cast<long>(getpid())) + ".wav";
            float video_dur = static_cast<float>(std::max(1, frames)) / static_cast<float>(std::max(1, vfps));
            if (synthesise_physics_sfx_wav(sc, tmp_sfx_wav, std::max(0.25f, video_dur)) && file_size(tmp_sfx_wav) > 44) {
                effective_audio = tmp_sfx_wav;
                synthesized_sfx = true;
            }
        }

        bool vid_ok = render_scene_video_mp4(sc, out_video, vw, vh, frames, vfps, samples, bounces,
                                             effective_audio, aperture_ovr, focus_ovr, shutter_ovr, &vrs);
        if (!tmp_sfx_wav.empty()) std::remove(tmp_sfx_wav.c_str());
        if (!vid_ok) {
            throw std::runtime_error("Failed to render animated scene MP4: " + out_video);
        }
        verify_written_file(out_video, "Scene MP4 video");
        out << ",\n  \"video\": {\"path\": \"" << json_escape(out_video) << "\", \"width\": " << vw
            << ", \"height\": " << vh << ", \"frames\": " << frames << ", \"fps\": " << vfps
            << ", \"frame_gen\": " << vrs.frame_gen
            << ", \"audio_muxed\": " << (!effective_audio.empty() ? "true" : "false")
            << ", \"auto_sfx\": " << (synthesized_sfx ? "true" : "false")
            << ", \"bytes\": " << file_size(out_video) << ", \"render_ms\": " << (now_ms() - t_r) << "}";
    }

    out << ",\n  \"elapsed_ms\": " << (now_ms() - t_total)
        << ",\n  \"peak_rss_mb\": " << (get_peak_rss_kb() / 1024.0)
        << "\n}\n";
    std::cout << out.str();
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 2) {
        print_usage();
        return 1;
    }

    double t_total = now_ms();
    std::string scene_path, axm_script_path, pipe_src, build_prim;
    float build_size = 20.0f;
    float eval_time = 0.0f;
    int build_segs = 32;
    bool do_ground = false;
    bool do_topology = false;
    bool do_collisions = false;
    bool do_physics = false;
    bool do_denoise = true;
    bool wireframe = false;
    bool do_benchmark = false;

    RenderEngine engine = RenderEngine::PathTrace;
    bool engine_specified = false;
    bool upscale_2x = false;
    bool cinema_bars = false;
    bool fxaa = true;
    float bloom_strength = 0.25f;
    float chromatic_aberration = 0.0f;
    float temperature = 0.0f;
    float saturation = 1.04f;
    float contrast = 1.0f;
    SkyMode sky_mode = SkyMode::Studio;
    bool sky_set = false;
    Vec3 sun_dir{0.55f, 0.45f, 0.42f};
    bool sun_dir_set = false;
    int frame_gen = 1;
    bool frame_gen_set = false;
    bool auto_frame = false;
    bool auto_sfx = false;

    std::string out_glb, out_stl, out_obj, out_kineta, out_preview, out_render, out_thumb, out_video;
    std::string events_json, audio_path;
    std::string preset = "youtube";
    std::string title = "AXM-BLENDER 3D";
    std::string subtitle = "AGENTIC VISION STUDIO";
    std::string badge = "V9.0.0";

    int width = 320, height = 240, samples = 8, bounces = 4, frames = 48, fps = 24;
    bool custom_size = false, custom_fps = false, custom_frames = false;
    float aperture_ovr = -1.0f, focus_ovr = -1.0f, shutter_ovr = -1.0f;
    std::string pass_mode;
    std::string aov_csv;
    bool inspect_scene_flag = false;
    std::string raycast_coord;
    std::string look_at_target;
    std::string orbit_angles_csv;
    bool no_grid = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto need = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(std::string("Missing value for ") + flag);
            return argv[++i];
        };
        try {
            if (arg == "--scene") scene_path = need("--scene");
            else if (arg == "--axm-script") axm_script_path = need("--axm-script");
            else if (arg == "--pipe") pipe_src = need("--pipe");
            else if (arg == "--build") build_prim = need("--build");
            else if (arg == "--engine") { engine = parse_engine(need("--engine")); engine_specified = true; }
            else if (arg == "--upscale") upscale_2x = true;
            else if (arg == "--frame-gen") { frame_gen = std::clamp(std::stoi(need("--frame-gen")), 1, 3); frame_gen_set = true; }
            else if (arg == "--auto-frame") auto_frame = true;
            else if (arg == "--auto-sfx") auto_sfx = true;
            else if (arg == "--sky") { sky_mode = parse_sky_mode(need("--sky")); sky_set = true; }
            else if (arg == "--sun-dir") { sun_dir = normalize(parse_vec3_csv(need("--sun-dir"), "--sun-dir")); sun_dir_set = true; }
            else if (arg == "--cinema-bars") cinema_bars = true;
            else if (arg == "--bloom") bloom_strength = std::max(0.0f, std::stof(need("--bloom")));
            else if (arg == "--chromatic") chromatic_aberration = std::clamp(std::stof(need("--chromatic")), 0.0f, 3.0f);
            else if (arg == "--temp") temperature = std::clamp(std::stof(need("--temp")), -1.0f, 1.0f);
            else if (arg == "--saturation") saturation = std::clamp(std::stof(need("--saturation")), 0.0f, 2.5f);
            else if (arg == "--contrast") contrast = std::clamp(std::stof(need("--contrast")), 0.4f, 2.0f);
            else if (arg == "--no-fxaa") fxaa = false;
            else if (arg == "--fxaa") fxaa = true;
            else if (arg == "--size") build_size = std::stof(need("--size"));
            else if (arg == "--segs") build_segs = std::stoi(need("--segs"));
            else if (arg == "--time") eval_time = std::stof(need("--time"));
            else if (arg == "--ground") do_ground = true;
            else if (arg == "--topology") do_topology = true;
            else if (arg == "--check-collisions") do_collisions = true;
            else if (arg == "--simulate-physics") do_physics = true;
            else if (arg == "--events-json") events_json = need("--events-json");
            else if (arg == "--audio") audio_path = need("--audio");
            else if (arg == "--aperture") aperture_ovr = std::max(0.0f, std::stof(need("--aperture")));
            else if (arg == "--focus-dist") focus_ovr = std::max(0.1f, std::stof(need("--focus-dist")));
            else if (arg == "--shutter") shutter_ovr = std::max(0.0f, std::stof(need("--shutter")));
            else if (arg == "--no-denoise") do_denoise = false;
            else if (arg == "--denoise") do_denoise = true;
            else if (arg == "--pass") pass_mode = need("--pass");
            else if (arg == "--aov") aov_csv = need("--aov");
            else if (arg == "--inspect-scene") inspect_scene_flag = true;
            else if (arg == "--raycast") raycast_coord = need("--raycast");
            else if (arg == "--look-at") look_at_target = need("--look-at");
            else if (arg == "--orbit-angles") orbit_angles_csv = need("--orbit-angles");
            else if (arg == "--no-grid") no_grid = true;
            else if (arg == "--wireframe") wireframe = true;
            else if (arg == "--benchmark") do_benchmark = true;
            else if (arg == "--export-glb") out_glb = need("--export-glb");
            else if (arg == "--export-stl") out_stl = need("--export-stl");
            else if (arg == "--export-obj") out_obj = need("--export-obj");
            else if (arg == "--export-kineta") out_kineta = need("--export-kineta");
            else if (arg == "--preview-grid") out_preview = need("--preview-grid");
            else if (arg == "--render" || arg == "--out") out_render = need(arg == "--out" ? "--out" : "--render");
            else if (arg == "--thumbnail") out_thumb = need("--thumbnail");
            else if (arg == "--render-video") out_video = need("--render-video");
            else if (arg == "--preset") preset = need("--preset");
            else if (arg == "--title") title = need("--title");
            else if (arg == "--subtitle") subtitle = need("--subtitle");
            else if (arg == "--badge") badge = need("--badge");
            else if (arg == "--width") { width = std::stoi(need("--width")); custom_size = true; }
            else if (arg == "--height") { height = std::stoi(need("--height")); custom_size = true; }
            else if (arg == "--samples" || arg == "--spp") samples = std::stoi(need("--samples"));
            else if (arg == "--bounces") bounces = std::stoi(need("--bounces"));
            else if (arg == "--frames") { frames = std::stoi(need("--frames")); custom_frames = true; }
            else if (arg == "--fps") { fps = std::stoi(need("--fps")); custom_fps = true; }
            else if (arg == "--version" || arg == "-V") {
                std::cout << "AXM-BLENDER v" << AXM_BLENDER_VERSION << "\n";
                return 0;
            }
            else if (arg == "--help" || arg == "-h") { print_usage(); return 0; }
            else throw std::runtime_error("Unknown argument: " + arg);
        } catch (const std::exception& e) {
            std::cout << "{\"success\":false,\"error\":\"" << json_escape(e.what()) << "\"}\n";
            return 1;
        }
    }

    if (do_benchmark) return run_benchmark(argv[0]);

    bool movie_preset = (preset == "movie");
    if (movie_preset && !engine_specified) engine = RenderEngine::Hybrid;
    if (movie_preset && !frame_gen_set) frame_gen = 2;

    RenderSettings cfg_tmpl;
    cfg_tmpl.wireframe = wireframe;
    cfg_tmpl.pass = pass_mode.empty() ? RenderPass::Beauty : parse_pass_mode(pass_mode);
    cfg_tmpl.denoise = do_denoise;
    cfg_tmpl.exposure = 1.0f;
    cfg_tmpl.engine = engine;
    cfg_tmpl.upscale_2x = upscale_2x;
    cfg_tmpl.bloom_strength = bloom_strength;
    cfg_tmpl.fxaa = fxaa;
    cfg_tmpl.cinema_bars = cinema_bars;
    cfg_tmpl.sky_mode = sky_mode;
    cfg_tmpl.sun_dir = sun_dir;
    cfg_tmpl.chromatic_aberration = chromatic_aberration;
    cfg_tmpl.temperature = temperature;
    cfg_tmpl.saturation = saturation;
    cfg_tmpl.contrast = contrast;
    cfg_tmpl.shutter_angle = (shutter_ovr > 0.0f) ? 0.5f : 0.0f;
    cfg_tmpl.frame_gen = frame_gen;
    cfg_tmpl.auto_frame = auto_frame;

    ComputeBackend gpu;

    try {
        bool used_script = false;
        bool used_external_axmc = false;
        if (!axm_script_path.empty()) {
            AxmScriptResult sres = execute_axm_script(axm_script_path);
            used_script = true;
            used_external_axmc = sres.used_external_axmc;
            if (sres.mode == "scene") {
                double t_load = now_ms();
                Scene sc = load_scene_from_json_str(sres.payload, false);
                return run_scene_mode(sc, now_ms() - t_load, do_collisions, do_physics, eval_time,
                                      out_glb, out_stl, out_obj, out_kineta, out_preview, out_render, out_video,
                                      events_json, audio_path, width, height, custom_size, samples, bounces,
                                      frames, fps, custom_fps, custom_frames, cfg_tmpl, movie_preset,
                                      sky_set, sun_dir_set, auto_sfx,
                                      aperture_ovr, focus_ovr, shutter_ovr, gpu.info, t_total,
                                      pass_mode, inspect_scene_flag, raycast_coord, look_at_target, orbit_angles_csv, no_grid, aov_csv);
            }
            pipe_src = sres.payload;
        }

        if (!scene_path.empty()) {
            double t_load = now_ms();
            Scene sc = load_scene_from_file(scene_path, false);
            return run_scene_mode(sc, now_ms() - t_load, do_collisions, do_physics, eval_time,
                                  out_glb, out_stl, out_obj, out_kineta, out_preview, out_render, out_video,
                                  events_json, audio_path, width, height, custom_size, samples, bounces,
                                  frames, fps, custom_fps, custom_frames, cfg_tmpl, movie_preset,
                                  sky_set, sun_dir_set, auto_sfx,
                                  aperture_ovr, focus_ovr, shutter_ovr, gpu.info, t_total,
                                  pass_mode, inspect_scene_flag, raycast_coord, look_at_target, orbit_angles_csv, no_grid, aov_csv);
        }

        Mesh m;
        double t_build = now_ms();
        if (!pipe_src.empty()) {
            m = eval_pipe_dsl(pipe_src);
        } else if (!build_prim.empty()) {
            if (build_prim == "box" || build_prim == "cube") m = make_box(build_size, build_size, build_size);
            else if (build_prim == "sphere") m = make_sphere(build_size * 0.5f, build_segs, std::max(8, build_segs / 2));
            else if (build_prim == "cylinder") m = make_cylinder(build_size * 0.4f, build_size, build_segs);
            else if (build_prim == "cone") m = make_cone(build_size * 0.45f, 0.0f, build_size, build_segs);
            else if (build_prim == "torus") m = make_torus(build_size * 0.42f, build_size * 0.16f, build_segs, std::max(10, build_segs / 2));
            else throw std::runtime_error("Unknown primitive: " + build_prim);
            pipe_src = build_prim;
        } else {
            throw std::runtime_error("Provide --scene <file>, --axm-script <file.axm>, --pipe \"<dsl>\", --build <primitive>, or --benchmark");
        }
        if (do_ground) m.ground();
        double build_ms = now_ms() - t_build;

        double t_topo = now_ms();
        TopologyReport topo = check_topology(m);
        double topo_ms = now_ms() - t_topo;

        std::ostringstream out;
        out << std::fixed << std::setprecision(4);
        out << "{\n"
            << "  \"success\": true,\n"
            << "  \"version\": \"" << AXM_BLENDER_VERSION << "\",\n"
            << "  \"engine_version\": \"" << AXM_BLENDER_VERSION << "\",\n"
            << "  \"engine\": \"" << engine_name(engine) << "\",\n"
            << "  \"backend\": \"" << json_escape(gpu.info.backend_name) << "\",\n"
            << "  \"vulkan_software_skipped\": " << (gpu.info.vulkan_software_skipped ? "true" : "false") << ",\n"
            << "  \"script_executed\": " << (used_script ? "true" : "false") << ",\n"
            << "  \"external_axmc_used\": " << (used_external_axmc ? "true" : "false") << ",\n"
            << "  \"vert_count\": " << topo.vert_count << ",\n"
            << "  \"edge_count\": " << topo.edge_count << ",\n"
            << "  \"tri_count\": " << topo.tri_count << ",\n"
            << "  \"build_ms\": " << build_ms << ",\n"
            << "  \"bounds\": {\n"
            << "    \"min\": [" << m.bounds.bmin.x << ", " << m.bounds.bmin.y << ", " << m.bounds.bmin.z << "],\n"
            << "    \"max\": [" << m.bounds.bmax.x << ", " << m.bounds.bmax.y << ", " << m.bounds.bmax.z << "]\n"
            << "  }";

        if (do_topology || true) {
            out << ",\n  \"topology\": {\n"
                << "    \"is_manifold\": " << (topo.is_manifold ? "true" : "false") << ",\n"
                << "    \"is_watertight\": " << (topo.is_watertight ? "true" : "false") << ",\n"
                << "    \"open_edges\": " << topo.open_edges << ",\n"
                << "    \"non_manifold_edges\": " << topo.non_manifold_edges << ",\n"
                << "    \"repeated_half_edges\": " << topo.repeated_half_edges << ",\n"
                << "    \"degenerate_count\": " << topo.degenerate_count << ",\n"
                << "    \"nan_count\": " << topo.nan_count << ",\n"
                << "    \"euler_characteristic\": " << topo.euler_characteristic << ",\n"
                << "    \"outward_normals_ok\": " << (topo.outward_normals_ok ? "true" : "false") << ",\n"
                << "    \"signed_volume\": " << topo.signed_volume << ",\n"
                << "    \"check_ms\": " << topo_ms << "\n"
                << "  }";
        }

        if (!out_glb.empty()) {
            if (!export_glb_binary(m, out_glb)) throw std::runtime_error("Failed to write GLB: " + out_glb);
            verify_written_file(out_glb, "GLB export");
            out << ",\n  \"glb\": {\"path\": \"" << json_escape(out_glb) << "\", \"bytes\": " << file_size(out_glb) << "}";
        }
        if (!out_stl.empty()) {
            if (!export_stl_binary(m, out_stl)) throw std::runtime_error("Failed to write STL: " + out_stl);
            verify_written_file(out_stl, "STL export");
            out << ",\n  \"stl\": {\"path\": \"" << json_escape(out_stl) << "\", \"bytes\": " << file_size(out_stl) << "}";
        }
        if (!out_obj.empty()) {
            if (!export_obj_with_mtl(m, out_obj)) throw std::runtime_error("Failed to write OBJ: " + out_obj);
            verify_written_file(out_obj, "OBJ export");
            out << ",\n  \"obj\": {\"path\": \"" << json_escape(out_obj) << "\", \"bytes\": " << file_size(out_obj) << "}";
        }
        if (!out_kineta.empty()) {
            if (!export_kineta_json(m, out_kineta, topo, pipe_src)) throw std::runtime_error("Failed to write KINETA JSON: " + out_kineta);
            verify_written_file(out_kineta, "KINETA export");
            out << ",\n  \"kineta\": {\"path\": \"" << json_escape(out_kineta) << "\", \"bytes\": " << file_size(out_kineta) << "}";
        }
        if (!out_preview.empty()) {
            double t_r = now_ms();
            if (!render_preview_grid(m, out_preview, width, height, samples, bounces, wireframe))
                throw std::runtime_error("Failed to render preview grid: " + out_preview);
            verify_written_file(out_preview, "Preview grid PNG");
            out << ",\n  \"preview_grid\": {\"path\": \"" << json_escape(out_preview) << "\", \"width\": " << (width * 2)
                << ", \"height\": " << (height * 2) << ", \"bytes\": " << file_size(out_preview)
                << ", \"render_ms\": " << (now_ms() - t_r) << "}";
        }
        if (!out_render.empty()) {
            double t_r = now_ms();
            int rw = custom_size ? width : (movie_preset ? 1920 : 640);
            int rh = custom_size ? height : (movie_preset ? 1080 : 480);
            BVH bvh; bvh.build(m);
            Vec3 ctr = m.bounds.center();
            float dist = std::max(1.0f, length(m.bounds.extent())) * 1.55f;
            Camera cam;
            float ap = (aperture_ovr >= 0.0f) ? aperture_ovr : 0.0f;
            float fd = (focus_ovr > 0.0f) ? focus_ovr : -1.0f;
            cam.look_at(ctr + Vec3(dist * 0.72f, dist * 0.56f, dist * 0.72f), ctr, {0, 1, 0}, 38.0f,
                        static_cast<float>(rw) / static_cast<float>(rh), ap, fd);
            RenderSettings rs = cfg_tmpl;
            rs.width = rw; rs.height = rh; rs.samples = samples; rs.max_bounces = bounces;
            auto rgb = render_view_rgb(bvh, m.mat, cam, rs);
            if (!write_png(out_render, rw, rh, 3, rgb.data()))
                throw std::runtime_error("Failed to write render PNG: " + out_render);
            verify_written_file(out_render, "Render PNG");
            out << ",\n  \"render\": {\"path\": \"" << json_escape(out_render) << "\", \"width\": " << rw
                << ", \"height\": " << rh << ", \"bytes\": " << file_size(out_render)
                << ", \"render_ms\": " << (now_ms() - t_r) << "}";
        }
        if (!out_thumb.empty()) {
            double t_r = now_ms();
            std::string thumb_preset = (preset == "movie") ? "hd" : preset;
            if (!render_thumbnail_png(m, out_thumb, thumb_preset, title, subtitle, badge, samples))
                throw std::runtime_error("Failed to render thumbnail PNG: " + out_thumb);
            verify_written_file(out_thumb, "Thumbnail PNG");
            int tw = (thumb_preset == "shorts" || thumb_preset == "square") ? 1080 : (thumb_preset == "hd" ? 1920 : 1280);
            int th = thumb_preset == "shorts" ? 1920 : (thumb_preset == "square" ? 1080 : (thumb_preset == "hd" ? 1080 : 720));
            out << ",\n  \"thumbnail\": {\"path\": \"" << json_escape(out_thumb) << "\", \"width\": " << tw
                << ", \"height\": " << th << ", \"bytes\": " << file_size(out_thumb)
                << ", \"render_ms\": " << (now_ms() - t_r) << "}";
        }
        if (!out_video.empty()) {
            double t_r = now_ms();
            int vw = custom_size ? width : (movie_preset ? 1920 : 640);
            int vh = custom_size ? height : (movie_preset ? 1080 : 360);
            int vfps = custom_fps ? fps : (movie_preset ? 60 : 24);
            RenderSettings vrs = cfg_tmpl;
            vrs.width = vw; vrs.height = vh; vrs.samples = samples; vrs.max_bounces = bounces;
            if (!render_video_mp4(m, out_video, vw, vh, frames, vfps, samples, &vrs))
                throw std::runtime_error("Failed to render MP4 video (ffmpeg error): " + out_video);
            verify_written_file(out_video, "MP4 video");
            out << ",\n  \"video\": {\"path\": \"" << json_escape(out_video) << "\", \"width\": " << vw
                << ", \"height\": " << vh << ", \"frames\": " << frames << ", \"fps\": " << vfps
                << ", \"bytes\": " << file_size(out_video) << ", \"render_ms\": " << (now_ms() - t_r) << "}";
        }

        out << ",\n  \"elapsed_ms\": " << (now_ms() - t_total)
            << ",\n  \"peak_rss_mb\": " << (get_peak_rss_kb() / 1024.0)
            << "\n}\n";
        std::cout << out.str();
        return 0;
    } catch (const std::exception& e) {
        std::cout << "{\"success\":false,\"error\":\"" << json_escape(e.what()) << "\"}\n";
        return 1;
    }
}
