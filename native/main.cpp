#include "dsl.hpp"
#include "exporters.hpp"
#include "pathtracer.hpp"
#include "scene_renderer.hpp"

#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
#include <chrono>
#include <cstring>
#include <sys/stat.h>
#include <sys/resource.h>

using namespace axm;

static double now_ms() {
    using clk = std::chrono::steady_clock;
    return std::chrono::duration<double, std::milli>(clk::now().time_since_epoch()).count();
}

static long get_peak_rss_kb() {
    struct rusage ru;
    if (getrusage(RUSAGE_SELF, &ru) == 0) return ru.ru_maxrss;
    return 0;
}

static long file_size(const std::string& p) {
    struct stat st;
    if (stat(p.c_str(), &st) == 0) return static_cast<long>(st.st_size);
    return 0;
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

static void print_usage() {
    std::cerr
        << "AXM-BLENDER v3.0 Native Engine CLI (Multi-Object Scene + CAD + Keyframe Animator)\n"
        << "Usage:\n"
        << "  axm-blender-cli --scene <file.axmscene|json> [options]\n"
        << "  axm-blender-cli --pipe \"<dsl>\" [options]\n"
        << "  axm-blender-cli --build <box|cylinder|sphere|cone|torus> [--size S] [--segs N] [options]\n"
        << "  axm-blender-cli --benchmark\n"
        << "\nOptions:\n"
        << "  --ground                   Shift single mesh so min.y == 0\n"
        << "  --topology                 Compute half-edge/edge-hash manifold & watertight report\n"
        << "  --check-collisions         Check AABB + triangle overlaps across animated scene frames\n"
        << "  --time <sec>               Evaluate scene animation at timestamp <sec>\n"
        << "  --export-glb <path>        Export binary glTF 2.0 (.glb) (multi-object + hierarchy + anim)\n"
        << "  --export-stl <path>        Export binary STL (.stl)\n"
        << "  --export-obj <path>        Export Wavefront OBJ + MTL (.obj)\n"
        << "  --export-kineta <path>     Export KINETA v1.0 scene JSON (.kineta.json)\n"
        << "  --preview-grid <path>      Render 2x2 4-angle studio PNG (Front/Side/Top/Isometric)\n"
        << "  --render <path>            Render single PBR path-traced PNG (A-Trous denoised)\n"
        << "  --thumbnail <path>         Render 2D+3D hybrid thumbnail PNG\n"
        << "  --render-video <path>      Render animated or orbiting H.264 MP4 via ffmpeg\n"
        << "  --preset <youtube|shorts|square|hd>\n"
        << "  --title <text> --subtitle <text> --badge <text>\n"
        << "  --width W --height H --samples S --bounces B --frames N --fps F --wireframe --no-denoise\n";
}

static int run_benchmark() {
    double t_start = now_ms();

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

    // 3. v3.0 CAD ops (extrude + revolve + sweep + subdivide)
    t0 = now_ms();
    Mesh ext_m = eval_pipe_dsl("extrude([[0,0],[12,0],[12,4],[4,4],[4,12],[0,12]], 6)");
    Mesh rev_m = eval_pipe_dsl("revolve([[0,0],[6,0],[5,4],[2.5,8],[4,12],[0,12]], 32, 360)");
    Mesh swp_m = eval_pipe_dsl("sweep(1.2, [[0,0,0],[6,4,0],[12,4,6],[18,0,6]], 16)");
    Mesh sub_m = eval_pipe_dsl("box(10,10,10) |> subdivide(2)");
    double ms_cad_v3 = now_ms() - t0;
    bool v3_all_wt = check_topology(ext_m).is_watertight &&
                     check_topology(rev_m).is_watertight &&
                     check_topology(swp_m).is_watertight &&
                     check_topology(sub_m).is_watertight;

    // 4. Topology validation on CAD mesh
    t0 = now_ms();
    TopologyReport topo = check_topology(cad);
    double ms_topo = now_ms() - t0;

    // 5. SAH BVH Build + 500k Ray Traversal Throughput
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

    // 6. Real CPU Path Trace (640x480, 8 SPP, 4 bounces)
    Camera cam;
    float diag = length(cad.bounds.extent());
    cam.look_at(ctr + Vec3(diag * 1.1f, diag * 0.85f, diag * 1.1f), ctr, {0, 1, 0}, 38.0f, 640.0f / 480.0f);
    RenderSettings rs{640, 480, 8, 4, false, true, 1.0f};
    t0 = now_ms();
    auto img = render_view_rgb(bvh, cad.mat, cam, rs);
    double ms_pathtrace = now_ms() - t0;

    int threads = 1;
    #ifdef _OPENMP
    threads = omp_get_max_threads();
    #endif

    std::cout << std::fixed << std::setprecision(3)
              << "{\n"
              << "  \"success\": true,\n"
              << "  \"version\": \"3.0\",\n"
              << "  \"threads\": " << threads << ",\n"
              << "  \"peak_rss_mb\": " << (get_peak_rss_kb() / 1024.0) << ",\n"
              << "  \"spheres_1000_ms\": " << ms_spheres << ",\n"
              << "  \"spheres_total_tris\": " << total_tris << ",\n"
              << "  \"cad_pipe_ms\": " << ms_cad << ",\n"
              << "  \"cad_v3_ops_ms\": " << ms_cad_v3 << ",\n"
              << "  \"cad_v3_all_watertight\": " << (v3_all_wt ? "true" : "false") << ",\n"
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
              << "  \"rendered_bytes\": " << img.size() << ",\n"
              << "  \"total_elapsed_ms\": " << (now_ms() - t_start) << "\n"
              << "}\n";
    return 0;
}

static int run_scene_mode(const std::string& scene_path,
                          bool do_collisions, float eval_time,
                          const std::string& out_glb,
                          const std::string& out_preview,
                          const std::string& out_render,
                          const std::string& out_video,
                          int width, int height, bool custom_size,
                          int samples, int bounces, int frames, int fps,
                          bool do_denoise, double t_total) {
    double t_load = now_ms();
    Scene sc = load_scene_from_file(scene_path);
    double load_ms = now_ms() - t_load;

    if (eval_time > 0.0f) sc.evaluate_at_time(eval_time);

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
                << "}";
    }
    objs_js << "]";

    std::ostringstream out;
    out << std::fixed << std::setprecision(4);
    out << "{\n"
        << "  \"success\": true,\n"
        << "  \"mode\": \"scene\",\n"
        << "  \"scene_name\": \"" << json_escape(sc.name) << "\",\n"
        << "  \"object_count\": " << sc.objects.size() << ",\n"
        << "  \"total_vert_count\": " << total_verts << ",\n"
        << "  \"total_tri_count\": " << total_tris << ",\n"
        << "  \"all_manifold\": " << (all_manifold ? "true" : "false") << ",\n"
        << "  \"all_watertight\": " << (all_watertight ? "true" : "false") << ",\n"
        << "  \"light_count\": " << sc.lights.size() << ",\n"
        << "  \"build_ms\": " << load_ms << ",\n"
        << "  \"objects\": " << objs_js.str();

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
    }

    if (!out_glb.empty()) {
        if (!export_scene_glb_binary(sc, out_glb)) throw std::runtime_error("Failed to write scene GLB: " + out_glb);
        out << ",\n  \"glb\": {\"path\": \"" << json_escape(out_glb) << "\", \"bytes\": " << file_size(out_glb) << "}";
    }
    if (!out_preview.empty()) {
        double t_r = now_ms();
        if (!render_scene_preview_grid(sc, out_preview, width, height, samples, bounces))
            throw std::runtime_error("Failed to render scene preview grid: " + out_preview);
        out << ",\n  \"preview_grid\": {\"path\": \"" << json_escape(out_preview) << "\", \"width\": " << (width * 2)
            << ", \"height\": " << (height * 2) << ", \"bytes\": " << file_size(out_preview)
            << ", \"render_ms\": " << (now_ms() - t_r) << "}";
    }
    if (!out_render.empty()) {
        double t_r = now_ms();
        int rw = custom_size ? width : 1280;
        int rh = custom_size ? height : 720;
        Camera cam = make_scene_camera(sc, eval_time, static_cast<float>(rw) / static_cast<float>(rh));
        RenderSettings rs{rw, rh, samples, bounces, false, do_denoise, 1.0f};
        auto rgb = render_scene_rgb(sc, cam, rs);
        if (!write_png(out_render, rw, rh, 3, rgb.data()))
            throw std::runtime_error("Failed to write scene render PNG: " + out_render);
        out << ",\n  \"render\": {\"path\": \"" << json_escape(out_render) << "\", \"width\": " << rw
            << ", \"height\": " << rh << ", \"bytes\": " << file_size(out_render)
            << ", \"samples\": " << samples << ", \"denoised\": " << (do_denoise ? "true" : "false")
            << ", \"render_ms\": " << (now_ms() - t_r) << "}";
    }
    if (!out_video.empty()) {
        double t_r = now_ms();
        int vw = custom_size ? width : 640;
        int vh = custom_size ? height : 360;
        int vfps = fps > 0 ? fps : sc.fps;
        if (!render_scene_video_mp4(sc, out_video, vw, vh, frames, vfps, samples, bounces))
            throw std::runtime_error("Failed to render animated scene MP4: " + out_video);
        out << ",\n  \"video\": {\"path\": \"" << json_escape(out_video) << "\", \"width\": " << vw
            << ", \"height\": " << vh << ", \"frames\": " << frames << ", \"fps\": " << vfps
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
    std::string scene_path, pipe_src, build_prim;
    float build_size = 20.0f;
    float eval_time = 0.0f;
    int build_segs = 32;
    bool do_ground = false;
    bool do_topology = false;
    bool do_collisions = false;
    bool do_denoise = true;
    bool wireframe = false;
    bool do_benchmark = false;

    std::string out_glb, out_stl, out_obj, out_kineta, out_preview, out_render, out_thumb, out_video;
    std::string preset = "youtube";
    std::string title = "AXM-BLENDER 3D";
    std::string subtitle = "ZERO-GPU STUDIO ENGINE";
    std::string badge = "V3.0";

    int width = 320, height = 240, samples = 8, bounces = 4, frames = 48, fps = 24;
    bool custom_size = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto need = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(std::string("Missing value for ") + flag);
            return argv[++i];
        };
        try {
            if (arg == "--scene") scene_path = need("--scene");
            else if (arg == "--pipe") pipe_src = need("--pipe");
            else if (arg == "--build") build_prim = need("--build");
            else if (arg == "--size") build_size = std::stof(need("--size"));
            else if (arg == "--segs") build_segs = std::stoi(need("--segs"));
            else if (arg == "--time") eval_time = std::stof(need("--time"));
            else if (arg == "--ground") do_ground = true;
            else if (arg == "--topology") do_topology = true;
            else if (arg == "--check-collisions") do_collisions = true;
            else if (arg == "--no-denoise") do_denoise = false;
            else if (arg == "--denoise") do_denoise = true;
            else if (arg == "--wireframe") wireframe = true;
            else if (arg == "--benchmark") do_benchmark = true;
            else if (arg == "--export-glb") out_glb = need("--export-glb");
            else if (arg == "--export-stl") out_stl = need("--export-stl");
            else if (arg == "--export-obj") out_obj = need("--export-obj");
            else if (arg == "--export-kineta") out_kineta = need("--export-kineta");
            else if (arg == "--preview-grid") out_preview = need("--preview-grid");
            else if (arg == "--render") out_render = need("--render");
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
            else if (arg == "--frames") frames = std::stoi(need("--frames"));
            else if (arg == "--fps") fps = std::stoi(need("--fps"));
            else if (arg == "--help" || arg == "-h") { print_usage(); return 0; }
            else throw std::runtime_error("Unknown argument: " + arg);
        } catch (const std::exception& e) {
            std::cout << "{\"success\":false,\"error\":\"" << json_escape(e.what()) << "\"}\n";
            return 1;
        }
    }

    if (do_benchmark) return run_benchmark();

    try {
        if (!scene_path.empty()) {
            return run_scene_mode(scene_path, do_collisions, eval_time, out_glb, out_preview, out_render,
                                  out_video, width, height, custom_size, samples, bounces, frames, fps, do_denoise, t_total);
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
            throw std::runtime_error("Provide --scene <file>, --pipe \"<dsl>\", --build <primitive>, or --benchmark");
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
            out << ",\n  \"glb\": {\"path\": \"" << json_escape(out_glb) << "\", \"bytes\": " << file_size(out_glb) << "}";
        }
        if (!out_stl.empty()) {
            if (!export_stl_binary(m, out_stl)) throw std::runtime_error("Failed to write STL: " + out_stl);
            out << ",\n  \"stl\": {\"path\": \"" << json_escape(out_stl) << "\", \"bytes\": " << file_size(out_stl) << "}";
        }
        if (!out_obj.empty()) {
            if (!export_obj_with_mtl(m, out_obj)) throw std::runtime_error("Failed to write OBJ: " + out_obj);
            out << ",\n  \"obj\": {\"path\": \"" << json_escape(out_obj) << "\", \"bytes\": " << file_size(out_obj) << "}";
        }
        if (!out_kineta.empty()) {
            if (!export_kineta_json(m, out_kineta, topo, pipe_src)) throw std::runtime_error("Failed to write KINETA JSON: " + out_kineta);
            out << ",\n  \"kineta\": {\"path\": \"" << json_escape(out_kineta) << "\", \"bytes\": " << file_size(out_kineta) << "}";
        }
        if (!out_preview.empty()) {
            double t_r = now_ms();
            if (!render_preview_grid(m, out_preview, width, height, samples, bounces, wireframe))
                throw std::runtime_error("Failed to render preview grid: " + out_preview);
            out << ",\n  \"preview_grid\": {\"path\": \"" << json_escape(out_preview) << "\", \"width\": " << (width * 2)
                << ", \"height\": " << (height * 2) << ", \"bytes\": " << file_size(out_preview)
                << ", \"render_ms\": " << (now_ms() - t_r) << "}";
        }
        if (!out_render.empty()) {
            double t_r = now_ms();
            int rw = custom_size ? width : 640;
            int rh = custom_size ? height : 480;
            BVH bvh; bvh.build(m);
            Vec3 ctr = m.bounds.center();
            float dist = std::max(1.0f, length(m.bounds.extent())) * 1.55f;
            Camera cam;
            cam.look_at(ctr + Vec3(dist * 0.72f, dist * 0.56f, dist * 0.72f), ctr, {0, 1, 0}, 38.0f,
                        static_cast<float>(rw) / static_cast<float>(rh));
            RenderSettings rs{rw, rh, samples, bounces, wireframe, do_denoise, 1.0f};
            auto rgb = render_view_rgb(bvh, m.mat, cam, rs);
            if (!write_png(out_render, rw, rh, 3, rgb.data()))
                throw std::runtime_error("Failed to write render PNG: " + out_render);
            out << ",\n  \"render\": {\"path\": \"" << json_escape(out_render) << "\", \"width\": " << rw
                << ", \"height\": " << rh << ", \"bytes\": " << file_size(out_render)
                << ", \"render_ms\": " << (now_ms() - t_r) << "}";
        }
        if (!out_thumb.empty()) {
            double t_r = now_ms();
            if (!render_thumbnail_png(m, out_thumb, preset, title, subtitle, badge, samples))
                throw std::runtime_error("Failed to render thumbnail PNG: " + out_thumb);
            int tw = (preset == "shorts" || preset == "square") ? 1080 : (preset == "hd" ? 1920 : 1280);
            int th = preset == "shorts" ? 1920 : (preset == "square" ? 1080 : (preset == "hd" ? 1080 : 720));
            out << ",\n  \"thumbnail\": {\"path\": \"" << json_escape(out_thumb) << "\", \"width\": " << tw
                << ", \"height\": " << th << ", \"bytes\": " << file_size(out_thumb)
                << ", \"render_ms\": " << (now_ms() - t_r) << "}";
        }
        if (!out_video.empty()) {
            double t_r = now_ms();
            int vw = custom_size ? width : 640;
            int vh = custom_size ? height : 360;
            if (!render_video_mp4(m, out_video, vw, vh, frames, fps, samples))
                throw std::runtime_error("Failed to render MP4 video (ffmpeg error): " + out_video);
            out << ",\n  \"video\": {\"path\": \"" << json_escape(out_video) << "\", \"width\": " << vw
                << ", \"height\": " << vh << ", \"frames\": " << frames << ", \"fps\": " << fps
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
