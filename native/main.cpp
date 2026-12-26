#include "dsl.hpp"
#include "exporters.hpp"
#include "pathtracer.hpp"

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
        << "AXM-BLENDER Native Engine CLI (Zero-GPU CAD + Studio Path Tracer)\n"
        << "Usage:\n"
        << "  axm-blender-cli --pipe \"<dsl>\" [options]\n"
        << "  axm-blender-cli --build <box|cylinder|sphere|cone|torus> [--size S] [--segs N] [options]\n"
        << "  axm-blender-cli --benchmark\n"
        << "\nOptions:\n"
        << "  --ground                   Shift mesh so min.y == 0\n"
        << "  --topology                 Compute half-edge/edge-hash manifold & watertight report\n"
        << "  --export-glb <path>        Export binary glTF 2.0 (.glb)\n"
        << "  --export-stl <path>        Export binary STL (.stl)\n"
        << "  --export-obj <path>        Export Wavefront OBJ + MTL (.obj)\n"
        << "  --export-kineta <path>     Export KINETA v1.0 scene JSON (.kineta.json)\n"
        << "  --preview-grid <path>      Render 2x2 4-angle studio PNG (Front/Side/Top/Isometric)\n"
        << "  --render <path>            Render single PBR path-traced PNG\n"
        << "  --thumbnail <path>         Render 2D+3D hybrid thumbnail PNG\n"
        << "  --render-video <path>      Render orbiting H.264 MP4 via ffmpeg\n"
        << "  --preset <youtube|shorts|square|hd>\n"
        << "  --title <text> --subtitle <text> --badge <text>\n"
        << "  --width W --height H --samples S --bounces B --frames N --fps F --wireframe\n";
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

    // 3. Topology validation on CAD mesh
    t0 = now_ms();
    TopologyReport topo = check_topology(cad);
    double ms_topo = now_ms() - t0;

    // 4. SAH BVH Build + 500k Ray Traversal Throughput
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

    // 5. Real CPU Path Trace (640x480, 8 SPP, 4 bounces)
    Camera cam;
    float diag = length(cad.bounds.extent());
    cam.look_at(ctr + Vec3(diag * 1.1f, diag * 0.85f, diag * 1.1f), ctr, {0, 1, 0}, 38.0f, 640.0f / 480.0f);
    RenderSettings rs;
    rs.width = 640; rs.height = 480; rs.samples = 8; rs.max_bounces = 4; rs.denoise = true;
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
              << "  \"threads\": " << threads << ",\n"
              << "  \"peak_rss_mb\": " << (get_peak_rss_kb() / 1024.0) << ",\n"
              << "  \"spheres_1000_ms\": " << ms_spheres << ",\n"
              << "  \"spheres_total_tris\": " << total_tris << ",\n"
              << "  \"cad_pipe_ms\": " << ms_cad << ",\n"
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

int main(int argc, char** argv) {
    if (argc < 2) {
        print_usage();
        return 1;
    }

    double t_total = now_ms();
    std::string pipe_src, build_prim;
    float build_size = 20.0f;
    int build_segs = 32;
    bool do_ground = false;
    bool do_topology = false;
    bool wireframe = false;
    bool do_benchmark = false;

    std::string out_glb, out_stl, out_obj, out_kineta, out_preview, out_render, out_thumb, out_video;
    std::string preset = "youtube";
    std::string title = "AXM-BLENDER 3D";
    std::string subtitle = "ZERO-GPU STUDIO ENGINE";
    std::string badge = "NATIVE";

    int width = 320, height = 240, samples = 8, bounces = 4, frames = 48, fps = 24;
    bool custom_size = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto need = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(std::string("Missing value for ") + flag);
            return argv[++i];
        };
        try {
            if (arg == "--pipe") pipe_src = need("--pipe");
            else if (arg == "--build") build_prim = need("--build");
            else if (arg == "--size") build_size = std::stof(need("--size"));
            else if (arg == "--segs") build_segs = std::stoi(need("--segs"));
            else if (arg == "--ground") do_ground = true;
            else if (arg == "--topology") do_topology = true;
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
            else if (arg == "--samples") samples = std::stoi(need("--samples"));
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
            throw std::runtime_error("Provide --pipe \"<dsl>\", --build <primitive>, or --benchmark");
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
            RenderSettings rs{rw, rh, samples, bounces, wireframe, true, 1.0f};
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
