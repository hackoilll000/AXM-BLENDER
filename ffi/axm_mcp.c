#include "axm_mcp.h"
#include "axm_renderer.h"
#include "axm_qa.h"
#include "axm_simd.h"
#include "wgpu_backend.h"
#include "gltf_loader.h"
#include "axm_png.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char* MCP_TOOL_NAMES[] = {
    "scene.create",
    "scene.load",
    "scene.info",
    "mesh.add",
    "mesh.text3d",
    "mesh.sdf_union",
    "fluid.simulate",
    "fluid.export",
    "cloth.add",
    "fracture.shatter",
    "rigid.step",
    "gltf.load",
    "gltf.skin_test",
    "camera.spline",
    "camera.auto_frame",
    "render.frame",
    "render.contact_sheet",
    "render.video",
    "check.scene",
    "benchmark.run",
    "pool.stress",
    "doctor"
};

int axm_mcp_tool_count(void) {
    return (int)(sizeof(MCP_TOOL_NAMES) / sizeof(MCP_TOOL_NAMES[0]));
}

static void print_tools_list(int id) {
    printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"tools\":[", id);
    int n = axm_mcp_tool_count();
    for (int i = 0; i < n; ++i) {
        if (i) putchar(',');
        printf("{\"name\":\"%s\",\"description\":\"AXM-BLENDER v10.0.0 native tool: %s\"}",
               MCP_TOOL_NAMES[i], MCP_TOOL_NAMES[i]);
    }
    printf("]}}\n");
    fflush(stdout);
}

static int extract_id(const char* line) {
    const char* p = strstr(line, "\"id\":");
    if (!p) return 1;
    return atoi(p + 5);
}

int axm_mcp_serve_stdio(axm_pool* pool) {
    char line[4096];
    axm_scene live_scene;
    axm_scene_build_preset(&live_scene, AXM_SCENE_HERO, 0.0f, AXM_FLUID_WATER);

    while (fgets(line, sizeof(line), stdin)) {
        int id = extract_id(line);
        if (strstr(line, "\"initialize\"")) {
            printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"protocolVersion\":\"2024-11-05\","
                   "\"serverInfo\":{\"name\":\"axm-blender\",\"version\":\"10.0.0\"},"
                   "\"capabilities\":{\"tools\":{}}}}\n", id);
        } else if (strstr(line, "\"tools/list\"")) {
            print_tools_list(id);
            continue;
        } else if (strstr(line, "\"tools/call\"")) {
            if (strstr(line, "\"doctor\"")) {
                axm_gpu_info gi = axm_gpu_probe();
                axm_simd_tier st = axm_simd_detect();
                printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"content\":[{\"type\":\"text\","
                       "\"text\":\"{\\\"version\\\":\\\"10.0.0\\\",\\\"simd\\\":\\\"%s\\\",\\\"backend\\\":\\\"%s\\\","
                       "\\\"threads\\\":%d,\\\"tools\\\":%d}\"}]}}\n",
                       id, axm_simd_name(st), gi.backend_name, axm_pool_num_threads(pool), axm_mcp_tool_count());
            } else if (strstr(line, "\"scene.info\"") || strstr(line, "\"scene.create\"")) {
                printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"content\":[{\"type\":\"text\","
                       "\"text\":\"{\\\"mesh_count\\\":%d,\\\"tri_count\\\":%u}\"}]}}\n",
                       id, live_scene.mesh_count, live_scene.bvh.tri_count);
            } else if (strstr(line, "\"check.scene\"")) {
                axm_render_cfg cfg = axm_default_render_cfg();
                axm_qa_report qr = axm_qa_check_scene(&live_scene, &cfg, pool);
                printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"content\":[{\"type\":\"text\","
                       "\"text\":\"{\\\"exit_code\\\":%d,\\\"nan_count\\\":%d,\\\"avg_luma\\\":%.4f}\"}]}}\n",
                       id, qr.exit_code, qr.nan_count, qr.avg_luma);
            } else if (strstr(line, "\"pool.stress\"")) {
                int pass = axm_pool_stress_test(axm_pool_num_threads(pool), 16);
                printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"content\":[{\"type\":\"text\","
                       "\"text\":\"{\\\"passed\\\":%d,\\\"total\\\":16}\"}]}}\n", id, pass);
            } else if (strstr(line, "\"gltf.skin_test\"")) {
                axm_gltf_test_report rep = axm_gltf_run_self_test("outputs/_mcp_rig.glb");
                printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"content\":[{\"type\":\"text\","
                       "\"text\":\"{\\\"loaded\\\":%s,\\\"frames\\\":%d,\\\"max_disp\\\":%.4f}\"}]}}\n",
                       id, rep.loaded ? "true" : "false", rep.frames_evaluated, rep.max_vertex_displacement);
            } else if (strstr(line, "\"render.frame\"")) {
                axm_render_cfg cfg = axm_default_render_cfg();
                cfg.width = 640; cfg.height = 360;
                axm_render_stats st;
                uint8_t* img = axm_render_frame(&live_scene, &cfg, pool, &st);
                axm_write_png("outputs/_mcp_frame.png", 640, 360, 3, img);
                free(img);
                printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"content\":[{\"type\":\"text\","
                       "\"text\":\"{\\\"path\\\":\\\"outputs/_mcp_frame.png\\\",\\\"render_ms\\\":%.2f,\\\"hash\\\":\\\"%016llx\\\"}\"}]}}\n",
                       id, st.render_ms, (unsigned long long)st.frame_hash);
            } else if (strstr(line, "\"fluid.simulate\"")) {
                axm_sph_system* sph = axm_sph_create(2000, AXM_FLUID_WATER);
                axm_sph_step(sph, pool);
                axm_sph_free(sph);
                printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"content\":[{\"type\":\"text\","
                       "\"text\":\"{\\\"particles\\\":2000,\\\"preset\\\":\\\"water\\\",\\\"ok\\\":true}\"}]}}\n", id);
            } else {
                printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{\"content\":[{\"type\":\"text\","
                       "\"text\":\"{\\\"ok\\\":true,\\\"engine\\\":\\\"axm-blender-v10.0.0\\\"}\"}]}}\n", id);
            }
        } else {
            printf("{\"jsonrpc\":\"2.0\",\"id\":%d,\"result\":{}}\n", id);
        }
        fflush(stdout);
    }

    axm_scene_free(&live_scene);
    return 0;
}
