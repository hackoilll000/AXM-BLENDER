#ifndef AXM_RENDERER_H
#define AXM_RENDERER_H

#include "axm_math.h"
#include "axm_mesh.h"
#include "axm_bvh.h"
#include "axm_pool.h"
#include "sph_simd.h"
#include "physics_c11.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AXM_ENG_RASTER = 0,
    AXM_ENG_HYBRID = 1,
    AXM_ENG_PATHTRACE = 2
} axm_engine_mode;

typedef enum {
    AXM_PASS_BEAUTY = 0,
    AXM_PASS_WIREFRAME = 1,
    AXM_PASS_DEPTH = 2,
    AXM_PASS_ALBEDO = 3,
    AXM_PASS_NORMAL = 4,
    AXM_PASS_OBJECT_ID = 5,
    AXM_PASS_ANNOTATED = 6
} axm_pass_mode;

typedef enum {
    AXM_SKY_STUDIO = 0,
    AXM_SKY_SUN = 1,
    AXM_SKY_NIGHT = 2
} axm_sky_mode;

typedef enum {
    AXM_SCENE_HERO = 0,
    AXM_SCENE_SPH = 1,
    AXM_SCENE_FRACTURE = 2,
    AXM_SCENE_CLOTH = 3
} axm_scene_preset;

typedef struct {
    int width;
    int height;
    int samples;
    int upscale;
    int frame_gen;
    int auto_frame;
    int auto_sfx;
    float bloom;
    float chromatic_aberration;
    float temperature;
    axm_engine_mode engine;
    axm_pass_mode pass;
    axm_sky_mode sky;
    axm_vec3 cam_eye;
    axm_vec3 cam_target;
    float cam_fov;
    float time_sec;
    axm_scene_preset preset;
    axm_fluid_preset fluid_preset;
} axm_render_cfg;

typedef struct {
    axm_mesh* meshes;
    int mesh_count;
    int mesh_cap;
    axm_aabb bounds;
    axm_bvh bvh;
    int bvh_ready;
} axm_scene;

typedef struct {
    int width;
    int height;
    double render_ms;
    int nan_count;
    float avg_luma;
    float min_luma;
    float max_luma;
    uint64_t frame_hash;
    float ground_gap;
    int clipped_pixels;
} axm_render_stats;

axm_render_cfg axm_default_render_cfg(void);
axm_engine_mode axm_parse_engine(const char* s);
axm_pass_mode axm_parse_pass(const char* s);
axm_sky_mode axm_parse_sky(const char* s);
axm_scene_preset axm_parse_scene_preset(const char* s);

void axm_scene_init(axm_scene* sc);
void axm_scene_free(axm_scene* sc);
void axm_scene_add_mesh(axm_scene* sc, axm_mesh m);
void axm_scene_build_preset(axm_scene* sc, axm_scene_preset preset, float t_sec, axm_fluid_preset fp);
void axm_scene_build_bvh(axm_scene* sc);
void axm_scene_auto_frame(const axm_scene* sc, axm_render_cfg* cfg);

/* Render RGB8 framebuffer deterministically (identical hash across thread counts). */
uint8_t* axm_render_frame(const axm_scene* sc, const axm_render_cfg* cfg, axm_pool* pool, axm_render_stats* out_stats);

/* Render 6-frame 3x2 showcase contact sheet PNG. */
int axm_render_contact_sheet(const char* out_path, int w, int h, axm_pool* pool);

/* Optical-flow blended frame interpolation for --frame-gen <1|2|3>. */
uint8_t* axm_frame_gen_blend(const uint8_t* prev, const uint8_t* curr, int w, int h, float alpha);

/* Deterministic 44.1 kHz WAV synthesis normalized near -14 LUFS for --auto-sfx. */
int axm_write_auto_sfx_wav(const char* path, float duration_sec, float impact_time_sec, float* out_lufs);

/* Render H.264 60fps MP4 via piped ffmpeg with optional --auto-sfx audio muxing. */
int axm_render_mp4(const axm_render_cfg* cfg, int frames, int fps, const char* out_mp4, axm_pool* pool, float* out_lufs);

#ifdef __cplusplus
}
#endif

#endif
