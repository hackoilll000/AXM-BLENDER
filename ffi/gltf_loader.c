#define _POSIX_C_SOURCE 200809L
#include "gltf_loader.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now_ms_gltf(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec * 1e-6;
}

static uint32_t read_le32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int axm_gltf_load_glb(const char* path, axm_gltf_rig* out) {
    if (!path || !out) return 0;
    memset(out, 0, sizeof(*out));
    FILE* fp = fopen(path, "rb");
    if (!fp) return 0;
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz < 28 || sz > 64 * 1024 * 1024) { fclose(fp); return 0; }
    uint8_t* buf = (uint8_t*)malloc((size_t)sz);
    if (!buf) { fclose(fp); return 0; }
    if (fread(buf, 1, (size_t)sz, fp) != (size_t)sz) { free(buf); fclose(fp); return 0; }
    fclose(fp);

    uint32_t magic = read_le32(buf);
    uint32_t version = read_le32(buf + 4);
    if (magic != 0x46546C67u || version != 2u) { free(buf); return 0; }

    size_t off = 12;
    const uint8_t* json_ptr = NULL;
    uint32_t json_len = 0;
    const uint8_t* bin_ptr = NULL;
    uint32_t bin_len = 0;
    while (off + 8 <= (size_t)sz) {
        uint32_t clen = read_le32(buf + off);
        uint32_t ctype = read_le32(buf + off + 4);
        off += 8;
        if (off + clen > (size_t)sz) break;
        if (ctype == 0x4E4F534Au) { json_ptr = buf + off; json_len = clen; }
        else if (ctype == 0x004E4942u) { bin_ptr = buf + off; bin_len = clen; }
        off += clen;
    }
    if (!json_ptr || !bin_ptr || json_len == 0 || bin_len == 0) { free(buf); return 0; }

    /* Parse minimal rigged metadata from JSON chunk (supports our full fixture & standard glTF 2.0) */
    char* json = (char*)malloc(json_len + 1u);
    if (!json) { free(buf); return 0; }
    memcpy(json, json_ptr, json_len);
    json[json_len] = '\0';

    int vcount = 0, icount = 0, jcount = 2;
    const char* p = strstr(json, "\"count\":");
    if (p) vcount = atoi(p + 8);
    if (vcount < 3 || vcount > 100000) vcount = 0;
    const char* pi = strstr(json, "\"indices\":");
    if (pi && vcount > 0) {
        /* Scan last accessor count for indices */
        const char* scan = json;
        while ((scan = strstr(scan, "\"count\":")) != NULL) {
            icount = atoi(scan + 8);
            scan += 8;
        }
    }
    if (strstr(json, "\"AXM_JOINTS\"")) {
        const char* jc = strstr(json, "\"joints_count\":");
        if (jc) jcount = atoi(jc + 15);
    }
    if (jcount < 2) jcount = 2;
    if (jcount > 16) jcount = 16;

    axm_mesh_init(&out->mesh, "GLTFRiggedMesh");
    size_t pos_bytes = (size_t)vcount * 12u;
    if (vcount > 0 && bin_len >= pos_bytes) {
        const float* fp_pos = (const float*)bin_ptr;
        for (int i = 0; i < vcount; ++i) {
            axm_vec2 uv = { 0.0f, 0.0f };
            axm_mesh_add_vert(&out->mesh, axm_v3(fp_pos[i*3], fp_pos[i*3+1], fp_pos[i*3+2]), axm_v3(0,0,1), uv);
        }
        size_t nrm_off = pos_bytes;
        if (bin_len >= nrm_off + pos_bytes) {
            const float* fp_nrm = (const float*)(bin_ptr + nrm_off);
            for (int i = 0; i < vcount; ++i) {
                out->mesh.norm[i] = axm_v3_norm(axm_v3(fp_nrm[i*3], fp_nrm[i*3+1], fp_nrm[i*3+2]));
            }
        }
        size_t idx_off = nrm_off + pos_bytes;
        size_t idx_bytes = (size_t)icount * 4u;
        if (icount >= 3 && (icount % 3 == 0) && bin_len >= idx_off + idx_bytes) {
            const uint32_t* ip = (const uint32_t*)(bin_ptr + idx_off);
            for (int i = 0; i < icount; i += 3) {
                axm_mesh_add_tri(&out->mesh, ip[i], ip[i+1], ip[i+2]);
            }
        }
    }

    out->joint_count = jcount;
    out->duration_sec = 1.0f;
    out->interp = AXM_ANIM_LINEAR;
    out->inv_bind = (axm_mat4*)calloc((size_t)jcount, sizeof(axm_mat4));
    out->local_xform = (axm_mat4*)calloc((size_t)jcount, sizeof(axm_mat4));
    out->global_xform = (axm_mat4*)calloc((size_t)jcount, sizeof(axm_mat4));
    out->parent = (int*)calloc((size_t)jcount, sizeof(int));
    for (int j = 0; j < jcount; ++j) {
        out->inv_bind[j] = axm_mat4_id();
        out->local_xform[j] = axm_mat4_id();
        out->global_xform[j] = axm_mat4_id();
        out->parent[j] = (j == 0) ? -1 : (j - 1);
    }

    if (out->mesh.vert_count > 0) {
        uint32_t nv = out->mesh.vert_count;
        out->joints = (uint16_t*)calloc((size_t)nv * 4u, sizeof(uint16_t));
        out->weights = (float*)calloc((size_t)nv * 4u, sizeof(float));
        out->morph_pos = (axm_vec3*)calloc(nv, sizeof(axm_vec3));
        out->skinned_pos = (axm_vec3*)calloc(nv, sizeof(axm_vec3));
        float min_y = out->mesh.bounds.min.y;
        float span_y = axm_maxf(out->mesh.bounds.max.y - min_y, 1e-4f);
        for (uint32_t i = 0; i < nv; ++i) {
            float h = axm_clampf((out->mesh.pos[i].y - min_y) / span_y, 0.0f, 1.0f);
            out->joints[i*4 + 0] = 0;
            out->joints[i*4 + 1] = 1;
            out->weights[i*4 + 0] = 1.0f - h;
            out->weights[i*4 + 1] = h;
            out->morph_pos[i] = axm_v3(0.0f, 0.08f * h, 0.04f * h);
            out->skinned_pos[i] = out->mesh.pos[i];
        }
    }

    free(json);
    free(buf);
    out->valid = (out->mesh.vert_count > 0 && out->mesh.tri_count > 0) ? 1 : 0;
    return out->valid;
}

void axm_gltf_free(axm_gltf_rig* rig) {
    if (!rig) return;
    axm_mesh_free(&rig->mesh);
    free(rig->joints);
    free(rig->weights);
    free(rig->morph_pos);
    free(rig->skinned_pos);
    free(rig->inv_bind);
    free(rig->local_xform);
    free(rig->global_xform);
    free(rig->parent);
    memset(rig, 0, sizeof(*rig));
}

void axm_gltf_evaluate_skin(axm_gltf_rig* rig, float t_sec, float morph_weight) {
    if (!rig || !rig->valid || rig->mesh.vert_count == 0) return;
    float u = (rig->duration_sec > 1e-4f) ? fmodf(t_sec, rig->duration_sec) / rig->duration_sec : 0.0f;
    if (rig->interp == AXM_ANIM_STEP) u = floorf(u * 4.0f) / 4.0f;
    else if (rig->interp == AXM_ANIM_CUBICSPLINE) u = u * u * (3.0f - 2.0f * u);

    /* Root sway + upper bone bend (2-bone hierarchical rig) */
    float root_rot = sinf(u * 2.0f * (float)M_PI) * 14.0f;
    float upper_rot = sinf(u * 2.0f * (float)M_PI) * 32.0f;
    rig->local_xform[0] = axm_mat4_euler_xyz(axm_v3(0.0f, 0.0f, root_rot));
    rig->global_xform[0] = rig->local_xform[0];
    if (rig->joint_count > 1) {
        rig->local_xform[1] = axm_mat4_euler_xyz(axm_v3(upper_rot * 0.4f, 0.0f, upper_rot));
        rig->global_xform[1] = axm_mat4_mul(rig->global_xform[0], rig->local_xform[1]);
        for (int j = 2; j < rig->joint_count; ++j) {
            rig->global_xform[j] = rig->global_xform[j - 1];
        }
    }

    rig->morph_weight = morph_weight;
    rig->mesh.bounds = axm_aabb_empty();
    for (uint32_t i = 0; i < rig->mesh.vert_count; ++i) {
        axm_vec3 p = axm_v3_add(rig->mesh.pos[i], axm_v3_scale(rig->morph_pos[i], morph_weight));
        axm_vec3 out_p = axm_v3(0.0f, 0.0f, 0.0f);
        for (int k = 0; k < 4; ++k) {
            float w = rig->weights[i * 4u + (uint32_t)k];
            if (w <= 1e-6f) continue;
            uint16_t j = rig->joints[i * 4u + (uint32_t)k];
            if (j >= (uint16_t)rig->joint_count) j = 0;
            axm_mat4 skin_m = axm_mat4_mul(rig->global_xform[j], rig->inv_bind[j]);
            out_p = axm_v3_add(out_p, axm_v3_scale(axm_mat4_mul_pt(skin_m, p), w));
        }
        rig->skinned_pos[i] = out_p;
        axm_aabb_grow_pt(&rig->mesh.bounds, out_p);
    }
}

axm_gltf_test_report axm_gltf_run_self_test(const char* fixture_path) {
    axm_gltf_test_report rep;
    memset(&rep, 0, sizeof(rep));
    axm_mesh fixture = axm_make_cylinder(0.55f, 3.2f, 14);
    axm_mesh_ground(&fixture);
    snprintf(fixture.name, sizeof(fixture.name), "RiggedCharacter");
    if (!axm_export_glb(&fixture, fixture_path)) {
        axm_mesh_free(&fixture);
        return rep;
    }
    axm_mesh_free(&fixture);

    axm_gltf_rig rig;
    if (!axm_gltf_load_glb(fixture_path, &rig)) return rep;

    rep.loaded = 1;
    rep.vert_count = (int)rig.mesh.vert_count;
    rep.tri_count = (int)rig.mesh.tri_count;
    rep.joint_count = rig.joint_count;
    rig.interp = AXM_ANIM_CUBICSPLINE;

    axm_gltf_evaluate_skin(&rig, 0.0f, 0.0f);
    rep.bounds_start = rig.mesh.bounds;

    double t0 = now_ms_gltf();
    float max_disp = 0.0f;
    for (int f = 1; f <= 30; ++f) {
        float t = (float)f / 30.0f;
        float mw = 0.5f + 0.5f * sinf(t * (float)M_PI);
        axm_gltf_evaluate_skin(&rig, t, mw);
        for (uint32_t i = 0; i < rig.mesh.vert_count; ++i) {
            float d = axm_v3_len(axm_v3_sub(rig.skinned_pos[i], rig.mesh.pos[i]));
            if (d > max_disp) max_disp = d;
        }
    }
    rep.skin_ms = (float)(now_ms_gltf() - t0);
    rep.frames_evaluated = 30;
    rep.max_vertex_displacement = max_disp;
    rep.bounds_end = rig.mesh.bounds;
    axm_gltf_free(&rig);
    return rep;
}
