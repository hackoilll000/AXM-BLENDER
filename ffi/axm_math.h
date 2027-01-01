#ifndef AXM_MATH_H
#define AXM_MATH_H

#include <math.h>
#include <stdint.h>
#include <stddef.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct { float x, y; } axm_vec2;
typedef struct { float x, y, z; } axm_vec3;
typedef struct { float x, y, z, w; } axm_vec4;
typedef struct { float x, y, z, w; } axm_quat;
typedef struct { float m[16]; } axm_mat4; /* column-major */

typedef struct {
    axm_vec3 min;
    axm_vec3 max;
} axm_aabb;

typedef struct {
    axm_vec3 orig;
    axm_vec3 dir;
    axm_vec3 inv_dir;
} axm_ray;

static inline float axm_clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int axm_clampi(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float axm_minf(float a, float b) { return a < b ? a : b; }
static inline float axm_maxf(float a, float b) { return a > b ? a : b; }
static inline float axm_lerpf(float a, float b, float t) { return a + (b - a) * t; }

static inline float axm_smoothstep(float e0, float e1, float x) {
    float t = axm_clampf((x - e0) / (e1 - e0 + 1e-8f), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

static inline axm_vec3 axm_v3(float x, float y, float z) {
    axm_vec3 r = { x, y, z };
    return r;
}

static inline axm_vec3 axm_v3_add(axm_vec3 a, axm_vec3 b) { return axm_v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline axm_vec3 axm_v3_sub(axm_vec3 a, axm_vec3 b) { return axm_v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline axm_vec3 axm_v3_mul(axm_vec3 a, axm_vec3 b) { return axm_v3(a.x * b.x, a.y * b.y, a.z * b.z); }
static inline axm_vec3 axm_v3_scale(axm_vec3 a, float s) { return axm_v3(a.x * s, a.y * s, a.z * s); }
static inline axm_vec3 axm_v3_neg(axm_vec3 a) { return axm_v3(-a.x, -a.y, -a.z); }
static inline float axm_v3_dot(axm_vec3 a, axm_vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

static inline axm_vec3 axm_v3_cross(axm_vec3 a, axm_vec3 b) {
    return axm_v3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}

static inline float axm_v3_len2(axm_vec3 a) { return axm_v3_dot(a, a); }
static inline float axm_v3_len(axm_vec3 a) { return sqrtf(axm_v3_len2(a)); }

static inline axm_vec3 axm_v3_norm(axm_vec3 a) {
    float l = axm_v3_len(a);
    if (l > 1e-8f) {
        float inv = 1.0f / l;
        return axm_v3_scale(a, inv);
    }
    return axm_v3(0.0f, 1.0f, 0.0f);
}

static inline axm_vec3 axm_v3_lerp(axm_vec3 a, axm_vec3 b, float t) {
    return axm_v3(axm_lerpf(a.x, b.x, t), axm_lerpf(a.y, b.y, t), axm_lerpf(a.z, b.z, t));
}

static inline axm_vec3 axm_v3_min(axm_vec3 a, axm_vec3 b) {
    return axm_v3(axm_minf(a.x, b.x), axm_minf(a.y, b.y), axm_minf(a.z, b.z));
}

static inline axm_vec3 axm_v3_max(axm_vec3 a, axm_vec3 b) {
    return axm_v3(axm_maxf(a.x, b.x), axm_maxf(a.y, b.y), axm_maxf(a.z, b.z));
}

static inline axm_vec3 axm_v3_reflect(axm_vec3 v, axm_vec3 n) {
    float d = axm_v3_dot(v, n);
    return axm_v3_sub(v, axm_v3_scale(n, 2.0f * d));
}

static inline axm_vec3 axm_catmull_rom(axm_vec3 p0, axm_vec3 p1, axm_vec3 p2, axm_vec3 p3, float t) {
    float t2 = t * t;
    float t3 = t2 * t;
    axm_vec3 r;
    r.x = 0.5f * ((2.0f * p1.x) + (-p0.x + p2.x) * t +
                  (2.0f * p0.x - 5.0f * p1.x + 4.0f * p2.x - p3.x) * t2 +
                  (-p0.x + 3.0f * p1.x - 3.0f * p2.x + p3.x) * t3);
    r.y = 0.5f * ((2.0f * p1.y) + (-p0.y + p2.y) * t +
                  (2.0f * p0.y - 5.0f * p1.y + 4.0f * p2.y - p3.y) * t2 +
                  (-p0.y + 3.0f * p1.y - 3.0f * p2.y + p3.y) * t3);
    r.z = 0.5f * ((2.0f * p1.z) + (-p0.z + p2.z) * t +
                  (2.0f * p0.z - 5.0f * p1.z + 4.0f * p2.z - p3.z) * t2 +
                  (-p0.z + 3.0f * p1.z - 3.0f * p2.z + p3.z) * t3);
    return r;
}

static inline axm_aabb axm_aabb_empty(void) {
    axm_aabb b;
    b.min = axm_v3(1e30f, 1e30f, 1e30f);
    b.max = axm_v3(-1e30f, -1e30f, -1e30f);
    return b;
}

static inline void axm_aabb_grow_pt(axm_aabb* b, axm_vec3 p) {
    b->min = axm_v3_min(b->min, p);
    b->max = axm_v3_max(b->max, p);
}

static inline void axm_aabb_grow_box(axm_aabb* b, axm_aabb o) {
    b->min = axm_v3_min(b->min, o.min);
    b->max = axm_v3_max(b->max, o.max);
}

static inline axm_vec3 axm_aabb_center(axm_aabb b) {
    return axm_v3_scale(axm_v3_add(b.min, b.max), 0.5f);
}

static inline axm_vec3 axm_aabb_extent(axm_aabb b) {
    return axm_v3_sub(b.max, b.min);
}

static inline float axm_aabb_area(axm_aabb b) {
    axm_vec3 e = axm_aabb_extent(b);
    if (e.x < 0.0f || e.y < 0.0f || e.z < 0.0f) return 0.0f;
    return 2.0f * (e.x * e.y + e.y * e.z + e.z * e.x);
}

static inline axm_ray axm_ray_make(axm_vec3 orig, axm_vec3 dir) {
    axm_ray r;
    r.orig = orig;
    r.dir = axm_v3_norm(dir);
    r.inv_dir.x = (fabsf(r.dir.x) > 1e-8f) ? (1.0f / r.dir.x) : ((r.dir.x >= 0.0f) ? 1e30f : -1e30f);
    r.inv_dir.y = (fabsf(r.dir.y) > 1e-8f) ? (1.0f / r.dir.y) : ((r.dir.y >= 0.0f) ? 1e30f : -1e30f);
    r.inv_dir.z = (fabsf(r.dir.z) > 1e-8f) ? (1.0f / r.dir.z) : ((r.dir.z >= 0.0f) ? 1e30f : -1e30f);
    return r;
}

static inline axm_quat axm_quat_id(void) { axm_quat q = { 0.0f, 0.0f, 0.0f, 1.0f }; return q; }

static inline axm_quat axm_quat_norm(axm_quat q) {
    float l = sqrtf(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (l > 1e-8f) {
        float inv = 1.0f / l;
        q.x *= inv; q.y *= inv; q.z *= inv; q.w *= inv;
        return q;
    }
    return axm_quat_id();
}

static inline axm_quat axm_quat_slerp(axm_quat a, axm_quat b, float t) {
    float dot = a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w;
    if (dot < 0.0f) { dot = -dot; b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w; }
    if (dot > 0.9995f) {
        axm_quat r = { axm_lerpf(a.x, b.x, t), axm_lerpf(a.y, b.y, t), axm_lerpf(a.z, b.z, t), axm_lerpf(a.w, b.w, t) };
        return axm_quat_norm(r);
    }
    float th = acosf(axm_clampf(dot, -1.0f, 1.0f));
    float s = sinf(th);
    float wa = sinf((1.0f - t) * th) / s;
    float wb = sinf(t * th) / s;
    axm_quat r = { a.x*wa + b.x*wb, a.y*wa + b.y*wb, a.z*wa + b.z*wb, a.w*wa + b.w*wb };
    return axm_quat_norm(r);
}

static inline axm_mat4 axm_mat4_id(void) {
    axm_mat4 r = { { 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 } };
    return r;
}

static inline axm_mat4 axm_mat4_mul(axm_mat4 a, axm_mat4 b) {
    axm_mat4 r;
    for (int c = 0; c < 4; ++c) {
        for (int row = 0; row < 4; ++row) {
            r.m[c * 4 + row] =
                a.m[0 * 4 + row] * b.m[c * 4 + 0] +
                a.m[1 * 4 + row] * b.m[c * 4 + 1] +
                a.m[2 * 4 + row] * b.m[c * 4 + 2] +
                a.m[3 * 4 + row] * b.m[c * 4 + 3];
        }
    }
    return r;
}

static inline axm_mat4 axm_mat4_trs(axm_vec3 t, axm_quat q, axm_vec3 s) {
    q = axm_quat_norm(q);
    float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    axm_mat4 r = axm_mat4_id();
    r.m[0] = (1.0f - 2.0f * (yy + zz)) * s.x;
    r.m[1] = (2.0f * (xy + wz)) * s.x;
    r.m[2] = (2.0f * (xz - wy)) * s.x;
    r.m[4] = (2.0f * (xy - wz)) * s.y;
    r.m[5] = (1.0f - 2.0f * (xx + zz)) * s.y;
    r.m[6] = (2.0f * (yz + wx)) * s.y;
    r.m[8] = (2.0f * (xz + wy)) * s.z;
    r.m[9] = (2.0f * (yz - wx)) * s.z;
    r.m[10] = (1.0f - 2.0f * (xx + yy)) * s.z;
    r.m[12] = t.x;
    r.m[13] = t.y;
    r.m[14] = t.z;
    return r;
}

static inline axm_vec3 axm_mat4_mul_pt(axm_mat4 m, axm_vec3 p) {
    float x = m.m[0]*p.x + m.m[4]*p.y + m.m[8]*p.z + m.m[12];
    float y = m.m[1]*p.x + m.m[5]*p.y + m.m[9]*p.z + m.m[13];
    float z = m.m[2]*p.x + m.m[6]*p.y + m.m[10]*p.z + m.m[14];
    return axm_v3(x, y, z);
}

static inline axm_vec3 axm_mat4_mul_dir(axm_mat4 m, axm_vec3 d) {
    float x = m.m[0]*d.x + m.m[4]*d.y + m.m[8]*d.z;
    float y = m.m[1]*d.x + m.m[5]*d.y + m.m[9]*d.z;
    float z = m.m[2]*d.x + m.m[6]*d.y + m.m[10]*d.z;
    return axm_v3(x, y, z);
}

static inline axm_mat4 axm_mat4_look_at(axm_vec3 eye, axm_vec3 target, axm_vec3 up) {
    axm_vec3 f = axm_v3_norm(axm_v3_sub(target, eye));
    axm_vec3 s = axm_v3_norm(axm_v3_cross(f, up));
    axm_vec3 u = axm_v3_cross(s, f);
    axm_mat4 r = axm_mat4_id();
    r.m[0] = s.x;  r.m[4] = s.y;  r.m[8]  = s.z;  r.m[12] = -axm_v3_dot(s, eye);
    r.m[1] = u.x;  r.m[5] = u.y;  r.m[9]  = u.z;  r.m[13] = -axm_v3_dot(u, eye);
    r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z; r.m[14] = axm_v3_dot(f, eye);
    return r;
}

static inline axm_mat4 axm_mat4_euler_xyz(axm_vec3 deg) {
    float rx = deg.x * (float)(M_PI / 180.0);
    float ry = deg.y * (float)(M_PI / 180.0);
    float rz = deg.z * (float)(M_PI / 180.0);
    float cx = cosf(rx), sx = sinf(rx);
    float cy = cosf(ry), sy = sinf(ry);
    float cz = cosf(rz), sz = sinf(rz);
    axm_mat4 mx = axm_mat4_id(), my = axm_mat4_id(), mz = axm_mat4_id();
    mx.m[5] = cx; mx.m[6] = sx; mx.m[9] = -sx; mx.m[10] = cx;
    my.m[0] = cy; my.m[2] = -sy; my.m[8] = sy; my.m[10] = cy;
    mz.m[0] = cz; mz.m[1] = sz; mz.m[4] = -sz; mz.m[5] = cz;
    return axm_mat4_mul(mz, axm_mat4_mul(my, mx));
}

static inline uint32_t axm_pcg32(uint64_t* state) {
    uint64_t old = *state;
    *state = old * 6364136223846793005ULL + 1442695040888963407ULL;
    uint32_t xorshifted = (uint32_t)(((old >> 18u) ^ old) >> 27u);
    uint32_t rot = (uint32_t)(old >> 59u);
    return (xorshifted >> rot) | (xorshifted << ((32u - rot) & 31u));
}

static inline float axm_randf(uint64_t* state) {
    return (float)(axm_pcg32(state) >> 8) * (1.0f / 16777216.0f);
}

static inline uint64_t axm_fnv1a_64(const void* data, size_t len) {
    const uint8_t* p = (const uint8_t*)data;
    uint64_t h = 14695981039346656037ULL;
    for (size_t i = 0; i < len; ++i) {
        h ^= (uint64_t)p[i];
        h *= 1099511628211ULL;
    }
    return h;
}

#endif
