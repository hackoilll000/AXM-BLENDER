#ifndef AXM_SIMD_H
#define AXM_SIMD_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AXM_SIMD_SCALAR = 0,
    AXM_SIMD_NEON   = 1,
    AXM_SIMD_AVX2   = 2,
    AXM_SIMD_AVX512 = 3
} axm_simd_tier;

axm_simd_tier axm_simd_detect(void);
const char* axm_simd_name(axm_simd_tier tier);

/* 4-tier dispatched batch dot product: out[i] = ax[i]*bx[i] + ay[i]*by[i] + az[i]*bz[i] */
void axm_simd_dot3_batch(const float* ax, const float* ay, const float* az,
                         const float* bx, const float* by, const float* bz,
                         float* out, size_t count);

/* 4-tier dispatched ray-AABB slab test for 1 ray against N boxes (writes 1/0 mask) */
void axm_simd_ray_aabb_batch(float ox, float oy, float oz,
                             float idx, float idy, float idz, float tmax,
                             const float* bmin_x, const float* bmin_y, const float* bmin_z,
                             const float* bmax_x, const float* bmax_y, const float* bmax_z,
                             uint8_t* hit_mask, size_t count);

/* 4-tier dispatched SAXPY: y[i] += a * x[i] */
void axm_simd_saxpy(float a, const float* x, float* y, size_t count);

#ifdef __cplusplus
}
#endif

#endif
