#include "axm_simd.h"

#if defined(__x86_64__) || defined(_M_X64)
#include <cpuid.h>
#if defined(__AVX2__) || defined(__AVX512F__)
#include <immintrin.h>
#endif
#elif defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

static inline float axm_minf_s(float a, float b) { return a < b ? a : b; }
static inline float axm_maxf_s(float a, float b) { return a > b ? a : b; }

static int has_os_xsave(uint32_t xcr_mask) {
#if defined(__x86_64__) && (defined(__GNUC__) || defined(__clang__))
    uint32_t eax = 0, ebx = 0, ecx = 0, edx = 0;
    if (!__get_cpuid(1, &eax, &ebx, &ecx, &edx)) return 0;
    if ((ecx & (1u << 27)) == 0) return 0; /* OSXSAVE */
    uint32_t lo = 0, hi = 0;
    __asm__ volatile("xgetbv" : "=a"(lo), "=d"(hi) : "c"(0));
    (void)hi;
    return ((lo & xcr_mask) == xcr_mask);
#else
    (void)xcr_mask;
    return 0;
#endif
}

axm_simd_tier axm_simd_detect(void) {
#if defined(__x86_64__) && (defined(__GNUC__) || defined(__clang__))
    uint32_t eax = 0, ebx = 0, ecx = 0, edx = 0;
    unsigned int max_leaf = __get_cpuid_max(0, NULL);
    if (max_leaf >= 7) {
        __get_cpuid_count(7, 0, &eax, &ebx, &ecx, &edx);
        if ((ebx & (1u << 16)) && has_os_xsave(0xE6u)) {
            return AXM_SIMD_AVX512;
        }
        /* AVX2 (bit 5 of EBX leaf 7) + FMA (bit 12 ECX leaf 1) + F16C (bit 29 ECX leaf 1) */
        if ((ebx & (1u << 5)) && has_os_xsave(0x6u)) {
            uint32_t e1a = 0, e1b = 0, e1c = 0, e1d = 0;
            if (__get_cpuid(1, &e1a, &e1b, &e1c, &e1d)) {
                if ((e1c & (1u << 12)) && (e1c & (1u << 29))) {
                    return AXM_SIMD_AVX2;
                }
            }
        }
    }
    return AXM_SIMD_SCALAR;
#elif defined(__aarch64__) && defined(__ARM_NEON)
    return AXM_SIMD_NEON;
#else
    return AXM_SIMD_SCALAR;
#endif
}

const char* axm_simd_name(axm_simd_tier tier) {
    switch (tier) {
        case AXM_SIMD_AVX512: return "AVX-512";
        case AXM_SIMD_AVX2:   return "AVX2+FMA+F16C";
        case AXM_SIMD_NEON:   return "ARM64-NEON";
        default:              return "C11-Scalar";
    }
}

void axm_simd_dot3_batch(const float* ax, const float* ay, const float* az,
                         const float* bx, const float* by, const float* bz,
                         float* out, size_t count) {
    size_t i = 0;
#if defined(__AVX512F__)
    for (; i + 16 <= count; i += 16) {
        __m512 r = _mm512_mul_ps(_mm512_loadu_ps(ax + i), _mm512_loadu_ps(bx + i));
        r = _mm512_fmadd_ps(_mm512_loadu_ps(ay + i), _mm512_loadu_ps(by + i), r);
        r = _mm512_fmadd_ps(_mm512_loadu_ps(az + i), _mm512_loadu_ps(bz + i), r);
        _mm512_storeu_ps(out + i, r);
    }
#elif defined(__AVX2__) && defined(__FMA__)
    for (; i + 8 <= count; i += 8) {
        __m256 r = _mm256_mul_ps(_mm256_loadu_ps(ax + i), _mm256_loadu_ps(bx + i));
        r = _mm256_fmadd_ps(_mm256_loadu_ps(ay + i), _mm256_loadu_ps(by + i), r);
        r = _mm256_fmadd_ps(_mm256_loadu_ps(az + i), _mm256_loadu_ps(bz + i), r);
        _mm256_storeu_ps(out + i, r);
    }
#elif defined(__aarch64__) && defined(__ARM_NEON)
    for (; i + 4 <= count; i += 4) {
        float32x4_t r = vmulq_f32(vld1q_f32(ax + i), vld1q_f32(bx + i));
        r = vmlaq_f32(r, vld1q_f32(ay + i), vld1q_f32(by + i));
        r = vmlaq_f32(r, vld1q_f32(az + i), vld1q_f32(bz + i));
        vst1q_f32(out + i, r);
    }
#endif
    for (; i < count; ++i) {
        out[i] = ax[i] * bx[i] + ay[i] * by[i] + az[i] * bz[i];
    }
}

void axm_simd_ray_aabb_batch(float ox, float oy, float oz,
                             float idx, float idy, float idz, float tmax,
                             const float* bmin_x, const float* bmin_y, const float* bmin_z,
                             const float* bmax_x, const float* bmax_y, const float* bmax_z,
                             uint8_t* hit_mask, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        float tx1 = (bmin_x[i] - ox) * idx;
        float tx2 = (bmax_x[i] - ox) * idx;
        float tmin = axm_minf_s(tx1, tx2);
        float txmax = axm_maxf_s(tx1, tx2);

        float ty1 = (bmin_y[i] - oy) * idy;
        float ty2 = (bmax_y[i] - oy) * idy;
        tmin = axm_maxf_s(tmin, axm_minf_s(ty1, ty2));
        txmax = axm_minf_s(txmax, axm_maxf_s(ty1, ty2));

        float tz1 = (bmin_z[i] - oz) * idz;
        float tz2 = (bmax_z[i] - oz) * idz;
        tmin = axm_maxf_s(tmin, axm_minf_s(tz1, tz2));
        txmax = axm_minf_s(txmax, axm_maxf_s(tz1, tz2));

        hit_mask[i] = (txmax >= axm_maxf_s(0.0f, tmin) && tmin <= tmax) ? 1u : 0u;
    }
}

void axm_simd_saxpy(float a, const float* x, float* y, size_t count) {
    size_t i = 0;
#if defined(__AVX512F__)
    __m512 va = _mm512_set1_ps(a);
    for (; i + 16 <= count; i += 16) {
        __m512 vy = _mm512_loadu_ps(y + i);
        __m512 vx = _mm512_loadu_ps(x + i);
        _mm512_storeu_ps(y + i, _mm512_fmadd_ps(va, vx, vy));
    }
#elif defined(__AVX2__) && defined(__FMA__)
    __m256 va = _mm256_set1_ps(a);
    for (; i + 8 <= count; i += 8) {
        __m256 vy = _mm256_loadu_ps(y + i);
        __m256 vx = _mm256_loadu_ps(x + i);
        _mm256_storeu_ps(y + i, _mm256_fmadd_ps(va, vx, vy));
    }
#elif defined(__aarch64__) && defined(__ARM_NEON)
    float32x4_t va = vdupq_n_f32(a);
    for (; i + 4 <= count; i += 4) {
        float32x4_t vy = vld1q_f32(y + i);
        float32x4_t vx = vld1q_f32(x + i);
        vst1q_f32(y + i, vmlaq_f32(vy, va, vx));
    }
#endif
    for (; i < count; ++i) y[i] += a * x[i];
}
