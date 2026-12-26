#ifndef AXM_COMPOSITOR_HPP
#define AXM_COMPOSITOR_HPP

#include "math3d.hpp"
#include <vector>
#include <cstdint>
#include <cmath>
#include <algorithm>

namespace axm {

struct CompositorSettings {
    float exposure = 1.0f;
    float bloom_strength = 0.28f;
    float bloom_threshold = 1.05f;
    float vignette_strength = 0.22f;
    bool fxaa = true;
    bool cinema_bars = false;
    bool aces_enabled = true;
};

namespace comp_detail {

inline Vec3 aces_map(const Vec3& x) {
    const float a = 2.51f, b = 0.03f, c = 2.43f, d = 0.59f, e = 0.14f;
    auto m = [&](float v) -> float {
        v = std::max(0.0f, v);
        return std::clamp((v * (a * v + b)) / (v * (c * v + d) + e), 0.0f, 1.0f);
    };
    return {m(x.x), m(x.y), m(x.z)};
}

inline float to_srgb(float c) {
    c = std::clamp(c, 0.0f, 1.0f);
    return c <= 0.0031308f ? 12.92f * c : 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

inline float luma_u8(uint8_t r, uint8_t g, uint8_t b) {
    return (0.299f * r + 0.587f * g + 0.114f * b) * (1.0f / 255.0f);
}

} // namespace comp_detail

// Full Post-Processing Compositor: Half-res Separable Gaussian Bloom -> ACES Filmic -> Vignette -> FXAA -> Cinema Bars
inline std::vector<uint8_t> apply_aces_and_compositor(const std::vector<Vec3>& hdr_rgb, int w, int h,
                                                      const CompositorSettings& cfg = CompositorSettings{}) {
    size_t npix = static_cast<size_t>(w) * h;
    if (w <= 0 || h <= 0 || hdr_rgb.size() < npix) return {};

    std::vector<Vec3> work(npix);
    #pragma omp parallel for schedule(static)
    for (size_t i = 0; i < npix; ++i) {
        Vec3 c = hdr_rgb[i] * cfg.exposure;
        if (!is_finite(c)) c = {0, 0, 0};
        work[i] = {std::max(0.0f, c.x), std::max(0.0f, c.y), std::max(0.0f, c.z)};
    }

    // 1. Half-Resolution Separable Gaussian Bloom / Glare on bright & emissive pixels
    if (cfg.bloom_strength > 1e-4f && w >= 8 && h >= 8) {
        int bw = std::max(2, w / 2);
        int bh = std::max(2, h / 2);
        std::vector<Vec3> glow_a(static_cast<size_t>(bw) * bh, {0, 0, 0});
        std::vector<Vec3> glow_b(static_cast<size_t>(bw) * bh, {0, 0, 0});

        #pragma omp parallel for schedule(static)
        for (int by = 0; by < bh; ++by) {
            int sy0 = std::min(h - 1, by * 2);
            int sy1 = std::min(h - 1, sy0 + 1);
            for (int bx = 0; bx < bw; ++bx) {
                int sx0 = std::min(w - 1, bx * 2);
                int sx1 = std::min(w - 1, sx0 + 1);
                Vec3 avg = (work[static_cast<size_t>(sy0) * w + sx0] +
                            work[static_cast<size_t>(sy0) * w + sx1] +
                            work[static_cast<size_t>(sy1) * w + sx0] +
                            work[static_cast<size_t>(sy1) * w + sx1]) * 0.25f;
                float lum = 0.2126f * avg.x + 0.7152f * avg.y + 0.0722f * avg.z;
                if (lum > cfg.bloom_threshold) {
                    float excess = std::min(8.0f, (lum - cfg.bloom_threshold) / std::max(0.1f, lum));
                    glow_a[static_cast<size_t>(by) * bw + bx] = avg * excess;
                }
            }
        }

        // 2 passes of 9-tap separable Gaussian blur (wide smooth studio glow)
        static const float GW[5] = {0.227027f, 0.1945946f, 0.1216216f, 0.054054f, 0.016216f};
        for (int pass = 0; pass < 2; ++pass) {
            int rad_mul = (pass == 0) ? 1 : 2;
            #pragma omp parallel for schedule(static)
            for (int by = 0; by < bh; ++by) {
                for (int bx = 0; bx < bw; ++bx) {
                    Vec3 acc = glow_a[static_cast<size_t>(by) * bw + bx] * GW[0];
                    for (int k = 1; k <= 4; ++k) {
                        int x_l = std::max(0, bx - k * rad_mul);
                        int x_r = std::min(bw - 1, bx + k * rad_mul);
                        acc += (glow_a[static_cast<size_t>(by) * bw + x_l] +
                                glow_a[static_cast<size_t>(by) * bw + x_r]) * GW[k];
                    }
                    glow_b[static_cast<size_t>(by) * bw + bx] = acc;
                }
            }
            #pragma omp parallel for schedule(static)
            for (int by = 0; by < bh; ++by) {
                for (int bx = 0; bx < bw; ++bx) {
                    Vec3 acc = glow_b[static_cast<size_t>(by) * bw + bx] * GW[0];
                    for (int k = 1; k <= 4; ++k) {
                        int y_u = std::max(0, by - k * rad_mul);
                        int y_d = std::min(bh - 1, by + k * rad_mul);
                        acc += (glow_b[static_cast<size_t>(y_u) * bw + bx] +
                                glow_b[static_cast<size_t>(y_d) * bw + bx]) * GW[k];
                    }
                    glow_a[static_cast<size_t>(by) * bw + bx] = acc;
                }
            }
        }

        // Bilinear composite back onto HDR canvas
        #pragma omp parallel for schedule(static)
        for (int y = 0; y < h; ++y) {
            float fy = (static_cast<float>(y) + 0.5f) * 0.5f - 0.5f;
            int y0 = std::clamp(static_cast<int>(std::floor(fy)), 0, bh - 1);
            int y1 = std::min(bh - 1, y0 + 1);
            float wy = std::clamp(fy - y0, 0.0f, 1.0f);
            for (int x = 0; x < w; ++x) {
                float fx = (static_cast<float>(x) + 0.5f) * 0.5f - 0.5f;
                int x0 = std::clamp(static_cast<int>(std::floor(fx)), 0, bw - 1);
                int x1 = std::min(bw - 1, x0 + 1);
                float wx = std::clamp(fx - x0, 0.0f, 1.0f);
                Vec3 g0 = lerp(glow_a[static_cast<size_t>(y0) * bw + x0], glow_a[static_cast<size_t>(y0) * bw + x1], wx);
                Vec3 g1 = lerp(glow_a[static_cast<size_t>(y1) * bw + x0], glow_a[static_cast<size_t>(y1) * bw + x1], wx);
                work[static_cast<size_t>(y) * w + x] += lerp(g0, g1, wy) * cfg.bloom_strength;
            }
        }
    }

    // 2. ACES Filmic Tone Mapping + Vignette + Linear->sRGB
    std::vector<uint8_t> srgb(npix * 3);
    float inv_w = 1.0f / static_cast<float>(w);
    float inv_h = 1.0f / static_cast<float>(h);

    #pragma omp parallel for schedule(static)
    for (int y = 0; y < h; ++y) {
        float vy = (static_cast<float>(y) + 0.5f) * inv_h - 0.5f;
        for (int x = 0; x < w; ++x) {
            float vx = (static_cast<float>(x) + 0.5f) * inv_w - 0.5f;
            size_t idx = static_cast<size_t>(y) * w + x;
            Vec3 c = work[idx];
            Vec3 mapped = cfg.aces_enabled ? comp_detail::aces_map(c) : clamp01(c);
            if (cfg.vignette_strength > 1e-4f) {
                float r2 = vx * vx + vy * vy;
                float vig = std::clamp(1.0f - r2 * (cfg.vignette_strength * 2.2f), 0.35f, 1.0f);
                mapped *= vig;
            }
            srgb[idx * 3 + 0] = static_cast<uint8_t>(std::round(comp_detail::to_srgb(mapped.x) * 255.0f));
            srgb[idx * 3 + 1] = static_cast<uint8_t>(std::round(comp_detail::to_srgb(mapped.y) * 255.0f));
            srgb[idx * 3 + 2] = static_cast<uint8_t>(std::round(comp_detail::to_srgb(mapped.z) * 255.0f));
        }
    }

    // 3. Fast Directional FXAA Anti-Aliasing on High-Contrast Edges
    if (cfg.fxaa && w >= 4 && h >= 4) {
        std::vector<uint8_t> aa = srgb;
        #pragma omp parallel for schedule(static)
        for (int y = 1; y < h - 1; ++y) {
            for (int x = 1; x < w - 1; ++x) {
                auto at = [&](int px, int py) -> size_t { return (static_cast<size_t>(py) * w + px) * 3; };
                size_t ci = at(x, y);
                float lM = comp_detail::luma_u8(srgb[ci], srgb[ci + 1], srgb[ci + 2]);
                size_t ni = at(x, y - 1), si = at(x, y + 1), wi = at(x - 1, y), ei = at(x + 1, y);
                float lN = comp_detail::luma_u8(srgb[ni], srgb[ni + 1], srgb[ni + 2]);
                float lS = comp_detail::luma_u8(srgb[si], srgb[si + 1], srgb[si + 2]);
                float lW = comp_detail::luma_u8(srgb[wi], srgb[wi + 1], srgb[wi + 2]);
                float lE = comp_detail::luma_u8(srgb[ei], srgb[ei + 1], srgb[ei + 2]);

                float lMin = std::min({lM, lN, lS, lW, lE});
                float lMax = std::max({lM, lN, lS, lW, lE});
                float range = lMax - lMin;
                if (range < std::max(0.05f, lMax * 0.14f)) continue;

                float dir_x = -((lN + lS) - 2.0f * lM);
                float dir_y =  ((lW + lE) - 2.0f * lM);
                float dlen = std::hypot(dir_x, dir_y);
                if (dlen < 1e-4f) continue;
                float sx = std::clamp(dir_x / dlen, -1.0f, 1.0f);
                float sy = std::clamp(dir_y / dlen, -1.0f, 1.0f);

                int px1 = std::clamp(static_cast<int>(std::round(x + sx)), 0, w - 1);
                int py1 = std::clamp(static_cast<int>(std::round(y + sy)), 0, h - 1);
                int px2 = std::clamp(static_cast<int>(std::round(x - sx)), 0, w - 1);
                int py2 = std::clamp(static_cast<int>(std::round(y - sy)), 0, h - 1);
                size_t i1 = at(px1, py1), i2 = at(px2, py2);

                for (int c = 0; c < 3; ++c) {
                    float blended = 0.50f * srgb[ci + c] + 0.25f * srgb[i1 + c] + 0.25f * srgb[i2 + c];
                    aa[ci + c] = static_cast<uint8_t>(std::clamp(std::round(blended), 0.0f, 255.0f));
                }
            }
        }
        srgb.swap(aa);
    }

    // 4. Optional 2.39:1 Cinema Scope Letterbox Bars
    if (cfg.cinema_bars && h >= 32) {
        int target_h = static_cast<int>(std::round(static_cast<float>(w) / 2.39f));
        if (target_h < h - 8) {
            int bar_h = (h - target_h) / 2;
            for (int y = 0; y < bar_h; ++y) {
                std::fill_n(&srgb[static_cast<size_t>(y) * w * 3], static_cast<size_t>(w) * 3, static_cast<uint8_t>(0));
                std::fill_n(&srgb[static_cast<size_t>(h - 1 - y) * w * 3], static_cast<size_t>(w) * 3, static_cast<uint8_t>(0));
            }
        }
    }

    return srgb;
}

// Smart 2x Edge-Aware Upscaler + Contrast-Adaptive Sharpening (CAS)
inline std::vector<Vec3> upscale_hdr_2x(const std::vector<Vec3>& src, int sw, int sh, int dw, int dh) {
    if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || src.size() < static_cast<size_t>(sw) * sh) return {};
    if (sw == dw && sh == dh) return src;
    std::vector<Vec3> out(static_cast<size_t>(dw) * dh);

    #pragma omp parallel for schedule(static)
    for (int y = 0; y < dh; ++y) {
        float sy = ((y + 0.5f) * static_cast<float>(sh) / static_cast<float>(dh)) - 0.5f;
        int y0 = std::clamp(static_cast<int>(std::floor(sy)), 0, sh - 1);
        int y1 = std::min(sh - 1, y0 + 1);
        float wy = std::clamp(sy - y0, 0.0f, 1.0f);
        // Subtle S-curve sharpening on interpolation weights
        wy = wy * wy * (3.0f - 2.0f * wy);
        for (int x = 0; x < dw; ++x) {
            float sx = ((x + 0.5f) * static_cast<float>(sw) / static_cast<float>(dw)) - 0.5f;
            int x0 = std::clamp(static_cast<int>(std::floor(sx)), 0, sw - 1);
            int x1 = std::min(sw - 1, x0 + 1);
            float wx = std::clamp(sx - x0, 0.0f, 1.0f);
            wx = wx * wx * (3.0f - 2.0f * wx);

            const Vec3& c00 = src[static_cast<size_t>(y0) * sw + x0];
            const Vec3& c10 = src[static_cast<size_t>(y0) * sw + x1];
            const Vec3& c01 = src[static_cast<size_t>(y1) * sw + x0];
            const Vec3& c11 = src[static_cast<size_t>(y1) * sw + x1];
            Vec3 base = lerp(lerp(c00, c10, wx), lerp(c01, c11, wx), wy);

            // Mild CAS unsharp boost bounded by local 2x2 neighborhood min/max (zero ringing)
            Vec3 avg4 = (c00 + c10 + c01 + c11) * 0.25f;
            Vec3 cmin = vmin(vmin(c00, c10), vmin(c01, c11));
            Vec3 cmax = vmax(vmax(c00, c10), vmax(c01, c11));
            Vec3 crisp = base + (base - avg4) * 0.35f;
            out[static_cast<size_t>(y) * dw + x] = {
                std::clamp(crisp.x, cmin.x, cmax.x),
                std::clamp(crisp.y, cmin.y, cmax.y),
                std::clamp(crisp.z, cmin.z, cmax.z)
            };
        }
    }
    return out;
}

} // namespace axm

#endif
