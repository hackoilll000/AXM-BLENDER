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
    float chromatic_aberration = 0.0f; // subtle radial lens dispersion [0..1]
    float temperature = 0.0f;          // warm (+1) / cool (-1) color balance
    float tint = 0.0f;                 // magenta (+1) / green (-1)
    float saturation = 1.04f;          // filmic saturation boost
    float contrast = 1.0f;
    bool fxaa = true;
    bool cinema_bars = false;
    bool aces_enabled = true;
};

namespace comp_detail {

inline Vec3 aces_map(const Vec3& x) {
    const float a = 2.51f, b = 0.03f, c = 2.43f, d = 0.59f, e = 0.14f;
    float rx = std::max(0.0f, x.x);
    float ry = std::max(0.0f, x.y);
    float rz = std::max(0.0f, x.z);
    return {
        std::clamp((rx * (a * rx + b)) / (rx * (c * rx + d) + e), 0.0f, 1.0f),
        std::clamp((ry * (a * ry + b)) / (ry * (c * ry + d) + e), 0.0f, 1.0f),
        std::clamp((rz * (a * rz + b)) / (rz * (c * rz + d) + e), 0.0f, 1.0f)
    };
}

inline const uint8_t* get_srgb_lut() {
    static const struct LutInit {
        uint8_t table[4096];
        LutInit() {
            for (int i = 0; i < 4096; ++i) {
                float c = static_cast<float>(i) / 4095.0f;
                float s = (c <= 0.0031308f) ? (12.92f * c) : (1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f);
                table[i] = static_cast<uint8_t>(std::clamp(std::round(s * 255.0f), 0.0f, 255.0f));
            }
        }
    } lut;
    return lut.table;
}

inline uint8_t to_srgb_u8(float c, const uint8_t* lut) {
    int idx = static_cast<int>(std::clamp(c, 0.0f, 1.0f) * 4095.0f + 0.5f);
    return lut[idx];
}

inline float luma_u8(uint8_t r, uint8_t g, uint8_t b) {
    return (0.299f * r + 0.587f * g + 0.114f * b) * (1.0f / 255.0f);
}

inline void kawase_downsample(const std::vector<Vec3>& src, int sw, int sh,
                              std::vector<Vec3>& dst, int dw, int dh) {
    dst.resize(static_cast<size_t>(dw) * dh);
    #pragma omp parallel for schedule(static) if(dh >= 32)
    for (int y = 0; y < dh; ++y) {
        int cy = std::min(sh - 1, y * 2);
        int ym = std::max(0, cy - 1);
        int yp = std::min(sh - 1, cy + 1);
        for (int x = 0; x < dw; ++x) {
            int cx = std::min(sw - 1, x * 2);
            int xm = std::max(0, cx - 1);
            int xp = std::min(sw - 1, cx + 1);
            Vec3 acc = src[static_cast<size_t>(cy) * sw + cx] * 4.0f
                     + src[static_cast<size_t>(ym) * sw + xm]
                     + src[static_cast<size_t>(ym) * sw + xp]
                     + src[static_cast<size_t>(yp) * sw + xm]
                     + src[static_cast<size_t>(yp) * sw + xp];
            dst[static_cast<size_t>(y) * dw + x] = acc * 0.125f;
        }
    }
}

inline void kawase_upsample_add(const std::vector<Vec3>& src, int sw, int sh,
                                std::vector<Vec3>& dst, int dw, int dh, float weight) {
    auto sample_s = [&](int x, int y) -> const Vec3& {
        return src[static_cast<size_t>(std::clamp(y, 0, sh - 1)) * sw + std::clamp(x, 0, sw - 1)];
    };
    #pragma omp parallel for schedule(static) if(dh >= 32)
    for (int y = 0; y < dh; ++y) {
        int sy = y / 2;
        for (int x = 0; x < dw; ++x) {
            int sx = x / 2;
            Vec3 acc = (sample_s(sx - 1, sy) + sample_s(sx + 1, sy) +
                        sample_s(sx, sy - 1) + sample_s(sx, sy + 1)) * 2.0f
                     + sample_s(sx - 1, sy - 1) + sample_s(sx + 1, sy - 1)
                     + sample_s(sx - 1, sy + 1) + sample_s(sx + 1, sy + 1);
            dst[static_cast<size_t>(y) * dw + x] += acc * (weight / 12.0f);
        }
    }
}

} // namespace comp_detail

// Hyper-Fast Dual-Kawase Quarter-Res Bloom -> Color Grade + ACES + Chromatic Aberration + Vignette + LUT sRGB -> FXAA -> Cinema Bars
inline std::vector<uint8_t> apply_aces_and_compositor(const std::vector<Vec3>& hdr_rgb, int w, int h,
                                                      const CompositorSettings& cfg = CompositorSettings{}) {
    size_t npix = static_cast<size_t>(w) * h;
    if (w <= 0 || h <= 0 || hdr_rgb.size() < npix) return {};

    // 1. Quarter-res Dual-Kawase Bloom pyramid on non-owning copy only when needed
    std::vector<Vec3> bloom_q;
    int qw = std::max(2, w / 4);
    int qh = std::max(2, h / 4);
    bool use_bloom = (cfg.bloom_strength > 1e-4f && w >= 16 && h >= 16);

    if (use_bloom) {
        int hw = std::max(4, w / 2), hh = std::max(4, h / 2);
        std::vector<Vec3> half_bright(static_cast<size_t>(hw) * hh);
        #pragma omp parallel for schedule(static)
        for (int by = 0; by < hh; ++by) {
            int sy0 = std::min(h - 1, by * 2), sy1 = std::min(h - 1, sy0 + 1);
            for (int bx = 0; bx < hw; ++bx) {
                int sx0 = std::min(w - 1, bx * 2), sx1 = std::min(w - 1, sx0 + 1);
                Vec3 avg = (hdr_rgb[static_cast<size_t>(sy0) * w + sx0] +
                            hdr_rgb[static_cast<size_t>(sy0) * w + sx1] +
                            hdr_rgb[static_cast<size_t>(sy1) * w + sx0] +
                            hdr_rgb[static_cast<size_t>(sy1) * w + sx1]) * (0.25f * cfg.exposure);
                if (!is_finite(avg)) { half_bright[static_cast<size_t>(by) * hw + bx] = {0, 0, 0}; continue; }
                float lum = 0.2126f * avg.x + 0.7152f * avg.y + 0.0722f * avg.z;
                if (lum > cfg.bloom_threshold) {
                    float excess = std::min(8.0f, (lum - cfg.bloom_threshold) / std::max(0.1f, lum));
                    half_bright[static_cast<size_t>(by) * hw + bx] = {
                        std::max(0.0f, avg.x * excess),
                        std::max(0.0f, avg.y * excess),
                        std::max(0.0f, avg.z * excess)
                    };
                } else {
                    half_bright[static_cast<size_t>(by) * hw + bx] = {0, 0, 0};
                }
            }
        }
        // Downsample 1/2 -> 1/4 -> 1/8 -> 1/16 and tent-upsample back into quarter-res buffer!
        std::vector<Vec3> e8, s16;
        int w8 = std::max(2, qw / 2), h8 = std::max(2, qh / 2);
        int w16 = std::max(2, w8 / 2), h16 = std::max(2, h8 / 2);
        comp_detail::kawase_downsample(half_bright, hw, hh, bloom_q, qw, qh);
        comp_detail::kawase_downsample(bloom_q, qw, qh, e8, w8, h8);
        comp_detail::kawase_downsample(e8, w8, h8, s16, w16, h16);
        comp_detail::kawase_upsample_add(s16, w16, h16, e8, w8, h8, 0.75f);
        comp_detail::kawase_upsample_add(e8, w8, h8, bloom_q, qw, qh, 0.65f);
    }

    // 2. Single Fused Pass: Exposure + Chromatic Aberration + White Balance + Grading + ACES + Vignette + LUT sRGB
    std::vector<uint8_t> srgb(npix * 3);
    const uint8_t* lut = comp_detail::get_srgb_lut();
    float inv_w = 1.0f / static_cast<float>(w);
    float inv_h = 1.0f / static_cast<float>(h);
    Vec3 wb_mul{
        1.0f + cfg.temperature * 0.14f + cfg.tint * 0.06f,
        1.0f - cfg.tint * 0.08f,
        1.0f - cfg.temperature * 0.14f + cfg.tint * 0.06f
    };
    bool has_ca = (cfg.chromatic_aberration > 1e-4f);
    bool has_grade = (std::fabs(cfg.saturation - 1.0f) > 1e-3f || std::fabs(cfg.contrast - 1.0f) > 1e-3f);
    bool has_vig = (cfg.vignette_strength > 1e-4f);

    struct XCompLut { float vx; int bx0; int bx1; float wx; };
    std::vector<XCompLut> x_lut(w);
    for (int x = 0; x < w; ++x) {
        float vx = (static_cast<float>(x) + 0.5f) * inv_w - 0.5f;
        float fx = std::max(0.0f, (static_cast<float>(x) + 0.5f) * (static_cast<float>(qw) * inv_w) - 0.5f);
        int bx0 = std::min(qw - 1, static_cast<int>(fx));
        int bx1 = std::min(qw - 1, bx0 + 1);
        float wx = std::clamp(fx - bx0, 0.0f, 1.0f);
        x_lut[x] = {vx, bx0, bx1, wx};
    }

    #pragma omp parallel for schedule(static)
    for (int y = 0; y < h; ++y) {
        float vy = (static_cast<float>(y) + 0.5f) * inv_h - 0.5f;
        float fy = std::max(0.0f, (static_cast<float>(y) + 0.5f) * (static_cast<float>(qh) * inv_h) - 0.5f);
        int by0 = std::min(qh - 1, static_cast<int>(fy));
        int by1 = std::min(qh - 1, by0 + 1);
        float wy = std::clamp(fy - by0, 0.0f, 1.0f);
        size_t row_off = static_cast<size_t>(y) * w;
        const Vec3* b_row0 = use_bloom ? &bloom_q[static_cast<size_t>(by0) * qw] : nullptr;
        const Vec3* b_row1 = use_bloom ? &bloom_q[static_cast<size_t>(by1) * qw] : nullptr;

        for (int x = 0; x < w; ++x) {
            const auto& xl = x_lut[x];
            size_t idx = row_off + x;
            Vec3 c = hdr_rgb[idx];
            if (has_ca) {
                float dx_ca = xl.vx * cfg.chromatic_aberration * 4.0f;
                float dy_ca = vy * cfg.chromatic_aberration * 4.0f;
                int rx = std::clamp(static_cast<int>(x + dx_ca), 0, w - 1);
                int ry = std::clamp(static_cast<int>(y + dy_ca), 0, h - 1);
                int bx = std::clamp(static_cast<int>(x - dx_ca), 0, w - 1);
                int by = std::clamp(static_cast<int>(y - dy_ca), 0, h - 1);
                c.x = hdr_rgb[static_cast<size_t>(ry) * w + rx].x;
                c.z = hdr_rgb[static_cast<size_t>(by) * w + bx].z;
            }
            c *= cfg.exposure;
            c = {std::max(0.0f, c.x), std::max(0.0f, c.y), std::max(0.0f, c.z)};

            if (use_bloom) {
                const Vec3& g00 = b_row0[xl.bx0];
                const Vec3& g10 = b_row0[xl.bx1];
                const Vec3& g01 = b_row1[xl.bx0];
                const Vec3& g11 = b_row1[xl.bx1];
                Vec3 top = g00 + (g10 - g00) * xl.wx;
                Vec3 bot = g01 + (g11 - g01) * xl.wx;
                c += (top + (bot - top) * wy) * cfg.bloom_strength;
            }

            c *= wb_mul;
            Vec3 mapped = cfg.aces_enabled ? comp_detail::aces_map(c) : clamp01(c);
            if (has_grade) {
                float luma = 0.2126f * mapped.x + 0.7152f * mapped.y + 0.0722f * mapped.z;
                mapped = clamp01(lerp(Vec3(luma, luma, luma), mapped, cfg.saturation));
                mapped = clamp01((mapped - Vec3(0.5f, 0.5f, 0.5f)) * cfg.contrast + Vec3(0.5f, 0.5f, 0.5f));
            }
            if (has_vig) {
                float r2 = xl.vx * xl.vx + vy * vy;
                float vig = std::clamp(1.0f - r2 * (cfg.vignette_strength * 2.2f), 0.35f, 1.0f);
                mapped *= vig;
            }
            srgb[idx * 3 + 0] = comp_detail::to_srgb_u8(mapped.x, lut);
            srgb[idx * 3 + 1] = comp_detail::to_srgb_u8(mapped.y, lut);
            srgb[idx * 3 + 2] = comp_detail::to_srgb_u8(mapped.z, lut);
        }
    }

    // 3. Fast Integer Directional FXAA Anti-Aliasing on High-Contrast Edges
    if (cfg.fxaa && w >= 4 && h >= 4) {
        std::vector<uint8_t> aa(srgb.size());
        std::memcpy(&aa[0], &srgb[0], static_cast<size_t>(w) * 3);
        std::memcpy(&aa[static_cast<size_t>(h - 1) * w * 3], &srgb[static_cast<size_t>(h - 1) * w * 3], static_cast<size_t>(w) * 3);
        auto luma_i = [](uint8_t r, uint8_t g, uint8_t b) -> int {
            return (static_cast<int>(r) * 77 + static_cast<int>(g) * 150 + static_cast<int>(b) * 29) >> 8;
        };
        int row_stride = w * 3;
        #pragma omp parallel for schedule(static)
        for (int y = 1; y < h - 1; ++y) {
            size_t row_base = static_cast<size_t>(y) * row_stride;
            aa[row_base + 0] = srgb[row_base + 0];
            aa[row_base + 1] = srgb[row_base + 1];
            aa[row_base + 2] = srgb[row_base + 2];
            size_t last_px = row_base + static_cast<size_t>(w - 1) * 3;
            aa[last_px + 0] = srgb[last_px + 0];
            aa[last_px + 1] = srgb[last_px + 1];
            aa[last_px + 2] = srgb[last_px + 2];

            for (int x = 1; x < w - 1; ++x) {
                size_t ci = row_base + static_cast<size_t>(x) * 3;
                int lM = luma_i(srgb[ci], srgb[ci + 1], srgb[ci + 2]);
                size_t ni = ci - row_stride;
                size_t si = ci + row_stride;
                int lN = luma_i(srgb[ni], srgb[ni + 1], srgb[ni + 2]);
                int lS = luma_i(srgb[si], srgb[si + 1], srgb[si + 2]);
                int lW = luma_i(srgb[ci - 3], srgb[ci - 2], srgb[ci - 1]);
                int lE = luma_i(srgb[ci + 3], srgb[ci + 4], srgb[ci + 5]);

                int lMin = std::min({lM, lN, lS, lW, lE});
                int lMax = std::max({lM, lN, lS, lW, lE});
                int range = lMax - lMin;
                int thresh = std::max(14, (lMax * 37) >> 8);
                if (range < thresh) {
                    aa[ci + 0] = srgb[ci + 0];
                    aa[ci + 1] = srgb[ci + 1];
                    aa[ci + 2] = srgb[ci + 2];
                    continue;
                }

                int dx = -((lN + lS) - 2 * lM);
                int dy =  ((lW + lE) - 2 * lM);
                int adx = std::abs(dx), ady = std::abs(dy);
                int sx = (adx * 2 > ady) ? ((dx > 0) ? 1 : -1) : 0;
                int sy = (ady * 2 > adx) ? ((dy > 0) ? 1 : -1) : 0;
                int off = sy * row_stride + sx * 3;
                size_t i1 = ci + off;
                size_t i2 = ci - off;

                aa[ci + 0] = static_cast<uint8_t>((srgb[ci + 0] * 2 + srgb[i1 + 0] + srgb[i2 + 0] + 2) >> 2);
                aa[ci + 1] = static_cast<uint8_t>((srgb[ci + 1] * 2 + srgb[i1 + 1] + srgb[i2 + 1] + 2) >> 2);
                aa[ci + 2] = static_cast<uint8_t>((srgb[ci + 2] * 2 + srgb[i1 + 2] + srgb[i2 + 2] + 2) >> 2);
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

    struct XUpLut { int x0; int x1; float wx; };
    std::vector<XUpLut> x_lut(dw);
    float sx_scale = static_cast<float>(sw) / static_cast<float>(dw);
    float sy_scale = static_cast<float>(sh) / static_cast<float>(dh);
    for (int x = 0; x < dw; ++x) {
        float sx = std::max(0.0f, (x + 0.5f) * sx_scale - 0.5f);
        int x0 = std::min(sw - 1, static_cast<int>(sx));
        int x1 = std::min(sw - 1, x0 + 1);
        float wx = std::clamp(sx - x0, 0.0f, 1.0f);
        wx = wx * wx * (3.0f - 2.0f * wx);
        x_lut[x] = {x0, x1, wx};
    }

    #pragma omp parallel for schedule(static)
    for (int y = 0; y < dh; ++y) {
        float sy = std::max(0.0f, (y + 0.5f) * sy_scale - 0.5f);
        int y0 = std::min(sh - 1, static_cast<int>(sy));
        int y1 = std::min(sh - 1, y0 + 1);
        float wy = std::clamp(sy - y0, 0.0f, 1.0f);
        wy = wy * wy * (3.0f - 2.0f * wy);
        const Vec3* r0 = &src[static_cast<size_t>(y0) * sw];
        const Vec3* r1 = &src[static_cast<size_t>(y1) * sw];
        Vec3* dst_row = &out[static_cast<size_t>(y) * dw];

        for (int x = 0; x < dw; ++x) {
            const auto& xl = x_lut[x];
            const Vec3& c00 = r0[xl.x0];
            const Vec3& c10 = r0[xl.x1];
            const Vec3& c01 = r1[xl.x0];
            const Vec3& c11 = r1[xl.x1];
            Vec3 top = c00 + (c10 - c00) * xl.wx;
            Vec3 bot = c01 + (c11 - c01) * xl.wx;
            Vec3 base = top + (bot - top) * wy;

            Vec3 avg4 = (c00 + c10 + c01 + c11) * 0.25f;
            Vec3 cmin = vmin(vmin(c00, c10), vmin(c01, c11));
            Vec3 cmax = vmax(vmax(c00, c10), vmax(c01, c11));
            Vec3 crisp = base + (base - avg4) * 0.35f;
            dst_row[x] = {
                std::clamp(crisp.x, cmin.x, cmax.x),
                std::clamp(crisp.y, cmin.y, cmax.y),
                std::clamp(crisp.z, cmin.z, cmax.z)
            };
        }
    }
    return out;
}

// Fused 2x Edge-Aware CAS Upscaler + Dual-Kawase Bloom + ACES + LUT sRGB + Integer FXAA (zero intermediate 1080p Vec3 allocation)
inline std::vector<uint8_t> apply_aces_and_compositor_upscaled(const std::vector<Vec3>& src_hdr,
                                                                int sw, int sh, int dw, int dh,
                                                                const CompositorSettings& cfg = CompositorSettings{}) {
    if (sw == dw && sh == dh) return apply_aces_and_compositor(src_hdr, dw, dh, cfg);
    if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || src_hdr.size() < static_cast<size_t>(sw) * sh) return {};

    // 1. Dual-Kawase Bloom directly from internal resolution (sw x sh) -> half of sw x sh
    std::vector<Vec3> bloom_q;
    int qw = std::max(2, sw / 2);
    int qh = std::max(2, sh / 2);
    bool use_bloom = (cfg.bloom_strength > 1e-4f && sw >= 16 && sh >= 16);

    if (use_bloom) {
        std::vector<Vec3> bright(static_cast<size_t>(sw) * sh);
        #pragma omp parallel for schedule(static)
        for (size_t i = 0; i < static_cast<size_t>(sw) * sh; ++i) {
            Vec3 avg = src_hdr[i] * cfg.exposure;
            if (!is_finite(avg)) { bright[i] = {0, 0, 0}; continue; }
            float lum = 0.2126f * avg.x + 0.7152f * avg.y + 0.0722f * avg.z;
            if (lum > cfg.bloom_threshold) {
                float excess = std::min(8.0f, (lum - cfg.bloom_threshold) / std::max(0.1f, lum));
                bright[i] = {std::max(0.0f, avg.x * excess), std::max(0.0f, avg.y * excess), std::max(0.0f, avg.z * excess)};
            } else {
                bright[i] = {0, 0, 0};
            }
        }
        std::vector<Vec3> e8, s16;
        int w8 = std::max(2, qw / 2), h8 = std::max(2, qh / 2);
        int w16 = std::max(2, w8 / 2), h16 = std::max(2, h8 / 2);
        comp_detail::kawase_downsample(bright, sw, sh, bloom_q, qw, qh);
        comp_detail::kawase_downsample(bloom_q, qw, qh, e8, w8, h8);
        comp_detail::kawase_downsample(e8, w8, h8, s16, w16, h16);
        comp_detail::kawase_upsample_add(s16, w16, h16, e8, w8, h8, 0.75f);
        comp_detail::kawase_upsample_add(e8, w8, h8, bloom_q, qw, qh, 0.65f);
    }

    // 2. Single Fused Pass: 2x CAS Upscale + Bloom + White Balance + ACES + Grade + Vignette + LUT sRGB
    size_t npix = static_cast<size_t>(dw) * dh;
    std::vector<uint8_t> srgb(npix * 3);
    const uint8_t* lut = comp_detail::get_srgb_lut();
    float inv_dw = 1.0f / static_cast<float>(dw);
    float inv_dh = 1.0f / static_cast<float>(dh);
    float sx_scale = static_cast<float>(sw) * inv_dw;
    float sy_scale = static_cast<float>(sh) * inv_dh;
    Vec3 wb_mul{
        1.0f + cfg.temperature * 0.14f + cfg.tint * 0.06f,
        1.0f - cfg.tint * 0.08f,
        1.0f - cfg.temperature * 0.14f + cfg.tint * 0.06f
    };
    bool has_ca = (cfg.chromatic_aberration > 1e-4f);
    bool has_grade = (std::fabs(cfg.saturation - 1.0f) > 1e-3f || std::fabs(cfg.contrast - 1.0f) > 1e-3f);
    bool has_vig = (cfg.vignette_strength > 1e-4f);

    if (dw == sw * 2 && dh == sh * 2 && !has_ca) {
        // Specialized 2x2 Quad Upscale Path: loads 4 HDR texels & 4 bloom texels ONCE per 4 output pixels!
        // Smoothstep(0.25) = 0.15625f, Smoothstep(0.75) = 0.84375f
        constexpr float W_LO = 0.15625f;
        constexpr float W_HI = 0.84375f;
        #pragma omp parallel for schedule(static)
        for (int sy_i = 0; sy_i < sh; ++sy_i) {
            int y_even = sy_i * 2;
            int y_odd = y_even + 1;
            int y0_m = std::max(0, sy_i - 1);
            int y1_p = std::min(sh - 1, sy_i + 1);
            const Vec3* r_cur = &src_hdr[static_cast<size_t>(sy_i) * sw];
            const Vec3* r_prv = &src_hdr[static_cast<size_t>(y0_m) * sw];
            const Vec3* r_nxt = &src_hdr[static_cast<size_t>(y1_p) * sw];

            int by_i = std::min(qh - 1, sy_i / 2);
            const Vec3* br_c = use_bloom ? &bloom_q[static_cast<size_t>(by_i) * qw] : nullptr;

            uint8_t* dst0 = &srgb[static_cast<size_t>(y_even) * dw * 3];
            uint8_t* dst1 = &srgb[static_cast<size_t>(y_odd) * dw * 3];

            float vy0 = (static_cast<float>(y_even) + 0.5f) * inv_dh - 0.5f;
            float vy1 = (static_cast<float>(y_odd) + 0.5f) * inv_dh - 0.5f;
            float vy0_sq = vy0 * vy0, vy1_sq = vy1 * vy1;

            auto emit_px = [&](uint8_t* out_p, Vec3 c, const Vec3& cmin, const Vec3& cmax,
                               const Vec3& avg4, const Vec3& glow, float vx, float vy_sq) {
                Vec3 crisp = c + (c - avg4) * 0.35f;
                c = {
                    std::clamp(crisp.x, cmin.x, cmax.x),
                    std::clamp(crisp.y, cmin.y, cmax.y),
                    std::clamp(crisp.z, cmin.z, cmax.z)
                };
                c *= cfg.exposure;
                c = {std::max(0.0f, c.x), std::max(0.0f, c.y), std::max(0.0f, c.z)};
                if (use_bloom) c += glow;
                c *= wb_mul;
                Vec3 mapped = cfg.aces_enabled ? comp_detail::aces_map(c) : clamp01(c);
                if (has_grade) {
                    float luma = 0.2126f * mapped.x + 0.7152f * mapped.y + 0.0722f * mapped.z;
                    mapped = clamp01(lerp(Vec3(luma, luma, luma), mapped, cfg.saturation));
                    mapped = clamp01((mapped - Vec3(0.5f, 0.5f, 0.5f)) * cfg.contrast + Vec3(0.5f, 0.5f, 0.5f));
                }
                if (has_vig) {
                    float r2 = vx * vx + vy_sq;
                    float vig = std::clamp(1.0f - r2 * (cfg.vignette_strength * 2.2f), 0.35f, 1.0f);
                    mapped *= vig;
                }
                out_p[0] = comp_detail::to_srgb_u8(mapped.x, lut);
                out_p[1] = comp_detail::to_srgb_u8(mapped.y, lut);
                out_p[2] = comp_detail::to_srgb_u8(mapped.z, lut);
            };

            for (int sx_i = 0; sx_i < sw; ++sx_i) {
                int xm = std::max(0, sx_i - 1);
                int xp = std::min(sw - 1, sx_i + 1);
                const Vec3& C = r_cur[sx_i];
                const Vec3& L = r_cur[xm];
                const Vec3& R = r_cur[xp];
                const Vec3& U = r_prv[sx_i];
                const Vec3& D = r_nxt[sx_i];

                // Shared min/max envelope + bloom over the 2x2 sub-quad
                Vec3 cmin = vmin(vmin(C, vmin(L, R)), vmin(U, D));
                Vec3 cmax = vmax(vmax(C, vmax(L, R)), vmax(U, D));
                Vec3 avg4 = (C * 4.0f + L + R + U + D) * 0.125f;
                Vec3 glow = use_bloom ? (br_c[std::min(qw - 1, sx_i / 2)] * cfg.bloom_strength) : Vec3(0, 0, 0);

                // Smooth bilinear 4 sub-pixels around C: (x*2, x*2+1) x (y*2, y*2+1)
                Vec3 row_u = U * W_LO + C * (1.0f - W_LO);
                Vec3 row_d = D * W_LO + C * (1.0f - W_LO);
                Vec3 c_tl = L * W_LO + C * (1.0f - W_LO);
                Vec3 c_tr = R * W_LO + C * (1.0f - W_LO);

                Vec3 q00 = (c_tl + row_u) * 0.5f;
                Vec3 q10 = (c_tr + row_u) * 0.5f;
                Vec3 q01 = (c_tl + row_d) * 0.5f;
                Vec3 q11 = (c_tr + row_d) * 0.5f;
                (void)W_HI;

                int x_even = sx_i * 2;
                float vx0 = (static_cast<float>(x_even) + 0.5f) * inv_dw - 0.5f;
                float vx1 = (static_cast<float>(x_even + 1) + 0.5f) * inv_dw - 0.5f;

                emit_px(&dst0[x_even * 3],     q00, cmin, cmax, avg4, glow, vx0, vy0_sq);
                emit_px(&dst0[(x_even + 1) * 3], q10, cmin, cmax, avg4, glow, vx1, vy0_sq);
                emit_px(&dst1[x_even * 3],     q01, cmin, cmax, avg4, glow, vx0, vy1_sq);
                emit_px(&dst1[(x_even + 1) * 3], q11, cmin, cmax, avg4, glow, vx1, vy1_sq);
            }
        }
    } else {
        struct XFuseLut { float vx; int x0; int x1; float wx; int bx0; int bx1; float bwx; };
        std::vector<XFuseLut> x_lut(dw);
        for (int x = 0; x < dw; ++x) {
            float vx = (static_cast<float>(x) + 0.5f) * inv_dw - 0.5f;
            float sx = std::max(0.0f, (x + 0.5f) * sx_scale - 0.5f);
            int x0 = std::min(sw - 1, static_cast<int>(sx));
            int x1 = std::min(sw - 1, x0 + 1);
            float wx = std::clamp(sx - x0, 0.0f, 1.0f);
            wx = wx * wx * (3.0f - 2.0f * wx);

            float fx = std::max(0.0f, (x + 0.5f) * (static_cast<float>(qw) * inv_dw) - 0.5f);
            int bx0 = std::min(qw - 1, static_cast<int>(fx));
            int bx1 = std::min(qw - 1, bx0 + 1);
            float bwx = std::clamp(fx - bx0, 0.0f, 1.0f);
            x_lut[x] = {vx, x0, x1, wx, bx0, bx1, bwx};
        }

        #pragma omp parallel for schedule(static)
        for (int y = 0; y < dh; ++y) {
            float vy = (static_cast<float>(y) + 0.5f) * inv_dh - 0.5f;
            float sy = std::max(0.0f, (y + 0.5f) * sy_scale - 0.5f);
            int y0 = std::min(sh - 1, static_cast<int>(sy));
            int y1 = std::min(sh - 1, y0 + 1);
            float wy = std::clamp(sy - y0, 0.0f, 1.0f);
            wy = wy * wy * (3.0f - 2.0f * wy);

            float fy = std::max(0.0f, (y + 0.5f) * (static_cast<float>(qh) * inv_dh) - 0.5f);
            int by0 = std::min(qh - 1, static_cast<int>(fy));
            int by1 = std::min(qh - 1, by0 + 1);
            float bwy = std::clamp(fy - by0, 0.0f, 1.0f);

            const Vec3* r0 = &src_hdr[static_cast<size_t>(y0) * sw];
            const Vec3* r1 = &src_hdr[static_cast<size_t>(y1) * sw];
            const Vec3* br0 = use_bloom ? &bloom_q[static_cast<size_t>(by0) * qw] : nullptr;
            const Vec3* br1 = use_bloom ? &bloom_q[static_cast<size_t>(by1) * qw] : nullptr;
            uint8_t* dst_row = &srgb[static_cast<size_t>(y) * dw * 3];

            for (int x = 0; x < dw; ++x) {
                const auto& xl = x_lut[x];
                const Vec3& c00 = r0[xl.x0];
                const Vec3& c10 = r0[xl.x1];
                const Vec3& c01 = r1[xl.x0];
                const Vec3& c11 = r1[xl.x1];
                Vec3 top = c00 + (c10 - c00) * xl.wx;
                Vec3 bot = c01 + (c11 - c01) * xl.wx;
                Vec3 base = top + (bot - top) * wy;
                Vec3 avg4 = (c00 + c10 + c01 + c11) * 0.25f;
                Vec3 cmin = vmin(vmin(c00, c10), vmin(c01, c11));
                Vec3 cmax = vmax(vmax(c00, c10), vmax(c01, c11));
                Vec3 crisp = base + (base - avg4) * 0.35f;
                Vec3 c{
                    std::clamp(crisp.x, cmin.x, cmax.x),
                    std::clamp(crisp.y, cmin.y, cmax.y),
                    std::clamp(crisp.z, cmin.z, cmax.z)
                };

                if (has_ca) {
                    float dx_ca = xl.vx * cfg.chromatic_aberration * 2.0f;
                    float dy_ca = vy * cfg.chromatic_aberration * 2.0f;
                    int rx = std::clamp(static_cast<int>(xl.x0 + dx_ca), 0, sw - 1);
                    int ry = std::clamp(static_cast<int>(y0 + dy_ca), 0, sh - 1);
                    int bx = std::clamp(static_cast<int>(xl.x0 - dx_ca), 0, sw - 1);
                    int by = std::clamp(static_cast<int>(y0 - dy_ca), 0, sh - 1);
                    c.x = src_hdr[static_cast<size_t>(ry) * sw + rx].x;
                    c.z = src_hdr[static_cast<size_t>(by) * sw + bx].z;
                }
                c *= cfg.exposure;
                c = {std::max(0.0f, c.x), std::max(0.0f, c.y), std::max(0.0f, c.z)};

                if (use_bloom) {
                    const Vec3& g00 = br0[xl.bx0];
                    const Vec3& g10 = br0[xl.bx1];
                    const Vec3& g01 = br1[xl.bx0];
                    const Vec3& g11 = br1[xl.bx1];
                    Vec3 bt = g00 + (g10 - g00) * xl.bwx;
                    Vec3 bb = g01 + (g11 - g01) * xl.bwx;
                    c += (bt + (bb - bt) * bwy) * cfg.bloom_strength;
                }

                c *= wb_mul;
                Vec3 mapped = cfg.aces_enabled ? comp_detail::aces_map(c) : clamp01(c);
                if (has_grade) {
                    float luma = 0.2126f * mapped.x + 0.7152f * mapped.y + 0.0722f * mapped.z;
                    mapped = clamp01(lerp(Vec3(luma, luma, luma), mapped, cfg.saturation));
                    mapped = clamp01((mapped - Vec3(0.5f, 0.5f, 0.5f)) * cfg.contrast + Vec3(0.5f, 0.5f, 0.5f));
                }
                if (has_vig) {
                    float r2 = xl.vx * xl.vx + vy * vy;
                    float vig = std::clamp(1.0f - r2 * (cfg.vignette_strength * 2.2f), 0.35f, 1.0f);
                    mapped *= vig;
                }
                dst_row[x * 3 + 0] = comp_detail::to_srgb_u8(mapped.x, lut);
                dst_row[x * 3 + 1] = comp_detail::to_srgb_u8(mapped.y, lut);
                dst_row[x * 3 + 2] = comp_detail::to_srgb_u8(mapped.z, lut);
            }
        }
    }

    // 3. Fast Multiply-Free Directional FXAA Anti-Aliasing
    if (cfg.fxaa && dw >= 4 && dh >= 4) {
        std::vector<uint8_t> aa(srgb.size());
        int row_stride = dw * 3;
        std::memcpy(&aa[0], &srgb[0], row_stride);
        std::memcpy(&aa[static_cast<size_t>(dh - 1) * row_stride], &srgb[static_cast<size_t>(dh - 1) * row_stride], row_stride);
        auto luma_fast = [](const uint8_t* p) -> int {
            return (static_cast<int>(p[0]) + (static_cast<int>(p[1]) << 1) + static_cast<int>(p[2])) >> 2;
        };
        #pragma omp parallel for schedule(static)
        for (int y = 1; y < dh - 1; ++y) {
            size_t row_base = static_cast<size_t>(y) * row_stride;
            aa[row_base + 0] = srgb[row_base + 0];
            aa[row_base + 1] = srgb[row_base + 1];
            aa[row_base + 2] = srgb[row_base + 2];
            size_t last_px = row_base + static_cast<size_t>(dw - 1) * 3;
            aa[last_px + 0] = srgb[last_px + 0];
            aa[last_px + 1] = srgb[last_px + 1];
            aa[last_px + 2] = srgb[last_px + 2];

            for (int x = 1; x < dw - 1; ++x) {
                size_t ci = row_base + static_cast<size_t>(x) * 3;
                int lM = luma_fast(&srgb[ci]);
                int lN = luma_fast(&srgb[ci - row_stride]);
                int lS = luma_fast(&srgb[ci + row_stride]);
                int lW = luma_fast(&srgb[ci - 3]);
                int lE = luma_fast(&srgb[ci + 3]);

                int lMin = std::min({lM, lN, lS, lW, lE});
                int lMax = std::max({lM, lN, lS, lW, lE});
                int range = lMax - lMin;
                if (range < std::max(14, (lMax * 37) >> 8)) {
                    aa[ci + 0] = srgb[ci + 0];
                    aa[ci + 1] = srgb[ci + 1];
                    aa[ci + 2] = srgb[ci + 2];
                    continue;
                }

                int dx = -((lN + lS) - 2 * lM);
                int dy =  ((lW + lE) - 2 * lM);
                int adx = std::abs(dx), ady = std::abs(dy);
                int sx = (adx * 2 > ady) ? ((dx > 0) ? 1 : -1) : 0;
                int sy = (ady * 2 > adx) ? ((dy > 0) ? 1 : -1) : 0;
                int off = sy * row_stride + sx * 3;
                size_t i1 = ci + off;
                size_t i2 = ci - off;

                aa[ci + 0] = static_cast<uint8_t>((srgb[ci + 0] * 2 + srgb[i1 + 0] + srgb[i2 + 0] + 2) >> 2);
                aa[ci + 1] = static_cast<uint8_t>((srgb[ci + 1] * 2 + srgb[i1 + 1] + srgb[i2 + 1] + 2) >> 2);
                aa[ci + 2] = static_cast<uint8_t>((srgb[ci + 2] * 2 + srgb[i1 + 2] + srgb[i2 + 2] + 2) >> 2);
            }
        }
        srgb.swap(aa);
    }

    // 4. Optional 2.39:1 Cinema Scope Letterbox Bars
    if (cfg.cinema_bars && dh >= 32) {
        int target_h = static_cast<int>(std::round(static_cast<float>(dw) / 2.39f));
        if (target_h < dh - 8) {
            int bar_h = (dh - target_h) / 2;
            for (int y = 0; y < bar_h; ++y) {
                std::fill_n(&srgb[static_cast<size_t>(y) * dw * 3], static_cast<size_t>(dw) * 3, static_cast<uint8_t>(0));
                std::fill_n(&srgb[static_cast<size_t>(dh - 1 - y) * dw * 3], static_cast<size_t>(dw) * 3, static_cast<uint8_t>(0));
            }
        }
    }

    return srgb;
}

} // namespace axm

#endif
