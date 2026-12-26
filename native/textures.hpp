#ifndef AXM_TEXTURES_HPP
#define AXM_TEXTURES_HPP

#include "math3d.hpp"
#include <string>
#include <vector>
#include <unordered_map>
#include <cmath>
#include <algorithm>

#ifndef STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_ONLY_JPEG
#define STBI_ONLY_BMP
#define STBI_ONLY_TGA
#define STBI_ONLY_HDR
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#endif

namespace axm {

struct TextureImage {
    int width = 0;
    int height = 0;
    int channels = 0;
    bool is_hdr = false;
    std::vector<float> rgba; // linear float RGBA (size = width * height * 4)

    bool valid() const { return width > 0 && height > 0 && !rgba.empty(); }

    Vec4 sample_bilinear(float u, float v) const {
        if (!valid()) return {1.0f, 1.0f, 1.0f, 1.0f};
        u = u - std::floor(u);
        v = v - std::floor(v);
        float fx = u * static_cast<float>(width) - 0.5f;
        float fy = (1.0f - v) * static_cast<float>(height) - 0.5f;
        int x0 = static_cast<int>(std::floor(fx));
        int y0 = static_cast<int>(std::floor(fy));
        float tx = fx - x0, ty = fy - y0;

        auto wrap_x = [&](int x) { int r = x % width; return r < 0 ? r + width : r; };
        auto wrap_y = [&](int y) { int r = y % height; return r < 0 ? r + height : r; };

        auto at = [&](int x, int y) -> Vec4 {
            size_t i = (static_cast<size_t>(wrap_y(y)) * width + wrap_x(x)) * 4;
            return {rgba[i], rgba[i + 1], rgba[i + 2], rgba[i + 3]};
        };

        Vec4 c00 = at(x0, y0);
        Vec4 c10 = at(x0 + 1, y0);
        Vec4 c01 = at(x0, y0 + 1);
        Vec4 c11 = at(x0 + 1, y0 + 1);

        Vec4 top = {
            c00.x + (c10.x - c00.x) * tx,
            c00.y + (c10.y - c00.y) * tx,
            c00.z + (c10.z - c00.z) * tx,
            c00.w + (c10.w - c00.w) * tx
        };
        Vec4 bot = {
            c01.x + (c11.x - c01.x) * tx,
            c01.y + (c11.y - c01.y) * tx,
            c01.z + (c11.z - c01.z) * tx,
            c01.w + (c11.w - c01.w) * tx
        };
        return {
            top.x + (bot.x - top.x) * ty,
            top.y + (bot.y - top.y) * ty,
            top.z + (bot.z - top.z) * ty,
            top.w + (bot.w - top.w) * ty
        };
    }

    Vec3 sample_equirect(const Vec3& d) const {
        if (!valid()) return {0, 0, 0};
        Vec3 nd = normalize(d);
        float u = static_cast<float>(std::atan2(nd.z, nd.x) / (2.0 * PI) + 0.5);
        float v = static_cast<float>(std::acos(std::clamp(nd.y, -1.0f, 1.0f)) / PI);
        Vec4 c = sample_bilinear(u, 1.0f - v);
        return {c.x, c.y, c.z};
    }
};

inline float srgb_to_linear_tex(float c) {
    c = std::clamp(c, 0.0f, 1.0f);
    return (c <= 0.04045f) ? (c / 12.92f) : std::pow((c + 0.055f) / 1.055f, 2.4f);
}

class TextureCache {
public:
    std::unordered_map<std::string, TextureImage> textures;

    const TextureImage* load(const std::string& path, bool is_srgb = true) {
        if (path.empty()) return nullptr;
        std::string key = path + (is_srgb ? "|srgb" : "|lin");
        auto it = textures.find(key);
        if (it != textures.end()) return it->second.valid() ? &it->second : nullptr;

        TextureImage img;
        if (stbi_is_hdr(path.c_str())) {
            int w = 0, h = 0, ch = 0;
            float* data = stbi_loadf(path.c_str(), &w, &h, &ch, 4);
            if (data) {
                img.width = w; img.height = h; img.channels = 4; img.is_hdr = true;
                img.rgba.assign(data, data + static_cast<size_t>(w) * h * 4);
                stbi_image_free(data);
            }
        } else {
            int w = 0, h = 0, ch = 0;
            unsigned char* data = stbi_load(path.c_str(), &w, &h, &ch, 4);
            if (data) {
                img.width = w; img.height = h; img.channels = 4; img.is_hdr = false;
                size_t npx = static_cast<size_t>(w) * h;
                img.rgba.resize(npx * 4);
                for (size_t i = 0; i < npx; ++i) {
                    float r = data[i * 4 + 0] / 255.0f;
                    float g = data[i * 4 + 1] / 255.0f;
                    float b = data[i * 4 + 2] / 255.0f;
                    float a = data[i * 4 + 3] / 255.0f;
                    img.rgba[i * 4 + 0] = is_srgb ? srgb_to_linear_tex(r) : r;
                    img.rgba[i * 4 + 1] = is_srgb ? srgb_to_linear_tex(g) : g;
                    img.rgba[i * 4 + 2] = is_srgb ? srgb_to_linear_tex(b) : b;
                    img.rgba[i * 4 + 3] = a;
                }
                stbi_image_free(data);
            }
        }

        auto inserted = textures.emplace(key, std::move(img)).first;
        return inserted->second.valid() ? &inserted->second : nullptr;
    }

    const TextureImage* find(const std::string& path, bool is_srgb = true) const {
        if (path.empty()) return nullptr;
        std::string key = path + (is_srgb ? "|srgb" : "|lin");
        auto it = textures.find(key);
        if (it != textures.end() && it->second.valid()) return &it->second;
        return nullptr;
    }
};

} // namespace axm

#endif
