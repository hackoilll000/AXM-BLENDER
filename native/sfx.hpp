#ifndef AXM_SFX_HPP
#define AXM_SFX_HPP

#include "math3d.hpp"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
#include <algorithm>

namespace axm {

template <typename SceneT>
inline bool synthesise_physics_sfx_wav(const SceneT& sc, const std::string& out_wav_path, float duration_sec) {
    constexpr int SAMPLE_RATE = 44100;
    float dur = std::max(0.25f, duration_sec);
    size_t num_samples = static_cast<size_t>(std::ceil(dur * SAMPLE_RATE));
    if (num_samples == 0) return false;

    std::vector<float> buf(num_samples, 0.0f);

    // Subtle studio room tone floor (prevents harsh digital silence cuts)
    uint32_t rng = 0x9E3779B9u;
    auto next_noise = [&]() -> float {
        rng = rng * 1664525u + 1013904223u;
        return (static_cast<int32_t>(rng) / 2147483648.0f);
    };
    for (size_t i = 0; i < num_samples; ++i) {
        buf[i] = next_noise() * 0.002f;
    }

    // Synthesize procedural rigid-body thuds + crystal/metallic shatter bursts from impact events
    float time_scale = (sc.duration_sec > 1e-4f) ? (dur / sc.duration_sec) : 1.0f;
    for (size_t ei = 0; ei < sc.impact_events.size(); ++ei) {
        const auto& ev = sc.impact_events[ei];
        float mapped_t = ev.time_sec * time_scale;
        if (mapped_t < 0.0f || mapped_t >= dur) continue;
        size_t s0 = static_cast<size_t>(mapped_t * SAMPLE_RATE);
        float amp = std::clamp(ev.impact_speed / 22.0f, 0.12f, 0.95f);

        // Low-frequency sub-bass body thud (72 Hz -> 32 Hz exponential pitch drop)
        size_t thud_len = std::min<size_t>(num_samples - s0, static_cast<size_t>(0.32f * SAMPLE_RATE));
        float phase = 0.0f;
        for (size_t k = 0; k < thud_len; ++k) {
            float t = static_cast<float>(k) / SAMPLE_RATE;
            float env = std::exp(-t * 14.0f) * (1.0f - std::exp(-t * 450.0f));
            float freq = 32.0f + 48.0f * std::exp(-t * 28.0f);
            phase += static_cast<float>(2.0 * PI) * freq / SAMPLE_RATE;
            float click = std::exp(-t * 260.0f) * next_noise() * 0.35f;
            buf[s0 + k] += amp * (std::sin(phase) * env * 0.85f + click);
        }

        // High-frequency crisp shatter crackle + glassy resonant partials
        if (ev.triggered_shatter) {
            size_t sh_len = std::min<size_t>(num_samples - s0, static_cast<size_t>(0.65f * SAMPLE_RATE));
            float p1 = 0.0f, p2 = 0.0f, p3 = 0.0f;
            uint32_t s_rng = 0x517CC1B7u ^ static_cast<uint32_t>(ei * 2654435761u);
            for (size_t k = 0; k < sh_len; ++k) {
                s_rng = s_rng * 1664525u + 1013904223u;
                float n = static_cast<int32_t>(s_rng) / 2147483648.0f;
                float t = static_cast<float>(k) / SAMPLE_RATE;
                float env_noise = std::exp(-t * 11.0f) * (0.4f + 0.6f * std::fabs(std::sin(t * 95.0f)));
                float env_bell = std::exp(-t * 8.5f);
                p1 += static_cast<float>(2.0 * PI) * 1480.0f / SAMPLE_RATE;
                p2 += static_cast<float>(2.0 * PI) * 2390.0f / SAMPLE_RATE;
                p3 += static_cast<float>(2.0 * PI) * 3710.0f / SAMPLE_RATE;
                float bell = (std::sin(p1) * 0.45f + std::sin(p2) * 0.35f + std::sin(p3) * 0.20f) * env_bell;
                buf[s0 + k] += amp * (n * env_noise * 0.55f + bell * 0.42f);
            }
        }
    }

    // Soft-clip master limiter & convert to 16-bit signed PCM
    std::vector<int16_t> pcm(num_samples);
    for (size_t i = 0; i < num_samples; ++i) {
        float x = std::tanh(buf[i] * 0.9f);
        pcm[i] = static_cast<int16_t>(std::clamp(x * 32760.0f, -32767.0f, 32767.0f));
    }

    FILE* fp = std::fopen(out_wav_path.c_str(), "wb");
    if (!fp) return false;

    uint32_t data_bytes = static_cast<uint32_t>(num_samples * sizeof(int16_t));
    uint32_t riff_size = 36u + data_bytes;
    uint16_t audio_fmt = 1u;
    uint16_t channels = 1u;
    uint32_t sample_rate = SAMPLE_RATE;
    uint32_t byte_rate = SAMPLE_RATE * channels * 2u;
    uint16_t block_align = channels * 2u;
    uint16_t bits_per_sample = 16u;

    bool ok = true;
    ok = ok && (std::fwrite("RIFF", 1, 4, fp) == 4);
    ok = ok && (std::fwrite(&riff_size, 4, 1, fp) == 1);
    ok = ok && (std::fwrite("WAVEfmt ", 1, 8, fp) == 8);
    uint32_t fmt_size = 16u;
    ok = ok && (std::fwrite(&fmt_size, 4, 1, fp) == 1);
    ok = ok && (std::fwrite(&audio_fmt, 2, 1, fp) == 1);
    ok = ok && (std::fwrite(&channels, 2, 1, fp) == 1);
    ok = ok && (std::fwrite(&sample_rate, 4, 1, fp) == 1);
    ok = ok && (std::fwrite(&byte_rate, 4, 1, fp) == 1);
    ok = ok && (std::fwrite(&block_align, 2, 1, fp) == 1);
    ok = ok && (std::fwrite(&bits_per_sample, 2, 1, fp) == 1);
    ok = ok && (std::fwrite("data", 1, 4, fp) == 4);
    ok = ok && (std::fwrite(&data_bytes, 4, 1, fp) == 1);
    ok = ok && (std::fwrite(pcm.data(), sizeof(int16_t), num_samples, fp) == num_samples);
    if (std::fclose(fp) != 0) ok = false;
    return ok;
}

} // namespace axm

#endif
