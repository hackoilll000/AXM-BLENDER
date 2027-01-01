#ifndef AXM_QA_H
#define AXM_QA_H

#include "axm_renderer.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int exit_code; /* 0=pass, 1=scene error, 2=cli error, 4=visual QA regenerate */
    int nan_count;
    float avg_luma;
    float min_luma;
    float max_luma;
    float ground_gap;
    int floating_warning;
    int exposure_ok;
    int framing_ok;
    float audio_lufs;
    uint64_t frame_hash;
} axm_qa_report;

axm_qa_report axm_qa_check_scene(const axm_scene* sc, const axm_render_cfg* cfg, axm_pool* pool);

#ifdef __cplusplus
}
#endif

#endif
