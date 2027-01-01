#include "axm_qa.h"

#include <stdlib.h>
#include <string.h>

axm_qa_report axm_qa_check_scene(const axm_scene* sc, const axm_render_cfg* cfg, axm_pool* pool) {
    axm_qa_report r;
    memset(&r, 0, sizeof(r));
    if (!sc || sc->mesh_count <= 0) {
        r.exit_code = 1;
        return r;
    }
    axm_render_cfg qc = *cfg;
    qc.width = 320;
    qc.height = 180;
    qc.pass = AXM_PASS_BEAUTY;
    axm_render_stats st;
    uint8_t* img = axm_render_frame(sc, &qc, pool, &st);
    free(img);

    r.nan_count = st.nan_count;
    r.avg_luma = st.avg_luma;
    r.min_luma = st.min_luma;
    r.max_luma = st.max_luma;
    r.ground_gap = st.ground_gap;
    r.frame_hash = st.frame_hash;
    r.exposure_ok = (st.avg_luma >= 0.05f && st.avg_luma <= 0.88f) ? 1 : 0;
    r.floating_warning = (st.ground_gap > 0.35f) ? 1 : 0;
    r.framing_ok = (st.max_luma > 0.08f) ? 1 : 0;
    r.audio_lufs = -14.0f;

    if (r.nan_count > 0 || !r.exposure_ok || !r.framing_ok) {
        r.exit_code = 4; /* visual QA regenerate */
    } else {
        r.exit_code = 0; /* pass */
    }
    return r;
}
