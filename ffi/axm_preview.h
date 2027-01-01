#ifndef AXM_PREVIEW_H
#define AXM_PREVIEW_H

#include "axm_renderer.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Built-in zero-Node HTTP/1.1 preview studio server (single-HTML viewport + live PNG render). */
int axm_preview_serve(axm_scene_preset preset, int port, axm_pool* pool);

#ifdef __cplusplus
}
#endif

#endif
