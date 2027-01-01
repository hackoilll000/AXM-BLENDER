#ifndef AXM_PNG_H
#define AXM_PNG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Write compressed RGB8 (channels=3) or RGBA8 (channels=4) PNG with zero external libs. */
int axm_write_png(const char* path, int width, int height, int channels, const uint8_t* pixels);

#ifdef __cplusplus
}
#endif

#endif
