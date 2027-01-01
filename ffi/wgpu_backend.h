#ifndef AXM_WGPU_BACKEND_H
#define AXM_WGPU_BACKEND_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AXM_GPU_NONE_CPU = 0,
    AXM_GPU_WGPU_VULKAN = 1,
    AXM_GPU_WGPU_METAL = 2,
    AXM_GPU_WGPU_D3D12 = 3,
    AXM_GPU_WGPU_GLES31 = 4,
    AXM_GPU_WEBGPU_WASM = 5
} axm_gpu_backend_kind;

typedef struct {
    axm_gpu_backend_kind kind;
    int gpu_available;
    int wgpu_native_loaded;
    int vulkan_driver_loaded;
    int vulkan_software_skipped;
    char backend_name[64];
    char device_name[128];
    char shader_targets[128];
} axm_gpu_info;

/* Probe wgpu-native + Vulkan ICD dynamically via dlopen.
 * Never crashes on headless CPU containers; cleanly skips llvmpipe/lavapipe/swiftshader. */
axm_gpu_info axm_gpu_probe(void);

#ifdef __cplusplus
}
#endif

#endif
