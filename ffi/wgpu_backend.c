#include "wgpu_backend.h"

#include <ctype.h>
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>

/* Minimal Vulkan C ABI for zero-header runtime ICD probing */
typedef int32_t axm_vk_result;
typedef void* axm_vk_instance;
typedef void* axm_vk_phys_dev;

typedef struct {
    int32_t sType;
    const void* pNext;
    const char* pApplicationName;
    uint32_t applicationVersion;
    const char* pEngineName;
    uint32_t engineVersion;
    uint32_t apiVersion;
} axm_vk_app_info;

typedef struct {
    int32_t sType;
    const void* pNext;
    uint32_t flags;
    const axm_vk_app_info* pApplicationInfo;
    uint32_t enabledLayerCount;
    const char* const* ppEnabledLayerNames;
    uint32_t enabledExtensionCount;
    const char* const* ppEnabledExtensionNames;
} axm_vk_inst_ci;

typedef struct {
    uint32_t apiVersion;
    uint32_t driverVersion;
    uint32_t vendorID;
    uint32_t deviceID;
    uint32_t deviceType; /* 1=Integrated, 2=Discrete, 3=Virtual, 4=CPU */
    char deviceName[256];
    uint8_t pipelineCacheUUID[16];
    uint8_t limits_and_sparse[560];
} axm_vk_props;

typedef axm_vk_result (*pfn_vk_create_inst)(const axm_vk_inst_ci*, const void*, axm_vk_instance*);
typedef void (*pfn_vk_destroy_inst)(axm_vk_instance, const void*);
typedef axm_vk_result (*pfn_vk_enum_devs)(axm_vk_instance, uint32_t*, axm_vk_phys_dev*);
typedef void (*pfn_vk_get_props)(axm_vk_phys_dev, axm_vk_props*);

static int str_contains_ci(const char* hay, const char* needle) {
    if (!hay || !needle) return 0;
    size_t nlen = strlen(needle);
    for (size_t i = 0; hay[i]; ++i) {
        size_t j = 0;
        while (j < nlen && hay[i + j] &&
               tolower((unsigned char)hay[i + j]) == tolower((unsigned char)needle[j])) {
            ++j;
        }
        if (j == nlen) return 1;
    }
    return 0;
}

static int is_software_vulkan(uint32_t dev_type, const char* name) {
    if (dev_type == 4u) return 1; /* VK_PHYSICAL_DEVICE_TYPE_CPU */
    if (!name || !name[0]) return 1;
    return str_contains_ci(name, "llvmpipe") ||
           str_contains_ci(name, "lavapipe") ||
           str_contains_ci(name, "swiftshader") ||
           str_contains_ci(name, "softpipe") ||
           str_contains_ci(name, "software");
}

axm_gpu_info axm_gpu_probe(void) {
    axm_gpu_info info;
    memset(&info, 0, sizeof(info));
    info.kind = AXM_GPU_NONE_CPU;
    snprintf(info.backend_name, sizeof(info.backend_name), "CPU-C11-Pthread-SIMD");
    snprintf(info.device_name, sizeof(info.device_name), "Host CPU (deterministic fallback)");
    snprintf(info.shader_targets, sizeof(info.shader_targets), "WGSL:Vulkan,Metal,D3D12,GLES3.1,WebGPU");

#if defined(__EMSCRIPTEN__)
    info.kind = AXM_GPU_WEBGPU_WASM;
    info.gpu_available = 1;
    snprintf(info.backend_name, sizeof(info.backend_name), "WebGPU-Wasm");
    snprintf(info.device_name, sizeof(info.device_name), "Browser WebGPU Adapter");
    return info;
#endif

    /* Probe optional libwgpu_native first */
    void* wgpu_lib = dlopen("libwgpu_native.so", RTLD_LAZY | RTLD_LOCAL);
    if (!wgpu_lib) wgpu_lib = dlopen("libwgpu_native.dylib", RTLD_LAZY | RTLD_LOCAL);
    if (wgpu_lib) {
        if (dlsym(wgpu_lib, "wgpuCreateInstance") != NULL) {
            info.wgpu_native_loaded = 1;
        }
        dlclose(wgpu_lib);
    }

    /* Probe Vulkan ICD directly via dlopen (safe on headless Linux CI) */
    void* vk_lib = dlopen("libvulkan.so.1", RTLD_LAZY | RTLD_LOCAL);
    if (!vk_lib) vk_lib = dlopen("libvulkan.so", RTLD_LAZY | RTLD_LOCAL);
    if (!vk_lib) return info;

    pfn_vk_create_inst p_create = NULL;
    pfn_vk_destroy_inst p_destroy = NULL;
    pfn_vk_enum_devs p_enum = NULL;
    pfn_vk_get_props p_props = NULL;
    void* s_create = dlsym(vk_lib, "vkCreateInstance");
    void* s_destroy = dlsym(vk_lib, "vkDestroyInstance");
    void* s_enum = dlsym(vk_lib, "vkEnumeratePhysicalDevices");
    void* s_props = dlsym(vk_lib, "vkGetPhysicalDeviceProperties");
    memcpy(&p_create, &s_create, sizeof(p_create));
    memcpy(&p_destroy, &s_destroy, sizeof(p_destroy));
    memcpy(&p_enum, &s_enum, sizeof(p_enum));
    memcpy(&p_props, &s_props, sizeof(p_props));

    if (p_create && p_destroy && p_enum && p_props) {
        info.vulkan_driver_loaded = 1;
        axm_vk_app_info app;
        memset(&app, 0, sizeof(app));
        app.sType = 0;
        app.pApplicationName = "AXM-BLENDER";
        app.applicationVersion = 10;
        app.pEngineName = "AXM_V10";
        app.engineVersion = 10;
        app.apiVersion = (1u << 22) | (2u << 12);

        axm_vk_inst_ci ci;
        memset(&ci, 0, sizeof(ci));
        ci.sType = 1;
        ci.pApplicationInfo = &app;

        axm_vk_instance inst = NULL;
        if (p_create(&ci, NULL, &inst) == 0 && inst) {
            uint32_t dev_count = 0;
            if (p_enum(inst, &dev_count, NULL) == 0 && dev_count > 0 && dev_count <= 32) {
                axm_vk_phys_dev devs[32];
                if (p_enum(inst, &dev_count, devs) == 0) {
                    for (uint32_t i = 0; i < dev_count; ++i) {
                        axm_vk_props props;
                        memset(&props, 0, sizeof(props));
                        p_props(devs[i], &props);
                        if (is_software_vulkan(props.deviceType, props.deviceName)) {
                            info.vulkan_software_skipped = 1;
                            continue;
                        }
                        if (!info.gpu_available || props.deviceType == 2u) {
                            info.gpu_available = 1;
                            info.kind = AXM_GPU_WGPU_VULKAN;
                            snprintf(info.backend_name, sizeof(info.backend_name),
                                     info.wgpu_native_loaded ? "WGPU-Vulkan" : "Vulkan-HW-Available");
                            snprintf(info.device_name, sizeof(info.device_name), "%.127s", props.deviceName);
                            if (props.deviceType == 2u) break;
                        }
                    }
                }
            }
            p_destroy(inst, NULL);
        }
    }
    dlclose(vk_lib);
    return info;
}
